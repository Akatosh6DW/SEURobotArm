#include "panel_bus.h"
#include "servo_bus_internal.h"

#include <exception>
#include <string>

namespace {

using namespace lab3_servo;

constexpr std::uint32_t msc_vendor = 0x0000060a;
constexpr std::uint32_t msc_product = 0x00000001;
constexpr std::uint16_t config_index = 0x2000;
constexpr std::uint8_t config_subindex = 0x01;
constexpr std::uint16_t enable_outputs = 0xffff;
constexpr std::int64_t config_timeout_ns = 3 * ns_per_second;
constexpr unsigned cleanup_cycles = 20;

// The MSC's PDOs include analog entries even though only digital I/O is used.
ec_pdo_entry_info_t msc_entries[] = {
    {0x6200, 0x01, 8}, {0x6200, 0x02, 8},
    {0x6411, 0x01, 16}, {0x6411, 0x02, 16},
    {0x6411, 0x03, 16}, {0x6411, 0x04, 16},
    {0x6000, 0x01, 8}, {0x6000, 0x02, 8},
    {0x6401, 0x01, 16}, {0x6401, 0x02, 16},
    {0x6401, 0x03, 16}, {0x6401, 0x04, 16},
};
ec_pdo_info_t msc_pdos[] = {
    {0x1600, 6, msc_entries},
    {0x1a00, 6, msc_entries + 6},
};
const ec_sync_info_t msc_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, msc_pdos, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, msc_pdos + 1, EC_WD_DISABLE},
};

struct MscRequests {
    ec_sdo_request_t* write = nullptr;
    ec_sdo_request_t* read = nullptr;
};

class PanelBus {
public:
    PanelBus()
    {
        msc_ = ecrt_master_slave_config(servos_.master(), 0, 0, msc_vendor, msc_product);
        require(msc_ != nullptr, "Could not configure MSC at EtherCAT position 0.");
        require(ecrt_slave_config_pdos(msc_, 4, msc_syncs) == 0,
                "Could not configure the MSC PDO mapping.");
        ecrt_slave_config_dc(msc_, 0x0300, period_ns, period_ns / 2, 0, 0);
        require(ecrt_slave_config_sdo16(msc_, config_index, config_subindex, 0) == 0,
                "Could not configure MSC startup value 0x2000:01 to zero.");
        // A readback can change its request's data size. Keep writes fixed at two bytes.
        requests_.write = config_request();
        requests_.read = config_request();

        const ec_pdo_entry_reg_t entries[] = {
            {0, 0, msc_vendor, msc_product, 0x6200, 0x01, &output_low_, nullptr},
            {0, 0, msc_vendor, msc_product, 0x6200, 0x02, &output_high_, nullptr},
            {0, 0, msc_vendor, msc_product, 0x6000, 0x01, &input_low_, nullptr},
            {0, 0, msc_vendor, msc_product, 0x6000, 0x02, &input_high_, nullptr},
            {},
        };
        require(ecrt_domain_reg_pdo_entry_list(servos_.domain(), entries) == 0,
                "Could not register the MSC digital I/O PDOs.");
        servos_.activate();
    }

    void receive(std::int64_t now) { servos_.receive(now); }

    bool operational() const
    {
        if (!servos_.drives_operational()) {
            return false;
        }
        ec_slave_config_state_t state{};
        ecrt_slave_config_state(msc_, &state);
        return state.online && state.operational && state.al_state == 8;
    }

    bool complete_working_counter() const { return servos_.complete_working_counter(); }
    Feedback feedback() const { return servos_.feedback(); }
    const MscRequests& config() const { return requests_; }

    std::uint16_t inputs() const
    {
        const auto* data = servos_.process_data();
        return static_cast<std::uint16_t>(EC_READ_U8(data + input_low_)
                                      | (EC_READ_U8(data + input_high_) << 8));
    }

    void send(std::uint16_t control, const Command& servos, std::uint16_t outputs)
    {
        auto* data = servos_.process_data();
        EC_WRITE_U8(data + output_low_, static_cast<std::uint8_t>(outputs));
        EC_WRITE_U8(data + output_high_, static_cast<std::uint8_t>(outputs >> 8));
        servos_.send(control, servos);
    }

private:
    ec_sdo_request_t* config_request()
    {
        auto* request = ecrt_slave_config_create_sdo_request(msc_, config_index, config_subindex, 2);
        require(request != nullptr, "Could not create an MSC 0x2000:01 request.");
        ecrt_sdo_request_timeout(request, 1500);
        return request;
    }

    ServoBus servos_;
    ec_slave_config_t* msc_ = nullptr;
    MscRequests requests_;
    unsigned output_low_ = 0;
    unsigned output_high_ = 0;
    unsigned input_low_ = 0;
    unsigned input_high_ = 0;
};

// Advance one mailbox step per PDO cycle, including during shutdown.
class MscConfigChange {
public:
    explicit MscConfigChange(std::uint16_t value) : value_(value) {}

    const char* poll(const MscRequests& requests, std::int64_t now)
    {
        if (done()) {
            return nullptr;
        }
        auto* request = stage_ == Stage::reading ? requests.read : requests.write;
        const auto status = ecrt_sdo_request_state(request);
        if (deadline_ == 0) {
            deadline_ = now + config_timeout_ns;
        }
        if (status == EC_REQUEST_BUSY || (stage_ == Stage::waiting
                && ecrt_sdo_request_state(requests.read) == EC_REQUEST_BUSY)) {
            return now >= deadline_ ? "MSC 0x2000:01 request timed out." : nullptr;
        }

        switch (stage_) {
        case Stage::waiting:
            EC_WRITE_U16(ecrt_sdo_request_data(request), value_);
            ecrt_sdo_request_write(request);
            stage_ = Stage::writing;
            break;
        case Stage::writing:
            if (status != EC_REQUEST_SUCCESS) {
                return "MSC 0x2000:01 write failed.";
            }
            ecrt_sdo_request_read(requests.read);
            stage_ = Stage::reading;
            break;
        case Stage::reading:
            if (status != EC_REQUEST_SUCCESS) {
                return "MSC 0x2000:01 readback failed.";
            }
            if (ecrt_sdo_request_data_size(request) != 2
                    || EC_READ_U16(ecrt_sdo_request_data(request)) != value_) {
                return "MSC 0x2000:01 readback mismatch.";
            }
            stage_ = Stage::complete;
            break;
        case Stage::complete:
            break;
        }
        deadline_ = now + config_timeout_ns;
        return nullptr;
    }

    bool done() const { return stage_ == Stage::complete; }

private:
    enum class Stage { waiting, writing, reading, complete };

    std::uint16_t value_;
    Stage stage_ = Stage::waiting;
    std::int64_t deadline_ = 0;
};

class DriveStop {
public:
    void begin(std::int64_t now) { confirmed_ = true; set_control(switch_on, now); }

    std::uint16_t advance(std::int64_t now, const Feedback* feedback)
    {
        if (!active()) {
            return disable_voltage;
        }
        const auto expected = control_ == switch_on ? switched_on : ready_to_switch_on;
        if (feedback && feedback->all_in_state(expected)) {
            ++consecutive_;
        } else {
            consecutive_ = 0;
        }

        const auto elapsed = now - started_;
        const bool settled = consecutive_ >= 5 && elapsed >= disable_hold_ns;
        if (!settled && elapsed < disable_timeout_ns) {
            return control_;
        }
        confirmed_ = confirmed_ && settled;
        if (control_ == switch_on) {
            set_control(shutdown, now);
        } else {
            set_control(disable_voltage, now);
        }
        return control_;
    }

    bool active() const { return control_ != disable_voltage; }
    bool confirmed() const { return confirmed_; }
    std::uint16_t control() const { return control_; }

private:
    void set_control(std::uint16_t control, std::int64_t now)
    {
        control_ = control;
        started_ = now;
        consecutive_ = 0;
    }

    std::uint16_t control_ = disable_voltage;
    std::int64_t started_ = 0;
    unsigned consecutive_ = 0;
    bool confirmed_ = false;
};

class DriveControl {
public:
    bool enabled() const { return stage_ == enable_stage_count; }
    DriveStop stop_sequence() const { return disable_; }

    const char* observe(const Feedback& feedback, const Command& sent)
    {
        if (feedback.fault) {
            return "A servo reported a CiA 402 fault or CSP following error.";
        }
        if (sent.enable_sent && !disable_.active()) {
            const bool enabled = feedback.all_in_state(operation_enabled);
            if (!feedback.all_csp || (enable_confirmed_ && !enabled)) {
                return "A servo left CSP mode or the operation-enabled state.";
            }
            enable_confirmed_ = enabled;
            if (!within_counts(feedback.actual, sent.position, following_limit)) {
                return "Servo position feedback differs from the last target by more than five degrees.";
            }
        }
        return nullptr;
    }

    const char* prepare(std::int64_t now, const Feedback& feedback, const PanelCommand& request,
                        Command& next, std::uint16_t& control)
    {
        if (disable_.active() || (!request.enable && next.enable_sent)) {
            stage_ = 0;
            stage_started_ = 0;
            enable_confirmed_ = false;
            if (!disable_.active()) {
                disable_.begin(now);
            }
            control = disable_.advance(now, &feedback);
            if (!disable_.active()) {
                if (!disable_.confirmed()) {
                    return "Servo shutdown sequence could not confirm switched-on and ready-to-switch-on.";
                }
                next.enable_sent = false;
                next.position = feedback.actual;
            }
            return nullptr;
        }

        if (!next.enable_sent) {
            next.position = feedback.actual;
        }
        next.position_valid = true;
        if (!request.enable) {
            stage_ = 0;
            stage_started_ = 0;
            return nullptr;
        }

        if (enabled()) {
            if (!within_counts(request.target, next.position, step_limit)) {
                return "A motion target exceeded the 73-count per-cycle servo limit.";
            }
            if (!within_counts(request.target, feedback.actual, following_limit)) {
                return "A motion target exceeded the servo following-error limit.";
            }
            next.position = request.target;
            control = enable_operation;
            return nullptr;
        }

        const auto& step = enable_stages[stage_];
        control = step.control;
        if (control == enable_operation && !next.enable_sent
                && (!feedback.all_csp || !feedback.all_in_state(switched_on))) {
            return "Servos left switched-on CSP before the enable command.";
        }
        if (stage_started_ == 0) {
            stage_started_ = now;
        }
        const auto elapsed = now - stage_started_;
        if (elapsed >= enable_hold_ns && feedback.all_in_state(step.expected_state)
                && (!step.require_csp || feedback.all_csp)) {
            ++stage_;
            stage_started_ = now;
        } else if (elapsed >= enable_timeout_ns) {
            return step.timeout_message;
        }
        next.enable_sent = next.enable_sent || control == enable_operation;
        return nullptr;
    }

private:
    DriveStop disable_;
    std::size_t stage_ = 0;
    std::int64_t stage_started_ = 0;
    bool enable_confirmed_ = false;
};

struct Session {
    Command servos;
    DriveControl drive;
    bool msc_config_attempted = false;
    bool enable_requested = false;
    std::uint16_t outputs = 0;
};

const char* run_cycles(PanelBus& bus, Session& session, const PanelTick& tick,
                       const std::atomic<bool>& stop)
{
    std::int64_t deadline;
    if (!monotonic_now(deadline)) {
        return "Could not start the EtherCAT cycle clock.";
    }
    const auto bus_deadline = deadline + bus_timeout_ns;
    MscConfigChange configure(enable_outputs);

    while (!stop.load(std::memory_order_relaxed)) {
        deadline += period_ns;
        const auto sleep_result = sleep_until(deadline, &stop);
        if (stop.load(std::memory_order_relaxed)) {
            break;
        }
        std::int64_t now;
        if (sleep_result != 0 || !monotonic_now(now)) {
            return "EtherCAT cycle timer failed.";
        }
        if (now - deadline >= max_lateness_ns) {
            return "EtherCAT cycle woke at least 2 ms late.";
        }

        bus.receive(now);
        if (!bus.operational()) {
            if (session.servos.position_valid) {
                return "Lost EtherCAT OP state or complete PDO working counter.";
            }
            if (now >= bus_deadline) {
                return "Timed out waiting for MSC and six drives in EtherCAT OP with a complete working counter.";
            }
            bus.send(disable_voltage, session.servos, 0);
            continue;
        }

        const auto feedback = bus.feedback();
        auto drive = session.drive;
        if (const auto* error = drive.observe(feedback, session.servos)) {
            return error;
        }
        session.msc_config_attempted = true;
        if (const auto* error = configure.poll(bus.config(), now)) {
            return error;
        }

        PanelSample sample{};
        sample.actual = feedback.actual;
        sample.enabled = drive.enabled();
        sample.io_ready = configure.done();
        sample.inputs = bus.inputs();
        sample.outputs = session.outputs;
        PanelCommand request{};
        request.target = sample.enabled ? session.servos.position : feedback.actual;
        request.enable = session.enable_requested;
        request.outputs = session.outputs;
        tick(sample, request);

        auto next = session.servos;
        std::uint16_t control = disable_voltage;
        if (const auto* error = drive.prepare(now, feedback, request, next, control)) {
            return error;
        }

        if (stop.load(std::memory_order_relaxed)) {
            break;
        }
        if (!monotonic_now(now) || now - deadline >= max_lateness_ns) {
            return "EtherCAT cycle missed its deadline while preparing panel output.";
        }
        const std::uint16_t outputs = sample.io_ready ? request.outputs : 0;
        bus.send(control, next, outputs);
        session.drive = drive;
        session.servos = next;
        session.enable_requested = request.enable;
        session.outputs = outputs;
        if (now - deadline >= period_ns) {
            deadline = now;
        }
    }
    return nullptr;
}

struct CleanupResult {
    const char* drive_error = nullptr;
    const char* config_error = nullptr;
    const char* timer_error = nullptr;
};

CleanupResult cleanup(PanelBus& bus, const Session& session)
{
    CleanupResult result;
    auto drive = session.drive.stop_sequence();
    MscConfigChange restore(0);
    std::int64_t now = 0;
    bool clock_ok = monotonic_now(now);
    if (session.servos.enable_sent && !drive.active()) {
        drive.begin(now);
    }

    // Queue PDO zero immediately, then restore MSC while the servo stop runs.
    bus.send(drive.control(), session.servos, 0);
    unsigned cycles = 1;
    while (clock_ok) {
        if (sleep_until(now + period_ns) != 0 || !monotonic_now(now)) {
            clock_ok = false;
            break;
        }
        bus.receive(now);

        std::uint16_t control = disable_voltage;
        if (drive.active()) {
            Feedback feedback{};
            const bool valid = bus.complete_working_counter();
            if (valid) {
                feedback = bus.feedback();
            }
            control = drive.advance(now, valid ? &feedback : nullptr);
        }
        if (session.msc_config_attempted && !result.config_error) {
            result.config_error = restore.poll(bus.config(), now);
        }
        bus.send(control, session.servos, 0);
        ++cycles;

        const bool msc_done = !session.msc_config_attempted || restore.done() || result.config_error;
        if (cycles >= cleanup_cycles && !drive.active() && msc_done) {
            break;
        }
    }

    if (!clock_ok) {
        if (session.msc_config_attempted && !restore.done() && !result.config_error) {
            const auto* error = restore.poll(bus.config(), now);
            result.config_error = error ? error : "Could not confirm MSC 0x2000:01 returned to zero.";
        }
        bus.send(disable_voltage, session.servos, 0);
        result.timer_error = "EtherCAT cycle timer failed during cleanup.";
    }
    if (session.servos.enable_sent && !drive.confirmed()) {
        result.drive_error = "Servo shutdown sequence could not confirm switched-on and ready-to-switch-on.";
    }
    return result;
}

std::string describe(const char* error, const CleanupResult& cleanup)
{
    std::string message;
    for (const auto* part : {error, cleanup.drive_error, cleanup.config_error, cleanup.timer_error}) {
        if (part) {
            if (!message.empty()) {
                message += ' ';
            }
            message += part;
        }
    }
    return message;
}

} // namespace

void run_panel_bus(const PanelTick& tick, const std::atomic<bool>& stop)
{
    require(static_cast<bool>(tick), "A panel callback is required.");
    if (stop.load(std::memory_order_relaxed)) {
        return;
    }

    PanelBus bus;
    Session session;
    const char* error = nullptr;
    CleanupResult result;
    std::exception_ptr callback_error;
    {
        ThreadPriority priority;
        try {
            error = run_cycles(bus, session, tick, stop);
        } catch (...) {
            callback_error = std::current_exception();
        }
        result = cleanup(bus, session);
    }

    const auto message = describe(error, result);
    if (callback_error) {
        try {
            std::rethrow_exception(callback_error);
        } catch (const std::exception& exception) {
            if (message.empty()) {
                throw;
            }
            std::throw_with_nested(std::runtime_error(std::string(exception.what()) + " " + message));
        } catch (...) {
            if (message.empty()) {
                throw;
            }
            std::throw_with_nested(std::runtime_error(message));
        }
    }
    if (!message.empty()) {
        throw std::runtime_error(message);
    }
}
