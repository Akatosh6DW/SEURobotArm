#include "drive_control.h"
#include "servo_diagnostics.h"

#include <exception>
#include <cstdio>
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

// Physical position 7, called HITBOT_0 / device2 in both course programs.
// It has its own mapping. Never reuse the MSC output mask or its startup SDO.
constexpr std::uint32_t tool_vendor = 0x0000060a;
constexpr std::uint32_t tool_product = 0x00000002;
ec_pdo_entry_info_t tool_entries[] = {
    {0x6200, 0x01, 8}, {0x2a00, 0x00, 8}, {0x2022, 0x01, 8},
    {0x2022, 0x06, 8}, {0x2022, 0x07, 32},
    {0x6000, 0x01, 8}, {0x6000, 0x02, 8}, {0x2022, 0x02, 8},
    {0x2022, 0x03, 8}, {0x2022, 0x04, 8}, {0x2022, 0x05, 32},
};
ec_pdo_info_t tool_pdos[] = {
    {0x1600, 5, tool_entries},
    {0x1a00, 6, tool_entries + 5},
};
const ec_sync_info_t tool_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, tool_pdos, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, tool_pdos + 1, EC_WD_DISABLE},
};

struct MscRequests {
    ec_sdo_request_t* write = nullptr;
    ec_sdo_request_t* read = nullptr;
};

class PanelBus {
public:
    PanelBus()
    {
        ec_slave_info_t info{};
        require(ecrt_master_get_slave(servos_.master(), 7, &info) == 0,
                "无法读取第八个从站（位置 7），尚未激活总线。");
        if (info.vendor_id != tool_vendor || info.product_code != tool_product) {
            char message[192];
            std::snprintf(message, sizeof(message),
                "位置 7 型号不匹配，实际 0x%08X:0x%08X，期望 0x0000060A:0x00000002。未激活总线。",
                unsigned(info.vendor_id), unsigned(info.product_code));
            throw std::runtime_error(message);
        }
        tool_ = ecrt_master_slave_config(servos_.master(), 0, 7, tool_vendor, tool_product);
        require(tool_ != nullptr, "无法配置第八个从站（位置 7）。");
        require(ecrt_slave_config_pdos(tool_, 4, tool_syncs) == 0,
                "位置 7 末端模块 PDO 映射失败。");
        ecrt_slave_config_dc(tool_, 0x0300, period_ns, period_ns / 2, 0, 0);
        for (const auto& e : tool_entries) {
            const int offset = ecrt_slave_config_reg_pdo_entry(
                tool_, e.index, e.subindex, servos_.domain(), nullptr);
            require(offset >= 0, "位置 7 末端模块 PDO 注册失败。");
            // No gripper, LED or serial commands. Output bytes remain at
            // their initial zero values, separate from the panel's 16 DOs.
        }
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
        for (std::size_t axis = 0; axis < axis_count; ++axis)
            diagnostics_.configure(axis, servos_.axis_config(axis));
        servos_.activate();
    }

    void receive(std::int64_t now) { servos_.receive(now); }

    void diagnose(DriveFeedback& snapshot, std::uint16_t sent,
                  std::int64_t now, bool allow_new)
    {
        snapshot.pdo = sent;
        snapshot.mode_cmd = servos_.sent_modes();
        diagnostics_.poll(now, snapshot, allow_new);
    }

    bool tool_operational() const
    {
        ec_slave_config_state_t state{};
        ecrt_slave_config_state(tool_, &state);
        return state.online && state.operational && state.al_state == 8;
    }

    bool operational() const
    {
        if (!tool_operational() || !servos_.drives_operational()) {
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
    ServoDiagnostics diagnostics_;
    ec_slave_config_t* tool_ = nullptr;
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

struct Session {
    Command servos;
    DriveControl drive;
    std::uint16_t last_control = disable_voltage;
    bool msc_config_attempted = false;
    bool enable_requested = false;
    std::uint16_t outputs = 0;
};

const char* run_cycles(PanelBus& bus, Session& session, const PanelTick& tick,
                       const std::atomic<bool>& stop, DriveTrace& trace)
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
                return !bus.tool_operational() ? "位置 7 末端模块退出 OP，停止控制。" :
                       "Lost EtherCAT OP state or complete PDO working counter.";
            }
            if (now >= bus_deadline) {
                return !bus.tool_operational() ? "位置 7 末端模块未进入 OP，请核对设备及 PDO 配置。" :
                       "等待 8 个从站进入 OP 并取得完整 PDO 工作计数器超时。";
            }
            bus.send(disable_voltage, session.servos, 0);
            continue;
        }

        const auto feedback = bus.feedback();
        auto drive = session.drive;
        const auto* drive_error = drive.observe(feedback, session.servos);
        if (!drive_error && feedback.fault_axes() && session.outputs)
            drive_error = "驱动器报告故障且数字输出处于开启状态，正在关闭控制器。";
        PanelSample sample{};
        sample.drive = drive.report(feedback);
        bus.diagnose(sample.drive, session.last_control, now, !drive_error && configure.done());
        trace.capture(sample.drive, session.last_control, now, drive_error != nullptr);
        if (drive_error) return drive_error;
        session.msc_config_attempted = true;
        if (const auto* error = configure.poll(bus.config(), now)) {
            return error;
        }

        sample.actual = feedback.actual;
        sample.enabled = drive.enabled();
        sample.io_ready = configure.done() && !feedback.fault_axes();
        sample.inputs = bus.inputs();
        sample.outputs = session.outputs;
        PanelCommand request{};
        request.target = sample.enabled ? session.servos.position : feedback.actual;
        request.enable = session.enable_requested;
        request.outputs = session.outputs;
        tick(sample, request);

        auto next = session.servos;
        std::uint16_t control = disable_voltage;
        if (request.repeat) {
            control = session.last_control;
        } else if (const auto* error = drive.prepare(now, feedback, request, next, control)) {
            trace.capture(sample.drive, session.last_control, now, true);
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
        session.last_control = control;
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

void run_panel_bus(const PanelTick& tick, const std::atomic<bool>& stop, DriveTrace& trace)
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
            error = run_cycles(bus, session, tick, stop, trace);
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
