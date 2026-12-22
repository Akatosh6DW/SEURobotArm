#ifndef LAB3_SERVO_BUS_INTERNAL_H
#define LAB3_SERVO_BUS_INTERNAL_H

#include "jog.h"
#include "ecrt.h"

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <memory>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <time.h>

namespace lab3_servo {

constexpr std::size_t axis_count = 6;
constexpr std::uint32_t vendor_id = 0x0000060a;
constexpr std::uint32_t product_code = 0xed310001;
constexpr std::int8_t csp_mode = 8;
constexpr std::int64_t ns_per_second = 1000000000;
constexpr std::int64_t period_ns = 1000000;
constexpr std::int64_t max_lateness_ns = 2 * period_ns;
constexpr std::int64_t bus_timeout_ns = 35 * ns_per_second;
constexpr std::int64_t disable_hold_ns = 100 * period_ns;
constexpr std::int64_t disable_timeout_ns = 2 * ns_per_second;
constexpr std::int64_t following_limit = 7282; // About 5 degrees, as in experiment 2.
constexpr std::int64_t step_limit = 73; // About 50 degrees per second at 1 ms.

constexpr std::uint16_t disable_voltage = 0x0000;
constexpr std::uint16_t fault_reset = 0x0080;
constexpr std::int64_t lab_step_ns = 2 * ns_per_second;
constexpr std::uint16_t shutdown = 0x0006;
constexpr std::uint16_t switch_on = 0x0007;
constexpr std::uint16_t enable_operation = 0x000f;
constexpr std::uint16_t state_mask = 0x006f;
constexpr std::uint16_t ready_to_switch_on = 0x0021;
constexpr std::uint16_t switched_on = 0x0023;
constexpr std::uint16_t operation_enabled = 0x0027;
constexpr std::uint16_t fault_bit = 0x0008;
constexpr std::uint16_t csp_following_error_bit = 0x2000;

inline const ec_sync_info_t* servo_syncs()
{
    static ec_pdo_entry_info_t pdo_entries[] = {
        {0x6040, 0, 16}, {0x607a, 0, 32}, {0x6060, 0, 8},
        {0x6041, 0, 16}, {0x6064, 0, 32}, {0x6061, 0, 8},
    };
    static ec_pdo_info_t pdos[] = {
        {0x1600, 3, pdo_entries},
        {0x1a00, 3, pdo_entries + 3},
    };
    static const ec_sync_info_t syncs[] = {
        {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
        {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
        {2, EC_DIR_OUTPUT, 1, pdos, EC_WD_ENABLE},
        {3, EC_DIR_INPUT, 1, pdos + 1, EC_WD_DISABLE},
        {0xff, EC_DIR_INVALID, 0, nullptr, EC_WD_DEFAULT},
    };
    return syncs;
}

struct AxisOffsets {
    int control_word;
    int target_position;
    int requested_mode;
    int status_word;
    int actual_position;
    int displayed_mode;
};

struct Feedback {
    Frame actual{};
    std::array<std::uint16_t, axis_count> status{};
    std::array<std::int8_t, axis_count> mode{};
    bool following_error = false;

    unsigned fault_axes() const
    {
        unsigned mask = 0;
        for (std::size_t i = 0; i < status.size(); ++i)
            if (status[i] & fault_bit) mask |= 1u << i;
        return mask;
    }

    bool all_csp() const
    {
        for (const auto value : mode) {
            if (value != csp_mode) return false;
        }
        return true;
    }

    bool all_in_state(std::uint16_t expected) const
    {
        for (const auto word : status) {
            if ((word & state_mask) != expected) {
                return false;
            }
        }
        return true;
    }
};

struct Command {
    Frame position{};
    bool position_valid = false;
    bool enable_sent = false;
};

inline void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

class ServoBus {
public:
    ServoBus() : master_(ecrt_request_master(0), ecrt_release_master)
    {
        require(master_ != nullptr, "Could not request EtherCAT master 0.");
        domain_ = ecrt_master_create_domain(master_.get());
        require(domain_ != nullptr, "Could not create the servo PDO domain.");

        for (std::size_t axis = 0; axis < axis_count; ++axis) {
            auto* slave = ecrt_master_slave_config(master_.get(), 0, axis + 1,
                                                   vendor_id, product_code);
            require(slave != nullptr, "Could not configure a servo at EtherCAT position 1-6.");
            slaves_[axis] = slave;
            require(ecrt_slave_config_pdos(slave, EC_END, servo_syncs()) == 0,
                    "Could not configure the servo PDO mapping.");
            ecrt_slave_config_dc(slave, 0x0300, period_ns, period_ns / 2, 0, 0);
            offsets_[axis] = {
                register_entry(slave, 0x6040), register_entry(slave, 0x607a),
                register_entry(slave, 0x6060), register_entry(slave, 0x6041),
                register_entry(slave, 0x6064), register_entry(slave, 0x6061),
            };
        }

        require(ecrt_master_select_reference_clock(master_.get(), slaves_.front()) == 0,
                "Could not select the first servo as the EtherCAT DC reference clock.");
    }

    void activate()
    {
        require(ecrt_master_activate(master_.get()) == 0, "EtherCAT activation failed.");
        data_ = ecrt_domain_data(domain_);
        require(data_ != nullptr, "Could not map the servo PDO domain.");
    }

    ec_master_t* master() const { return master_.get(); }
    ec_domain_t* domain() const { return domain_; }
    ec_slave_config_t* axis_config(std::size_t axis) const { return slaves_[axis]; }
    const std::array<std::int8_t,axis_count>& sent_modes() const { return sent_modes_; }
    std::uint8_t* process_data() const { return data_; }

    void receive(std::int64_t now)
    {
        ecrt_master_application_time(master_.get(), static_cast<std::uint64_t>(now));
        ecrt_master_receive(master_.get());
        ecrt_domain_process(domain_);
    }

    bool complete_working_counter() const
    {
        ec_domain_state_t state{};
        ecrt_domain_state(domain_, &state);
        return state.wc_state == EC_WC_COMPLETE && state.working_counter != 0;
    }

    bool drives_operational() const
    {
        if (!complete_working_counter()) {
            return false;
        }
        for (const auto* slave : slaves_) {
            ec_slave_config_state_t state{};
            ecrt_slave_config_state(slave, &state);
            if (!state.operational) {
                return false;
            }
        }
        return true;
    }

    Feedback feedback() const
    {
        Feedback sample;
        for (std::size_t axis = 0; axis < axis_count; ++axis) {
            const auto& offset = offsets_[axis];
            // The 56-bit PDO layout can put multibyte entries at unaligned offsets.
            std::uint32_t position;
            std::uint16_t word;
            std::memcpy(&position, data_ + offset.actual_position, sizeof(position));
            std::memcpy(&word, data_ + offset.status_word, sizeof(word));
            sample.actual[axis] = EC_READ_S32(&position);
            sample.status[axis] = EC_READ_U16(&word);

            sample.mode[axis] = EC_READ_S8(data_ + offset.displayed_mode);
            const bool csp = sample.mode[axis] == csp_mode;
            sample.following_error |= csp && (sample.status[axis] & csp_following_error_bit);
        }
        return sample;
    }

    void send(std::uint16_t control, const Command& command)
    {
        std::uint16_t word;
        EC_WRITE_U16(&word, control);
        for (std::size_t axis = 0; axis < axis_count; ++axis) {
            const auto& offset = offsets_[axis];
            std::memcpy(data_ + offset.control_word, &word, sizeof(word));
            if (command.position_valid) {
                std::uint32_t position;
                EC_WRITE_S32(&position, command.position[axis]);
                std::memcpy(data_ + offset.target_position, &position, sizeof(position));
                // As in the lab controller, request CSP at switch-on, with the
                // position target already aligned to the measured encoders.
                if (control == switch_on || control == enable_operation) {
                    EC_WRITE_S8(data_ + offset.requested_mode, csp_mode);
                }
            }
            sent_modes_[axis] = EC_READ_S8(data_ + offset.requested_mode);
        }
        ecrt_master_sync_reference_clock(master_.get());
        ecrt_master_sync_slave_clocks(master_.get());
        ecrt_domain_queue(domain_);
        ecrt_master_send(master_.get());
    }

private:
    int register_entry(ec_slave_config_t* slave, std::uint16_t entry)
    {
        const int offset = ecrt_slave_config_reg_pdo_entry(slave, entry, 0, domain_, nullptr);
        require(offset >= 0, "Could not register a servo PDO entry.");
        return offset;
    }

    std::unique_ptr<ec_master_t, decltype(&ecrt_release_master)> master_;
    ec_domain_t* domain_ = nullptr;
    std::uint8_t* data_ = nullptr;
    std::array<ec_slave_config_t*, axis_count> slaves_{};
    std::array<AxisOffsets, axis_count> offsets_{};
    std::array<std::int8_t,axis_count> sent_modes_{};
};

// Raise only the cyclic thread's priority when permitted by the host.
class ThreadPriority {
public:
    ThreadPriority()
    {
        if (pthread_getschedparam(pthread_self(), &policy_, &original_) != 0
                || policy_ == SCHED_FIFO || policy_ == SCHED_RR) {
            return;
        }
        sched_param fifo{};
        fifo.sched_priority = sched_get_priority_min(SCHED_FIFO);
        changed_ = fifo.sched_priority >= 0
            && pthread_setschedparam(pthread_self(), SCHED_FIFO, &fifo) == 0;
    }

    ~ThreadPriority()
    {
        if (changed_) {
            pthread_setschedparam(pthread_self(), policy_, &original_);
        }
    }

private:
    int policy_ = 0;
    sched_param original_{};
    bool changed_ = false;
};

inline bool monotonic_now(std::int64_t& now)
{
    timespec value{};
    if (clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
        return false;
    }
    now = static_cast<std::int64_t>(value.tv_sec) * ns_per_second + value.tv_nsec;
    return true;
}

inline int sleep_until(std::int64_t time, const std::atomic<bool>* stop = nullptr)
{
    const timespec deadline{
        static_cast<time_t>(time / ns_per_second), static_cast<long>(time % ns_per_second)
    };
    int result;
    do {
        result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
    } while (result == EINTR && (!stop || !stop->load(std::memory_order_relaxed)));
    return result;
}

inline bool within_counts(const Frame& a, const Frame& b, std::int64_t limit)
{
    for (std::size_t axis = 0; axis < axis_count; ++axis) {
        const auto delta = static_cast<std::int64_t>(a[axis]) - b[axis];
        if (delta < -limit || delta > limit) {
            return false;
        }
    }
    return true;
}

} // namespace lab3_servo

#endif
