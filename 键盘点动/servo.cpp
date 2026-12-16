#include "servo_bus_internal.h"

namespace {

using namespace lab3_servo;

const char* run_cycles(ServoBus& bus, Command& command, const JogTick& tick,
                       const std::atomic<bool>& stop)
{
    std::int64_t deadline;
    if (!monotonic_now(deadline)) {
        return "Could not start the EtherCAT cycle clock.";
    }
    const auto bus_deadline = deadline + bus_timeout_ns;
    std::int64_t stage_started = 0;
    std::size_t stage = 0;
    bool enable_confirmed = false;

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
        if (!bus.drives_operational()) {
            if (command.position_valid) {
                return "Lost servo EtherCAT OP state or complete PDO working counter.";
            }
            if (now >= bus_deadline) {
                return "Timed out waiting for six EtherCAT drives in OP with a complete working counter.";
            }
            bus.send(disable_voltage, command);
            continue;
        }

        const auto sample = bus.feedback();
        if (sample.fault) {
            return "A servo reported a CiA 402 fault or CSP following error.";
        }
        if (command.enable_sent) {
            const bool enabled = sample.all_in_state(operation_enabled);
            if (!sample.all_csp || (enable_confirmed && !enabled)) {
                return "A servo left CSP mode or the operation-enabled state.";
            }
            enable_confirmed = enabled;
            if (!within_counts(sample.actual, command.position, following_limit)) {
                return "Servo position feedback differs from the last target by more than five degrees.";
            }
        }
        if (!command.position_valid) {
            command.position_valid = true;
            stage_started = now;
        }
        // Seed the first enable command with fresh feedback, then hold it until jogging starts.
        if (!command.enable_sent) {
            command.position = sample.actual;
        }

        std::uint16_t control = enable_operation;
        Frame candidate = command.position;
        if (stage < enable_stage_count) {
            const auto& step = enable_stages[stage];
            control = step.control;
            if (control == enable_operation && !command.enable_sent
                    && (!sample.all_csp || !sample.all_in_state(switched_on))) {
                return "Servos left switched-on CSP before the enable command.";
            }
            const auto elapsed = now - stage_started;
            if (elapsed >= enable_hold_ns && sample.all_in_state(step.expected_state)
                    && (!step.require_csp || sample.all_csp)) {
                ++stage;
                stage_started = now;
            } else if (elapsed >= enable_timeout_ns) {
                return step.timeout_message;
            }
        } else {
            tick(sample.actual, candidate);
            if (!within_counts(candidate, command.position, step_limit)) {
                return "A jog target exceeded the 73-count per-cycle servo limit.";
            }
            if (!within_counts(candidate, sample.actual, following_limit)) {
                return "A jog target exceeded the servo following-error limit.";
            }
        }

        if (stop.load(std::memory_order_relaxed)) {
            break;
        }
        if (!monotonic_now(now) || now - deadline >= max_lateness_ns) {
            return "EtherCAT cycle missed its deadline while preparing servo output.";
        }
        command.position = candidate;
        command.enable_sent = command.enable_sent || control == enable_operation;
        bus.send(control, command);
        // Avoid executing two fast callbacks in succession after a missed slot.
        if (now - deadline >= period_ns) {
            deadline = now;
        }
    }
    return nullptr;
}

bool disable_stage(ServoBus& bus, const Command& command, std::uint16_t control)
{
    std::int64_t now;
    if (!monotonic_now(now)) {
        bus.send(control, command);
        return false;
    }
    const auto earliest = now + disable_hold_ns;
    const auto end = now + disable_timeout_ns;
    const auto expected = control == shutdown ? ready_to_switch_on : switched_on;
    unsigned consecutive = 0;
    do {
        bus.receive(now);
        if (bus.complete_working_counter() && bus.feedback().all_in_state(expected))
            ++consecutive;
        else
            consecutive = 0;
        bus.send(control, command);
        if (now >= earliest && consecutive >= 5) return true;
        if (sleep_until(now + period_ns) != 0 || !monotonic_now(now)) {
            return false;
        }
    } while (now < end);
    return false;
}

bool disable_drives(ServoBus& bus, const Command& command)
{
    if (!command.enable_sent) {
        bus.send(disable_voltage, command);
        return true;
    }
    // Retain the last validated target even when received PDO data is stale.
    disable_stage(bus, command, switch_on);
    return disable_stage(bus, command, shutdown);
}

} // namespace

void run_servo(const JogTick& tick, const std::atomic<bool>& stop)
{
    require(static_cast<bool>(tick), "A jog callback is required.");
    if (stop.load(std::memory_order_relaxed)) {
        return;
    }

    ServoBus bus;
    bus.activate();
    ThreadPriority priority;
    Command command;
    const char* error;
    try {
        error = run_cycles(bus, command, tick, stop);
    } catch (...) {
        disable_drives(bus, command);
        throw;
    }
    const bool disabled = disable_drives(bus, command);
    if (error) {
        throw std::runtime_error(error);
    }
    require(disabled, "Could not confirm that all servos returned to ready-to-switch-on.");
}
