#pragma once

#include "panel_bus.h"
#include "servo_bus_internal.h"

namespace lab3_servo {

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
    bool enabled() const { return stage_ == DriveStage::enabled; }

    DriveFeedback report(const Feedback& feedback) const
    {
        DriveFeedback result;
        result.stage = stage_;
        if (stage_ == DriveStage::ready || stage_ == DriveStage::switching
                || stage_ == DriveStage::enabling) {
            result.ready_id = ready_id_;
        }
        result.status = feedback.status;
        result.modes = feedback.mode;
        return result;
    }
    DriveStop stop_sequence() const { return disable_; }

    const char* observe(const Feedback& feedback, const Command& sent)
    {
        if (feedback.following_error)
            return "CSP following error. The enable sequence has been stopped.";
        const unsigned faults = feedback.fault_axes();
        if (stage_ == DriveStage::resetting) {
            // A new fault is not covered by the operator's previous request.
            if (faults & ~reset_faults_) return "A new servo fault occurred during reset.";
            reset_faults_ &= faults;
        } else if (faults && stage_ != DriveStage::off) {
            return "A servo reported a CiA 402 fault. No automatic retry.";
        }
        // A readiness transition belongs to one uninterrupted ready period.
        if (stage_ == DriveStage::ready && !feedback.all_in_state(ready_to_switch_on)) {
            stage_ = DriveStage::preparing;
        }
        if (sent.enable_sent && !disable_.active()) {
            const bool enabled = feedback.all_in_state(operation_enabled);
            if (!feedback.all_csp() || (enable_confirmed_ && !enabled)) {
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
        const bool confirmed = request.confirm_id != 0 && request.confirm_id == ready_id_;
        const bool cancelled = !request.enable ||
            ((stage_ == DriveStage::switching || stage_ == DriveStage::enabling) && !confirmed);
        if (disable_.active() || (cancelled && next.enable_sent)) {
            stage_ = DriveStage::disabling;
            enable_confirmed_ = false;
            if (!disable_.active()) disable_.begin(now);
            control = disable_.advance(now, &feedback);
            if (!disable_.active()) {
                if (!disable_.confirmed()) {
                    return "Servo shutdown sequence could not confirm switched-on and ready-to-switch-on.";
                }
                next.enable_sent = false;
                next.position = feedback.actual;
                stage_ = DriveStage::off;
            }
            return nullptr;
        }

        if (!next.enable_sent) next.position = feedback.actual;
        next.position_valid = true;
        if (cancelled) {
            control = disable_voltage;
            stage_ = DriveStage::off;
            return nullptr;
        }

        // Stage describes the last command actually sent. Never acknowledge
        // a new command with the feedback that preceded its transmission.
        switch (stage_) {
        case DriveStage::off:
            // A fresh, explicit reset-and-prepare request is required after
            // every cancellation. Never reset on connect or from a live move.
            for (const auto status : feedback.status) {
                if ((status & fault_bit) && (status & 0x004f) != fault_bit)
                    return "Drive fault reaction in progress. Wait for a stable fault state.";
            }
            reset_faults_ = feedback.fault_axes();
            stage_ = DriveStage::resetting;
            entered_ = now;
            control = fault_reset;
            break;
        case DriveStage::resetting:
            control = fault_reset; // one continuous high period, one rising edge
            if (now - entered_ >= lab_step_ns) {
                if (feedback.fault_axes())
                    return "Fault still present after 0x0080. Stopped before 0x0006.";
                stage_ = DriveStage::preparing;
                entered_ = now;
                control = shutdown;
            }
            break;
        case DriveStage::preparing:
            control = shutdown;
            if (now - entered_ >= lab_step_ns && feedback.all_in_state(ready_to_switch_on)) {
                ++ready_id_;
                stage_ = DriveStage::ready;
            }
            break;
        case DriveStage::ready:
            control = shutdown;
            if (confirmed && feedback.all_in_state(ready_to_switch_on)) {
                control = switch_on;
                stage_ = DriveStage::switching;
                entered_ = now;
            }
            break;
        case DriveStage::switching:
            control = switch_on;
            if (now - entered_ >= lab_step_ns && feedback.all_in_state(switched_on) && feedback.all_csp()) {
                // Align once more at the transition, then hold this target.
                next.position = feedback.actual;
                next.enable_sent = true;
                control = enable_operation;
                stage_ = DriveStage::enabling;
            }
            break;
        case DriveStage::enabling:
            control = enable_operation;
            if (feedback.all_in_state(operation_enabled) && feedback.all_csp()) {
                stage_ = DriveStage::enabled;
            }
            break;
        case DriveStage::enabled:
            if (!within_counts(request.target, next.position, step_limit)) {
                return "A motion target exceeded the 73-count per-cycle servo limit.";
            }
            if (!within_counts(request.target, feedback.actual, following_limit)) {
                return "A motion target exceeded the servo following-error limit.";
            }
            next.position = request.target;
            control = enable_operation;
            break;
        default:
            return "Unexpected servo transition.";
        }
        return nullptr;
    }

private:
    DriveStop disable_;
    std::int64_t entered_ = 0;
    unsigned reset_faults_ = 0;
    DriveStage stage_ = DriveStage::off;
    std::uint64_t ready_id_ = 0;
    bool enable_confirmed_ = false;
};

} // namespace lab3_servo
