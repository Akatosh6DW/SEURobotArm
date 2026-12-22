// Offline test of the real PDO state machine. No master or device is opened.
#include "drive_control.h"

#include <cassert>
#include <iostream>
#include <string>

using namespace lab3_servo;

namespace {
struct Fixture {
    DriveControl drive;
    Feedback feedback;
    PanelCommand request;
    Command sent;
    std::uint16_t control = disable_voltage;

    Fixture()
    {
        request.enable = true;
        feedback.mode.fill(csp_mode);
        feedback.actual.fill(500);
        request.target = feedback.actual;
    }

    // Reproduce run_cycles: state changes commit only after a successful send.
    const char* cycle(std::int64_t ms)
    {
        auto next_drive = drive;
        auto command = sent;
        std::uint16_t word = disable_voltage;
        if (auto error = next_drive.observe(feedback, sent)) return error;
        if (auto error = next_drive.prepare(ms * period_ns, feedback, request,
                                           command, word)) return error;
        control = word;
        drive = next_drive;
        sent = command;
        return nullptr;
    }

    void frame(int ms, std::uint16_t status, std::uint16_t expected)
    {
        feedback.status.fill(status);
        assert(!cycle(ms));
        assert(control == expected);
    }
};

void prepare(Fixture& f)
{
    f.frame(0, 0x8040, fault_reset);
    assert(f.drive.report(f.feedback).stage == DriveStage::resetting);
    f.frame(1999, ready_to_switch_on, fault_reset);
    f.frame(2000, ready_to_switch_on, shutdown);
    assert(f.drive.report(f.feedback).stage == DriveStage::preparing);
    f.frame(3999, ready_to_switch_on, shutdown);
    assert(!f.drive.report(f.feedback).ready_id);
    f.frame(4000, 0x0231, shutdown); // manufacturer/voltage bits must not change readiness
    const auto ready = f.drive.report(f.feedback);
    assert(ready.stage == DriveStage::ready && ready.ready_id != 0);
    f.request.confirm_id = ready.ready_id;
}

void lab_sequence()
{
    Fixture f;
    prepare(f);
    f.feedback.actual.fill(600);
    f.frame(4001, ready_to_switch_on, switch_on);
    assert(f.sent.position == f.feedback.actual && !f.sent.enable_sent);
    f.frame(6000, switched_on, switch_on);
    f.feedback.actual.fill(601);
    f.frame(6001, switched_on, enable_operation);
    assert(!f.drive.enabled() && f.sent.enable_sent && f.sent.position == f.feedback.actual);
    f.frame(6002, operation_enabled, enable_operation);
    assert(f.drive.enabled());
    f.request.target = f.feedback.actual;
    f.frame(6003, operation_enabled, enable_operation);
}

void slow_feedback()
{
    Fixture f;
    f.feedback.mode.fill(0);
    f.frame(0, 0x8040, fault_reset);
    for (int ms = 1; ms < 2000; ++ms) f.frame(ms, 0x8040, fault_reset);
    for (int ms = 2000; ms <= 62000; ++ms) f.frame(ms, 0x8040, shutdown);
    const auto sample = f.drive.report(f.feedback);
    assert(sample.stage == DriveStage::preparing && !sample.ready_id);
    assert(sample.status[5] == 0x8040 && sample.modes[1] == 0);
    f.frame(62001, ready_to_switch_on, shutdown);
    f.frame(120000, ready_to_switch_on, shutdown);
    f.request.confirm_id = f.drive.report(f.feedback).ready_id;
    f.frame(120001, ready_to_switch_on, switch_on);
    f.frame(180000, ready_to_switch_on, switch_on);
    f.frame(190000, switched_on, switch_on);
    f.feedback.mode.fill(csp_mode);
    f.frame(190001, switched_on, enable_operation);
    f.frame(250001, switched_on, enable_operation);
    assert(!f.drive.enabled() && f.sent.enable_sent);
    f.frame(250002, operation_enabled, enable_operation);
    assert(f.drive.enabled());
}

void one_axis_late()
{
    Fixture f;
    f.frame(0, 0x8040, fault_reset);
    f.frame(2000, 0x8040, shutdown);
    f.feedback.status.fill(ready_to_switch_on);
    f.feedback.status[2] = 0x8040;
    assert(!f.cycle(50000));
    auto d = f.drive.report(f.feedback);
    assert(d.stage == DriveStage::preparing && d.status[2] == 0x8040);
    assert(!d.ready_id && !f.sent.enable_sent);
    f.frame(50001, ready_to_switch_on, shutdown);
    f.request.confirm_id = f.drive.report(f.feedback).ready_id;
    f.frame(50002, ready_to_switch_on, switch_on);
    f.feedback.mode[4] = 0;
    f.frame(60000, switched_on, switch_on);
    f.feedback.mode[4] = csp_mode;
    f.frame(60001, switched_on, enable_operation);
    f.feedback.status.fill(operation_enabled);
    f.feedback.status[5] = switched_on;
    assert(!f.cycle(70000) && !f.drive.enabled());
    f.frame(70001, operation_enabled, enable_operation);
    assert(f.drive.enabled());
}

void stale_confirmation()
{
    Fixture f;
    prepare(f);
    const auto old = f.request.confirm_id;
    f.frame(4001, 0x8040, shutdown);
    f.frame(4002, ready_to_switch_on, shutdown);
    f.frame(4003, ready_to_switch_on, shutdown);
    assert(old != f.drive.report(f.feedback).ready_id);
    f.request.enable = false;
    f.frame(4004, ready_to_switch_on, disable_voltage);
    f.request.enable = true;
    f.frame(4005, ready_to_switch_on, fault_reset);
    f.frame(6005, ready_to_switch_on, shutdown);
    f.frame(8005, ready_to_switch_on, shutdown);
    f.frame(8006, ready_to_switch_on, shutdown);
    assert(!f.sent.enable_sent);
}

void cancel_before_power()
{
    Fixture f;
    f.frame(0, 0x8040, fault_reset);
    f.request.enable = false;
    f.frame(1400, 0x8040, disable_voltage);
    f.frame(2000, 0x8040, disable_voltage);
    f.request.enable = true;
    f.frame(2100, 0x8040, fault_reset);
    f.frame(4099, 0x8040, fault_reset);
    f.frame(4100, 0x8040, shutdown);
    f.request.enable = false;
    f.frame(50000, 0x8040, disable_voltage);
    f.frame(60000, ready_to_switch_on, disable_voltage);
    Fixture g;
    prepare(g);
    g.frame(4001, ready_to_switch_on, switch_on);
    g.request.confirm_id = 0;
    g.frame(4002, switched_on, disable_voltage);
    assert(!g.drive.enabled() && !g.sent.enable_sent);
}

void cancel_after_power_request()
{
    Fixture f;
    prepare(f);
    f.frame(4001, ready_to_switch_on, switch_on);
    f.frame(6001, switched_on, enable_operation);
    f.request.enable = false;
    f.request.confirm_id = 0;
    f.frame(6002, operation_enabled, switch_on);
    assert(f.drive.report(f.feedback).stage == DriveStage::disabling);
    for (int i = 6003; i < 6102; ++i) f.frame(i, switched_on, switch_on);
    f.frame(6102, switched_on, shutdown);
    for (int i = 6103; i < 6202; ++i) f.frame(i, ready_to_switch_on, shutdown);
    f.frame(6202, ready_to_switch_on, disable_voltage);
    assert(!f.sent.enable_sent && !f.drive.enabled());
    assert(f.drive.report(f.feedback).stage == DriveStage::off);
}

void existing_fault()
{
    Fixture f;
    f.request.enable = false;
    f.frame(0, 0x8008, disable_voltage);
    f.frame(3000, 0x8008, disable_voltage); // never reset on connect
    f.request.enable = true;
    f.frame(3001, 0x8008, fault_reset);
    f.frame(3100, 0x8008, fault_reset);
    f.frame(4300, 0x8040, fault_reset);
    f.frame(5001, 0x8040, shutdown);
    assert(!f.drive.enabled());
    Fixture persistent;
    persistent.frame(0, 0x0008, fault_reset);
    assert(persistent.cycle(2000) && !persistent.sent.enable_sent);
    Fixture reacting;
    reacting.feedback.status.fill(0x000f);
    assert(reacting.cycle(0) && reacting.control == disable_voltage);
}

void new_fault_stops()
{
    Fixture f;
    f.frame(0, 0x8040, fault_reset);
    f.feedback.status[3] = 0x0008;
    assert(f.cycle(1) && !f.sent.enable_sent);
    Fixture g;
    g.frame(0, 0x0008, fault_reset);
    g.frame(1, 0x0040, fault_reset);
    g.feedback.status[4] = 0x0008;
    assert(g.cycle(2));
    Fixture h;
    prepare(h);
    h.feedback.status[5] = 0x0008;
    assert(h.cycle(4001) && !h.sent.enable_sent && !h.drive.enabled());
    Fixture tracking;
    tracking.feedback.following_error = true;
    assert(tracking.cycle(0) && tracking.control == disable_voltage);
}

void trace_sequence()
{
    Fixture f;
    DriveTrace trace;
    DriveRecord record;
    f.frame(0, 0x8040, fault_reset);
    trace.capture(f.drive.report(f.feedback),f.control,period_ns);
    f.feedback.status[1] = 0x8008;
    trace.capture(f.drive.report(f.feedback),f.control,2 * period_ns,true);
    assert(trace.pop(record) && record.control == 0x0080 && !record.failed);
    assert(record.feedback.status[1] == 0x8040 && record.elapsed_ms == 0);
    assert(trace.pop(record) && record.failed && record.feedback.status[1] == 0x8008);
    assert(!trace.pop(record));
    for (int i = 1; i <= 70; ++i) {
        trace.capture(f.drive.report(f.feedback),f.control,2 * period_ns + i * lab_step_ns);
        assert(trace.pop(record) && !record.failed);
    }
}
} // namespace

int main()
{
    lab_sequence();
    slow_feedback();
    one_axis_late();
    stale_confirmation();
    cancel_before_power();
    cancel_after_power_request();
    existing_fault();
    new_fault_stops();
    trace_sequence();
    std::cout << "9 offline drive tests passed\n";
}
