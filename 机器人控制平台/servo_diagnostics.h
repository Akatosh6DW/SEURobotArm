#pragma once

#include "panel_bus.h"
#include "ecrt.h"
#include <array>
#include <cstdint>

namespace lab3_servo {

// Diagnostics only. Calls from the PDO thread issue at most one asynchronous
// operation per tick. Never wait, allocate, retry a busy handle or write an SDO.
class ServoDiagnostics {
    static constexpr std::int64_t ms = 1000000;
    static constexpr std::int64_t read_limit = 350 * ms;
    static constexpr std::int64_t stale_after = 1500 * ms;
    enum { axes = 6, fields = 3 };
    struct Slot {
        ec_sdo_request_t* request = nullptr;
        SdoState state = SdoState::pending;
        int value = 0;
        std::int64_t due = 0, started = 0, received = 0;
        std::uint64_t generation = 0;
        bool busy = false;

        SdoValue sample(std::int64_t now) const
        {
            SdoValue out;
            out.state = state;
            if (state == SdoState::ok) {
                if (now - received > stale_after) out.state = SdoState::stale;
                else {
                    out.value = value;
                    out.age_ms = int((now - received) / ms);
                }
            }
            return out;
        }
    };

public:
    // Called only before ecrt_master_activate. The master owns these requests.
    void configure(std::size_t axis, ec_slave_config_t* config)
    {
        const std::uint16_t indices[] = {0x6040, 0x6060, 0x603f};
        for (int i = 0; i < fields; ++i) {
            auto& s = slots_[i * axes + axis];
            s.request = ecrt_slave_config_create_sdo_request(config, indices[i], 0, i == 1 ? 1 : 2);
            if (s.request) ecrt_sdo_request_timeout(s.request, 400);
        }
    }

    void poll(std::int64_t now, DriveFeedback& d, bool allow_new = true)
    {
        if (!generation_ || stage_ != d.stage || control_ != d.pdo || modes_ != d.mode_cmd) {
            ++generation_;
            stage_ = d.stage;
            control_ = d.pdo;
            modes_ = d.mode_cmd;
            cursor_ = 0;
            for (std::size_t ix = 0; ix < slots_.size(); ++ix) {
                auto& s = slots_[ix];
                s.state = s.request ? SdoState::pending : SdoState::unavailable;
                s.due = now + (ix / axes) * 60 * ms;
                // Leave outstanding requests alive. Replies from earlier
                // stages (even with the same word) are drained and discarded.
            }
        }
        service(cursor_, now, allow_new);
        cursor_ = (cursor_ + 1) % slots_.size();
        for (int axis = 0; axis < axes; ++axis) {
            auto& result = d.sdo[axis];
            result.control = slots_[axis].sample(now);
            result.mode = slots_[axes + axis].sample(now);
            result.error = slots_[2*axes + axis].sample(now);
        }
    }

private:
    void service(std::size_t ix, std::int64_t now, bool allow_new)
    {
        auto& s = slots_[ix];
        if (!s.request) return;
        const int field = int(ix / axes);
        if (!s.busy) {
            if (!allow_new || now < s.due) return;
            s.generation = generation_;
            s.started = now;
            s.busy = true;
            ecrt_sdo_request_read(s.request);
            return;
        }

        const auto state = ecrt_sdo_request_state(s.request);
        const bool late = now - s.started >= read_limit;
        if (state == EC_REQUEST_BUSY) {
            if (late) s.state = s.generation == generation_ ? SdoState::timeout : SdoState::stale;
            return; // only a terminal request state permits reusing the handle
        }
        s.busy = false;
        if (s.generation != generation_) {
            s.state = SdoState::pending;
            return;
        }
        s.due = now + 2000 * ms;
        if (late) {
            s.state = SdoState::timeout;
            return;
        }
        if (state != EC_REQUEST_SUCCESS ||
                ecrt_sdo_request_data_size(s.request) != (field == 1 ? 1u : 2u)) {
            s.state = SdoState::error;
            return;
        }
        const auto* bytes = ecrt_sdo_request_data(s.request);
        if (!bytes) {
            s.state = SdoState::error;
            return;
        }
        s.value = field == 1 ? int(EC_READ_S8(bytes)) : int(EC_READ_U16(bytes));
        s.received = now;
        s.state = SdoState::ok;
        s.due = now + (field == 0 ? 500 : 1000) * ms;
    }

    std::array<Slot, axes * fields> slots_{};
    std::size_t cursor_ = 0;
    std::uint64_t generation_ = 0;
    DriveStage stage_ = DriveStage::simulated;
    std::uint16_t control_ = 0;
    std::array<std::int8_t,axes> modes_{};
};

} // namespace lab3_servo
