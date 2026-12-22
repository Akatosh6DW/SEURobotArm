#pragma once
#include "jog.h"
#include <atomic>
#include <cstdint>

enum class DriveStage { simulated, off, resetting, preparing, ready, switching, enabling, enabled, disabling };
enum class SdoState { pending, ok, timeout, error, unavailable, stale };
struct SdoValue {
    SdoState state = SdoState::pending;
    int value = 0; // Valid only for ok. Mode is a signed byte.
    int age_ms = 0;
};
struct AxisReadback {
    SdoValue control, mode, error;
};
struct DriveFeedback {
    std::uint16_t pdo = 0;
    std::array<std::int8_t,6> mode_cmd{};
    std::array<AxisReadback,6> sdo{};
    DriveStage stage = DriveStage::simulated;
    std::uint64_t ready_id = 0;
    std::array<std::uint16_t,6> status{};
    std::array<std::int8_t,6> modes{};
};

struct PanelSample {
    DriveFeedback drive{};
    Frame actual{};
    bool enabled = false;
    bool io_ready = false;
    std::uint16_t inputs = 0;
    std::uint16_t outputs = 0; // Last transmitted command, not terminal voltage.
};
struct PanelCommand {
    Frame target{};
    bool enable = false;
    std::uint64_t confirm_id = 0;
    bool repeat = false; // A contended bus tick must not advance an enable transition.
    std::uint16_t outputs = 0;
};
using PanelTick = std::function<void(const PanelSample&, PanelCommand&)>;
// One cyclic producer, one non-real-time consumer. Each snapshot pairs the
// last transmitted word with an actual subsequent PDO, even on the fault path.
struct DriveRecord {
    DriveFeedback feedback{};
    std::uint16_t control = 0;
    std::int64_t elapsed_ms = 0;
    bool failed = false;
};

class DriveTrace {
public:
    void capture(const DriveFeedback& feedback, std::uint16_t control,
                 std::int64_t now, bool failed = false)
    {
        const auto stage = feedback.stage;
        const bool edge = stage != previous_ || control != previous_control_;
        const bool waiting = stage == DriveStage::resetting || stage == DriveStage::preparing ||
                             stage == DriveStage::switching || stage == DriveStage::enabling;
        // A stage can be shorter than a mailbox transfer. Always print its
        // entry, then the first control-word batch and the first full batch.
        bool controls = true, complete = true;
        for (const auto& axis : feedback.sdo) {
            controls &= axis.control.state != SdoState::pending;
            complete &= axis.mode.state != SdoState::pending && axis.error.state != SdoState::pending;
        }
        const unsigned progress = !controls ? 0u : complete ? 2u : 1u;
        if (!failed && !edge && progress <= logged_ && (!waiting || now - last_ < 2000000000LL)) return;
        const auto head = head_.load(std::memory_order_relaxed);
        const unsigned next = (head + 1) % records_.size();
        if (next == tail_.load(std::memory_order_acquire)) return;
        if (previous_ == DriveStage::simulated || (edge && stage == DriveStage::resetting))
            start_ = now;
        auto& item = records_[head];
        item.feedback = feedback;
        item.control = control;
        item.elapsed_ms = (now - start_) / 1000000;
        item.failed = failed;
        logged_ = progress;
        last_ = now;
        previous_ = stage;
        previous_control_ = control;
        head_.store(next, std::memory_order_release);
    }

    bool pop(DriveRecord& record)
    {
        const auto tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) return false;
        record = records_[tail];
        tail_.store((tail + 1) % records_.size(), std::memory_order_release);
        return true;
    }

private:
    std::array<DriveRecord, 32> records_{};
    std::atomic<unsigned> head_{0}, tail_{0};
    DriveStage previous_ = DriveStage::simulated;
    std::uint16_t previous_control_ = 0;
    unsigned logged_ = 0;
    std::int64_t start_ = 0, last_ = 0;
};

void run_panel_bus(const PanelTick&, const std::atomic<bool>& stop, DriveTrace& trace);
