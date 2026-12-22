#pragma once
#include "jog.h"
#include <cstdint>

struct PanelSample {
    Frame actual{};
    bool enabled = false;
    bool io_ready = false;
    std::uint16_t inputs = 0;
    std::uint16_t outputs = 0; // Last transmitted command, not terminal voltage.
};
struct PanelCommand {
    Frame target{};
    bool enable = false;
    std::uint16_t outputs = 0;
};
using PanelTick = std::function<void(const PanelSample&, PanelCommand&)>;
void run_panel_bus(const PanelTick&, const std::atomic<bool>& stop);
