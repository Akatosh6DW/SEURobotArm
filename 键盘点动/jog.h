#ifndef LAB3_KEYBOARD_JOG_H
#define LAB3_KEYBOARD_JOG_H

#include <array>
#include <atomic>
#include <functional>
#include <vector>

using Frame = std::array<int, 6>;  // Absolute encoder counts, axes J1 to J6.
using XYZ = std::array<double, 3>;
using JogTick = std::function<void(const Frame& actual, Frame& target)>;

Frame simulation_start();
XYZ flange_mm(const Frame& position);
constexpr int default_motion_speed_percent = 50;
constexpr double min_cartesian_jog_mm = 0.1;
constexpr double max_cartesian_jog_mm = 20.0;

constexpr bool valid_motion_speed_percent(int percent)
{
    return percent == 25 || percent == 50 || percent == 75 || percent == 100;
}

constexpr bool valid_cartesian_jog_mm(double distance_mm)
{
    return distance_mm >= min_cartesian_jog_mm && distance_mm <= max_cartesian_jog_mm;
}

std::vector<Frame> plan_step(const Frame& start, int axis, int sign,
                             int speed_percent = default_motion_speed_percent);
std::vector<Frame> plan_step_mm(const Frame& start, int axis, int sign, double distance_mm);

// Compatibility with the keyboard CLI's original call.
inline std::vector<Frame> plan_step(const Frame& start, const Frame&, int axis, int sign)
{
    return plan_step(start, axis, sign);
}

void run_servo(const JogTick& tick, const std::atomic<bool>& stop);

#endif
