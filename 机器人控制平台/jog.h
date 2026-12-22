#pragma once
#include <array>
#include <atomic>
#include <functional>
#include <vector>

using Frame = std::array<int, 6>;  // Calibrated encoder counts, J1 to J6.
using XYZ = std::array<double, 3>;
