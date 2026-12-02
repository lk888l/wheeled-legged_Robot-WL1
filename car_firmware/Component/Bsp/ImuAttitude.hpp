#pragma once

#include <cstdint>

namespace bsp {

// The motion task advances the six-axis estimator once per control period.
inline constexpr std::uint32_t kImuSamplePeriodMs = 10U;

struct EulerAngles {
    double Roll{};  // Body-frame ZYX Euler angles, in degrees.
    double Pitch{};
    double Yaw{};
};

} // namespace bsp
