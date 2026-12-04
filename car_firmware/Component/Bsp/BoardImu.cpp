#include "BoardImu.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace {

// Installed ICM-42688-P: body X (forward), Y (left), Z (up), in sensor axes.
constexpr std::array<int, 3> kBodyAxes{-2, 1, 3};

VQFParams icm42688FusionParameters()
{
    VQFParams params;
    params.tauAcc = 1.0; // seconds
    return params;
}

constexpr bool isRightHanded(std::array<int, 3> axes)
{
    int sign = 1;
    for (auto& axis : axes) {
        if (axis < 0) {
            axis = -axis;
            sign = -sign;
        }
    }
    // XYZ, YZX and ZXY are the three even permutations.
    const bool cyclic = axes[1] == axes[0] % 3 + 1;
    std::sort(axes.begin(), axes.end());
    return axes == std::array{1, 2, 3} && cyclic == (sign > 0);
}

static_assert(isRightHanded(kBodyAxes), "IMU axes must form a right-handed XYZ frame");

std::array<vqf_real_t, 3> toBodyFrame(const std::array<double, 3>& sensor)
{
    std::array<vqf_real_t, 3> body{};
    for (std::size_t i = 0; i < body.size(); ++i) {
        const int axis = kBodyAxes[i];
        body[i] = axis > 0 ? sensor[axis - 1] : -sensor[-axis - 1];
    }
    return body;
}

} // namespace

namespace bsp {

BoardImu::BoardImu(I2C_HandleTypeDef* bus)
    : sensor_(bus), fusion_(icm42688FusionParameters(), kImuSamplePeriodMs / 1000.0)
{}

bool BoardImu::initialize()
{
    if (!sensor_.Init()) {
        return false;
    }
    resetFusion();
    return true;
}

void BoardImu::resetFusion()
{
    fusion_.resetState();
}

bool BoardImu::getEulerAngleGyro(EulerAngles& angle, double gyro_rad_s[3])
{
    std::array<double, 3> sensor_gyro{}, sensor_accel{};
    if (!sensor_.readMotion(sensor_gyro.data(), sensor_accel.data())) {
        return false;
    }
    const auto gyro = toBodyFrame(sensor_gyro);
    const auto accel = toBodyFrame(sensor_accel);
    fusion_.update(gyro.data(), accel.data());

    vqf_real_t q[4];
    fusion_.getQuat6D(q);
    const auto [w, x, y, z] = q;
    constexpr double degrees = 180.0 / std::numbers::pi;
    angle.Roll = degrees * std::atan2(2.0 * (w*x + y*z), w*w - x*x - y*y + z*z);
    angle.Pitch = degrees * std::asin(std::clamp(2.0 * (w*y - x*z), -1.0, 1.0));
    angle.Yaw = degrees * std::atan2(2.0 * (w*z + x*y), w*w + x*x - y*y - z*z);
    std::copy(gyro.begin(), gyro.end(), gyro_rad_s);
    return true;
}

} // namespace bsp
