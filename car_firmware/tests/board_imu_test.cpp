#include "BoardImu.hpp"
#include "ICM42688.hpp"
#include "test_check.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace {
constexpr double radians = std::numbers::pi / 180.0;
constexpr double gravity = 9.80665;
bool init_ok = true;
bool read_ok = true;
std::array<double, 3> sample_gyro{};
std::array<double, 3> sample_accel{0.0, 0.0, gravity};
}

// Supply physical samples at the driver's real API, keeping board axes, units
// and VQF in the test. Register transactions are covered by icm42688_driver_test.
bool ICM42688::Init()
{
    return init_ok;
}

bool ICM42688::readMotion(double gyro[3], double accel[3]) const
{
    if (!read_ok) {
        return false;
    }
    std::copy(sample_gyro.begin(), sample_gyro.end(), gyro);
    std::copy(sample_accel.begin(), sample_accel.end(), accel);
    return true;
}

int main()
{
    I2C_HandleTypeDef bus{};
    bsp::BoardImu imu(&bus);
    init_ok = false;
    CHECK(!imu.initialize());
    init_ok = true;
    CHECK(imu.initialize());

    bsp::EulerAngles angles{};
    double gyro[3]{};
    const double roll = 19.0 * radians;
    const double pitch = -31.0 * radians;
    sample_accel = {-gravity * std::sin(pitch),
                    gravity * std::sin(roll) * std::cos(pitch),
                    gravity * std::cos(roll) * std::cos(pitch)};
    CHECK(imu.getEulerAngleGyro(angles, gyro));
    CHECK(std::abs(angles.Roll - 19.0) < 0.02);
    CHECK(std::abs(angles.Pitch + 31.0) < 0.02);
    sample_gyro = {0.23, -0.52, 0.76};
    CHECK(imu.getEulerAngleGyro(angles, gyro));
    for (unsigned axis = 0; axis < 3; ++axis) {
        CHECK(std::abs(gyro[axis] - sample_gyro[axis]) < 1e-6);
    }

    // Half a second of rotation about the upright Z axis at 90 degrees/s.
    imu.resetFusion();
    sample_accel = {0.0, 0.0, gravity};
    sample_gyro = {0.0, 0.0, 90.0 * radians};
    for (unsigned i = 0; i < 50; ++i) {
        CHECK(imu.getEulerAngleGyro(angles, gyro));
    }
    CHECK(std::abs(angles.Yaw - 45.0) < 0.02);

    const auto last = angles;
    gyro[0] = 17.0;
    gyro[1] = -11.0;
    gyro[2] = 28.0;
    read_ok = false;
    for (unsigned i = 0; i < 10; ++i) {
        CHECK(!imu.getEulerAngleGyro(angles, gyro));
    }
    CHECK(angles.Roll == last.Roll && angles.Pitch == last.Pitch && angles.Yaw == last.Yaw);
    CHECK(gyro[0] == 17.0 && gyro[1] == -11.0 && gyro[2] == 28.0);
    read_ok = true;
    CHECK(imu.getEulerAngleGyro(angles, gyro));
    CHECK(std::abs(angles.Yaw - 45.9) < 0.02);

    imu.resetFusion();
    sample_gyro = {};
    CHECK(imu.getEulerAngleGyro(angles, gyro));
    CHECK(std::abs(angles.Yaw) < 0.02);
    CHECK(std::abs(angles.Pitch) < 0.02 && std::abs(angles.Roll) < 0.02);
}
