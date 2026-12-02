#pragma once

#include "ICM42688.hpp"
#include "ImuAttitude.hpp"
#include "vqf.hpp"

namespace bsp {

class BoardImu {
public:
    explicit BoardImu(I2C_HandleTypeDef* bus);
    [[nodiscard]] bool initialize();
    void resetFusion();
    // Angle and body angular rate are from one sample. Outputs are in degrees and rad/s.
    [[nodiscard]] bool getEulerAngleGyro(EulerAngles& angle, double gyro_rad_s[3]);

private:
    ICM42688 sensor_;
    VQF fusion_;
};

} // namespace bsp
