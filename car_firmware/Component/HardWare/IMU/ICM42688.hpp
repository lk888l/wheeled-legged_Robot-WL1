#pragma once

#include "main.h"
#include <cstdint>

// TDK InvenSense ICM-42688-P on I2C, with AP_CS tied to VDDIO.
class ICM42688 {
public:
    explicit ICM42688(I2C_HandleTypeDef* bus) : bus_(bus) {}
    bool Init();

    // Both vectors are in sensor XYZ order. On failure neither output changes.
    bool readMotion(double gyro_rad_s[3], double accel_m_s2[3]) const;

private:
    bool read(uint8_t reg, uint8_t* data, uint16_t size) const;
    bool write(uint8_t reg, uint8_t value) const;
    bool updateBits(uint8_t reg, uint8_t mask, uint8_t value) const;
    bool configureI2c() const;

    I2C_HandleTypeDef* bus_;
    uint16_t hal_address_ = 0;
    bool initialized_ = false;
};
