#include "ICM42688.hpp"
#include <limits>
#include <numbers>

namespace {
// DS-000347, sections 12.3 and 13–15.
constexpr uint8_t device_config = 0x11;
constexpr uint8_t drive_config = 0x13;
constexpr uint8_t accel_data_x1 = 0x1F;
constexpr uint8_t int_status = 0x2D;
constexpr uint8_t intf_config0 = 0x4C;
constexpr uint8_t pwr_mgmt0 = 0x4E;
constexpr uint8_t gyro_config0 = 0x4F;
constexpr uint8_t accel_config0 = 0x50;
constexpr uint8_t gyro_accel_config0 = 0x52;
constexpr uint8_t who_am_i = 0x75;
constexpr uint8_t reg_bank_sel = 0x76;
constexpr uint8_t intf_config4_bank1 = 0x7A;
constexpr uint8_t intf_config6_bank1 = 0x7C;
constexpr uint8_t device_id = 0x47;
constexpr uint8_t reset_done = 0x10;
constexpr uint32_t io_timeout_ms = 5;

// Nominal sensitivities in DS-000347 tables 1 and 2, for ±1000 deg/s and ±4 g.
constexpr uint8_t gyro_fs_1000_dps = 1U << 5;
constexpr double gyro_rad_s_per_lsb = (std::numbers::pi / 180.0) / 32.8;
constexpr uint8_t accel_fs_4g = 2U << 5;
constexpr double accel_m_s2_per_lsb = 9.80665 / 8192.0;
constexpr uint8_t range_and_odr_mask = 0xEF;
constexpr uint8_t odr_1_khz = 0x06;
constexpr uint8_t both_low_noise = 0x0F;
}

bool ICM42688::read(uint8_t reg, uint8_t* data, uint16_t size) const
{
    return HAL_I2C_Mem_Read(bus_, hal_address_, reg, I2C_MEMADD_SIZE_8BIT,
                            data, size, io_timeout_ms) == HAL_OK;
}

bool ICM42688::write(uint8_t reg, uint8_t value) const
{
    return HAL_I2C_Mem_Write(bus_, hal_address_, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1, io_timeout_ms) == HAL_OK;
}

bool ICM42688::updateBits(uint8_t reg, uint8_t mask, uint8_t value) const
{
    uint8_t current{};
    if (!read(reg, &current, 1)) { return false; }
    const auto updated = static_cast<uint8_t>((current & ~mask) | value);
    if (current == updated) { return true; }
    return write(reg, updated) && read(reg, &current, 1) && (current & mask) == value;
}

bool ICM42688::configureI2c() const
{
    // Section 12.3 specifies both pad slew fields, plus legacy I2C bus mode
    // with I3C_EN set and both I3C SDR/DDR transfers disabled.
    if (!updateBits(drive_config, 0x3F, 0x09)) { return false; }
    const bool configured = updateBits(reg_bank_sel, 0x07, 1) &&
        updateBits(intf_config4_bank1, 0x40, 0) &&
        updateBits(intf_config6_bank1, 0x13, 0x10);
    // Restore the bank even if a bank-1 transfer fails, so Init can be retried.
    const bool bank_zero = updateBits(reg_bank_sel, 0x07, 0);
    return configured && bank_zero;
}

bool ICM42688::Init()
{
    initialized_ = false;
    if (bus_ == nullptr) { return false; }
    HAL_Delay(1); // Power-on to first register access.
    constexpr uint8_t addresses[] = {0x68, 0x69};
    bool found = false;
    for (const auto address : addresses) {
        hal_address_ = static_cast<uint16_t>(address << 1);
        uint8_t id{};
        if (read(who_am_i, &id, 1) && id == device_id) {
            found = true;
            break;
        }
    }
    if (!found || !write(device_config, 0x01)) { return false; }
    HAL_Delay(2); // Soft reset requires at least 1 ms before the next access.
    uint8_t status{};
    if (!read(int_status, &status, 1) || !(status & reset_done) || !configureI2c()) {
        return false;
    }
    // Big-endian data, reserved -32768 invalid marker. Both sensors at 1 kHz,
    // UI filter bandwidth ODR/4. The control task consumes these at 100 Hz.
    if (!updateBits(intf_config0, 0x90, 0x10) ||
        !updateBits(gyro_config0, range_and_odr_mask, gyro_fs_1000_dps | odr_1_khz) ||
        !updateBits(accel_config0, range_and_odr_mask, accel_fs_4g | odr_1_khz) ||
        !updateBits(gyro_accel_config0, 0xFF, 0x11) ||
        !write(pwr_mgmt0, both_low_noise)) {
        return false;
    }
    // Low-noise enable must be followed by 200 us without writes. Allow the
    // gyro to start and satisfy its minimum 45 ms on-time before returning.
    HAL_Delay(45);
    uint8_t power{};
    initialized_ = read(pwr_mgmt0, &power, 1) && (power & both_low_noise) == both_low_noise;
    return initialized_;
}

bool ICM42688::readMotion(double gyro_rad_s[3], double accel_m_s2[3]) const
{
    uint8_t bytes[12];
    if (!initialized_ || !read(accel_data_x1, bytes, sizeof(bytes))) { return false; }
    // The UI registers hold six consecutive big-endian, signed 16-bit values.
    int16_t axes[6];
    for (unsigned i = 0; i < 6; ++i) {
        axes[i] = static_cast<int16_t>((bytes[2 * i] << 8) | bytes[2 * i + 1]);
        if (axes[i] == std::numeric_limits<int16_t>::min()) { return false; }
    }
    for (unsigned i = 0; i < 3; ++i) {
        accel_m_s2[i] = axes[i] * accel_m_s2_per_lsb;
        gyro_rad_s[i] = axes[i + 3] * gyro_rad_s_per_lsb;
    }
    return true;
}
