#include "ICM42688.hpp"
#include "test_check.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace {
using Bank = std::array<uint8_t, 128>;
std::array<Bank, 2> regs{};
uint8_t bank{}, id{};
uint16_t hal_address{};
uint32_t now_ms{}, reset_ms{}, enable_ms{};
unsigned reads{}, writes{}, burst_reads{};
int fail_read_reg{}, fail_write_reg{}, ignore_write_reg{};
bool reset_done{};

void reset_registers()
{
    regs = {};
    bank = 0;
    regs[0][0x75] = id;
    regs[0][0x2D] = reset_done ? 0x10 : 0;
    regs[0][0x4C] = 0x30;
    regs[0][0x4F] = regs[0][0x50] = 0x06;
    regs[0][0x52] = 0x11;
    regs[0][0x13] = 0x05;
    regs[1][0x7A] = 0x01; // SPI_AP_4WIRE and reserved fields survive I2C setup.
    regs[1][0x7C] = 0x5F;
}

void attach(uint16_t address)
{
    id = 0x47;
    hal_address = address;
    now_ms = reset_ms = enable_ms = reads = writes = burst_reads = 0;
    fail_read_reg = fail_write_reg = ignore_write_reg = -1;
    reset_done = true;
    reset_registers();
}

void raw(unsigned index, int16_t value)
{
    regs[0][0x1F + 2 * index] = static_cast<uint16_t>(value) >> 8;
    regs[0][0x20 + 2 * index] = static_cast<uint8_t>(value);
}
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef*, uint16_t address, uint16_t reg,
                                   uint16_t address_size, uint8_t* data, uint16_t size,
                                   uint32_t timeout)
{
    CHECK((address == 0xD0 || address == 0xD2) && address_size == I2C_MEMADD_SIZE_8BIT);
    CHECK(timeout <= 5 && now_ms >= 1 && now_ms >= reset_ms + 1);
    ++reads;
    if (address != hal_address) {
        // Simulate an MPU6050 at the other address.
        CHECK(reg == 0x75 && size == 1);
        data[0] = 0x68;
        return HAL_OK;
    }
    if (reg == fail_read_reg) { return HAL_ERROR; }
    if (reg == 0x76) {
        CHECK(size == 1);
        data[0] = bank;
    } else {
        std::copy_n(regs[bank].data() + reg, size, data);
        if (reg == 0x2D && bank == 0) { regs[0][reg] = 0; }
        if (reg == 0x1F && bank == 0 && size == 12) { ++burst_reads; }
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef*, uint16_t address, uint16_t reg,
                                    uint16_t address_size, uint8_t* data, uint16_t size,
                                    uint32_t timeout)
{
    CHECK(address == hal_address && address_size == I2C_MEMADD_SIZE_8BIT && size == 1);
    CHECK(timeout <= 5 && now_ms >= reset_ms + 1);
    ++writes;
    if (reg == fail_write_reg) { return HAL_ERROR; }
    if (reg == ignore_write_reg) { return HAL_OK; }
    if (reg == 0x76) {
        CHECK(*data < regs.size());
        bank = *data;
    } else if (bank == 0 && reg == 0x11 && *data == 1) {
        reset_registers();
        reset_ms = now_ms;
    } else {
        regs[bank][reg] = *data;
        if (bank == 0 && reg == 0x4E && *data == 0x0F) { enable_ms = now_ms; }
    }
    return HAL_OK;
}

void HAL_Delay(uint32_t delay) { now_ms += delay; }

int main()
{
    I2C_HandleTypeDef bus;
    ICM42688 imu(&bus);
    double gyro[3]{}, acc[3]{};
    CHECK(!ICM42688(nullptr).Init() && !imu.readMotion(gyro, acc));
    for (uint16_t address : {0xD0, 0xD2}) {
        attach(address);
        CHECK(imu.Init());
        CHECK(reset_ms > 0 && enable_ms > reset_ms && now_ms >= enable_ms + 45);
        CHECK(bank == 0 && regs[0][0x13] == 9);
        CHECK(regs[1][0x7A] == 1 && regs[1][0x7C] == 0x5C);
        CHECK(regs[0][0x4C] == 0x30 && regs[0][0x4E] == 0x0F);
        CHECK(regs[0][0x4F] == 0x26 && regs[0][0x50] == 0x46 && regs[0][0x52] == 0x11);

        raw(0, -8192); raw(1, 4096); raw(2, 8192);
        raw(3, 3280); raw(4, -1640); raw(5, 820);
        const auto before = reads;
        CHECK(imu.readMotion(gyro, acc) && reads == before + 1 && burst_reads == 1);
        constexpr double radians = 3.14159265358979323846 / 180;
        CHECK(std::abs(acc[0] + 9.80665) < 1e-9 && std::abs(acc[1] - 4.903325) < 1e-9);
        CHECK(std::abs(acc[2] - 9.80665) < 1e-9 && std::abs(gyro[0] - 100 * radians) < 1e-9);
        CHECK(std::abs(gyro[1] + 50 * radians) < 1e-9 && std::abs(gyro[2] - 25 * radians) < 1e-9);

        raw(0, 0); raw(3, 0); raw(5, -32768);
        CHECK(!imu.readMotion(gyro, acc));
        CHECK(acc[0] < -9 && gyro[0] > 1);
        raw(5, 0); fail_read_reg = 0x1F;
        CHECK(!imu.readMotion(gyro, acc) && acc[0] < -9 && gyro[0] > 1);
    }
    attach(0xD0); regs[0][0x75] = 0x68;
    CHECK(!imu.Init() && writes == 0 && !imu.readMotion(gyro, acc));
    attach(0xD0); fail_read_reg = 0x75; CHECK(!imu.Init() && writes == 0);
    attach(0xD0); reset_done = false; CHECK(!imu.Init());
    attach(0xD0); fail_write_reg = 0x11; CHECK(!imu.Init());
    attach(0xD0); fail_write_reg = 0x7C; CHECK(!imu.Init() && bank == 0);
    fail_write_reg = -1; CHECK(imu.Init());
    attach(0xD0); ignore_write_reg = 0x4F; CHECK(!imu.Init());
    attach(0xD0); fail_read_reg = 0x4E; CHECK(!imu.Init() && !imu.readMotion(gyro, acc));
    std::puts("PASS: ICM-42688-P probe, bank setup, timing, SI conversion and failure handling");
}
