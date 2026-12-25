// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Host tests for ICM-20948 hardware FIFO driver (DS-000189 rev 1.3 §8.19,
// §8.33-8.39) linking the real src/drivers/icm20948.cpp against a register-
// level fake of i2c_master with a simulated FIFO ring buffer.

#include <gtest/gtest.h>
#include <stdint.h>
#include <string.h>

#include <deque>
#include <vector>

#include "drivers/i2c_master.h"
#include "drivers/icm20948.h"
#include "drivers/icm20948_regs.h"
#include "rocketchip/board.h"
#include "rocketchip/i2c_strap.h"

namespace {

constexpr uint8_t kBankSel    = 0x7F;
constexpr uint8_t kUserCtrl   = 0x03;
constexpr uint8_t kPwrMgmt1   = 0x06;
constexpr uint8_t kIntPinCfg  = 0x0F;
constexpr uint8_t kIntStatus2 = 0x1B;
constexpr uint8_t kFifoEn1    = 0x66;
constexpr uint8_t kFifoEn2    = 0x67;
constexpr uint8_t kFifoRst    = 0x68;
constexpr uint8_t kFifoMode   = 0x69;
constexpr uint8_t kFifoCountH = 0x70;
constexpr uint8_t kFifoRw     = 0x72;
constexpr uint8_t kI2cIfDis   = 0x10;
constexpr uint8_t kFifoEnBit  = 0x40;
constexpr uint8_t kBypassEn   = 0x02;
constexpr uint8_t kAkWia2     = 0x01;
constexpr int kNack           = -1;

struct FakeFifoBus {
    uint8_t icm[4][128];
    uint8_t ak[64];
    uint8_t bank;
    std::deque<uint8_t> fifo;
    size_t max_burst_read;
    bool i2c_if_dis_ever_written;

    void reset() {
        memset(icm, 0, sizeof(icm));
        memset(ak, 0, sizeof(ak));
        bank = 0;
        fifo.clear();
        max_burst_read = 0;
        i2c_if_dis_ever_written = false;
        icm[0][0x00] = kIcm20948WhoAmI;
        icm[0][kPwrMgmt1] = 0x41;
        ak[kAkWia2] = kAk09916WhoAmI;
    }

    void push_frame(const icm20948_raw_t& f) {
        auto push_i16 = [this](int16_t v) {
            const uint16_t u = static_cast<uint16_t>(v);
            fifo.push_back(static_cast<uint8_t>(u >> 8));
            fifo.push_back(static_cast<uint8_t>(u & 0xFFU));
        };
        for (int i = 0; i < 3; ++i) {
            push_i16(f.accel[i]);
        }
        for (int i = 0; i < 3; ++i) {
            push_i16(f.gyro[i]);
        }
        push_i16(f.temp);
    }

    bool ak_visible() const { return (icm[0][kIntPinCfg] & kBypassEn) != 0U; }
};

FakeFifoBus g_bus;

}  // namespace

int i2c_master_write_reg(uint8_t addr, uint8_t reg, uint8_t value, uint32_t /*timeout_us*/) {
    if (addr == kI2cAddrIcm20948) {
        if (reg == kBankSel) {
            g_bus.bank = static_cast<uint8_t>((value >> 4) & 0x03U);
            return 0;
        }
        if (g_bus.bank == 0 && reg == kUserCtrl && (value & kI2cIfDis) != 0U) {
            g_bus.i2c_if_dis_ever_written = true;
        }
        g_bus.icm[g_bus.bank][reg & 0x7FU] = value;
        if (g_bus.bank == 0 && reg == kFifoRst && (value & 0x1FU) != 0U) {
            g_bus.fifo.clear();
        }
        return 0;
    }
    if (addr == kI2cAddrAk09916 && g_bus.ak_visible()) {
        g_bus.ak[reg & 0x3FU] = value;
        return 0;
    }
    return kNack;
}

int i2c_master_read_regs(uint8_t addr, uint8_t reg, uint8_t* data, size_t len,
                         uint32_t /*timeout_us*/) {
    if (addr == kI2cAddrIcm20948) {
        if (g_bus.bank == 0 && reg == kFifoCountH && len == 2U) {
            const uint16_t n = static_cast<uint16_t>(g_bus.fifo.size() & 0x1FFFU);
            data[0] = static_cast<uint8_t>((n >> 8) & 0x1FU);
            data[1] = static_cast<uint8_t>(n & 0xFFU);
            return 2;
        }
        if (g_bus.bank == 0 && reg == kFifoRw) {
            if (len > g_bus.max_burst_read) {
                g_bus.max_burst_read = len;
            }
            for (size_t i = 0; i < len; ++i) {
                data[i] = g_bus.fifo.empty() ? 0U : g_bus.fifo.front();
                if (!g_bus.fifo.empty()) {
                    g_bus.fifo.pop_front();
                }
            }
            return static_cast<int>(len);
        }
        if (g_bus.bank == 0 && reg == kIntStatus2 && len == 1U) {
            data[0] = g_bus.icm[0][kIntStatus2];
            g_bus.icm[0][kIntStatus2] = 0U;  // Read-to-clear (§8.19)
            return 1;
        }
        for (size_t i = 0; i < len; ++i) {
            data[i] = g_bus.icm[g_bus.bank][(reg + i) & 0x7FU];
        }
        return static_cast<int>(len);
    }
    if (addr == kI2cAddrAk09916 && g_bus.ak_visible()) {
        for (size_t i = 0; i < len; ++i) {
            data[i] = g_bus.ak[(reg + i) & 0x3FU];
        }
        return static_cast<int>(len);
    }
    return kNack;
}

int i2c_master_read_reg(uint8_t addr, uint8_t reg, uint8_t* value, uint32_t timeout_us) {
    return (i2c_master_read_regs(addr, reg, value, 1U, timeout_us) == 1) ? 0 : kNack;
}

class Icm20948FifoTest : public ::testing::Test {
protected:
    void SetUp() override {
        g_bus.reset();
        ASSERT_TRUE(icm20948_init(&dev_, kIcm20948AddrDefault));
        ASSERT_TRUE(dev_.mag_initialized);
    }
    icm20948_t dev_{};
};

TEST_F(Icm20948FifoTest, EnableConfiguresDs000189RegistersAndPreservesBypass) {
    ASSERT_TRUE(icm20948_fifo_enable(&dev_));
    EXPECT_TRUE(dev_.fifo_enabled);
    EXPECT_EQ(g_bus.icm[0][kFifoEn1], 0x00U);
    EXPECT_EQ(g_bus.icm[0][kFifoEn2], icm20948_regs::kFifoEn2AccelGyroTemp);
    EXPECT_EQ(g_bus.icm[0][kFifoMode], icm20948_regs::kFifoModeStream);
    EXPECT_EQ(g_bus.icm[0][kUserCtrl], kFifoEnBit);
    EXPECT_FALSE(g_bus.i2c_if_dis_ever_written);
    EXPECT_TRUE(g_bus.ak_visible());
}

TEST_F(Icm20948FifoTest, DrainParsesBigEndianFramesWithBoundedBursts) {
    ASSERT_TRUE(icm20948_fifo_enable(&dev_));

    // Push 6 frames (84 bytes); drain cap is 4 frames/call with <=28 B I2C bursts.
    for (int i = 0; i < 6; ++i) {
        icm20948_raw_t f{
            {static_cast<int16_t>(100 + i), static_cast<int16_t>(-200 - i), static_cast<int16_t>(2048 + i)},
            {static_cast<int16_t>(10 + i), static_cast<int16_t>(-20 - i), static_cast<int16_t>(30 + i)},
            static_cast<int16_t>(1000 + i),
        };
        g_bus.push_frame(f);
    }
    // Add 5 partial bytes to verify partial frames are never consumed!
    for (int i = 0; i < 5; ++i) {
        g_bus.fifo.push_back(0xAAU);
    }

    icm20948_raw_t out[8]{};
    uint8_t n = 0;
    bool ovf = false;
    ASSERT_TRUE(icm20948_fifo_drain(&dev_, out, 8U, &n, &ovf));
    EXPECT_FALSE(ovf);
    EXPECT_EQ(n, kIcm20948FifoMaxFramesPerDrain);  // 4 frames
    EXPECT_LE(g_bus.max_burst_read,
              static_cast<size_t>(kIcm20948FifoBurstFrames * kIcm20948FifoFrameBytes));
    EXPECT_EQ(out[0].accel[0], 100);
    EXPECT_EQ(out[0].accel[1], -200);
    EXPECT_EQ(out[0].accel[2], 2048);
    EXPECT_EQ(out[0].gyro[2], 30);
    EXPECT_EQ(out[0].temp, 1000);
    EXPECT_EQ(out[3].accel[0], 103);

    // Second drain consumes remaining 2 complete frames, leaving the 5 partial bytes.
    ASSERT_TRUE(icm20948_fifo_drain(&dev_, out, 8U, &n, &ovf));
    EXPECT_FALSE(ovf);
    EXPECT_EQ(n, 2U);
    EXPECT_EQ(out[0].accel[0], 104);
    EXPECT_EQ(out[1].accel[0], 105);
    EXPECT_EQ(g_bus.fifo.size(), 5U);
}

TEST_F(Icm20948FifoTest, OverflowResetsFifoAndFlagsCaller) {
    ASSERT_TRUE(icm20948_fifo_enable(&dev_));
    g_bus.push_frame({{1, 2, 3}, {4, 5, 6}, 7});
    g_bus.icm[0][kIntStatus2] = 0x01U;  // Simulate hardware FIFO overflow

    icm20948_raw_t out[4]{};
    uint8_t n = 99U;
    bool ovf = false;
    ASSERT_TRUE(icm20948_fifo_drain(&dev_, out, 4U, &n, &ovf));
    EXPECT_TRUE(ovf);
    EXPECT_EQ(n, 0U);
    EXPECT_TRUE(g_bus.fifo.empty());
}

TEST_F(Icm20948FifoTest, ReinitRestoresConfigAndFifoWithoutI2cIfDis) {
    icm20948_config_t cfg{};
    cfg.accel_fs = ICM20948_ACCEL_FS_16G;
    cfg.gyro_fs = ICM20948_GYRO_FS_2000DPS;
    cfg.gyro_dlpf_enable = true;
    cfg.gyro_dlpfcfg = icm20948_regs::kFlightDlpfCfg;
    cfg.accel_dlpf_enable = true;
    cfg.accel_dlpfcfg = icm20948_regs::kFlightDlpfCfg;
    cfg.gyro_smplrt_div = icm20948_regs::kFlightSmplrtDiv;
    cfg.accel_smplrt_div = icm20948_regs::kFlightSmplrtDiv;
    ASSERT_TRUE(icm20948_apply_config(&dev_, &cfg));
    ASSERT_TRUE(icm20948_fifo_enable(&dev_));

    // Simulate power glitch wiping chip registers
    g_bus.reset();
    ASSERT_TRUE(icm20948_reinit(&dev_));
    EXPECT_EQ(g_bus.icm[0][kUserCtrl], kFifoEnBit);
    EXPECT_EQ(g_bus.icm[0][kFifoEn2], icm20948_regs::kFifoEn2AccelGyroTemp);
    EXPECT_EQ(g_bus.icm[2][0x00], icm20948_regs::kFlightSmplrtDiv);
    EXPECT_FALSE(g_bus.i2c_if_dis_ever_written);
    EXPECT_TRUE(g_bus.ak_visible());
}
