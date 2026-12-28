// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// ICM-20948 driver. Bypass mag at 0x0C (ArduPilot Invensensev2).
// Prior Art: DS-000189; AKD09916; SparkFun bank cache.

#include "icm20948.h"
#include "drivers/icm20948_fs.h"
#include "i2c_master.h"
#include "drivers/i2c_timing.h"
#include "rocketchip/board.h"
#include "icm20948_regs.h"
#include "pico/time.h"
#include <string.h>

constexpr uint8_t kRegBankSel = 0x7F;
// IMU-specific transfer budget from the pack (Council 2026-11-21): ~2 ms,
// not the 50 ms GPS default. At least 4x the longest transfer's clock time
// at the shared bus speed, so a slower kI2cMasterFreqHz fails the build.
constexpr uint32_t kXferUs = board::kImuI2cTimeoutUs;
static_assert(kXferUs >= 4U * i2c_bytes_time_us(kIcm20948LongestXferBytes,
                                                kI2cMasterFreqHz),
              "board::kImuI2cTimeoutUs too small for the IMU burst at this I2C speed");
static_assert(kXferUs < kI2cMasterDefaultTimeoutUs,
              "IMU budget should be tighter than the GPS-sized default");
constexpr uint32_t kResetSettleMs = 100;  // DS-000189 start-up 11-100 ms
constexpr uint32_t kWakeSettleMs = 50;
constexpr uint32_t kStepDelayMs = 10;
constexpr uint8_t kImuBurst = kIcm20948ImuBurstBytes;
constexpr uint8_t kMagBurst = 9;
constexpr uint8_t kMagDivider = 10;
constexpr uint8_t kUnknownBank = 0xFF;
constexpr uint8_t kFsSelMask = 0xF9;  // clear ACCEL/GYRO_FS_SEL bits [2:1]
constexpr uint8_t kFsSelShift = 1;
constexpr uint8_t kFsSelField = 0x03U;
// I2C ACK is not proof a bank-2 write took. POR is ACCEL_FS=0 ±2g /
// 16384 LSB/g (DS-000189 Table 2). A stuck POR read with the pack's
// scale would report the wrong |A| at rest and ESKF refuses stationary
// init, so the write is verified and the scale is loaded from the chip's
// readback. Same retry class as kMagWiaTries.
constexpr uint8_t kFsWriteTries = 5;
constexpr uint8_t kMagWiaTries = 10;
constexpr uint8_t kPwrMgmt2On = 0x00;
constexpr float kTempSensitivity = 333.87F;  // DS-000189
constexpr float kTempOffset = 21.0F;         // DS-000189
constexpr float kMagScale = 0.15F;           // AKD09916 0.15 uT/LSB

// Full scale from the board pack (Council 2026-11-21: ±16 g / ±2000 dps).
static_assert(icm20948_fs::accel_range_valid(board::kImuAccelRangeG),
              "board::kImuAccelRangeG must be 2, 4, 8 or 16");
static_assert(icm20948_fs::gyro_range_valid(board::kImuGyroRangeDps),
              "board::kImuGyroRangeDps must be 250, 500, 1000 or 2000");
constexpr icm20948_accel_fs_t kAccelFs =
    icm20948_fs::accel_fs_from_range(board::kImuAccelRangeG);
constexpr icm20948_gyro_fs_t kGyroFs =
    icm20948_fs::gyro_fs_from_range(board::kImuGyroRangeDps);

namespace bank0 {
    constexpr uint8_t kWhoAmI     = 0x00;
    constexpr uint8_t kUserCtrl   = 0x03;
    constexpr uint8_t kPwrMgmt1   = 0x06;
    constexpr uint8_t kPwrMgmt2   = 0x07;
    constexpr uint8_t kIntPinCfg  = 0x0F;
    constexpr uint8_t kIntEnable1 = 0x11;
    constexpr uint8_t kIntStatus1 = 0x1A;
    constexpr uint8_t kIntStatus2 = 0x1B;  // DS-000189 §8.19 FIFO_OVERFLOW_INT
    constexpr uint8_t kAccelXoutH = 0x2D;
    constexpr uint8_t kFifoEn1    = 0x66;  // DS-000189 §8.33
    constexpr uint8_t kFifoEn2    = 0x67;  // DS-000189 §8.34
    constexpr uint8_t kFifoRst    = 0x68;  // DS-000189 §8.35
    constexpr uint8_t kFifoMode   = 0x69;  // DS-000189 §8.36
    constexpr uint8_t kFifoCountH = 0x70;  // DS-000189 §8.37
    constexpr uint8_t kFifoRw     = 0x72;  // DS-000189 §8.39
}  // namespace bank0

namespace bank2 {
    constexpr uint8_t kGyroSmplrtDiv = 0x00;
    constexpr uint8_t kGyroConfig1   = 0x01;
    constexpr uint8_t kAccelSmplrtDiv1 = 0x10;
    constexpr uint8_t kAccelSmplrtDiv2 = 0x11;
    constexpr uint8_t kAccelConfig   = 0x14;
}  // namespace bank2

namespace bit {
    constexpr uint8_t kDeviceReset = (1U << 7);
    constexpr uint8_t kClkselAuto  = 0x01;
    constexpr uint8_t kFifoEn      = static_cast<uint8_t>(1U << 6U);  // USER_CTRL.FIFO_EN (§8.4)
    constexpr uint8_t kI2cMstEn    = (1U << 5);
    constexpr uint8_t kI2cIfDis    = (1U << 4);
    constexpr uint8_t kI2cMstRst   = (1U << 1);
    constexpr uint8_t kBypassEn    = (1U << 1);
    constexpr uint8_t kRawData0Rdy = (1U << 0);  // INT_ENABLE_1 / INT_STATUS_1
}  // namespace bit

namespace ak {
    constexpr uint8_t kWia2  = 0x01;
    constexpr uint8_t kSt1   = 0x10;
    constexpr uint8_t kCntl2 = 0x31;
    constexpr uint8_t kCntl3 = 0x32;
    constexpr uint8_t kModeCont100 = 0x08;
    constexpr uint8_t kModePwrDown = 0x00;
    constexpr uint8_t kSrst = 0x01;
    constexpr uint8_t kSt1Drdy = 0x01;
    constexpr uint8_t kSt2Hofl = 0x08;
}  // namespace ak

static uint8_t g_magDivCount = 0;

static bool select_bank(icm20948_t* dev, uint8_t bank) {
    if (dev->current_bank == bank) {
        return true;
    }
    if (i2c_master_write_reg(dev->addr, kRegBankSel,
                             static_cast<uint8_t>(bank << 4), kXferUs) != 0) {
        dev->current_bank = kUnknownBank;
        return false;
    }
    dev->current_bank = bank;
    return true;
}

static bool write_bank(icm20948_t* dev, uint8_t bank, uint8_t reg, uint8_t val) {
    if (!select_bank(dev, bank)) {
        return false;
    }
    return i2c_master_write_reg(dev->addr, reg, val, kXferUs) == 0;
}

static bool read_bank(icm20948_t* dev, uint8_t bank, uint8_t reg, uint8_t* val) {
    if (!select_bank(dev, bank)) {
        return false;
    }
    return i2c_master_read_reg(dev->addr, reg, val, kXferUs) == 0;
}

static uint8_t fs_sel_bits(uint8_t cfg) {
    return static_cast<uint8_t>((cfg >> kFsSelShift) & kFsSelField);
}

static bool write_and_verify_fs(icm20948_t* dev, uint8_t reg, uint8_t desired) {
    for (uint8_t i = 0; i < kFsWriteTries; i++) {
        uint8_t cfg = 0;
        if (!read_bank(dev, 2, reg, &cfg)) {
            busy_wait_ms(kStepDelayMs);
            continue;
        }
        cfg = static_cast<uint8_t>(
            (cfg & kFsSelMask) | static_cast<uint8_t>(desired << kFsSelShift));
        if (!write_bank(dev, 2, reg, cfg)) {
            busy_wait_ms(kStepDelayMs);
            continue;
        }
        // Cache can say bank 2 while the chip is not — force BANK_SEL.
        dev->current_bank = kUnknownBank;
        busy_wait_ms(kStepDelayMs);
        uint8_t got = 0;
        if (read_bank(dev, 2, reg, &got) && fs_sel_bits(got) == desired) {
            return true;
        }
    }
    return false;
}

static bool load_accel_scale_from_chip(icm20948_t* dev) {
    uint8_t cfg = 0;
    if (!read_bank(dev, 2, bank2::kAccelConfig, &cfg)) {
        return false;
    }
    const uint8_t actual = fs_sel_bits(cfg);
    dev->accel_fs = static_cast<icm20948_accel_fs_t>(actual);
    dev->accel_scale = icm20948_fs::accel_scale(dev->accel_fs);
    return true;
}

static bool load_gyro_scale_from_chip(icm20948_t* dev) {
    uint8_t cfg = 0;
    if (!read_bank(dev, 2, bank2::kGyroConfig1, &cfg)) {
        return false;
    }
    const uint8_t actual = fs_sel_bits(cfg);
    dev->gyro_fs = static_cast<icm20948_gyro_fs_t>(actual);
    dev->gyro_scale = icm20948_fs::gyro_scale(dev->gyro_fs);
    return true;
}

static bool apply_accel_fs(icm20948_t* dev, icm20948_accel_fs_t fs) {
    (void)write_and_verify_fs(dev, bank2::kAccelConfig, static_cast<uint8_t>(fs));
    return load_accel_scale_from_chip(dev);
}

static bool apply_gyro_fs(icm20948_t* dev, icm20948_gyro_fs_t fs) {
    (void)write_and_verify_fs(dev, bank2::kGyroConfig1, static_cast<uint8_t>(fs));
    return load_gyro_scale_from_chip(dev);
}

static uint8_t known_user_ctrl(const icm20948_t* dev) {
    // Explicit known-good USER_CTRL (I2C_IF_DIS=0, I2C_MST_EN=0). Never RMW
    // USER_CTRL: a 0xFF bus glitch would set I2C_IF_DIS until VDD POR (DS-000189).
    return ((dev != nullptr) && dev->fifo_enabled) ? bit::kFifoEn : 0x00U;
}

static bool enable_bypass(icm20948_t* dev) {
    if (!write_bank(dev, 0, bank0::kUserCtrl, known_user_ctrl(dev))) {
        return false;
    }
    if (!write_bank(dev, 0, bank0::kIntPinCfg, bit::kBypassEn)) {
        return false;
    }
    busy_wait_ms(kStepDelayMs);
    return true;
}

// AK09916: power-down before a mode change, then continuous 100 Hz.
static bool set_mag_continuous() {
    (void)i2c_master_write_reg(kI2cAddrAk09916, ak::kCntl2, ak::kModePwrDown,
                               kXferUs);
    busy_wait_ms(1);
    return i2c_master_write_reg(kI2cAddrAk09916, ak::kCntl2, ak::kModeCont100,
                                kXferUs) == 0;
}

static bool init_mag(icm20948_t* dev) {
    if (!enable_bypass(dev)) {
        return false;
    }
    if (i2c_master_write_reg(kI2cAddrAk09916, ak::kCntl3, ak::kSrst, kXferUs) != 0) {
        return false;
    }
    busy_wait_ms(kResetSettleMs);
    bool found = false;
    for (uint8_t i = 0; i < kMagWiaTries; i++) {
        uint8_t wia = 0;
        if (i2c_master_read_reg(kI2cAddrAk09916, ak::kWia2, &wia, kXferUs) == 0 &&
            wia == kAk09916WhoAmI) {
            found = true;
            break;
        }
        busy_wait_ms(kStepDelayMs);
    }
    if (!found) {
        return false;
    }
    if (!set_mag_continuous()) {
        return false;
    }
    dev->mag_initialized = true;
    dev->mag_scale = kMagScale;
    return true;
}

static bool reset_and_wake(icm20948_t* dev) {
    if (!select_bank(dev, 0)) {
        return false;
    }
    uint8_t who = 0;
    if (i2c_master_read_reg(dev->addr, bank0::kWhoAmI, &who, kXferUs) != 0) {
        return false;
    }
    if (who != kIcm20948WhoAmI) {
        return false;
    }
    // WHO_AM_I already ACKs: chip is an I2C slave. DEVICE_RESET on a warm
    // STEMMA (no nRESET) is how I2C_IF_DIS latches until USB POR.
    // DS-000189: CLKSEL=auto also clears SLEEP.
    if (!write_bank(dev, 0, bank0::kPwrMgmt1, bit::kClkselAuto)) {
        return false;
    }
    busy_wait_ms(kWakeSettleMs);
    return write_bank(dev, 0, bank0::kPwrMgmt2, kPwrMgmt2On);
}

bool icm20948_init(icm20948_t* dev, uint8_t addr) {
    if (dev == nullptr) {
        return false;
    }
    memset(dev, 0, sizeof(*dev));
    dev->addr = addr;
    dev->current_bank = kUnknownBank;
    if (!reset_and_wake(dev)) {
        return false;
    }
    if (!apply_accel_fs(dev, kAccelFs)) {
        return false;
    }
    if (!apply_gyro_fs(dev, kGyroFs)) {
        return false;
    }
    (void)init_mag(dev);
    dev->initialized = true;
    return true;
}

bool icm20948_ready(icm20948_t* dev) {
    if (dev == nullptr || !dev->initialized) {
        return false;
    }
    uint8_t who = 0;
    if (!read_bank(dev, 0, bank0::kWhoAmI, &who)) {
        return false;
    }
    return who == kIcm20948WhoAmI;
}

static void parse_imu(const uint8_t* buf, icm20948_t* dev, icm20948_data_t* data) {
    const int16_t ax = static_cast<int16_t>((buf[0] << 8) | buf[1]);
    const int16_t ay = static_cast<int16_t>((buf[2] << 8) | buf[3]);
    const int16_t az = static_cast<int16_t>((buf[4] << 8) | buf[5]);
    const int16_t gx = static_cast<int16_t>((buf[6] << 8) | buf[7]);
    const int16_t gy = static_cast<int16_t>((buf[8] << 8) | buf[9]);
    const int16_t gz = static_cast<int16_t>((buf[10] << 8) | buf[11]);
    const int16_t tr = static_cast<int16_t>((buf[12] << 8) | buf[13]);
    data->accel.x = static_cast<float>(ax) * dev->accel_scale;
    data->accel.y = static_cast<float>(ay) * dev->accel_scale;
    data->accel.z = static_cast<float>(az) * dev->accel_scale;
    data->gyro.x = static_cast<float>(gx) * dev->gyro_scale;
    data->gyro.y = static_cast<float>(gy) * dev->gyro_scale;
    data->gyro.z = static_cast<float>(gz) * dev->gyro_scale;
    data->temperature_c = (static_cast<float>(tr) / kTempSensitivity) + kTempOffset;
    data->accel_valid = true;
    data->gyro_valid = true;
}

static void read_mag(icm20948_t* dev, icm20948_data_t* data) {
    g_magDivCount++;
    data->mag_valid = false;
    if (!dev->mag_initialized || g_magDivCount < kMagDivider) {
        return;
    }
    g_magDivCount = 0;
    uint8_t buf[kMagBurst];
    if (i2c_master_read_regs(kI2cAddrAk09916, ak::kSt1, buf, kMagBurst, kXferUs) !=
        static_cast<int>(kMagBurst)) {
        return;
    }
    if ((buf[0] & ak::kSt1Drdy) == 0) {
        return;
    }
    if ((buf[8] & ak::kSt2Hofl) != 0) {
        return;
    }
    const int16_t mx = static_cast<int16_t>((buf[2] << 8) | buf[1]);
    const int16_t my = static_cast<int16_t>((buf[4] << 8) | buf[3]);
    const int16_t mz = static_cast<int16_t>((buf[6] << 8) | buf[5]);
    data->mag.x = static_cast<float>(mx) * dev->mag_scale;
    data->mag.y = static_cast<float>(my) * dev->mag_scale;
    data->mag.z = static_cast<float>(mz) * dev->mag_scale;
    data->mag_valid = true;
}

bool icm20948_ensure_awake(icm20948_t* dev) {
    if (dev == nullptr || !dev->initialized) {
        return false;
    }
    // Bank cache can say 0 while the chip is in bank 2 — 0x2D then reads
    // as zeros (I2C ACK, gravity-floor Z=). Force a real BANK_SEL write.
    dev->current_bank = kUnknownBank;
    if (!write_bank(dev, 0, bank0::kPwrMgmt1, bit::kClkselAuto)) {
        return false;
    }
    if (!write_bank(dev, 0, bank0::kPwrMgmt2, kPwrMgmt2On)) {
        return false;
    }
    if (!enable_bypass(dev)) {
        return false;
    }
    // Sleep/wake does not reset FS, but a bank-desynced recover can.
    return apply_accel_fs(dev, kAccelFs) &&
           apply_gyro_fs(dev, kGyroFs);
}

bool icm20948_reinit(icm20948_t* dev) {
    if (dev == nullptr || !dev->initialized) {
        return false;
    }
    // Same bring-up as icm20948_init without the memset: addr and the
    // init flags stay. reset_and_wake checks WHO_AM_I before any write.
    dev->current_bank = kUnknownBank;
    if (!reset_and_wake(dev)) {
        return false;
    }
    if (!apply_accel_fs(dev, kAccelFs) || !apply_gyro_fs(dev, kGyroFs)) {
        return false;
    }
    if (dev->mag_initialized) {
        // Bypass and mode only; the AK09916 soft reset is boot-only.
        if (!enable_bypass(dev) || !set_mag_continuous()) {
            return false;
        }
    }
    if (dev->has_active_cfg) {
        const icm20948_config_t saved_cfg = dev->active_cfg;
        if (!icm20948_apply_config(dev, &saved_cfg)) {
            return false;
        }
    }
    if (dev->fifo_enabled) {
        if (!icm20948_fifo_enable(dev)) {
            return false;
        }
    }
    return true;
}

bool icm20948_read(icm20948_t* dev, icm20948_data_t* data) {
    if (dev == nullptr || data == nullptr || !dev->initialized) {
        if (data != nullptr) {
            memset(data, 0, sizeof(*data));
        }
        return false;
    }
    // Always write BANK_SEL. Skipping it after a desync is the Z= path.
    dev->current_bank = kUnknownBank;
    if (!select_bank(dev, 0)) {
        data->accel_valid = false;
        data->gyro_valid = false;
        data->mag_valid = false;
        return false;
    }
    uint8_t buf[kImuBurst];
    if (i2c_master_read_regs(dev->addr, bank0::kAccelXoutH, buf, kImuBurst,
                             kXferUs) != static_cast<int>(kImuBurst)) {
        data->accel_valid = false;
        data->gyro_valid = false;
        data->mag_valid = false;
        return false;
    }
    parse_imu(buf, dev, data);
    read_mag(dev, data);
    return true;
}

bool icm20948_read_config_registers(icm20948_t* dev, uint8_t* accel_config,
                                    uint8_t* gyro_config1, uint8_t* gyro_smplrt) {
    if (dev == nullptr || accel_config == nullptr || gyro_config1 == nullptr ||
        gyro_smplrt == nullptr) {
        return false;
    }
    if (!read_bank(dev, 2, bank2::kAccelConfig, accel_config)) {
        return false;
    }
    if (!read_bank(dev, 2, bank2::kGyroConfig1, gyro_config1)) {
        return false;
    }
    return read_bank(dev, 2, bank2::kGyroSmplrtDiv, gyro_smplrt);
}

// Readback masks: reserved bits are excluded (DS-000189 §8.8, §10.2, §10.11, §10.15).
constexpr uint8_t kConfigRegMask = 0x3F;
constexpr uint8_t kAccelDivMsbRegMask = icm20948_regs::kAccelDivMsbMask;
constexpr uint8_t kByteMask = 0xFF;

static bool write_verify(icm20948_t* dev, uint8_t bank, uint8_t reg, uint8_t val,
                         uint8_t mask) {
    for (uint8_t i = 0; i < kFsWriteTries; i++) {
        if (write_bank(dev, bank, reg, val)) {
            // Same rule as write_and_verify_fs: force BANK_SEL before readback.
            dev->current_bank = kUnknownBank;
            uint8_t got = 0;
            if (read_bank(dev, bank, reg, &got) &&
                (got & mask) == (val & mask)) {
                return true;
            }
        }
        busy_wait_ms(kStepDelayMs);
    }
    return false;
}

bool icm20948_apply_config(icm20948_t* dev, const icm20948_config_t* cfg) {
    if (dev == nullptr || cfg == nullptr || !dev->initialized) {
        return false;
    }
    const uint8_t accelFs = static_cast<uint8_t>(cfg->accel_fs);
    const uint8_t gyroFs = static_cast<uint8_t>(cfg->gyro_fs);
    if (!icm20948_regs::config_in_range(accelFs, cfg->accel_dlpfcfg) ||
        !icm20948_regs::config_in_range(gyroFs, cfg->gyro_dlpfcfg) ||
        !icm20948_regs::accel_div_in_range(cfg->accel_smplrt_div)) {
        return false;
    }
    const uint8_t gyroCfg =
        icm20948_regs::config_value(gyroFs, cfg->gyro_dlpf_enable, cfg->gyro_dlpfcfg);
    const uint8_t accelCfg =
        icm20948_regs::config_value(accelFs, cfg->accel_dlpf_enable, cfg->accel_dlpfcfg);
    const bool written =
        write_verify(dev, 2, bank2::kGyroSmplrtDiv, cfg->gyro_smplrt_div, kByteMask) &&
        write_verify(dev, 2, bank2::kGyroConfig1, gyroCfg, kConfigRegMask) &&
        write_verify(dev, 2, bank2::kAccelSmplrtDiv1,
                     icm20948_regs::accel_div_msb(cfg->accel_smplrt_div),
                     kAccelDivMsbRegMask) &&
        write_verify(dev, 2, bank2::kAccelSmplrtDiv2,
                     icm20948_regs::accel_div_lsb(cfg->accel_smplrt_div), kByteMask) &&
        write_verify(dev, 2, bank2::kAccelConfig, accelCfg, kConfigRegMask) &&
        write_verify(dev, 0, bank0::kIntEnable1, bit::kRawData0Rdy, bit::kRawData0Rdy);
    // Scales follow what the chip holds, as on the default path.
    const bool scales = load_accel_scale_from_chip(dev) && load_gyro_scale_from_chip(dev);
    if (written && scales) {
        dev->active_cfg = *cfg;
        dev->has_active_cfg = true;
    }
    return written && scales;
}

bool icm20948_read_config(icm20948_t* dev, icm20948_config_regs_t* regs) {
    if (dev == nullptr || regs == nullptr || !dev->initialized) {
        return false;
    }
    dev->current_bank = kUnknownBank;
    return read_bank(dev, 2, bank2::kGyroSmplrtDiv, &regs->gyro_smplrt_div) &&
           read_bank(dev, 2, bank2::kGyroConfig1, &regs->gyro_config1) &&
           read_bank(dev, 2, bank2::kAccelSmplrtDiv1, &regs->accel_smplrt_div1) &&
           read_bank(dev, 2, bank2::kAccelSmplrtDiv2, &regs->accel_smplrt_div2) &&
           read_bank(dev, 2, bank2::kAccelConfig, &regs->accel_config);
}

int icm20948_data_ready(icm20948_t* dev) {
    if (dev == nullptr || !dev->initialized) {
        return -1;
    }
    // Always write BANK_SEL (see icm20948_read).
    dev->current_bank = kUnknownBank;
    uint8_t status = 0;
    if (!read_bank(dev, 0, bank0::kIntStatus1, &status)) {
        return -1;
    }
    return (status & bit::kRawData0Rdy) != 0U ? 1 : 0;
}

static int16_t pack_i16(uint8_t hi, uint8_t lo) {
    constexpr uint32_t kByteShift = 8U;
    return static_cast<int16_t>(
        (static_cast<uint32_t>(hi) << kByteShift) | static_cast<uint32_t>(lo));
}

static void unpack_raw_frame(const uint8_t* buf, icm20948_raw_t* raw) {
    constexpr size_t kAxisStride = 2U;
    constexpr size_t kGyroOff = 6U;
    constexpr size_t kTempHiOff = 12U;
    constexpr size_t kTempLoOff = 13U;
    for (size_t i = 0U; i < 3U; ++i) {
        const size_t a_off = kAxisStride * i;
        const size_t g_off = kGyroOff + (kAxisStride * i);
        raw->accel[i] = pack_i16(buf[a_off], buf[a_off + 1U]);
        raw->gyro[i] = pack_i16(buf[g_off], buf[g_off + 1U]);
    }
    raw->temp = pack_i16(buf[kTempHiOff], buf[kTempLoOff]);
}

bool icm20948_read_raw(icm20948_t* dev, icm20948_raw_t* raw) {
    if (dev == nullptr || raw == nullptr || !dev->initialized) {
        return false;
    }
    dev->current_bank = kUnknownBank;
    if (!select_bank(dev, 0)) {
        return false;
    }
    uint8_t buf[kImuBurst];
    if (i2c_master_read_regs(dev->addr, bank0::kAccelXoutH, buf, kImuBurst,
                             kXferUs) != static_cast<int>(kImuBurst)) {
        return false;
    }
    unpack_raw_frame(buf, raw);
    return true;
}

bool icm20948_fifo_reset(icm20948_t* dev) {
    if (dev == nullptr || !dev->initialized) {
        return false;
    }
    // DS-000189 §8.35: assert FIFO_RST[4:0] = 0x1F then deassert 0x00.
    dev->current_bank = kUnknownBank;
    if (!write_bank(dev, 0, bank0::kFifoRst, icm20948_regs::kFifoResetAssert)) {
        return false;
    }
    return write_bank(dev, 0, bank0::kFifoRst, icm20948_regs::kFifoResetDeassert);
}

bool icm20948_fifo_enable(icm20948_t* dev) {
    if (dev == nullptr || !dev->initialized) {
        return false;
    }
    dev->current_bank = kUnknownBank;
    // Pause FIFO while configuring channels & mode (I2C_IF_DIS=0, I2C_MST_EN=0).
    if (!write_bank(dev, 0, bank0::kUserCtrl, 0x00U)) {
        return false;
    }
    if (!write_bank(dev, 0, bank0::kFifoEn1, 0x00U)) {
        return false;
    }
    if (!write_bank(dev, 0, bank0::kFifoEn2, icm20948_regs::kFifoEn2AccelGyroTemp)) {
        return false;
    }
    if (!write_bank(dev, 0, bank0::kFifoMode, icm20948_regs::kFifoModeStream)) {
        return false;
    }
    if (!icm20948_fifo_reset(dev)) {
        return false;
    }
    // Clear any stale overflow flag (read-to-clear, DS-000189 §8.19).
    uint8_t dummy_status2 = 0;
    (void)read_bank(dev, 0, bank0::kIntStatus2, &dummy_status2);
    if (!write_verify(dev, 0, bank0::kUserCtrl, bit::kFifoEn, bit::kFifoEn)) {
        return false;
    }
    dev->fifo_enabled = true;
    return true;
}

bool icm20948_fifo_disable(icm20948_t* dev) {
    if (dev == nullptr || !dev->initialized) {
        return false;
    }
    dev->current_bank = kUnknownBank;
    const bool ok =
        write_bank(dev, 0, bank0::kUserCtrl, 0x00U) &&
        write_bank(dev, 0, bank0::kFifoEn2, 0x00U);
    if (ok) {
        dev->fifo_enabled = false;
    }
    return ok;
}

bool icm20948_fifo_count(icm20948_t* dev, uint16_t* bytes_out) {
    if (dev == nullptr || bytes_out == nullptr || !dev->initialized) {
        return false;
    }
    dev->current_bank = kUnknownBank;
    if (!select_bank(dev, 0)) {
        return false;
    }
    // DS-000189 §8.37: reading FIFO_COUNTH latches both bytes; read as 2-byte burst.
    uint8_t cnt[2] = {0, 0};
    if (i2c_master_read_regs(dev->addr, bank0::kFifoCountH, cnt, 2U, kXferUs) != 2) {
        return false;
    }
    *bytes_out = icm20948_regs::fifo_count_from_regs(cnt[0], cnt[1]);
    return true;
}

bool icm20948_fifo_drain(icm20948_t* dev, icm20948_raw_t* out_frames,
                         uint8_t max_frames, uint8_t* count_out,
                         bool* overflow_out) {
    if (count_out != nullptr) {
        *count_out = 0;
    }
    if (overflow_out != nullptr) {
        *overflow_out = false;
    }
    if (dev == nullptr || out_frames == nullptr || count_out == nullptr ||
        !dev->initialized || !dev->fifo_enabled || max_frames == 0U) {
        return false;
    }
    dev->current_bank = kUnknownBank;
    uint8_t status2 = 0;
    if (!read_bank(dev, 0, bank0::kIntStatus2, &status2)) {
        return false;
    }
    if ((status2 & icm20948_regs::kFifoOverflowMask) != 0U) {
        if (overflow_out != nullptr) {
            *overflow_out = true;
        }
        // Reset FIFO on overflow so misaligned partial frames are never parsed.
        return icm20948_fifo_reset(dev);
    }

    uint16_t fifo_bytes = 0;
    if (!icm20948_fifo_count(dev, &fifo_bytes)) {
        return false;
    }
    const uint16_t avail = icm20948_regs::fifo_complete_frames(fifo_bytes);
    const uint8_t cap = (max_frames < kIcm20948FifoMaxFramesPerDrain)
                            ? max_frames
                            : kIcm20948FifoMaxFramesPerDrain;
    const uint8_t to_read = icm20948_regs::fifo_burst_frames(avail, cap);

    uint8_t drained = 0;
    uint8_t burst_buf[kIcm20948FifoBurstFrames * kIcm20948FifoFrameBytes];
    while (drained < to_read) {
        const uint8_t rem = static_cast<uint8_t>(to_read - drained);
        const uint8_t chunk_frames = (rem < kIcm20948FifoBurstFrames)
                                         ? rem
                                         : kIcm20948FifoBurstFrames;
        const size_t chunk_bytes =
            static_cast<size_t>(chunk_frames) * kIcm20948FifoFrameBytes;
        if (i2c_master_read_regs(dev->addr, bank0::kFifoRw, burst_buf,
                                 chunk_bytes, kXferUs) !=
            static_cast<int>(chunk_bytes)) {
            *count_out = drained;
            return false;
        }
        for (uint8_t i = 0; i < chunk_frames; ++i) {
            unpack_raw_frame(&burst_buf[static_cast<size_t>(i) * kIcm20948FifoFrameBytes],
                             &out_frames[drained]);
            ++drained;
        }
    }
    *count_out = drained;
    return true;
}

void icm20948_scale_raw(const icm20948_t* dev, const icm20948_raw_t* raw,
                        icm20948_data_t* out) {
    if (dev == nullptr || raw == nullptr || out == nullptr) {
        return;
    }
    out->accel.x = static_cast<float>(raw->accel[0]) * dev->accel_scale;
    out->accel.y = static_cast<float>(raw->accel[1]) * dev->accel_scale;
    out->accel.z = static_cast<float>(raw->accel[2]) * dev->accel_scale;
    out->gyro.x = static_cast<float>(raw->gyro[0]) * dev->gyro_scale;
    out->gyro.y = static_cast<float>(raw->gyro[1]) * dev->gyro_scale;
    out->gyro.z = static_cast<float>(raw->gyro[2]) * dev->gyro_scale;
    out->temperature_c =
        (static_cast<float>(raw->temp) / kTempSensitivity) + kTempOffset;
    out->accel_valid = true;
    out->gyro_valid = true;
    out->mag_valid = false;
}

bool icm20948_read_mag_raw(icm20948_t* dev, int16_t raw_xyz[3],
                           icm20948_vec3_t* scaled) {
    if (dev == nullptr || !dev->mag_initialized || raw_xyz == nullptr) {
        return false;
    }
    uint8_t buf[kMagBurst];
    if (i2c_master_read_regs(kI2cAddrAk09916, ak::kSt1, buf, kMagBurst, kXferUs) !=
        static_cast<int>(kMagBurst)) {
        return false;
    }
    if ((buf[0] & ak::kSt1Drdy) == 0 || (buf[8] & ak::kSt2Hofl) != 0) {
        return false;
    }
    constexpr size_t kMagXLo = 1U;
    constexpr size_t kMagXHi = 2U;
    constexpr size_t kMagYLo = 3U;
    constexpr size_t kMagYHi = 4U;
    constexpr size_t kMagZLo = 5U;
    constexpr size_t kMagZHi = 6U;
    raw_xyz[0] = pack_i16(buf[kMagXHi], buf[kMagXLo]);
    raw_xyz[1] = pack_i16(buf[kMagYHi], buf[kMagYLo]);
    raw_xyz[2] = pack_i16(buf[kMagZHi], buf[kMagZLo]);
    if (scaled != nullptr) {
        scaled->x = static_cast<float>(raw_xyz[0]) * dev->mag_scale;
        scaled->y = static_cast<float>(raw_xyz[1]) * dev->mag_scale;
        scaled->z = static_cast<float>(raw_xyz[2]) * dev->mag_scale;
    }
    return true;
}

bool icm20948_read_who_am_i(uint8_t addr, uint8_t* who) {
    if (who == nullptr) {
        return false;
    }
    // BANK_SEL first: WHO_AM_I is bank 0 and the chip may be left in bank 2.
    if (i2c_master_write_reg(addr, kRegBankSel, 0x00, kXferUs) != 0) {
        return false;
    }
    return i2c_master_read_reg(addr, bank0::kWhoAmI, who, kXferUs) == 0;
}
