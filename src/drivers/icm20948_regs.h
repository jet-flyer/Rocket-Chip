// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// ICM-20948 bank-2 rate/filter/range register values. Pure (no SDK) so the
// math is host-tested. Prior Art: DS-000189 rev 1.3 §10.1 GYRO_SMPLRT_DIV,
// §10.2 GYRO_CONFIG_1 + Table 16, §10.11-10.12 ACCEL_SMPLRT_DIV_1/2,
// §10.15 ACCEL_CONFIG + Table 18.

#ifndef ROCKETCHIP_ICM20948_REGS_H
#define ROCKETCHIP_ICM20948_REGS_H

#include <stdint.h>

namespace icm20948_regs {

// GYRO_CONFIG_1 and ACCEL_CONFIG share one layout: DLPFCFG [5:3],
// FS_SEL [2:1], FCHOICE [0] (1 = DLPF enabled).
inline constexpr uint8_t kDlpfCfgShift = 3U;
inline constexpr uint8_t kDlpfCfgMask  = 0x07U;
inline constexpr uint8_t kFsSelShift   = 1U;
inline constexpr uint8_t kFsSelMask    = 0x03U;
inline constexpr uint8_t kFchoiceBit   = 0x01U;
inline constexpr uint8_t kDlpfCfgMax   = 7U;
inline constexpr uint8_t kFsSelMax     = 3U;

// Tables 16/18: ODR = 1125 / (1 + div) Hz with the DLPF enabled.
inline constexpr uint32_t kInternalOdrHz     = 1125U;
inline constexpr uint16_t kAccelSmplrtDivMax = 0x0FFFU;  // 12-bit, §10.11-10.12
inline constexpr uint8_t  kAccelDivMsbMask   = 0x0FU;    // ACCEL_SMPLRT_DIV[11:8]

// Reset value of both config registers (§10.2, §10.15): DLPF on, cfg 0, FS 0.
inline constexpr uint8_t kConfigResetValue = 0x01U;

constexpr uint8_t config_value(uint8_t fsSel, bool dlpfEnable, uint8_t dlpfCfg) {
    return static_cast<uint8_t>(((dlpfCfg & kDlpfCfgMask) << kDlpfCfgShift) |
                                ((fsSel & kFsSelMask) << kFsSelShift) |
                                (dlpfEnable ? kFchoiceBit : 0U));
}

constexpr uint8_t config_fs_sel(uint8_t value) {
    return static_cast<uint8_t>((value >> kFsSelShift) & kFsSelMask);
}

constexpr uint8_t config_dlpf_cfg(uint8_t value) {
    return static_cast<uint8_t>((value >> kDlpfCfgShift) & kDlpfCfgMask);
}

constexpr bool config_dlpf_enabled(uint8_t value) {
    return (value & kFchoiceBit) != 0U;
}

constexpr uint8_t accel_div_msb(uint16_t div) {
    return static_cast<uint8_t>((div >> 8) & kAccelDivMsbMask);
}

constexpr uint8_t accel_div_lsb(uint16_t div) {
    return static_cast<uint8_t>(div & 0xFFU);
}

constexpr uint16_t accel_div_from_regs(uint8_t msb, uint8_t lsb) {
    return static_cast<uint16_t>(((msb & kAccelDivMsbMask) << 8) | lsb);
}

// Sample period in microseconds for a divider (rounded down).
constexpr uint32_t sample_period_us(uint32_t div) {
    return static_cast<uint32_t>((1000000ULL * (1ULL + div)) / kInternalOdrHz);
}

// Output data rate in millihertz (integer, for logs and tests).
constexpr uint32_t odr_mhz(uint32_t div) {
    return (kInternalOdrHz * 1000U) / (1U + div);
}

constexpr bool config_in_range(uint8_t fsSel, uint8_t dlpfCfg) {
    return fsSel <= kFsSelMax && dlpfCfg <= kDlpfCfgMax;
}

constexpr bool accel_div_in_range(uint16_t div) {
    return div <= kAccelSmplrtDivMax;
}

// ============================================================================
// Hardware FIFO constants & helpers (DS-000189 rev 1.3 §8.19, §8.33-8.39)
// ============================================================================
// FIFO_EN_2 (Bank 0, 0x67): ACCEL(4) | GYRO_Z(3) | GYRO_Y(2) | GYRO_X(1) | TEMP(0)
// produces 14-byte big-endian frames in identical register order to 0x2D..0x3A:
//   [AX_H AX_L AY_H AY_L AZ_H AZ_L GX_H GX_L GY_H GY_L GZ_H GZ_L T_H T_L]
inline constexpr uint8_t  kFifoEn2AccelGyroTemp = 0x1FU;
inline constexpr uint8_t  kFifoModeStream       = 0x00U;  // Overwrite oldest on full (§8.36)
inline constexpr uint8_t  kFifoResetAssert      = 0x1FU;  // Assert FIFO reset (§8.35)
inline constexpr uint8_t  kFifoResetDeassert    = 0x00U;
inline constexpr uint8_t  kFifoOverflowMask     = 0x1FU;  // INT_STATUS_2[4:0] (§8.19)
inline constexpr uint8_t  kFifoCountHighMask    = 0x1FU;  // 13-bit count (§8.37)
inline constexpr uint8_t  kFifoFrameBytes       = 14U;    // Accel(6)+Gyro(6)+Temp(2)

// Default explicit flight ODR: 1125 / (1 + 4) = 225 Hz (4,444 us period),
// DLPF on, DLPFCFG = 3 (~51 Hz 3 dB BW for both gyro Table 16 and accel Table 18).
inline constexpr uint8_t  kFlightSmplrtDiv = 4U;
inline constexpr uint8_t  kFlightDlpfCfg   = 3U;

constexpr uint16_t fifo_count_from_regs(uint8_t count_h, uint8_t count_l) {
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(count_h & kFifoCountHighMask) << 8U) | count_l);
}

constexpr uint16_t fifo_complete_frames(uint16_t fifo_bytes) {
    return static_cast<uint16_t>(fifo_bytes / kFifoFrameBytes);
}

constexpr uint8_t fifo_burst_frames(uint16_t avail_frames, uint8_t max_frames) {
    return (avail_frames < max_frames) ? static_cast<uint8_t>(avail_frames) : max_frames;
}

} // namespace icm20948_regs

#endif // ROCKETCHIP_ICM20948_REGS_H
