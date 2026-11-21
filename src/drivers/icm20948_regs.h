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

} // namespace icm20948_regs

#endif // ROCKETCHIP_ICM20948_REGS_H
