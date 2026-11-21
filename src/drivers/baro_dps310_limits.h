// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// DPS310 plausibility limits. Pure (no SDK) so they are host-tested.
// Prior Art: DPS310 datasheet (2020-10-15) §3.1 Table 3 operating range,
// 300-1200 hPa and -40-85 °C; outside it a reading is not trusted.

#ifndef ROCKETCHIP_BARO_DPS310_LIMITS_H
#define ROCKETCHIP_BARO_DPS310_LIMITS_H

inline constexpr float kBaroDps310MinPressurePa = 30000.0F;
inline constexpr float kBaroDps310MaxPressurePa = 120000.0F;
inline constexpr float kBaroDps310MinTempC      = -40.0F;
inline constexpr float kBaroDps310MaxTempC      = 85.0F;

// False for out-of-range or NaN values (every comparison with NaN fails).
constexpr bool baro_dps310_sample_plausible(float pressure_pa, float temp_c) {
    return pressure_pa >= kBaroDps310MinPressurePa && pressure_pa <= kBaroDps310MaxPressurePa &&
           temp_c >= kBaroDps310MinTempC && temp_c <= kBaroDps310MaxTempC;
}

#endif // ROCKETCHIP_BARO_DPS310_LIMITS_H
