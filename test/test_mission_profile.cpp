// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// IVP-74: Mission Profile Configuration Tests
//
// Validates:
//   - Rocket profile: correct values, has pyro, correct ID
//   - HAB profile: no pyro, emergency deploy, lower thresholds
//   - Struct properties: no pointers, name fits, serialization-ready
//   - Both profiles: all timeouts positive
//============================================================================

#include <gtest/gtest.h>
#include <type_traits>
#include "mission_profile.h"

// HAB profile generated from profiles/hab.cfg (test-only)
#include "test_hab_profile_data.h"

// ============================================================================
// Rocket Profile Tests
// ============================================================================

TEST(MissionProfileRocket, IdIsRocket) {
    EXPECT_EQ(rc::kDefaultRocketProfile.id, rc::ProfileId::kRocket);
}

TEST(MissionProfileRocket, NameIsPassive) {
    EXPECT_STREQ(rc::kDefaultRocketProfile.name, "Passive");
}

TEST(MissionProfileRocket, PassiveDefaultsNoPyro) {
    EXPECT_FALSE(rc::kDefaultRocketProfile.has_pyro);
    EXPECT_FALSE(rc::kDefaultRocketProfile.usb_arm_inhibit);
    EXPECT_TRUE(rc::kDefaultRocketProfile.usb_config_en);
    EXPECT_FALSE(rc::kDefaultRocketProfile.pio_backup_timer_en);
    EXPECT_FALSE(rc::kDefaultRocketProfile.drogue_timer_s.enabled);
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.drogue_timer_s.value, 0.0f);
    EXPECT_FALSE(rc::kDefaultRocketProfile.main_timer_s.enabled);
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.main_timer_s.value, 0.0f);
}

TEST(MissionProfileRocket, AbortDoesNotFireDrogueByDefault) {
    // ABORT is a safety command, not a deployment trigger.
    // User can enable via .cfg if desired.
    EXPECT_FALSE(rc::kDefaultRocketProfile.abort_fires_drogue_from_boost);
    EXPECT_FALSE(rc::kDefaultRocketProfile.abort_fires_drogue_from_coast);
}

TEST(MissionProfileRocket, ApogeeRequiresBoth) {
    EXPECT_TRUE(rc::kDefaultRocketProfile.apogee_require_both);
}

TEST(MissionProfileRocket, ThresholdsMatchCfg) {
    // These values come from profiles/rocket.cfg — if someone changes the
    // .cfg and regenerates, these tests will catch the discrepancy.
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.launch_accel_threshold, 20.0f);
    EXPECT_EQ(rc::kDefaultRocketProfile.launch_sustain_ms, 50u);
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.burnout_accel_threshold, 5.0f);
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.apogee_velocity_threshold, 0.5f);
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.main_deploy_altitude_m, 150.0f);
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.landing_velocity_threshold, 0.5f);
    EXPECT_EQ(rc::kDefaultRocketProfile.landing_sustain_ms, 2000u);
}

TEST(MissionProfileRocket, TimeoutsMatchCfg) {
    EXPECT_EQ(rc::kDefaultRocketProfile.armed_timeout_ms, 300000u);
    EXPECT_EQ(rc::kDefaultRocketProfile.abort_timeout_ms, 300000u);
    EXPECT_EQ(rc::kDefaultRocketProfile.coast_timeout_ms, 15000u);
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.los_timeout_s, 7.0f);
    EXPECT_TRUE(rc::kDefaultRocketProfile.descent_max_duration_ms.enabled);
    EXPECT_EQ(rc::kDefaultRocketProfile.descent_max_duration_ms.value, 900000u);
    EXPECT_TRUE(rc::kDefaultRocketProfile.has_default_location);
    EXPECT_EQ(rc::kDefaultRocketProfile.met_start_mode, rc::MetStartMode::kLaunch);
}

TEST(MissionProfileRocket, SafetyLockoutsMatchCfg) {
    EXPECT_FLOAT_EQ(rc::kDefaultRocketProfile.deploy_lockout_mps, 80.0f);
    EXPECT_EQ(rc::kDefaultRocketProfile.apogee_lockout_ms, 3000u);
}

TEST(MissionProfileRocket, PreArmAllOptional) {
    EXPECT_FALSE(rc::kDefaultRocketProfile.require_gps_lock);
    EXPECT_FALSE(rc::kDefaultRocketProfile.require_mag_cal);
    EXPECT_FALSE(rc::kDefaultRocketProfile.require_radio);
}

// ============================================================================
// HAB Profile Tests
// ============================================================================

TEST(MissionProfileHab, IdIsHab) {
    EXPECT_EQ(rc::kHabProfile.id, rc::ProfileId::kHab);
}

TEST(MissionProfileHab, NameIsHab) {
    EXPECT_STREQ(rc::kHabProfile.name, "HAB");
}

TEST(MissionProfileHab, NoPyro) {
    EXPECT_FALSE(rc::kHabProfile.has_pyro);
    EXPECT_FALSE(rc::kHabProfile.pio_backup_timer_en);
    EXPECT_FALSE(rc::kHabProfile.drogue_timer_s.enabled);
    EXPECT_FALSE(rc::kHabProfile.main_timer_s.enabled);
}

TEST(MissionProfileHab, NoAbortPyro) {
    EXPECT_FALSE(rc::kHabProfile.abort_fires_drogue_from_boost);
    EXPECT_FALSE(rc::kHabProfile.abort_fires_drogue_from_coast);
}

TEST(MissionProfileHab, LowerLaunchAccelThanRocket) {
    EXPECT_LT(rc::kHabProfile.launch_accel_threshold,
              rc::kDefaultRocketProfile.launch_accel_threshold);
}

TEST(MissionProfileHab, ApogeeUsesOr) {
    EXPECT_FALSE(rc::kHabProfile.apogee_require_both);
}

TEST(MissionProfileHab, RequiresGpsAndRadio) {
    EXPECT_TRUE(rc::kHabProfile.require_gps_lock);
    EXPECT_TRUE(rc::kHabProfile.require_radio);
}

TEST(MissionProfileHab, LongerArmedTimeout) {
    EXPECT_GT(rc::kHabProfile.armed_timeout_ms,
              rc::kDefaultRocketProfile.armed_timeout_ms);
    EXPECT_TRUE(rc::kHabProfile.descent_max_duration_ms.enabled);
    EXPECT_EQ(rc::kHabProfile.descent_max_duration_ms.value, 3600000u);
    EXPECT_TRUE(rc::kHabProfile.has_default_location);
    EXPECT_EQ(rc::kHabProfile.met_start_mode, rc::MetStartMode::kLaunch);
}

// ============================================================================
// Struct Property Tests
// ============================================================================

TEST(MissionProfileStruct, NameFitsInBuffer) {
    // Profile name must fit in char[16] (15 chars + null)
    EXPECT_LE(strlen(rc::kDefaultRocketProfile.name), 15u);
    EXPECT_LE(strlen(rc::kHabProfile.name), 15u);
}

TEST(MissionProfileStruct, NoPointers) {
    // Struct must be position-independent for future serialization.
    // A struct with pointers would be larger than the sum of its fields.
    // This is a heuristic check — if sizeof grows unexpectedly, investigate.
    // IVP-83: PhaseQRTable adds ~257 bytes (8 phases × 32 bytes + ramp_steps)
    // IVP-120: +12 bytes (baro landing + backstop fields)
    // Opening-shock fields: 2 floats + uint32.
    // OptionalParam<float> (R-39 knock-on): +8 bytes for two enabled flags + padding.
    // Step 3c: +4 bytes for los_timeout_s.
    // Easy Fix 4: +4 bytes for OptionalParam<uint32_t> descent_max_duration_ms.
    // Logging Rework Phase 2: +16 bytes for log_post_landing_stop_ms (OptionalParam<uint32_t>),
    // log_pretrigger_ms, log_diagnostics_en, log_full_policy.
    EXPECT_LE(sizeof(rc::MissionProfile), 444u);
}

TEST(MissionProfileStruct, LoggingDefaultsValid) {
    EXPECT_TRUE(rc::kDefaultRocketProfile.log_post_landing_stop_ms.enabled);
    EXPECT_EQ(rc::kDefaultRocketProfile.log_post_landing_stop_ms.value, 120000u);
    EXPECT_EQ(rc::kDefaultRocketProfile.log_pretrigger_ms, 2000u);
    EXPECT_FALSE(rc::kDefaultRocketProfile.log_diagnostics_en);
    EXPECT_EQ(rc::kDefaultRocketProfile.log_full_policy, rc::LogFullPolicy::kStop);

    EXPECT_TRUE(rc::kHabProfile.log_post_landing_stop_ms.enabled);
    EXPECT_EQ(rc::kHabProfile.log_post_landing_stop_ms.value, 300000u);
    EXPECT_FALSE(rc::kHabProfile.log_diagnostics_en);
    EXPECT_EQ(rc::kHabProfile.log_full_policy, rc::LogFullPolicy::kStop);
}

TEST(MissionProfileStruct, AllTimeoutsPositive) {
    // Both profiles
    EXPECT_GT(rc::kDefaultRocketProfile.armed_timeout_ms, 0u);
    EXPECT_GT(rc::kDefaultRocketProfile.abort_timeout_ms, 0u);
    EXPECT_GT(rc::kDefaultRocketProfile.coast_timeout_ms, 0u);
    EXPECT_GT(rc::kDefaultRocketProfile.los_timeout_s, 0.0f);
    EXPECT_GT(rc::kDefaultRocketProfile.burnout_backup_ms, 0u);
    EXPECT_GT(rc::kDefaultRocketProfile.main_backup_ms, 0u);

    EXPECT_GT(rc::kHabProfile.armed_timeout_ms, 0u);
    EXPECT_GT(rc::kHabProfile.abort_timeout_ms, 0u);
    EXPECT_GT(rc::kHabProfile.coast_timeout_ms, 0u);
    EXPECT_GT(rc::kHabProfile.los_timeout_s, 0.0f);
    EXPECT_GT(rc::kHabProfile.burnout_backup_ms, 0u);
    EXPECT_GT(rc::kHabProfile.main_backup_ms, 0u);
}

TEST(MissionProfileStruct, ProfileIdCount) {
    EXPECT_EQ(static_cast<uint8_t>(rc::ProfileId::kCount), 3u);
}

// ============================================================================
// OptionalParam<T> Instantiation Tests (JSF AV Rule 102)
// Concrete instantiations in firmware: OptionalParam<float>, OptionalParam<uint32_t>
// ============================================================================

TEST(OptionalParamFloat, DisabledPreservesStoredValue) {
    constexpr rc::OptionalParam<float> kParam{.enabled = false, .value = 15.0f};
    EXPECT_FALSE(kParam.enabled);
    EXPECT_FLOAT_EQ(kParam.value, 15.0f);
}

TEST(OptionalParamFloat, EnabledZeroDistinctFromDisabledZero) {
    constexpr rc::OptionalParam<float> kEnabledZero{.enabled = true, .value = 0.0f};
    constexpr rc::OptionalParam<float> kDisabledZero{.enabled = false, .value = 0.0f};
    EXPECT_TRUE(kEnabledZero.enabled);
    EXPECT_FALSE(kDisabledZero.enabled);
    EXPECT_FLOAT_EQ(kEnabledZero.value, 0.0f);
    EXPECT_FLOAT_EQ(kDisabledZero.value, 0.0f);
}

TEST(OptionalParamFloat, StandardLayoutAndTriviallyCopyable) {
    static_assert(std::is_trivially_copyable_v<rc::OptionalParam<float>>,
                  "OptionalParam<float> must stay trivially copyable");
    static_assert(std::is_standard_layout_v<rc::OptionalParam<float>>,
                  "OptionalParam<float> must stay standard-layout");
    EXPECT_EQ(sizeof(rc::OptionalParam<float>), 8u);
}

TEST(OptionalParamUint32, DisabledPreservesStoredValue) {
    constexpr rc::OptionalParam<uint32_t> kParam{.enabled = false, .value = 900000u};
    EXPECT_FALSE(kParam.enabled);
    EXPECT_EQ(kParam.value, 900000u);
}

TEST(OptionalParamUint32, EnabledZeroDistinctFromDisabledZero) {
    constexpr rc::OptionalParam<uint32_t> kEnabledZero{.enabled = true, .value = 0u};
    constexpr rc::OptionalParam<uint32_t> kDisabledZero{.enabled = false, .value = 0u};
    EXPECT_TRUE(kEnabledZero.enabled);
    EXPECT_FALSE(kDisabledZero.enabled);
    EXPECT_EQ(kEnabledZero.value, 0u);
    EXPECT_EQ(kDisabledZero.value, 0u);
}

TEST(OptionalParamUint32, StandardLayoutAndTriviallyCopyable) {
    static_assert(std::is_trivially_copyable_v<rc::OptionalParam<uint32_t>>,
                  "OptionalParam<uint32_t> must stay trivially copyable");
    static_assert(std::is_standard_layout_v<rc::OptionalParam<uint32_t>>,
                  "OptionalParam<uint32_t> must stay standard-layout");
    EXPECT_EQ(sizeof(rc::OptionalParam<uint32_t>), 8u);
}
