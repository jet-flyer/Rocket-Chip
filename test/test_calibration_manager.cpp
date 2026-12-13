// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Host regression coverage for the split calibration manager modules:
// cal_apply.cpp (Tier 1 apply + AGL + WMM) and cal_solvers_imu_baro.cpp
// (gyro, accel level, baro, and 6-position accel calibration workflows).

#include <gtest/gtest.h>
#include <math.h>
#include <stdint.h>

#include "src/calibration/cal_internal.h"
#include "src/calibration/calibration_data.h"
#include "src/calibration/calibration_manager.h"

namespace {

constexpr float kGravityNominal = 9.80665F;

class CalibrationManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        calibration_cancel();
        calibration_reset_6pos();
        calibration_init_defaults(&rc::cal_internal::store());
    }
};

TEST_F(CalibrationManagerTest, ApplyGyroWithRemovesBiasAndRotates) {
    calibration_store_t cal{};
    calibration_init_defaults(&cal);
    cal.gyro.bias = {0.1F, -0.2F, 0.05F};
    // 90 deg rotation around Z: [0 -1 0; 1 0 0; 0 0 1]
    cal.board_rotation.m[0] = 0.0F; cal.board_rotation.m[1] = -1.0F; cal.board_rotation.m[2] = 0.0F;
    cal.board_rotation.m[3] = 1.0F; cal.board_rotation.m[4] =  0.0F; cal.board_rotation.m[5] = 0.0F;
    cal.board_rotation.m[6] = 0.0F; cal.board_rotation.m[7] =  0.0F; cal.board_rotation.m[8] = 1.0F;

    cal_vec3_t out{};
    calibration_apply_gyro_with(&cal, {1.1F, 1.8F, 0.55F}, out);
    EXPECT_NEAR(out.x, -2.0F, 1e-5F);
    EXPECT_NEAR(out.y,  1.0F, 1e-5F);
    EXPECT_NEAR(out.z,  0.5F, 1e-5F);
}

TEST_F(CalibrationManagerTest, ApplyAccelAndMagWithApplySymmetricMatrixAndDcm) {
    calibration_store_t cal{};
    calibration_init_defaults(&cal);
    cal.accel.offset = {1.0F, -2.0F, 0.5F};
    cal.accel.scale = {2.0F, 3.0F, 0.5F};
    cal.accel.offdiag = {0.1F, 0.2F, -0.1F};
    cal.mag.offset = {10.0F, -5.0F, 2.0F};
    cal.mag.scale = {1.1F, 0.9F, 1.0F};
    cal.mag.offdiag = {0.05F, 0.0F, -0.05F};

    cal_vec3_t accel_out{};
    // ox=2, oy=1, oz=4 -> cx = 2*2 + 0.1*1 + 0.2*4 = 4.9
    // cy = 0.1*2 + 3*1 - 0.1*4 = 2.8, cz = 0.2*2 - 0.1*1 + 0.5*4 = 2.3
    calibration_apply_accel_with(&cal, {1.0F, 3.0F, 3.5F}, accel_out);
    EXPECT_NEAR(accel_out.x, 4.9F, 1e-5F);
    EXPECT_NEAR(accel_out.y, 2.8F, 1e-5F);
    EXPECT_NEAR(accel_out.z, 2.3F, 1e-5F);

    cal_vec3_t mag_out{};
    // ox=10, oy=5, oz=10 -> cx = 11 + 0.25 = 11.25
    // cy = 0.5 + 4.5 - 0.5 = 4.5, cz = -0.25 + 10 = 9.75
    calibration_apply_mag_with(&cal, {0.0F, 10.0F, 8.0F}, mag_out);
    EXPECT_NEAR(mag_out.x, 11.25F, 1e-4F);
    EXPECT_NEAR(mag_out.y,  4.50F, 1e-4F);
    EXPECT_NEAR(mag_out.z,  9.75F, 1e-4F);
}

TEST_F(CalibrationManagerTest, BaroGroundRefAndAltitudeAgl) {
    ASSERT_EQ(calibration_start_baro(), CAL_RESULT_OK);
    for (int i = 0; i < 50; ++i) {
        calibration_feed_baro(98000.0F, 24.0F);
    }
    EXPECT_EQ(calibration_manager_get_state(), CAL_STATE_COMPLETE);
    EXPECT_NE(calibration_manager_get()->cal_flags & CAL_STATUS_BARO, 0U);
    EXPECT_NEAR(calibration_get_altitude_agl(98000.0F), 0.0F, 1e-3F);
    EXPECT_GT(calibration_get_altitude_agl(97000.0F), 80.0F);

    // Invalid ground pressure falls back to ISA sea-level pressure (101325 Pa).
    rc::cal_internal::store().baro.ground_pressure_pa = 5000.0F;
    EXPECT_NEAR(calibration_get_altitude_agl(101325.0F), 0.0F, 1e-3F);
}

TEST_F(CalibrationManagerTest, GyroCalibrationConvergesAndRejectsMotion) {
    ASSERT_EQ(calibration_start_gyro(), CAL_RESULT_OK);
    EXPECT_TRUE(calibration_is_active());
    for (int i = 0; i < 200; ++i) {
        calibration_feed_gyro(0.012F, -0.008F, 0.004F, 30.0F);
    }
    EXPECT_EQ(calibration_manager_get_state(), CAL_STATE_COMPLETE);
    EXPECT_EQ(calibration_get_progress(), 100U);
    const calibration_store_t* cal = calibration_manager_get();
    EXPECT_NEAR(cal->gyro.bias.x,  0.012F, 1e-5F);
    EXPECT_NEAR(cal->gyro.bias.y, -0.008F, 1e-5F);
    EXPECT_NEAR(cal->gyro.bias.z,  0.004F, 1e-5F);

    // Motion rejection (> 0.10 rad/s swing)
    calibration_reset_state();
    ASSERT_EQ(calibration_start_gyro(), CAL_RESULT_OK);
    for (int i = 0; i < 199; ++i) {
        calibration_feed_gyro(0.0F, 0.0F, 0.0F, 25.0F);
    }
    calibration_feed_gyro(0.25F, 0.0F, 0.0F, 25.0F);
    EXPECT_EQ(calibration_manager_get_state(), CAL_STATE_FAILED);
    EXPECT_EQ(calibration_get_result(), CAL_RESULT_MOTION_DETECTED);
}

TEST_F(CalibrationManagerTest, LevelCalibrationHandlesPlusAndMinusZAndMotion) {
    // Inverted (-Z up) preserves -g on Z and clears 6-pos flag
    rc::cal_internal::store().cal_flags |= CAL_STATUS_ACCEL_6POS;
    ASSERT_EQ(calibration_start_accel_level(), CAL_RESULT_OK);
    for (int i = 0; i < 100; ++i) {
        calibration_feed_accel(0.2F, -0.3F, -9.5F, 25.0F);
    }
    EXPECT_EQ(calibration_manager_get_state(), CAL_STATE_COMPLETE);
    const calibration_store_t* cal = calibration_manager_get();
    EXPECT_NEAR(cal->accel.offset.x, -0.2F, 1e-4F);
    EXPECT_NEAR(cal->accel.offset.y,  0.3F, 1e-4F);
    EXPECT_NEAR(cal->accel.offset.z, -kGravityNominal - (-9.5F), 1e-4F);
    EXPECT_EQ(cal->cal_flags & CAL_STATUS_ACCEL_6POS, 0U);
    EXPECT_NE(cal->cal_flags & CAL_STATUS_LEVEL, 0U);

    // Motion rejection (> 1.0 m/s^2 swing)
    calibration_reset_state();
    ASSERT_EQ(calibration_start_accel_level(), CAL_RESULT_OK);
    for (int i = 0; i < 99; ++i) {
        calibration_feed_accel(0.0F, 0.0F, kGravityNominal, 25.0F);
    }
    calibration_feed_accel(1.5F, 0.0F, kGravityNominal, 25.0F);
    EXPECT_EQ(calibration_manager_get_state(), CAL_STATE_FAILED);
    EXPECT_EQ(calibration_get_result(), CAL_RESULT_MOTION_DETECTED);
}

TEST_F(CalibrationManagerTest, SixPosRecoversKnownOffsetAndDiagonalScale) {
    // Synthetic model: corrected = diag * (raw + offset) = +-g along each cardinal axis,
    // so raw = (+-g / diag) - offset.
    const float true_off[3] = {0.35F, -0.22F, 0.41F};
    const float true_diag[3] = {1.04F, 0.97F, 1.02F};
    const float dirs[6][3] = {
        { 0.0F,  0.0F,  1.0F},
        { 0.0F,  1.0F,  0.0F},
        { 0.0F, -1.0F,  0.0F},
        { 1.0F,  0.0F,  0.0F},
        {-1.0F,  0.0F,  0.0F},
        { 0.0F,  0.0F, -1.0F},
    };

    rc::cal_internal::store().cal_flags |= CAL_STATUS_LEVEL;
    for (uint8_t pos = 0; pos < 6; ++pos) {
        ASSERT_EQ(calibration_start_6pos_position(pos), CAL_RESULT_OK);
        const float raw_x = (dirs[pos][0] * kGravityNominal) / true_diag[0] - true_off[0];
        const float raw_y = (dirs[pos][1] * kGravityNominal) / true_diag[1] - true_off[1];
        const float raw_z = (dirs[pos][2] * kGravityNominal) / true_diag[2] - true_off[2];
        for (int s = 0; s < 50; ++s) {
            calibration_feed_accel(raw_x, raw_y, raw_z, 25.0F);
        }
        ASSERT_TRUE(calibration_6pos_position_done());
        ASSERT_EQ(calibration_finalize_6pos_position(), CAL_RESULT_OK);
        EXPECT_NE(calibration_get_6pos_avg(pos), nullptr);
    }

    ASSERT_EQ(calibration_compute_6pos(), CAL_RESULT_OK);
    const calibration_store_t* cal = calibration_manager_get();
    EXPECT_NEAR(cal->accel.offset.x, true_off[0], 1e-3F);
    EXPECT_NEAR(cal->accel.offset.y, true_off[1], 1e-3F);
    EXPECT_NEAR(cal->accel.offset.z, true_off[2], 1e-3F);
    EXPECT_NEAR(cal->accel.scale.x, true_diag[0], 1e-3F);
    EXPECT_NEAR(cal->accel.scale.y, true_diag[1], 1e-3F);
    EXPECT_NEAR(cal->accel.scale.z, true_diag[2], 1e-3F);
    EXPECT_NE(cal->cal_flags & CAL_STATUS_ACCEL_6POS, 0U);
    EXPECT_EQ(cal->cal_flags & CAL_STATUS_LEVEL, 0U);
    EXPECT_TRUE(calibration_validate(cal));
}

TEST_F(CalibrationManagerTest, SetWmmPositionUpdatesFlagsAndCrc) {
    calibration_set_wmm_position(30.17F, -97.86F);
    const calibration_store_t* cal = calibration_manager_get();
    EXPECT_NEAR(cal->wmm_lat_deg, 30.17F, 1e-4F);
    EXPECT_NEAR(cal->wmm_lon_deg, -97.86F, 1e-4F);
    EXPECT_NE(cal->cal_flags & CAL_STATUS_WMM_SET, 0U);
    EXPECT_TRUE(calibration_validate(cal));
}

}  // namespace
