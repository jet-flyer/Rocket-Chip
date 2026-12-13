// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Tier 1 flight calibration apply paths, store owner, and barometric AGL math.
// Pure C++ — no Pico SDK dependencies.

#include "cal_internal.h"
#include "math/quat.h"
#include "rocketchip/isa_atmosphere.h"
#include <math.h>

// Atmospheric constants (barometric formula)
static constexpr float kMinValidPressurePa = 10000.0F;  // Sanity floor for ground pressure

static calibration_store_t g_calibration;

namespace rc {
namespace cal_internal {

calibration_store_t& store() {
    return g_calibration;
}

}  // namespace cal_internal
}  // namespace rc

const calibration_store_t* calibration_manager_get() {
    return &g_calibration;
}

void calibration_set_wmm_position(float lat_deg, float lon_deg) {
    g_calibration.wmm_lat_deg = lat_deg;
    g_calibration.wmm_lon_deg = lon_deg;
    g_calibration.cal_flags |= CAL_STATUS_WMM_SET;
    calibration_update_crc(&g_calibration);
}

// ============================================================================
// Applying Calibration
// ============================================================================

void calibration_apply_gyro_with(const calibration_store_t* cal,
                                  const cal_vec3_t& raw, cal_vec3_t& out) {
    // Bias removal
    float cx = raw.x - cal->gyro.bias.x;
    float cy = raw.y - cal->gyro.bias.y;
    float cz = raw.z - cal->gyro.bias.z;

    const float* rot_mat = cal->board_rotation.m;
    out.x = rot_mat[0 * rc::kDcmRows + 0]*cx + rot_mat[0 * rc::kDcmRows + 1]*cy +
            rot_mat[0 * rc::kDcmRows + 2]*cz;
    out.y = rot_mat[1 * rc::kDcmRows + 0]*cx + rot_mat[1 * rc::kDcmRows + 1]*cy +
            rot_mat[1 * rc::kDcmRows + 2]*cz;
    out.z = rot_mat[2 * rc::kDcmRows + 0]*cx + rot_mat[2 * rc::kDcmRows + 1]*cy +
            rot_mat[2 * rc::kDcmRows + 2]*cz;
}

void calibration_apply_gyro(float gx_raw, float gy_raw, float gz_raw,
                            float* gx_cal, float* gy_cal, float* gz_cal) {
    cal_vec3_t out;
    calibration_apply_gyro_with(&g_calibration, {gx_raw, gy_raw, gz_raw}, out);
    *gx_cal = out.x; *gy_cal = out.y; *gz_cal = out.z;
}

void calibration_apply_accel_with(const calibration_store_t* cal,
                                   const cal_vec3_t& raw, cal_vec3_t& out) {
    // Ellipsoid correction: M * (raw + offset)
    // M is symmetric 3x3 with scale (diagonal) and offdiag terms
    float ox = raw.x + cal->accel.offset.x;
    float oy = raw.y + cal->accel.offset.y;
    float oz = raw.z + cal->accel.offset.z;

    float cx = cal->accel.scale.x   * ox
             + cal->accel.offdiag.x * oy
             + cal->accel.offdiag.y * oz;
    float cy = cal->accel.offdiag.x * ox
             + cal->accel.scale.y   * oy
             + cal->accel.offdiag.z * oz;
    float cz = cal->accel.offdiag.y * ox
             + cal->accel.offdiag.z * oy
             + cal->accel.scale.z   * oz;

    const float* rot_mat = cal->board_rotation.m;
    out.x = rot_mat[0 * rc::kDcmRows + 0]*cx + rot_mat[0 * rc::kDcmRows + 1]*cy +
            rot_mat[0 * rc::kDcmRows + 2]*cz;
    out.y = rot_mat[1 * rc::kDcmRows + 0]*cx + rot_mat[1 * rc::kDcmRows + 1]*cy +
            rot_mat[1 * rc::kDcmRows + 2]*cz;
    out.z = rot_mat[2 * rc::kDcmRows + 0]*cx + rot_mat[2 * rc::kDcmRows + 1]*cy +
            rot_mat[2 * rc::kDcmRows + 2]*cz;
}

void calibration_apply_accel(float ax_raw, float ay_raw, float az_raw,
                             float* ax_cal, float* ay_cal, float* az_cal) {
    cal_vec3_t out;
    calibration_apply_accel_with(&g_calibration, {ax_raw, ay_raw, az_raw}, out);
    *ax_cal = out.x; *ay_cal = out.y; *az_cal = out.z;
}

void calibration_apply_mag_with(const calibration_store_t* cal,
                                  const cal_vec3_t& raw, cal_vec3_t& out) {
    // Ellipsoid correction: M * (raw + offset)
    float ox = raw.x + cal->mag.offset.x;
    float oy = raw.y + cal->mag.offset.y;
    float oz = raw.z + cal->mag.offset.z;

    float cx = cal->mag.scale.x   * ox
             + cal->mag.offdiag.x * oy
             + cal->mag.offdiag.y * oz;
    float cy = cal->mag.offdiag.x * ox
             + cal->mag.scale.y   * oy
             + cal->mag.offdiag.z * oz;
    float cz = cal->mag.offdiag.y * ox
             + cal->mag.offdiag.z * oy
             + cal->mag.scale.z   * oz;

    const float* rot_mat = cal->board_rotation.m;
    out.x = rot_mat[0 * rc::kDcmRows + 0]*cx + rot_mat[0 * rc::kDcmRows + 1]*cy +
            rot_mat[0 * rc::kDcmRows + 2]*cz;
    out.y = rot_mat[1 * rc::kDcmRows + 0]*cx + rot_mat[1 * rc::kDcmRows + 1]*cy +
            rot_mat[1 * rc::kDcmRows + 2]*cz;
    out.z = rot_mat[2 * rc::kDcmRows + 0]*cx + rot_mat[2 * rc::kDcmRows + 1]*cy +
            rot_mat[2 * rc::kDcmRows + 2]*cz;
}

void calibration_apply_mag(float mx_raw, float my_raw, float mz_raw,
                            float* mx_cal, float* my_cal, float* mz_cal) {
    cal_vec3_t out;
    calibration_apply_mag_with(&g_calibration, {mx_raw, my_raw, mz_raw}, out);
    *mx_cal = out.x; *my_cal = out.y; *mz_cal = out.z;
}

float calibration_get_altitude_agl(float pressure_pa) {
    float p0 = g_calibration.baro.ground_pressure_pa;
    if (p0 < kMinValidPressurePa) {
        p0 = rc::kStdAtmPressurePa;  // Sanity check
    }

    return rc::kHypsometricScale *
           (1.0F - powf(pressure_pa / p0, rc::kHypsometricExponent));
}
