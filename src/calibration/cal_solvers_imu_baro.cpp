// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// IMU (gyro, level, 6-position accel) and barometer calibration workflows
// plus 6-DOF Gauss-Newton accel solver. Pure C++ — no Pico SDK dependencies.

#include "cal_internal.h"
#include "lm_solver.h"
#include <math.h>
#include <string.h>

// ============================================================================
// Configuration
// ============================================================================

// Sample counts, not wall-clock. Duration follows the producer rate:
// gyro/accel feed is Core 1 cal divider (~100 Hz); baro feed is each
// DPS310 read (~31 Hz), not 50 Hz.
constexpr uint16_t kGyroCalSamples        = 200;      // 200 feed() calls (~2 s at ~100 Hz)
constexpr float    kGyroCalMotionThresh   = 0.10F;    // rad/s - motion detection (~6 deg/s)

constexpr uint16_t kAccelCalSamples       = 100;      // 100 feed() calls (~1 s at ~100 Hz)
constexpr float    kAccelCalMotionThresh  = 1.0F;     // m/s² - motion detection (relaxed for hand-held placement)
constexpr float    kGravityNominal        = 9.80665F;

constexpr uint16_t kBaroCalSamples        = 50;       // 50 feed() calls (~1.6 s at ~31 Hz)

// 6-position accel calibration
constexpr uint16_t kAccel6posSamplesPerPos = 50;
constexpr uint8_t  kAccel6posPositions     = 6;
constexpr uint16_t kAccel6posTotalSamples  = kAccel6posSamplesPerPos * kAccel6posPositions;
constexpr float    kAccel6posMaxOffset     = 5.0F;    // m/s² - max offset per axis after fit
constexpr float    kAccel6posMinDiag       = 0.8F;    // Minimum diagonal scale factor
constexpr float    kAccel6posMaxDiag       = 1.2F;    // Maximum diagonal scale factor
constexpr uint8_t  kAccel6posMaxIterations = 50;      // Gauss-Newton iteration limit
constexpr uint8_t  kAccel6posNumParams     = 6;       // offset[3] + diag[3]
constexpr uint8_t  kAccel6posOffsetEnd     = 3;       // params[0..2] = offset
constexpr uint8_t  kAccel6posDiagEnd       = 6;       // params[3..5] = diagonal scale
constexpr uint8_t  kAccel6posAllMask       = 0x3F;    // Bitmask: all 6 positions collected

constexpr float    kMinMaxInitializer      = 1e9F;    // Initial min/max accumulator bound

using rc::cal_internal::kMagEllipsoidParams;
using rc::cal_internal::kMinVectorLength;
using rc::cal_internal::kParamDiagZ;

// ============================================================================
// Private State
// ============================================================================

static cal_state_t g_calState = CAL_STATE_IDLE;
static cal_result_t g_calResult = CAL_RESULT_OK;

// Sampling accumulators
static struct {
    float sum_x, sum_y, sum_z;
    float sum_temp;
    float min_x, max_x;
    float min_y, max_y;
    float min_z, max_z;
    uint32_t count;
    uint32_t target_count;
} g_sampleAcc;

// 6-position accel calibration state (LL Entry 1: static allocation for large buffers)
static float g_6posSamples[kAccel6posTotalSamples][3];  // 3600 bytes
static float g_6posAvg[kAccel6posPositions][3];       // 72 bytes
static uint16_t g_6posSampleCount;
static uint8_t g_6posCollected;    // Bitmask of completed positions

// Async 6-pos sampling state (D1: non-blocking 6-pos collection)
static uint8_t  g_6posAsyncPos;         // Current position being sampled (0-5)
static uint16_t g_6posAsyncCount;       // Samples collected for current position
static float    g_6posAsyncSum[3];      // Running sum for average computation

// Gauss-Newton working arrays (shared between 6-pos accel and mag ellipsoid — never concurrent)
// Sized for largest user: mag ellipsoid (9x9). Accel 6-pos uses 6x6 subset.
static float g_jtj[kMagEllipsoidParams * kMagEllipsoidParams];      // 324 bytes
static float g_jtjInv[kMagEllipsoidParams * kMagEllipsoidParams];  // 324 bytes

// Position names — QGroundControl order (easiest first, inverted last)
static const char* const kPositionNames[kAccel6posPositions] = {
    "LEVEL (+Z up)",
    "LEFT SIDE (+Y up)",
    "RIGHT SIDE (-Y up)",
    "NOSE DOWN (+X up)",
    "NOSE UP (-X up)",
    "INVERTED (-Z up)"
};

namespace rc {
namespace cal_internal {

float* jtj_workspace() {
    return g_jtj;
}

float* jtj_inv_workspace() {
    return g_jtjInv;
}

void reset_workflow_state() {
    g_calState = CAL_STATE_IDLE;
    g_calResult = CAL_RESULT_OK;
}

}  // namespace cal_internal
}  // namespace rc

// ============================================================================
// Private Functions
// ============================================================================

static void reset_accumulator(uint32_t target_samples) {
    memset(&g_sampleAcc, 0, sizeof(g_sampleAcc));
    g_sampleAcc.target_count = target_samples;
    g_sampleAcc.min_x = g_sampleAcc.min_y = g_sampleAcc.min_z = kMinMaxInitializer;
    g_sampleAcc.max_x = g_sampleAcc.max_y = g_sampleAcc.max_z = -kMinMaxInitializer;
}

static bool check_gyro_motion() {
    float range_x = g_sampleAcc.max_x - g_sampleAcc.min_x;
    float range_y = g_sampleAcc.max_y - g_sampleAcc.min_y;
    float range_z = g_sampleAcc.max_z - g_sampleAcc.min_z;

    return (range_x > kGyroCalMotionThresh ||
            range_y > kGyroCalMotionThresh ||
            range_z > kGyroCalMotionThresh);
}

static bool check_accel_motion() {
    float range_x = g_sampleAcc.max_x - g_sampleAcc.min_x;
    float range_y = g_sampleAcc.max_y - g_sampleAcc.min_y;
    float range_z = g_sampleAcc.max_z - g_sampleAcc.min_z;

    return (range_x > kAccelCalMotionThresh ||
            range_y > kAccelCalMotionThresh ||
            range_z > kAccelCalMotionThresh);
}

cal_state_t calibration_manager_get_state() {
    return g_calState;
}

// ============================================================================
// Gyro Calibration
// ============================================================================

cal_result_t calibration_start_gyro() {
    if (g_calState != CAL_STATE_IDLE) {
        return CAL_RESULT_BUSY;
    }

    reset_accumulator(kGyroCalSamples);
    g_calState = CAL_STATE_GYRO_SAMPLING;
    g_calResult = CAL_RESULT_OK;

    return CAL_RESULT_OK;
}

void calibration_feed_gyro(float gx, float gy, float gz, float temperature_c) {
    if (g_calState != CAL_STATE_GYRO_SAMPLING) {
        return;
    }

    // Accumulate
    g_sampleAcc.sum_x += gx;
    g_sampleAcc.sum_y += gy;
    g_sampleAcc.sum_z += gz;
    g_sampleAcc.sum_temp += temperature_c;

    // Track min/max for motion detection
    if (gx < g_sampleAcc.min_x) {
        g_sampleAcc.min_x = gx;
    }
    if (gx > g_sampleAcc.max_x) {
        g_sampleAcc.max_x = gx;
    }
    if (gy < g_sampleAcc.min_y) {
        g_sampleAcc.min_y = gy;
    }
    if (gy > g_sampleAcc.max_y) {
        g_sampleAcc.max_y = gy;
    }
    if (gz < g_sampleAcc.min_z) {
        g_sampleAcc.min_z = gz;
    }
    if (gz > g_sampleAcc.max_z) {
        g_sampleAcc.max_z = gz;
    }

    g_sampleAcc.count++;

    // Check completion
    if (g_sampleAcc.count >= g_sampleAcc.target_count) {
        if (check_gyro_motion()) {
            g_calState = CAL_STATE_FAILED;
            g_calResult = CAL_RESULT_MOTION_DETECTED;
            return;
        }

        // Compute bias as average
        calibration_store_t& cal = rc::cal_internal::store();
        float n = static_cast<float>(g_sampleAcc.count);
        cal.gyro.bias.x = g_sampleAcc.sum_x / n;
        cal.gyro.bias.y = g_sampleAcc.sum_y / n;
        cal.gyro.bias.z = g_sampleAcc.sum_z / n;
        cal.gyro.temperature_ref = g_sampleAcc.sum_temp / n;
        cal.gyro.status = CAL_STATUS_GYRO;

        cal.cal_flags |= CAL_STATUS_GYRO;
        calibration_update_crc(&cal);

        g_calState = CAL_STATE_COMPLETE;
        g_calResult = CAL_RESULT_OK;
    }
}

// ============================================================================
// Accelerometer Level Calibration
// ============================================================================

// Compute level offset from accumulated samples and store in cal store
static void compute_level_offset() {
    calibration_store_t& cal = rc::cal_internal::store();
    float n = static_cast<float>(g_sampleAcc.count);
    float avg_x = g_sampleAcc.sum_x / n;
    float avg_y = g_sampleAcc.sum_y / n;
    float avg_z = g_sampleAcc.sum_z / n;

    // Level cal: device flat, Z pointing up or down
    // Offset = expected - measured
    cal.accel.offset.x = -avg_x;
    cal.accel.offset.y = -avg_y;

    // Preserve gravity magnitude on Z
    if (avg_z > 0) {
        cal.accel.offset.z = kGravityNominal - avg_z;
    } else {
        cal.accel.offset.z = -kGravityNominal - avg_z;
    }

    // Level cal uses simple offset only — reset scale to unity, clear offdiag
    cal.accel.scale = cal_vec3_t{1.0F, 1.0F, 1.0F};
    cal.accel.offdiag = cal_vec3_t{0.0F, 0.0F, 0.0F};

    cal.accel.temperature_ref = g_sampleAcc.sum_temp / n;
    cal.accel.status = CAL_STATUS_LEVEL;

    cal.cal_flags |= CAL_STATUS_LEVEL;
    cal.cal_flags &= ~CAL_STATUS_ACCEL_6POS;  // Level cal supersedes 6-pos
    calibration_update_crc(&cal);
}

cal_result_t calibration_start_accel_level() {
    if (g_calState != CAL_STATE_IDLE) {
        return CAL_RESULT_BUSY;
    }

    reset_accumulator(kAccelCalSamples);
    g_calState = CAL_STATE_ACCEL_LEVEL_SAMPLING;
    g_calResult = CAL_RESULT_OK;

    return CAL_RESULT_OK;
}

// Async 6-pos: accumulate sample into current position buffer
static void feed_accel_6pos(float ax, float ay, float az) {
    if (g_6posAsyncCount < kAccel6posSamplesPerPos) {
        uint16_t base_idx = g_6posAsyncPos * kAccel6posSamplesPerPos;
        g_6posSamples[base_idx + g_6posAsyncCount][0] = ax;
        g_6posSamples[base_idx + g_6posAsyncCount][1] = ay;
        g_6posSamples[base_idx + g_6posAsyncCount][2] = az;
        g_6posAsyncSum[0] += ax;
        g_6posAsyncSum[1] += ay;
        g_6posAsyncSum[2] += az;
        g_6posAsyncCount++;
    }
}

// Level cal: accumulate sample and check completion
static void feed_accel_level(float ax, float ay, float az,
                             float temperature_c) {
    g_sampleAcc.sum_x += ax;
    g_sampleAcc.sum_y += ay;
    g_sampleAcc.sum_z += az;
    g_sampleAcc.sum_temp += temperature_c;

    if (ax < g_sampleAcc.min_x) { g_sampleAcc.min_x = ax; }
    if (ax > g_sampleAcc.max_x) { g_sampleAcc.max_x = ax; }
    if (ay < g_sampleAcc.min_y) { g_sampleAcc.min_y = ay; }
    if (ay > g_sampleAcc.max_y) { g_sampleAcc.max_y = ay; }
    if (az < g_sampleAcc.min_z) { g_sampleAcc.min_z = az; }
    if (az > g_sampleAcc.max_z) { g_sampleAcc.max_z = az; }

    g_sampleAcc.count++;

    if (g_sampleAcc.count >= g_sampleAcc.target_count) {
        if (check_accel_motion()) {
            g_calState = CAL_STATE_FAILED;
            g_calResult = CAL_RESULT_MOTION_DETECTED;
            return;
        }
        compute_level_offset();
        g_calState = CAL_STATE_COMPLETE;
        g_calResult = CAL_RESULT_OK;
    }
}

void calibration_feed_accel(float ax, float ay, float az, float temperature_c) {
    if (g_calState == CAL_STATE_ACCEL_6POS_SAMPLING) {
        feed_accel_6pos(ax, ay, az);
    } else if (g_calState == CAL_STATE_ACCEL_LEVEL_SAMPLING) {
        feed_accel_level(ax, ay, az, temperature_c);
    }
}

// ============================================================================
// Barometer Calibration
// ============================================================================

cal_result_t calibration_start_baro() {
    if (g_calState != CAL_STATE_IDLE) {
        return CAL_RESULT_BUSY;
    }

    reset_accumulator(kBaroCalSamples);
    g_calState = CAL_STATE_BARO_SAMPLING;
    g_calResult = CAL_RESULT_OK;

    return CAL_RESULT_OK;
}

void calibration_feed_baro(float pressure_pa, float temperature_c) {
    if (g_calState != CAL_STATE_BARO_SAMPLING) {
        return;
    }

    g_sampleAcc.sum_x += pressure_pa;  // Reuse sum_x for pressure
    g_sampleAcc.sum_temp += temperature_c;
    g_sampleAcc.count++;

    if (g_sampleAcc.count >= g_sampleAcc.target_count) {
        calibration_store_t& cal = rc::cal_internal::store();
        float n = static_cast<float>(g_sampleAcc.count);
        cal.baro.ground_pressure_pa = g_sampleAcc.sum_x / n;
        cal.baro.ground_temperature_c = g_sampleAcc.sum_temp / n;
        cal.baro.status = CAL_STATUS_BARO;

        cal.cal_flags |= CAL_STATUS_BARO;
        calibration_update_crc(&cal);

        g_calState = CAL_STATE_COMPLETE;
        g_calResult = CAL_RESULT_OK;
    }
}

// ============================================================================
// 6-Position Accelerometer Calibration
// ============================================================================

// Gauss-Newton helper: compute residual for one sample
// residual = GRAVITY - |diag * (sample + offset)|
// params[0..2] = offset, params[3..5] = diagonal scale
static float calc_residual_6pos(const float sample[3], const float params[kAccel6posNumParams]) {
    float a = params[3] * (sample[0] + params[0]);
    float b = params[4] * (sample[1] + params[1]);
    float c = params[kParamDiagZ] * (sample[2] + params[2]);

    float len = sqrtf(a*a + b*b + c*c);
    return kGravityNominal - len;
}

// Gauss-Newton helper: compute Jacobian for one sample (6 partial derivatives)
// params[0..2] = offset, params[3..5] = diagonal scale
static void calc_jacobian_6pos(const float sample[3], const float params[kAccel6posNumParams],
                               float jacob[kAccel6posNumParams]) {
    float sx = sample[0] + params[0];
    float sy = sample[1] + params[1];
    float sz = sample[2] + params[2];

    float a = params[3] * sx;
    float b = params[4] * sy;
    float c = params[kParamDiagZ] * sz;

    float len = sqrtf(a*a + b*b + c*c);
    if (len < kMinVectorLength) {
        memset(jacob, 0, kAccel6posNumParams * sizeof(float));
        return;
    }

    // d(residual)/d(offset[0..2])
    jacob[0] = -(params[3] * a / len);
    jacob[1] = -(params[4] * b / len);
    jacob[2] = -(params[kParamDiagZ] * c / len);
    // d(residual)/d(diag[0..2])
    jacob[3] = -(sx * a / len);
    jacob[4] = -(sy * b / len);
    jacob[kParamDiagZ] = -(sz * c / len);
}

// Mean squared residuals across all collected samples
static float calc_mean_sq_residuals(const float params[kAccel6posNumParams]) {
    float sum = 0.0F;
    for (uint16_t i = 0; i < g_6posSampleCount; i++) {
        float r = calc_residual_6pos(g_6posSamples[i], params);
        sum += r * r;
    }
    return sum / static_cast<float>(g_6posSampleCount);
}

void calibration_reset_6pos() {
    memset(g_6posSamples, 0, sizeof(g_6posSamples));
    memset(g_6posAvg, 0, sizeof(g_6posAvg));
    g_6posSampleCount = 0;
    g_6posCollected = 0;
    g_6posAsyncPos = 0;
    g_6posAsyncCount = 0;
    memset(g_6posAsyncSum, 0, sizeof(g_6posAsyncSum));
    if (g_calState == CAL_STATE_ACCEL_6POS_SAMPLING) {
        g_calState = CAL_STATE_IDLE;
    }
}

// ============================================================================
// Async 6-position API
// ============================================================================

cal_result_t calibration_start_6pos_position(uint8_t pos) {
    if (pos >= kAccel6posPositions) {
        return CAL_RESULT_INVALID_DATA;
    }
    if (g_calState != CAL_STATE_IDLE) {
        return CAL_RESULT_BUSY;
    }
    if ((g_6posCollected & (1U << pos)) != 0) {
        return CAL_RESULT_INVALID_DATA;  // Already collected
    }

    g_6posAsyncPos = pos;
    g_6posAsyncCount = 0;
    memset(g_6posAsyncSum, 0, sizeof(g_6posAsyncSum));
    g_calState = CAL_STATE_ACCEL_6POS_SAMPLING;
    g_calResult = CAL_RESULT_OK;
    return CAL_RESULT_OK;
}

bool calibration_6pos_position_done() {
    return g_6posAsyncCount >= kAccel6posSamplesPerPos;
}

uint16_t calibration_6pos_position_sample_count() {
    return g_6posAsyncCount;
}

cal_result_t calibration_finalize_6pos_position() {
    if (g_calState != CAL_STATE_ACCEL_6POS_SAMPLING) {
        return CAL_RESULT_NO_DATA;
    }
    if (g_6posAsyncCount < kAccel6posSamplesPerPos) {
        return CAL_RESULT_NO_DATA;
    }

    uint8_t pos = g_6posAsyncPos;
    float n = static_cast<float>(kAccel6posSamplesPerPos);
    g_6posAvg[pos][0] = g_6posAsyncSum[0] / n;
    g_6posAvg[pos][1] = g_6posAsyncSum[1] / n;
    g_6posAvg[pos][2] = g_6posAsyncSum[2] / n;

    g_6posCollected |= (1U << pos);

    // Recount total samples across all collected positions
    g_6posSampleCount = 0;
    for (uint8_t p = 0; p < kAccel6posPositions; p++) {
        if ((g_6posCollected & (1U << p)) != 0) {
            g_6posSampleCount += kAccel6posSamplesPerPos;
        }
    }

    g_calState = CAL_STATE_IDLE;
    g_calResult = CAL_RESULT_OK;
    return CAL_RESULT_OK;
}

const char* calibration_get_6pos_name(uint8_t pos) {
    if (pos >= kAccel6posPositions) {
        return "UNKNOWN";
    }
    return kPositionNames[pos];
}

const float* calibration_get_6pos_avg(uint8_t pos) {
    if (pos >= kAccel6posPositions) {
        return nullptr;
    }
    return g_6posAvg[pos];
}

// Accumulate normal equations (J^T*J and J^T*r) over all samples for current params
static void accumulate_normal_equations(const float* params, float* jtfi) {
    float jacob[kAccel6posNumParams];
    memset(g_jtj, 0, sizeof(g_jtj));
    memset(jtfi, 0, kAccel6posNumParams * sizeof(float));

    for (uint16_t i = 0; i < g_6posSampleCount; i++) {
        float r = calc_residual_6pos(g_6posSamples[i], params);
        calc_jacobian_6pos(g_6posSamples[i], params, jacob);

        for (uint8_t row = 0; row < kAccel6posNumParams; row++) {
            jtfi[row] += jacob[row] * r;
            for (uint8_t col = 0; col < kAccel6posNumParams; col++) {
                g_jtj[row * kAccel6posNumParams + col] += jacob[row] * jacob[col];
            }
        }
    }
}

// Apply Gauss-Newton parameter update. Returns false if NaN/Inf encountered.
static bool gauss_newton_update(float* params, const float* jtfi) {
    float new_params[kAccel6posNumParams];
    for (uint8_t i = 0; i < kAccel6posNumParams; i++) {
        float delta = 0.0F;
        for (uint8_t j = 0; j < kAccel6posNumParams; j++) {
            delta += g_jtjInv[i * kAccel6posNumParams + j] * jtfi[j];
        }
        new_params[i] = params[i] - delta;
        if (isnan(new_params[i]) || isinf(new_params[i])) {
            return false;
        }
    }
    memcpy(params, new_params, sizeof(new_params));
    return true;
}

// Validate 6-pos fit result: offsets and diagonal within bounds
static bool validate_6pos_params(const float* params) {
    for (uint8_t i = 0; i < kAccel6posOffsetEnd; i++) {
        if (fabsf(params[i]) > kAccel6posMaxOffset) {
            return false;
        }
    }
    for (uint8_t i = kAccel6posOffsetEnd; i < kAccel6posDiagEnd; i++) {
        if (params[i] < kAccel6posMinDiag || params[i] > kAccel6posMaxDiag) {
            return false;
        }
    }
    return true;
}

// Store 6-pos fit results into global calibration
static void store_6pos_results(const float* params) {
    calibration_store_t& cal = rc::cal_internal::store();
    // params[0..2] = offset, params[3..5] = diagonal scale
    cal.accel.offset.x = params[0];
    cal.accel.offset.y = params[1];
    cal.accel.offset.z = params[2];
    cal.accel.scale.x  = params[3];
    cal.accel.scale.y  = params[4];
    cal.accel.scale.z  = params[kParamDiagZ];
    // Offdiag zeroed — underdetermined from 6 axis-aligned positions.
    // Cross-axis coupling from the ICM-20948 is ±2% (DS-000189 Table 2).
    cal.accel.offdiag = cal_vec3_t{0.0F, 0.0F, 0.0F};
    cal.accel.status = CAL_STATUS_ACCEL_6POS;

    cal.cal_flags |= CAL_STATUS_ACCEL_6POS;
    cal.cal_flags &= ~CAL_STATUS_LEVEL;  // 6-pos supersedes level cal
    calibration_update_crc(&cal);
}

cal_result_t calibration_compute_6pos() {
    if (g_6posCollected != kAccel6posAllMask) {
        return CAL_RESULT_NO_DATA;
    }

    // Initialize parameters: offset={0,0,0}, diag={1,1,1}
    float params[kAccel6posNumParams] = {
        0.0F, 0.0F, 0.0F,
        1.0F, 1.0F, 1.0F
    };

    float best_params[kAccel6posNumParams];
    memcpy(best_params, params, sizeof(params));
    float best_fitness = calc_mean_sq_residuals(params);
    float jtfi[kAccel6posNumParams];

    for (uint16_t iter = 0; iter < kAccel6posMaxIterations; iter++) {
        accumulate_normal_equations(params, jtfi);

        if (!mat_inverse(g_jtj, g_jtjInv, kAccel6posNumParams)) {
            break;  // Singular — use best so far
        }

        if (!gauss_newton_update(params, jtfi)) {
            break;  // NaN — use best so far
        }

        float fitness = calc_mean_sq_residuals(params);
        if (fitness < best_fitness) {
            best_fitness = fitness;
            memcpy(best_params, params, sizeof(params));
        }
    }

    if (!validate_6pos_params(best_params)) {
        return CAL_RESULT_FIT_FAILED;
    }

    store_6pos_results(best_params);
    return CAL_RESULT_OK;
}

// ============================================================================
// Calibration Control
// ============================================================================

void calibration_cancel() {
    g_calState = CAL_STATE_IDLE;
    g_calResult = CAL_RESULT_OK;
}

void calibration_reset_state() {
    if (g_calState == CAL_STATE_COMPLETE || g_calState == CAL_STATE_FAILED) {
        g_calState = CAL_STATE_IDLE;
    }
}

bool calibration_is_active() {
    return (g_calState != CAL_STATE_IDLE &&
            g_calState != CAL_STATE_COMPLETE &&
            g_calState != CAL_STATE_FAILED);
}

uint8_t calibration_get_progress() {
    if (!calibration_is_active()) {
        return (g_calState == CAL_STATE_COMPLETE) ? 100 : 0;
    }

    if (g_sampleAcc.target_count == 0) {
        return 0;
    }

    uint32_t progress = (g_sampleAcc.count * 100) / g_sampleAcc.target_count;
    return (progress > 100) ? 100 : static_cast<uint8_t>(progress);
}

cal_result_t calibration_get_result() {
    return g_calResult;
}
