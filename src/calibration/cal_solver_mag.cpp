// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Magnetometer calibration sampling, coverage tracking, and sphere + 9-param
// ellipsoid LM solver.

#include "cal_internal.h"
#include "lm_solver.h"
#include "pico/rand.h"
#include <math.h>
#include <string.h>

// ============================================================================
// Configuration
// ============================================================================

// Field magnitude bounds (µT) — Earth's field ranges ~25-65 µT, allow margin for distortion
constexpr float    kMagMinFieldUt         = 15.0F;    // Reject samples below this magnitude
constexpr float    kMagMaxFieldUt         = 95.0F;    // Reject samples above this magnitude
constexpr uint16_t kMagMaxSamples         = 300;      // Static buffer capacity
constexpr uint16_t kMagMinSamplesForFit   = 50;       // Minimum for reliable fit
constexpr uint8_t  kMagRecentWindow       = 20;       // Angular separation check window
constexpr uint8_t  kMagLatBands           = 10;       // Coverage grid: latitude divisions
constexpr uint8_t  kMagLonSectors         = 8;        // Coverage grid: longitude divisions
constexpr uint8_t  kMagCoverageSections   = kMagLatBands * kMagLonSectors;  // 80 total
constexpr uint8_t  kMagCoverageBytes      = (kMagCoverageSections + 7) / 8; // 10 bytes for bitmask

constexpr uint8_t  kSphereParamRadius     = 0;
constexpr uint8_t  kSphereParamOffX       = 1;
constexpr uint8_t  kSphereParamOffY       = 2;
constexpr uint8_t  kSphereParamOffZ       = 3;

// Sphere fit (Step 1) — 4 parameters: radius, offset_x, offset_y, offset_z
constexpr uint8_t  kMagSphereParams       = 4;
constexpr uint8_t  kMagSphereIterations   = 10;

// Ellipsoid fit (Step 2) — 9 parameters: offset[3] + diag[3] + offdiag[3]
constexpr uint8_t  kMagEllipsoidIterations = 20;

// Post-fit validation bounds (from IVP.md)
constexpr float    kMagMaxOffset          = 85.0F;    // µT per axis
constexpr float    kMagMinDiag            = 0.2F;     // Minimum diagonal scale
constexpr float    kMagMaxDiag            = 5.0F;     // Maximum diagonal scale
constexpr float    kMagMaxOffdiag         = 1.0F;     // Maximum |offdiag| per element
constexpr float    kMagMaxFitness         = 5.0F;     // RMS residual threshold (µT)

using rc::cal_internal::kMagEllipsoidParams;
using rc::cal_internal::kMinVectorLength;
using rc::cal_internal::kParamDiagX;
using rc::cal_internal::kParamDiagY;
using rc::cal_internal::kParamDiagZ;
using rc::cal_internal::kParamOffX;
using rc::cal_internal::kParamOffY;
using rc::cal_internal::kParamOffZ;
using rc::cal_internal::kParamOffdiagXY;
using rc::cal_internal::kParamOffdiagXZ;
using rc::cal_internal::kParamOffdiagYZ;

// ============================================================================
// Private State
// ============================================================================

// Mag calibration state (LL Entry 1: static allocation for large buffers)
static float g_magSamples[kMagMaxSamples][3];         // 3600 bytes
static uint16_t g_magSampleCount;
static uint8_t g_magCoverageMask[kMagCoverageBytes]; // 10 bytes — 80-section bitmask
static float g_magExpectedRadius;                     // Set by sphere fit
static float g_magFitness;                             // RMS residual after fit

// ============================================================================
// Magnetometer Calibration
// ============================================================================

// Coverage grid: map a unit vector to a lat/lon section index (0-79)
static uint8_t mag_coverage_section(float nx, float ny, float nz) {
    // Clamp nz to [-1, 1] before asinf() so reciprocal rounding cannot yield NaN.
    float clamped_nz = nz;
    if (clamped_nz < -1.0F) {
        clamped_nz = -1.0F;
    } else if (clamped_nz > 1.0F) {
        clamped_nz = 1.0F;
    }

    // Latitude: asin(nz) maps [-1,1] to [-pi/2, pi/2], scale to [0, kMagLatBands-1]
    float lat = asinf(clamped_nz);
    float lat_scaled = (lat + (static_cast<float>(M_PI) / 2.0F))
                       * static_cast<float>(kMagLatBands) / static_cast<float>(M_PI);
    uint8_t lat_bin = (lat_scaled <= 0.0F) ? 0U : static_cast<uint8_t>(lat_scaled);
    if (lat_bin >= kMagLatBands) {
        lat_bin = kMagLatBands - 1;
    }

    // Longitude: atan2(ny, nx) maps to [-pi, pi], scale to [0, kMagLonSectors-1]
    float lon = atan2f(ny, nx);
    float lon_scaled = (lon + static_cast<float>(M_PI))
                       * static_cast<float>(kMagLonSectors) / (2.0F * static_cast<float>(M_PI));
    uint8_t lon_bin = (lon_scaled <= 0.0F) ? 0U : static_cast<uint8_t>(lon_scaled);
    if (lon_bin >= kMagLonSectors) {
        lon_bin = kMagLonSectors - 1;
    }

    return lat_bin * kMagLonSectors + lon_bin;
}

static void mag_coverage_set(uint8_t section) {
    g_magCoverageMask[section / 8] |= (1 << (section % 8));
}

static uint8_t mag_coverage_count() {
    uint8_t count = 0;
    for (uint8_t i = 0; i < kMagCoverageSections; i++) {
        if ((g_magCoverageMask[i / 8] & (1 << (i % 8))) != 0) {
            count++;
        }
    }
    return count;
}

void calibration_reset_mag_cal() {
    memset(g_magSamples, 0, sizeof(g_magSamples));
    memset(g_magCoverageMask, 0, sizeof(g_magCoverageMask));
    g_magSampleCount = 0;
    g_magExpectedRadius = 0.0F;
    g_magFitness = 0.0F;
}

uint16_t calibration_get_mag_sample_count() {
    return g_magSampleCount;
}

uint8_t calibration_get_mag_coverage_pct() {
    return (mag_coverage_count() * 100) / kMagCoverageSections;
}

float calibration_get_mag_fitness() {
    return g_magFitness;
}

mag_feed_result_t calibration_feed_mag_sample(float mx, float my, float mz) {
    if (g_magSampleCount >= kMagMaxSamples) {
        return mag_feed_result_t::BUFFER_FULL;
    }

    // Range check: reject if magnitude outside expected Earth field range
    float mag = sqrtf(mx*mx + my*my + mz*mz);
    if (mag < kMagMinFieldUt || mag > kMagMaxFieldUt) {
        return mag_feed_result_t::REJECTED_RANGE;
    }

    // Angular separation check against recent samples
    if (g_magSampleCount > 0) {
        float nx = mx / mag;
        float ny = my / mag;
        float nz = mz / mag;

        // Check against the most recent kMagRecentWindow samples
        uint16_t check_start = (g_magSampleCount > kMagRecentWindow)
                              ? (g_magSampleCount - kMagRecentWindow) : 0;

        float min_sep_cos = 1.0F - 2.0F / static_cast<float>(kMagMaxSamples);

        for (uint16_t i = check_start; i < g_magSampleCount; i++) {
            float rmag = sqrtf(g_magSamples[i][0]*g_magSamples[i][0]
                             + g_magSamples[i][1]*g_magSamples[i][1]
                             + g_magSamples[i][2]*g_magSamples[i][2]);
            if (rmag >= kMinVectorLength) {
                float dot = (nx * g_magSamples[i][0]
                           + ny * g_magSamples[i][1]
                           + nz * g_magSamples[i][2]) / rmag;
                if (dot > min_sep_cos) {
                    return mag_feed_result_t::REJECTED_CLOSE;
                }
            }
        }
    }

    // Accept sample
    g_magSamples[g_magSampleCount][0] = mx;
    g_magSamples[g_magSampleCount][1] = my;
    g_magSamples[g_magSampleCount][2] = mz;
    g_magSampleCount++;

    // Update coverage grid
    float inv_mag = 1.0F / mag;
    uint8_t section = mag_coverage_section(mx * inv_mag, my * inv_mag, mz * inv_mag);
    mag_coverage_set(section);

    return mag_feed_result_t::ACCEPTED;
}

// --- Sphere fit (Step 1): 4 params [radius, offset_x, offset_y, offset_z] ---

static float calc_sphere_residual(const float sample[3], const float params[kMagSphereParams]) {
    float sx = sample[0] + params[kSphereParamOffX];
    float sy = sample[1] + params[kSphereParamOffY];
    float sz = sample[2] + params[kSphereParamOffZ];
    float len = sqrtf(sx*sx + sy*sy + sz*sz);
    return params[kSphereParamRadius] - len;  // radius - |raw + offset|
}

static void calc_sphere_jacobian(const float sample[3], const float params[kMagSphereParams],
                                  float jacob[kMagSphereParams]) {
    float sx = sample[0] + params[kSphereParamOffX];
    float sy = sample[1] + params[kSphereParamOffY];
    float sz = sample[2] + params[kSphereParamOffZ];
    float len = sqrtf(sx*sx + sy*sy + sz*sz);

    if (len < kMinVectorLength) {
        memset(jacob, 0, kMagSphereParams * sizeof(float));
        return;
    }

    jacob[kSphereParamRadius] = 1.0F;
    jacob[kSphereParamOffX] = -sx / len;
    jacob[kSphereParamOffY] = -sy / len;
    jacob[kSphereParamOffZ] = -sz / len;
}

// Run sphere fit LM solver on the first num_samples entries of g_magSamples
static bool mag_sphere_fit(uint16_t num_samples, float* out_radius, float out_offset[3]) {
    // Initial guess: radius = mean magnitude, offset = 0
    float sum_mag = 0.0F;
    for (uint16_t i = 0; i < num_samples; i++) {
        sum_mag += sqrtf(g_magSamples[i][0]*g_magSamples[i][0]
                      + g_magSamples[i][1]*g_magSamples[i][1]
                      + g_magSamples[i][2]*g_magSamples[i][2]);
    }

    float params[kMagSphereParams] = {
        sum_mag / static_cast<float>(num_samples),  // radius
        0.0F, 0.0F, 0.0F                           // offset
    };

    float best_params[kMagSphereParams];
    memcpy(best_params, params, sizeof(params));
    float best_fitness = lm_mean_sq_residuals(g_magSamples, num_samples, params,
                                              calc_sphere_residual);

    lm_solve(g_magSamples, num_samples, params, best_params, &best_fitness,
             kMagSphereParams, kMagSphereIterations,
             rc::cal_internal::jtj_workspace(),
             rc::cal_internal::jtj_inv_workspace(),
             calc_sphere_residual, calc_sphere_jacobian);

    // Validate sphere fit
    if (best_params[kSphereParamRadius] < kMagMinFieldUt ||
        best_params[kSphereParamRadius] > kMagMaxFieldUt) {
        return false;
    }

    *out_radius = best_params[kSphereParamRadius];
    out_offset[0] = best_params[kSphereParamOffX];
    out_offset[1] = best_params[kSphereParamOffY];
    out_offset[2] = best_params[kSphereParamOffZ];
    return true;
}

// --- Ellipsoid fit (Step 2): 9 params (offset + diag + offdiag) + mag radius ---

static float calc_residual_mag(const float sample[3], const float params[kMagEllipsoidParams]) {
    float sx = sample[0] + params[kParamOffX];
    float sy = sample[1] + params[kParamOffY];
    float sz = sample[2] + params[kParamOffZ];

    float a = params[kParamDiagX] * sx + params[kParamOffdiagXY] * sy + params[kParamOffdiagXZ] * sz;
    float b = params[kParamOffdiagXY] * sx + params[kParamDiagY] * sy + params[kParamOffdiagYZ] * sz;
    float c = params[kParamOffdiagXZ] * sx + params[kParamOffdiagYZ] * sy + params[kParamDiagZ] * sz;

    float len = sqrtf(a*a + b*b + c*c);
    return g_magExpectedRadius - len;
}

static void calc_jacobian_mag(const float sample[3], const float params[kMagEllipsoidParams],
                               float jacob[kMagEllipsoidParams]) {
    float sx = sample[0] + params[kParamOffX];
    float sy = sample[1] + params[kParamOffY];
    float sz = sample[2] + params[kParamOffZ];

    float a = params[kParamDiagX] * sx + params[kParamOffdiagXY] * sy + params[kParamOffdiagXZ] * sz;
    float b = params[kParamOffdiagXY] * sx + params[kParamDiagY] * sy + params[kParamOffdiagYZ] * sz;
    float c = params[kParamOffdiagXZ] * sx + params[kParamOffdiagYZ] * sy + params[kParamDiagZ] * sz;

    float len = sqrtf(a*a + b*b + c*c);
    if (len < kMinVectorLength) {
        memset(jacob, 0, kMagEllipsoidParams * sizeof(float));
        return;
    }

    jacob[kParamOffX] = -((params[kParamDiagX]*a + params[kParamOffdiagXY]*b + params[kParamOffdiagXZ]*c) / len);
    jacob[kParamOffY] = -((params[kParamOffdiagXY]*a + params[kParamDiagY]*b + params[kParamOffdiagYZ]*c) / len);
    jacob[kParamOffZ] = -((params[kParamOffdiagXZ]*a + params[kParamOffdiagYZ]*b + params[kParamDiagZ]*c) / len);
    jacob[kParamDiagX] = -(sx * a / len);
    jacob[kParamDiagY] = -(sy * b / len);
    jacob[kParamDiagZ] = -(sz * c / len);
    jacob[kParamOffdiagXY] = -((sy*a + sx*b) / len);
    jacob[kParamOffdiagXZ] = -((sz*a + sx*c) / len);
    jacob[kParamOffdiagYZ] = -((sz*b + sy*c) / len);
}

// Uniform uint32 for Fisher-Yates. RP2350 TRNG is the target source;
// the shuffle itself is not TRNG-specific (WN-162).
static uint32_t cal_uniform_u32() {
    return get_rand_32();
}

// Fisher-Yates shuffle, then truncate to 2/3
static uint16_t mag_thin_samples(uint16_t count) {
    for (uint16_t i = count - 1; i > 0; i--) {
        uint32_t r = cal_uniform_u32() % (i + 1);
        if (r != i) {
            float tmp[3];
            memcpy(tmp, g_magSamples[i], sizeof(tmp));
            memcpy(g_magSamples[i], g_magSamples[r], sizeof(tmp));
            memcpy(g_magSamples[r], tmp, sizeof(tmp));
        }
    }

    return (count * 2) / 3;
}

static bool mag_ellipsoid_fit(uint16_t num_samples, const float sphere_offset[3],
                               float out_params[kMagEllipsoidParams]) {
    // Seed from sphere fit results
    float params[kMagEllipsoidParams] = {};
    params[kParamOffX] = sphere_offset[0];
    params[kParamOffY] = sphere_offset[1];
    params[kParamOffZ] = sphere_offset[2];
    params[kParamDiagX] = 1.0F;
    params[kParamDiagY] = 1.0F;
    params[kParamDiagZ] = 1.0F;

    float best_params[kMagEllipsoidParams];
    memcpy(best_params, params, sizeof(params));
    float best_fitness = lm_mean_sq_residuals(g_magSamples, num_samples, params,
                                              calc_residual_mag);

    lm_solve(g_magSamples, num_samples, params, best_params, &best_fitness,
             kMagEllipsoidParams, kMagEllipsoidIterations,
             rc::cal_internal::jtj_workspace(),
             rc::cal_internal::jtj_inv_workspace(),
             calc_residual_mag, calc_jacobian_mag);

    memcpy(out_params, best_params, sizeof(best_params));
    g_magFitness = sqrtf(best_fitness);  // RMS residual
    return true;
}

// Validate ellipsoid fit parameters
static bool validate_mag_params(const float params[kMagEllipsoidParams]) {
    for (uint8_t i = kParamOffX; i <= kParamOffZ; i++) {
        if (fabsf(params[i]) > kMagMaxOffset) {
            return false;
        }
    }
    for (uint8_t i = kParamDiagX; i <= kParamDiagZ; i++) {
        if (params[i] < kMagMinDiag || params[i] > kMagMaxDiag) {
            return false;
        }
    }
    for (uint8_t i = kParamOffdiagXY; i <= kParamOffdiagYZ; i++) {
        if (fabsf(params[i]) > kMagMaxOffdiag) {
            return false;
        }
    }

    // Radius validation
    if (g_magExpectedRadius < kMagMinFieldUt || g_magExpectedRadius > kMagMaxFieldUt) {
        return false;
    }

    // Fitness check
    if (g_magFitness > kMagMaxFitness) {
        return false;
    }

    return true;
}

cal_result_t calibration_compute_mag_cal() {
    if (g_magSampleCount < kMagMinSamplesForFit) {
        return CAL_RESULT_NO_DATA;
    }

    // Step 1: Sphere fit on all samples
    float sphere_radius = 0.0F;
    float sphere_offset[3] = {0.0F, 0.0F, 0.0F};

    if (!mag_sphere_fit(g_magSampleCount, &sphere_radius, sphere_offset)) {
        return CAL_RESULT_FIT_FAILED;
    }

    g_magExpectedRadius = sphere_radius;

    // Step 1.5: Fisher-Yates thinning to 2/3
    uint16_t thinned = mag_thin_samples(g_magSampleCount);

    // Step 2: Ellipsoid fit on thinned samples
    float ell_params[kMagEllipsoidParams];
    if (!mag_ellipsoid_fit(thinned, sphere_offset, ell_params)) {
        return CAL_RESULT_FIT_FAILED;
    }

    // Validate
    if (!validate_mag_params(ell_params)) {
        return CAL_RESULT_FIT_FAILED;
    }

    // Store results
    calibration_store_t& cal = rc::cal_internal::store();
    cal.mag.offset.x  = ell_params[kParamOffX];
    cal.mag.offset.y  = ell_params[kParamOffY];
    cal.mag.offset.z  = ell_params[kParamOffZ];
    cal.mag.scale.x   = ell_params[kParamDiagX];
    cal.mag.scale.y   = ell_params[kParamDiagY];
    cal.mag.scale.z   = ell_params[kParamDiagZ];
    cal.mag.offdiag.x = ell_params[kParamOffdiagXY];
    cal.mag.offdiag.y = ell_params[kParamOffdiagXZ];
    cal.mag.offdiag.z = ell_params[kParamOffdiagYZ];
    cal.mag.expected_radius = g_magExpectedRadius;
    cal.mag.status = CAL_STATUS_MAG;

    cal.cal_flags |= CAL_STATUS_MAG;
    calibration_update_crc(&cal);

    return CAL_RESULT_OK;
}
