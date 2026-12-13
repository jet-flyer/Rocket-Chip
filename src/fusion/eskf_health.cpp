// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
#include "fusion/eskf.h"
#include <cmath>

namespace rc {

// ============================================================================
// Named constants
// ============================================================================
namespace {
// Mag state block span: earth_mag(3) + body_mag_bias(3) = 6
constexpr int32_t kMagBlockSpan = 6;

// Minimum baseline P diagonal for growth ratio check.
// Below this, baseline is too small for meaningful ratio comparison.
constexpr float kPGrowthBaselineEpsilon = 1e-6F;

// Quaternion norm deviation tolerance for healthy() check.
// |norm(q) - 1| > this indicates numerical drift or corruption.
constexpr float kQuatNormTolerance = 1e-3F;

// Max plausible gyro bias: 10 dps = 0.175 rad/s.
// Sourced from ICM-20948 ±5°/s ZRO (DS-000189); prototype IMU, not a
// portable ESKF contract (WN-138).
constexpr float kMaxGyroBias = 0.175F;

} // anonymous namespace

// ============================================================================
// zero_p_block: Zero P rows/columns for a contiguous block of states.
// Used by inhibit flag control and clamp_covariance().
// ============================================================================
void ESKF::zero_p_block(int32_t start_idx, int32_t count) {
    for (int32_t i = start_idx; i < start_idx + count; ++i) {
        for (int32_t j = 0; j < eskf::kStateSize; ++j) {
            P.data[i][j] = 0.0F;
            P.data[j][i] = 0.0F;
        }
    }
}

// ============================================================================
// clamp_covariance: Diagonal clamping per council RF-2
// Prevents P from growing unbounded during GPS-denied operation.
// R-8: Codegen adds Q_d to all 24 states (including inhibited ones).
// This function zeroes the inhibited blocks back to 0 after propagation.
// ============================================================================
void ESKF::clamp_core_covariance() {
    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        if (P(eskf::kIdxAttitude + i, eskf::kIdxAttitude + i) > kClampPAttitude) {
            P(eskf::kIdxAttitude + i, eskf::kIdxAttitude + i) = kClampPAttitude;
        }
        if (P(eskf::kIdxPosition + i, eskf::kIdxPosition + i) > kClampPPosition) {
            P(eskf::kIdxPosition + i, eskf::kIdxPosition + i) = kClampPPosition;
        }
        if (P(eskf::kIdxVelocity + i, eskf::kIdxVelocity + i) > kClampPVelocity) {
            P(eskf::kIdxVelocity + i, eskf::kIdxVelocity + i) = kClampPVelocity;
        }
    }
    // Core bias blocks are not clamped — they should converge via updates
}

void ESKF::clamp_extended_covariance() {
    // Codegen adds Q_d to all states. Inhibited blocks must be re-zeroed
    // here — the codegen doesn't know about inhibit flags.
    if (inhibit_mag_states_) {
        zero_p_block(eskf::kIdxEarthMag, kMagBlockSpan);  // earth_mag(3) + body_mag_bias(3)
    } else {
        for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
            if (P(eskf::kIdxEarthMag + i, eskf::kIdxEarthMag + i) > kClampPEarthMag) {
                P(eskf::kIdxEarthMag + i, eskf::kIdxEarthMag + i) = kClampPEarthMag;
            }
            if (P(eskf::kIdxBodyMagBias + i, eskf::kIdxBodyMagBias + i) > kClampPBodyMagBias) {
                P(eskf::kIdxBodyMagBias + i, eskf::kIdxBodyMagBias + i) = kClampPBodyMagBias;
            }
        }
    }

    if (inhibit_wind_states_) {
        zero_p_block(eskf::kIdxWindNE, 2);
    } else {
        for (int32_t i = 0; i < 2; ++i) {
            if (P(eskf::kIdxWindNE + i, eskf::kIdxWindNE + i) > kClampPWind) {
                P(eskf::kIdxWindNE + i, eskf::kIdxWindNE + i) = kClampPWind;
            }
        }
    }

    if (inhibit_baro_bias_) {
        zero_p_block(eskf::kIdxBaroBias, 1);
    } else {
        if (P(eskf::kIdxBaroBias, eskf::kIdxBaroBias) > kClampPBaroBias) {
            P(eskf::kIdxBaroBias, eskf::kIdxBaroBias) = kClampPBaroBias;
        }
    }
}

void ESKF::clamp_covariance() {
    clamp_core_covariance();
    clamp_extended_covariance();
}

// ============================================================================
// healthy: Health check per council RF-3
// Returns false if any of:
//   - P contains NaN or Inf
//   - Enabled P diagonals are not strictly positive
//   - Quaternion norm is far from 1
//   - Biases exceed physical limits
//
// R-1: Inhibit-aware. Inhibited state blocks have P diagonal = 0 (by design).
// diagonal_positive() would return false. Instead, check only enabled state
// block diagonals for strict positivity.
// ============================================================================
// Positive-and-finite checks for health diagonals (UD D or dense P_ii).
static bool diags_positive_finite(const float* d, int32_t begin, int32_t end) {
    for (int32_t i = begin; i < end; ++i) {
        if (!std::isfinite(d[i]) || d[i] <= 0.0F) {
            return false;
        }
    }
    return true;
}

static bool dense_diags_positive(const Mat24& p, int32_t begin, int32_t end) {
    for (int32_t i = begin; i < end; ++i) {
        if (p.data[i][i] <= 0.0F) {
            return false;
        }
    }
    return true;
}

bool ESKF::covariance_diagonals_healthy() const {
    // Authority follows p_repr_ (post-Bierman cascade 2026-07-09):
    // UD → D factors (dense P may be lazy after multi-aid); dense → P diagonals.
    if (p_repr_ == PRepr::UD) {
        if (!diags_positive_finite(bierman_ud_.D, 0, eskf::kIdxEarthMag)) {
            return false;
        }
        if (!inhibit_mag_states_ &&
            !diags_positive_finite(bierman_ud_.D, eskf::kIdxEarthMag,
                                   eskf::kIdxEarthMag + kMagBlockSpan)) {
            return false;
        }
        if (!inhibit_wind_states_ &&
            !diags_positive_finite(bierman_ud_.D, eskf::kIdxWindNE,
                                   eskf::kIdxWindNE + 2)) {
            return false;
        }
        if (!inhibit_baro_bias_ &&
            !diags_positive_finite(bierman_ud_.D, eskf::kIdxBaroBias,
                                   eskf::kIdxBaroBias + 1)) {
            return false;
        }
        return true;
    }

    if (!P.is_finite()) {
        return false;
    }
    if (!dense_diags_positive(P, 0, eskf::kIdxEarthMag)) {
        return false;
    }
    if (!inhibit_mag_states_ &&
        !dense_diags_positive(P, eskf::kIdxEarthMag,
                              eskf::kIdxEarthMag + kMagBlockSpan)) {
        return false;
    }
    if (!inhibit_wind_states_ &&
        !dense_diags_positive(P, eskf::kIdxWindNE, eskf::kIdxWindNE + 2)) {
        return false;
    }
    if (!inhibit_baro_bias_ &&
        !dense_diags_positive(P, eskf::kIdxBaroBias, eskf::kIdxBaroBias + 1)) {
        return false;
    }
    return true;
}

bool ESKF::nominal_state_healthy() const {
    // Quaternion norm: |norm - 1| < kQuatNormTolerance
    // NaN comparison always returns false — check isfinite explicitly.
    const float qnorm = q.norm();
    if (!std::isfinite(qnorm) || fabsf(qnorm - 1.0F) > kQuatNormTolerance) {
        return false;
    }
    // Gyro bias > 10 dps (0.175 rad/s) unrealistic for ICM-20948
    if (gyro_bias.norm() > kMaxGyroBias) {
        return false;
    }
    // Accel bias > 1 m/s² (~100mg) unrealistic
    if (accel_bias.norm() > 1.0F) {
        return false;
    }
    // Velocity sentinel: silent sensor fault divergence (LL Entry 29)
    if (v.norm() >= kMaxHealthyVelocity) {
        return false;
    }
    return true;
}

bool ESKF::healthy() const {
    return covariance_diagonals_healthy() && nominal_state_healthy();
}

// ============================================================================
// check_p_growth: Periodic P-diagonal growth rate check.
// Returns false if position or velocity P diags grew >10× in 30s (diverging).
// Reset cycling guard: >2 resets in 5 min → permanently degraded.
// ============================================================================
// Snapshot P-diagonals for position and velocity into baseline arrays.
void ESKF::snapshot_p_growth_baseline() {
    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        p_growth_baseline_pos_[i] =
            P.data[eskf::kIdxPosition + i][eskf::kIdxPosition + i];
        p_growth_baseline_vel_[i] =
            P.data[eskf::kIdxVelocity + i][eskf::kIdxVelocity + i];
    }
}

// Record a P-growth reset event, flag degraded if cycling.
void ESKF::record_p_growth_reset(uint32_t now_us) {
    if (p_growth_reset_count_ == 0) {
        p_growth_first_reset_us_ = now_us;
    }
    p_growth_reset_count_++;
    if (p_growth_reset_count_ > kPGrowthMaxResetsInWindow &&
        now_us - p_growth_first_reset_us_ < kPGrowthResetWindowUs) {
        p_growth_degraded_ = true;
    }
    p_growth_baseline_set_ = false;
}

bool ESKF::check_p_growth(uint32_t now_us) {
    if (p_growth_degraded_) {
        return false;
    }
    ensure_dense();

    if (!p_growth_baseline_set_) {
        snapshot_p_growth_baseline();
        p_growth_last_check_us_ = now_us;
        p_growth_baseline_set_ = true;
        return true;
    }

    if (now_us - p_growth_last_check_us_ < kPGrowthCheckIntervalUs) {
        return true;
    }

    // Check growth ratio for each axis
    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        float pos_p = P.data[eskf::kIdxPosition + i][eskf::kIdxPosition + i];
        float vel_p = P.data[eskf::kIdxVelocity + i][eskf::kIdxVelocity + i];

        if (p_growth_baseline_pos_[i] > kPGrowthBaselineEpsilon &&
            pos_p > p_growth_baseline_pos_[i] * kPGrowthRatioThreshold) {
            record_p_growth_reset(now_us);
            return false;
        }
        if (p_growth_baseline_vel_[i] > kPGrowthBaselineEpsilon &&
            vel_p > p_growth_baseline_vel_[i] * kPGrowthRatioThreshold) {
            record_p_growth_reset(now_us);
            return false;
        }
    }

    // Update baseline snapshot
    snapshot_p_growth_baseline();
    p_growth_last_check_us_ = now_us;

    // Clear reset counter if window expired
    if (p_growth_reset_count_ > 0 &&
        now_us - p_growth_first_reset_us_ >= kPGrowthResetWindowUs) {
        p_growth_reset_count_ = 0;
    }

    return true;
}

// ============================================================================
// reset_p_growth_baseline: Clear baseline state after filter re-init.
// ============================================================================
void ESKF::reset_p_growth_baseline() {
    p_growth_baseline_set_ = false;
    p_growth_degraded_ = false;
    p_growth_reset_count_ = 0;
}

// ============================================================================
// set_inhibit_mag: Enable/disable earth_mag[15-17] + body_mag_bias[18-20]
// Enabling zeros the block then writes kInitP* on the diagonals (no assert).
// Disabling zeros the P block and the nominal mag states.
// ============================================================================
void ESKF::set_inhibit_mag(bool inhibit) {
    if (inhibit == inhibit_mag_states_) {
        return;  // No change
    }
    ensure_dense();  // Inhibit modifies P directly
    inhibit_mag_states_ = inhibit;
    if (inhibit) {
        // Disabling: zero P block + nominal states
        zero_p_block(eskf::kIdxEarthMag, kMagBlockSpan);
        earth_mag = Vec3();
        body_mag_bias = Vec3();
    } else {
        // Enabling: set P diagonal to initial variance
        zero_p_block(eskf::kIdxEarthMag, kMagBlockSpan);  // Clear any stale cross-covariances
        for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
            P(eskf::kIdxEarthMag + i, eskf::kIdxEarthMag + i) = kInitPEarthMag;
            P(eskf::kIdxBodyMagBias + i, eskf::kIdxBodyMagBias + i) = kInitPBodyMagBias;
        }
    }
}

// ============================================================================
// set_inhibit_wind: Enable/disable wind_NE[21-22]
// ============================================================================
void ESKF::set_inhibit_wind(bool inhibit) {
    if (inhibit == inhibit_wind_states_) {
        return;
    }
    ensure_dense();
    inhibit_wind_states_ = inhibit;
    if (inhibit) {
        zero_p_block(eskf::kIdxWindNE, 2);
        wind_n_ = 0.0F;
        wind_e_ = 0.0F;
    } else {
        zero_p_block(eskf::kIdxWindNE, 2);
        P(eskf::kIdxWindNE + 0, eskf::kIdxWindNE + 0) = kInitPWind;
        P(eskf::kIdxWindNE + 1, eskf::kIdxWindNE + 1) = kInitPWind;
    }
}

// ============================================================================
// set_inhibit_baro_bias: Enable/disable baro_bias[23]
// ============================================================================
void ESKF::set_inhibit_baro_bias(bool inhibit) {
    if (inhibit == inhibit_baro_bias_) {
        return;
    }
    ensure_dense();
    inhibit_baro_bias_ = inhibit;
    if (inhibit) {
        zero_p_block(eskf::kIdxBaroBias, 1);
        baro_bias_ = 0.0F;
    } else {
        zero_p_block(eskf::kIdxBaroBias, 1);
        P(eskf::kIdxBaroBias, eskf::kIdxBaroBias) = kInitPBaroBias;
    }
}

} // namespace rc
