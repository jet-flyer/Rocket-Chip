// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
#include "fusion/eskf.h"
#include <cmath>

namespace rc {

// ============================================================================
// Named constants
// ============================================================================
namespace {

// Minimum innovation variance guard — rejects degenerate S in measurement updates.
// Below this threshold, 1/S would amplify noise catastrophically.
// Numerical floor, not a SKU constant (WN-138).
constexpr float kMinInnovationVariance = 1e-12F;

// Combined position + velocity block span in error state [3..8]
// Used in set_origin() to zero cross-covariance terms for both blocks.
constexpr int32_t kPosVelBlockSpan = 6;


} // anonymous namespace

void ESKF::bierman_kalman_update(int32_t h_idx, float h_value,
                                  float innovation, float r) {
    ensure_ud();
    if (p_repr_ != PRepr::UD) {
        // Measurement dropped — dense P was not factorizable even after repair.
        return;
    }

    static float g_biermanDx[eskf::kStateSize];
    bierman_scalar_update(bierman_ud_, h_idx, h_value, innovation, r,
                          g_biermanDx);

    // Guard: never inject NaN corrections into the nominal state.
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        if (!std::isfinite(g_biermanDx[i])) {
            return;
        }
    }

    // Convert dx array to Mat<N,1> for inject_error_state
    static Mat<eskf::kStateSize, 1> g_dxMat;
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        g_dxMat.data[i][0] = g_biermanDx[i];
    }
    inject_error_state(g_dxMat);
}

float ESKF::scalar_innovation_s(int32_t h_idx, float h_value, float r) const {
    // S = h² P_hh + R. When covariance is UD-factored, dense P is lazy/stale —
    // reconstruct only the needed diagonal: P_ii = Σ_{k≥i} U_ik² D_k.
    float p_hh = 0.0F;
    if (p_repr_ == PRepr::UD) {
        if (h_idx < 0 || h_idx >= eskf::kStateSize) {
            return r;
        }
        for (int32_t k = h_idx; k < eskf::kStateSize; ++k) {
            const float u_ik = bierman_ud_.U[h_idx][k];
            p_hh += u_ik * u_ik * bierman_ud_.D[k];
        }
    } else {
        p_hh = P(h_idx, h_idx);
    }
    return (h_value * h_value * p_hh) + r;
}

// ============================================================================
// update_baro: Barometric altitude measurement update
//
// Measurement model:
//   z = altitudeAglM (positive up)
//   h(x) = -p.z + baro_bias (NED down negated + bias when enabled)
//   H = [0 0 0 | 0 0 -1 | 0...0 | 0...0 | 0 0 | +1]  (1×24, +1 at [23] when enabled)
//   R = kRBaro = 0.033² ≈ 0.001089 m²
//
// Sequential scalar update — no matrix inverse needed.
// Bierman UD scalar P update. Single-threaded Core 0 — no reentrancy concern.
// isfinite() and S > 0 guards.
// ============================================================================
bool ESKF::update_baro(float altitude_agl_m) {
    // Reject non-finite input
    if (!std::isfinite(altitude_agl_m)) {
        return false;
    }

    // H has one non-zero element: H[0][kIdxPosition+2] = -1
    // When baro_bias is enabled, H also has +1 at index 23. However,
    // bierman_kalman_update() only handles single-entry H. This works because:
    //   - When inhibited (default): P[23][*] = 0, K[23] = 0 regardless
    //   - When enabled: baro_bias corrects via cross-covariance P[5][23]
    // Full dual-entry H update deferred until baro_bias proves useful.
    constexpr int32_t kHIdx = eskf::kIdxPosition + 2;  // index 5 (NED-down)
    constexpr float kHValue = -1.0F;

    // Innovation: y = z - h(x)
    // h(x) = -p.z + baro_bias (when baro bias enabled)
    // When inhibited, P[23][*] = 0, so Kalman gain for baro_bias state is zero.
    const float predicted = -p.z + (inhibit_baro_bias_ ? 0.0F : baro_bias_);
    const float innovation = altitude_agl_m - predicted;

    // Phase-aware R: use phase R when configured, baseline otherwise
    const float r = phase_qr_ ? r_active_.r_baro : kRBaro;

    // Innovation covariance: S = H²*P_hh + R (UD-aware when factored)
    const float s = scalar_innovation_s(kHIdx, kHValue, r);

    // Reject degenerate covariance
    if (s < kMinInnovationVariance) {
        return false;
    }

    // NIS for diagnostics
    last_baro_nis_ = (innovation * innovation) / s;

    // Innovation gate
    const float gate_threshold = kBaroInnovationGate * sqrtf(s);
    if (fabsf(innovation) > gate_threshold) {
        ++baro_total_rejects_;
        return false;
    }

    // Push NIS AFTER gate — gated readings have enormous NIS that corrupt the monitor
    if (phase_qr_) {
        innovation_channel_push(&innov_baro_, last_baro_nis_);
    }

    ++baro_total_accepts_;
    bierman_kalman_update(kHIdx, kHValue, innovation, r);
    return true;
}

// ============================================================================
// wrap_pi: Wrap angle to [-π, π]
// Standard approach per ArduPilot wrap_PI().
// ============================================================================
static float wrap_pi(float angle) {
    constexpr float kPi = 3.14159265F;
    constexpr float kTwoPi = 2.0F * kPi;
    // fmodf range is (-2π, 2π), shift to (-π, π)
    angle = fmodf(angle, kTwoPi);
    if (angle > kPi) { angle -= kTwoPi; }
    if (angle < -kPi) { angle += kTwoPi; }
    return angle;
}

// ============================================================================
// update_mag_heading: Magnetometer heading measurement update
//
// Measurement model (ArduPilot/PX4 zero-yaw rotation approach):
//   1. Extract roll, pitch from current q (well-observed by accel)
//   2. Build R_zero = R(roll, pitch, yaw=0) — tilt only, no yaw
//   3. magLevel = R_zero * magBody — level-frame mag (yaw signal preserved)
//   4. headingMeasured = -atan2(magLevel.y, magLevel.x) + declination
//   5. headingPredicted = yaw from q (ZYX Euler extraction)
//   6. innovation = wrap_pi(headingMeasured - headingPredicted)  // z − h(x)
//
//   H ≈ [0, 0, 1, 0...0] (yaw-only, level-flight approximation)
//   R = kRMagHeading (~0.00757 rad²), inflated under interference
//
// Reference: ArduPilot fuseEulerYaw(), PX4 ECL fuseHeading()
//   Both use the zero-yaw rotation to separate tilt compensation from
//   heading measurement. The full rotation R(q)*magBody would recover
//   the NED field direction (constant, independent of heading).
//
// Heading-only H has no entries on mag states 15-20. Those states are
// fused by update_mag_3axis when uninhibited, not by this function.
//
// Two-tier interference detection (council modification):
//   25-50% magnitude deviation: inflate R by 10x
//   >50% deviation: hard reject
//
// Sequential scalar update — same pattern as update_baro().
// Bierman UD scalar P update.
// ============================================================================
// Compute effective R after two-tier interference detection.
// Returns negative if hard-rejected (>50% deviation).
static float mag_interference_r(float mag_norm,
                                OptionalParam<float> expected_magnitude) {
    float r_effective = ESKF::kRMagHeading;
    if (expected_magnitude.enabled) {
        if (!std::isfinite(expected_magnitude.value) ||
            expected_magnitude.value <= 0.0F) {
            return -1.0F;
        }
        const float deviation = fabsf(mag_norm - expected_magnitude.value)
                              / expected_magnitude.value;
        if (deviation > ESKF::kMagInterferenceRejectThreshold) { return -1.0F; }
        if (deviation > ESKF::kMagInterferenceThreshold) {
            r_effective = ESKF::kRMagHeading * ESKF::kMagInterferenceRScale;
        }
    }
    return r_effective;
}

// Compute effective mag R: interference → phase R → tilt inflation.
// Returns negative if hard-rejected (>50% interference or >60° tilt).
float ESKF::compute_mag_r(float mag_norm,
                          OptionalParam<float> expected_magnitude,
                          float tilt) const {
    float r = mag_interference_r(mag_norm, expected_magnitude);
    if (r < 0.0F) { return -1.0F; }

    // Phase-aware R baseline
    if (phase_qr_) {
        const float ratio = r / kRMagHeading;
        r = r_active_.r_mag * ratio;
    }

    // Tilt-conditional R inflation
    if (tilt > kMagTiltMaxRad) { return -1.0F; }
    if (tilt > kMagTiltThresholdRad) {
        const float frac = (tilt - kMagTiltThresholdRad)
                         / (kMagTiltMaxRad - kMagTiltThresholdRad);
        r *= (1.0F + kMagTiltRInflationMax * frac);
    }
    return r;
}

bool ESKF::update_mag_heading(const Vec3& mag_body,
                              OptionalParam<float> expected_magnitude,
                              float declination_rad) {
    if (!std::isfinite(mag_body.x) || !std::isfinite(mag_body.y) ||
        !std::isfinite(mag_body.z) || !std::isfinite(declination_rad)) {
        return false;
    }
    const float mag_norm = mag_body.norm();
    if (mag_norm < kMagMinMagnitude) { return false; }

    const Vec3 euler = q.to_euler();
    const float tilt = sqrtf(euler.x * euler.x + euler.y * euler.y);
    const float r_effective = compute_mag_r(mag_norm, expected_magnitude, tilt);
    if (r_effective < 0.0F) {
        ++mag_consecutive_rejects_;
        ++mag_total_rejects_;
        return false;
    }

    const Quat q_zero_yaw = Quat::from_euler(euler.x, euler.y, 0.0F);
    const Vec3 mag_level = q_zero_yaw.rotate(mag_body);

    // Measured heading (mag North + declination), predicted heading (Euler yaw)
    const float heading_measured = wrap_pi(-atan2f(mag_level.y, mag_level.x)
                                           + declination_rad);
    const float innovation = wrap_pi(heading_measured - euler.z);

    constexpr int32_t kHIdx = eskf::kIdxAttitude + 2;  // yaw index
    const float s = scalar_innovation_s(kHIdx, 1.0F, r_effective);
    if (s < kMinInnovationVariance) { return false; }

    last_mag_nis_ = (innovation * innovation) / s;

    // 300σ gate (ArduPilot EKF3 match). Physically untriggerable since
    // max innovation (π rad) < 300×√R ≈ 26 rad. Kept for symmetry with
    // baro/GPS/ZUPT update pattern.
    if (fabsf(innovation) > kMagInnovationGate * sqrtf(s)) {
        ++mag_consecutive_rejects_;
        ++mag_total_rejects_;
        return false;
    }

    // Push NIS AFTER gate
    if (phase_qr_) {
        innovation_channel_push(&innov_mag_, last_mag_nis_);
    }

    mag_consecutive_rejects_ = 0;
    ++mag_total_accepts_;
    bierman_kalman_update(kHIdx, 1.0F, innovation, r_effective);
    return true;
}

// ============================================================================
// update_mag_3axis: full 3D magnetometer fusion
//
// Measurement model:
//   z_observed = magBody (calibrated, body frame)
//   z_predicted = R(q) * earth_mag + body_mag_bias (body frame)
//   innovation = magBody - z_predicted (per axis)
//
// Sequential H=1 updates on NED earth_mag then body_mag_bias using
// the body-frame residual. earthFieldNed is |B| pre-check only.
// ============================================================================
// Sequential 3-axis scalar updates for mag states.
// Returns max NIS across all accepted axes.
float ESKF::fuse_mag_axes(const float innov[3], float r_per_axis) {
    float max_nis = 0.0F;
    // Earth mag states [15-17]
    for (int32_t axis = 0; axis < 3; ++axis) {
        const int32_t h_idx = eskf::kIdxEarthMag + axis;
        const float s = scalar_innovation_s(h_idx, 1.0F, r_per_axis);
        if (s >= kMinInnovationVariance &&
            fabsf(innov[axis]) <= 5.0F * sqrtf(s)) {
            const float nis = (innov[axis] * innov[axis]) / s;
            if (nis > max_nis) { max_nis = nis; }
            bierman_kalman_update(h_idx, 1.0f, innov[axis], r_per_axis);
        }
    }
    // Body mag bias states [18-20]
    for (int32_t axis = 0; axis < 3; ++axis) {
        const int32_t h_idx = eskf::kIdxBodyMagBias + axis;
        const float s = scalar_innovation_s(h_idx, 1.0F, r_per_axis);
        if (s >= kMinInnovationVariance &&
            fabsf(innov[axis]) <= 5.0F * sqrtf(s)) {
            bierman_kalman_update(h_idx, 1.0f, innov[axis], r_per_axis);
        }
    }
    return max_nis;
}

// Magnitude pre-check: reject if measured |B| deviates >25% from expected
static bool mag_magnitude_ok(const Vec3& mag_body, const Vec3& earth_field_ned) {
    const float expected_mag = earth_field_ned.norm();
    if (expected_mag < 1.0F) { return true; }  // No expected field to compare
    const float ratio = mag_body.norm() / expected_mag;
    return (ratio >= 0.75F && ratio <= 1.25F);
}

bool ESKF::update_mag_3axis(const Vec3& mag_body, const Vec3& earth_field_ned,
                            float r_per_axis) {
    if (inhibit_mag_states_) { return false; }
    if (!std::isfinite(mag_body.x) || !std::isfinite(mag_body.y) ||
        !std::isfinite(mag_body.z)) { return false; }

    if (!mag_magnitude_ok(mag_body, earth_field_ned)) {
        ++mag_consecutive_rejects_;
        ++mag_total_rejects_;
        return false;
    }

    // Predicted body-frame mag: R(q) * earth_mag + body_mag_bias
    const Vec3 mag_pred_body = q.rotate(earth_mag) + body_mag_bias;

    // Innovation in body frame (measured - predicted)
    const float innov[3] = {
        mag_body.x - mag_pred_body.x,
        mag_body.y - mag_pred_body.y,
        mag_body.z - mag_pred_body.z
    };

    // Fuse 3 earth_mag + 3 body_mag_bias via sequential scalar updates
    last_mag_nis_ = fuse_mag_axes(innov, r_per_axis);
    mag_consecutive_rejects_ = 0;
    ++mag_total_accepts_;

    return true;
}

// ============================================================================
// reset_mag_heading: Force-reset yaw after sustained rejection.
// ArduPilot alignYawAngle() / PX4 resetMagHeading() pattern.
// Zeroes yaw cross-covariances to prevent stale correlations from
// corrupting subsequent updates. Navigation states may briefly wobble
// after heading reset; settles in 2-3s with GPS aiding.
// ============================================================================
void ESKF::reset_mag_heading(float heading_measured) {
    ensure_dense();  // Modifies P directly
    constexpr int32_t kYawIdx = eskf::kIdxAttitude + 2;
    const Vec3 euler = q.to_euler();

    q = Quat::from_euler(euler.x, euler.y, heading_measured);
    q = q.normalized();

    P(kYawIdx, kYawIdx) = kInitPAttitude;
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        if (i != kYawIdx) {
            P(kYawIdx, i) = 0.0F;
            P(i, kYawIdx) = 0.0F;
        }
    }

    mag_consecutive_rejects_ = 0;
    ++mag_resets_;
}

// ============================================================================
// update_zupt: Zero-velocity pseudo-measurement
//
// Checks stationarity from raw IMU data, then applies v=[0,0,0] as
// three sequential scalar updates on velocity states [6..8].
//
// Stationarity criteria (same as init() RF-5):
//   |accelNorm - g| < kStationaryAccelTol  (±0.1g)
//   gyroNorm < kStationaryGyroMax           (<0.02 rad/s)
//
// Each scalar update: H has a single 1 at velocity index.
//   y = 0 - v[axis], S = P[idx][idx] + R, K = P[:,idx] / S
// Three sequential updates are numerically equivalent to a single
// 3×3 block update when off-diagonal velocity covariances are small.
//
// ArduPilot EKF3: zeroPosVelUpdate() when onGround.
// PX4 ECL: zero_velocity_update() in ekf_helper.cpp.
// ============================================================================
bool ESKF::update_zupt(const Vec3& accel_meas, const Vec3& gyro_meas) {
    // Guard: reject non-finite input
    if (!std::isfinite(accel_meas.x) || !std::isfinite(accel_meas.y) ||
        !std::isfinite(accel_meas.z) || !std::isfinite(gyro_meas.x) ||
        !std::isfinite(gyro_meas.y) || !std::isfinite(gyro_meas.z)) {
        last_zupt_active_ = false;
        return false;
    }

    // Stationarity check (RF-5 thresholds)
    const float accel_norm = accel_meas.norm();
    const float gyro_norm = gyro_meas.norm();
    if (fabsf(accel_norm - kGravity) > kStationaryAccelTol ||
        gyro_norm > kStationaryGyroMax) {
        last_zupt_active_ = false;
        ++zupt_total_rejects_;
        return false;
    }

    last_zupt_active_ = true;

    // Three sequential scalar updates: v_n=0, v_e=0, v_d=0
    float max_nis = 0.0F;
    const float v_components[3] = { v.x, v.y, v.z };

    for (int32_t axis = 0; axis < 3; ++axis) {
        const int32_t k_h_idx = eskf::kIdxVelocity + axis;
        const float innovation = -v_components[axis];  // y = 0 - v[axis]
        const float s = scalar_innovation_s(k_h_idx, 1.0F, kRZupt);
        if (s >= kMinInnovationVariance) {
            // NIS
            const float nis = (innovation * innovation) / s;
            if (nis > max_nis) {
                max_nis = nis;
            }

            // Innovation gate
            const float gate_threshold = kZuptInnovationGate * sqrtf(s);
            if (fabsf(innovation) <= gate_threshold) {
                bierman_kalman_update(k_h_idx, 1.0F, innovation, kRZupt);
            }
        }
    }

    last_zupt_nis_ = max_nis;
    ++zupt_total_accepts_;
    return true;
}

// ============================================================================
// update_zupt (state-aware overload): When on_pad is true, skips IMU
// stationarity check and uses tighter R. The flight state machine guarantees
// stationarity in IDLE/ARMED — no need to infer it from sensor data.
// ArduPilot EKF3 onGround, PX4 ECL vehicle_at_rest.
// ============================================================================
bool ESKF::update_zupt(const Vec3& accel_meas, const Vec3& gyro_meas,
                        bool on_pad) {
    if (!on_pad) {
        return update_zupt(accel_meas, gyro_meas);
    }

    // On pad: skip stationarity check, use tight R
    if (!std::isfinite(accel_meas.x) || !std::isfinite(gyro_meas.x)) {
        last_zupt_active_ = false;
        return false;
    }

    last_zupt_active_ = true;

    float max_nis = 0.0F;
    const float v_components[3] = { v.x, v.y, v.z };

    for (int32_t axis = 0; axis < 3; ++axis) {
        const int32_t k_h_idx = eskf::kIdxVelocity + axis;
        const float innovation = -v_components[axis];
        const float s = scalar_innovation_s(k_h_idx, 1.0F, kRZuptOnPad);
        if (s >= kMinInnovationVariance) {
            const float nis = (innovation * innovation) / s;
            if (nis > max_nis) {
                max_nis = nis;
            }

            const float gate_threshold = kZuptInnovationGate * sqrtf(s);
            if (fabsf(innovation) <= gate_threshold) {
                bierman_kalman_update(k_h_idx, 1.0F, innovation, kRZuptOnPad);
            }
        }
    }

    last_zupt_nis_ = max_nis;
    ++zupt_total_accepts_;
    return true;
}

// ============================================================================
// set_origin: Establish NED frame origin from first quality GPS fix
// HDOP must be <= kGpsMaxHdopForOrigin.
// Reset position/velocity P to GPS-derived uncertainty.
// Without this, stale cross-covariances from pre-origin drift corrupt
// the Kalman gain for subsequent baro updates, causing bNIS explosion.
// ArduPilot EKF3: ResetPosition() reinitializes P and zeros cross-terms.
// ============================================================================
bool ESKF::set_origin(double lat_rad, double lon_rad, float alt_m, float hdop) {
    if (has_origin_) {
        return false;  // Origin already set
    }
    if (hdop > kGpsMaxHdopForOrigin) {
        return false;  // Geometry too poor for origin
    }
    ensure_dense();  // Modifies P directly

    origin_lat_rad_ = lat_rad;
    origin_lon_rad_ = lon_rad;
    origin_alt_m_ = alt_m;
    cos_origin_lat_ = cosf(static_cast<float>(lat_rad));
    has_origin_ = true;

    // Reset position/velocity P to GPS-derived uncertainty.
    // Without this, stale cross-covariances corrupt baro Kalman gain.
    const float r_pos = kSigmaGpsPosBase * fmaxf(hdop, 1.0F);
    const float p_pos = r_pos * r_pos;  // Position variance from GPS quality
    const float p_vel = kRGpsVel;       // Velocity variance (fixed)

    // Zero ALL cross-covariance terms involving position [3..5] and velocity [6..8]
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        for (int32_t j = eskf::kIdxPosition; j < eskf::kIdxPosition + kPosVelBlockSpan; ++j) {
            P.data[i][j] = 0.0F;
            P.data[j][i] = 0.0F;
        }
    }
    // Set position diagonal
    P.data[eskf::kIdxPosition + 0][eskf::kIdxPosition + 0] = p_pos;  // North
    P.data[eskf::kIdxPosition + 1][eskf::kIdxPosition + 1] = p_pos;  // East
    P.data[eskf::kIdxPosition + 2][eskf::kIdxPosition + 2] = p_pos * kSigmaGpsVertScale * kSigmaGpsVertScale;  // Down
    // Set velocity diagonal
    P.data[eskf::kIdxVelocity + 0][eskf::kIdxVelocity + 0] = p_vel;
    P.data[eskf::kIdxVelocity + 1][eskf::kIdxVelocity + 1] = p_vel;
    P.data[eskf::kIdxVelocity + 2][eskf::kIdxVelocity + 2] = p_vel;

    return true;
}

// ============================================================================
// reset_origin: Re-center NED frame, adjusting p for continuity
// Computes absolute geodetic from old origin + p, stores new origin,
// reprojects p into the new frame. Net effect: p becomes near-zero.
// Absolute position must be preserved.
// ============================================================================
void ESKF::reset_origin(double new_lat_rad, double new_lon_rad, float new_alt_m) {
    if (!has_origin_) {
        return;
    }

    // Save current absolute geodetic position (reverse flat-earth, in double)
    double abs_lat = origin_lat_rad_
        + static_cast<double>(p.x) / static_cast<double>(kEarthRadius);
    double abs_lon = origin_lon_rad_
        + static_cast<double>(p.y) / (static_cast<double>(kEarthRadius)
                                       * static_cast<double>(cos_origin_lat_));
    float abs_alt = origin_alt_m_ - p.z;  // NED down: alt = origin_alt - down

    // Store new origin
    origin_lat_rad_ = new_lat_rad;
    origin_lon_rad_ = new_lon_rad;
    origin_alt_m_ = new_alt_m;
    cos_origin_lat_ = cosf(static_cast<float>(new_lat_rad));

    // Reproject absolute position into new frame
    p = geodetic_to_ned(abs_lat, abs_lon, abs_alt);
}

// ============================================================================
// reset_velocity: Zero velocity + reset P velocity block.
// Flight Director API for state transitions.
// Pattern: same as set_origin() P-reset for velocity block (lines 996-1010).
// ============================================================================
void ESKF::reset_velocity() {
    ensure_dense();
    v = Vec3();
    // Zero cross-covariances for velocity states [6..8]
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        for (int32_t j = eskf::kIdxVelocity;
             j < eskf::kIdxVelocity + eskf::kBlockSize; ++j) {
            P.data[i][j] = 0.0F;
            P.data[j][i] = 0.0F;
        }
    }
    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        P.data[eskf::kIdxVelocity + i][eskf::kIdxVelocity + i] =
            kInitPVelocity;
    }
}

// ============================================================================
// reset_position: Zero position + reset P position block.
// Flight Director API for state transitions.
// ============================================================================
void ESKF::reset_position() {
    ensure_dense();
    p = Vec3();
    // Zero cross-covariances for position states [3..5]
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        for (int32_t j = eskf::kIdxPosition;
             j < eskf::kIdxPosition + eskf::kBlockSize; ++j) {
            P.data[i][j] = 0.0F;
            P.data[j][i] = 0.0F;
        }
    }
    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        P.data[eskf::kIdxPosition + i][eskf::kIdxPosition + i] =
            kInitPPosition;
    }
}

// ============================================================================
// geodetic_to_ned: Convert WGS84 geodetic to local NED frame
// Critical (council C-5): subtraction in double before float cast.
// Flat-earth approximation — valid within ~100km of origin.
// ArduPilot: Location::get_distance_NED(), same formula.
// ============================================================================
Vec3 ESKF::geodetic_to_ned(double lat_rad, double lon_rad, float alt_m) const {
    if (!has_origin_) {
        return Vec3(0.0F, 0.0F, 0.0F);
    }

    // Double-precision subtraction before float cast (council C-5)
    float north = static_cast<float>(
        (lat_rad - origin_lat_rad_) * static_cast<double>(kEarthRadius));
    float east = static_cast<float>(
        (lon_rad - origin_lon_rad_) * static_cast<double>(kEarthRadius)
        * static_cast<double>(cos_origin_lat_));
    float down = -(alt_m - origin_alt_m_);

    return Vec3(north, east, down);
}

// ============================================================================
// update_gps_position: 3 sequential scalar updates on position (N, E, D)
//
// R per axis:
//   Horizontal (N, E): (kSigmaGpsPosBase * max(hdop, 1))²
//   Vertical (D): rHoriz * kSigmaGpsVertScale² (or VDOP-based if vdop > 0)
//
// Same sequential scalar update pattern as update_zupt().
// ArduPilot EKF3: FuseVelPosNED(), PX4: fuseHorizontalPosition()/fuseVerticalPosition().
// ============================================================================
bool ESKF::update_gps_position(const Vec3& gps_ned, float hdop, float vdop) {
    if (!std::isfinite(gps_ned.x) || !std::isfinite(gps_ned.y) ||
        !std::isfinite(gps_ned.z)) {
        return false;
    }
    if (!has_origin_) { return false; }

    // Compute R per axis: horizontal from HDOP, vertical from VDOP or scaled horiz
    // Phase-aware R: phase R replaces baseline before HDOP scaling
    const float r_base = phase_qr_ ? r_active_.r_gps_pos : kRGpsPosDefault;
    const float hdop_clamped = (hdop > 1.0F) ? hdop : 1.0F;
    const float r_horiz = r_base * hdop_clamped * hdop_clamped;
    float r_vert = 0.0F;
    if (vdop > 0.0F) {
        const float vdop_clamped = (vdop > 1.0F) ? vdop : 1.0F;
        const float sigma_v = kSigmaGpsPosBase * vdop_clamped;
        r_vert = sigma_v * sigma_v;
    } else {
        r_vert = r_horiz * kSigmaGpsVertScale * kSigmaGpsVertScale;
    }

    const float r_values[3] = { r_horiz, r_horiz, r_vert };
    const int32_t indices[3] = { eskf::kIdxPosN, eskf::kIdxPosE, eskf::kIdxPosD };
    const float p_components[3] = { p.x, p.y, p.z };
    const float gps_components[3] = { gps_ned.x, gps_ned.y, gps_ned.z };
    float max_nis = 0.0F;

    for (int32_t axis = 0; axis < 3; ++axis) {
        const int32_t k_h_idx = indices[axis];
        const float r_noise = r_values[axis];
        const float innovation = gps_components[axis] - p_components[axis];
        const float s = scalar_innovation_s(k_h_idx, 1.0F, r_noise);
        if (s >= kMinInnovationVariance) {
            const float nis = (innovation * innovation) / s;

            if (fabsf(innovation) <= kGpsPositionGate * sqrtf(s)) {
                // Track max NIS only from accepted readings
                if (nis > max_nis) { max_nis = nis; }

                bierman_kalman_update(k_h_idx, 1.0F, innovation, r_noise);
            }
        }
    }

    last_gps_pos_nis_ = max_nis;

    // Push NIS AFTER gate
    if (phase_qr_ && max_nis > 0.0F) {
        innovation_channel_push(&innov_gps_pos_, last_gps_pos_nis_);
    }

    ++gps_pos_total_accepts_;
    return true;
}

// ============================================================================
// update_gps_velocity: 2 sequential scalar updates on velocity (N, E only)
//
// Vertical velocity from GPS is unreliable — baro + IMU handle vertical.
// ArduPilot EKF3: FuseVelPosNED() with velocity axes.
// Only indices [6..7], not [6..8].
// ============================================================================
bool ESKF::update_gps_velocity(float v_north, float v_east) {
    // Guard: reject non-finite input
    if (!std::isfinite(v_north) || !std::isfinite(v_east)) {
        return false;
    }

    const int32_t indices[2] = { eskf::kIdxVelN, eskf::kIdxVelE };
    const float gps_vel[2] = { v_north, v_east };
    const float v_components[2] = { v.x, v.y };

    float max_nis = 0.0F;

    for (int32_t axis = 0; axis < 2; ++axis) {
        const int32_t k_h_idx = indices[axis];

        // Innovation: y = z - h(x) = gpsVel[axis] - v[axis]
        const float innovation = gps_vel[axis] - v_components[axis];

        // Phase-aware R
        const float r = phase_qr_ ? r_active_.r_gps_vel : kRGpsVel;

        // Innovation covariance: S = h² P_hh + R (UD-aware)
        const float s = scalar_innovation_s(k_h_idx, 1.0F, r);
        if (s >= kMinInnovationVariance) {
            // NIS
            const float nis = (innovation * innovation) / s;

            // Innovation gate
            const float gate_threshold = kGpsVelocityGate * sqrtf(s);
            if (fabsf(innovation) <= gate_threshold) {
                // Track max NIS only from accepted readings
                if (nis > max_nis) {
                    max_nis = nis;
                }

                bierman_kalman_update(k_h_idx, 1.0F, innovation, r);
            }
        }
    }

    last_gps_vel_nis_ = max_nis;

    // Push NIS AFTER gate
    if (phase_qr_ && max_nis > 0.0F) {
        innovation_channel_push(&innov_gps_vel_, last_gps_vel_nis_);
    }

    ++gps_vel_total_accepts_;
    return true;
}

} // namespace rc
