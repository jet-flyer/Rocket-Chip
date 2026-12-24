// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
#include "fusion/eskf.h"
#include "fusion/eskf_codegen.h"

#include <cmath>
#include <cstdlib>

// R3: Compile-time sync — fail build if codegen constants drift from eskf.h.
// These compare two named constexpr constants for exact identity (the whole
// point of the drift guard). -Wfloat-equal targets the runtime-rounding hazard,
// which cannot arise comparing two compile-time literals — so it's suppressed
// for this block only (re-enabled by the pop). NOT a runtime float compare.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
static_assert(codegen::kSigmaGyro == rc::ESKF::kSigmaGyro,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
static_assert(codegen::kSigmaAccel == rc::ESKF::kSigmaAccel,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
static_assert(codegen::kSigmaGyroBiasWalk == rc::ESKF::kSigmaGyroBiasWalk,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
static_assert(codegen::kSigmaAccelBiasWalk == rc::ESKF::kSigmaAccelBiasWalk,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
static_assert(codegen::kSigmaEarthMagWalk == rc::ESKF::kSigmaEarthMagWalk,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
static_assert(codegen::kSigmaBodyMagBiasWalk == rc::ESKF::kSigmaBodyMagBiasWalk,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
static_assert(codegen::kSigmaWindWalk == rc::ESKF::kSigmaWindWalk,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
static_assert(codegen::kSigmaBaroBiasWalk == rc::ESKF::kSigmaBaroBiasWalk,
              "codegen sigma mismatch -- re-run scripts/generate_fpft.py");
#pragma GCC diagnostic pop

namespace rc {

// ============================================================================
// Helper: 3x3 skew-symmetric matrix from vector
// [v]_x = | 0  -vz  vy |
//          | vz  0  -vx |
//          |-vy  vx  0  |
// Solà (2017) Eq. 9
// ============================================================================
static Mat3 skew(const Vec3& v) {
    Mat3 m;
    m(0, 1) = -v.z;  m(0, 2) =  v.y;
    m(1, 0) =  v.z;  m(1, 2) = -v.x;
    m(2, 0) = -v.y;  m(2, 1) =  v.x;
    return m;
}

// ============================================================================
// Helper: extract 3x3 rotation matrix from quaternion as Mat3
// ============================================================================
static Mat3 quat_to_dcm(const Quat& q) {
    float m9[kDcmElements];
    q.to_rotation_matrix(m9);
    Mat3 rot_mat;
    rot_mat(0, 0) = m9[0 * kDcmRows + 0]; rot_mat(0, 1) = m9[0 * kDcmRows + 1]; rot_mat(0, 2) = m9[0 * kDcmRows + 2];
    rot_mat(1, 0) = m9[1 * kDcmRows + 0]; rot_mat(1, 1) = m9[1 * kDcmRows + 1]; rot_mat(1, 2) = m9[1 * kDcmRows + 2];
    rot_mat(2, 0) = m9[2 * kDcmRows + 0]; rot_mat(2, 1) = m9[2 * kDcmRows + 1]; rot_mat(2, 2) = m9[2 * kDcmRows + 2];
    return rot_mat;
}

// ============================================================================
// init: Initialize ESKF from stationary IMU reading
// ============================================================================
bool ESKF::init(const Vec3& accel_meas, const Vec3& gyro_meas) {
    // RF-5: stationarity check — reject if not approximately stationary
    const float accel_mag = accel_meas.norm();
    if (fabsf(accel_mag - kGravity) > kStationaryAccelTol) {
        return false;
    }
    if (gyro_meas.norm() > kStationaryGyroMax) {
        return false;
    }

    // Derive initial attitude from gravity vector direction.
    // The accelerometer measures -g in body frame when stationary.
    // We want the quaternion that rotates body frame to NED, where
    // gravity is [0, 0, +g].
    //
    // Body-frame gravity measurement: accelMeas ≈ -R^T * g_ned
    // So body-frame "down" direction = -accelMeas.normalized()
    // We need R that maps body-down to NED-down [0,0,1].
    const Vec3 body_down = (accel_meas * -1.0F).normalized();
    const Vec3 ned_down(0.0F, 0.0F, 1.0F);
    q = Quat::from_two_vectors(body_down, ned_down);
    q.normalize();

    // Initialize position, velocity, biases to zero (stationary on pad)
    p = Vec3();
    v = Vec3();
    accel_bias = Vec3();
    gyro_bias = Vec3();

    // Zero extended states
    earth_mag = Vec3();
    body_mag_bias = Vec3();
    wind_n_ = 0.0F;
    wind_e_ = 0.0F;
    baro_bias_ = 0.0F;

    // All extended states start inhibited
    inhibit_mag_states_ = true;
    inhibit_wind_states_ = true;
    inhibit_baro_bias_ = true;

    // Initialize P diagonal per eskf.h constants
    // Extended states: P = 0 (inhibited by default)
    P.set_zero();
    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        P(eskf::kIdxAttitude + i, eskf::kIdxAttitude + i)  = kInitPAttitude;
        P(eskf::kIdxPosition + i, eskf::kIdxPosition + i)  = kInitPPosition;
        P(eskf::kIdxVelocity + i, eskf::kIdxVelocity + i)  = kInitPVelocity;
        P(eskf::kIdxAccelBias + i, eskf::kIdxAccelBias + i) = kInitPAccelBias;
        P(eskf::kIdxGyroBias + i, eskf::kIdxGyroBias + i)  = kInitPGyroBias;
    }
    // P[15..23] stays zero — inhibited states have no covariance

    p_repr_ = PRepr::DENSE;  // Fresh P from init — always dense

    initialized_ = true;
    last_propagation_dt_ = 0.0F;
    return true;
}

// ============================================================================
// propagate_nominal: First-order Euler integration of nominal state
// Solà (2017) §5.3, Eq. 221-225
// ============================================================================
void ESKF::propagate_nominal(const Vec3& accel_meas, const Vec3& gyro_meas,
                              float dt) {
    // Bias-corrected measurements
    const Vec3 accel_body = accel_meas - accel_bias;
    const Vec3 gyro_body = gyro_meas - gyro_bias;

    // Rotation matrix: body-to-NED
    const Mat3 rot_mat = quat_to_dcm(q);

    // True acceleration in NED frame.
    // Accelerometer measures specific force: f = a_true - g (in body frame).
    // True acceleration: a_true = R * f_body + g_ned
    // where g_ned = [0, 0, +g] (gravity points down in NED).
    // Solà (2017) Eq. 221.
    Vec3 accel_ned;
    accel_ned.x = rot_mat(0, 0) * accel_body.x + rot_mat(0, 1) * accel_body.y + rot_mat(0, 2) * accel_body.z;
    accel_ned.y = rot_mat(1, 0) * accel_body.x + rot_mat(1, 1) * accel_body.y + rot_mat(1, 2) * accel_body.z;
    accel_ned.z = rot_mat(2, 0) * accel_body.x + rot_mat(2, 1) * accel_body.y + rot_mat(2, 2) * accel_body.z;
    accel_ned.z += kGravity;

    // Position: p += v * dt + 0.5 * a * dt^2  (simplified to first order: p += v * dt)
    // Using first-order for simplicity — the dt^2 term is small at nominal ESKF rate (~116-200 Hz)
    p += v * dt;

    // Velocity: v += a_ned * dt
    v += accel_ned * dt;

    // Quaternion: q ← q ⊗ Exp(gyroBody * dt)
    // First-order: q ← q ⊗ [1, gyroBody*dt/2]
    const Vec3 delta_theta = gyro_body * dt;
    const Quat dq = Quat::from_small_angle(delta_theta);
    q = q * dq;
    q.normalize();
}

// ============================================================================
// build_F: Error-state transition matrix F_x (24×24)
// F_x = I + dt * F_delta
// Solà (2017) §5.3.3, Eq. 269
//
// F_delta block structure (named indices from eskf_state.h):
//   [att]  | -[ω]_x     0      0      0     -I    0   0   0   0  |
//   [pos]  |    0        0      I      0      0    0   0   0   0  |
//   [vel]  | -R[a]_x    0      0     -R      0    0   0   0   0  |
//   [ab]   |    0        0      0      0      0    0   0   0   0  |
//   [gb]   |    0        0      0      0      0    0   0   0   0  |
//   [emag] |    0        0      0      0      0    0   0   0   0  |
//   [bmag] |    0        0      0      0      0    0   0   0   0  |
//   [wind] |    0        0      0      0      0    0   0   0   0  |
//   [bbias]|    0        0      0      0      0    0   0   0   0  |
//
// States 15-23: identity F propagation (no coupling to core states).
// Where: ω = gyroBody (bias-corrected), a = accelBody (bias-corrected),
//         R = body-to-NED DCM, [·]_x = skew-symmetric matrix
// ============================================================================
void ESKF::build_F(Mat24& out, const Quat& q, const Vec3& accel_body,
                    const Vec3& gyro_body, float dt) {
    out.set_identity();

    const Mat3 rot_mat = quat_to_dcm(q);
    const Mat3 skew_omega = skew(gyro_body);
    const Mat3 skew_accel = skew(accel_body);

    // Attitude block: F[att, att] = I - dt * [ω]_x
    // (identity already set, subtract dt * skewOmega)
    const Mat3 neg_dt_skew_omega = skew_omega * (-dt);
    for (int32_t r = 0; r < 3; ++r) {
        for (int32_t c = 0; c < 3; ++c) {
            out(eskf::kIdxAttitude + r, eskf::kIdxAttitude + c) += neg_dt_skew_omega(r, c);
        }
    }

    // Attitude-GyroBias block: F[att, gb] = -I * dt
    for (int32_t i = 0; i < 3; ++i) {
        out(eskf::kIdxAttitude + i, eskf::kIdxGyroBias + i) = -dt;
    }

    // Position-Velocity block: F[pos, vel] = I * dt
    for (int32_t i = 0; i < 3; ++i) {
        out(eskf::kIdxPosition + i, eskf::kIdxVelocity + i) = dt;
    }

    // Velocity-Attitude block: F[vel, att] = -R * [a]_x * dt
    // = -dt * R * skew(accelBody)
    const Mat3 r_skew_a = rot_mat * skew_accel;
    for (int32_t r = 0; r < 3; ++r) {
        for (int32_t c = 0; c < 3; ++c) {
            out(eskf::kIdxVelocity + r, eskf::kIdxAttitude + c) = -dt * r_skew_a(r, c);
        }
    }

    // Velocity-AccelBias block: F[vel, ab] = -R * dt
    for (int32_t r = 0; r < 3; ++r) {
        for (int32_t c = 0; c < 3; ++c) {
            out(eskf::kIdxVelocity + r, eskf::kIdxAccelBias + c) = -dt * rot_mat(r, c);
        }
    }
}

// ============================================================================
// build_Qc: Continuous-time process noise Q_c (24×24 diagonal)
// Q_d ≈ Q_c * dt  (zeroth-order hold discretization, per R-9)
// Extended states 15-23 have random walk noise even when inhibited.
// clamp_covariance() zeroes inhibited blocks after propagation (R-8).
// ============================================================================
void ESKF::build_Qc(Mat24& out) {
    out.set_zero();

    const float sigma_gyro_sq = kSigmaGyro * kSigmaGyro;
    const float sigma_accel_sq = kSigmaAccel * kSigmaAccel;
    const float sigma_gyro_bias_sq = kSigmaGyroBiasWalk * kSigmaGyroBiasWalk;
    const float sigma_accel_bias_sq = kSigmaAccelBiasWalk * kSigmaAccelBiasWalk;

    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        out(eskf::kIdxAttitude + i, eskf::kIdxAttitude + i)  = sigma_gyro_sq;
        out(eskf::kIdxVelocity + i, eskf::kIdxVelocity + i)  = sigma_accel_sq;
        out(eskf::kIdxAccelBias + i, eskf::kIdxAccelBias + i) = sigma_accel_bias_sq;
        out(eskf::kIdxGyroBias + i, eskf::kIdxGyroBias + i)  = sigma_gyro_bias_sq;
    }
    // Position block: no direct noise (position uncertainty grows via velocity)

    // Extended states — random walk noise
    const float sigma_earth_mag_sq = kSigmaEarthMagWalk * kSigmaEarthMagWalk;
    const float sigma_body_mag_bias_sq = kSigmaBodyMagBiasWalk * kSigmaBodyMagBiasWalk;
    const float sigma_wind_sq = kSigmaWindWalk * kSigmaWindWalk;
    const float sigma_baro_bias_sq = kSigmaBaroBiasWalk * kSigmaBaroBiasWalk;

    for (int32_t i = 0; i < eskf::kBlockSize; ++i) {
        out(eskf::kIdxEarthMag + i, eskf::kIdxEarthMag + i)       = sigma_earth_mag_sq;
        out(eskf::kIdxBodyMagBias + i, eskf::kIdxBodyMagBias + i) = sigma_body_mag_bias_sq;
    }
    out(eskf::kIdxWindNE + 0, eskf::kIdxWindNE + 0) = sigma_wind_sq;
    out(eskf::kIdxWindNE + 1, eskf::kIdxWindNE + 1) = sigma_wind_sq;
    out(eskf::kIdxBaroBias, eskf::kIdxBaroBias)      = sigma_baro_bias_sq;
}

// ============================================================================
// dense_fpft_add: P = F * P * F^T + Qd (dense triple product)
// Static locals avoid stack pressure from temporaries (LL Entry 1).
// Used only by predict_dense() as verification reference.
// ============================================================================
static void dense_fpft_add(Mat24& p_mat, const Mat24& f_mat, const Mat24& qd_mat) {
    static Mat24 g_fpTemp;
    static Mat24 g_ftTemp;
    // FP = F * P
    for (int32_t r = 0; r < eskf::kStateSize; ++r) {
        for (int32_t c = 0; c < eskf::kStateSize; ++c) {
            float sum = 0.0F;
            for (int32_t k = 0; k < eskf::kStateSize; ++k) {
                sum += f_mat.data[r][k] * p_mat.data[k][c];
            }
            g_fpTemp.data[r][c] = sum;
        }
    }
    // F^T
    for (int32_t r = 0; r < eskf::kStateSize; ++r) {
        for (int32_t c = 0; c < eskf::kStateSize; ++c) {
            g_ftTemp.data[c][r] = f_mat.data[r][c];
        }
    }
    // P = FP * F^T + Qd
    for (int32_t r = 0; r < eskf::kStateSize; ++r) {
        for (int32_t c = 0; c < eskf::kStateSize; ++c) {
            float sum = 0.0F;
            for (int32_t k = 0; k < eskf::kStateSize; ++k) {
                sum += g_fpTemp.data[r][k] * g_ftTemp.data[k][c];
            }
            p_mat.data[r][c] = sum + qd_mat.data[r][c];
        }
    }
}

// ============================================================================
// predict: Codegen FPFT covariance propagation
// P = F * P * F^T + Q_d (Sola 2017, Eq. 269)
//
// Uses SymPy-generated flat scalar expansion (scripts/generate_fpft.py).
// CSE eliminates redundant sub-expressions. Q_d baked into generated code.
// Dense predict_dense() is a verification path; it is not equivalent (no
// ensure_dense, no phase-Q delta).
// ============================================================================
void ESKF::predict(const Vec3& accel_meas, const Vec3& gyro_meas, float dt) {
    if (!std::isfinite(dt) || dt <= 0.0F) {
        return;
    }
    const Vec3 accel_body = accel_meas - accel_bias;
    const Vec3 gyro_body = gyro_meas - gyro_bias;

    propagate_nominal(accel_meas, gyro_meas, dt);

    // Codegen FPFT requires dense P — reconstruct from UD if needed.
    ensure_dense();

    // Codegen FPFT: SymPy-generated flat scalar expansion with CSE
    // Replaces dense O(N^3) triple product. Q_d baked in.
    const Mat3 rot_mat = quat_to_dcm(q);
    codegen_fpft(P.data, rot_mat.data,
                 accel_body.x, accel_body.y, accel_body.z,
                 gyro_body.x, gyro_body.y, gyro_body.z, dt);
    P.force_symmetric();

    // Phase Q delta: add (phase_scale - 1.0) * baseline_sigma^2 * dt to P diagonal.
    // Applied after codegen (which bakes baseline Q_d) and before clamp.
    if (phase_qr_) {
        apply_phase_q_delta(dt);
    }

    clamp_covariance();

    last_propagation_dt_ = dt;
}

// ============================================================================
// predict_dense: Dense FPFT verification path
// Does not call ensure_dense() or apply_phase_q_delta(). Comparable to
// predict() only on a freshly-initialized dense P with no phase Q/R table.
// ============================================================================
void ESKF::predict_dense(const Vec3& accel_meas, const Vec3& gyro_meas,
                          float dt) {
    const Vec3 accel_body = accel_meas - accel_bias;
    const Vec3 gyro_body = gyro_meas - gyro_bias;

    propagate_nominal(accel_meas, gyro_meas, dt);

    // Static locals: same rationale as predict() (LL Entry 1).
    static Mat24 g_fDense;
    static Mat24 g_qdDense;
    build_F(g_fDense, q, accel_body, gyro_body, dt);
    build_Qc(g_qdDense);
    g_qdDense.scale(dt);

    dense_fpft_add(P, g_fDense, g_qdDense);
    P.force_symmetric();
    clamp_covariance();

    last_propagation_dt_ = dt;
}

// ============================================================================
// reset: Error state injection with Jacobian G
// Solà (2017) §7.2, Eq. 282-286
//
// After a measurement update computes the error state delta_x, the nominal
// state absorbs the correction:
//   q ← q ⊗ Exp(deltaTheta)
//   p ← p + delta_p
//   v ← v + delta_v
//   ab ← ab + delta_ab
//   gb ← gb + delta_gb
//
// The covariance is updated via the reset Jacobian G:
//   P ← G * P * G^T
//
// G is the identity everywhere except the attitude block, where:
//   G_theta = I - [deltaTheta/2]_x
//
// For small deltaTheta (which it should be after a good update),
// G ≈ I and the correction to P is negligible. We include it for
// correctness per the council RF-1 requirement.
// ============================================================================
// Sparse P ← G*P*G^T where G = I except 3×3 attitude block G_a.
// Only rows/cols 0-2 change. Cost: ~450 MACs at N=24 vs ~27,648 dense.
void ESKF::reset_covariance_attitude(const float ga[3][3]) {
    // Step 1: GP[0:3][:] = G_a * P[0:3][:] (rows 0-2 of G*P)
    static float g_gpRows[eskf::kBlockSize][eskf::kStateSize];
    for (int32_t i = 0; i < 3; ++i) {
        for (int32_t j = 0; j < eskf::kStateSize; ++j) {
            g_gpRows[i][j] = ga[i][0] * P.data[0][j]
                         + ga[i][1] * P.data[1][j]
                         + ga[i][2] * P.data[2][j];
        }
    }

    // Save original P columns 0-2 for rows >=3 (step 3 reads P[i>=3][k<3]
    // after step 2 has overwritten symmetric entries).
    static float g_pCol02[eskf::kStateSize][eskf::kBlockSize];
    for (int32_t i = 3; i < eskf::kStateSize; ++i) {
        g_pCol02[i][0] = P.data[i][0];
        g_pCol02[i][1] = P.data[i][1];
        g_pCol02[i][2] = P.data[i][2];
    }

    // Step 2: cols j >= 3 — P_new[i<3][j] = gpRows[i][j]
    for (int32_t i = 0; i < 3; ++i) {
        for (int32_t j = 3; j < eskf::kStateSize; ++j) {
            P.data[i][j] = g_gpRows[i][j];
            P.data[j][i] = g_gpRows[i][j];
        }
    }

    // 3×3 attitude block: P_new[i][j] = sum_k gpRows[i][k] * ga[j][k]
    for (int32_t i = 0; i < 3; ++i) {
        for (int32_t j = i; j < 3; ++j) {
            float sum = 0.0F;
            for (int32_t k = 0; k < 3; ++k) {
                sum += g_gpRows[i][k] * ga[j][k];
            }
            P.data[i][j] = sum;
            P.data[j][i] = sum;
        }
    }

    // Step 3: rows >= 3, cols 0-2 — use saved original columns
    for (int32_t i = 3; i < eskf::kStateSize; ++i) {
        for (int32_t j = 0; j < 3; ++j) {
            float sum = 0.0F;
            for (int32_t k = 0; k < 3; ++k) {
                sum += g_pCol02[i][k] * ga[j][k];
            }
            P.data[i][j] = sum;
            P.data[j][i] = sum;
        }
    }
}

void ESKF::reset(const Vec3& delta_theta) {
    const Quat dq = Quat::from_small_angle(delta_theta);
    q = q * dq;
    q.normalize();

    // G_a = I - [deltaTheta/2]_x (attitude block of reset Jacobian)
    float ga[3][3];
    const Mat3 half_skew = skew(delta_theta * 0.5F);
    for (int32_t r = 0; r < 3; ++r) {
        for (int32_t c = 0; c < 3; ++c) {
            ga[r][c] = ((r == c) ? 1.0F : 0.0F) - half_skew(r, c);
        }
    }

    ensure_dense();
    reset_covariance_attitude(ga);
}

// ============================================================================
// inject_error_state: Apply error-state correction δx to nominal state
// Shared by all 5 measurement update functions.
// ============================================================================
void ESKF::inject_error_state(const Mat<eskf::kStateSize, 1>& dx) {
    p.x += dx.data[eskf::kIdxPosition + 0][0];
    p.y += dx.data[eskf::kIdxPosition + 1][0];
    p.z += dx.data[eskf::kIdxPosition + 2][0];

    v.x += dx.data[eskf::kIdxVelocity + 0][0];
    v.y += dx.data[eskf::kIdxVelocity + 1][0];
    v.z += dx.data[eskf::kIdxVelocity + 2][0];

    accel_bias.x += dx.data[eskf::kIdxAccelBias + 0][0];
    accel_bias.y += dx.data[eskf::kIdxAccelBias + 1][0];
    accel_bias.z += dx.data[eskf::kIdxAccelBias + 2][0];

    gyro_bias.x += dx.data[eskf::kIdxGyroBias + 0][0];
    gyro_bias.y += dx.data[eskf::kIdxGyroBias + 1][0];
    gyro_bias.z += dx.data[eskf::kIdxGyroBias + 2][0];

    // Extended states
    earth_mag.x += dx.data[eskf::kIdxEarthMag + 0][0];
    earth_mag.y += dx.data[eskf::kIdxEarthMag + 1][0];
    earth_mag.z += dx.data[eskf::kIdxEarthMag + 2][0];

    body_mag_bias.x += dx.data[eskf::kIdxBodyMagBias + 0][0];
    body_mag_bias.y += dx.data[eskf::kIdxBodyMagBias + 1][0];
    body_mag_bias.z += dx.data[eskf::kIdxBodyMagBias + 2][0];

    wind_n_ += dx.data[eskf::kIdxWindNE + 0][0];
    wind_e_ += dx.data[eskf::kIdxWindNE + 1][0];

    baro_bias_ += dx.data[eskf::kIdxBaroBias][0];

    const Vec3 delta_theta(dx.data[eskf::kIdxAttitude + 0][0],
                           dx.data[eskf::kIdxAttitude + 1][0],
                           dx.data[eskf::kIdxAttitude + 2][0]);
    reset(delta_theta);
}

// ============================================================================
// Bierman measurement update path (sole measurement path; Joseph removed)
// ============================================================================

void ESKF::ensure_dense() {
    if (p_repr_ == PRepr::DENSE) {
        return;
    }
    // Reconstruct P = U * D * U^T from UD factorization
    ud_to_dense(bierman_ud_, P.data);
    P.force_symmetric();
    clamp_covariance();

    // Floor negative diagonals after f32 UD reconstruct.
    // Theory: UDU^T is PSD when D>=0. In practice long mag-aided replay
    // (const_velocity / const_accel) can produce tiny negatives from
    // Bierman f32 round-off; larger negatives indicate real UD corruption.
    // Surfaced 2026-07-09 when host Bierman parity started syncing dense P
    // every replay row (same path flight hits on the next predict()).
    // Core states get a tiny positive floor so healthy() stays meaningful;
    // inhibited blocks stay exactly 0.
    static constexpr float kMaxNegDiagNoise = 1e-3F;
    static constexpr float kMinCoreDiag = 1e-12F;
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        if (P.data[i][i] < 0.0F) {
#ifndef NDEBUG
            if (P.data[i][i] <= -kMaxNegDiagNoise) {
                std::abort();
            }
#endif
            const bool core = (i < eskf::kIdxEarthMag);
            P.data[i][i] = core ? kMinCoreDiag : 0.0F;
        }
    }

    p_repr_ = PRepr::DENSE;
}

// Attempt UD factorize from dense P. Patches zero (inhibited) diagonals to
// eps for the factorize, then restores D=0 / P_ii=0 for those states.
// Returns false if P is not positive-definite even after patch — caller must
// NOT mark p_repr_ UD or run Bierman on partial factors (NaN cascade).
static bool factorize_from_dense(ESKF& eskf, UD24& ud) {
    static constexpr float kFactorizeEps = 1e-30F;
    bool patched[eskf::kStateSize] = {};
    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        if (eskf.P.data[i][i] <= 0.0F) {
            eskf.P.data[i][i] = kFactorizeEps;
            patched[i] = true;
        }
    }

    const bool ok = ud_factorize(ud, eskf.P.data);

    for (int32_t i = 0; i < eskf::kStateSize; ++i) {
        if (patched[i]) {
            eskf.P.data[i][i] = 0.0F;
            ud.D[i] = 0.0F;
        }
    }
    return ok;
}

void ESKF::ensure_ud() {
    if (p_repr_ == PRepr::UD) {
        return;
    }

    // Inhibited states have P diagonal = 0 → semi-PD; patch handled inside
    // factorize_from_dense. Bierman leaves D=0 on those states (zero gain).
    if (factorize_from_dense(*this, bierman_ud_)) {
        p_repr_ = PRepr::UD;
        return;
    }

    // Repair once: floor non-finite / non-positive core diags, clamp, retry.
    // Surfaced 2026-07-09 — prior code marked UD even when factorize failed,
    // then Bierman ran on garbage and wrote NaNs into long mag replay.
    P.force_symmetric();
    for (int32_t i = 0; i < eskf::kIdxEarthMag; ++i) {
        if (!std::isfinite(P.data[i][i]) || P.data[i][i] <= 0.0F) {
            // Restore a conservative init-scale variance so the filter can
            // continue; healthy() will still flag pathologically small P.
            if (i < eskf::kIdxPosition) {
                P.data[i][i] = kInitPAttitude;
            } else if (i < eskf::kIdxVelocity) {
                P.data[i][i] = kInitPPosition;
            } else if (i < eskf::kIdxAccelBias) {
                P.data[i][i] = kInitPVelocity;
            } else if (i < eskf::kIdxGyroBias) {
                P.data[i][i] = kInitPAccelBias;
            } else {
                P.data[i][i] = kInitPGyroBias;
            }
        }
        for (int32_t j = 0; j < eskf::kStateSize; ++j) {
            if (i == j) {
                continue;
            }
            if (!std::isfinite(P.data[i][j])) {
                P.data[i][j] = 0.0F;
                P.data[j][i] = 0.0F;
            }
        }
    }
    clamp_covariance();

    if (factorize_from_dense(*this, bierman_ud_)) {
        p_repr_ = PRepr::UD;
        return;
    }

    // Still not factorizable — stay dense; bierman_kalman_update will no-op.
    p_repr_ = PRepr::DENSE;
}

void ESKF::sync_dense_covariance() {
    ensure_dense();
}

void ESKF::invalidate_ud_factors() {
    // External writers mutate dense P; discard any UD cache so ensure_ud()
    // re-factorizes from the written matrix on the next measurement.
    p_repr_ = PRepr::DENSE;
}

// ============================================================================
// Phase-aware Q/R
// ============================================================================

void ESKF::set_phase_qr(const PhaseQRTable* table) {
    phase_qr_ = table;
    if (table) {
        current_phase_ = 0;
        prev_phase_ = 0;
        q_ramp_alpha_ = 1.0F;
        q_ramp_remaining_ = 0;
        update_active_qr();
        innovation_channel_init(&innov_baro_);
        innovation_channel_init(&innov_mag_);
        innovation_channel_init(&innov_gps_pos_);
        innovation_channel_init(&innov_gps_vel_);
    }
}

void ESKF::notify_phase_change(uint8_t new_phase) {
    if (!phase_qr_ || new_phase >= kPhaseCount) {
        return;
    }
    if (new_phase == current_phase_) {
        return;
    }
    prev_phase_ = current_phase_;
    current_phase_ = new_phase;
    q_ramp_remaining_ = phase_qr_->ramp_steps;
    q_ramp_alpha_ = 0.0F;
    update_active_qr();
}

void ESKF::update_active_qr() {
    if (!phase_qr_) { return; }

    const auto& curr = phase_qr_->phases[current_phase_];
    const auto& prev = phase_qr_->phases[prev_phase_];
    const float a = q_ramp_alpha_;

    // Lerp Q scales
    q_active_.attitude   = prev.q_scale.attitude   + a * (curr.q_scale.attitude   - prev.q_scale.attitude);
    q_active_.velocity   = prev.q_scale.velocity   + a * (curr.q_scale.velocity   - prev.q_scale.velocity);
    q_active_.accel_bias = prev.q_scale.accel_bias + a * (curr.q_scale.accel_bias - prev.q_scale.accel_bias);
    q_active_.gyro_bias  = prev.q_scale.gyro_bias  + a * (curr.q_scale.gyro_bias  - prev.q_scale.gyro_bias);

    // Lerp R values
    r_active_.r_baro    = prev.r.r_baro    + a * (curr.r.r_baro    - prev.r.r_baro);
    r_active_.r_mag     = prev.r.r_mag     + a * (curr.r.r_mag     - prev.r.r_mag);
    r_active_.r_gps_pos = prev.r.r_gps_pos + a * (curr.r.r_gps_pos - prev.r.r_gps_pos);
    r_active_.r_gps_vel = prev.r.r_gps_vel + a * (curr.r.r_gps_vel - prev.r.r_gps_vel);
}

void ESKF::apply_phase_q_delta(float dt) {
    // Advance ramp
    if (q_ramp_remaining_ > 0) {
        --q_ramp_remaining_;
        const uint8_t total = phase_qr_->ramp_steps;
        q_ramp_alpha_ = 1.0f - static_cast<float>(q_ramp_remaining_)
                              / static_cast<float>(total);
        update_active_qr();
    }

    // Innovation adaptation: multiply Q scale by innovation-driven factor.
    // Freeze adaptation during ramp (avoid reacting to transition transients).
    float innov_scale_att = 1.0F;
    float innov_scale_vel = 1.0F;
    if (q_ramp_remaining_ == 0) {
        // Use max of relevant channels for each Q group
        innov_scale_att = innovation_channel_q_scale(&innov_mag_);
        const float baro_s = innovation_channel_q_scale(&innov_baro_);
        const float gps_s = innovation_channel_q_scale(&innov_gps_pos_);
        innov_scale_vel = (baro_s > gps_s) ? baro_s : gps_s;
    }

    // Additive delta: P[i][i] += baseline_sigma^2 * (effective_scale - 1.0) * dt
    // Only add when scale > 1.0 (delta > 0) — cannot reduce P diagonal.
    const float eff_att = q_active_.attitude * innov_scale_att;
    const float eff_vel = q_active_.velocity * innov_scale_vel;
    const float eff_ab  = q_active_.accel_bias;
    const float eff_gb  = q_active_.gyro_bias;

    if (eff_att > 1.0F) {
        const float delta = kSigmaGyro * kSigmaGyro * (eff_att - 1.0F) * dt;
        for (int32_t i = eskf::kIdxAttitude; i < eskf::kIdxAttitude + 3; ++i) {
            P(i, i) += delta;
        }
    }
    if (eff_vel > 1.0F) {
        const float delta = kSigmaAccel * kSigmaAccel * (eff_vel - 1.0F) * dt;
        for (int32_t i = eskf::kIdxVelocity; i < eskf::kIdxVelocity + 3; ++i) {
            P(i, i) += delta;
        }
    }
    if (eff_ab > 1.0F) {
        const float delta = kSigmaAccelBiasWalk * kSigmaAccelBiasWalk * (eff_ab - 1.0F) * dt;
        for (int32_t i = eskf::kIdxAccelBias; i < eskf::kIdxAccelBias + 3; ++i) {
            P(i, i) += delta;
        }
    }
    if (eff_gb > 1.0F) {
        const float delta = kSigmaGyroBiasWalk * kSigmaGyroBiasWalk * (eff_gb - 1.0F) * dt;
        for (int32_t i = eskf::kIdxGyroBias; i < eskf::kIdxGyroBias + 3; ++i) {
            P(i, i) += delta;
        }
    }
}

} // namespace rc
