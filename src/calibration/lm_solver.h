// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
#ifndef ROCKETCHIP_CALIBRATION_LM_SOLVER_H
#define ROCKETCHIP_CALIBRATION_LM_SOLVER_H

// Levenberg-Marquardt solver used by mag sphere-fit and ellipsoid-fit.
// Samples/JtJ/jtjInv are caller-owned. mat_inverse uses a process-lifetime
// static [A|I] workspace (not a second public API).
//
// Templates; call sites still deduce ResFn/JacFn as function-pointer types.
// Host-testable in isolation. FP-1 retired — this is not "no pointer in scope."

#include <math.h>
#include <cstdint>
#include <cstring>
#include <type_traits>

// LM damping (ArduPilot-shaped).
constexpr float kMagLmLambdaInit = 1.0F;
constexpr float kMagLmLambdaUp   = 10.0F;
constexpr float kMagLmLambdaDown = 0.1F;

// Largest param vector across all callers (mag ellipsoid = 9, sphere = 4,
// accel 6-pos = 6). Stack buffers inside the solver size to this.
constexpr uint8_t kLmMaxParams = 9;

// Linear-algebra primitives (defined in lm_solver.cpp). Public so both the
// solver templates and the host tests can reach them.
bool mat_inverse(const float* src, float* dst, uint8_t n);
bool lm_compute_step(const float* params, float* newParams,
                     const float* jtjInv, const float* jtfi, uint8_t numParams);

template <typename Fn>
inline bool lm_fn_valid(Fn fn) {
    if constexpr (std::is_pointer_v<Fn>) {
        return fn != nullptr;
    }
    return true;
}

// Compute mean squared residuals over samples[0..numSamples-1].
template <typename ResFn>
float lm_mean_sq_residuals(const float (*samples)[3], uint16_t numSamples,
                           const float* params, ResFn residualFn) {
    static_assert(std::is_invocable_r_v<float, ResFn, const float[3], const float*>,
                  "ResFn must be callable as float(const float[3], const float*)");
    if (samples == nullptr || params == nullptr || numSamples == 0U ||
        !lm_fn_valid(residualFn)) {
        return 0.0F;
    }
    float sum = 0.0F;
    for (uint16_t i = 0; i < numSamples; i++) {
        float r = residualFn(samples[i], params);
        sum += r * r;
    }
    return sum / static_cast<float>(numSamples);
}

// Accumulate J^T*J and J^T*residual for one LM iteration.
// Writes to caller-owned jtj (numParams x numParams) and jtfi (numParams).
template <typename ResFn, typename JacFn>
void lm_accumulate_jtj(const float (*samples)[3], uint16_t numSamples,
                       const float* params, uint8_t numParams,
                       float* jtj, float* jtfi,
                       ResFn residualFn, JacFn jacobianFn) {
    static_assert(std::is_invocable_r_v<float, ResFn, const float[3], const float*>,
                  "ResFn must be callable as float(const float[3], const float*)");
    static_assert(std::is_invocable_v<JacFn, const float[3], const float*, float*>,
                  "JacFn must be callable as void(const float[3], const float*, float*)");
    if (samples == nullptr || params == nullptr || jtj == nullptr || jtfi == nullptr ||
        numParams == 0U || numParams > kLmMaxParams ||
        !lm_fn_valid(residualFn) || !lm_fn_valid(jacobianFn)) {
        return;
    }
    float jacob[kLmMaxParams] = {};
    std::memset(jtj, 0, static_cast<size_t>(numParams) * numParams * sizeof(float));
    std::memset(jtfi, 0, static_cast<size_t>(numParams) * sizeof(float));
    for (uint16_t i = 0; i < numSamples; i++) {
        float r = residualFn(samples[i], params);
        jacobianFn(samples[i], params, jacob);
        for (uint8_t row = 0; row < numParams; row++) {
            jtfi[row] += jacob[row] * r;
            for (uint8_t col = 0; col < numParams; col++) {
                jtj[row * numParams + col] += jacob[row] * jacob[col];
            }
        }
    }
}

// Run LM iterations on params[0..numParams-1] using samples[0..numSamples-1].
// jtj and jtjInv are caller-owned scratch buffers sized for numParams x numParams.
// bestParams / *bestFitness are in-out seeds: only written when a trial
// RMS^2 is strictly less than the caller-supplied *bestFitness. Unchanged
// if every invert/step fails or fails to improve.
// Template parameters: ResFn = float(const float[3], const float*),
//                      JacFn = void (const float[3], const float*, float*).
template <typename ResFn, typename JacFn>
void lm_solve(const float (*samples)[3], uint16_t numSamples,
              float* params, float* bestParams, float* bestFitness,
              uint8_t numParams, uint8_t maxIter,
              float* jtj, float* jtjInv,
              ResFn residualFn, JacFn jacobianFn) {
    static_assert(std::is_invocable_r_v<float, ResFn, const float[3], const float*>,
                  "ResFn must be callable as float(const float[3], const float*)");
    static_assert(std::is_invocable_v<JacFn, const float[3], const float*, float*>,
                  "JacFn must be callable as void(const float[3], const float*, float*)");
    if (samples == nullptr || params == nullptr || bestParams == nullptr ||
        bestFitness == nullptr || jtj == nullptr || jtjInv == nullptr ||
        numSamples == 0U || numParams == 0U || numParams > kLmMaxParams ||
        !lm_fn_valid(residualFn) || !lm_fn_valid(jacobianFn)) {
        return;
    }
    float lambda = kMagLmLambdaInit;
    float jtfi[kLmMaxParams] = {};
    for (uint8_t iter = 0; iter < maxIter; iter++) {
        lm_accumulate_jtj(samples, numSamples, params, numParams,
                          jtj, jtfi, residualFn, jacobianFn);

        for (uint8_t d = 0; d < numParams; d++) {
            jtj[d * numParams + d] += lambda;
        }
        if (!mat_inverse(jtj, jtjInv, numParams)) { break; }

        float newParams[kLmMaxParams] = {};
        if (!lm_compute_step(params, newParams, jtjInv, jtfi, numParams)) { break; }

        float fitness = lm_mean_sq_residuals(samples, numSamples, newParams, residualFn);
        if (fitness < *bestFitness) {
            *bestFitness = fitness;
            std::memcpy(bestParams, newParams, static_cast<size_t>(numParams) * sizeof(float));
            std::memcpy(params, newParams, static_cast<size_t>(numParams) * sizeof(float));
            lambda *= kMagLmLambdaDown;
        } else {
            lambda *= kMagLmLambdaUp;
        }
    }
}

#endif  // ROCKETCHIP_CALIBRATION_LM_SOLVER_H
