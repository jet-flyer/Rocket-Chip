// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Internal cross-TU interface shared by the split calibration modules
// (cal_apply, cal_storage, cal_solvers_imu_baro, cal_solver_mag).

#ifndef ROCKETCHIP_CAL_INTERNAL_H
#define ROCKETCHIP_CAL_INTERNAL_H

#include "calibration_manager.h"
#include <stdint.h>

namespace rc {
namespace cal_internal {

inline constexpr uint8_t kParamOffX           = 0;
inline constexpr uint8_t kParamOffY           = 1;
inline constexpr uint8_t kParamOffZ           = 2;
inline constexpr uint8_t kParamDiagX          = 3;
inline constexpr uint8_t kParamDiagY          = 4;
inline constexpr uint8_t kParamDiagZ          = 5;
inline constexpr uint8_t kParamOffdiagXY      = 6;
inline constexpr uint8_t kParamOffdiagXZ      = 7;
inline constexpr uint8_t kParamOffdiagYZ      = 8;
inline constexpr uint8_t kMagEllipsoidParams  = 9;
inline constexpr float   kMinVectorLength     = 1e-6F;

calibration_store_t& store();
float* jtj_workspace();
float* jtj_inv_workspace();
void reset_workflow_state();

}  // namespace cal_internal
}  // namespace rc

#endif // ROCKETCHIP_CAL_INTERNAL_H
