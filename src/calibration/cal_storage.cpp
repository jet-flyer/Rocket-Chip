// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Tier 4 calibration flash persistence and boot load orchestration.

#include "cal_internal.h"
#include "calibration_storage.h"

void calibration_manager_init() {
    // Storage init happens in main before USB
    // Here we just load from the already-initialized storage
    if (calibration_load() != CAL_RESULT_OK) {
        calibration_init_defaults(&rc::cal_internal::store());
    }

    rc::cal_internal::reset_workflow_state();
}

bool calibration_load_into(calibration_store_t* dest) {
    if (dest == nullptr) {
        return false;
    }
    calibration_store_t loaded;
    if (!calibration_storage_read(&loaded)) {
        return false;
    }
    if (!calibration_validate(&loaded)) {
        return false;
    }
    *dest = loaded;
    return true;
}

cal_result_t calibration_save() {
    calibration_store_t& cal = rc::cal_internal::store();
    calibration_update_crc(&cal);
    if (!calibration_storage_write(&cal)) {
        return CAL_RESULT_STORAGE_ERROR;
    }
    return CAL_RESULT_OK;
}

cal_result_t calibration_load() {
    calibration_store_t loaded;

    if (!calibration_storage_read(&loaded)) {
        return CAL_RESULT_STORAGE_ERROR;
    }

    if (!calibration_validate(&loaded)) {
        return CAL_RESULT_INVALID_DATA;
    }

    rc::cal_internal::store() = loaded;
    return CAL_RESULT_OK;
}

cal_result_t calibration_reset() {
    calibration_init_defaults(&rc::cal_internal::store());
    return calibration_save();
}
