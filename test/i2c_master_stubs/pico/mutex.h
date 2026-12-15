// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host pico/mutex.h stub for test_i2c_master_async.

#ifndef ROCKETCHIP_TEST_I2C_MASTER_STUBS_PICO_MUTEX_H
#define ROCKETCHIP_TEST_I2C_MASTER_STUBS_PICO_MUTEX_H

#include <stdint.h>

struct recursive_mutex_t {
    int depth = 0;
    bool contended = false;
};

inline void recursive_mutex_init(recursive_mutex_t* mtx) {
    mtx->depth = 0;
    mtx->contended = false;
}

inline bool recursive_mutex_enter_timeout_us(recursive_mutex_t* mtx, uint32_t /*timeout_us*/) {
    if (mtx->contended) {
        return false;
    }
    mtx->depth++;
    return true;
}

inline void recursive_mutex_exit(recursive_mutex_t* mtx) {
    if (mtx->depth > 0) {
        mtx->depth--;
    }
}

#endif  // ROCKETCHIP_TEST_I2C_MASTER_STUBS_PICO_MUTEX_H
