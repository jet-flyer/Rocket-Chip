// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host pico/time.h stub for test_i2c_master_async.

#ifndef ROCKETCHIP_TEST_I2C_MASTER_STUBS_PICO_TIME_H
#define ROCKETCHIP_TEST_I2C_MASTER_STUBS_PICO_TIME_H

#include <stdint.h>
#include "host_stub_counters.h"

using absolute_time_t = uint64_t;

inline absolute_time_t get_absolute_time() {
    return host_stub::g_nowUs;
}

inline int64_t absolute_time_diff_us(absolute_time_t from, absolute_time_t to) {
    return static_cast<int64_t>(to) - static_cast<int64_t>(from);
}

inline void sleep_us(uint64_t us) {
    host_stub::g_nowUs += us;
}

inline void sleep_ms(uint32_t ms) {
    host_stub::g_sleepCalls++;
    host_stub::g_sleepMsTotal += ms;
    host_stub::g_nowUs += static_cast<uint64_t>(ms) * 1000ULL;
}

inline void busy_wait_us(uint64_t us) {
    host_stub::g_busyWaitCalls++;
    host_stub::g_nowUs += us;
}

inline absolute_time_t make_timeout_time_us(uint64_t us) {
    return host_stub::g_nowUs + us;
}

inline bool time_reached(absolute_time_t target) {
    return host_stub::g_nowUs >= target;
}

#endif  // ROCKETCHIP_TEST_I2C_MASTER_STUBS_PICO_TIME_H
