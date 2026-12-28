// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host stub: the subset of pico/time.h the drivers under test call.
// sleep_ms only counts; host tests do not wait. The clock reads 0.

#ifndef ROCKETCHIP_TEST_HOST_STUB_PICO_TIME_H
#define ROCKETCHIP_TEST_HOST_STUB_PICO_TIME_H

#include <stdint.h>
#include "host_stub_counters.h"

using absolute_time_t = uint64_t;

inline void sleep_ms(uint32_t ms) {
    host_stub::g_sleepCalls++;
    host_stub::g_sleepMsTotal += ms;
}

inline void busy_wait_us(uint64_t us) {
    (void)us;
    host_stub::g_busyWaitCalls++;
}

inline void busy_wait_ms(uint32_t ms) {
    host_stub::g_busyWaitCalls++;
    host_stub::g_sleepMsTotal += ms;
}

inline uint64_t time_us_64() { return host_stub::g_nowUs; }
inline uint32_t time_us_32() { return static_cast<uint32_t>(host_stub::g_nowUs); }
inline absolute_time_t make_timeout_time_us(uint64_t us) {
    return host_stub::g_nowUs + us;
}
inline bool time_reached(absolute_time_t target) {
    return host_stub::g_nowUs >= target;
}

#endif  // ROCKETCHIP_TEST_HOST_STUB_PICO_TIME_H
