// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host IRQ stub for test_i2c_master_async.

#ifndef ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_IRQ_H
#define ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_IRQ_H

#include "pico/stdlib.h"

constexpr uint I2C0_IRQ = 36U;
constexpr uint I2C1_IRQ = 37U;

using irq_handler_t = void (*)(void);

namespace irq_stub {
inline irq_handler_t g_handlers[64]{};
inline bool g_enabled[64]{};

inline void reset() {
    for (uint i = 0U; i < 64U; ++i) {
        g_handlers[i] = nullptr;
        g_enabled[i] = false;
    }
}
}  // namespace irq_stub

inline void irq_set_exclusive_handler(uint num, irq_handler_t fn) {
    if (num < 64U) {
        irq_stub::g_handlers[num] = fn;
    }
}

inline void irq_set_enabled(uint num, bool enabled) {
    if (num < 64U) {
        irq_stub::g_enabled[num] = enabled;
    }
}

#endif  // ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_IRQ_H
