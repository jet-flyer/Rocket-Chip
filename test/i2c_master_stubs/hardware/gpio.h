// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Open-drain GPIO stub for test_i2c_master_async (SDA/SCL recovery + line sense).

#ifndef ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_GPIO_H
#define ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_GPIO_H

#include <stdint.h>
#include <vector>
#include "pico/stdlib.h"

enum gpio_function_t {
    GPIO_FUNC_SPI = 1,
    GPIO_FUNC_I2C = 3,
    GPIO_FUNC_SIO = 5,
};

#define GPIO_OUT 1
#define GPIO_IN 0

namespace gpio_stub {

constexpr uint kMaxPins = 64U;

struct State {
    bool ext_high[kMaxPins]{};
    bool dir_out[kMaxPins]{};
    bool out_high[kMaxPins]{};
    bool pulled_up[kMaxPins]{};
    gpio_function_t fn[kMaxPins]{};
    uint scl_pin = 3U;
    uint sda_pin = 2U;
    bool prev_scl_low = false;
    bool prev_sda_low = false;
    uint32_t scl_pulses = 0U;
    uint32_t release_sda_on_pulse = 0U;
    std::vector<bool> slave_tx_bits;
    size_t slave_tx_idx = 0U;
    bool slave_tx_active = false;
    struct DrivenEvent {
        uint pin;
        bool high;
    };
    std::vector<DrivenEvent> driven_events;

    void reset(uint sda = 2U, uint scl = 3U) {
        sda_pin = sda;
        scl_pin = scl;
        prev_scl_low = false;
        prev_sda_low = false;
        scl_pulses = 0U;
        release_sda_on_pulse = 0U;
        slave_tx_bits.clear();
        slave_tx_idx = 0U;
        slave_tx_active = false;
        driven_events.clear();
        for (uint i = 0U; i < kMaxPins; ++i) {
            ext_high[i] = true;
            dir_out[i] = false;
            out_high[i] = true;
            pulled_up[i] = true;
            fn[i] = GPIO_FUNC_SIO;
        }
    }

    bool wire_high(uint pin) const {
        if (pin >= kMaxPins) {
            return true;
        }
        const bool mcu_drives_low = (fn[pin] == GPIO_FUNC_SIO) && dir_out[pin] && !out_high[pin];
        return !mcu_drives_low && ext_high[pin];
    }

    void update_scl_edge(uint pin) {
        if (pin != scl_pin && pin != sda_pin) {
            return;
        }
        const bool scl_low = !wire_high(scl_pin);
        const bool sda_low = !wire_high(sda_pin);
        if (pin == sda_pin && !prev_sda_low && sda_low && !scl_low) {
            // I2C START (UM10204 §3.1.4): abort any active slave-TX byte.
            if (slave_tx_active) {
                slave_tx_active = false;
                ext_high[sda_pin] = true;
            }
        }
        if (pin == scl_pin) {
            if (!prev_scl_low && scl_low && slave_tx_active &&
                slave_tx_idx < slave_tx_bits.size()) {
                ext_high[sda_pin] = slave_tx_bits[slave_tx_idx++];
            }
            if (prev_scl_low && !scl_low) {
                scl_pulses++;
                if (release_sda_on_pulse > 0U && scl_pulses >= release_sda_on_pulse) {
                    ext_high[sda_pin] = true;
                }
            }
        }
        prev_scl_low = scl_low;
        prev_sda_low = !wire_high(sda_pin);
    }
};

inline State g_gpio{};

}  // namespace gpio_stub

inline void gpio_init(uint pin) {
    if (pin < gpio_stub::kMaxPins) {
        gpio_stub::g_gpio.fn[pin] = GPIO_FUNC_SIO;
        gpio_stub::g_gpio.dir_out[pin] = false;
    }
}

inline void gpio_pull_up(uint pin) {
    if (pin < gpio_stub::kMaxPins) {
        gpio_stub::g_gpio.pulled_up[pin] = true;
    }
}

inline void gpio_disable_pulls(uint pin) {
    if (pin < gpio_stub::kMaxPins) {
        gpio_stub::g_gpio.pulled_up[pin] = false;
    }
}

inline void gpio_set_dir(uint pin, bool out) {
    if (pin < gpio_stub::kMaxPins) {
        gpio_stub::g_gpio.dir_out[pin] = out;
        if (out) {
            gpio_stub::g_gpio.driven_events.push_back({pin, gpio_stub::g_gpio.out_high[pin]});
        }
        gpio_stub::g_gpio.update_scl_edge(pin);
    }
}

inline void gpio_put(uint pin, bool value) {
    if (pin < gpio_stub::kMaxPins) {
        gpio_stub::g_gpio.out_high[pin] = value;
        if (gpio_stub::g_gpio.dir_out[pin]) {
            gpio_stub::g_gpio.driven_events.push_back({pin, value});
        }
        gpio_stub::g_gpio.update_scl_edge(pin);
    }
}

inline bool gpio_get(uint pin) {
    return gpio_stub::g_gpio.wire_high(pin);
}

inline void gpio_set_function(uint pin, gpio_function_t fn) {
    if (pin < gpio_stub::kMaxPins) {
        gpio_stub::g_gpio.fn[pin] = fn;
    }
}

#endif  // ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_GPIO_H
