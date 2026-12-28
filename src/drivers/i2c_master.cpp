// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// I2C master: DW_apb transfers, stretch wait, ABORT-then-STOP, mutex.
// Prior Art: UM10204; Synopsys DW_apb_i2c; Linux sclhi / 9-clock SDA-stuck;
// Pico SDK hardware/i2c.c FIFO; ArduPilot bus semaphore.

#include "i2c_master.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "pico/error.h"
#include "pico/mutex.h"
#include "pico/time.h"
#include "hardware/sync.h"
#include "rocketchip/rc_log.h"
#include <atomic>
#include <cstdint>

constexpr uint8_t  kSdaStuckClocks     = 9;       // UM10204 §3.1.16
constexpr uint32_t kRecoverPulseUs     = 5;       // Linux i2c-core RECOVERY_NDELAY
constexpr uint32_t kTbufUs             = 2;       // UM10204 Fast-mode tBUF min 1.3 us
constexpr uint32_t kAbortTimeoutUs     = 100000;  // 2x longest caller budget (50 ms)
constexpr uint32_t kI2c7BitAddrMask    = 0x7FU;   // UM10204 7-bit target address
// P10-2 visible bound: RP2350 150 MHz, wait loop >> 1 cycle/spin.
constexpr uint32_t kWaitSpinsPerUs     = 256;

static uint32_t spin_limit(uint32_t timeout_us) {
    return (timeout_us * kWaitSpinsPerUs) + 1U;
}

static void read_clear(uint32_t reg_value) {
    (void)reg_value;
}

static uint32_t us_until(absolute_time_t deadline) {
    const int64_t left = absolute_time_diff_us(get_absolute_time(), deadline);
    if (left <= 0) {
        return 0;
    }
    return static_cast<uint32_t>(left);
}

enum class HwEvent : uint8_t {
    kTxEmpty = 0,
    kStopDet,
    kRxReady,
    kTxSpace
};

static bool g_initialized = false;
static bool g_quiescing = false;
static bool g_probing = false;
static uint32_t g_abortReason = 0;
static uint32_t g_xferAbortReason = 0;
static uint8_t g_abortAddr = 0;
static recursive_mutex_t g_busMutex;

static void drain_rx();
static void wait_stop_det(uint32_t timeout_us);
static void wait_controller_off();

struct QuiesceTrace {
    uint32_t magic;
    uint32_t via;
    uint32_t count;
};
#if !defined(ROCKETCHIP_HOST_TEST)
__attribute__((section(".uninitialized_data")))
#endif
static volatile QuiesceTrace g_quiesceTrace;

static void release_line(uint8_t pin) {
    gpio_set_dir(pin, false);
    gpio_pull_up(pin);
}

static void drive_low(uint8_t pin) {
    gpio_put(pin, false);
    gpio_set_dir(pin, true);
}

static void attach_pads() {
    gpio_set_function(kI2cMasterSdaPin, GPIO_FUNC_I2C);
    gpio_set_function(kI2cMasterSclPin, GPIO_FUNC_I2C);
    gpio_pull_up(kI2cMasterSdaPin);
    gpio_pull_up(kI2cMasterSclPin);
}

static void sio_pads() {
    gpio_set_function(kI2cMasterSdaPin, GPIO_FUNC_SIO);
    gpio_set_function(kI2cMasterSclPin, GPIO_FUNC_SIO);
    release_line(kI2cMasterSdaPin);
    release_line(kI2cMasterSclPin);
}

static bool hw_event_ready(HwEvent ev) {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    switch (ev) {
        case HwEvent::kTxEmpty:
            return (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_EMPTY_BITS) != 0U;
        case HwEvent::kStopDet:
            return (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_STOP_DET_BITS) != 0U;
        case HwEvent::kRxReady:
            return i2c_get_read_available(I2C_MASTER_INSTANCE) != 0U;
        case HwEvent::kTxSpace:
            return i2c_get_write_available(I2C_MASTER_INSTANCE) != 0U;
        default:
            return false;
    }
}

static void record_abort(uint32_t reason) {
    g_xferAbortReason = reason;
    if (g_probing &&
        ((reason & I2C_IC_TX_ABRT_SOURCE_ABRT_7B_ADDR_NOACK_BITS) != 0U)) {
        return;
    }
    g_abortReason = reason;
    g_abortAddr = static_cast<uint8_t>(
        I2C_MASTER_INSTANCE->hw->tar & kI2c7BitAddrMask);
}

static bool take_tx_abort() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    if ((hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) == 0U) {
        return false;
    }
    record_abort(hw->tx_abrt_source);
    read_clear(hw->clr_tx_abrt);
    return true;
}

// timeout_us is the wall-clock budget (stretch vs idle charged separately).
// spin_limit is the P10-2 integer bound; time check fires first in practice.
static int wait_hw(HwEvent ev, uint32_t timeout_us) {
    absolute_time_t t_idle = get_absolute_time();
    absolute_time_t t_stretch = t_idle;
    bool stretching = false;
    const uint32_t limit = spin_limit(timeout_us);
    for (uint32_t spins = 0; spins < limit; spins++) {
        if (hw_event_ready(ev)) {
            return 0;
        }
        if (take_tx_abort()) {
            // Synopsys: TX_ABRT already issues STOP. Wait for it so the
            // next START does not overlap the ending STOP.
            wait_stop_det(timeout_us);
            drain_rx();
            I2C_MASTER_INSTANCE->restart_on_next = false;
            return PICO_ERROR_GENERIC;
        }
        const bool scl_low = !gpio_get(kI2cMasterSclPin);
        const absolute_time_t now = get_absolute_time();
        if (scl_low) {
            if (!stretching) {
                stretching = true;
                t_stretch = now;
            }
            if (absolute_time_diff_us(t_stretch, now) >=
                static_cast<int64_t>(timeout_us)) {
                return PICO_ERROR_TIMEOUT;
            }
        } else {
            if (stretching) {
                stretching = false;
                t_idle = now;
            }
            if (absolute_time_diff_us(t_idle, now) >=
                static_cast<int64_t>(timeout_us)) {
                return PICO_ERROR_TIMEOUT;
            }
        }
        tight_loop_contents();
    }
    return PICO_ERROR_TIMEOUT;
}

static int wait_bus_free(uint32_t timeout_us) {
    absolute_time_t t_idle = get_absolute_time();
    absolute_time_t t_stretch = t_idle;
    bool stretching = false;
    const uint32_t limit = spin_limit(timeout_us);
    for (uint32_t spins = 0; spins < limit; spins++) {
        const bool sda_high = gpio_get(kI2cMasterSdaPin);
        const bool scl_high = gpio_get(kI2cMasterSclPin);
        const absolute_time_t now = get_absolute_time();
        if (sda_high && scl_high) {
            busy_wait_us(kTbufUs);
            return 0;
        }
        if (!scl_high) {
            if (!stretching) {
                stretching = true;
                t_stretch = now;
            }
            if (absolute_time_diff_us(t_stretch, now) >=
                static_cast<int64_t>(timeout_us)) {
                return PICO_ERROR_TIMEOUT;
            }
        } else {
            if (stretching) {
                stretching = false;
                t_idle = now;
            }
            if (absolute_time_diff_us(t_idle, now) >=
                static_cast<int64_t>(timeout_us)) {
                return PICO_ERROR_TIMEOUT;
            }
        }
        tight_loop_contents();
    }
    return PICO_ERROR_TIMEOUT;
}

static void arm_target(uint8_t addr) {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const bool enabled =
        (hw->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS) != 0U;
    if (enabled && ((hw->tar & I2C_IC_TAR_IC_TAR_BITS) == addr)) {
        return;
    }
    if (enabled) {
        hw->enable = 0;
        wait_controller_off();
    }
    hw->tar = addr;
    hw->enable = 1;
}

static void drain_rx() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    constexpr uint8_t kFifoDepth = 16;  // DW_apb_i2c RX_BUFFER_DEPTH
    for (uint8_t i = 0; i < kFifoDepth; i++) {
        if (i2c_get_read_available(I2C_MASTER_INSTANCE) == 0U) {
            break;
        }
        read_clear(hw->data_cmd);
    }
}

static void wait_stop_det(uint32_t timeout_us) {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const uint32_t limit = spin_limit(timeout_us);
    const absolute_time_t t0 = get_absolute_time();
    for (uint32_t spins = 0; spins < limit; spins++) {
        if ((hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_STOP_DET_BITS) != 0U) {
            break;
        }
        if (absolute_time_diff_us(t0, get_absolute_time()) >=
            static_cast<int64_t>(timeout_us)) {
            break;
        }
        tight_loop_contents();
    }
    read_clear(hw->clr_stop_det);
}

static bool scl_is_high() {
    release_line(kI2cMasterSclPin);
    return gpio_get(kI2cMasterSclPin);
}

// HARD RULE (UM10204 §3.1.4 & §3.1.16, LL 28, f17ae3da): call ONLY when SDA
// is physically held low while SCL is high. Clock all 9 SCL pulses so any
// mid-byte slave read finishes its byte and receives a master NACK on pulse 9
// (never exiting early mid-byte on a '1' bit); caller follows with bitbang_stop().
static void clock_sda_stuck() {
    if (!scl_is_high()) {
        return;
    }
    for (uint8_t i = 0; i < kSdaStuckClocks; i++) {
        if (!scl_is_high()) {
            return;
        }
        drive_low(kI2cMasterSclPin);
        busy_wait_us(kRecoverPulseUs);
        release_line(kI2cMasterSclPin);
        busy_wait_us(kRecoverPulseUs);
    }
}

// Issue START (SDA 1->0 while SCL=1) before pulling SCL low, then STOP
// (SDA 0->1 while SCL=1). If clock_sda_stuck() exited early on a mid-byte '1'
// bit of a slave read, driving SCL low first shifts out the next '0' bit and
// defeats STOP; START resets any mid-byte slave into address-RX mode first
// (UM10204 §3.1.4), and the single SCL pulse avoids a void START+STOP (§3.1.10).
static void bitbang_stop() {
    drive_low(kI2cMasterSdaPin);
    busy_wait_us(kRecoverPulseUs);
    drive_low(kI2cMasterSclPin);
    busy_wait_us(kRecoverPulseUs);
    release_line(kI2cMasterSclPin);
    busy_wait_us(kRecoverPulseUs);
    release_line(kI2cMasterSdaPin);
    busy_wait_us(kRecoverPulseUs);
}

static void wait_abort_clear() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const uint32_t limit = spin_limit(kAbortTimeoutUs);
    const absolute_time_t t0 = get_absolute_time();
    for (uint32_t spins = 0; spins < limit; spins++) {
        if ((hw->enable & I2C_IC_ENABLE_ABORT_BITS) == 0U) {
            return;
        }
        if (absolute_time_diff_us(t0, get_absolute_time()) >=
            static_cast<int64_t>(kAbortTimeoutUs)) {
            return;
        }
        tight_loop_contents();
    }
}

static void wait_controller_off() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const uint32_t limit = spin_limit(kAbortTimeoutUs);
    const absolute_time_t t0 = get_absolute_time();
    for (uint32_t spins = 0; spins < limit; spins++) {
        if ((hw->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS) == 0U) {
            return;
        }
        if (absolute_time_diff_us(t0, get_absolute_time()) >=
            static_cast<int64_t>(kAbortTimeoutUs)) {
            return;
        }
        tight_loop_contents();
    }
}

static void abort_controller() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    if ((hw->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS) == 0U) {
        I2C_MASTER_INSTANCE->restart_on_next = false;
        return;
    }
    if ((hw->status & I2C_IC_STATUS_MST_ACTIVITY_BITS) != 0U) {
        hw->enable = I2C_IC_ENABLE_ENABLE_BITS | I2C_IC_ENABLE_ABORT_BITS;
        wait_abort_clear();
        // Synopsys: ABORT issues STOP. Do not wait the 100 ms abort cap here —
        // that turned a 10 ms xfer timeout into a ~10 Hz death spiral.
        wait_stop_det(kI2cMasterDefaultTimeoutUs);
        read_clear(hw->clr_tx_abrt);
    }
    drain_rx();
    hw->enable = 0;
    wait_controller_off();
    I2C_MASTER_INSTANCE->restart_on_next = false;
}

// i2c_init = reset_block. Caller must have pads as SIO first (abort_and_idle
// / init). Reset while pads are I2C mid-byte is the slave latch.
static void attach_controller() {
    (void)i2c_init(I2C_MASTER_INSTANCE, kI2cMasterFreqHz);
    attach_pads();
    I2C_MASTER_INSTANCE->restart_on_next = false;
}

#if !defined(ROCKETCHIP_HOST_TEST)
extern "C" void i2c_master_on_quiesce(void) __attribute__((weak));
extern "C" void i2c_master_after_abort(void) __attribute__((weak));
#endif
extern "C" void i2c_master_on_quiesce(void) {}
extern "C" void i2c_master_after_abort(void) {}

void i2c_master_reattach() {
    attach_controller();
    g_initialized = true;
    g_quiescing = false;
}

bool i2c_master_reset() {
    if (g_quiescing) {
        return false;
    }
    i2c_master_abort_and_idle();
    i2c_master_reattach();
    return g_initialized;
}

// ---- IRQ-driven transfers (station GPS poll + init) ---------------------
// Single-owner ISR engine: i2c_async_isr() owns DW_apb FIFO pumping while
// armed; thread poll only checks done (acquire) or enforces wall-clock
// timeouts with the IRQ masked. Read fill bounds (queued - got) < 16 so
// RX_OVER is impossible without altering IC_CON.

constexpr uint8_t kI2cFifoDepth = 16U;  // DW_apb_i2c RX/TX_BUFFER_DEPTH
constexpr uint8_t kAsyncTxTl    = 8U;   // Refill TX FIFO at <= 8 entries
constexpr uint8_t kAsyncRxTl    = 7U;   // Drain RX FIFO at >= 8 bytes (RX_TL+1)

enum class AsyncStage : uint8_t {
    kIdle = 0,
    kActive,
    kWaitTxAbrtStop,
    kWaitUserAbort,
    kDone,
};

struct AsyncXfer {
    uint8_t* rx_data;
    const uint8_t* tx_data;
    absolute_time_t deadline;
    absolute_time_t abort_deadline;
    uint16_t len;
    uint16_t queued;
    uint16_t got;
    int result;
    AsyncStage stage;
    bool is_write;
    bool armed;
    bool lock_held;
    bool ready;
    std::atomic<bool> done;
};

static AsyncXfer g_async{};
static bool g_asyncIrqReady = false;
static uint g_i2cIrqNum = I2C0_IRQ;

static void async_restore_watermarks() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    hw->intr_mask = 0U;
    hw->tx_tl = 0U;
    hw->rx_tl = 0U;
}

static void async_mask() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    uint32_t mask = I2C_IC_INTR_MASK_M_STOP_DET_BITS |
                    I2C_IC_INTR_MASK_M_TX_ABRT_BITS;
    if (!g_async.is_write) {
        const uint16_t rem = static_cast<uint16_t>(g_async.len - g_async.got);
        hw->rx_tl = (rem > (kAsyncRxTl + 1U)) ? kAsyncRxTl : 0U;
        mask |= I2C_IC_INTR_MASK_M_RX_FULL_BITS |
                I2C_IC_INTR_MASK_M_RX_OVER_BITS;
    }
    if (g_async.queued < g_async.len) {
        mask |= I2C_IC_INTR_MASK_M_TX_EMPTY_BITS;
    }
    hw->intr_mask = mask;
}

static void async_complete(int result) {
    if (g_async.done.load(std::memory_order_relaxed)) {
        return;
    }
    async_restore_watermarks();
    g_async.stage = AsyncStage::kDone;
    g_async.result = result;
    g_async.done.store(true, std::memory_order_release);
}

static bool async_stop() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    if ((hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_STOP_DET_BITS) == 0U) {
        return false;
    }
    read_clear(hw->clr_stop_det);
    return true;
}

// Synopsys DW_apb_i2c: TX_ABRT already flushes FIFOs and issues STOP.
// Never assert IC_ENABLE.ABORT here (causes a second ABRT_USER_ABRT STOP).
static void async_on_tx_abort() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    g_async.result = PICO_ERROR_GENERIC;
    const bool stopped = async_stop() ||
        ((hw->status & I2C_IC_STATUS_MST_ACTIVITY_BITS) == 0U);
    if (stopped) {
        drain_rx();
        async_complete(PICO_ERROR_GENERIC);
        return;
    }
    g_async.stage = AsyncStage::kWaitTxAbrtStop;
    g_async.abort_deadline = make_timeout_time_us(kI2cMasterDefaultTimeoutUs);
    hw->intr_mask = I2C_IC_INTR_MASK_M_STOP_DET_BITS;
}

static void async_begin_user_abort(int result) {
    if (g_async.done.load(std::memory_order_relaxed) ||
        g_async.stage == AsyncStage::kWaitUserAbort) {
        return;
    }
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    g_async.result = result;
    g_async.stage = AsyncStage::kWaitUserAbort;
    g_async.abort_deadline = make_timeout_time_us(kI2cMasterDefaultTimeoutUs);
    hw->intr_mask = I2C_IC_INTR_MASK_M_STOP_DET_BITS;
    if ((hw->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS) != 0U) {
        hw->enable = I2C_IC_ENABLE_ENABLE_BITS | I2C_IC_ENABLE_ABORT_BITS;
    }
}

static void async_step_tx_abrt_stop() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const bool done = async_stop() ||
        ((hw->status & I2C_IC_STATUS_MST_ACTIVITY_BITS) == 0U) ||
        time_reached(g_async.abort_deadline);
    if (!done) {
        return;
    }
    read_clear(hw->clr_stop_det);
    drain_rx();
    async_complete(g_async.result);
}

static void async_step_user_abort() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const bool abort_live = (hw->enable & I2C_IC_ENABLE_ABORT_BITS) != 0U;
    const bool expired = time_reached(g_async.abort_deadline);
    if (abort_live && !expired) {
        return;
    }
    if (!abort_live && !expired && !async_stop() &&
        ((hw->status & I2C_IC_STATUS_MST_ACTIVITY_BITS) != 0U)) {
        return;
    }
    if (abort_live) {
        hw->enable = 0U;
    }
    read_clear(hw->clr_stop_det);
    read_clear(hw->clr_tx_abrt);
    drain_rx();
    async_complete(g_async.result);
}

static void async_drain() {
    if (g_async.is_write) {
        return;
    }
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    for (uint8_t n = 0; n < kI2cFifoDepth; n++) {
        if (i2c_get_read_available(I2C_MASTER_INSTANCE) == 0U) {
            break;
        }
        if (g_async.got >= g_async.len) {
            read_clear(hw->data_cmd);
        } else {
            g_async.rx_data[g_async.got] = static_cast<uint8_t>(hw->data_cmd);
            g_async.got = static_cast<uint16_t>(g_async.got + 1U);
        }
    }
}

static void async_fill() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    for (uint8_t n = 0; n < kI2cFifoDepth; n++) {
        if (g_async.queued >= g_async.len) {
            break;
        }
        if (!g_async.is_write &&
            ((g_async.queued - g_async.got) >= kI2cFifoDepth)) {
            break;
        }
        if (i2c_get_write_available(I2C_MASTER_INSTANCE) == 0U) {
            break;
        }
        const bool first = (g_async.queued == 0U);
        const uint16_t next = static_cast<uint16_t>(g_async.queued + 1U);
        const bool last = (next == g_async.len);
        const uint32_t tail = g_async.is_write
            ? static_cast<uint32_t>(g_async.tx_data[g_async.queued])
            : I2C_IC_DATA_CMD_CMD_BITS;
        hw->data_cmd =
            (bool_to_bit(first && I2C_MASTER_INSTANCE->restart_on_next)
             << I2C_IC_DATA_CMD_RESTART_LSB) |
            (bool_to_bit(last) << I2C_IC_DATA_CMD_STOP_LSB) |
            tail;
        g_async.queued = next;
    }
}

static bool async_rx_over() {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    if ((hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_RX_OVER_BITS) == 0U) {
        return false;
    }
    read_clear(hw->clr_rx_over);
    return true;
}

static void async_step_active() {
    if (take_tx_abort()) {
        async_on_tx_abort();
        return;
    }
    if (async_rx_over()) {
        async_begin_user_abort(PICO_ERROR_GENERIC);
        return;
    }
    if (time_reached(g_async.deadline)) {
        async_begin_user_abort(PICO_ERROR_TIMEOUT);
        return;
    }
    async_drain();
    // Check STOP_DET before async_fill(), and drain RX one final time after
    // STOP_DET so a tail byte landing right before STOP is never lost.
    if (async_stop()) {
        async_drain();
        const bool done_ok = g_async.is_write
            ? (g_async.queued == g_async.len)
            : (g_async.got == g_async.len);
        if (!done_ok) {
            drain_rx();
            async_complete(PICO_ERROR_GENERIC);
            return;
        }
        async_complete(static_cast<int>(g_async.len));
        return;
    }
    async_fill();
    async_mask();
}

static void async_isr_step() {
    if (g_async.done.load(std::memory_order_relaxed)) {
        async_restore_watermarks();
        return;
    }
    switch (g_async.stage) {
        case AsyncStage::kActive:
            async_step_active();
            break;
        case AsyncStage::kWaitTxAbrtStop:
            async_step_tx_abrt_stop();
            break;
        case AsyncStage::kWaitUserAbort:
            async_step_user_abort();
            break;
        case AsyncStage::kIdle:
        case AsyncStage::kDone:
        default:
            async_restore_watermarks();
            break;
    }
}

static void i2c_async_isr() {
    if (!g_async.armed || g_async.done.load(std::memory_order_relaxed)) {
        async_restore_watermarks();
        return;
    }
    async_isr_step();
}

static void async_release_lock() {
    if (!g_async.lock_held) {
        return;
    }
    g_async.lock_held = false;
    i2c_master_unlock();
}

static void async_disarm_hw() {
    async_restore_watermarks();
    if (g_asyncIrqReady) {
        irq_set_enabled(g_i2cIrqNum, false);
    }
}

static void join_async() {
    if (!g_async.armed) {
        return;
    }
    if (g_asyncIrqReady) {
        irq_set_enabled(g_i2cIrqNum, false);
    }
    const uint32_t limit = spin_limit(kI2cMasterDefaultTimeoutUs);
    for (uint32_t n = 0; n < limit; n++) {
        if (g_async.done.load(std::memory_order_acquire)) {
            break;
        }
        async_isr_step();
        if (g_async.done.load(std::memory_order_acquire)) {
            break;
        }
        tight_loop_contents();
    }
    if (!g_async.done.load(std::memory_order_acquire)) {
        const bool aborting = (g_async.stage == AsyncStage::kWaitTxAbrtStop ||
                               g_async.stage == AsyncStage::kWaitUserAbort);
        const int result = aborting ? g_async.result : PICO_ERROR_TIMEOUT;
        I2C_MASTER_INSTANCE->hw->enable = 0U;
        async_complete(result);
    }
    async_disarm_hw();
    g_async.armed = false;
    g_async.ready = true;
    g_async.stage = AsyncStage::kIdle;
    async_release_lock();
}

// Finish an in-flight async read (bounded) so no reset lands mid-read.
void i2c_master_abort_and_idle() {
    join_async();
    abort_controller();
    sio_pads();
    busy_wait_us(kRecoverPulseUs);
    const bool sda_low = !gpio_get(kI2cMasterSdaPin);
    const bool scl_high = gpio_get(kI2cMasterSclPin);
    if (sda_low && scl_high) {
        clock_sda_stuck();
        bitbang_stop();
    }
}

static void resume_controller() {
    attach_pads();
    I2C_MASTER_INSTANCE->hw->enable = 1;
    I2C_MASTER_INSTANCE->restart_on_next = false;
}

// Synopsys: ABORT issues STOP. Pico SDK i2c.c returns on timeout without
// reset_block. i2c_init = reset_block — only when pads are already SIO
// and the lines are still not idle (SDA-stuck 9-clock path).
static int on_timeout() {
    abort_controller();
    if (gpio_get(kI2cMasterSdaPin) && gpio_get(kI2cMasterSclPin)) {
        resume_controller();
        return PICO_ERROR_TIMEOUT;
    }
    sio_pads();
    busy_wait_us(kRecoverPulseUs);
    const bool sda_low = !gpio_get(kI2cMasterSdaPin);
    const bool scl_high = gpio_get(kI2cMasterSclPin);
    if (sda_low && scl_high) {
        clock_sda_stuck();
        bitbang_stop();
    }
    attach_controller();
    return PICO_ERROR_TIMEOUT;
}

static int handle_wait(int rc) {
    if (rc == PICO_ERROR_TIMEOUT) {
        return on_timeout();
    }
    if (rc != 0) {
        I2C_MASTER_INSTANCE->restart_on_next = false;
        return rc;
    }
    return 0;
}

static int classify_abort(uint32_t reason, int byte_ctr) {
    if ((reason == 0U) ||
        ((reason & I2C_IC_TX_ABRT_SOURCE_ABRT_7B_ADDR_NOACK_BITS) != 0U)) {
        return PICO_ERROR_GENERIC;
    }
    if ((reason & I2C_IC_TX_ABRT_SOURCE_ABRT_TXDATA_NOACK_BITS) != 0U) {
        return byte_ctr;
    }
    return PICO_ERROR_GENERIC;
}

static int write_one_byte(uint8_t data, bool first, bool last, bool nostop,
                          uint32_t timeout_us) {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    hw->data_cmd =
        (bool_to_bit(first && I2C_MASTER_INSTANCE->restart_on_next)
         << I2C_IC_DATA_CMD_RESTART_LSB) |
        (bool_to_bit(last && !nostop) << I2C_IC_DATA_CMD_STOP_LSB) |
        data;
    int rc = wait_hw(HwEvent::kTxEmpty, timeout_us);
    if (rc != 0) {
        return rc;
    }
    if (take_tx_abort()) {
        wait_stop_det(timeout_us);
        return PICO_ERROR_GENERIC;
    }
    if (last && !nostop) {
        rc = wait_hw(HwEvent::kStopDet, timeout_us);
        if (rc != 0) {
            return rc;
        }
        read_clear(hw->clr_stop_det);
    }
    return 0;
}

static int xfer_write(uint8_t addr, const uint8_t* data, size_t len, bool nostop,
                      uint32_t timeout_us) {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const absolute_time_t deadline = make_timeout_time_us(timeout_us);
    if (!I2C_MASTER_INSTANCE->restart_on_next) {
        int free_rc = handle_wait(wait_bus_free(us_until(deadline)));
        if (free_rc != 0) {
            return free_rc;
        }
    }
    arm_target(addr);
    read_clear(hw->clr_tx_abrt);
    read_clear(hw->clr_stop_det);
    const int ilen = static_cast<int>(len);
    for (int i = 0; i < ilen; i++) {
        const uint32_t left = us_until(deadline);
        if (left == 0) {
            return on_timeout();
        }
        const bool first = (i == 0);
        const bool last = (i == (ilen - 1));
        int rc = write_one_byte(data[static_cast<size_t>(i)], first, last,
                                nostop, left);
        if (rc == PICO_ERROR_TIMEOUT) {
            return on_timeout();
        }
        if (rc != 0) {
            I2C_MASTER_INSTANCE->restart_on_next = false;
            return classify_abort(g_xferAbortReason, i);
        }
    }
    I2C_MASTER_INSTANCE->restart_on_next = nostop;
    return ilen;
}

static int xfer_read(uint8_t addr, uint8_t* data, size_t len, bool nostop,
                     uint32_t timeout_us) {
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    const absolute_time_t deadline = make_timeout_time_us(timeout_us);
    if (!I2C_MASTER_INSTANCE->restart_on_next) {
        int free_rc = handle_wait(wait_bus_free(us_until(deadline)));
        if (free_rc != 0) {
            return free_rc;
        }
    }
    arm_target(addr);
    read_clear(hw->clr_tx_abrt);
    read_clear(hw->clr_stop_det);
    const int ilen = static_cast<int>(len);
    for (int i = 0; i < ilen; i++) {
        const uint32_t left = us_until(deadline);
        if (left == 0) {
            return on_timeout();
        }
        const bool first = (i == 0);
        const bool last = (i == (ilen - 1));
        int rc = handle_wait(wait_hw(HwEvent::kTxSpace, left));
        if (rc != 0) {
            return rc;
        }
        hw->data_cmd =
            (bool_to_bit(first && I2C_MASTER_INSTANCE->restart_on_next)
             << I2C_IC_DATA_CMD_RESTART_LSB) |
            (bool_to_bit(last && !nostop) << I2C_IC_DATA_CMD_STOP_LSB) |
            I2C_IC_DATA_CMD_CMD_BITS;
        rc = handle_wait(wait_hw(HwEvent::kRxReady, us_until(deadline)));
        if (rc != 0) {
            return rc;
        }
        data[static_cast<size_t>(i)] = static_cast<uint8_t>(hw->data_cmd);
    }
    if (!nostop) {
        int rc = handle_wait(wait_hw(HwEvent::kStopDet, us_until(deadline)));
        if (rc != 0) {
            return rc;
        }
        read_clear(hw->clr_stop_det);
    }
    I2C_MASTER_INSTANCE->restart_on_next = nostop;
    return ilen;
}

static bool take_lock(uint32_t timeout_us) {
    join_async();
    if (g_quiescing || !g_initialized) {
        return false;
    }
    return recursive_mutex_enter_timeout_us(&g_busMutex, timeout_us);
}

bool i2c_master_init() {
    if (g_initialized) {
        return true;
    }
    recursive_mutex_init(&g_busMutex);
    sio_pads();
    busy_wait_us(kRecoverPulseUs);
    const bool sda_low = !gpio_get(kI2cMasterSdaPin);
    const bool scl_high = gpio_get(kI2cMasterSclPin);
    if (sda_low && scl_high) {
        clock_sda_stuck();
        bitbang_stop();
    }
    attach_controller();
    g_initialized = (I2C_MASTER_INSTANCE->hw->enable != 0U);
    g_quiescing = false;
    if (g_initialized && !g_asyncIrqReady) {
        g_i2cIrqNum = (I2C_MASTER_INSTANCE == i2c1) ? I2C1_IRQ : I2C0_IRQ;
        irq_set_exclusive_handler(g_i2cIrqNum, i2c_async_isr);
        irq_set_enabled(g_i2cIrqNum, false);
        g_asyncIrqReady = true;
    }
    return g_initialized;
}

bool i2c_master_lock(uint32_t timeout_us) {
    return take_lock(timeout_us);
}

void i2c_master_unlock() {
    recursive_mutex_exit(&g_busMutex);
}

int i2c_master_write(uint8_t addr, const uint8_t* data, size_t len,
                     uint32_t timeout_us) {
    if (data == nullptr || len == 0) {
        return PICO_ERROR_GENERIC;
    }
    if (!take_lock(timeout_us)) {
        return PICO_ERROR_GENERIC;
    }
    int rc = xfer_write(addr, data, len, false, timeout_us);
    i2c_master_unlock();
    return rc;
}

int i2c_master_read(uint8_t addr, uint8_t* data, size_t len,
                    uint32_t timeout_us) {
    if (data == nullptr || len == 0) {
        return PICO_ERROR_GENERIC;
    }
    if (!take_lock(timeout_us)) {
        return PICO_ERROR_GENERIC;
    }
    int rc = xfer_read(addr, data, len, false, timeout_us);
    i2c_master_unlock();
    return rc;
}

static bool async_start_common(uint8_t addr, uint8_t* rx_data,
                               const uint8_t* tx_data, size_t len,
                               bool is_write, uint32_t timeout_us) {
    if (len == 0U || len > static_cast<size_t>(UINT16_MAX)) {
        return false;
    }
    if (g_async.armed || !g_asyncIrqReady || !i2c_master_lines_idle()) {
        return false;
    }
    async_disarm_hw();
    if (!take_lock(0U)) {
        return false;
    }
    i2c_hw_t* hw = I2C_MASTER_INSTANCE->hw;
    g_async.rx_data = rx_data;
    g_async.tx_data = tx_data;
    g_async.len = static_cast<uint16_t>(len);
    g_async.queued = 0U;
    g_async.got = 0U;
    g_async.result = 0;
    g_async.is_write = is_write;
    g_async.ready = false;
    g_async.stage = AsyncStage::kActive;
    g_async.done.store(false, std::memory_order_relaxed);
    g_async.deadline = make_timeout_time_us(timeout_us);
    g_async.lock_held = true;
    g_async.armed = true;
    I2C_MASTER_INSTANCE->restart_on_next = false;
    arm_target(addr);
    drain_rx();
    read_clear(hw->clr_tx_abrt);
    read_clear(hw->clr_stop_det);
    read_clear(hw->clr_rx_over);
    hw->tx_tl = kAsyncTxTl;
    hw->rx_tl = is_write ? 0U : kAsyncRxTl;
    async_fill();
    async_mask();
    irq_set_enabled(g_i2cIrqNum, true);
    return true;
}

static bool async_deadline_expired() {
    if (g_async.stage == AsyncStage::kActive) {
        return time_reached(g_async.deadline);
    }
    if (g_async.stage == AsyncStage::kWaitTxAbrtStop ||
        g_async.stage == AsyncStage::kWaitUserAbort) {
        return time_reached(g_async.abort_deadline);
    }
    return false;
}

static int async_poll_common(int* result) {
    if (result == nullptr) {
        return -1;
    }
    if (!g_async.armed) {
        if (!g_async.ready) {
            return 0;
        }
        g_async.ready = false;
        *result = g_async.result;
        return (g_async.result < 0) ? -1 : 1;
    }
    if (!g_async.done.load(std::memory_order_acquire)) {
        if (!async_deadline_expired()) {
            return 0;
        }
        irq_set_enabled(g_i2cIrqNum, false);
        if (!g_async.done.load(std::memory_order_acquire)) {
            async_isr_step();
        }
        if (!g_async.done.load(std::memory_order_acquire)) {
            irq_set_enabled(g_i2cIrqNum, true);
            return 0;
        }
    }
    async_disarm_hw();
    g_async.armed = false;
    g_async.ready = false;
    g_async.stage = AsyncStage::kIdle;
    const int res = g_async.result;
    async_release_lock();
    *result = res;
    return (res < 0) ? -1 : 1;
}

bool i2c_master_read_async_start(uint8_t addr, uint8_t* data, size_t len,
                                 uint32_t timeout_us) {
    if (data == nullptr) {
        return false;
    }
    return async_start_common(addr, data, nullptr, len, false, timeout_us);
}

int i2c_master_read_async_poll(int* result) {
    return async_poll_common(result);
}

bool i2c_master_write_async_start(uint8_t addr, const uint8_t* data, size_t len,
                                  uint32_t timeout_us) {
    if (data == nullptr) {
        return false;
    }
    return async_start_common(addr, nullptr, data, len, true, timeout_us);
}

int i2c_master_write_async_poll(int* result) {
    return async_poll_common(result);
}

int i2c_master_write_read(uint8_t addr, const uint8_t* tx, size_t tx_len,
                          uint8_t* rx, size_t rx_len, uint32_t timeout_us) {
    if (tx == nullptr || rx == nullptr || tx_len == 0 || rx_len == 0) {
        return PICO_ERROR_GENERIC;
    }
    if (!take_lock(timeout_us)) {
        return PICO_ERROR_GENERIC;
    }
    const absolute_time_t deadline = make_timeout_time_us(timeout_us);
    int wrc = xfer_write(addr, tx, tx_len, true, us_until(deadline));
    if (wrc < 0) {
        i2c_master_unlock();
        return wrc;
    }
    int rrc = xfer_read(addr, rx, rx_len, false, us_until(deadline));
    i2c_master_unlock();
    return rrc;
}

int i2c_master_write_reg(uint8_t addr, uint8_t reg, uint8_t value,
                         uint32_t timeout_us) {
    uint8_t buf[2] = {reg, value};
    int rc = i2c_master_write(addr, buf, 2, timeout_us);
    return (rc == 2) ? 0 : PICO_ERROR_GENERIC;
}

int i2c_master_read_reg(uint8_t addr, uint8_t reg, uint8_t* value,
                        uint32_t timeout_us) {
    if (value == nullptr) {
        return PICO_ERROR_GENERIC;
    }
    int rc = i2c_master_write_read(addr, &reg, 1, value, 1, timeout_us);
    return (rc == 1) ? 0 : PICO_ERROR_GENERIC;
}

int i2c_master_read_regs(uint8_t addr, uint8_t reg, uint8_t* data, size_t len,
                         uint32_t timeout_us) {
    return i2c_master_write_read(addr, &reg, 1, data, len, timeout_us);
}

bool i2c_master_lines_idle() {
    return gpio_get(kI2cMasterSdaPin) && gpio_get(kI2cMasterSclPin);
}

bool i2c_master_probe(uint8_t addr, uint32_t timeout_us) {
    uint8_t dummy = 0;
    if (!take_lock(timeout_us)) {
        return false;
    }
    g_probing = true;
    const int rc = xfer_read(addr, &dummy, 1, false, timeout_us);
    g_probing = false;
    i2c_master_unlock();
    return rc >= 0;
}

i2c_quiesce_trace_t i2c_master_quiesce_trace() {
    i2c_quiesce_trace_t out{};
    if (g_quiesceTrace.magic == kI2cQuiesceMagic) {
        out.magic = g_quiesceTrace.magic;
        out.via = g_quiesceTrace.via;
        out.count = g_quiesceTrace.count;
    }
    return out;
}

uint32_t i2c_master_last_abort_source() {
    return g_abortReason;
}

uint8_t i2c_master_last_abort_addr() {
    return g_abortAddr;
}

#if defined(ROCKETCHIP_HOST_TEST)
void i2c_master_test_fire_irq() {
    i2c_async_isr();
}

void i2c_master_test_reset_state() {
    g_initialized = false;
    g_quiescing = false;
    g_probing = false;
    g_abortReason = 0U;
    g_xferAbortReason = 0U;
    g_abortAddr = 0U;
    g_asyncIrqReady = false;
    g_async.armed = false;
    g_async.lock_held = false;
    g_async.ready = false;
    g_async.stage = AsyncStage::kIdle;
    g_async.done.store(false, std::memory_order_relaxed);
}
#endif

void i2c_master_quiesce(uint32_t via) {
    const uint32_t prev =
        (g_quiesceTrace.magic == kI2cQuiesceMagic) ? g_quiesceTrace.count : 0u;
    g_quiesceTrace.via = via;
    g_quiesceTrace.magic = kI2cQuiesceMagic;
    if (g_quiescing) {
        return;
    }
    g_quiescing = true;
    g_quiesceTrace.count = prev + 1u;
    i2c_master_on_quiesce();
    i2c_master_abort_and_idle();
    i2c_master_after_abort();
    g_initialized = false;
}

void i2c_master_park() {
    i2c_master_quiesce(kI2cQuiesceViaPark);
    // P10 Rule 2 inverted-rule exemption: MCU halt until probe reset.
    for (;;) {
        __wfi();
    }
}
