// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_LedEngine — NeoPixel Status LED Active Object
//
// Priority layer compositor. Each tick: iterate layers from highest priority
// (fault) to lowest (idle). First non-zero layer determines the LED pattern.
//
// GPS/ESKF evaluation is in AO_Notify. This tick seqlock-reads only
// for Core 1 vitality (core1_loop_count).
//
// Runs on Core 0 via QV cooperative scheduler. status_led_update() called at
// ~33Hz (every 3 ticks at 100Hz base) — adequate for all animation modes.
//============================================================================

#include "ao_led_engine.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/led_patterns.h"
#include "rocketchip/sensor_seqlock.h"
#include "drivers/ws2812_status.h"
#include "drivers/status_led.h"
#include "rocketchip/board.h"
#include "rocketchip/job.h"
#include "pico/time.h"
// Seqlock is Core 1 vitality fallback only. Sensor-status LED lives in AO_Notify.

// Internal signal for animation tick (private to this AO)
enum : uint16_t {
    SIG_LED_TICK = rc::SIG_AO_MAX + 2  // After blinker and counter private signals
};

// ============================================================================
// Priority layers (highest = lowest index).
// Fault: Core 1 stall fallback if Notify/HealthMonitor die.
// Notify: resolved pattern from AO_Notify via SIG_LED_PATTERN.
// Idle: blue-blink fallback.
// ============================================================================
enum LedLayerIdx : uint8_t {
    kLayerFault = 0,        // Highest — Core 1 vitality stall fallback
    kLayerNotify,           // Resolved pattern from AO_Notify
    kLayerIdle,             // Default — slow blue blink
    kLayerCount
};

// ============================================================================
// Core 1 vitality check (local fallback if Notify/HealthMonitor die)
// ============================================================================
// At 33Hz ticks, 500ms = ~16 ticks without a core1_loop_count increment.
static constexpr uint8_t kCore1StallThreshold = 17;

// ============================================================================
// LedEngine struct
// ============================================================================
struct LedEngine {
    QActive super;
    QTimeEvt tick_timer;        // ~33Hz animation tick (every 3 ticks at 100Hz)
    uint8_t layers[kLayerCount]; // Pattern code per layer (0 = inactive)
    ws2812_mode_t last_mode;
    ws2812_rgb_t last_color;
    ws2812_rgb_t last_alt_color;   // MODE_ALTERNATE dedup
    uint32_t last_core1_count;  // Core1 vitality fallback
    uint8_t core1_stall_ticks;  // Consecutive ticks without core1 progress
    uint8_t notify_bar_level;   // Station synced fill level (1..N, 0 unsynced)
    uint8_t station_drawn_bar_level;
    uint8_t station_drawn;      // Last station pattern, 0 = none
    uint32_t station_mark_ms;
    bool station_flash_on;
};

static LedEngine g_ledEngine;
static bool g_ledEngineStarted = false;

// Dev override: non-zero wins over all layers. LED-test CLI only. 0 = off.
static uint8_t g_devOverridePattern = 0;

// Queue depth 8: pattern change events + tick events. Callers should
// deduplicate before posting (see AO_LedEngine_post_pattern).
static QEvtPtr g_ledEngineQueue[8];

// Forward declarations
static QState led_engine_initial(LedEngine * const me, QEvt const * const e);
static QState led_engine_running(LedEngine * const me, QEvt const * const e);

//----------------------------------------------------------------------------
// Helpers

// Only call status_led_set_mode() on transitions to avoid resetting animation state
static void led_set_if_changed(LedEngine * const me,
                                ws2812_mode_t mode, ws2812_rgb_t color) {
    if (mode != me->last_mode ||
        color.r != me->last_color.r ||
        color.g != me->last_color.g ||
        color.b != me->last_color.b) {
        me->last_mode  = mode;
        me->last_color = color;
        status_led_set_mode(mode, color);
    }
}

// Stage L: dedup helper for two-color alternating mode.
static bool rgb_eq(ws2812_rgb_t a, ws2812_rgb_t b) {
    return a.r == b.r && a.g == b.g && a.b == b.b;
}

static void led_set_alternate_if_changed(LedEngine * const me,
                                          ws2812_rgb_t a, ws2812_rgb_t b) {
    if (me->last_mode != WS2812_MODE_ALTERNATE ||
        !rgb_eq(a, me->last_color) ||
        !rgb_eq(b, me->last_alt_color)) {
        me->last_mode = WS2812_MODE_ALTERNATE;
        me->last_color = a;
        me->last_alt_color = b;
        status_led_set_mode_alternate(a, b, 250U);  // 250ms each = 2Hz toggle
    }
}

static constexpr uint32_t kStationSweepPeriodMs = 2000U;     // 0.5 Hz smooth working sweep
static constexpr uint32_t kStationLossSweepPeriodMs = 500U;  // 2.0 Hz faster alert sweep for link loss
static constexpr uint32_t kStationFlashHalfMs = 250U;        // 2 Hz (distinct from 5 Hz fault blink)
static constexpr uint32_t kStationStandbyOnMs = 250U;  // 1 Hz, 25% duty (sunlight-readable standby)
static constexpr uint32_t kStationStandbyOffMs = 750U;
static constexpr uint32_t kStationBreathePeriodMs = 1000U;  // 1 Hz smooth pulse
static constexpr uint32_t kDefaultBreathePeriodMs = 2000U;  // 0.5 Hz (kCalBaro)

static bool led_is_station(uint8_t val) {
    return val >= rc::led::kStationInactive && val <= rc::led::kStationLinkLost;
}

static bool led_station_step_standby_phase(LedEngine * const me, uint32_t now,
                                           bool entered) {
    if (entered) {
        me->station_flash_on = true;
        return true;
    }
    const uint32_t hold =
        me->station_flash_on ? kStationStandbyOnMs : kStationStandbyOffMs;
    if ((now - me->station_mark_ms) >= hold) {
        me->station_mark_ms = now;
        me->station_flash_on = !me->station_flash_on;
        return true;
    }
    return false;
}

static void led_station_step_sweep(LedEngine * const me, uint32_t now,
                                   uint32_t period_ms, ws2812_rgb_t color,
                                   bool kitt_tail = false) {
    status_led_set_sweep_bar(color, now - me->station_mark_ms, period_ms, kitt_tail);
}

static void led_station_step_flash(LedEngine * const me, uint32_t now,
                                   bool entered, ws2812_rgb_t color) {
    if (entered) {
        status_led_set_flash_bar(color, true);
    } else if ((now - me->station_mark_ms) >= kStationFlashHalfMs) {
        me->station_mark_ms = now;
        me->station_flash_on = !me->station_flash_on;
        status_led_set_flash_bar(color, me->station_flash_on);
    }
}

static void led_station_draw_bar(LedEngine * const me, bool entered,
                                 ws2812_rgb_t color) {
    const uint8_t lit = (me->notify_bar_level > 0U) ? me->notify_bar_level : 1U;
    if (entered || me->station_drawn_bar_level != lit) {
        me->station_drawn_bar_level = lit;
        status_led_set_signal_bar(lit, color);
    }
}

// Canonical 1-LED status-first core (single WS2812 or discrete RGB).
static void led_render_station_single(LedEngine * const me, uint8_t val,
                                      uint32_t now, bool entered) {
    switch (val) {
        case rc::led::kStationInactive:
            if (led_station_step_standby_phase(me, now, entered)) {
                led_set_if_changed(
                    me,
                    me->station_flash_on ? WS2812_MODE_SOLID : WS2812_MODE_OFF,
                    me->station_flash_on ? kColorBlue : kColorOff);
            }
            break;
        case rc::led::kStationHailing:
            status_led_set_breathe_period(kStationBreathePeriodMs);
            led_set_if_changed(me, WS2812_MODE_BREATHE, kColorBlue);
            break;
        case rc::led::kStationCommChange:
            status_led_set_breathe_period(kStationBreathePeriodMs);
            led_set_if_changed(me, WS2812_MODE_BREATHE, kColorAmber);
            break;
        case rc::led::kStationActiveUnsynced:
            led_set_alternate_if_changed(me, kColorGreen, kColorOff);
            break;
        case rc::led::kStationCoppResync:
            led_set_alternate_if_changed(me, kColorAmber, kColorOff);
            break;
        case rc::led::kStationSyncedNominal:
            led_set_if_changed(me, WS2812_MODE_SOLID, kColorGreen);
            break;
        case rc::led::kStationSyncedMarginal:
            led_set_if_changed(me, WS2812_MODE_SOLID, kColorAmber);
            break;
        case rc::led::kStationLinkLost:
            led_set_alternate_if_changed(me, kColorRed, kColorOff);
            break;
        default:
            break;
    }
}

// Auxiliary >1-LED strip rendering (uniform bar + smooth sweeps + 2 Hz flashes).
static void led_render_station(LedEngine * const me, uint8_t val) {
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    const bool entered = (me->station_drawn != val);
    if (entered) {
        me->station_drawn = val;
        me->station_mark_ms = now;
        me->station_flash_on = true;
    }
    if constexpr (board::kNeoPixelCount <= 1U) {
        led_render_station_single(me, val, now, entered);
        return;
    }
    // Next uniform pattern must call status_led_set_mode again. The chain
    // is in PIXELS until then, so a matching last_mode would skip it.
    me->last_mode = WS2812_MODE_PIXELS;
    switch (val) {
        case rc::led::kStationInactive:
            if (led_station_step_standby_phase(me, now, entered)) {
                status_led_set_signal_bar(
                    me->station_flash_on ? 1U : 0U,
                    me->station_flash_on ? kColorBlue : kColorOff);
            }
            break;
        case rc::led::kStationHailing:
            led_station_step_sweep(me, now, kStationSweepPeriodMs, kColorBlue);
            break;
        case rc::led::kStationCommChange:
            led_station_step_sweep(me, now, kStationSweepPeriodMs, kColorAmber);
            break;
        case rc::led::kStationActiveUnsynced:
            led_station_step_flash(me, now, entered, kColorGreen);
            break;
        case rc::led::kStationCoppResync:
            led_station_step_flash(me, now, entered, kColorAmber);
            break;
        case rc::led::kStationSyncedNominal:
            led_station_draw_bar(me, entered, kColorGreen);
            break;
        case rc::led::kStationSyncedMarginal:
            led_station_draw_bar(me, entered, kColorAmber);
            break;
        case rc::led::kStationLinkLost:
            led_station_step_sweep(me, now, kStationLossSweepPeriodMs, kColorRed);
            break;
        default:
            break;
    }
}

struct LedPatternSpec {
    uint8_t pattern;
    ws2812_mode_t mode;
    ws2812_rgb_t color;
    ws2812_rgb_t alt_color;
    bool alternate;
};

static constexpr LedPatternSpec kLedPatternTable[] = {
    // Calibration overlays
    {kCalNeoGyro,              WS2812_MODE_BLINK,        kColorYellow,  kColorOff,   false},
    {kCalNeoLevel,             WS2812_MODE_BLINK,        kColorYellow,  kColorOff,   false},
    {kCalNeoBaro,              WS2812_MODE_BREATHE,      kColorCyan,    kColorOff,   false},
    {kCalNeoAccelWait,         WS2812_MODE_BLINK,        kColorYellow,  kColorOff,   false},
    {kCalNeoAccelSample,       WS2812_MODE_SOLID,        kColorYellow,  kColorOff,   false},
    {kCalNeoMag,               WS2812_MODE_RAINBOW,      kColorWhite,   kColorOff,   false},
    {kCalNeoSuccess,           WS2812_MODE_SOLID,        kColorGreen,   kColorOff,   false},
    {kCalNeoFail,              WS2812_MODE_BLINK_FAST,   kColorRed,     kColorOff,   false},
    // RX link quality overlays
    {kRxNeoReceiving,          WS2812_MODE_SOLID,        kColorGreen,   kColorOff,   false},
    {kRxNeoGap,                WS2812_MODE_BLINK,        kColorYellow,  kColorOff,   false},
    {kRxNeoLost,               WS2812_MODE_BLINK_FAST,   kColorRed,     kColorOff,   false},
    // Stage L: beacon-overlay composed patterns (state color + white alt 2Hz)
    {kFdNeoLandedBeacon,       WS2812_MODE_ALTERNATE,    kColorGreen,   kColorWhite, true},
    {kFdNeoAbortBeacon,        WS2812_MODE_ALTERNATE,    kColorRed,     kColorWhite, true},
    {kFaultNeoImuFailBeacon,   WS2812_MODE_ALTERNATE,    kColorRed,     kColorWhite, true},
    {kFaultNeoEskfFailBeacon,  WS2812_MODE_ALTERNATE,    kColorRed,     kColorWhite, true},
    {kFaultNeoBaroFailBeacon,  WS2812_MODE_ALTERNATE,    kColorOrange,  kColorWhite, true},
    {kFaultNeoPioWdtBeacon,    WS2812_MODE_ALTERNATE,    kColorOrange,  kColorWhite, true},
    {kFaultNeoCore1StallBeacon,WS2812_MODE_ALTERNATE,    kColorMagenta, kColorWhite, true},
    // Flight phase overlays
    {kFdNeoArmed,              WS2812_MODE_SOLID,        kColorRed,     kColorOff,   false},
    {kFdNeoBoost,              WS2812_MODE_SOLID,        kColorRed,     kColorOff,   false},
    {kFdNeoCoast,              WS2812_MODE_SOLID,        kColorYellow,  kColorOff,   false},
    {kFdNeoDrogue,             WS2812_MODE_BLINK,        kColorRed,     kColorOff,   false},
    {kFdNeoMain,               WS2812_MODE_BLINK,        kColorRed,     kColorOff,   false},
    {kFdNeoLanded,             WS2812_MODE_BLINK,        kColorGreen,   kColorOff,   false},
    {kFdNeoAbort,              WS2812_MODE_BLINK_FAST,   kColorRed,     kColorOff,   false},
    {kFdNeoBeacon,             WS2812_MODE_BLINK,        kColorWhite,   kColorOff,   false},
    {kFdNeoPreArmFail,         WS2812_MODE_DOUBLE_FLASH, kColorYellow,  kColorOff,   false},
    {kFdNeoBootInit,           WS2812_MODE_RAINBOW,      kColorWhite,   kColorOff,   false},
    // Sensor status patterns
    {kSensorNeoEskfInit,       WS2812_MODE_BLINK_FAST,   kColorRed,     kColorOff,   false},
    {kSensorNeoGps3d,          WS2812_MODE_SOLID,        kColorGreen,   kColorOff,   false},
    {kSensorNeoGps2d,          WS2812_MODE_BLINK,        kColorGreen,   kColorOff,   false},
    {kSensorNeoGpsSearch,      WS2812_MODE_BLINK,        kColorYellow,  kColorOff,   false},
    {kSensorNeoGpsNoNmea,      WS2812_MODE_BLINK_FAST,   kColorCyan,    kColorOff,   false},
    {kSensorNeoNoGps,          WS2812_MODE_BLINK,        kColorBlue,    kColorOff,   false},
    {kSensorNeoTimeout,        WS2812_MODE_SOLID,        kColorMagenta, kColorOff,   false},
    // Fault patterns (ascending priority — IVP-106)
    {kFaultNeoPioWdt,          WS2812_MODE_SOLID,        kColorOrange,  kColorOff,   false},
    {kFaultNeoBaroFail,        WS2812_MODE_BLINK_FAST,   kColorOrange,  kColorOff,   false},
    {kFaultNeoEskfFail,        WS2812_MODE_BLINK,        kColorRed,     kColorOff,   false},
    {kFaultNeoImuFail,         WS2812_MODE_BLINK_FAST,   kColorRed,     kColorOff,   false},
    {kFaultNeoSafeMode,        WS2812_MODE_ALTERNATE,    kColorBlue,    kColorWhite, true},
    {kFaultNeoCore1Stall,      WS2812_MODE_SOLID,        kColorMagenta, kColorOff,   false},
};

// Map pattern value -> mode + color
static void led_apply_pattern(LedEngine * const me, uint8_t val) {
    if (led_is_station(val)) {
        led_render_station(me, val);
        return;
    }
    me->station_drawn = 0;
    for (const auto& entry : kLedPatternTable) {
        if (entry.pattern != val) {
            continue;
        }
        if (entry.alternate) {
            led_set_alternate_if_changed(me, entry.color, entry.alt_color);
        } else {
            if (entry.mode == WS2812_MODE_BREATHE) {
                status_led_set_breathe_period(kDefaultBreathePeriodMs);
            }
            led_set_if_changed(me, entry.mode, entry.color);
        }
        return;
    }
}

//----------------------------------------------------------------------------
// Core 1 vitality check (Council A1 defense-in-depth)
//
// IVP-116: health fault decoding moved to AO_Notify. LedEngine retains
// only the Core 1 vitality check as a local safety net — if AO_Notify
// or AO_HealthMonitor crash, this still fires the Core1 stall pattern.
//
// Reads core1_loop_count from seqlock snapshot. If unchanged for
// kCore1StallThreshold consecutive ticks (~500ms), sets fault layer.

static void led_check_core1_vitality(LedEngine * const me,
                                      const shared_sensor_data_t* snap) {
    // Station and relay do not run the sensor loop. core1_loop_count
    // stays put by design. Same gate as health_monitor check_core1_vitality.
    if constexpr (!job::kRoleSamplesCore1) {
        me->layers[kLayerFault] = 0;
        return;
    }
    // snap==nullptr: seqlock failed (the stall this fallback exists for).
    const bool progressed = (snap != nullptr) &&
                            (snap->core1_loop_count != me->last_core1_count);
    if (progressed) {
        me->last_core1_count = snap->core1_loop_count;
        me->core1_stall_ticks = 0;
        me->layers[kLayerFault] = 0;  // Clear fault when Core 1 recovers
    } else {
        if (me->core1_stall_ticks < kCore1StallThreshold) {
            me->core1_stall_ticks++;
        }
        if (me->core1_stall_ticks >= kCore1StallThreshold) {
            me->layers[kLayerFault] = kFaultNeoCore1Stall;
        }
    }
}

//----------------------------------------------------------------------------
// Priority compositor: iterate layers from highest to lowest.
// First non-zero layer wins. If all zero, default blue blink (idle layer).

static void led_apply_compositor(LedEngine * const me) {
    // Stage L IVP-L1: dev override beats all layers (for LED pattern test CLI).
    if (g_devOverridePattern != 0) {
        led_apply_pattern(me, g_devOverridePattern);
        return;
    }

    // Idle layer is always set as fallback
    me->layers[kLayerIdle] = kSensorNeoNoGps;  // Blue blink default

    for (uint8_t i = 0; i < kLayerCount; i++) {
        if (me->layers[i] != 0) {
            led_apply_pattern(me, me->layers[i]);
            return;
        }
    }
    // Should not reach here (kLayerIdle is always non-zero), but just in case
    led_set_if_changed(me, WS2812_MODE_BLINK, kColorBlue);
}

//----------------------------------------------------------------------------
// State handlers

static QState led_engine_initial(LedEngine * const me, QEvt const * const e) {
    (void)e;
    for (uint8_t i = 0; i < kLayerCount; i++) {
        me->layers[i] = 0;
    }
    me->last_mode = WS2812_MODE_OFF;
    me->last_color = kColorOff;
    me->last_alt_color = kColorOff;
    me->last_core1_count = 0;
    me->core1_stall_ticks = 0;
    me->notify_bar_level = 0U;
    me->station_drawn_bar_level = 0U;
    me->station_drawn = 0U;
    me->station_mark_ms = 0U;
    me->station_flash_on = false;

    // Subscribe to LED events (IVP-116: only SIG_LED_PATTERN, from AO_Notify)
    QActive_subscribe(&me->super, rc::SIG_LED_PATTERN);

    // ~33Hz animation tick (every 3 ticks at 100Hz base)
    QTimeEvt_armX(&me->tick_timer, 3U, 3U);
    return Q_TRAN(&led_engine_running);
}

static QState led_engine_running(LedEngine * const me, QEvt const * const e) {
    switch (e->sig) {
    case SIG_LED_TICK: {
        // IVP-117: only Core 1 vitality fallback reads the seqlock now.
        // Sensor status + GPS/ESKF evaluation moved to AO_Notify.
        shared_sensor_data_t snap{};
        if (seqlock_read(&g_sensorSeqlock, &snap)) {
            led_check_core1_vitality(me, &snap);
        } else {
            led_check_core1_vitality(me, nullptr);
        }

        // Apply priority compositor and drive animation frame
        led_apply_compositor(me);
        status_led_update();
        return Q_HANDLED();
    }

    case rc::SIG_LED_PATTERN: {
        // IVP-116: resolved pattern from AO_Notify's LED backend.
        const rc::LedPatternEvt* pe =
            rc::evt_cast<rc::LedPatternEvt>(e);
        me->layers[kLayerNotify] = pe->pattern;  // 0 clears the layer
        me->notify_bar_level = pe->bar_level;
        return Q_HANDLED();
    }

    default:
        break;
    }
    return Q_SUPER(&QHsm_top);
}

//----------------------------------------------------------------------------
// Public interface

QActive * const AO_LedEngine = &g_ledEngine.super;

void AO_LedEngine_start(uint8_t prio) {
    g_ledEngineStarted = true;
    QActive_ctor(&g_ledEngine.super,
                 Q_STATE_CAST(&led_engine_initial));

    QTimeEvt_ctorX(&g_ledEngine.tick_timer, &g_ledEngine.super,
                   SIG_LED_TICK, 0U);

    QActive_start(&g_ledEngine.super,
                  Q_PRIO(prio, 0U),
                  g_ledEngineQueue,
                  Q_DIM(g_ledEngineQueue),
                  nullptr, 0U,
                  nullptr);
}

static uint8_t g_lastPostedPattern = 0;
static uint8_t g_lastPostedBarLevel = 0;

void AO_LedEngine_post_pattern(uint8_t pattern, uint8_t bar_level) {
    // Guard: no-op if AO hasn't been started yet (init-time LED callbacks
    // fire before QF_run -- e.g., flight_director_init IDLE entry action).
    if (!g_ledEngineStarted) {
        return;
    }
    // Deduplicate: don't post if pattern hasn't changed. Callers like
    // telemetry_radio_tick post every cycle -- without this, queue overflows.
    if (pattern == g_lastPostedPattern && bar_level == g_lastPostedBarLevel) {
        return;
    }
    g_lastPostedPattern = pattern;
    g_lastPostedBarLevel = bar_level;

    // Static event — QV does NOT copy posted events; the queue stores
    // the pointer. A stack-local event becomes a use-after-free once the
    // caller returns (QV dispatches the receiver later in its while loop
    // after the caller's stack has been reclaimed). Static storage is
    // safe here because this function is only called from handler context
    // on Core 0 under the cooperative QV scheduler — no ISR posts the
    // same event, and dedup prevents overlapping posts within one tick.
    // (Discovered during IVP-117 HW verify — see LESSONS_LEARNED.)
    static rc::LedPatternEvt g_evt;
    g_evt.super = QEVT_INITIALIZER(rc::SIG_LED_PATTERN);
    g_evt.pattern = pattern;
    g_evt.bar_level = bar_level;
    QACTIVE_POST(&g_ledEngine.super, &g_evt.super, nullptr);
}

// IVP-116: AO_LedEngine_post_override() removed — RCOS now calls
// AO_Notify_post_cal_intent() instead.

// Stage L IVP-L1: dev-only forced pattern (for LED test CLI).
// Writes a single static variable that the compositor checks first.
// Safe from Core 0 handler context; not intended for flight code.
void AO_LedEngine_dev_force_fault_layer(uint8_t pattern) {
    g_devOverridePattern = pattern;
}
