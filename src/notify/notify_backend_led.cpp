// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// LED backend: Fault > Cal > Flight > Radio > Sensor. First non-zero pattern wins.
// Posted to AO_LedEngine from AO_Notify's 33 Hz tick.
//============================================================================

#include "notify_resolver.h"
#include "rocketchip/led_patterns.h"
#include "starcom/adapters/link_notify.h"

#ifndef ROCKETCHIP_HOST_TEST
#include "active_objects/ao_led_engine.h"
#endif

namespace rc {
namespace notify {

// ============================================================================
// Per-category pattern lookups
// Returns 0 (kOff / empty-category sentinel) if the intent is kNone.
// ============================================================================

static uint8_t fault_to_pattern(FaultIntent f) {
    switch (f) {
        case FaultIntent::kCore1Stall: return rc::led::kFaultCore1Stall;
        case FaultIntent::kSafeMode:   return rc::led::kFaultSafeMode;
        case FaultIntent::kImuFail:    return rc::led::kFaultImuFail;
        case FaultIntent::kEskfFail:   return rc::led::kFaultEskfFail;
        case FaultIntent::kBaroFail:   return rc::led::kFaultBaroFail;
        case FaultIntent::kPioWdt:     return rc::led::kFaultPioWdt;
        case FaultIntent::kNone:       return 0;
    }
    return 0;
}

static uint8_t cal_to_pattern(CalIntent c) {
    switch (c) {
        case CalIntent::kFail:         return rc::led::kCalFail;
        case CalIntent::kSuccess:      return rc::led::kCalSuccess;
        case CalIntent::kMag:          return rc::led::kCalMag;
        case CalIntent::kAccelSample:  return rc::led::kCalAccelSample;
        case CalIntent::kAccelWait:    return rc::led::kCalAccelWait;
        case CalIntent::kBaro:         return rc::led::kCalBaro;
        case CalIntent::kLevel:        return rc::led::kCalLevel;
        case CalIntent::kGyro:         return rc::led::kCalGyro;
        case CalIntent::kNone:         return 0;
    }
    return 0;
}

static uint8_t phase_to_pattern(PhaseIntent p) {
    switch (p) {
        case PhaseIntent::kBeacon:     return rc::led::kFdBeacon;
        case PhaseIntent::kAbort:      return rc::led::kFdAbort;
        case PhaseIntent::kLanded:     return rc::led::kFdLanded;
        case PhaseIntent::kMain:       return rc::led::kFdMain;
        case PhaseIntent::kDrogue:     return rc::led::kFdDrogue;
        case PhaseIntent::kCoast:      return rc::led::kFdCoast;
        case PhaseIntent::kBoost:      return rc::led::kFdBoost;
        case PhaseIntent::kArmed:      return rc::led::kFdArmed;
        case PhaseIntent::kPreArmFail: return rc::led::kFdPreArmFail;
        case PhaseIntent::kInit:       return rc::led::kFdBootInit;
        case PhaseIntent::kIdle:       return 0;  // Fall through
        case PhaseIntent::kNone:       return 0;
    }
    return 0;
}

static uint8_t station_to_pattern(const NotifyState& s) {
    if (!s.station_active) {
        return 0;
    }
    using starcom::adapters::LinkNotifyKind;
    using starcom::adapters::SignalGrade;
    switch (static_cast<LinkNotifyKind>(s.station_kind)) {
        case LinkNotifyKind::kInactive:       return rc::led::kStationInactive;
        case LinkNotifyKind::kHailing:        return rc::led::kStationHailing;
        case LinkNotifyKind::kCommChange:     return rc::led::kStationCommChange;
        case LinkNotifyKind::kActiveUnsynced: return rc::led::kStationActiveUnsynced;
        case LinkNotifyKind::kCoppResync:     return rc::led::kStationCoppResync;
        case LinkNotifyKind::kActiveSynced:
            return (static_cast<SignalGrade>(s.station_grade) == SignalGrade::kMarginal)
                       ? rc::led::kStationSyncedMarginal
                       : rc::led::kStationSyncedNominal;
        case LinkNotifyKind::kLinkLost:       return rc::led::kStationLinkLost;
    }
    return 0;
}

static uint8_t radio_to_pattern(RadioIntent r) {
    switch (r) {
        case RadioIntent::kLost:      return rc::led::kRxLost;
        case RadioIntent::kGap:       return rc::led::kRxGap;
        case RadioIntent::kReceiving: return rc::led::kRxReceiving;
        case RadioIntent::kNone:      return 0;
    }
    return 0;
}

static uint8_t sensor_to_pattern(SensorIntent s) {
    switch (s) {
        case SensorIntent::kTimeout:    return rc::led::kSensorTimeout;
        case SensorIntent::kEskfInit:   return rc::led::kSensorEskfInit;
        case SensorIntent::kGps3d:      return rc::led::kSensorGps3d;
        case SensorIntent::kGps2d:      return rc::led::kSensorGps2d;
        case SensorIntent::kGpsSearch:  return rc::led::kSensorGpsSearch;
        case SensorIntent::kGpsNoNmea:  return rc::led::kSensorGpsNoNmea;
        case SensorIntent::kNoGps:      return rc::led::kSensorNoGps;
        case SensorIntent::kNone:       return 0;
    }
    return 0;
}

// ============================================================================
// Beacon overlay — applied after priority resolution.
// beacon_manual: pure white (max visibility). beacon_auto: keep state color
// so recovery sees good/fault/safe-mode. Unmapped bases fall to white.
// ============================================================================
static uint8_t apply_beacon_overlay(uint8_t base, const NotifyState& s) {
    if (s.beacon_manual) {
        return rc::led::kFdBeacon;  // Pure white 2Hz — CLI findme / GCS beacon
    }
    if (!s.beacon_auto) {
        return base;
    }
    switch (base) {
        case rc::led::kFdLanded:        return rc::led::kFdLandedBeacon;
        case rc::led::kFdAbort:         return rc::led::kFdAbortBeacon;
        case rc::led::kFaultImuFail:    return rc::led::kFaultImuFailBeacon;
        case rc::led::kFaultEskfFail:   return rc::led::kFaultEskfFailBeacon;
        case rc::led::kFaultBaroFail:   return rc::led::kFaultBaroFailBeacon;
        case rc::led::kFaultPioWdt:     return rc::led::kFaultPioWdtBeacon;
        case rc::led::kFaultCore1Stall: return rc::led::kFaultCore1StallBeacon;
        case rc::led::kFaultSafeMode:   return rc::led::kFaultSafeMode;  // Already blue+white
        default:                        return rc::led::kFdBeacon;       // Pure white fallback
    }
}

// ============================================================================
// Priority resolver — Fault > station link > Cal > Flight > Radio > Sensor.
// First non-zero pattern wins. Idle is not a winner; miss → kSensorNoGps.
// Station link is not beacon-composed.
// ============================================================================
uint8_t resolve_led_pattern(const NotifyState& s) {
    uint8_t p = 0;
    if ((p = fault_to_pattern(s.fault))   != 0) { return apply_beacon_overlay(p, s); }
    if ((p = station_to_pattern(s))       != 0) { return p; }
    if ((p = cal_to_pattern(s.cal))       != 0) { return apply_beacon_overlay(p, s); }
    if ((p = phase_to_pattern(s.phase))   != 0) { return apply_beacon_overlay(p, s); }
    if ((p = radio_to_pattern(s.radio))   != 0) { return apply_beacon_overlay(p, s); }
    if ((p = sensor_to_pattern(s.sensor)) != 0) { return apply_beacon_overlay(p, s); }
    return apply_beacon_overlay(rc::led::kSensorNoGps, s);  // Idle fallback
}

// ============================================================================
// Backend update function
// ============================================================================
void notify_backend_led_update(const NotifyState& state) {
    uint8_t pattern = resolve_led_pattern(state);
#ifndef ROCKETCHIP_HOST_TEST
    AO_LedEngine_post_pattern(pattern, state.station_bar_level);
#else
    (void)pattern;
#endif
}

} // namespace notify
} // namespace rc
