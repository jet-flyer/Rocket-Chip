// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// Flight phases: 7 nominal + ABORT + FAULT (kCount = 9). DROGUE/MAIN are DESCENT sub-phases.
// Enum is contiguous for arrays and the wire.
//============================================================================
#ifndef ROCKETCHIP_FLIGHT_STATE_H
#define ROCKETCHIP_FLIGHT_STATE_H

#include <stdint.h>

namespace rc {

// ============================================================================
// Flight Phase Enum
//
// Values are contiguous starting from 0 for array indexing and compact
// wire encoding in PCM frames and telemetry packets (uint8_t).
//
// Phase topology (UML statechart hierarchy):
//   [top]
//     ├── Idle
//     ├── Armed
//     ├── Boost
//     ├── Coast
//     ├── Descent (superstate)
//     │     ├── DrogueDescent
//     │     └── MainDescent
//     ├── Landed
//     ├── Abort   (operator-commanded abort)
//     └── Fault   (degraded in-place after detected fault; ARM never coexists with Fault)
//
// kAbort vs kFault: kAbort is operator-driven ("I am ending this flight"). kFault
// is fault-handler-driven ("ARM has lost integrity; PIO timers still deploy
// chutes; the firmware is no longer trustworthy for arming decisions"). The FD
// never voluntarily enters kFault from normal flow — only from the phase-aware
// hardfault dispatch or from the anomalous-boot confidence gate.
// ============================================================================
enum class FlightPhase : uint8_t {
    kIdle           = 0,
    kArmed          = 1,
    kBoost          = 2,
    kCoast          = 3,
    kDrogueDescent  = 4,
    kMainDescent    = 5,
    kLanded         = 6,
    kAbort          = 7,
    kFault          = 8,

    kCount          = 9   // Sentinel — number of phases (not a valid phase)
};

// Phase name strings for logging and CLI output
const char* flight_phase_name(FlightPhase phase);

// Explicit MET origin mode (House Rule, 2026-12-08: replaces 0 = plug-in sentinel).
enum class MetStartMode : uint8_t {
    kPlugIn = 0,    // MET counts from board power-on / plug-in
    kLaunch = 1     // MET starts when FlightPhase::kBoost (launch) is detected
};

// ============================================================================
// Fault-handler-observable phase accessor (fault-recovery 2026-05-14, B.3)
//
// The fault handler (memmanage_fault_handler, Q_onError) must read the
// current flight phase to choose between B.1 (in-flight degrade → kFault)
// and B.2 (pad acked-reset). Constraints on the accessor:
//   - Must NOT allocate, post events, or take locks.
//   - Must be safe to read from any context, including a barely-functional
//     ARM about to fault again.
//   - Must detect silent corruption of the underlying byte (council round 2
//     Professor: store as phase + ~phase pair; mismatch → fall back to kFault
//     as the most conservative interpretation).
//
// Layout: uint32 packed as { 0x00, 0x00, ~phase_byte, phase_byte }. Plain
// uint32 read on Cortex-M33 is atomic; pair validation rejects corruption
// without locks.
// ============================================================================

// Write the checksummed pair. Called from flight_director.cpp's enter_phase()
// on every phase transition. Must be reachable from anywhere the phase
// changes — NOT just the canonical FD HSM (e.g., the fault handler can
// directly set kFault via this accessor).
void flight_phase_observable_set(FlightPhase phase);

// Read with checksum validation. Returns the phase if the pair is
// consistent; returns FlightPhase::kFault on mismatch (safe-by-default
// interpretation: "if we can't trust the phase byte, we're in fault").
FlightPhase flight_phase_observable_get();

// ============================================================================
// Flight Event Markers
//
// Timestamps (ms since boot) for key flight events. Zero = not yet occurred.
// These are logged in PCM frames and used by post-flight analysis tools.
// ============================================================================
struct FlightMarkers {
    uint32_t armed_ms;              // ARM command accepted
    uint32_t launch_ms;             // Launch detected (accel guard fired)
    uint32_t burnout_ms;            // Motor burnout detected
    uint32_t apogee_ms;             // Apogee detected (velocity zero-cross)
    uint32_t drogue_deploy_ms;      // Drogue chute deploy
    uint32_t main_deploy_ms;        // Main chute deploy (altitude guard)
    uint32_t landing_ms;            // Landing detected (stationary guard)
    uint32_t abort_ms;              // Abort triggered

    void clear() {
        armed_ms = 0;
        launch_ms = 0;
        burnout_ms = 0;
        apogee_ms = 0;
        drogue_deploy_ms = 0;
        main_deploy_ms = 0;
        landing_ms = 0;
        abort_ms = 0;
    }
};

// ============================================================================
// Flight State — Runtime tracking (owned by FlightDirector)
// ============================================================================
struct FlightState {
    FlightPhase current_phase;      // Current HSM phase
    FlightPhase previous_phase;     // Phase before last transition (for abort source tracking)
    FlightMarkers markers;          // Event timestamps
    uint32_t phase_entry_ms;        // When current phase was entered (ms since boot)
    uint32_t transition_count;      // Total number of phase transitions (diagnostic)

    // Persistent pyro-fired flags — latched on fire. Cleared only in
    // FlightState::init() (FD construct / reset), not by a RESET command name.
    // Set by both smart path (Action Executor) and PIO backup timers.
    // Queried by CLI, telemetry, and SPIN model (!drogue_fired guard).
    bool drogue_fired;
    bool main_fired;

    void init() {
        current_phase = FlightPhase::kIdle;
        previous_phase = FlightPhase::kIdle;
        markers.clear();
        phase_entry_ms = 0;
        transition_count = 0;
        drogue_fired = false;
        main_fired = false;
    }
};

} // namespace rc

#endif // ROCKETCHIP_FLIGHT_STATE_H
