// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// Mission Profile — Flight Configuration Data
//
// MissionProfile is the configuration data that feeds the Flight Director.
// Boot uses rc::kDefaultRocketProfile (compile-time). Flash profile
// selection is not implemented. The Flight Director reads a
// const MissionProfile* — it never modifies the profile.
//
// Distinct from job.h (device role: vehicle vs station). A vehicle always
// uses the same job (vehicle), but may fly different MissionProfiles
// (rocket vs HAB vs freeform).
//
// The struct is final and serialization-ready (no pointers, no vtable).
//============================================================================
#ifndef ROCKETCHIP_MISSION_PROFILE_H
#define ROCKETCHIP_MISSION_PROFILE_H

#include <stdint.h>
#include "rocketchip/log_policy.h"
#include "rocketchip/optional_param.h"
#include "flight_state.h"
#include "../fusion/phase_qr.h"

namespace rc {

// ============================================================================
// Mission Profile ID — compile-time field; flash selection is not implemented
// ============================================================================
enum class ProfileId : uint8_t {
    kRocket     = 0,
    kHab        = 1,
    kFreeform   = 2,
    kCount      = 3
};

// ============================================================================
// Mission Profile — flight configuration data
//
// Lengths/speeds/accels: m, m/s, m/s^2. Timeouts *_ms. drogue/main_timer_s from ARM. Lat/lon deg.
// ============================================================================
struct MissionProfile {
    ProfileId id;
    char name[16];                      // Human-readable name for CLI/logs

    // --- Timing ---
    uint32_t armed_timeout_ms;          // Auto-disarm if no launch
    uint32_t abort_timeout_ms;          // Pad (launch_ms==0) → IDLE; else LED beacon
    uint32_t coast_timeout_ms;          // Missed apogee fallback
    float los_timeout_s;                // Link loss-of-signal timeout in seconds (project decision; derives Prox-1 Maximum_Failed_Token_Passes)

    // --- Guard thresholds ---
    // Thresholds from ArduPilot patterns / estimates. Validate on flight
    // data before depending on automatic detection.
    float launch_accel_threshold;       // Body-Z accel for launch detect (m/s^2)
    uint32_t launch_sustain_ms;         // Sustain time for launch accel

    float burnout_accel_threshold;      // Accel magnitude for burnout (m/s^2)
    uint32_t burnout_sustain_ms;

    float apogee_velocity_threshold;    // Vertical velocity for zero-cross (m/s)
    uint32_t apogee_sustain_ms;

    uint32_t baro_peak_sustain_ms;      // Sustain hold for kBaroPeak (ms)

    float main_deploy_altitude_m;       // AGL altitude for main chute (m)
    uint32_t main_deploy_sustain_ms;

    float landing_velocity_threshold;   // Velocity norm for stationary (m/s)
    uint32_t landing_sustain_ms;

    // --- Baro-stationary landing (ESKF-independent) ---
    float baro_landing_rate_threshold_mps;  // |alt rate| threshold for stationary (m/s)
    uint32_t baro_landing_sustain_ms;       // Sustain window for baro-stationary guard
    OptionalParam<uint32_t> descent_max_duration_ms; // Last-resort backstop (explicit enabled + ms)

    // Opening shock, every profile. Specific force above a settled canopy (~1 g)
    // and a drop in NED down-speed. Gravity cannot produce that drop.
    float chute_spike_mps2;
    float chute_deltav_mps;
    uint32_t chute_sustain_ms;

    // --- Safety lockouts ---
    // Phase gating (COAST/DROGUE only) is primary. Tune velocity vs chute rating.
    float deploy_lockout_mps;           // Velocity lockout for deployment (m/s)
    uint32_t apogee_lockout_ms;         // Min time after launch before apogee

    // --- Timer backups ---
    // HPR (H+) defaults. HAB/low-power profiles need different values.
    uint32_t burnout_backup_ms;         // Max time in BOOST before forced COAST
    uint32_t main_backup_ms;            // Max time in DROGUE before forced MAIN

    // --- Combinator config ---
    bool apogee_require_both;           // true=AND (vel+baro), false=OR

    // --- Abort behavior ---
    bool abort_fires_drogue_from_boost; // ABORT-from-BOOST fires drogue
    bool abort_fires_drogue_from_coast; // ABORT-from-COAST fires drogue

    // --- Pre-arm checks ---
    bool require_gps_lock;              // Tier 2: GPS lock required for ARM
    bool require_mag_cal;               // Tier 2: Magnetometer calibration required
    bool require_radio;                 // Tier 2: Radio link required

    // --- Pyro ---
    bool has_pyro;                      // Profile includes pyro channels

    // --- USB console (sitting 5). Locked from catalog SET. ---
    bool usb_arm_inhibit;               // PX4-style: refuse USB ARM when true
    bool usb_config_en;                 // USB console config allowed (profile)

    // --- PIO backup deployment timers (WIP, R-39) ---
    // Explicit enable state + physical timeout (seconds from ARM).
    OptionalParam<float> drogue_timer_s;
    OptionalParam<float> main_timer_s;

    // --- Default location for WMM lookup (Core tier, no GPS) ---
    float default_lat_deg;              // Latitude for no-GPS WMM lookup (Dallas TX default)
    float default_lon_deg;              // Longitude for no-GPS WMM lookup
    bool  has_default_location;         // True if default_lat/lon are a real location (explicit, replaces 0,0 sentinel)

    MetStartMode met_start_mode;        // kPlugIn or kLaunch (explicit enum; replaces 0 sentinel)
    // True: NASA day/hh:mm:ss (HAB). False: hh:mm:ss only (rocket).
    bool met_show_days;
    bool pio_backup_timer_en;           // WIP (R-39): enable PIO backup deploy timers (default false)

    // --- Flight logging (Phase 2 Logging Rework) ---
    OptionalParam<uint32_t> log_post_landing_stop_ms; // Post-landing recording tail before auto-stop
    uint32_t log_pretrigger_ms;                       // Target pre-trigger RAM ring horizon (ms)
    bool log_diagnostics_en;                          // Stage 17 IVP-135a opt-in Tier 2 (APID 0x016)
    LogFullPolicy log_full_policy;                    // Full-media policy (default kStop)

    // --- Phase Q/R ---
    // Per-phase noise model for ESKF adaptive estimation.
    // Q scales are multipliers on baseline sigma^2 values (>= 1.0).
    // R values are absolute measurement noise (> 0.0).
    // Generated from Q_*/R_* fields in .cfg by generate_profile.py.
    PhaseQRTable phase_qr;
};

} // namespace rc

// Generated profile + kDefaultRocketRadioConfig (R-4: do not silent-regen).
#include "mission_profile_data.h"

#endif // ROCKETCHIP_MISSION_PROFILE_H
