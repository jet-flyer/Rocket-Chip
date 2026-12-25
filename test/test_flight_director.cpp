// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// IVP-68: Flight Director Host Tests
//
// Tests the QEP-based Flight Director HSM:
//   - FlightState initialization and phase enum properties
//   - Signal ordering and enum contiguity
//   - State transitions via signal sequences (happy path)
//   - Abort from each flight phase with source-specific behavior
//   - Reset paths
//   - Marker timestamps
//   - Timeout-driven transitions (armed auto-disarm, abort auto-land,
//     coast timeout forced apogee)
//   - MissionProfile struct properties
//   - Descent superstate hierarchy (ABORT handled at superstate level)
//   - Flight-in-progress sentinel on every IDLE entry; markers per arming
//============================================================================

#include <gtest/gtest.h>
#include "flight_director.h"
#include "guard_evaluator.h"
#include "safety/health_monitor.h"
#include "rocketchip/fused_state.h"
#include "safety/crash_record.h"

// Host test helper declared in flight_director.cpp
namespace rc {
extern void flight_director_test_set_time(FlightDirector* me, uint32_t ms);
}

// ============================================================================
// Test Fixture
// ============================================================================
class FlightDirectorTest : public ::testing::Test {
protected:
    rc::FlightDirector fd_;

    void SetUp() override {
        rc::fd_effect_host_reset();
        rc::flight_director_ctor(&fd_, &rc::kDefaultRocketProfile);
        rc::flight_director_init(&fd_);
    }

    void dispatch(uint16_t sig) {
        rc::flight_director_dispatch_signal(&fd_, sig);
    }

    void tick(uint32_t ms) {
        rc::flight_director_dispatch_tick(&fd_, ms);
    }

    void set_time(uint32_t ms) {
        rc::flight_director_test_set_time(&fd_, ms);
    }

    rc::FlightPhase phase() const {
        return rc::flight_director_phase(&fd_);
    }
};

// ============================================================================
// FlightState Init Tests
// ============================================================================

TEST_F(FlightDirectorTest, InitialPhaseIsIdle) {
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

TEST_F(FlightDirectorTest, InitialMarkersAllZero) {
    EXPECT_EQ(fd_.state.markers.armed_ms, 0u);
    EXPECT_EQ(fd_.state.markers.launch_ms, 0u);
    EXPECT_EQ(fd_.state.markers.burnout_ms, 0u);
    EXPECT_EQ(fd_.state.markers.apogee_ms, 0u);
    EXPECT_EQ(fd_.state.markers.drogue_deploy_ms, 0u);
    EXPECT_EQ(fd_.state.markers.main_deploy_ms, 0u);
    EXPECT_EQ(fd_.state.markers.landing_ms, 0u);
    EXPECT_EQ(fd_.state.markers.abort_ms, 0u);
}

TEST_F(FlightDirectorTest, InitialTransitionCountIsOne) {
    // Initial pseudostate → IDLE is one transition
    EXPECT_EQ(fd_.state.transition_count, 1u);
}

// ============================================================================
// Phase Enum Properties
// ============================================================================

TEST_F(FlightDirectorTest, PhaseEnumContiguous) {
    // Verify contiguous from 0 to kCount-1.
    // kFault added 2026-05-14 (fault-recovery architecture rework, commit (a)):
    // explicit degraded-in-place state distinct from operator-driven kAbort.
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kIdle), 0u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kArmed), 1u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kBoost), 2u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kCoast), 3u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kDrogueDescent), 4u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kMainDescent), 5u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kLanded), 6u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kAbort), 7u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kFault), 8u);
    EXPECT_EQ(static_cast<uint8_t>(rc::FlightPhase::kCount), 9u);
}

TEST_F(FlightDirectorTest, PhaseNamesValid) {
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kIdle), "IDLE");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kArmed), "ARMED");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kBoost), "BOOST");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kCoast), "COAST");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kDrogueDescent), "DROGUE_DESCENT");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kMainDescent), "MAIN_DESCENT");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kLanded), "LANDED");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kAbort), "ABORT");
    EXPECT_STREQ(rc::flight_phase_name(rc::FlightPhase::kCount), "UNKNOWN");
}

// ============================================================================
// Signal Ordering
// ============================================================================

TEST_F(FlightDirectorTest, SignalsStartAtQUserSig) {
    EXPECT_EQ(rc::SIG_TICK, Q_USER_SIG);
    EXPECT_GT(rc::SIG_MAX, rc::SIG_TICK);
}

TEST_F(FlightDirectorTest, SignalNamesValid) {
    EXPECT_STREQ(rc::flight_signal_name(rc::SIG_TICK), "TICK");
    EXPECT_STREQ(rc::flight_signal_name(rc::SIG_ARM), "ARM");
    EXPECT_STREQ(rc::flight_signal_name(rc::SIG_ABORT), "ABORT");
    EXPECT_STREQ(rc::flight_signal_name(rc::SIG_RESET), "RESET");
    EXPECT_STREQ(rc::flight_signal_name(0), "?");   // Invalid
}

// ============================================================================
// Happy Path: IDLE → ARMED → BOOST → COAST → DESCENT → LANDED
// ============================================================================

TEST_F(FlightDirectorTest, HappyPathFullSequence) {
    set_time(1000);

    // IDLE → ARMED
    dispatch(rc::SIG_ARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kArmed);
    EXPECT_EQ(fd_.state.markers.armed_ms, 1000u);

    // ARMED → BOOST
    set_time(2000);
    dispatch(rc::SIG_LAUNCH);
    EXPECT_EQ(phase(), rc::FlightPhase::kBoost);
    EXPECT_EQ(fd_.state.markers.launch_ms, 2000u);

    // BOOST → COAST
    set_time(5000);
    dispatch(rc::SIG_BURNOUT);
    EXPECT_EQ(phase(), rc::FlightPhase::kCoast);
    EXPECT_EQ(fd_.state.markers.burnout_ms, 5000u);

    // COAST → DROGUE_DESCENT (via apogee)
    set_time(15000);
    dispatch(rc::SIG_APOGEE);
    EXPECT_EQ(phase(), rc::FlightPhase::kDrogueDescent);
    EXPECT_EQ(fd_.state.markers.apogee_ms, 15000u);
    EXPECT_EQ(fd_.state.markers.drogue_deploy_ms, 15000u);

    // DROGUE_DESCENT → MAIN_DESCENT
    set_time(25000);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);
    EXPECT_EQ(fd_.state.markers.main_deploy_ms, 25000u);

    // MAIN_DESCENT → LANDED
    set_time(60000);
    dispatch(rc::SIG_LANDING);
    EXPECT_EQ(phase(), rc::FlightPhase::kLanded);
    EXPECT_EQ(fd_.state.markers.landing_ms, 60000u);

    // Total transitions: initial→IDLE + 6 phase changes = 7
    EXPECT_EQ(fd_.state.transition_count, 7u);
}

// ============================================================================
// Abort from Each Phase (Council Amendment #1)
// ============================================================================

TEST_F(FlightDirectorTest, AbortFromArmed) {
    dispatch(rc::SIG_ARM);
    set_time(100);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);
    EXPECT_EQ(fd_.state.previous_phase, rc::FlightPhase::kArmed);
    EXPECT_EQ(fd_.state.markers.abort_ms, 100u);
}

TEST_F(FlightDirectorTest, AbortFromBoost) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    set_time(200);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);
    EXPECT_EQ(fd_.state.previous_phase, rc::FlightPhase::kBoost);
    // Should fire drogue pyro (logged as intent)
}

TEST_F(FlightDirectorTest, AbortFromCoast) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    set_time(300);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);
    EXPECT_EQ(fd_.state.previous_phase, rc::FlightPhase::kCoast);
    // Should fire drogue pyro (logged as intent)
}

TEST_F(FlightDirectorTest, AbortFromDescentIgnored) {
    // ABORT from DESCENT should be ignored — chutes deployed
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    EXPECT_EQ(phase(), rc::FlightPhase::kDrogueDescent);

    dispatch(rc::SIG_ABORT);
    // Should stay in DROGUE_DESCENT — ABORT handled at descent superstate
    EXPECT_EQ(phase(), rc::FlightPhase::kDrogueDescent);
}

TEST_F(FlightDirectorTest, AbortFromMainDescentIgnored) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);

    dispatch(rc::SIG_ABORT);
    // Should stay in MAIN_DESCENT
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);
}

TEST_F(FlightDirectorTest, AbortFromIdleIgnored) {
    dispatch(rc::SIG_ABORT);
    // ABORT from IDLE: not handled by idle state, bubbles to top, no transition
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

// ============================================================================
// Reset Paths
// ============================================================================

TEST_F(FlightDirectorTest, ResetFromLanded) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    dispatch(rc::SIG_LANDING);
    EXPECT_EQ(phase(), rc::FlightPhase::kLanded);

    dispatch(rc::SIG_RESET);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

TEST_F(FlightDirectorTest, ResetFromAbort) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    dispatch(rc::SIG_RESET);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

// ============================================================================
// RESET-to-IDLE subsystem reset contract (council 2026-05-20).
// On every non-startup entry to IDLE, the FD must invoke fd_effect_reset_subsystems
// so ESKF/Mahony can be force-reinit'd before the operator's next ARM.
// Without this, ESKF stays UNHEALTHY across RESET and Go/No-Go blocks ARM.
// ============================================================================

TEST_F(FlightDirectorTest, StartupEntryDoesNotInvokeResetSubsystems) {
    // Fresh-boot transition_count == 1; reset effect must NOT fire.
    rc::fd_effect_host_reset();
    rc::flight_director_ctor(&fd_, &rc::kDefaultRocketProfile);
    rc::flight_director_init(&fd_);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 0);
}

TEST_F(FlightDirectorTest, ResetFromAbortInvokesResetSubsystems) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 0)
        << "no subsystem reset during in-flight transitions";

    dispatch(rc::SIG_RESET);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 1)
        << "RESET-to-IDLE must trigger subsystem reset";
}

TEST_F(FlightDirectorTest, ResetFromLandedInvokesResetSubsystems) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    dispatch(rc::SIG_LANDING);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 0);

    dispatch(rc::SIG_RESET);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 1)
        << "RESET-from-LANDED must trigger subsystem reset";
}

TEST_F(FlightDirectorTest, DisarmFromArmedInvokesResetSubsystems) {
    // DISARM is the "operator changes their mind on pad" path. ESKF should
    // get a fresh re-init opportunity so a subsequent re-ARM works.
    dispatch(rc::SIG_ARM);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 0);

    dispatch(rc::SIG_DISARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 1)
        << "DISARM-to-IDLE must trigger subsystem reset";
}

TEST_F(FlightDirectorTest, ArmedTimeoutInvokesResetSubsystems) {
    // The auto-DISARM path (Amendment #5) also lands in state_idle.
    set_time(0);
    dispatch(rc::SIG_ARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kArmed);

    uint32_t timeout = rc::kDefaultRocketProfile.armed_timeout_ms + 1U;
    set_time(timeout);
    tick(timeout);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 1)
        << "armed timeout auto-DISARM must trigger subsystem reset";
}

TEST_F(FlightDirectorTest, PadAbortAutoIdleInvokesResetSubsystems) {
    // The pad-abort auto-IDLE timeout path (state_abort SIG_TICK with
    // launch_ms == 0) lands in state_idle. This is the silent-failure
    // case the council flagged: without the subsystem reset, ESKF stays
    // UNHEALTHY across this transition, blocking re-ARM with no operator
    // input that triggered it.
    set_time(0);
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 0);

    uint32_t timeout = rc::kDefaultRocketProfile.abort_timeout_ms + 1U;
    set_time(timeout);
    tick(timeout);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_EQ(rc::fd_effect_host_reset_calls(), 1)
        << "pad-abort auto-IDLE must trigger subsystem reset";
}

TEST_F(FlightDirectorTest, NoDirectAbortToArmed) {
    // From ABORT, ARM should NOT work — RESET first
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    dispatch(rc::SIG_ARM);
    // ABORT doesn't handle SIG_ARM → bubbles to top → no transition
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    // Must RESET first
    dispatch(rc::SIG_RESET);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);

    dispatch(rc::SIG_ARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kArmed);
}

// ============================================================================
// Disarm from Armed
// ============================================================================

TEST_F(FlightDirectorTest, DisarmFromArmed) {
    dispatch(rc::SIG_ARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kArmed);

    dispatch(rc::SIG_DISARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

// ============================================================================
// Timeout Tests
// ============================================================================

TEST_F(FlightDirectorTest, ArmedTimeoutAutoDisarm) {
    // Armed timeout = 5 minutes (300,000 ms)
    set_time(1000);
    dispatch(rc::SIG_ARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kArmed);

    // Tick at 200,000 ms — should NOT auto-disarm yet
    tick(201000);
    EXPECT_EQ(phase(), rc::FlightPhase::kArmed);

    // Tick at 301,000 ms — should auto-disarm (300,000 ms elapsed)
    tick(301000);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

TEST_F(FlightDirectorTest, PadAbortTimeoutReturnsToIdle) {
    // Pad abort (from ARMED, never launched): timeout → IDLE, not LANDED.
    // A vehicle that never left the pad is not "landed."
    dispatch(rc::SIG_ARM);
    set_time(1000);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    // Tick at 200,000 ms — should NOT exit yet
    tick(201000);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    // Tick at 301,000 ms — pad abort timeout → IDLE
    tick(301000);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

TEST_F(FlightDirectorTest, InFlightAbortStaysAbortWithBeacon) {
    // In-flight abort (from BOOST): stays in ABORT, activates beacon.
    // ABORT is a sink state — no transition to LANDED.
    dispatch(rc::SIG_ARM);
    set_time(1000);  // Non-zero so BOOST entry records launch_ms != 0
    dispatch(rc::SIG_LAUNCH);
    EXPECT_EQ(phase(), rc::FlightPhase::kBoost);
    EXPECT_NE(fd_.state.markers.launch_ms, 0u);

    set_time(2000);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    // Tick at 200,000 ms — still ABORT
    tick(202000);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    // Tick past abort timeout — beacon activates but stays in ABORT
    tick(302000);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);

    // Only SIG_RESET exits to IDLE
    dispatch(rc::SIG_RESET);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

TEST_F(FlightDirectorTest, CoastTimeoutForcedApogee) {
    // Coast timeout = 15 seconds (15,000 ms)
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    set_time(5000);
    dispatch(rc::SIG_BURNOUT);
    EXPECT_EQ(phase(), rc::FlightPhase::kCoast);

    // Tick at 15,000 ms — should NOT trigger yet (10s elapsed)
    tick(15000);
    EXPECT_EQ(phase(), rc::FlightPhase::kCoast);

    // Tick at 20,000 ms — should force apogee (15s elapsed since coast entry at 5000)
    tick(20000);
    EXPECT_EQ(phase(), rc::FlightPhase::kDrogueDescent);
}

// ============================================================================
// Invalid Signals — No Crash
// ============================================================================

TEST_F(FlightDirectorTest, LaunchFromIdleIgnored) {
    dispatch(rc::SIG_LAUNCH);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

TEST_F(FlightDirectorTest, BurnoutFromArmedIgnored) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_BURNOUT);
    EXPECT_EQ(phase(), rc::FlightPhase::kArmed);
}

TEST_F(FlightDirectorTest, DisarmFromBoostIgnored) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_DISARM);
    EXPECT_EQ(phase(), rc::FlightPhase::kBoost);
}

// ============================================================================
// Descent Superstate Hierarchy
// ============================================================================

TEST_F(FlightDirectorTest, DescentInitialSubstateIsDrogue) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    // APOGEE → DESCENT → initial sub-state is DROGUE_DESCENT
    EXPECT_EQ(phase(), rc::FlightPhase::kDrogueDescent);
}

TEST_F(FlightDirectorTest, LandingFromDrogueSkipsMain) {
    // Direct LANDING from drogue (very low flight — skip main)
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_LANDING);
    EXPECT_EQ(phase(), rc::FlightPhase::kLanded);
}

// ============================================================================
// MissionProfile Properties
// ============================================================================

TEST_F(FlightDirectorTest, DefaultProfileValues) {
    EXPECT_EQ(rc::kDefaultRocketProfile.id, rc::ProfileId::kRocket);
    EXPECT_STREQ(rc::kDefaultRocketProfile.name, "Rocket");
    EXPECT_EQ(rc::kDefaultRocketProfile.armed_timeout_ms, 300000u);
    EXPECT_EQ(rc::kDefaultRocketProfile.abort_timeout_ms, 300000u);
    EXPECT_EQ(rc::kDefaultRocketProfile.coast_timeout_ms, 15000u);
    EXPECT_FALSE(rc::kDefaultRocketProfile.abort_fires_drogue_from_boost);
    EXPECT_FALSE(rc::kDefaultRocketProfile.abort_fires_drogue_from_coast);
    EXPECT_TRUE(rc::kDefaultRocketProfile.has_pyro);
}

TEST_F(FlightDirectorTest, ProfileStructNoPointers) {
    // MissionProfile must be serialization-ready (no pointers)
    // sizeof check: struct is compact, no vtable
    // IVP-83: PhaseQRTable adds ~257 bytes (8 phases × 32 bytes + ramp_steps)
    // IVP-120: +12 bytes (baro_landing_rate_threshold_mps, baro_landing_sustain_ms, descent_max_duration_ms)
    // Pad clock plus the opening-shock profile fields: struct is 408 bytes.
    // Step 3c: +4 bytes for los_timeout_s (struct is 420 bytes).
    // Easy Fix 4: +4 bytes for OptionalParam<uint32_t> descent_max_duration_ms.
    // Logging Rework Phase 2: +16 bytes for log_post_landing_stop_ms,
    // log_pretrigger_ms, log_diagnostics_en, log_full_policy.
    EXPECT_LE(sizeof(rc::MissionProfile), 444u);
}

// ============================================================================
// Previous Phase Tracking
// ============================================================================

TEST_F(FlightDirectorTest, PreviousPhaseTracked) {
    EXPECT_EQ(fd_.state.previous_phase, rc::FlightPhase::kIdle);

    dispatch(rc::SIG_ARM);
    EXPECT_EQ(fd_.state.previous_phase, rc::FlightPhase::kIdle);

    dispatch(rc::SIG_LAUNCH);
    EXPECT_EQ(fd_.state.previous_phase, rc::FlightPhase::kArmed);

    dispatch(rc::SIG_BURNOUT);
    EXPECT_EQ(fd_.state.previous_phase, rc::FlightPhase::kBoost);
}

// ============================================================================
// IVP-121: MAIN_DESCENT Multi-Channel Landing Detection
// ============================================================================

// Helper: build a FusedState with all-healthy primary and high velocity
// (prevents kStationary guard from firing before our test completes)
static rc::FusedState make_descent_fused() {
    rc::FusedState f{};
    f.q_w = 1.0f;
    f.vel_d = -5.0f;        // Descending fast — kStationary won't fire
    f.health_primary = 0xFF; // All subsystems healthy
    f.baro_alt_rate_mps = 3.0f;  // Moving — kBaroStationary won't fire
    return f;
}

TEST_F(FlightDirectorTest, MainDescentBaroStationaryFiresLanding) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);

    // The baro-stationary guard (IVP-120) is registered as unmanaged and
    // fires SIG_LANDING on its own via guard_evaluator_tick(). We simulate
    // this by setting baro_alt_rate_mps below threshold and ticking enough
    // times for the sustain window to fill.
    rc::FusedState f = make_descent_fused();
    f.baro_alt_rate_mps = 0.0f;  // Stationary baro
    f.vel_d = -5.0f;             // ESKF still moving (only baro is quiet)

    set_time(10000);
    for (int i = 0; i < 600; ++i) {
        set_time(10000 + i * 10);
        rc::flight_director_evaluate_guards(&fd_, f, 0.0f, 9.8f);
        if (phase() == rc::FlightPhase::kLanded) break;
    }
    EXPECT_EQ(phase(), rc::FlightPhase::kLanded);
}

TEST_F(FlightDirectorTest, MainDescentEskfFaultAloneStaysInDescent) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);

    // ESKF fault but baro still moving — conjunction requires BOTH
    rc::FusedState f = make_descent_fused();
    f.health_primary = rc::health_set_subsystem(
        0xFF, rc::kHealthShiftEskf, rc::kHealthFault);
    f.baro_alt_rate_mps = 3.0f;  // Baro says we're moving
    f.vel_d = -5.0f;

    set_time(10000);
    for (int i = 0; i < 200; ++i) {
        set_time(10000 + i * 10);
        rc::flight_director_evaluate_guards(&fd_, f, 0.0f, 9.8f);
    }
    // Should NOT have transitioned — conjunction not met
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);
}

TEST_F(FlightDirectorTest, MainDescentEskfFaultPlusBaroStationaryFiresLanding) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);

    // ESKF fault AND baro stationary — conjunction met
    rc::FusedState f = make_descent_fused();
    f.health_primary = rc::health_set_subsystem(
        0xFF, rc::kHealthShiftEskf, rc::kHealthFault);
    f.baro_alt_rate_mps = 0.0f;  // Baro says stationary
    f.vel_d = -5.0f;             // ESKF velocity irrelevant (ESKF is fault)

    set_time(10000);
    for (int i = 0; i < 600; ++i) {
        set_time(10000 + i * 10);
        rc::flight_director_evaluate_guards(&fd_, f, 0.0f, 9.8f);
        if (phase() == rc::FlightPhase::kLanded) break;
    }
    EXPECT_EQ(phase(), rc::FlightPhase::kLanded);
}

TEST_F(FlightDirectorTest, MainDescentBackstopFiresLanding) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);

    // All sensors moving — no guard fires. Only backstop should trigger.
    rc::FusedState f = make_descent_fused();
    f.baro_alt_rate_mps = 3.0f;  // Moving
    f.vel_d = -5.0f;             // Moving

    // Advance time past descent_max_duration_ms (900,000 ms in rocket profile)
    // Set phase_entry_ms via the time we entered MAIN_DESCENT (which was
    // whenever dispatch(SIG_MAIN_DEPLOY) ran).
    uint32_t entry = fd_.state.phase_entry_ms;
    uint32_t past_backstop = entry + 900001;
    set_time(past_backstop);
    rc::flight_director_evaluate_guards(&fd_, f, 0.0f, 9.8f);
    EXPECT_EQ(phase(), rc::FlightPhase::kLanded);
}

TEST_F(FlightDirectorTest, MainDescentBackstopDoesNotFireBeforeTimeout) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);

    // All sensors moving. Time is before backstop.
    rc::FusedState f = make_descent_fused();
    f.baro_alt_rate_mps = 3.0f;
    f.vel_d = -5.0f;

    uint32_t entry = fd_.state.phase_entry_ms;
    uint32_t before_backstop = entry + 899999;
    set_time(before_backstop);
    rc::flight_director_evaluate_guards(&fd_, f, 0.0f, 9.8f);
    EXPECT_EQ(phase(), rc::FlightPhase::kMainDescent);
}

TEST_F(FlightDirectorTest, MainDescentBackstopDisabledDoesNotFireEvenWithZeroValue) {
    rc::MissionProfile profile = rc::kDefaultRocketProfile;
    profile.descent_max_duration_ms = {.enabled = false, .value = 0u};
    rc::FlightDirector fd{};
    rc::fd_effect_host_reset();
    rc::flight_director_ctor(&fd, &profile);
    rc::flight_director_init(&fd);

    rc::flight_director_dispatch_signal(&fd, rc::SIG_ARM);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_LAUNCH);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_BURNOUT);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_APOGEE);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(rc::flight_director_phase(&fd), rc::FlightPhase::kMainDescent);

    rc::FusedState f = make_descent_fused();
    f.baro_alt_rate_mps = 3.0f;
    f.vel_d = -5.0f;

    uint32_t entry = fd.state.phase_entry_ms;
    fd.tick_ms = entry + 1000000u;
    rc::flight_director_evaluate_guards(&fd, f, 0.0f, 9.8f);
    EXPECT_EQ(rc::flight_director_phase(&fd), rc::FlightPhase::kMainDescent);
}

TEST(FlightDirectorPyroHardware, NoHardwareDoesNotFireOnApogeeOrMain) {
    rc::FlightDirector fd{};
    rc::fd_effect_host_reset();
    rc::flight_director_ctor(&fd, &rc::kDefaultRocketProfile, false);
    rc::flight_director_init(&fd);

    rc::flight_director_dispatch_signal(&fd, rc::SIG_ARM);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_LAUNCH);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_BURNOUT);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_APOGEE);
    EXPECT_EQ(rc::flight_director_phase(&fd), rc::FlightPhase::kDrogueDescent);
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 0);

    rc::flight_director_dispatch_signal(&fd, rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(rc::flight_director_phase(&fd), rc::FlightPhase::kMainDescent);
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 0);
}

TEST(FlightDirectorPyroHardware, DefaultCtorStillFiresOnApogee) {
    rc::FlightDirector fd{};
    rc::fd_effect_host_reset();
    rc::flight_director_ctor(&fd, &rc::kDefaultRocketProfile);
    rc::flight_director_init(&fd);

    rc::flight_director_dispatch_signal(&fd, rc::SIG_ARM);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_LAUNCH);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_BURNOUT);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_APOGEE);
    EXPECT_EQ(rc::flight_director_phase(&fd), rc::FlightPhase::kDrogueDescent);
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 1);
}

TEST(FlightDirectorPyroHardware, NoHardwareDoesNotFireOnCoastTimeout) {
    rc::FlightDirector fd{};
    rc::fd_effect_host_reset();
    rc::flight_director_ctor(&fd, &rc::kDefaultRocketProfile, false);
    rc::flight_director_init(&fd);

    rc::flight_director_dispatch_signal(&fd, rc::SIG_ARM);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_LAUNCH);
    rc::flight_director_test_set_time(&fd, 5000);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_BURNOUT);
    // 15 s after coast entry: timeout-forced apogee.
    rc::flight_director_dispatch_tick(&fd, 20000);
    EXPECT_EQ(rc::flight_director_phase(&fd), rc::FlightPhase::kDrogueDescent);
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 0);
}

// Abort-from-boost drogue is off in the default profile; turn it on in a
// copy so both the profile flag and the board flag are exercised.
static void abort_from_boost(bool pyro_hardware) {
    rc::MissionProfile profile = rc::kDefaultRocketProfile;
    profile.abort_fires_drogue_from_boost = true;
    rc::FlightDirector fd{};
    rc::fd_effect_host_reset();
    rc::flight_director_ctor(&fd, &profile, pyro_hardware);
    rc::flight_director_init(&fd);

    rc::flight_director_dispatch_signal(&fd, rc::SIG_ARM);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_LAUNCH);
    rc::flight_director_dispatch_signal(&fd, rc::SIG_ABORT);
    EXPECT_EQ(rc::flight_director_phase(&fd), rc::FlightPhase::kAbort);
}

TEST(FlightDirectorPyroHardware, NoHardwareDoesNotFireOnAbortFromBoost) {
    abort_from_boost(false);
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 0);
}

TEST(FlightDirectorPyroHardware, HardwareFiresOnAbortFromBoostWhenProfileSaysSo) {
    abort_from_boost(true);
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 1);
}

// ============================================================================
// Flight-in-progress sentinel (crash_record.h) across IDLE entries
//
// Set on ARMED, cleared on LANDED, and cleared on any later IDLE entry
// unless this arming launched. flight_in_progress_was_set() consumes it,
// as anomalous_boot_init() does on the next boot.
// ============================================================================

class FlightSentinelTest : public FlightDirectorTest {
protected:
    void SetUp() override {
        rc::flight_in_progress_clear();
        FlightDirectorTest::SetUp();
    }

    // What the next boot would read (consumes the sentinel).
    static bool next_boot_sees_flight() {
        return rc::flight_in_progress_was_set();
    }

    void fly_to_landed(uint32_t start_ms) {
        set_time(start_ms);
        dispatch(rc::SIG_ARM);
        set_time(start_ms + 1000U);
        dispatch(rc::SIG_LAUNCH);
        dispatch(rc::SIG_BURNOUT);
        dispatch(rc::SIG_APOGEE);
        dispatch(rc::SIG_MAIN_DEPLOY);
        dispatch(rc::SIG_LANDING);
        ASSERT_EQ(phase(), rc::FlightPhase::kLanded);
    }
};

TEST_F(FlightSentinelTest, ArmSetsSentinel) {
    set_time(1000);
    dispatch(rc::SIG_ARM);
    EXPECT_TRUE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, DisarmClearsSentinel) {
    set_time(1000);
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_DISARM);
    ASSERT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_FALSE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, ArmedTimeoutClearsSentinel) {
    set_time(1000);
    dispatch(rc::SIG_ARM);
    tick(1000U + rc::kDefaultRocketProfile.armed_timeout_ms);
    ASSERT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_FALSE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, PadAbortTimeoutClearsSentinel) {
    set_time(1000);
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_ABORT);
    tick(1000U + rc::kDefaultRocketProfile.abort_timeout_ms);
    ASSERT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_FALSE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, PadAbortResetClearsSentinel) {
    set_time(1000);
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_ABORT);
    dispatch(rc::SIG_RESET);
    ASSERT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_FALSE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, InFlightAbortResetKeepsSentinel) {
    // The vehicle may still be in the air; ABORT never reaches LANDED.
    set_time(1000);
    dispatch(rc::SIG_ARM);
    set_time(2000);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_ABORT);
    dispatch(rc::SIG_RESET);
    ASSERT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_TRUE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, LandedClearsAndResetKeepsClear) {
    fly_to_landed(1000U);
    dispatch(rc::SIG_RESET);
    ASSERT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_FALSE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, DisarmAfterEarlierFlightClearsSentinel) {
    // A launch from the earlier flight must not count for this arming.
    fly_to_landed(1000U);
    dispatch(rc::SIG_RESET);
    set_time(100000);
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_DISARM);
    ASSERT_EQ(phase(), rc::FlightPhase::kIdle);
    EXPECT_FALSE(next_boot_sees_flight());
}

TEST_F(FlightSentinelTest, StartupIdleEntryLeavesSentinel) {
    // FD init must not consume or clear what the previous boot left;
    // anomalous_boot_init() owns that read.
    rc::flight_in_progress_set();
    rc::FlightDirector fresh;
    rc::flight_director_ctor(&fresh, &rc::kDefaultRocketProfile);
    rc::flight_director_init(&fresh);
    EXPECT_TRUE(next_boot_sees_flight());
}

// ============================================================================
// Markers describe one arming
// ============================================================================

TEST_F(FlightDirectorTest, MarkersClearedOnRearm) {
    set_time(1000);
    dispatch(rc::SIG_ARM);
    set_time(2000);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_ABORT);
    dispatch(rc::SIG_RESET);
    ASSERT_NE(fd_.state.markers.launch_ms, 0u);

    set_time(50000);
    dispatch(rc::SIG_ARM);
    EXPECT_EQ(fd_.state.markers.armed_ms, 50000u);
    EXPECT_EQ(fd_.state.markers.launch_ms, 0u);
    EXPECT_EQ(fd_.state.markers.abort_ms, 0u);
    EXPECT_EQ(fd_.state.markers.landing_ms, 0u);
}

TEST_F(FlightDirectorTest, PadAbortAfterEarlierFlightReturnsToIdle) {
    // Before markers were cleared per arming, the earlier flight's launch_ms
    // made this pad abort look in-flight: no auto-IDLE, beacon instead.
    set_time(1000);
    dispatch(rc::SIG_ARM);
    set_time(2000);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_ABORT);
    dispatch(rc::SIG_RESET);

    set_time(50000);
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_ABORT);
    tick(50000U + rc::kDefaultRocketProfile.abort_timeout_ms);
    EXPECT_EQ(phase(), rc::FlightPhase::kIdle);
}

TEST_F(FlightDirectorTest, InFlightAbortBeaconOnSecondFlight) {
    // landing_ms is the in-flight abort beacon one-shot; a stale value from
    // an earlier abort must not suppress it.
    set_time(1000);
    dispatch(rc::SIG_ARM);
    set_time(2000);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_ABORT);
    tick(2000U + rc::kDefaultRocketProfile.abort_timeout_ms);
    ASSERT_NE(fd_.state.markers.landing_ms, 0u);
    dispatch(rc::SIG_RESET);

    set_time(400000);
    dispatch(rc::SIG_ARM);
    set_time(401000);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(fd_.state.markers.landing_ms, 0u);
    tick(401000U + rc::kDefaultRocketProfile.abort_timeout_ms);
    EXPECT_EQ(phase(), rc::FlightPhase::kAbort);
    EXPECT_EQ(fd_.state.markers.landing_ms,
              401000U + rc::kDefaultRocketProfile.abort_timeout_ms);
}
