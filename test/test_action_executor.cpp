// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// IVP-72: Action Executor Host Tests
//
// Tests the action executor system:
//   - ActionType dispatch (SET_LED, MARK_EVENT, REPORT_STATE, SET_BEACON)
//   - Action list execution order
//   - Marker timestamp setting via MARK_EVENT
//   - LED callback invocation
//   - Empty list handling
//   - Flight actions constexpr arrays (passive Estes: zero live pyro actions)
//   - Full flight sequence with actions + LED via FlightDirector
//============================================================================

#include <gtest/gtest.h>
#include "action_executor.h"
#include "flight_actions.h"
#include "flight_director.h"

namespace rc {
extern void flight_director_test_set_time(FlightDirector* me, uint32_t ms);
}

static void reset_stubs() {
    rc::fd_effect_host_reset();
}

// ============================================================================
// Test Fixture
// ============================================================================
class ActionExecutorTest : public ::testing::Test {
protected:
    rc::FlightMarkers markers_;
    rc::ActionContext ctx_;

    void SetUp() override {
        reset_stubs();
        markers_ = {};
        markers_.clear();
        ctx_ = {};
        ctx_.markers = &markers_;
        ctx_.now_ms = 1000;
        ctx_.from_phase = rc::FlightPhase::kIdle;
        ctx_.to_phase = rc::FlightPhase::kArmed;
    }
};

// ============================================================================
// Single Action Tests
// ============================================================================

TEST_F(ActionExecutorTest, SetLedCallsCallback) {
    rc::ActionEntry action{rc::ActionType::kSetLed, rc::kLedPhaseArmed};
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseArmed);
    EXPECT_EQ(rc::fd_effect_host_led_calls(), 1);
}

TEST_F(ActionExecutorTest, MarkEventSetsArmedTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kArmed)};
    ctx_.now_ms = 5000;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.armed_ms, 5000u);
}

TEST_F(ActionExecutorTest, MarkEventSetsLaunchTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kLaunch)};
    ctx_.now_ms = 6000;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.launch_ms, 6000u);
}

TEST_F(ActionExecutorTest, MarkEventSetsBurnoutTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kBurnout)};
    ctx_.now_ms = 7000;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.burnout_ms, 7000u);
}

TEST_F(ActionExecutorTest, MarkEventSetsApogeeTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kApogee)};
    ctx_.now_ms = 8000;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.apogee_ms, 8000u);
}

TEST_F(ActionExecutorTest, MarkEventSetsDrogueDeployTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kDrogueDeploy)};
    ctx_.now_ms = 8500;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.drogue_deploy_ms, 8500u);
}

TEST_F(ActionExecutorTest, MarkEventSetsMainDeployTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kMainDeploy)};
    ctx_.now_ms = 9000;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.main_deploy_ms, 9000u);
}

TEST_F(ActionExecutorTest, MarkEventSetsLandingTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kLanding)};
    ctx_.now_ms = 10000;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.landing_ms, 10000u);
}

TEST_F(ActionExecutorTest, MarkEventSetsAbortTimestamp) {
    rc::ActionEntry action{rc::ActionType::kMarkEvent,
                            static_cast<uint8_t>(rc::MarkerId::kAbort)};
    ctx_.now_ms = 11000;
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(markers_.abort_ms, 11000u);
}

TEST_F(ActionExecutorTest, SetBeaconCallsLedCallback) {
    rc::ActionEntry action{rc::ActionType::kSetBeacon, rc::kLedPhaseBeacon};
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseBeacon);
    EXPECT_EQ(rc::fd_effect_host_led_calls(), 1);
}

TEST_F(ActionExecutorTest, ReportStateNoSideEffects) {
    rc::ActionEntry action{rc::ActionType::kReportState, 0};
    rc::action_execute(action, &ctx_);
    EXPECT_EQ(rc::fd_effect_host_led_calls(), 0);
}

// ============================================================================
// Action List Tests
// ============================================================================

TEST_F(ActionExecutorTest, ExecuteListRunsAllActions) {
    rc::ActionEntry actions[] = {
        {rc::ActionType::kSetLed, rc::kLedPhaseBoost},
        {rc::ActionType::kMarkEvent, static_cast<uint8_t>(rc::MarkerId::kLaunch)},
    };
    ctx_.now_ms = 3000;
    rc::action_execute_list(actions, 2, &ctx_);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseBoost);
    EXPECT_EQ(rc::fd_effect_host_led_calls(), 1);
    EXPECT_EQ(markers_.launch_ms, 3000u);
}

TEST_F(ActionExecutorTest, EmptyListNoCrash) {
    rc::action_execute_list(nullptr, 0, &ctx_);
    EXPECT_EQ(rc::fd_effect_host_led_calls(), 0);
}

// ============================================================================
// Flight Actions — constexpr array content tests
// ============================================================================

TEST_F(ActionExecutorTest, IdleEntryHasSetLed) {
    ASSERT_GE(rc::action_count(rc::kIdleEntry), 1u);
    EXPECT_EQ(rc::kIdleEntry[0].type, rc::ActionType::kSetLed);
    EXPECT_EQ(rc::kIdleEntry[0].param, rc::kLedPhaseIdle);
}

TEST_F(ActionExecutorTest, ArmedEntryHasLedAndMarker) {
    ASSERT_EQ(rc::action_count(rc::kArmedEntry), 2u);
    EXPECT_EQ(rc::kArmedEntry[0].type, rc::ActionType::kSetLed);
    EXPECT_EQ(rc::kArmedEntry[0].param, rc::kLedPhaseArmed);
    EXPECT_EQ(rc::kArmedEntry[1].type, rc::ActionType::kMarkEvent);
    EXPECT_EQ(rc::kArmedEntry[1].param,
              static_cast<uint8_t>(rc::MarkerId::kArmed));
}

TEST_F(ActionExecutorTest, DrogueDescentEntryHasThreeActions) {
    ASSERT_EQ(rc::action_count(rc::kDrogueDescentEntry), 3u);
    EXPECT_EQ(rc::kDrogueDescentEntry[0].type, rc::ActionType::kSetLed);
    EXPECT_EQ(rc::kDrogueDescentEntry[1].type, rc::ActionType::kMarkEvent);
    EXPECT_EQ(rc::kDrogueDescentEntry[1].param,
              static_cast<uint8_t>(rc::MarkerId::kApogee));
    EXPECT_EQ(rc::kDrogueDescentEntry[2].type, rc::ActionType::kMarkEvent);
    EXPECT_EQ(rc::kDrogueDescentEntry[2].param,
              static_cast<uint8_t>(rc::MarkerId::kDrogueDeploy));
}

TEST_F(ActionExecutorTest, LandedEntryHasBeacon) {
    bool found_beacon = false;
    for (uint32_t i = 0; i < rc::action_count(rc::kLandedEntry); ++i) {
        if (rc::kLandedEntry[i].type == rc::ActionType::kSetBeacon) {
            found_beacon = true;
        }
    }
    EXPECT_TRUE(found_beacon);
}

// ============================================================================
// FlightDirector Integration — actions fire during phase transitions
// ============================================================================

class ActionIntegrationTest : public ::testing::Test {
protected:
    rc::FlightDirector fd_;

    void SetUp() override {
        reset_stubs();
        rc::flight_director_ctor(&fd_, &rc::kDefaultRocketProfile);
        rc::flight_director_init(&fd_);
    }

    void dispatch(uint16_t sig) {
        rc::flight_director_dispatch_signal(&fd_, sig);
    }

    void tick(uint32_t ms) {
        rc::flight_director_dispatch_tick(&fd_, ms);
    }
};

TEST_F(ActionIntegrationTest, ArmSetsLedToArmed) {
    reset_stubs();
    dispatch(rc::SIG_ARM);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseArmed);
}

TEST_F(ActionIntegrationTest, HappyPathUpdatesDrogueAndMainLeds) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);

    reset_stubs();
    dispatch(rc::SIG_APOGEE);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseDrogueDescent);

    reset_stubs();
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseMainDescent);
}

TEST_F(ActionIntegrationTest, AbortFromBoostSetsAbortLed) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);

    reset_stubs();
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseAbort);
}

TEST_F(ActionIntegrationTest, AbortFromCoastSetsAbortLed) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);

    reset_stubs();
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseAbort);
}

TEST_F(ActionIntegrationTest, AbortFromArmedSetsAbortLed) {
    dispatch(rc::SIG_ARM);

    reset_stubs();
    dispatch(rc::SIG_ABORT);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseAbort);
}

TEST_F(ActionIntegrationTest, LandedSetsBeaconLed) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);
    dispatch(rc::SIG_APOGEE);
    dispatch(rc::SIG_MAIN_DEPLOY);

    reset_stubs();
    dispatch(rc::SIG_LANDING);
    // Landed entry sets both kLedPhaseLanded and kLedPhaseBeacon
    // Last LED value should be the beacon (SET_BEACON comes after SET_LED)
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseBeacon);
    EXPECT_EQ(fd_.state.markers.landing_ms, fd_.tick_ms);
}

TEST_F(ActionIntegrationTest, CoastTimeoutTransitionsToDrogueDescent) {
    dispatch(rc::SIG_ARM);
    dispatch(rc::SIG_LAUNCH);
    dispatch(rc::SIG_BURNOUT);

    // Now in COAST — advance past coast timeout
    reset_stubs();
    uint32_t timeout = rc::kDefaultRocketProfile.coast_timeout_ms;
    tick(fd_.state.phase_entry_ms + timeout + 1);
    EXPECT_EQ(rc::flight_director_phase(&fd_), rc::FlightPhase::kDrogueDescent);
    EXPECT_EQ(rc::fd_effect_host_last_led(), rc::kLedPhaseDrogueDescent);
}

TEST_F(ActionIntegrationTest, MarkersSetByEntryActions) {
    // Set non-zero time so markers are distinguishable from cleared state
    tick(1000);

    dispatch(rc::SIG_ARM);
    EXPECT_EQ(fd_.state.markers.armed_ms, 1000u);

    tick(2000);
    dispatch(rc::SIG_LAUNCH);
    EXPECT_EQ(fd_.state.markers.launch_ms, 2000u);

    tick(3000);
    dispatch(rc::SIG_BURNOUT);
    EXPECT_EQ(fd_.state.markers.burnout_ms, 3000u);

    tick(4000);
    dispatch(rc::SIG_APOGEE);
    EXPECT_EQ(fd_.state.markers.apogee_ms, 4000u);
    EXPECT_EQ(fd_.state.markers.drogue_deploy_ms, 4000u);

    tick(5000);
    dispatch(rc::SIG_MAIN_DEPLOY);
    EXPECT_EQ(fd_.state.markers.main_deploy_ms, 5000u);

    tick(6000);
    dispatch(rc::SIG_LANDING);
    EXPECT_EQ(fd_.state.markers.landing_ms, 6000u);
}
