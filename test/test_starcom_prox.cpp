// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Host test of the hand-written hooks of the generated Prox machine (src/starcom_adapt/prox) and of the seeded
// dispatch (prox_run.c). The generated machine itself is covered by test/stars_prox/test_prox_table.c (79,488 cases
// from the book oracle, with test-double hooks). Here the REAL hooks run on a real MacSession.
//
// Part 1 compares the seeded run of the real hooks with the oracle's table (cases.inc, made from book_tables.md and
// project_rulings.md by tools/stars_prox/harness/gen_harness.py) for every leaf, every variable assignment and the
// seven events the adapter may dispatch. Part 2 pins the rows of 211.0-B-6 Table 6-11 (E62 to E69), PA1, PA2, PC1 and PC2 one by one.

#include <gtest/gtest.h>

#include <cstring>
#include <string>
#include <vector>

#include "starcom/ccsds/mac.h"
#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/prox/prox_comm.h"

extern "C" {
#include "Prox.h"
}
#include PROX_CASES_INC

namespace sc = starcom::ccsds;
namespace sa = rc::starcom_adapt;

namespace {

constexpr std::uint8_t kIdxA = 3;  // any two different catalog rows
constexpr std::uint8_t kIdxB = 4;

sc::MacSession makeSession(sc::MacState s, std::uint8_t y = 0, std::uint8_t x = 0) {
  // No COP-P endpoint here: the one set of NEED_PLCW / NEED_STATUS_REPORT variables is test-owned storage.
  static sc::CoppSysVars sys;
  sys = sc::CoppSysVars{};
  sc::MacSession m{};
  m.sys = &sys;
  m.duplex = sc::MacDuplex::half;
  m.state = s;
  m.y = y;
  m.x = x;
  sc::macSetNeedPlcw(m, false);
  return m;
}

sc::MacCommValue cvFor(std::uint8_t idx) {
  return sa::pump_comm_value_for_catalog(idx);
}

std::uint8_t idxOf(sc::MacSession const& m) {
  return sa::pump_catalog_from_pl(m.pending_cv.pl_tx);
}

bool hasEffect(sa::ProxResult const& r, const char* name) {
  for (std::uint8_t i = 0; i < r.effect_n; ++i) {
    if (std::strcmp(r.effects[i], name) == 0) {
      return true;
    }
  }
  return false;
}

}  // namespace

// ---- Part 1: seeded run of the real hooks against the book oracle --------------------------------------------------

TEST(StarcomProxTable, SeededRealHooksAgreeWithBookOracle) {
  // The 11 events that prox_run.h can dispatch, by their chart trigger names.
  struct Ev {
    ProxEvent ev;
    const char* sig;
  };
  const Ev evs[] = {
      {PROX_EV_LOCAL_COMM_CHANGE, "LOCAL_COMM_CHANGE"},
      {PROX_EV_RECEIVE_COMM_CHANGE, "RECEIVE_COMM_CHANGE"},
      {PROX_EV_NO_FRAMES_PENDING, "NO_FRAMES_PENDING"},
      {PROX_EV_WT_TIMEOUT_TAIL_IDLE, "WT_TIMEOUT_Tail_Idle_Duration"},
      {PROX_EV_VALID_FRAME, "VALID_FRAME"},
      {PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES, "COMM_CHANGE_LIFETIME_EXPIRES"},
      {PROX_EV_WT_TIMEOUT_ACQUISITION_IDLE, "WT_TIMEOUT_Acquisition_Idle_Duration"},
      {PROX_EV_CARRIER_LOCK_TRUE, "CARRIER_LOCK_TRUE"},
      {PROX_EV_TOKEN_PASS_ATTEMPTS_EXCEEDED,
       "TOKEN_PASS_ATTEMPTS_EXCEEDED_Maximum_Failed_Token_Passes"},
      {PROX_EV_CARRIER_LOSS_TIMER_EXPIRES, "CARRIER_LOSS_TIMER_EXPIRES"},
      {PROX_EV_WT_TIMEOUT_RECONNECT_WAIT, "WT_TIMEOUT_Reconnect_Wait_Duration"},
  };
  ASSERT_EQ(kNumLeaves, static_cast<int>(PROX_LEAF_COUNT));
  int run = 0;
  int bad = 0;
  for (int c = 0; c < kNumCases; ++c) {
    const Case& k = kCases[c];
    const Ev* ev = nullptr;
    for (const Ev& e : evs) {
      if (std::strcmp(kSigNames[k.sig], e.sig) == 0) {
        ev = &e;
      }
    }
    if (ev == nullptr) {
      continue;
    }
    // Leaf i of cases.inc is ProxLeaf i: both follow the generated state enum.
    const auto leaf = static_cast<ProxLeaf>(k.leaf);
    sc::MacSession m = makeSession(sa::proxStateFromLeaf(leaf));
    const int v = k.vars;
    m.x = static_cast<std::uint8_t>(v / 32);
    m.y = static_cast<std::uint8_t>((v / 8) % 4);
    sc::macSetNeedPlcw(m, ((v / 4) % 2) != 0);
    m.carrier_acquired = ((v / 2) % 2) != 0;
    m.role = (v % 2) != 0 ? sc::MacRole::caller : sc::MacRole::responder;
    const sc::MacCommValue cv = cvFor(kIdxA);
    const sa::ProxResult r = sa::proxDispatch(m, ev->ev, &cv);
    ++run;
    const Out& o = kOuts[k.out];
    const bool ok = r.routed && sa::proxStateFromLeaf(static_cast<ProxLeaf>(o.dst)) == r.state_after &&
                    m.x == o.x && m.y == o.y && sc::macNeedPlcw(m) == (o.n != 0);
    if (!ok) {
      ++bad;
      if (bad <= 5) {
        ADD_FAILURE() << kLeafNames[k.leaf] << " + " << kSigNames[k.sig] << " vars=" << v << ": want dst "
                      << kLeafNames[o.dst] << " X=" << o.x << " Y=" << o.y << " got X=" << int(m.x)
                      << " Y=" << int(m.y);
      }
    }
  }
  EXPECT_EQ(run, 18 * 11 * 192);
  EXPECT_EQ(bad, 0);
}

TEST(StarcomProxTable, NotRoutedOutsideHalfDuplexChart) {
  sc::MacSession full = makeSession(sc::MacState::s50);
  full.duplex = sc::MacDuplex::full;
  const sc::MacCommValue cv = cvFor(kIdxA);
  EXPECT_FALSE(sa::proxLocalCommChange(full, cv).routed);
  EXPECT_EQ(full.y, 0);
  sc::MacSession fd_state = makeSession(sc::MacState::s40);  // full-duplex state, not in the chart
  EXPECT_FALSE(sa::proxLocalCommChange(fd_state, cv).routed);
  EXPECT_EQ(fd_state.y, 0);
}

// ---- Part 2: the rows ----------------------------------------------------------------------------------------------

// E62: not S50 and Y == 0: the request goes into the Comm Value Buffer and Y becomes 1. Any state but S50.
TEST(StarcomProxRows, E62BuffersInEveryStateButS50) {
  const sc::MacState states[] = {sc::MacState::s1,  sc::MacState::s2,  sc::MacState::s51, sc::MacState::s52,
                                 sc::MacState::s56, sc::MacState::s58, sc::MacState::s60, sc::MacState::s61,
                                 sc::MacState::s62, sc::MacState::s80, sc::MacState::s36, sc::MacState::s55};
  for (const auto s : states) {
    SCOPED_TRACE(static_cast<int>(s));
    sc::MacSession m = makeSession(s);
    const sa::ProxResult r = sa::proxLocalCommChange(m, cvFor(kIdxA));
    ASSERT_TRUE(r.routed);
    EXPECT_FALSE(r.refused);
    EXPECT_FALSE(r.state_changed);
    EXPECT_EQ(m.y, 1);
    EXPECT_TRUE(m.pending_cv_valid);
    EXPECT_EQ(idxOf(m), kIdxA);
    EXPECT_NE(m.notify, sc::MacNotify::comm_change_apply_rx);  // buffered, not applied
  }
}

// E63 (with PC2: Y == 0): in S50 the receiver settings apply at once. Y becomes 2.
TEST(StarcomProxRows, E63AppliesAtOnceInS50) {
  sc::MacSession m = makeSession(sc::MacState::s50);
  const sa::ProxResult r = sa::proxLocalCommChange(m, cvFor(kIdxA));
  ASSERT_TRUE(r.routed);
  EXPECT_FALSE(r.refused);
  EXPECT_FALSE(r.state_changed);  // internal: no exit, no re-entry
  EXPECT_EQ(m.y, 2);
  EXPECT_TRUE(m.persistence);
  EXPECT_EQ(m.notify, sc::MacNotify::comm_change_apply_rx);
  EXPECT_TRUE(m.pending_cv_valid);
  EXPECT_EQ(idxOf(m), kIdxA);
}

// PA2: Y != 0 refuses, in every state. The buffer and Y stay as they were. S56 with Y=2 (the state E65 leaves S50 in)
// is ruling PA3 (Duke, 2026-11-28).
TEST(StarcomProxRows, Pa2RefusesWhenAChangeIsInProgress) {
  const sc::MacState states[] = {sc::MacState::s50, sc::MacState::s56, sc::MacState::s60, sc::MacState::s62};
  for (const auto s : states) {
    for (std::uint8_t y = 1; y <= 3; ++y) {
      SCOPED_TRACE(static_cast<int>(s) * 10 + y);
      sc::MacSession m = makeSession(s, y);
      sc::macLoadPendingCommValue(m, cvFor(kIdxB));
      const sa::ProxResult r = sa::proxLocalCommChange(m, cvFor(kIdxA));
      ASSERT_TRUE(r.routed);
      EXPECT_TRUE(r.refused);
      EXPECT_EQ(m.y, y);
      EXPECT_EQ(idxOf(m), kIdxB);  // not overwritten
      EXPECT_EQ(m.notify, sc::MacNotify::none);
    }
  }
}

// PC1: S50 + NO_FRAMES_PENDING takes E53 (X == 1) before E65 (Y == 2), and E65 before E39.
TEST(StarcomProxRows, Pc1S50GuardOrder) {
  {  // X=1 and Y=2: E53 wins. Internal: S50 stays, X becomes 2.
    sc::MacSession m = makeSession(sc::MacState::s50, 2, 1);
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_NO_FRAMES_PENDING, nullptr);
    EXPECT_FALSE(r.state_changed);
    EXPECT_EQ(m.x, 2);
    EXPECT_EQ(m.y, 2);
  }
  {  // X=0 and Y=2: E65. S50 to S56, the COMM_CHANGE directives are queued by the MAC.
    sc::MacSession m = makeSession(sc::MacState::s50, 2, 0);
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_NO_FRAMES_PENDING, nullptr);
    EXPECT_TRUE(r.state_changed);
    EXPECT_EQ(r.state_after, sc::MacState::s56);
    EXPECT_TRUE(hasEffect(r, "E65_CVB_set_COMM_CHANGE_directives"));
  }
  {  // X=0, Y=0, NEED_PLCW false: E39 (the token).
    sc::MacSession m = makeSession(sc::MacState::s50, 0, 0);
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_NO_FRAMES_PENDING, nullptr);
    EXPECT_EQ(r.state_after, sc::MacState::s56);
    EXPECT_TRUE(hasEffect(r, "E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS"));
  }
}

// E65 to E68: the COMM_CHANGE exchange, one step at a time (Y 2, 2, 3, 0).
TEST(StarcomProxRows, E65ToE68Chain) {
  sc::MacSession m = makeSession(sc::MacState::s50, 2, 0);
  sc::macLoadPendingCommValue(m, cvFor(kIdxA));
  sa::ProxResult r = sa::proxDispatch(m, PROX_EV_NO_FRAMES_PENDING, nullptr);  // E65
  ASSERT_EQ(r.state_after, sc::MacState::s56);
  m.state = r.state_after;
  r = sa::proxDispatch(m, PROX_EV_NO_FRAMES_PENDING, nullptr);  // E66
  ASSERT_EQ(r.state_after, sc::MacState::s58);
  EXPECT_TRUE(hasEffect(r, "E66_WT_set_Tail_Idle_Duration"));
  m.state = r.state_after;
  r = sa::proxDispatch(m, PROX_EV_WT_TIMEOUT_TAIL_IDLE, nullptr);  // E67
  ASSERT_EQ(r.state_after, sc::MacState::s62);
  EXPECT_EQ(m.y, 3);
  EXPECT_EQ(m.comm_change_sends, 1);
  EXPECT_TRUE(hasEffect(r, "E67_SWITCH_TRANSMIT_TO_RECEIVE"));
  m.state = sc::MacState::s61;  // E47 (carrier) is not one of the six events
  m.persistence = true;
  sc::macLoadHailCommValue(m, cvFor(sa::prox::kHailingCatalogIdx));
  ASSERT_NE(kIdxA, sa::prox::kHailingCatalogIdx);
  r = sa::proxDispatch(m, PROX_EV_VALID_FRAME, nullptr);  // E68
  ASSERT_EQ(r.state_after, sc::MacState::s60);
  EXPECT_EQ(m.y, 0);
  EXPECT_FALSE(m.persistence);
  EXPECT_EQ(m.notify, sc::MacNotify::comm_change_ok);
  EXPECT_TRUE(m.pending_cv_valid);  // 211.0 Table 6-11 E68 keeps CVB
  // Ruling HC1: the hail value stays the boot default; the CVB does not become it.
  EXPECT_EQ(sa::pump_catalog_from_pl(m.hail_cv.pl_tx), sa::prox::kHailingCatalogIdx);
}

// E68 only at Y == 3. A valid frame at another Y is E46 (no effect).
TEST(StarcomProxRows, E68OnlyAtY3) {
  sc::MacSession m = makeSession(sc::MacState::s61, 2);
  const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_VALID_FRAME, nullptr);
  EXPECT_EQ(r.state_after, sc::MacState::s60);  // E46
  EXPECT_EQ(m.y, 2);
  EXPECT_EQ(m.notify, sc::MacNotify::none);
}

// E69: a remote COMM_CHANGE in S60 or S61 buffers the value, sets NEED_PLCW and goes to S51.
TEST(StarcomProxRows, E69RemoteCommChange) {
  for (const auto s : {sc::MacState::s60, sc::MacState::s61}) {
    sc::MacSession m = makeSession(s);
    sc::macSetNeedPlcw(m, false);
    const sc::MacCommValue cv = cvFor(kIdxB);
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_RECEIVE_COMM_CHANGE, &cv);
    EXPECT_EQ(r.state_after, sc::MacState::s51);
    EXPECT_TRUE(sc::macNeedPlcw(m));
    EXPECT_TRUE(m.pending_cv_valid);
    EXPECT_EQ(idxOf(m), kIdxB);
  }
  sc::MacSession m = makeSession(sc::MacState::s50);  // not S60 or S61: no row
  const sc::MacCommValue cv = cvFor(kIdxB);
  const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_RECEIVE_COMM_CHANGE, &cv);
  EXPECT_FALSE(r.state_changed);
  EXPECT_FALSE(m.pending_cv_valid);
}

// E64: guarded entry action of S50 (Y is 1 or 3). E41 takes S52 to S50, so the entry action runs inside the dispatch.
TEST(StarcomProxRows, E64EntryActionOfS50) {
  for (const std::uint8_t y : {std::uint8_t{1}, std::uint8_t{3}}) {
    sc::MacSession m = makeSession(sc::MacState::s52, y);
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_WT_TIMEOUT_ACQUISITION_IDLE, nullptr);
    EXPECT_EQ(r.state_after, sc::MacState::s50);
    EXPECT_EQ(m.y, 2);
    EXPECT_TRUE(m.persistence);
    EXPECT_EQ(m.notify, sc::MacNotify::comm_change_apply_rx);
  }
  for (const std::uint8_t y : {std::uint8_t{0}, std::uint8_t{2}}) {  // the guard is false: no entry effect
    sc::MacSession m = makeSession(sc::MacState::s52, y);
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_WT_TIMEOUT_ACQUISITION_IDLE, nullptr);
    EXPECT_EQ(r.state_after, sc::MacState::s50);
    EXPECT_EQ(m.y, y);
    EXPECT_EQ(m.notify, sc::MacNotify::none);
  }
}

// PA1_S80 (J5): lifetime expiry aborts caller to S80 while leaving CVB
// untouched; responder PA1_S2 is removed (recovers via E85 or PA4).
TEST(StarcomProxRows, Pa1LifetimeExpiry) {
  for (std::uint8_t y : {std::uint8_t{2}, std::uint8_t{3}}) {
    sc::MacSession m = makeSession(sc::MacState::s62, y);
    m.role = sc::MacRole::caller;
    m.persistence = true;
    m.transmit_on = true;
    sc::macLoadPendingCommValue(m, cvFor(kIdxA));
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES, nullptr);
    ASSERT_TRUE(r.taken);
    ASSERT_TRUE(r.state_changed);
    EXPECT_EQ(r.state_after, sc::MacState::s80);
    EXPECT_EQ(m.notify, sc::MacNotify::comm_change_failed);
    EXPECT_FALSE(m.persistence);
    EXPECT_EQ(m.y, 0);
    EXPECT_TRUE(m.pending_cv_valid);
    EXPECT_EQ(idxOf(m), kIdxA);
    EXPECT_FALSE(m.transmit_on);
    EXPECT_TRUE(hasEffect(r, "PA1_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE"));
    EXPECT_TRUE(hasEffect(r, "PA1_S80_WT_set_Reconnect_Wait_Duration"));
    EXPECT_TRUE(hasEffect(r, "PA1_S80_KEEP_FARM_P_AND_FOP_P_VALUES"));
  }
  {
    sc::MacSession resp = makeSession(sc::MacState::s62, 3);
    resp.role = sc::MacRole::responder;
    resp.persistence = true;
    sc::macLoadPendingCommValue(resp, cvFor(kIdxA));
    const sa::ProxResult r = sa::proxDispatch(resp, PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES, nullptr);
    EXPECT_FALSE(r.taken);
    EXPECT_FALSE(r.state_changed);
    EXPECT_EQ(resp.y, 3);
    EXPECT_TRUE(resp.persistence);
  }
  sc::MacSession m = makeSession(sc::MacState::s62, 0);
  EXPECT_FALSE(sa::proxDispatch(m, PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES, nullptr).state_changed);
}

// N9 + J10 N9 (Step 3a): real E83 and PA4 dispatches clear Y, send counts, and
// persistence, post comm_change_failed when Y != 0 (§4.2.2.5.5), and keep CVB.
TEST(StarcomProxRows, N9TokenPassLimitHooksResetYAndKeepCvb) {
  for (const bool caller : {true, false}) {
    for (const std::uint8_t y0 : {std::uint8_t{0}, std::uint8_t{3}}) {
      SCOPED_TRACE((caller ? 10 : 0) + y0);
      sc::MacSession m = makeSession(sc::MacState::s50, y0);
      m.role = caller ? sc::MacRole::caller : sc::MacRole::responder;
      m.transmit_on = true;
      m.persistence = true;
      m.comm_change_sends = (y0 != 0) ? 1U : 0U;
      sc::macLoadPendingCommValue(m, cvFor(kIdxA));
      ASSERT_TRUE(m.pending_cv_valid);

      sa::proxBindMacChart(m);
      const sc::MacChartOutcome o =
          m.chart_dispatch(m, sc::MacChartEvent::token_pass_attempts_exceeded);
      ASSERT_TRUE(o.handled);
      ASSERT_TRUE(o.state_changed);
      EXPECT_EQ(o.state_after, caller ? sc::MacState::s80 : sc::MacState::s2);
      EXPECT_EQ(m.y, 0);
      EXPECT_EQ(m.comm_change_sends, 0);
      EXPECT_EQ(m.persistence, caller && y0 == 0U);
      EXPECT_FALSE(m.transmit_on);
      EXPECT_TRUE(m.pending_cv_valid);
      EXPECT_EQ(idxOf(m), kIdxA);
      if (y0 != 0) {
        EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::comm_change_failed);
      } else {
        EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::none);
      }
    }
  }
}

// Book gap (plan ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md section 7): S56 with Y = 1 has no exit. E42 needs
// Y == 0 and E66 needs Y == 2. The chart reproduces the book, so the generated machine stays in S56.
TEST(StarcomProxRows, BookGapS56WithY1HasNoExit) {
  sc::MacSession m = makeSession(sc::MacState::s56);
  ASSERT_FALSE(sa::proxLocalCommChange(m, cvFor(kIdxA)).refused);  // E62 in S56
  ASSERT_EQ(m.y, 1);
  const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_NO_FRAMES_PENDING, nullptr);
  EXPECT_FALSE(r.state_changed);
  EXPECT_EQ(r.state_after, sc::MacState::s56);
}

namespace {

struct S62FrameLog {
  std::vector<sc::MacChartEvent> evs;
  std::vector<sc::MacState> before;
  std::vector<sc::MacState> after;
  std::vector<const char*> hooks;
};

S62FrameLog g_s62_frame_log;

}  // namespace

// A valid frame in S62 at Y=3 must take the chart rows E47 then E68
// (S62 to S61, then S61 to S60). Hook call order is recorded. No
// non-book S62 to S60 transition.
TEST(StarcomProxRows, ValidFrameInS62Y3IsE47ThenE68) {
  g_s62_frame_log = S62FrameLog{};

  sc::MacSession m = makeSession(sc::MacState::s62, 3);
  m.persistence = true;
  m.pending_cv_valid = true;
  m.pending_cv = cvFor(kIdxA);
  m.carrier_acquired = false;
  m.mode = sc::MacMode::active;

  auto dispatch = [](sc::MacSession& session,
                     sc::MacChartEvent ev) -> sc::MacChartOutcome {
    const sc::MacState before = session.state;
    ProxEvent pe{};
    switch (ev) {
      case sc::MacChartEvent::carrier_lock_true:
        pe = PROX_EV_CARRIER_LOCK_TRUE;
        break;
      case sc::MacChartEvent::valid_frame:
        pe = PROX_EV_VALID_FRAME;
        break;
      default:
        return {};
    }
    const sa::ProxResult r = sa::proxDispatch(session, pe, nullptr);
    g_s62_frame_log.evs.push_back(ev);
    g_s62_frame_log.before.push_back(before);
    g_s62_frame_log.after.push_back(r.state_after);
    for (std::uint8_t i = 0; i < r.hook_n; ++i) {
      g_s62_frame_log.hooks.push_back(r.hooks[i]);
    }
    sc::MacChartOutcome o{};
    o.handled = r.taken;
    o.state_changed = r.state_changed;
    o.state_after = r.state_after;
    return o;
  };
  sc::macSetChartDispatch(m, +dispatch);

  sc::macOnValidFrame(m, 10);

  ASSERT_EQ(g_s62_frame_log.evs.size(), 2U);
  EXPECT_EQ(g_s62_frame_log.evs[0], sc::MacChartEvent::carrier_lock_true);
  EXPECT_EQ(g_s62_frame_log.before[0], sc::MacState::s62);
  EXPECT_EQ(g_s62_frame_log.after[0], sc::MacState::s61);
  EXPECT_EQ(g_s62_frame_log.evs[1], sc::MacChartEvent::valid_frame);
  EXPECT_EQ(g_s62_frame_log.before[1], sc::MacState::s61);
  EXPECT_EQ(g_s62_frame_log.after[1], sc::MacState::s60);
  for (std::size_t i = 0; i < g_s62_frame_log.before.size(); ++i) {
    EXPECT_FALSE(g_s62_frame_log.before[i] == sc::MacState::s62 &&
                 g_s62_frame_log.after[i] == sc::MacState::s60);
  }
  ASSERT_EQ(g_s62_frame_log.hooks.size(), 4U);
  EXPECT_STREQ(g_s62_frame_log.hooks[0], "E47_no_effect");
  EXPECT_STREQ(g_s62_frame_log.hooks[1], "E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB");
  EXPECT_STREQ(g_s62_frame_log.hooks[2], "E68_Y_set_0");
  EXPECT_STREQ(g_s62_frame_log.hooks[3], "E68_PERSISTENCE_set_false");
  EXPECT_EQ(m.state, sc::MacState::s60);
  EXPECT_EQ(m.y, 0);
  EXPECT_FALSE(m.persistence);
  EXPECT_TRUE(m.pending_cv_valid);
  EXPECT_TRUE(m.carrier_acquired);
  EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::comm_change_ok);
}

// Production bind, no polled carrier first: a valid frame in S62 at
// Y=3 still takes E47 then E68 and notifies comm_change_ok. The
// frame is not swallowed when the chart is bound.
TEST(StarcomProxRows, ValidFrameInS62Y3BoundBeforePolledCarrier) {
  sc::MacSession m = makeSession(sc::MacState::s62, 3);
  m.persistence = true;
  m.pending_cv_valid = true;
  m.pending_cv = cvFor(kIdxA);
  m.carrier_acquired = false;
  m.mode = sc::MacMode::active;
  sa::proxBindMacChart(m);

  sc::macOnValidFrame(m, 10);

  EXPECT_EQ(m.state, sc::MacState::s60);
  EXPECT_EQ(m.y, 0);
  EXPECT_FALSE(m.persistence);
  EXPECT_TRUE(m.pending_cv_valid);
  EXPECT_TRUE(m.carrier_acquired);
  EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::comm_change_ok);
}

// A known leaf that has no row for this event is routed, but not taken.
TEST(StarcomProxRows, ChartDeclineIsNotHandledWithoutARow) {
  sc::MacSession m = makeSession(sc::MacState::s50, 0);
  const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_CARRIER_LOCK_TRUE, nullptr);
  EXPECT_TRUE(r.routed);
  EXPECT_FALSE(r.taken);
  EXPECT_FALSE(r.state_changed);
  EXPECT_FALSE(r.refused);
  EXPECT_EQ(r.hook_n, 0);
  EXPECT_EQ(r.effect_n, 0);
}

TEST(StarcomProxRows, EffectRecordStaysInsideItsCap) {
  sc::MacSession m = makeSession(sc::MacState::s62, 3);
  m.role = sc::MacRole::caller;
  const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES, nullptr);
  EXPECT_LE(r.effect_n, PROX_EFFECT_CAP);
}

TEST(StarcomProxEffects, MasksCoverCommChangeAndControlRows) {
  using E = sc::MacChartEffects;

  {  // E63 (S50, Y=0, local COMM_CHANGE): kApplyCvbRx
    sc::MacSession m = makeSession(sc::MacState::s50, 0);
    const sa::ProxResult r = sa::proxLocalCommChange(m, cvFor(kIdxA));
    EXPECT_EQ(sa::proxEffectsToMask(r), E::kApplyCvbRx);
  }
  {  // E64 (S52, Y=1 and Y=3 on acquisition-idle timeout): kLoadWtSendDuration | kApplyCvbRx
    for (const std::uint8_t y : {std::uint8_t{1}, std::uint8_t{3}}) {
      sc::MacSession m = makeSession(sc::MacState::s52, y);
      sa::proxBindMacChart(m);
      const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::wt_timeout_acquisition_idle);
      EXPECT_TRUE(o.handled);
      EXPECT_EQ(o.effects, E::kLoadWtSendDuration | E::kApplyCvbRx);
    }
    for (const std::uint8_t y : {std::uint8_t{0}, std::uint8_t{2}}) {
      sc::MacSession m = makeSession(sc::MacState::s52, y);
      sa::proxBindMacChart(m);
      const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::wt_timeout_acquisition_idle);
      EXPECT_TRUE(o.handled);
      EXPECT_EQ(o.effects, E::kLoadWtSendDuration);
      EXPECT_EQ(o.effects & E::kApplyCvbRx, 0U);
    }
  }
  {  // E65 (S50, X=0, Y=2, no_frames_pending): kQueueCommChange
    sc::MacSession m = makeSession(sc::MacState::s50, 2, 0);
    sa::proxBindMacChart(m);
    const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::no_frames_pending);
    EXPECT_TRUE(o.handled);
    EXPECT_EQ(o.effects, E::kQueueCommChange);
  }
  {  // E53 (X=1) and E55 (X=4) in S50 at Y=2: kQueueRnmd, never kQueueCommChange (R-56)
    for (const std::uint8_t x : {std::uint8_t{1}, std::uint8_t{4}}) {
      sc::MacSession m = makeSession(sc::MacState::s50, 2, x);
      sa::proxBindMacChart(m);
      const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::no_frames_pending);
      EXPECT_TRUE(o.handled);
      EXPECT_EQ(o.effects, E::kQueueRnmd);
      EXPECT_EQ(o.effects & E::kQueueCommChange, 0U);
    }
  }
  {  // E39 (S50, X=0, Y=0, no_frames_pending): kQueueToken
    sc::MacSession m = makeSession(sc::MacState::s50, 0, 0);
    sa::proxBindMacChart(m);
    const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::no_frames_pending);
    EXPECT_TRUE(o.handled);
    EXPECT_EQ(o.effects, E::kQueueToken);
  }
  {  // E66 (S56, Y=2, no_frames_pending): kLoadWtTailIdle
    sc::MacSession m = makeSession(sc::MacState::s56, 2);
    sa::proxBindMacChart(m);
    const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::no_frames_pending);
    EXPECT_TRUE(o.handled);
    EXPECT_EQ(o.effects, E::kLoadWtTailIdle);
  }
  {  // E67 (S58, Y=2, wt_timeout_tail_idle): kSwitchTxToRx | kLoadWtReceiveDuration
    sc::MacSession m = makeSession(sc::MacState::s58, 2);
    sa::proxBindMacChart(m);
    const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::wt_timeout_tail_idle);
    EXPECT_TRUE(o.handled);
    EXPECT_EQ(o.effects, E::kSwitchTxToRx | E::kLoadWtReceiveDuration);
  }
  {  // E68 (S61, Y=3, valid_frame): kApplyCvbTx
    sc::MacSession m = makeSession(sc::MacState::s61, 3);
    sa::proxBindMacChart(m);
    const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::valid_frame);
    EXPECT_TRUE(o.handled);
    EXPECT_EQ(o.effects, E::kApplyCvbTx);
  }
  {  // E69 (S60 and S61, receive_comm_change): kApplyCvbBoth
    for (const auto s : {sc::MacState::s60, sc::MacState::s61}) {
      sc::MacSession m = makeSession(s, 0);
      sa::proxBindMacChart(m);
      const sc::MacChartOutcome o = m.chart_dispatch(m, sc::MacChartEvent::receive_comm_change);
      EXPECT_TRUE(o.handled);
      EXPECT_EQ(o.effects, E::kApplyCvbBoth);
    }
  }
  {  // PA1_S80 (caller) vs responder (PA1_S2 removed under J5)
    sc::MacSession caller = makeSession(sc::MacState::s62, 3);
    caller.role = sc::MacRole::caller;
    sa::proxBindMacChart(caller);
    const sc::MacChartOutcome o_caller =
        caller.chart_dispatch(caller, sc::MacChartEvent::comm_change_lifetime_expires);
    ASSERT_TRUE(o_caller.handled);
    EXPECT_EQ(o_caller.state_after, sc::MacState::s80);
    EXPECT_EQ(o_caller.effects,
              E::kRevertToHail | E::kNotifyCommChangeRevert | E::kLoadWtReconnectWait);

    sc::MacSession resp = makeSession(sc::MacState::s62, 3);
    resp.role = sc::MacRole::responder;
    sa::proxBindMacChart(resp);
    const sc::MacChartOutcome o_resp =
        resp.chart_dispatch(resp, sc::MacChartEvent::comm_change_lifetime_expires);
    EXPECT_FALSE(o_resp.handled);
  }
  {  // E83 (caller -> S80) and PA4 (responder -> S2) via chart_dispatch
    sc::MacSession caller = makeSession(sc::MacState::s50, 0);
    caller.role = sc::MacRole::caller;
    sa::proxBindMacChart(caller);
    const sc::MacChartOutcome o_e83 =
        caller.chart_dispatch(caller, sc::MacChartEvent::token_pass_attempts_exceeded);
    ASSERT_TRUE(o_e83.handled);
    EXPECT_EQ(o_e83.state_after, sc::MacState::s80);
    EXPECT_EQ(o_e83.effects,
              E::kRevertToHail | E::kNotifyTokenPassLimit | E::kLoadWtReconnectWait);

    sc::MacSession resp = makeSession(sc::MacState::s50, 0);
    resp.role = sc::MacRole::responder;
    sa::proxBindMacChart(resp);
    const sc::MacChartOutcome o_pa4 =
        resp.chart_dispatch(resp, sc::MacChartEvent::token_pass_attempts_exceeded);
    ASSERT_TRUE(o_pa4.handled);
    EXPECT_EQ(o_pa4.state_after, sc::MacState::s2);
    EXPECT_EQ(o_pa4.effects, E::kRevertToHail | E::kNotifyTokenPassLimit);
  }
  {  // E84 (S80 -> S11 on Reconnect_Wait_Duration)
    sc::MacSession m = makeSession(sc::MacState::s80, 0);
    sa::proxBindMacChart(m);
    const sc::MacChartOutcome o =
        m.chart_dispatch(m, sc::MacChartEvent::wt_timeout_reconnect_wait);
    ASSERT_TRUE(o.handled);
    EXPECT_TRUE(o.state_changed);
    EXPECT_EQ(o.state_after, sc::MacState::s11);
    EXPECT_EQ(o.effects, E::kLoadWtCarrierOnly | E::kQueueHail | E::kStartHailLife);
    EXPECT_TRUE(m.transmit_on);
    EXPECT_TRUE(m.persistence);
  }
  {  // E85 (S60 -> S2 on CARRIER_LOSS_TIMER expires)
    sc::MacSession m = makeSession(sc::MacState::s60, 0);
    m.transmit_on = true;
    sa::proxBindMacChart(m);
    const sc::MacChartOutcome o =
        m.chart_dispatch(m, sc::MacChartEvent::carrier_loss_timer_expires);
    ASSERT_TRUE(o.handled);
    EXPECT_TRUE(o.state_changed);
    EXPECT_EQ(o.state_after, sc::MacState::s2);
    EXPECT_EQ(o.effects, E::kNotifyCarrierLoss);
    EXPECT_FALSE(m.transmit_on);
  }
}

// R-56: With chart bound, macOnNoFramesPending in S50 at Y=2 with X=1 (E53) or
// X=4 (E55) executes only the RNMD effect and must not queue COMM_CHANGE.
TEST(StarcomProxEffects, CoreExecutesRnmdWithoutCommChangeWhenChartBound) {
  for (const std::uint8_t x : {std::uint8_t{1}, std::uint8_t{4}}) {
    sc::MacSession m = makeSession(sc::MacState::s50, 2, x);
    m.mode = sc::MacMode::active;
    m.transmit_on = true;
    m.modulation = true;
    m.pending_cv_valid = true;
    m.pending_cv = cvFor(kIdxA);
    sa::proxBindMacChart(m);

    sc::macOnNoFramesPending(m, 10);

    EXPECT_EQ(m.x, x == 1 ? 2 : 5);
    EXPECT_EQ(m.state, x == 1 ? sc::MacState::s50 : sc::MacState::s54);
    EXPECT_EQ(m.mac_queue_len, 2U);
    const auto ctl = sc::decodeSetControl(
        std::span<const std::byte>(m.mac_queue.data(), 2U));
    ASSERT_TRUE(ctl.has_value());
    EXPECT_TRUE(ctl->rnmd);
    EXPECT_FALSE(ctl->pass);
  }
}

// J27 closeout (211.0-B-6 §6.3.3.1.4, DLL-89): E63 consumes the already-loaded
// CVB instead of overwriting it from the request pointer; proxLocalCommChange
// executes LOAD COMMUNICATIONS VALUE BUFFER when Y == 0 before LOCAL COMM_CHANGE.
TEST(StarcomProxRows, E63UsesPreloadedCvbWithoutHookOverwrite) {
  {
    sc::MacSession m = makeSession(sc::MacState::s50, 0);
    sc::macLoadPendingCommValue(m, cvFor(kIdxB));
    const sc::MacCommValue reqA = cvFor(kIdxA);
    const sa::ProxResult r = sa::proxDispatch(m, PROX_EV_LOCAL_COMM_CHANGE, &reqA);
    ASSERT_TRUE(r.routed);
    EXPECT_FALSE(r.refused);
    EXPECT_EQ(m.y, 2);
    EXPECT_EQ(idxOf(m), kIdxB);
  }
  {
    sc::MacSession m = makeSession(sc::MacState::s50, 0);
    sc::macLoadPendingCommValue(m, cvFor(kIdxB));
    const sa::ProxResult r = sa::proxLocalCommChange(m, cvFor(kIdxA));
    ASSERT_TRUE(r.routed);
    EXPECT_FALSE(r.refused);
    EXPECT_EQ(m.y, 2);
    EXPECT_EQ(idxOf(m), kIdxA);
  }
}

// Step 3b: bound STARS chart executes E83/E84, PA4, E85 (with R-58 state-condition
// load), and PA1_S80 through macTick without falling back to deleted legacy paths.
TEST(StarcomProxEffects, CoreExecutesReconnectAndPa1ThroughBoundChart) {
  auto make_mib = []() {
    sc::MacMib mb{};
    mb.carrier_only_duration = 10;
    mb.acquisition_idle_duration = 10;
    mb.tail_idle_duration = 10;
    mb.send_duration = 100;
    mb.receive_duration = 100;
    mb.drop_carrier_duration = 50;
    mb.hail_wait_duration = 50;
    mb.hail_lifetime = 200;
    mb.carrier_loss_timer_duration = 40;
    mb.maximum_failed_token_passes = 2;
    mb.comm_change_lifetime = 0;
    return mb;
  };
  static sc::CoppSysVars sys{};
  const auto reset_session = [&](sc::MacSession& m, sc::MacRole role, sc::MacState st) {
    sys = sc::CoppSysVars{};
    sc::macInit(m, make_mib(), sc::MacDuplex::half, nullptr, &sys);
    sa::proxBindMacChart(m);
    m.role = role;
    m.state = st;
    m.mode = sc::MacMode::active;
    m.transmit_on = (st == sc::MacState::s50);
    m.carrier_acquired = false;
  };

  {  // E83 -> S80 -> E84 -> S11 (caller)
    sc::MacSession m{};
    reset_session(m, sc::MacRole::caller, sc::MacState::s50);
    m.y = 2;
    m.persistence = true;
    sc::macLoadPendingCommValue(m, cvFor(kIdxA));
    m.token_fail_n = 2;
    sc::macTick(m, 10);
    EXPECT_EQ(m.state, sc::MacState::s80);
    EXPECT_EQ(m.y, 0);
    EXPECT_FALSE(m.persistence);
    EXPECT_TRUE(m.pending_cv_valid);
    EXPECT_EQ(m.wait_left, 50U);
    EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::comm_change_failed);
    EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::token_pass_limit);
    sc::macTick(m, 60);
    EXPECT_EQ(m.state, sc::MacState::s11);  // E84
    EXPECT_EQ(m.mode, sc::MacMode::connecting_t);
    EXPECT_TRUE(m.transmit_on);
    EXPECT_TRUE(m.persistence);
    EXPECT_EQ(m.hail_life_left, 200U);
    EXPECT_EQ(m.token_fail_n, 0U);
  }
  {  // PA4 -> S2 (responder)
    sc::MacSession m{};
    reset_session(m, sc::MacRole::responder, sc::MacState::s50);
    m.token_fail_n = 2;
    sc::macSetNeedPlcw(m, false);
    sc::macTick(m, 10);
    EXPECT_EQ(m.state, sc::MacState::s2);
    EXPECT_EQ(m.mode, sc::MacMode::connecting_l);
    EXPECT_FALSE(m.transmit_on);
    EXPECT_TRUE(sc::macNeedPlcw(m));
    EXPECT_EQ(m.token_fail_n, 0U);
    EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::token_pass_limit);
  }
  {  // R-58 + E85 -> S2 (responder enters S60 with no falling edge, expires at 40 ms)
    sc::MacSession m{};
    reset_session(m, sc::MacRole::responder, sc::MacState::s36);
    m.mode = sc::MacMode::connecting_t;
    sc::macTick(m, 10);
    EXPECT_EQ(m.carrier_loss_left, 0U);
    sc::macOnValidFrame(m, 10);  // E37 -> S60
    ASSERT_EQ(m.state, sc::MacState::s60);
    EXPECT_EQ(m.carrier_loss_left, 40U);
    (void)sc::macPollNotify(m);  // hail_ok
    sc::macTick(m, 50);
    EXPECT_EQ(m.state, sc::MacState::s2);  // E85
    EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::carrier_loss_timer);
  }
  {  // PA1_S80 -> S80 (caller, S62 timeout after comm_change_lifetime=0)
    sc::MacSession m{};
    reset_session(m, sc::MacRole::caller, sc::MacState::s62);
    m.y = 3;
    m.comm_change_sends = 1;
    m.persistence = true;
    sc::macLoadPendingCommValue(m, cvFor(kIdxA));
    m.wait_left = 100;
    m.wait_armed = true;
    sc::macTick(m, 10);
    sc::macTick(m, 110);
    EXPECT_EQ(m.state, sc::MacState::s80);
    EXPECT_EQ(m.y, 0);
    EXPECT_FALSE(m.persistence);
    EXPECT_TRUE(m.pending_cv_valid);  // J5: CVB kept
    EXPECT_EQ(m.wait_left, 50U);
    EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::comm_change_failed);
    EXPECT_EQ(sc::macPollNotify(m), sc::MacNotify::comm_change_revert);
  }
}
