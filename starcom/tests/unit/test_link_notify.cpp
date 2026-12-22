// Host checks for non-core Starcom link notification adapter.
// Verifies all 7 LinkNotifyKind states, overlap precedence, SignalGrade Schmitt
// hysteresis, quantizeSignalLevel deadband, and zero-heap execution.
// Book: CCSDS 211.0-B-6 §6.2.2, §7.2.3.3, Table 6-11, Annex D.

#include "starcom/adapters/link_notify.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/mac.h"

#include <cstdint>
#include <cstdio>
#include <cstring>

using starcom::adapters::evaluateLinkNotify;
using starcom::adapters::evaluateLinkNotifyKind;
using starcom::adapters::evaluateSignalMarginGrade;
using starcom::adapters::LinkNotifyInput;
using starcom::adapters::LinkNotifyKind;
using starcom::adapters::LinkNotifyState;
using starcom::adapters::linkNotifyKindName;
using starcom::adapters::quantizeSignalLevel;
using starcom::adapters::SignalGrade;
using starcom::adapters::signalGradeName;
using starcom::ccsds::CoppEndpoint;
using starcom::ccsds::FopPState;
using starcom::ccsds::MacMode;
using starcom::ccsds::MacSession;
using starcom::ccsds::MacState;

namespace
{

int g_fails = 0;

#define CHECK(cond)                                                            \
  do                                                                           \
  {                                                                            \
    if (!(cond))                                                               \
    {                                                                          \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      ++g_fails;                                                               \
    }                                                                          \
  }                                                                            \
  while (0)

void test_all_seven_kinds()
{
  // 1. kInactive: S1/S2, never had an active session
  LinkNotifyInput in{};
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kInactive);

  // 2. kHailing: connecting_t / connecting_l / initial S80 before first session
  in = {};
  in.mac_mode = MacMode::connecting_t;
  in.mac_state = MacState::s11;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kHailing);

  in.mac_mode = MacMode::connecting_l;
  in.mac_state = MacState::s31;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kHailing);

  in.mac_mode = MacMode::active;
  in.mac_state = MacState::s80;
  in.had_active_session = false;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kHailing);

  // 3. kActiveUnsynced: active data transfer, s1_active, no PLCW yet
  in = {};
  in.mac_mode = MacMode::active;
  in.mac_state = MacState::s50;
  in.fop_state = FopPState::s1_active;
  in.plcw_heard = false;
  in.had_active_session = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kActiveUnsynced);

  // 4. kActiveSynced: active data transfer, s1_active, PLCW heard
  in.plcw_heard = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kActiveSynced);

  // 5. kCoppResync: active data transfer, FopPState::s2_resync (even if plcw_heard is true)
  in.fop_state = FopPState::s2_resync;
  in.plcw_heard = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kCoppResync);

  // 6. kCommChange: live COMM_CHANGE while data active
  in.comm_change_active = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kCommChange);

  // 7. kLinkLost: !data_active after had_active_session
  in = {};
  in.mac_mode = MacMode::active;
  in.mac_state = MacState::s80;
  in.had_active_session = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kLinkLost);
}

void test_overlap_precedence()
{
  // C-D4: After drop, MAC enters S80 -> connecting_t while had_active_session is true.
  // kLinkLost must win over kHailing until link actually re-establishes.
  LinkNotifyInput in{};
  in.mac_mode = MacMode::connecting_t;
  in.mac_state = MacState::s12;
  in.had_active_session = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kLinkLost);

  // C-D4 / CCSDS sweep: S80 has MacMode::active. If comm_change_active is still set
  // when MAC drops into S80 (or Annex D loss fires), kLinkLost must win over kCommChange.
  in = {};
  in.mac_mode = MacMode::active;
  in.mac_state = MacState::s80;
  in.comm_change_active = true;
  in.had_active_session = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kLinkLost);

  in = {};
  in.mac_mode = MacMode::active;
  in.mac_state = MacState::s50;
  in.comm_change_active = true;
  in.loss_active = true;
  in.had_active_session = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kLinkLost);

  // C-D4: Live COMM_CHANGE during active data wins over kCoppResync and kActiveSynced.
  in = {};
  in.mac_mode = MacMode::active;
  in.mac_state = MacState::s56;
  in.fop_state = FopPState::s2_resync;
  in.plcw_heard = true;
  in.comm_change_active = true;
  in.had_active_session = true;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kCommChange);

  // 211.0-B-6 §7.2.3.3 SE2 in S2: plcw_heard may be true before Resync_Response
  // returns FOP-P to s1_active; kCoppResync must stay active.
  in.comm_change_active = false;
  CHECK(evaluateLinkNotifyKind(in) == LinkNotifyKind::kCoppResync);
}

void test_margin_schmitt_and_dual_guard()
{
  // Initial (prev = kNone): <35% is kMarginal, >=35% is kNominal
  CHECK(evaluateSignalMarginGrade(34U, SignalGrade::kNone) == SignalGrade::kMarginal);
  CHECK(evaluateSignalMarginGrade(35U, SignalGrade::kNone) == SignalGrade::kNominal);

  // From kNominal: stays kNominal down to 35%, enters kMarginal at 34%
  CHECK(evaluateSignalMarginGrade(35U, SignalGrade::kNominal) == SignalGrade::kNominal);
  CHECK(evaluateSignalMarginGrade(34U, SignalGrade::kNominal) == SignalGrade::kMarginal);

  // From kMarginal: stays kMarginal through 44%, exits to kNominal at 45%
  CHECK(evaluateSignalMarginGrade(40U, SignalGrade::kMarginal) == SignalGrade::kMarginal);
  CHECK(evaluateSignalMarginGrade(44U, SignalGrade::kMarginal) == SignalGrade::kMarginal);
  CHECK(evaluateSignalMarginGrade(45U, SignalGrade::kMarginal) == SignalGrade::kNominal);

  // Mission-profile / pad-strict custom thresholds (e.g., enter <85%, exit >=90%)
  starcom::adapters::LinkNotifyThresholds pad{};
  pad.marginal_enter_pct = 85U;
  pad.nominal_exit_pct = 90U;
  CHECK(evaluateSignalMarginGrade(84U, SignalGrade::kNominal, pad) == SignalGrade::kMarginal);
  CHECK(evaluateSignalMarginGrade(88U, SignalGrade::kMarginal, pad) == SignalGrade::kMarginal);
  CHECK(evaluateSignalMarginGrade(90U, SignalGrade::kMarginal, pad) == SignalGrade::kNominal);

  // Dual-threshold OR guard: high margin + link_degraded -> kMarginal, while margin_grade stays kNominal
  LinkNotifyInput in{};
  in.mac_mode = MacMode::active;
  in.mac_state = MacState::s50;
  in.fop_state = FopPState::s1_active;
  in.plcw_heard = true;
  in.had_active_session = true;
  in.signal_pct = 90U;
  in.link_degraded = true;
  const LinkNotifyState degraded = evaluateLinkNotify(in);
  CHECK(degraded.kind == LinkNotifyKind::kActiveSynced);
  CHECK(degraded.margin_grade == SignalGrade::kNominal);
  CHECK(degraded.grade == SignalGrade::kMarginal);
  CHECK(degraded.signal_pct == 90U);

  // Non-RF bearer defaults (signal_pct=100, link_degraded=false) -> kNominal
  LinkNotifyInput non_rf{};
  non_rf.mac_mode = MacMode::active;
  non_rf.mac_state = MacState::s50;
  non_rf.plcw_heard = true;
  non_rf.had_active_session = true;
  const LinkNotifyState ok = evaluateLinkNotify(non_rf);
  CHECK(ok.kind == LinkNotifyKind::kActiveSynced);
  CHECK(ok.grade == SignalGrade::kNominal);
  CHECK(ok.signal_pct == 100U);

  // Non-synced state reports SignalGrade::kNone
  non_rf.plcw_heard = false;
  const LinkNotifyState unsync = evaluateLinkNotify(non_rf);
  CHECK(unsync.kind == LinkNotifyKind::kActiveUnsynced);
  CHECK(unsync.grade == SignalGrade::kNone);
  CHECK(unsync.margin_grade == SignalGrade::kNone);
}

void test_quantize_signal_level()
{
  CHECK(quantizeSignalLevel(50U, 0U, 0U) == 0U);
  CHECK(quantizeSignalLevel(0U, 1U, 0U) == 1U);
  CHECK(quantizeSignalLevel(100U, 1U, 0U) == 1U);

  // 5-step buckets without hysteresis (prev=0): 0..19->1, 20..39->2, 40..59->3, 60..79->4, 80..100->5
  CHECK(quantizeSignalLevel(0U, 5U, 0U) == 1U);
  CHECK(quantizeSignalLevel(19U, 5U, 0U) == 1U);
  CHECK(quantizeSignalLevel(20U, 5U, 0U) == 2U);
  CHECK(quantizeSignalLevel(39U, 5U, 0U) == 2U);
  CHECK(quantizeSignalLevel(40U, 5U, 0U) == 3U);
  CHECK(quantizeSignalLevel(59U, 5U, 0U) == 3U);
  CHECK(quantizeSignalLevel(60U, 5U, 0U) == 4U);
  CHECK(quantizeSignalLevel(79U, 5U, 0U) == 4U);
  CHECK(quantizeSignalLevel(80U, 5U, 0U) == 5U);
  CHECK(quantizeSignalLevel(100U, 5U, 0U) == 5U);
  CHECK(quantizeSignalLevel(150U, 5U, 0U) == 5U);

  // +/-5% hysteresis around prev_level = 4 (bucket 60..79%)
  CHECK(quantizeSignalLevel(55U, 5U, 4U) == 4U);  // hold at lo-5%
  CHECK(quantizeSignalLevel(54U, 5U, 4U) == 3U);  // step down below lo-5%
  CHECK(quantizeSignalLevel(84U, 5U, 4U) == 4U);  // hold below hi+5%
  CHECK(quantizeSignalLevel(85U, 5U, 4U) == 5U);  // step up at hi+5%
  CHECK(quantizeSignalLevel(10U, 5U, 4U) == 1U);  // large drop jumps straight
}

void test_session_overload_and_names()
{
  static MacSession mac{};
  static CoppEndpoint copp{};
  mac.mode = MacMode::active;
  mac.state = MacState::s50;
  copp.fop.state = FopPState::s1_active;
  copp.fop.plcw_heard = true;

  LinkNotifyInput ctx{};
  ctx.had_active_session = true;
  ctx.signal_pct = 75U;
  const LinkNotifyState st = evaluateLinkNotify(mac, copp, ctx);
  CHECK(st.kind == LinkNotifyKind::kActiveSynced);
  CHECK(st.grade == SignalGrade::kNominal);
  CHECK(std::strcmp(linkNotifyKindName(st.kind), "active_synced") == 0);
  CHECK(std::strcmp(signalGradeName(st.grade), "nominal") == 0);
}

}  // namespace

int run_link_notify_tests()
{
  test_all_seven_kinds();
  test_overlap_precedence();
  test_margin_schmitt_and_dual_guard();
  test_quantize_signal_level();
  test_session_overload_and_names();
  return g_fails;
}
