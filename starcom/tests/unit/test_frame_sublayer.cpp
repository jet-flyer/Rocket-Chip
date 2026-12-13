// Host checks for Proximity-1 SPDU helpers and Frame Sublayer (211.0-B-6 §3.2.4, §4.1).
// This file owns its check-fail count.
// Book: CCSDS 211.0-B-6 §3.2.4, §4.1, §6.3.2.3.

#include "heap_trap.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/frame_sublayer.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/plcw.h"
#include "starcom/ccsds/spdu.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

using starcom::ccsds::CoppEndpoint;
using starcom::ccsds::CoppMib;
using starcom::ccsds::CoppSysVars;
using starcom::ccsds::decodeFrameSublayerRx;
using starcom::ccsds::encodeMacPFramePltu;
using starcom::ccsds::encodePlcw;
using starcom::ccsds::encodeSetControl;
using starcom::ccsds::encodeSetPlExt;
using starcom::ccsds::encodeSetVr;
using starcom::ccsds::encodeType1Spdus;
using starcom::ccsds::extractType1Directives;
using starcom::ccsds::frameSublayerCheckNoFramesPending;
using starcom::ccsds::frameSublayerCoppBlocked;
using starcom::ccsds::frameSublayerSduPending;
using starcom::ccsds::isMacDirectiveType;
using starcom::ccsds::kSetControlDirectiveType;
using starcom::ccsds::kSetPlExtDirectiveType;
using starcom::ccsds::kSetRxDirectiveType;
using starcom::ccsds::kSetTxDirectiveType;
using starcom::ccsds::kSetVrDirectiveType;
using starcom::ccsds::MacControlParams;
using starcom::ccsds::MacDuplex;
using starcom::ccsds::MacFifoSource;
using starcom::ccsds::macInit;
using starcom::ccsds::MacMib;
using starcom::ccsds::MacMode;
using starcom::ccsds::MacPhy;
using starcom::ccsds::MacPlExt;
using starcom::ccsds::MacSession;
using starcom::ccsds::MacState;
using starcom::ccsds::Pcid;
using starcom::ccsds::pFrameHasMacSpdu;
using starcom::ccsds::Plcw16;
using starcom::ccsds::PortId;
using starcom::ccsds::Scid;
using starcom::ccsds::spduDirectiveType;
using starcom::ccsds::Tick;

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

void test_spdu_directive_extraction_and_classification()
{
  CHECK(isMacDirectiveType(kSetTxDirectiveType));
  CHECK(isMacDirectiveType(kSetRxDirectiveType));
  CHECK(isMacDirectiveType(kSetControlDirectiveType));
  CHECK(isMacDirectiveType(kSetPlExtDirectiveType));
  CHECK(!isMacDirectiveType(kSetVrDirectiveType));

  // Build Type 1 SPDU carrying SET PL EXT + SET CONTROL.
  std::array<std::byte, 4> raw{};
  MacPlExt pl{};
  pl.mode_select = 2U;
  pl.scrambler = 1U;
  MacControlParams ctl{};
  ctl.pass = true;
  CHECK(encodeSetPlExt(std::span<std::byte>(raw).subspan(0, 2), pl).has_value());
  CHECK(encodeSetControl(std::span<std::byte>(raw).subspan(2, 2), ctl).has_value());

  std::array<std::byte, 8> wire{};
  const auto wn = encodeType1Spdus(wire, raw);
  CHECK(wn.has_value());
  const auto spdu_span = std::span<const std::byte>(wire.data(), *wn);
  const auto fd = extractType1Directives(spdu_span);
  CHECK(fd.n == 2U);
  CHECK(spduDirectiveType(fd.d[0]) == kSetPlExtDirectiveType);
  CHECK(spduDirectiveType(fd.d[1]) == kSetControlDirectiveType);
  CHECK(pFrameHasMacSpdu(spdu_span));

  // SET V(R) alone is a COP-P directive, not a MAC directive.
  std::array<std::byte, 2> vr_raw{};
  CHECK(encodeSetVr(vr_raw, 42U, Pcid{0}).has_value());
  std::array<std::byte, 4> vr_wire{};
  const auto vn = encodeType1Spdus(vr_wire, vr_raw);
  CHECK(vn.has_value());
  CHECK(!pFrameHasMacSpdu(std::span<const std::byte>(vr_wire.data(), *vn)));

  // Fixed PLCW SPDU is not a MAC directive.
  std::array<std::byte, 2> plcw_wire{};
  Plcw16 w{};
  w.report_value = 3U;
  CHECK(encodePlcw(plcw_wire, w).has_value());
  CHECK(!pFrameHasMacSpdu(plcw_wire));
}

void test_encode_and_decode_mac_p_frame_pltu()
{
  std::array<std::byte, 2> ctl_raw{};
  MacControlParams ctl{};
  ctl.pass = true;
  CHECK(encodeSetControl(ctl_raw, ctl).has_value());
  std::array<std::byte, 4> spdu{};
  const auto sn = encodeType1Spdus(spdu, ctl_raw);
  CHECK(sn.has_value());

  std::array<std::byte, 64> pltu{};
  const auto pn = encodeMacPFramePltu(pltu, Scid{2}, Pcid{0},
                                      std::span<const std::byte>(spdu.data(), *sn), 0x17U);
  CHECK(pn.has_value());

  const auto rx = decodeFrameSublayerRx(std::span<const std::byte>(pltu.data(), *pn));
  CHECK(rx.has_value());
  CHECK(rx->v3.fields.p_frame);
  CHECK(rx->v3.fields.qos_expedited);
  CHECK(rx->v3.fields.destination);
  CHECK(rx->v3.fields.scid == Scid{2});
  CHECK(rx->v3.fields.pcid == Pcid{0});
  CHECK(rx->v3.fields.fsn == 0x17U);
  CHECK(rx->is_mac_spdu);

  // PLCW wrapped as P-frame decodes with is_mac_spdu == false.
  std::array<std::byte, 2> plcw_wire{};
  Plcw16 w{};
  w.report_value = 7U;
  CHECK(encodePlcw(plcw_wire, w).has_value());
  const auto pn2 = encodeMacPFramePltu(pltu, Scid{2}, Pcid{0}, plcw_wire);
  CHECK(pn2.has_value());
  const auto rx2 = decodeFrameSublayerRx(std::span<const std::byte>(pltu.data(), *pn2));
  CHECK(rx2.has_value());
  CHECK(rx2->v3.fields.p_frame);
  CHECK(rx2->v3.fields.fsn == 0U);
  CHECK(!rx2->is_mac_spdu);
}

void test_frame_sublayer_sdu_pending_and_no_frames_pending()
{
  CoppEndpoint copp{};
  CoppMib cmib{};
  cmib.transmission_window = 4;
  coppInit(copp, cmib, Pcid{0}, Scid{1}, Scid{2}, PortId{0});

  MacSession mac{};
  MacMib mmib{};
  mmib.tail_idle_duration = 10;
  macInit(mac, mmib, MacDuplex::half, &copp);
  CHECK(!frameSublayerSduPending(copp));

  // Unacknowledged Seq frame counts as SDU pending (progressive retransmission).
  copp.fop.v_s = 1U;
  CHECK(frameSublayerSduPending(copp));
  copp.fop.nn_r = 1U;
  CHECK(!frameSublayerSduPending(copp));

  // Active S56 draining with owed PLCW must not fire No_Frames_Pending yet.
  mac.mode = MacMode::active;
  mac.state = MacState::s56;
  mac.transmit_on = true;
  mac.modulation = true;
  mac.ss = 6U;
  mac.fifo_empty = true;
  copp.sys.need_plcw = true;
  CHECK(!frameSublayerCheckNoFramesPending(mac, copp, Tick{100}, false));

  // Once PLCW is not owed and TX is idle, No_Frames_Pending fires in S56.
  copp.sys.need_plcw = false;
  copp.sys.need_status_report = false;
  CHECK(!frameSublayerCheckNoFramesPending(mac, copp, Tick{100}, true));  // tx_busy blocks
  CHECK(frameSublayerCheckNoFramesPending(mac, copp, Tick{100}, false));
  CHECK(mac.state == MacState::s58);

  // Connecting or RX-only blocks COP-P, while active PLCW is permitted.
  MacPhy phy{};
  phy.transmit = true;
  phy.modulation = true;
  mac.mode = MacMode::connecting_t;
  CHECK(frameSublayerCoppBlocked(mac, phy, MacFifoSource::sdu));
  mac.mode = MacMode::active;
  mac.persistence = true;
  CHECK(!frameSublayerCoppBlocked(mac, phy, MacFifoSource::plcw));
  CHECK(frameSublayerCoppBlocked(mac, phy, MacFifoSource::sdu));
}

void test_r52_mac_p_frame_shares_ve_s()
{
  CoppEndpoint copp{};
  CoppMib cmib{};
  cmib.transmission_window = 4;
  coppInit(copp, cmib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});

  std::array<std::byte, 2> ctl_raw{};
  MacControlParams ctl{};
  ctl.pass = true;
  CHECK(encodeSetControl(ctl_raw, ctl).has_value());
  std::array<std::byte, 4> spdu{};
  const auto sn = encodeType1Spdus(spdu, ctl_raw);
  CHECK(sn.has_value());
  const auto spdu_span = std::span<const std::byte>(spdu.data(), *sn);

  // Too-small output buffer must not advance VE(S).
  std::array<std::byte, 4> tiny{};
  CHECK(!encodeMacPFramePltu(tiny, copp, spdu_span).has_value());
  CHECK(copp.fop.ve_s == 0U);

  // MAC P-frame (0) -> PLCW (1) -> MAC P-frame (2) -> wrap 255 -> 0.
  std::array<std::byte, 64> pltu{};
  auto n = encodeMacPFramePltu(pltu, copp, spdu_span);
  CHECK(n.has_value());
  auto rx = decodeFrameSublayerRx(std::span<const std::byte>(pltu.data(), *n));
  CHECK(rx.has_value() && rx->v3.fields.fsn == 0U);

  n = starcom::ccsds::coppBytesToSend(copp, pltu, starcom::ccsds::CoppOutput::plcw);
  CHECK(n.has_value());
  rx = decodeFrameSublayerRx(std::span<const std::byte>(pltu.data(), *n));
  CHECK(rx.has_value() && rx->v3.fields.fsn == 1U);

  n = encodeMacPFramePltu(pltu, copp, spdu_span);
  CHECK(n.has_value());
  rx = decodeFrameSublayerRx(std::span<const std::byte>(pltu.data(), *n));
  CHECK(rx.has_value() && rx->v3.fields.fsn == 2U);

  copp.fop.ve_s = 255U;
  n = encodeMacPFramePltu(pltu, copp, spdu_span);
  CHECK(n.has_value());
  rx = decodeFrameSublayerRx(std::span<const std::byte>(pltu.data(), *n));
  CHECK(rx.has_value() && rx->v3.fields.fsn == 255U && copp.fop.ve_s == 0U);
}

void test_frame_sublayer_zero_heap()
{
  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();
  test_spdu_directive_extraction_and_classification();
  test_encode_and_decode_mac_p_frame_pltu();
  test_frame_sublayer_sdu_pending_and_no_frames_pending();
  starcom::test::heapTrapDisarm();
  CHECK(starcom::test::heapTrapCount() == 0);
}

}  // namespace

int run_frame_sublayer_tests()
{
  g_fails = 0;
  test_spdu_directive_extraction_and_classification();
  test_encode_and_decode_mac_p_frame_pltu();
  test_frame_sublayer_sdu_pending_and_no_frames_pending();
  test_r52_mac_p_frame_shares_ve_s();
  test_frame_sublayer_zero_heap();
  return g_fails;
}
