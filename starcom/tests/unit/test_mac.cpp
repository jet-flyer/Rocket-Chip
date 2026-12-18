// Host checks for Proximity-1 session control.
// This file owns the check-fail count.
// No protocol state.
// Book: none.

// IVP increment 13 - Prox-1 211.0 section 6 MAC / DUPLEX + SET V(R) persistent.

#include "heap_trap.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/frame_sublayer.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/v3.h"

#include <array>
#include <cstdio>
#include <span>

using starcom::ccsds::CoppEndpoint;
using starcom::ccsds::CoppMib;
using starcom::ccsds::coppBytesToSend;
using starcom::ccsds::CoppOutput;
using starcom::ccsds::coppInit;
using starcom::ccsds::coppReceiveBytes;
using starcom::ccsds::encodePltu;
using starcom::ccsds::encodeV3;
using starcom::ccsds::extractType1Directives;
using starcom::ccsds::V3Fields;
using starcom::ccsds::decodeType2TimeDistBody;
using starcom::ccsds::decodeType2TimeDistSpdu;
using starcom::ccsds::encodeType2TimeDistSpdu;
using starcom::ccsds::kMacTimeBufferCap;
using starcom::ccsds::kType2TimeDistDataOctets;
using starcom::ccsds::kType2TimeDistWireOctets;
using starcom::ccsds::macLastRxTimeDistribution;
using starcom::ccsds::macOnTimeDistributionReceived;
using starcom::ccsds::macOnTimeSampleDirective;
using starcom::ccsds::macPollReceiveTimeTag;
using starcom::ccsds::macPollSentTimeTag;
using starcom::ccsds::macQueueTimeDistribution;
using starcom::ccsds::macRecordEgressTimeTag;
using starcom::ccsds::macRecordIngressTimeTag;
using starcom::ccsds::macRequestTimeSample;
using starcom::ccsds::macSetContinuousTimeTag;
using starcom::ccsds::macTimeTaggingActive;
using starcom::ccsds::MacTimeTag;
using starcom::ccsds::pFrameHasMacSpdu;
using starcom::ccsds::TimeDistSpdu;
using starcom::ccsds::TimeDistType;
using starcom::ccsds::decodeSetControl;
using starcom::ccsds::decodeSetPhy;
using starcom::ccsds::decodeSetPlExt;
using starcom::ccsds::decodeSetVr;
using starcom::ccsds::encodeSetControl;
using starcom::ccsds::encodeSetPhy;
using starcom::ccsds::encodeSetPlExt;
using starcom::ccsds::encodeSetVr;
using starcom::ccsds::decodePlcw;
using starcom::ccsds::encodePlcw;
using starcom::ccsds::encodeType1Spdus;
using starcom::ccsds::kPhyEncodingBypass;
using starcom::ccsds::kPhyEncodingConv;
using starcom::ccsds::kPhyEncodingLdpc;
using starcom::ccsds::kPhyModCoherent;
using starcom::ccsds::kPhyModNonCoherent;
using starcom::ccsds::kPhyRateInvalid;
using starcom::ccsds::decodePhyDataRateBps;
using starcom::ccsds::encodePhyDataRate;
using starcom::ccsds::phyCodedSymbolRate;
using starcom::ccsds::phyDataRateFromCodedSymbolRate;
using starcom::ccsds::phyDataRateMatchesModulation;
using starcom::ccsds::macMaxFrameLength;
using starcom::ccsds::macSetMaxFrameLength;
using starcom::ccsds::kMacSpduWireCap;
using starcom::ccsds::kSetControlDirectiveType;
using starcom::ccsds::kSetPlExtDirectiveType;
using starcom::ccsds::kSetRxDirectiveType;
using starcom::ccsds::kSetTxDirectiveType;
using starcom::ccsds::farmPReport;
using starcom::ccsds::FopPState;
using starcom::ccsds::kSetVrDirectiveType;
using starcom::ccsds::macDriveSetVr;
using starcom::ccsds::macFifoSource;
using starcom::ccsds::macCopySpdu;
using starcom::ccsds::CoppSysVars;
using starcom::ccsds::macInit;
using starcom::ccsds::macNeedPlcw;
using starcom::ccsds::macNeedStatusReport;
using starcom::ccsds::macSetNeedPlcw;
using starcom::ccsds::macSetNeedStatusReport;
using starcom::ccsds::macLoadPendingCommValue;
using starcom::ccsds::macLocalCommChange;
using starcom::ccsds::macLocalNoMoreData;
using starcom::ccsds::macOnFifoEmpty;
using starcom::ccsds::macOnRnmd;
using starcom::ccsds::macOnHailReceived;
using starcom::ccsds::macOnNoFramesPending;
using starcom::ccsds::macOnPlcw;
using starcom::ccsds::macOnRemoteCommChange;
using starcom::ccsds::macOnSetVrDirective;
using starcom::ccsds::macOnToken;
using starcom::ccsds::macOnValidFrame;
using starcom::ccsds::macPhy;
using starcom::ccsds::macPollNotify;
using starcom::ccsds::macSetCarrierAcquired;
using starcom::ccsds::macSetChartDispatch;
using starcom::ccsds::macSetDuplex;
using starcom::ccsds::macSetInitializeMode;
using starcom::ccsds::macSetMode;
using starcom::ccsds::macTick;
using starcom::ccsds::MacChartEvent;
using starcom::ccsds::MacChartOutcome;
using starcom::ccsds::MacCommValue;
using starcom::ccsds::MacControlParams;
using starcom::ccsds::MacDuplex;
using starcom::ccsds::MacPhyParams;
using starcom::ccsds::MacPlExt;
using starcom::ccsds::spduDirectiveType;
using starcom::ccsds::MacFifoSource;
using starcom::ccsds::MacMib;
using starcom::ccsds::MacMode;
using starcom::ccsds::MacNotify;
using starcom::ccsds::MacSession;
using starcom::ccsds::MacState;
using starcom::ccsds::nextSpdu;
using starcom::ccsds::Pcid;
using starcom::ccsds::Plcw16;
using starcom::ccsds::PortId;
using starcom::ccsds::Scid;
using starcom::ccsds::SpduKind;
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

void drainNotifies(MacSession& s)
{
  while (macPollNotify(s) != MacNotify::none)
  {
  }
}

// A MAC with no COP-P endpoint still reads NEED_PLCW / NEED_STATUS_REPORT (E39, table 6-14). The test owns the
// one copy: slot 0 for s, 1 for a, 2 for b, 3 for t. Each call resets the slot to the initial values (both true).
CoppSysVars& noEndpointSys(std::size_t slot)
{
  static std::array<CoppSysVars, 4> vars{};
  vars[slot] = CoppSysVars{};
  return vars[slot];
}

MacMib test_mib()
{
  MacMib m{};
  m.carrier_only_duration = 2;
  m.acquisition_idle_duration = 2;
  m.tail_idle_duration = 2;
  m.hail_wait_duration = 3;
  m.drop_carrier_duration = 2;
  m.carrier_loss_timer_duration = 4;
  m.persistence_wait_time = 2;
  m.send_duration = 5;
  m.receive_duration = 5;
  m.resync_waiting_period = 2;
  m.resync_lifetime = 20;
  m.local_scid = Scid{1};
  m.local_pcid = Pcid{0};
  return m;
}

void test_set_vr_codec()
{
  std::array<std::byte, 2> buf{};
  auto n = encodeSetVr(buf, 0x2A, Pcid{0});
  CHECK(n.has_value());
  CHECK(*n == 2);
  CHECK(static_cast<unsigned>(buf[0]) == 0x2A);
  CHECK(static_cast<unsigned>(buf[1]) == kSetVrDirectiveType);
  auto fsn = decodeSetVr(buf, nullptr);
  CHECK(fsn.has_value());
  CHECK(*fsn == 0x2A);
  std::array<std::byte, 1> tiny{};
  CHECK(!encodeSetVr(tiny, 0, Pcid{0}).has_value());
}

void test_s1_initialize()
{
  MacSession s{};
  CoppEndpoint e{};
  CoppMib cm{};
  coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::full, &e);
  CHECK(s.state == MacState::s1);
  CHECK(s.mode == MacMode::inactive);
  CHECK(!macPhy(s).receive);
  CHECK(!macPhy(s).transmit);
  CHECK(s.ss == 0);
  CHECK(!s.persistence);
  macSetInitializeMode(s, 10);
  CHECK(s.state == MacState::s1);
  CHECK(e.farm.v_r == 0);
  CHECK(e.fop.state == FopPState::s1_active);
}

void test_full_hail_tables()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  CHECK(s.state == MacState::s2);
  CHECK(macPhy(s).receive);
  CHECK(!macPhy(s).transmit);

  macInit(s, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  CHECK(s.state == MacState::s31);
  CHECK(s.ss == 1);
  CHECK(s.persistence);
  CHECK(macPhy(s).transmit);
  CHECK(!macPhy(s).modulation);
  CHECK(macFifoSource(s) == MacFifoSource::carrier_only);

  macTick(s, 2);
  CHECK(s.state == MacState::s32);
  CHECK(s.modulation);
  macTick(s, 4);
  CHECK(s.state == MacState::s33);
  CHECK(s.ss == 3);
  CHECK(s.mac_frame_pending);
  macOnFifoEmpty(s, 4);
  CHECK(s.state == MacState::s34);
  macTick(s, 6);
  CHECK(s.state == MacState::s35);
  CHECK(!s.transmit_on);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s41);
  CHECK(!s.persistence);
  CHECK(macPollNotify(s) == MacNotify::hail_ok);
  macTick(s, 8);
  CHECK(s.state == MacState::s42);
  macTick(s, 10);
  CHECK(s.state == MacState::s40);
  CHECK(s.ss == 0);
}

void test_full_responder_hail()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  CHECK(s.state == MacState::s41);
  CHECK(macNeedPlcw(s));
}

void test_half_and_simplex()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  CHECK(s.state == MacState::s11);
  CHECK(!macPhy(s).receive);
  CHECK(macPhy(s).transmit);
  macTick(s, 2);
  CHECK(s.state == MacState::s12);
  macTick(s, 4);
  CHECK(s.state == MacState::s13);
  macOnFifoEmpty(s, 4);
  CHECK(s.state == MacState::s14);
  CHECK(!s.mac_frame_pending);
  CHECK(s.mac_queue_len == 0);
  macTick(s, 6);
  CHECK(s.state == MacState::s36);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  CHECK(macPhy(s).receive);
  CHECK(!macPhy(s).transmit);

  macInit(s, test_mib(), MacDuplex::simplex_transmit, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::active, 0);
  CHECK(s.state == MacState::s71);
  CHECK(s.duplex == MacDuplex::simplex_transmit);
  macSetMode(s, MacMode::inactive, 1);
  CHECK(s.state == MacState::s1);

  macInit(s, test_mib(), MacDuplex::simplex_receive, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::active, 0);
  CHECK(s.state == MacState::s72);
  CHECK(macPhy(s).receive);
  CHECK(!macPhy(s).transmit);
}

void test_set_duplex_s1_only()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetDuplex(s, MacDuplex::half);
  CHECK(s.duplex == MacDuplex::half);
  macSetMode(s, MacMode::connecting_t, 0);
  macSetDuplex(s, MacDuplex::full);
  CHECK(s.duplex == MacDuplex::half);
}

void test_set_vr_persistent()
{
  MacSession s{};
  CoppEndpoint e{};
  CoppMib cm{};
  cm.resync_local = true;
  coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::full, &e);
  e.fop.nn_r = 7;
  e.fop.v_s = 7;  // note 5c: N(R) > V(S) is invalid
  e.fop.vv_s = 7;
  e.fop.resync = true;
  e.fop.state = FopPState::s2_resync;
  macDriveSetVr(s, 0);
  CHECK(s.persistence);
  CHECK(s.mac_frame_pending);
  CHECK(s.mac_queue_len == 2);
  CHECK(static_cast<unsigned>(s.mac_queue[0]) == 7);
  CHECK(static_cast<unsigned>(s.mac_queue[1]) == kSetVrDirectiveType);

  Plcw16 w = farmPReport(e.farm, Pcid{0});
  w.report_value = 7;
  w.retransmit = false;
  macOnPlcw(s, w, true, 1);
  CHECK(!e.fop.resync);
  CHECK(e.fop.state == FopPState::s1_active);
  CHECK(macPollNotify(s) == MacNotify::resync_ok);
  CHECK(!s.persistence);
}

// NEED_PLCW is one variable (211.0-B-6 7.2.2 h, 6.2.3.6). A MAC event that sets it is seen by COP-P:
// coppBytesToSend then sends the PLCW and clears the same flag the MAC reads.
void test_mac_event_need_plcw_seen_by_copp()
{
  MacSession s{};
  CoppEndpoint e{};
  CoppMib cm{};
  coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::half, &e);
  CHECK(s.sys == &e.sys);
  std::array<std::byte, 256> wire{};
  // test stand-in for selection, PLCW first; not the 4.1.3.3 order
  CHECK(coppBytesToSend(e, wire, CoppOutput::plcw).has_value());  // the owed PLCW goes out and clears NEED_PLCW
  CHECK(!e.sys.need_plcw);
  CHECK(!macNeedPlcw(s));
  macSetMode(s, MacMode::connecting_l, 0);  // half duplex: sets NEED_PLCW
  CHECK(e.sys.need_plcw);
  CHECK(macNeedPlcw(s));
  // test stand-in for selection, PLCW first; not the 4.1.3.3 order
  const auto n = coppBytesToSend(e, wire, CoppOutput::plcw);  // COP-P sees it and sends a PLCW
  CHECK(n.has_value() && *n > 0U);
  CHECK(!e.sys.need_plcw);
  CHECK(!macNeedPlcw(s));
}

// 211.0-B-6 7.2.3.2.2: one SET V(R) when SE4 sets Resync, a repeat only at
// Resync_Waiting_Period. Once the directive is on the air (S50, FIFO empty)
// MAC_FRAME_PENDING is false, so the token can pass and the Resync_Response
// can come back. The activity also ends when the PLCW reaches COP-P directly.
void test_set_vr_once_then_response()
{
  MacSession s{};
  CoppEndpoint e{};
  CoppMib cm{};
  cm.resync_local = true;
  coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  MacMib mm = test_mib();
  mm.resync_waiting_period = 100;
  mm.resync_lifetime = 1000;
  macInit(s, mm, MacDuplex::half, &e);
  e.fop.nn_r = 7;
  e.fop.v_s = 7;
  e.fop.vv_s = 7;
  e.fop.resync = true;
  e.fop.state = FopPState::s2_resync;
  macDriveSetVr(s, 0);
  CHECK(s.mac_frame_pending);
  CHECK(s.mac_queue_len == 2);
  CHECK(s.resync_wait_left == 100);
  CHECK(s.resync_life_left == 1000);

  s.state = MacState::s50;
  s.y = 0;
  macOnFifoEmpty(s, 1);
  CHECK(!s.mac_frame_pending);
  CHECK(s.mac_queue_len == 0);
  CHECK(s.persistence);
  macDriveSetVr(s, 2);
  CHECK(!s.mac_frame_pending);  // no repeat before Resync_Waiting_Period

  Plcw16 w = farmPReport(e.farm, Pcid{0});
  w.report_value = 7;
  w.retransmit = false;
  coppOnPlcw(e, w, true);
  CHECK(!e.fop.resync);
  macDriveSetVr(s, 3);
  CHECK(!s.persistence);
  CHECK(!s.resync_running);
  CHECK(s.resync_life_left == 0);
  CHECK(macPollNotify(s) == MacNotify::resync_ok);
}

// 211.0-B-6 4.2.2.6.3 and 4.2.2.5.5: a frame leaves the queue when it is sent, and ending an activity only sends the
// notice and sets PERSISTENCE false. A directive queued ahead of or behind the SET V(R) survives the end of the
// resync, by the Resync_Response and by a send.
void test_resync_end_keeps_other_directives()
{
  for (int ahead = 0; ahead < 2; ++ahead)
  {
    MacSession s{};
    CoppEndpoint e{};
    CoppMib cm{};
    cm.resync_local = true;
    coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
    macInit(s, test_mib(), MacDuplex::half, &e);
    e.fop.nn_r = 7;
    e.fop.v_s = 7;
    e.fop.vv_s = 7;
    e.fop.resync = true;
    e.fop.state = FopPState::s2_resync;
    if (ahead != 0)
    {
      s.mac_queue[0] = std::byte{0x55};
      s.mac_queue[1] = std::byte{0x66};
      s.mac_queue_len = 2;
      s.mac_frame_pending = true;
    }
    macDriveSetVr(s, 0);
    if (ahead == 0)
    {
      s.mac_queue[2] = std::byte{0x55};
      s.mac_queue[3] = std::byte{0x66};
      s.mac_queue_len = 4;
    }
    CHECK(s.mac_queue_len == 4);

    Plcw16 w = farmPReport(e.farm, Pcid{0});
    w.report_value = 7;
    w.retransmit = false;
    macOnPlcw(s, w, true, 1);
    CHECK(!e.fop.resync);
    CHECK(!s.persistence);
    CHECK(macPollNotify(s) == MacNotify::resync_ok);
    CHECK(s.mac_queue_len == 2);
    CHECK(s.mac_queue[0] == std::byte{0x55});
    CHECK(s.mac_queue[1] == std::byte{0x66});
    CHECK(s.mac_frame_pending);
  }
  // The send path: only the SET V(R) frame is dequeued.
  MacSession s{};
  CoppEndpoint e{};
  CoppMib cm{};
  cm.resync_local = true;
  coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::half, &e);
  e.fop.resync = true;
  e.fop.state = FopPState::s2_resync;
  s.mac_queue[0] = std::byte{0x55};
  s.mac_queue[1] = std::byte{0x66};
  s.mac_queue_len = 2;
  s.mac_frame_pending = true;
  macDriveSetVr(s, 0);
  s.state = MacState::s50;
  s.y = 0;
  macOnFifoEmpty(s, 1);
  CHECK(s.mac_queue_len == 2);
  CHECK(s.mac_queue[0] == std::byte{0x55});
  CHECK(s.persistence);
  CHECK(s.mac_frame_pending);
}

void test_inbound_set_vr()
{
  MacSession s{};
  CoppEndpoint e{};
  CoppMib cm{};
  coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::full, &e);
  macOnSetVrDirective(s, 42);
  CHECK(e.farm.v_r == 42);
  CHECK(!e.farm.r_s);
  CHECK(e.sys.need_plcw);
}

// A Version-3 P-frame PLTU to SCID 2 that carries data (211.0-B-6 3.2.2.3, 211.2-B-3 3.2).
std::size_t p_frame_to_scid2(std::span<const std::byte> data, std::span<std::byte> wire)
{
  V3Fields hdr{};
  hdr.p_frame = true;
  hdr.qos_expedited = true;
  hdr.pcid = Pcid{0};
  hdr.scid = Scid{2};
  hdr.destination = true;
  std::array<std::byte, 64> frame{};
  const auto vn = encodeV3(frame, hdr, data);
  if (!vn)
  {
    return 0;
  }
  const auto pn = encodePltu(wire, std::span<const std::byte>(frame.data(), *vn));
  return pn ? *pn : 0;
}

// SET V(R) on the air (211.0-B-6 B1.5) for every SEQ_CTRL_FSN. The SPDU starts
// with Format ID '0' (book bit 0, 3.2.4.4.1), and the far FARM-P takes the
// value (RE2) without its FOP-P reading a PLCW. Sent as a bare directive,
// FSN 128-191 puts '10' in book bits 0-1, which is the PLCW pattern
// (3.2.4.3.1), so a receiver that reads the Format ID first would take it as
// a PLCW.
void test_set_vr_on_air_round_trip()
{
  for (unsigned v = 0; v < 256U; ++v)
  {
    const auto fsn = static_cast<std::uint8_t>(v);
    MacSession s{};
    CoppEndpoint e{};
    CoppMib cm{};
    cm.resync_local = true;
    coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
    macInit(s, test_mib(), MacDuplex::full, &e);
    e.fop.nn_r = fsn;
    e.fop.resync = true;
    e.fop.state = FopPState::s2_resync;
    macDriveSetVr(s, 0);
    std::array<std::byte, 16> spdu{};
    const auto sn = macCopySpdu(s, spdu);
    CHECK(sn.has_value() && *sn > 0U);
    if (!sn.has_value() || *sn == 0U)
    {
      continue;
    }
    CHECK((std::to_integer<unsigned>(spdu[0]) & 0x80U) == 0U);
    std::array<std::byte, 128> wire{};
    const auto wn = p_frame_to_scid2(std::span<const std::byte>(spdu.data(), *sn), wire);
    CHECK(wn > 0U);
    CoppEndpoint far{};
    coppInit(far, CoppMib{}, Pcid{0}, Scid{2}, Scid{1}, PortId{0});
    far.farm.v_r = static_cast<std::uint8_t>(fsn + 17U);
    far.sys.need_plcw = false;
    far.fop.v_s = 9;
    far.fop.vv_s = 9;
    far.fop.n_r = 9;
    far.fop.nn_r = 9;
    coppReceiveBytes(far, std::span<const std::byte>(wire.data(), wn));
    CHECK(far.farm.v_r == fsn);
    CHECK(far.sys.need_plcw);
    CHECK(far.fop.nn_r == 9);
    CHECK(far.fop.v_s == 9);
    CHECK(far.fop.state == FopPState::s1_active);
  }
}

// A COP-P endpoint mid-session: frame 3 sent and not acknowledged (V(S) = 4,
// NN(R) = 3, one frame on the Sent queue), FARM-P V(R) = 5.
void copp_mid_session(MacSession& s, CoppEndpoint& e, CoppMib const& cm)
{
  coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::half, &e);
  e.fop.v_s = 4;
  e.fop.vv_s = 4;
  e.fop.nn_r = 3;
  e.fop.n_r = 3;
  e.fop.sent[0] = 3;
  e.fop.sent_n = 1;
  e.farm.v_r = 5;
  e.sys.need_plcw = false;
}

Plcw16 plcw_reporting(CoppEndpoint const& e, std::uint8_t n_r, bool retransmit)
{
  Plcw16 w = farmPReport(e.farm, Pcid{0});
  w.report_value = n_r;
  w.retransmit = retransmit;
  return w;
}

// Ruling PA5: N(R) < NN(R) ('Invalid N(R)-too small', 211.0-B-6 7.2.3.3
// note 5 b) means the far FARM-P ran RE0, a new session. With Synch_Timeout 0
// this end starts one too: FOP-P Initialize (7.2.3.1.1) and FARM-P RE0
// (7.3.1).
void test_plcw_too_small_starts_new_session()
{
  for (const bool resync_local : {true, false})
  {
    MacSession s{};
    CoppEndpoint e{};
    CoppMib cm{};
    cm.resync_local = resync_local;
    copp_mid_session(s, e, cm);
    macOnPlcw(s, plcw_reporting(e, 0, false), true, 1);
    CHECK(e.fop.v_s == 0);
    CHECK(e.fop.vv_s == 0);
    CHECK(e.fop.nn_r == 0);
    CHECK(e.fop.sent_n == 0);
    CHECK(e.fop.state == FopPState::s1_active);
    CHECK(!e.fop.resync);
    CHECK(e.farm.v_r == 0);
    CHECK(!e.farm.r_s);
    CHECK(e.sys.need_plcw);
  }
}

// The same PLCW with R(R) set (the new far FARM-P saw a gap) still starts the
// new session; then the PLCW is note 5 d and changes nothing more.
void test_plcw_too_small_retransmit_starts_new_session()
{
  MacSession s{};
  CoppEndpoint e{};
  copp_mid_session(s, e, CoppMib{});
  macOnPlcw(s, plcw_reporting(e, 0, true), true, 1);
  CHECK(e.fop.v_s == 0);
  CHECK(e.fop.nn_r == 0);
  CHECK(e.farm.v_r == 0);
}

// Not PA5: a valid PLCW, 'too large' (note 5 c), a bad format, a running
// SET V(R) activity, or Synch_Timeout > 0 (SE4 recovers) keep the counters.
void test_plcw_keeps_counters_unless_too_small()
{
  struct Case
  {
    std::uint8_t n_r;
    bool format_ok;
    bool resync;
    Tick synch_timeout;
  };
  const Case cases[] = {
      {3, true, false, 0},   // valid: N(R) = NN(R)
      {5, true, false, 0},   // note 5 c: N(R) > V(S)
      {0, false, false, 0},  // note 5 a: not a PLCW
      {0, true, true, 0},    // this FOP-P runs SET V(R)
      {0, true, false, 50},  // the book SE3/SE4 path is on
  };
  for (Case const& c : cases)
  {
    MacSession s{};
    CoppEndpoint e{};
    CoppMib cm{};
    cm.synch_timeout = c.synch_timeout;
    copp_mid_session(s, e, cm);
    e.fop.resync = c.resync;
    macOnPlcw(s, plcw_reporting(e, c.n_r, false), c.format_ok, 1);
    CHECK(e.fop.v_s == 4);
    CHECK(e.fop.nn_r == 3);
    CHECK(e.fop.sent_n == 1);
    CHECK(e.farm.v_r == 5);
  }
}

void test_carrier_loss_caller()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  macTick(s, 8);
  macTick(s, 10);
  CHECK(s.state == MacState::s40);
  macSetCarrierAcquired(s, true, 10);
  macSetCarrierAcquired(s, false, 11);
  macTick(s, 15);
  CHECK(s.state == MacState::s80);
}

void test_annex_b_codecs()
{
  MacPhyParams tx{};
  tx.encoding = kPhyEncodingBypass;
  tx.mode = 1;
  tx.modulation = 1;
  std::array<std::byte, 2> buf{};
  auto n = encodeSetPhy(buf, tx, true);
  CHECK(n.has_value());
  CHECK(*n == 2);
  CHECK(spduDirectiveType(buf) == kSetTxDirectiveType);
  bool is_tx = false;
  auto back = decodeSetPhy(buf, &is_tx);
  CHECK(back.has_value());
  CHECK(is_tx);
  CHECK(back->encoding == kPhyEncodingBypass);
  CHECK(back->mode == 1);

  n = encodeSetPhy(buf, tx, false);
  CHECK(n.has_value());
  CHECK(spduDirectiveType(buf) == kSetRxDirectiveType);
  back = decodeSetPhy(buf, &is_tx);
  CHECK(back.has_value());
  CHECK(!is_tx);

  MacControlParams ctl{};
  ctl.pass = true;
  n = encodeSetControl(buf, ctl);
  CHECK(n.has_value());
  CHECK(spduDirectiveType(buf) == kSetControlDirectiveType);
  auto cback = decodeSetControl(buf);
  CHECK(cback.has_value());
  CHECK(cback->pass);
  CHECK(!cback->rnmd);

  MacPlExt pl{};
  pl.rate_table = true;
  n = encodeSetPlExt(buf, pl);
  CHECK(n.has_value());
  CHECK(spduDirectiveType(buf) == kSetPlExtDirectiveType);
  auto pback = decodeSetPlExt(buf);
  CHECK(pback.has_value());
  CHECK(pback->rate_table);
}

void test_half_hail_octets()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  CHECK(s.state == MacState::s13);
  CHECK(s.mac_frame_pending);
  CHECK(s.mac_queue_len == 4);
  CHECK(spduDirectiveType(std::span<const std::byte>(s.mac_queue.data(), 2)) ==
        kSetTxDirectiveType);
  CHECK(spduDirectiveType(std::span<const std::byte>(s.mac_queue.data() + 2, 2)) ==
        kSetRxDirectiveType);
  std::array<std::byte, 16> copy{};
  auto n = macCopySpdu(s, copy);
  CHECK(n.has_value());
  // 211.0-B-6 3.2.4.2.2 and 3.2.4.4.2: the hail is one Type 1 variable-length
  // SPDU, a one-octet header and then the two 16-bit directives. The old value
  // 4 encoded the project's headerless deviation, not the book (Duke,
  // 2026-11-28: 5 is book-correct).
  // Header: Format ID '0' (bit 0), SPDU Type '000' (bits 1-3), Data Field
  // Length 4 (bits 4-7, '0100', the real count, not length minus one):
  // 0000 0100 = 0x04.
  // test_mib() hails with the MacPhyParams defaults: mode '001' (Proximity-1),
  // data rate '0000', modulation '1', encoding '10' (bypass), frequency '000'.
  // SET TRANSMITTER (B1.2, figure B-2), bits 0-15 in sending order (1.5.3):
  //   bits 0-7  = 001 0000 1      = 0010 0001 = 0x21
  //   bits 8-15 = 10 000 000(TX)  = 1000 0000 = 0x80
  // SET RECEIVER (B1.4): the same fields, Directive Type '010':
  //   bits 8-15 = 10 000 010      = 1000 0010 = 0x82
  CHECK(*n == 5);
  CHECK(std::to_integer<unsigned>(copy[0]) == 0x04U);
  CHECK(std::to_integer<unsigned>(copy[1]) == 0x21U);
  CHECK(std::to_integer<unsigned>(copy[2]) == 0x80U);
  CHECK(std::to_integer<unsigned>(copy[3]) == 0x21U);
  CHECK(std::to_integer<unsigned>(copy[4]) == 0x82U);
}

bool octetsAre(std::span<const std::byte> got, unsigned o0, unsigned o1)
{
  return got.size() >= 2 && std::to_integer<unsigned>(got[0]) == o0 &&
         std::to_integer<unsigned>(got[1]) == o1;
}

// On-air octets of every Annex B directive the stack sends, the PLCW and the
// SPDU header, against octets derived by hand from the book field layouts.
// 211.0-B-6 1.5.3: bit 0 is the first bit sent and, in a value, the most
// significant bit; octet 0 is sent first. So in a 16-bit object octet 0 holds
// bits 0-7 and octet 1 bits 8-15, bit k of an octet at 0x80 >> k, and a field
// holds its value MSB first. Each field below has a value that differs from
// its bit-reversed value, so a packer that numbers bits from the LSB fails.
// test_book_octets_set_phy, _set_control, _set_pl_ext and _set_vr_plcw_header.
void test_book_octets_set_phy()
{
  std::array<std::byte, 2> buf{};
  // SET TRANSMITTER PARAMETERS (B1.2, figure B-2): mode 0-2 '101', data rate
  // 3-6 '1100' (16 kb/s, B1.2.6.3), modulation 7 '0', encoding 8-9 '01',
  // frequency 10-12 '110', Directive Type 13-15 '000'.
  //   bits 0-7  = 101 1100 0 = 1011 1000 = 0xB8
  //   bits 8-15 = 01 110 000 = 0111 0000 = 0x70
  MacPhyParams phy{};
  phy.mode = 0x05;
  phy.data_rate = 0x0C;
  phy.modulation = 0;
  phy.encoding = 0x01;
  phy.frequency = 0x06;
  CHECK(encodeSetPhy(buf, phy, true).has_value());
  CHECK(octetsAre(buf, 0xB8U, 0x70U));
  CHECK(spduDirectiveType(buf) == kSetTxDirectiveType);
  bool is_tx = false;
  auto back = decodeSetPhy(buf, &is_tx);
  CHECK(back.has_value() && is_tx);
  CHECK(back.has_value() && back->mode == 0x05 && back->data_rate == 0x0C &&
        back->modulation == 0 && back->encoding == 0x01 && back->frequency == 0x06);
  // SET RECEIVER PARAMETERS (B1.4): the same fields, Directive Type '010'.
  //   bits 8-15 = 01 110 010 = 0111 0010 = 0x72
  CHECK(encodeSetPhy(buf, phy, false).has_value());
  CHECK(octetsAre(buf, 0xB8U, 0x72U));
  CHECK(spduDirectiveType(buf) == kSetRxDirectiveType);
  back = decodeSetPhy(buf, &is_tx);
  CHECK(back.has_value() && !is_tx && back->frequency == 0x06);
}

void test_book_octets_set_control()
{
  std::array<std::byte, 2> buf{};
  // SET CONTROL PARAMETERS (B1.3, figure B-3): Time Sample 0-5 '100101',
  // Duplex 6-8 '010' (half, B1.3.6), Reserved 9-10 '00', Remote No More Data
  // 11 '1', Token 12 '1', Directive Type 13-15 '001'.
  //   bits 0-7  = 100101 01    = 1001 0101 = 0x95
  //   bits 8-15 = 0 00 1 1 001 = 0001 1001 = 0x19
  MacControlParams ctl{};
  ctl.time_sample = 0x25;
  ctl.duplex = 0x02;
  ctl.rnmd = true;
  ctl.pass = true;
  CHECK(encodeSetControl(buf, ctl).has_value());
  CHECK(octetsAre(buf, 0x95U, 0x19U));
  auto cback = decodeSetControl(buf);
  CHECK(cback.has_value() && cback->time_sample == 0x25 && cback->duplex == 0x02 &&
        cback->rnmd && cback->pass);
  // The token alone (what the half-duplex MAC sends): Token '1', Directive
  // Type '001'. bits 0-7 all '0'; bits 8-15 = 0 00 0 1 001 = 0x09.
  CHECK(encodeSetControl(buf, MacControlParams{.time_sample = 0, .duplex = 0, .rnmd = false, .pass = true})
            .has_value());
  CHECK(octetsAre(buf, 0x00U, 0x09U));
}

void test_book_octets_set_pl_ext()
{
  std::array<std::byte, 2> buf{};
  // SET PL EXTENSIONS (B1.7, figure B-7): direction 0 '1', frequency table 1
  // '0', rate table 2 '1', carrier modulation 3-4 '10', data modulation 5-6
  // '01', mode select 7-8 '11', scrambler 9-10 '10', differential encoding 11
  // '0', R-S code 12 '1', Directive Type 13-15 '110'.
  //   bits 0-7  = 1 0 1 10 01 1   = 1011 0011 = 0xB3
  //   bits 8-15 = 1 10 0 1 110    = 1100 1110 = 0xCE
  MacPlExt pl{};
  pl.direction = true;
  pl.freq_table = false;
  pl.rate_table = true;
  pl.carrier_mod = 0x02;
  pl.data_mod = 0x01;
  pl.mode_select = 0x03;
  pl.scrambler = 0x02;
  pl.diff_mark = false;
  pl.rs_code = true;
  CHECK(encodeSetPlExt(buf, pl).has_value());
  CHECK(octetsAre(buf, 0xB3U, 0xCEU));
  CHECK(spduDirectiveType(buf) == kSetPlExtDirectiveType);
  auto pback = decodeSetPlExt(buf);
  CHECK(pback.has_value() && pback->direction && !pback->freq_table && pback->rate_table &&
        pback->carrier_mod == 0x02 && pback->data_mod == 0x01 && pback->mode_select == 0x03 &&
        pback->scrambler == 0x02 && !pback->diff_mark && pback->rs_code);
}

void test_book_octets_set_vr_plcw_header()
{
  std::array<std::byte, 2> buf{};
  // SET V(R) (B1.5, figure B-5): SEQ_CTRL_FSN 0-7 = 0xA5 '1010 0101' MSB
  // first, Reserved 8-12 '00000', Directive Type 13-15 '011'.
  //   bits 0-7 = 0xA5; bits 8-15 = 00000 011 = 0x03
  CHECK(encodeSetVr(buf, 0xA5, Pcid{0}).has_value());
  CHECK(octetsAre(buf, 0xA5U, 0x03U));
  auto fsn = decodeSetVr(buf, nullptr);
  CHECK(fsn.has_value() && *fsn == 0xA5);

  // PLCW (3.2.4.3.2, figure 3-5): Format ID 0 '1', Type Identifier 1 '0',
  // Retransmit 2 '1', PCID 3 '1', spare 4 '0', Expedited Frame Counter 5-7
  // '101', Report Value 8-15 = 0xA5.
  //   bits 0-7 = 1 0 1 1 0 101 = 1011 0101 = 0xB5; bits 8-15 = 0xA5
  Plcw16 w{};
  w.retransmit = true;
  w.pcid = Pcid{1};
  w.expedited_counter = 0x05;
  w.report_value = 0xA5;
  CHECK(encodePlcw(buf, w).has_value());
  CHECK(octetsAre(buf, 0xB5U, 0xA5U));
  // Counter '011' with the flags off: 1 0 0 0 0 011 = 1000 0011 = 0x83.
  w.retransmit = false;
  w.pcid = Pcid{0};
  w.expedited_counter = 0x03;
  CHECK(encodePlcw(buf, w).has_value());
  CHECK(octetsAre(buf, 0x83U, 0xA5U));
  auto wback = decodePlcw(buf);
  CHECK(wback.has_value() && !wback->retransmit && wback->expedited_counter == 0x03 &&
        wback->report_value == 0xA5);

  // Type 1 SPDU header (3.2.4.2.2) for seven directives: Format ID '0', Type
  // '000', Data Field Length 14 '1110': 0000 1110 = 0x0E.
  std::array<std::byte, 14> seven{};
  std::array<std::byte, 15> spdu{};
  const auto sn = encodeType1Spdus(spdu, seven);
  CHECK(sn.has_value() && *sn == 15U);
  CHECK(std::to_integer<unsigned>(spdu[0]) == 0x0EU);
}

void test_half_e48_e49_carrier()
{
  // 211.0 table 6-12: E49 token swap; E48 missed-token backup; E44
  // sender-overran only while CARRIER_ACQUIRED (6.5.2) is still true.
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  CHECK(s.state == MacState::s36);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  CHECK(s.mac_queue_len == 0);
  macOnToken(s, 7);
  CHECK(s.state == MacState::s51);  // E49

  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  macSetCarrierAcquired(s, false, 6);
  macTick(s, 11);  // receive_duration = 5
  CHECK(s.state == MacState::s51);  // E48

  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  drainNotifies(s);
  macSetCarrierAcquired(s, true, 6);
  macTick(s, 11);
  CHECK(s.state == MacState::s60);  // E44
  CHECK(macPollNotify(s) == MacNotify::sender_overran);
}

void test_half_e42_tail_e50_counts_miss()
{
  // 211.0 table 6-10 E42 is the tail only. Annex C counts S62->E50.
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  macTick(s, 3);
  macTick(s, 5);
  macTick(s, 10);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, 15);
  CHECK(s.state == MacState::s56);
  CHECK(s.token_fail_n == 0);
  macOnFifoEmpty(s, 15);
  CHECK(s.state == MacState::s58);
  CHECK(s.token_fail_n == 0);
  macTick(s, 17);
  CHECK(s.state == MacState::s62);
  macTick(s, 22);
  CHECK(s.state == MacState::s51);
  CHECK(s.token_fail_n == 1);
}

void test_half_e83_rehail()
{
  MacMib mb = test_mib();
  mb.maximum_failed_token_passes = 2;
  mb.drop_carrier_duration = 2;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  drainNotifies(s);
  s.role = starcom::ccsds::MacRole::caller;
  s.token_fail_n = 2;
  macSetCarrierAcquired(s, false, 6);
  macTick(s, 11);  // E48 S51
  CHECK(s.state == MacState::s51);
  macTick(s, 13);
  macTick(s, 15);
  CHECK(s.state == MacState::s50);
  macTick(s, 20);  // E83 not E38
  CHECK(s.state == MacState::s80);
  CHECK(macPollNotify(s) == MacNotify::token_pass_limit);
  macTick(s, 22);  // E84
  CHECK(s.state == MacState::s11);
  CHECK(s.mode == MacMode::connecting_t);
}

void test_half_e83_responder_listens()
{
  MacMib mb = test_mib();
  mb.maximum_failed_token_passes = 2;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  CHECK(s.state == MacState::s51);
  CHECK(s.role == starcom::ccsds::MacRole::responder);
  macTick(s, 3);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  drainNotifies(s);
  s.token_fail_n = 2;
  macTick(s, 10);
  CHECK(s.state == MacState::s2);
  CHECK(s.mode == MacMode::connecting_l);
  CHECK(!s.transmit_on);
  CHECK(macPollNotify(s) == MacNotify::token_pass_limit);  // PA4
}

void test_half_rehail_while_active()
{
  // J26 removed (Step 3b): an active half-duplex responder in S50 stays in
  // S50 when macOnHailReceived is called; it only enters S51 via E30 in S2
  // (after PA4 or E85).
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  CHECK(s.state == MacState::s51);
  macTick(s, 3);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  CHECK(s.role == starcom::ccsds::MacRole::responder);
  CHECK(s.mode == MacMode::active);
  (void)macPollNotify(s);
  macOnHailReceived(s, 6);
  CHECK(s.state == MacState::s50);
  CHECK(s.mode == MacMode::active);
  CHECK(macPollNotify(s) == MacNotify::none);
}

// COP-P values of an old session: the far end has sent 3 sequence-controlled
// frames here and this end 2 there, all acknowledged.
void copp_old_session(CoppEndpoint& e)
{
  e.farm.v_r = 3;
  e.farm.expedited_frame_counter = 2;
  e.fop.v_s = 2;
  e.fop.vv_s = 2;
  e.fop.nn_r = 2;
  e.fop.n_r = 2;
}

// The values copp_old_session set are still there: no RE0, no SE0.
void check_old_session_kept(CoppEndpoint const& e)
{
  CHECK(e.farm.v_r == 3);
  CHECK(e.farm.expedited_frame_counter == 2);
  CHECK(e.fop.v_s == 2);
  CHECK(e.fop.vv_s == 2);
  CHECK(e.fop.nn_r == 2);
  CHECK(e.fop.n_r == 2);
}

// A hail heard in S2 (Table 6-10 E30) does not reset COP-P (211.0-B-6 Table
// 6-2 S80: on a reconnect the FARM-P and FOP-P variables are not reset). A new
// session at the far end is found by FOP-P SE3 and SE4 and fixed by SET V(R)
// (7.2.3.2). Full duplex (E3, Table 6-7) is the same.
void test_half_e30_keeps_cop_p()
{
  MacSession s{};
  CoppEndpoint e{};
  coppInit(e, CoppMib{}, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::half, &e);
  macSetMode(s, MacMode::connecting_l, 0);
  CHECK(s.state == MacState::s2);
  copp_old_session(e);
  macOnHailReceived(s, 1);
  CHECK(s.state == MacState::s51);  // E30
  check_old_session_kept(e);

  MacSession f{};
  CoppEndpoint fe{};
  coppInit(fe, CoppMib{}, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(f, test_mib(), MacDuplex::full, &fe);
  macSetMode(f, MacMode::connecting_l, 0);
  copp_old_session(fe);
  macOnHailReceived(f, 1);
  CHECK(f.state == MacState::s41);  // E3
  CHECK(fe.farm.v_r == 3);
  CHECK(fe.fop.v_s == 2);
}

// The responder is in S60 when the caller dies. The carrier is lost and E85
// (Table 6-10) takes it to S2 with its FARM-P and FOP-P values kept ('Utilize
// (do not reset)'); it never reaches the token pass limit (PA4). The next hail
// (E30) keeps them too. If the caller rebooted, its FOP-P resynchronizes the
// old V(R) with SET V(R) (211.0-B-6 7.2.3.2).
void test_half_e85_then_hail_keeps_cop_p()
{
  MacSession s{};
  CoppEndpoint e{};
  coppInit(e, CoppMib{}, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::half, &e);
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  s.role = starcom::ccsds::MacRole::responder;
  copp_old_session(e);
  macSetCarrierAcquired(s, true, 6);
  macSetCarrierAcquired(s, false, 7);
  macTick(s, 12);
  CHECK(s.state == MacState::s2);  // E85
  CHECK(s.token_fail_n == 0);
  CHECK(e.farm.v_r == 3);  // E85 keeps the values
  CHECK(e.fop.v_s == 2);
  macOnHailReceived(s, 13);
  CHECK(s.state == MacState::s51);  // E30
  check_old_session_kept(e);
}

void test_half_token_octets()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  CHECK(s.state == MacState::s51);
  macTick(s, 3);
  CHECK(s.state == MacState::s52);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  macTick(s, 10);  // E38 sets PERSISTENCE; NEED_PLCW still blocks E39
  CHECK(s.persistence);
  CHECK(macNeedPlcw(s));
  CHECK(s.state == MacState::s50);
  CHECK(macFifoSource(s) == MacFifoSource::plcw);
  macSetNeedPlcw(s, false);
  s.sdu_pending = true;
  CHECK(macFifoSource(s) == MacFifoSource::idle);
  macOnNoFramesPending(s, 15);  // E39
  CHECK(s.state == MacState::s56);
  CHECK(s.mac_queue_len == 2);
  CHECK(spduDirectiveType(std::span<const std::byte>(s.mac_queue.data(), 2)) ==
        kSetControlDirectiveType);
  auto ctl = decodeSetControl(std::span<const std::byte>(s.mac_queue.data(), 2));
  CHECK(ctl.has_value());
  CHECK(ctl->pass);
}

// R-50 Option A and item 3: with the PLCW sent (both flags false) and PERSISTENCE false in S50, SS 0, the FIFO source
// is the SDU when sdu_pending is true, and idle when nothing is pending. NEED_STATUS_REPORT alone gives the PLCW: at
// session start U-frame_last_sent is true (4.1.3.3 note 1), so case b gives plcw; if it were false, case e gives plcw
// because no U-frame is pending.
void test_fifo_source_sdu_or_idle_after_plcw()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  CHECK(s.state == MacState::s51);
  macTick(s, 3);
  CHECK(s.state == MacState::s52);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  CHECK(s.ss == starcom::ccsds::kMacSs0);
  CHECK(!s.persistence);
  macSetNeedPlcw(s, false);
  macSetNeedStatusReport(s, false);
  s.sdu_pending = true;
  CHECK(macFifoSource(s) == MacFifoSource::sdu);
  s.sdu_pending = false;
  CHECK(macFifoSource(s) == MacFifoSource::idle);
  macSetNeedStatusReport(s, true);
  CHECK(macFifoSource(s) == MacFifoSource::plcw);
}

// Enters S50, SS 0, PERSISTENCE false, on the half-duplex responder with caller storage for the system variables.
void enter_s50_half(MacSession& s, CoppSysVars& sys)
{
  macInit(s, test_mib(), MacDuplex::half, nullptr, &sys);
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  macTick(s, 3);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  CHECK(!s.persistence);
}

// 4.1.3.3 b to e: an owed PLCW/status goes first when U-frame_last_sent is true (b). When it is
// false and a U-frame is pending, the U-frame goes first (c, d) and sets the flag true, so the next owed PLCW goes
// out under case b. Case e is the owed PLCW alone, when U-frame_last_sent is false and no U-frame is pending.
void test_fifo_source_alternation()
{
  MacSession s{};
  CoppSysVars& sys = noEndpointSys(0);
  enter_s50_half(s, sys);
  sys.need_plcw = true;
  sys.need_status_report = false;
  sys.u_frame_last_sent = true;
  s.sdu_pending = true;
  CHECK(macFifoSource(s) == MacFifoSource::plcw);  // b
  sys.u_frame_last_sent = false;
  CHECK(macFifoSource(s) == MacFifoSource::sdu);   // c, d before e
  s.sdu_pending = false;
  CHECK(macFifoSource(s) == MacFifoSource::plcw);  // e
  sys.need_plcw = false;
  sys.need_status_report = true;
  CHECK(macFifoSource(s) == MacFifoSource::plcw);  // e, status report alone
  sys.need_status_report = false;
  CHECK(macFifoSource(s) == MacFifoSource::idle);
}

// 4.2.2.5.2 with the narrow 5B project choice (DLL-28 exception X108): under PERSISTENCE no user data, and a PLCW
// only for NEED_PLCW (not NEED_STATUS_REPORT alone, and whatever U-frame_last_sent says). Once it goes, E39 runs.
void test_persistence_blocks_user_data_and_offers_owed_plcw()
{
  MacSession s{};
  CoppSysVars& sys = noEndpointSys(0);
  enter_s50_half(s, sys);
  macTick(s, 10);  // E38 sets PERSISTENCE
  CHECK(s.persistence);
  CHECK(s.state == MacState::s50);
  sys.need_plcw = false;
  sys.need_status_report = false;
  s.sdu_pending = true;
  CHECK(macFifoSource(s) == MacFifoSource::idle);
  sys.need_status_report = true;
  CHECK(macFifoSource(s) == MacFifoSource::idle);  // narrow 5B: status alone does not let a PLCW out
  sys.need_plcw = true;
  sys.u_frame_last_sent = false;
  CHECK(macFifoSource(s) == MacFifoSource::plcw);  // row 2 does not look at U-frame_last_sent
  macOnNoFramesPending(s, 11);
  CHECK(s.state == MacState::s50);  // E39 waits for the PLCW
  sys.need_plcw = false;            // the PLCW went
  sys.need_status_report = false;
  macOnNoFramesPending(s, 12);
  CHECK(s.state == MacState::s56);  // E39
}

void test_half_s50_e53_e55_before_e39()
{
  // W5: the hand-coded path matches the chart (PC1). In S50, E53 (X=1) and
  // E55 (X=4) come before E39 (Y=0 and NEED_PLCW false). Duke: this is a
  // book reading where the book is silent, not a deviation, and it is the
  // only order that lets the RNMD go out. R-56 (E65 B mixed path) is not
  // closed by this reorder.

  // X=1, NEED_PLCW already false. Book: E53, stay in S50, X=2, RNMD queued.
  MacSession a{};
  macInit(a, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(1));
  macSetMode(a, MacMode::connecting_l, 0);
  macOnHailReceived(a, 1);
  macTick(a, 3);
  macTick(a, 5);
  CHECK(a.state == MacState::s50);
  CHECK(a.y == 0);
  macLocalNoMoreData(a, 5);
  CHECK(a.x == 1);
  macSetNeedPlcw(a, false);
  macOnNoFramesPending(a, 6);
  const bool book_e53 = (a.state == MacState::s50 && a.x == 2);
  const bool starved_e39_x1 = (a.state == MacState::s56 && a.x == 1);
  CHECK(book_e53);
  CHECK(!starved_e39_x1);

  // X=4, NEED_PLCW already false. Book: E55, to S54, X=5, RNMD queued.
  MacSession b{};
  macInit(b, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(2));
  macSetMode(b, MacMode::connecting_t, 0);
  macTick(b, 2);
  macTick(b, 4);
  macOnFifoEmpty(b, 4);
  macTick(b, 6);
  macOnValidFrame(b, 6);
  CHECK(b.state == MacState::s60);
  macOnRnmd(b, 6);
  CHECK(b.state == MacState::s51);
  CHECK(b.x == 3);
  macTick(b, 8);
  macTick(b, 10);
  CHECK(b.state == MacState::s50);
  macLocalNoMoreData(b, 10);
  CHECK(b.x == 4);
  macSetNeedPlcw(b, false);
  macOnNoFramesPending(b, 11);
  const bool book_e55 = (b.state == MacState::s54 && b.x == 5);
  const bool starved_e39_x4 = (b.state == MacState::s56 && b.x == 4);
  CHECK(book_e55);
  CHECK(!starved_e39_x4);
}

Tick half_caller_to_s50(MacSession& s);

void test_half_comm_change_and_revert()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_caller_to_s50(s);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  cv.tx.frequency = 1;
  cv.rx.frequency = 1;
  macLoadPendingCommValue(s, cv);
  drainNotifies(s);
  macLocalCommChange(s, now);
  CHECK(s.y == 2);
  CHECK(macPollNotify(s) == MacNotify::comm_change_apply_rx);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, now + 1);
  CHECK(s.state == MacState::s56);
  CHECK(s.mac_queue_len == 4);
  bool is_tx = false;
  auto phy = decodeSetPhy(std::span<const std::byte>(s.mac_queue.data(), 2), &is_tx);
  CHECK(phy.has_value());
  CHECK(is_tx);
  CHECK(phy->frequency == 1);
  macOnNoFramesPending(s, now + 2);
  CHECK(s.state == MacState::s58);
  now += s.mib.tail_idle_duration + 2;
  macTick(s, now);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  now += s.mib.receive_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s80);  // PA1_S80 (caller)
  CHECK(!s.transmit_on);
  CHECK(!s.persistence);
  CHECK(s.y == 0);
  CHECK(s.pending_cv_valid);  // J5: CVB kept
  CHECK(s.wait_left == s.mib.drop_carrier_duration);
  CHECK(macPollNotify(s) == MacNotify::comm_change_failed);
  CHECK(macPollNotify(s) == MacNotify::comm_change_revert);
}

void test_half_comm_change_ok()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  macTick(s, 3);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  drainNotifies(s);
  macLocalCommChange(s, 5);
  CHECK(macPollNotify(s) == MacNotify::comm_change_apply_rx);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, 6);
  macOnNoFramesPending(s, 7);
  CHECK(s.state == MacState::s58);
  macTick(s, 9);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  macOnValidFrame(s, 10);
  CHECK(s.state == MacState::s60);
  CHECK(macPollNotify(s) == MacNotify::comm_change_ok);
  CHECK(s.pending_cv_valid);
}

// Caller at S62 with Y=3 after one COMM_CHANGE send (E63, E65, E67).
Tick half_comm_change_to_s62(MacSession& s, MacMib const& mib)
{
  macInit(s, mib, MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_caller_to_s50(s);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  macLocalCommChange(s, now);
  (void)macPollNotify(s);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, now + 1);
  macOnNoFramesPending(s, now + 2);
  now += s.mib.tail_idle_duration + 2;
  macTick(s, now);
  return now;
}

// Step the clock until the state is not `from` (bounded).
Tick half_tick_out_of(MacSession& s, MacState from, Tick now)
{
  for (int i = 0; i < 50 && s.state == from; ++i)
  {
    ++now;
    macTick(s, now);
  }
  return now;
}

// 211.0 6.2.4.10.2: Comm_Change_Lifetime 1 (one repeat). A miss at S62
// with Y=3 keeps Y=3 (E50). E64 in S52 sends the COMM_CHANGE again. The
// second miss aborts.
void test_half_comm_change_lifetime_repeats()
{
  MacSession s{};
  MacMib mib = test_mib();
  mib.comm_change_lifetime = 1;
  Tick now = half_comm_change_to_s62(s, mib);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  CHECK(s.comm_change_sends == 1);
  now = half_tick_out_of(s, MacState::s62, now);
  CHECK(s.state == MacState::s51);
  CHECK(s.y == 3);
  CHECK(s.pending_cv_valid);
  CHECK(macPollNotify(s) != MacNotify::comm_change_revert);
  now = half_tick_out_of(s, MacState::s51, now);
  CHECK(s.state == MacState::s52);
  now = half_tick_out_of(s, MacState::s52, now);
  CHECK(s.state == MacState::s50);  // E41 + E64; E65 waits for No_Frames_Pending
  CHECK(s.y == 2);
  CHECK(macPollNotify(s) == MacNotify::comm_change_apply_rx);
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s56);  // E65
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s58);
  now = half_tick_out_of(s, MacState::s58, now);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  CHECK(s.comm_change_sends == 2);
  (void)half_tick_out_of(s, MacState::s62, now);
  CHECK(s.state == MacState::s80);  // PA1_S80 (caller)
  CHECK(s.y == 0);
  CHECK(!s.persistence);
  CHECK(!s.transmit_on);
  CHECK(s.pending_cv_valid);  // J5: CVB kept
  CHECK(s.wait_left == s.mib.drop_carrier_duration);
  CHECK(macPollNotify(s) == MacNotify::comm_change_failed);
  CHECK(macPollNotify(s) == MacNotify::comm_change_revert);
}

// 211.0-B-6 Table 6-11 E69 (no echo): S60/S61 + receive_comm_change -> S51,
// NEED_PLCW true, Y stays 0, PERSISTENCE stays false, WT = Carrier_Only_Duration.
void test_half_remote_comm_change_no_echo()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  macSetNeedPlcw(s, false);
  macOnRemoteCommChange(s, 6);
  CHECK(s.state == MacState::s51);
  CHECK(s.y == 0);
  CHECK(!s.persistence);
  CHECK(macNeedPlcw(s));
  CHECK(s.wait_left == s.mib.carrier_only_duration);
}

// 211.0-B-6 6.3.2.3 / 6.6.5 (R-55 / X105): macOnFifoEmpty in S56 stays in S56
// while an owed PLCW is still selectable under NEED_PLCW.
void test_s56_owed_plcw_defers_e66()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  macTick(s, 3);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  macLocalCommChange(s, 5);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, 6);
  CHECK(s.state == MacState::s56);
  macSetNeedPlcw(s, true);
  macOnFifoEmpty(s, 6);
  CHECK(s.state == MacState::s56);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, 7);
  CHECK(s.state == MacState::s58);
}

void test_half_comm_change_fifo_empty_leaves_s56()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 1);
  macTick(s, 3);
  macTick(s, 5);
  CHECK(s.state == MacState::s50);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  macLocalCommChange(s, 5);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, 6);
  CHECK(s.state == MacState::s56);
  macOnFifoEmpty(s, 6);
  CHECK(s.state == MacState::s58);
  CHECK(!s.mac_frame_pending);
}

// Caller hail through S60, missed receive (E48), then S52 into S50.
// Send_Duration is armed. last_now is the returned tick.
Tick half_caller_to_s50(MacSession& s)
{
  macSetMode(s, MacMode::connecting_t, 0);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  macOnFifoEmpty(s, now);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  now += s.mib.receive_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s51);
  now += s.mib.carrier_only_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s52);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s50);
  CHECK(s.y == 0);
  CHECK(!s.persistence);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.send_duration);
  drainNotifies(s);
  return now;
}

// Responder hail into S50. Send_Duration is armed.
Tick half_responder_to_s50(MacSession& s)
{
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 0);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s52);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s50);
  CHECK(s.y == 0);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.send_duration);
  drainNotifies(s);
  return now;
}

// S50, Y=0, NEED_PLCW clear: E39 to S56, then E42 to S58. Tail wait is armed.
// Setup sets need_plcw by hand; a real link may not reach this state.
Tick half_responder_to_s58(MacSession& s)
{
  Tick now = half_responder_to_s50(s);
  macSetNeedPlcw(s, false);
  macSetNeedStatusReport(s, false);
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s56);
  macOnFifoEmpty(s, now);
  CHECK(s.state == MacState::s58);
  CHECK(s.y == 0);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.tail_idle_duration);
  return now;
}

// S50 local COMM_CHANGE (E63, Y=2), then E65/E66 into S58. Tail wait is armed.
// Setup sets need_plcw by hand; a real link may not reach this state.
Tick half_responder_comm_to_s58(MacSession& s)
{
  Tick now = half_responder_to_s50(s);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  macLocalCommChange(s, now);
  CHECK(s.state == MacState::s50);
  CHECK(s.y == 2);
  CHECK(s.persistence);
  CHECK(s.pending_cv_valid);
  macSetNeedPlcw(s, false);
  macSetNeedStatusReport(s, false);
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s56);
  macOnFifoEmpty(s, now);
  CHECK(s.state == MacState::s58);
  CHECK(s.y == 2);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.tail_idle_duration);
  return now;
}

void check_half_expiry(MacSession& s, MacState state, std::uint8_t y, bool persistence,
                       bool modulation, bool need_plcw, bool transmit_on,
                       std::uint8_t token_fail_n, bool pending, bool wait_armed,
                       Tick wait_left, MacNotify note)
{
  CHECK(s.state == state);
  CHECK(s.y == y);
  CHECK(s.persistence == persistence);
  CHECK(s.modulation == modulation);
  CHECK(macNeedPlcw(s) == need_plcw);
  CHECK(s.transmit_on == transmit_on);
  CHECK(s.token_fail_n == token_fail_n);
  CHECK(s.pending_cv_valid == pending);
  CHECK(s.wait_armed == wait_armed);
  CHECK(s.wait_left == wait_left);
  CHECK(macPollNotify(s) == note);
}

// Setup sets token_fail_n and y by hand; a real link may not reach this state.
void test_half_s50_e38_token_below_and_off()
{
  // Limit is on. token_fail_n is one below it. Y=0: E38 sets PERSISTENCE.
  // The wait is not reloaded.
  {
    MacMib mb = test_mib();
    mb.maximum_failed_token_passes = 2;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s50(s);
    s.token_fail_n = 1;
    (void)macPollNotify(s);
    now += s.mib.send_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s50, 0, true, true, true, true, 1, false, false, 0,
                      MacNotify::none);
  }
  // J28 / W5: E38 has no Y guard. Y!=0 still sets PERSISTENCE.
  {
    MacMib mb = test_mib();
    mb.maximum_failed_token_passes = 2;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s50(s);
    s.token_fail_n = 1;
    s.y = 1;
    (void)macPollNotify(s);
    now += s.mib.send_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s50, 1, true, true, true, true, 1, false, false, 0,
                      MacNotify::none);
  }
  // Project behavior: 211.0-B-6 does not define this case.
  // Limit 0 disables the check. A high token_fail_n still takes E38 (Y=0).
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s50(s);
    CHECK(s.mib.maximum_failed_token_passes == 0);
    s.token_fail_n = 9;
    (void)macPollNotify(s);
    now += s.mib.send_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s50, 0, true, true, true, true, 9, false, false, 0,
                      MacNotify::none);
  }
  // J28 / W5: E38 has no Y guard. Limit 0 and Y!=0 still sets PERSISTENCE.
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s50(s);
    s.token_fail_n = 9;
    s.y = 1;
    (void)macPollNotify(s);
    now += s.mib.send_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s50, 1, true, true, true, true, 9, false, false, 0,
                      MacNotify::none);
  }
}

// E41 in S52 enters S50; E64 sets Y=2 and PERSISTENCE=true without assuming
// No_Frames_Pending (211.0 6.3.2.3). macOnNoFramesPending then runs E65 -> S56.
void test_half_s52_e64_y1_and_y3()
{
  // Y=1 at S52: E41, then E64 -> S50 (Y=2, comm_change_apply_rx), then E65 on NoFramesPending.
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    macSetMode(s, MacMode::connecting_t, 0);
    Tick now = s.mib.carrier_only_duration;
    macTick(s, now);
    now += s.mib.acquisition_idle_duration;
    macTick(s, now);
    macOnFifoEmpty(s, now);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    macOnValidFrame(s, now);
    CHECK(s.state == MacState::s60);
    macLocalCommChange(s, now);  // E62: not S50, so Y=1
    CHECK(s.y == 1);
    macOnToken(s, now);
    CHECK(s.state == MacState::s51);
    CHECK(s.y == 1);
    now += s.mib.carrier_only_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s52);
    CHECK(s.y == 1);
    (void)macPollNotify(s);
    now += s.mib.acquisition_idle_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s50, 2, true, true, true, true, 0, false, true,
                      s.mib.send_duration, MacNotify::comm_change_apply_rx);
    CHECK(!s.mac_frame_pending);
    macOnNoFramesPending(s, now);
    CHECK(s.state == MacState::s56);
    CHECK(s.mac_frame_pending);
  }
  // Y=3 at S52: E41 + E64 -> S50 (Y=2, comm_change_apply_rx); E65 waits for NoFramesPending.
  {
    MacSession s{};
    MacMib mib = test_mib();
    mib.comm_change_lifetime = 1;
    macInit(s, mib, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_comm_to_s58(s);
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s62);
    CHECK(s.y == 3);
    macSetCarrierAcquired(s, true, now);  // E47 S61, Y stays 3
    CHECK(s.state == MacState::s61);
    macOnToken(s, now);
    CHECK(s.state == MacState::s51);
    CHECK(s.y == 3);
    now += s.mib.carrier_only_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s52);
    CHECK(s.y == 3);
    (void)macPollNotify(s);
    now += s.mib.acquisition_idle_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s50, 2, true, true, false, true, 0, true, true,
                      s.mib.send_duration, MacNotify::comm_change_apply_rx);
    CHECK(!s.mac_frame_pending);
    macOnNoFramesPending(s, now);
    CHECK(s.state == MacState::s56);
    CHECK(s.mac_frame_pending);
  }
}

void test_half_s55_e57_enter_s1()
{
  // E51 then remote RNMD (X=4), S50, E55, E56, then the S55 wait (E57).
  MacMib mb = test_mib();
  mb.hail_lifetime = 1000;
  mb.plcw_repeat_interval = 1000;
  mb.carrier_loss_timer_duration = 1000;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  macOnFifoEmpty(s, now);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  macSetCarrierAcquired(s, true, now);
  macSetCarrierAcquired(s, false, now);
  CHECK(s.carrier_loss_left == 1000);
  macLocalNoMoreData(s, now);
  CHECK(s.x == 1);
  macOnRnmd(s, now);
  CHECK(s.state == MacState::s51);
  CHECK(s.x == 4);
  now += s.mib.carrier_only_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s52);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s50);
  CHECK(s.x == 4);
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s54);
  CHECK(s.x == 5);
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s55);
  CHECK(s.x == 0);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.tail_idle_duration);
  s.hail_life_left = 1000;  // sentinel: c9(i) already stopped Hail_Lifetime at hail_ok
  CHECK(s.hail_life_left != 0);
  CHECK(s.plcw_left != 0);
  CHECK(s.carrier_loss_left != 0);
  CHECK(s.mac_frame_pending);
  // Sentinels. enterS1 clears these. It does not clear pending_cv_valid.
  // Setup sets y, x, z, persistence, modulation, need_plcw, need_status_report, token_fail_n, and resync timers by hand; a real link may not reach this state.
  s.y = 4;
  s.x = 7;
  s.z = 9;
  s.persistence = true;
  s.modulation = true;
  macSetNeedPlcw(s, false);
  macSetNeedStatusReport(s, false);
  s.token_fail_n = 4;
  s.resync_life_left = 1000;
  s.resync_wait_left = 1000;
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  (void)macPollNotify(s);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s1);
  CHECK(s.mode == MacMode::inactive);
  CHECK(s.duplex == MacDuplex::half);
  CHECK(s.y == 0);
  CHECK(s.x == 0);
  CHECK(s.z == 0);
  CHECK(s.ss == 0);
  CHECK(!s.persistence);
  CHECK(!s.modulation);
  CHECK(macNeedPlcw(s));
  CHECK(macNeedStatusReport(s));
  CHECK(!s.transmit_on);
  CHECK(s.token_fail_n == 0);
  CHECK(s.pending_cv_valid);
  CHECK(!s.wait_armed);
  CHECK(s.wait_left == 0);
  CHECK(s.carrier_loss_left == 0);
  CHECK(s.plcw_left == 0);
  CHECK(s.hail_life_left == 0);
  CHECK(s.resync_life_left == 0);
  CHECK(s.resync_wait_left == 0);
  CHECK(!s.carrier_acquired);
  CHECK(s.last_now == now);
  CHECK(!s.mac_frame_pending);
  CHECK(s.mac_queue_len == 0);
  CHECK(s.fifo_empty);
  CHECK(s.role == starcom::ccsds::MacRole::caller);
  CHECK(macPollNotify(s) == MacNotify::end_session);
}

void test_half_s61_e45_and_e50()
{
  // E45: carrier still held when the S61 receive wait ends.
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_to_s58(s);
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s62);
    macSetCarrierAcquired(s, true, now);
    CHECK(s.state == MacState::s61);
    CHECK(s.carrier_acquired);
    CHECK(s.wait_left == s.mib.receive_duration);
    (void)macPollNotify(s);
    now += s.mib.receive_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s61, 0, false, false, false, false, 0, false, true,
                      s.mib.receive_duration, MacNotify::no_data_this_contact);
  }
  // E50 from S61, Y!=3. J10 Dev 3 removed: S61 -> E50 does not count token_fail_n.
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_to_s58(s);
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    macSetCarrierAcquired(s, true, now);
    CHECK(s.state == MacState::s61);
    CHECK(s.y == 0);
    macSetCarrierAcquired(s, false, now);
    (void)macPollNotify(s);
    now += s.mib.receive_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s51, 0, false, false, false, true, 0, false, true,
                      s.mib.carrier_only_duration, MacNotify::no_data_this_contact);
  }
  // E50 from S61, Y=3, Comm_Change_Lifetime 0 (no repeat) used up: caller PA1_S80
  // aborts (211.0 4.2.2.5.4-5) to S80, keeping CVB (J5).
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_comm_to_s58(s);
    s.role = starcom::ccsds::MacRole::caller;
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s62);
    CHECK(s.y == 3);
    macSetCarrierAcquired(s, true, now);
    CHECK(s.state == MacState::s61);
    CHECK(s.y == 3);
    macSetCarrierAcquired(s, false, now);
    (void)macPollNotify(s);
    now += s.mib.receive_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s80, 0, false, true, false, false, 0, true, true,
                      s.mib.drop_carrier_duration, MacNotify::comm_change_failed);
    CHECK(macPollNotify(s) == MacNotify::comm_change_revert);
  }
}

// Pins current behavior. FAILS 211.0-B-6 Table 6-10 E47 (Carrier Lock true in S62 should go to S61). Fix is a later step.
void test_half_s62_carrier_no_e50()
{
  // Carrier is already true in S58, so S62 does not leave on E47.
  // The receive wait then ends with the carrier still held: E50 does not run.
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_to_s58(s);
  macSetCarrierAcquired(s, true, now);
  CHECK(s.state == MacState::s58);
  (void)macPollNotify(s);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s62);
  CHECK(s.carrier_acquired);
  CHECK(s.y == 0);
  (void)macPollNotify(s);
  now += s.mib.receive_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s62, 0, false, false, false, false, 0, false, false, 0,
                    MacNotify::none);
  CHECK(s.carrier_acquired);
}

// Project behavior: 211.0-B-6 does not define this case.
// Setup sets need_plcw by hand; a real link may not reach this state.
void test_half_wait_expired_other_state()
{
  // S56 is not a case in macWaitExpiredHalf. The armed send wait still ends.
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_to_s50(s);
  macSetNeedPlcw(s, false);
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s56);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.send_duration);
  CHECK(s.mac_frame_pending);
  (void)macPollNotify(s);
  now += s.mib.send_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s56, 0, false, true, false, true, 0, false, false, 0,
                    MacNotify::none);
  CHECK(s.mac_frame_pending);
}

// Caller hail stops in S60. receive_duration is armed.
Tick half_caller_to_s60(MacSession& s)
{
  macSetMode(s, MacMode::connecting_t, 0);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  macOnFifoEmpty(s, now);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.receive_duration);
  return now;
}

// Setup sets token_fail_n by hand; a real link may not reach this state.
void test_half_s50_token_fail_caller_full()
{
  MacMib mb = test_mib();
  mb.maximum_failed_token_passes = 2;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_caller_to_s50(s);
  s.token_fail_n = 2;
  (void)macPollNotify(s);
  now += s.mib.send_duration;
  macTick(s, now);
  // Table 6-10 E83: the caller keeps token_fail_n until E84; the notify asks the adapter for the Hail settings.
  check_half_expiry(s, MacState::s80, 0, false, true, true, false, 2, false, true,
                    s.mib.drop_carrier_duration, MacNotify::token_pass_limit);
}

// Project addition PA4 (Duke, 2026-11-28): E83's event for the responder, to S2.
// Setup sets token_fail_n by hand; a real link may not reach this state.
void test_half_s50_token_fail_responder_full()
{
  MacMib mb = test_mib();
  mb.maximum_failed_token_passes = 2;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_to_s50(s);
  s.token_fail_n = 2;
  (void)macPollNotify(s);
  now += s.mib.send_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s2, 0, false, true, true, false, 0, false, false, 0,
                    MacNotify::token_pass_limit);
}

// The macTick check (S50 with no wait armed) takes the same E83 / PA4 step as the Send_Duration expiry.
void test_half_s50_token_limit_unarmed_wait()
{
  for (const bool caller : {true, false})
  {
    MacMib mb = test_mib();
    mb.maximum_failed_token_passes = 2;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = caller ? half_caller_to_s50(s) : half_responder_to_s50(s);
    s.token_fail_n = 2;
    s.wait_armed = false;
    s.wait_left = 0;
    (void)macPollNotify(s);
    macTick(s, now + 1);
    if (caller)
    {  // E83
      CHECK(s.state == MacState::s80);
      CHECK(s.token_fail_n == 2);
      CHECK(s.wait_armed);
      CHECK(s.wait_left == s.mib.drop_carrier_duration);
    }
    else
    {  // PA4
      CHECK(s.state == MacState::s2);
      CHECK(s.token_fail_n == 0);
    }
    CHECK(!s.transmit_on);
    CHECK(macPollNotify(s) == MacNotify::token_pass_limit);
  }
}

// One limit step per E83 / PA4: one below the limit, no notify (E38 runs as before).
void test_half_s50_token_limit_one_below_no_notify()
{
  for (const bool caller : {true, false})
  {
    MacMib mb = test_mib();
    mb.maximum_failed_token_passes = 2;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = caller ? half_caller_to_s50(s) : half_responder_to_s50(s);
    s.token_fail_n = 1;
    (void)macPollNotify(s);
    now += s.mib.send_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s50);
    CHECK(macPollNotify(s) == MacNotify::none);
  }
}

// Annex C, no partner and nothing set by hand: each S62 -> E50 -> S51 return counts one failed token pass, and at
// Maximum_Failed_Token_Passes the S50 expiry takes E83 (caller, S80) or PA4 (responder, S2), once.
void run_lost_partner(MacSession& s, Tick now, int& limit_notes, std::uint8_t& max_fail, MacState& end)
{
  limit_notes = 0;
  max_fail = 0;
  for (Tick t = now + 1; t < now + 400; ++t)
  {
    macTick(s, t);
    if (s.state == MacState::s50 && s.persistence)
    {
      macSetNeedPlcw(s, false);
      macOnNoFramesPending(s, t);
    }
    if (s.state == MacState::s56)
    {
      macOnFifoEmpty(s, t);
    }
    if (s.token_fail_n > max_fail)
    {
      max_fail = s.token_fail_n;
    }
    if (macPollNotify(s) == MacNotify::token_pass_limit)
    {
      ++limit_notes;
      end = s.state;
      if (s.state == MacState::s2)
      {
        return;  // the responder now waits for a hail
      }
    }
    if (limit_notes != 0 && s.state == MacState::s11)
    {
      end = s.state;  // E84: the caller hails again
      return;
    }
  }
}

// Project ruling N9 (Duke, 2026-11-28): E83 (caller) and PA4 (responder) set Y := 0 and clear the Comm Value
// Buffer, also with a COMM_CHANGE in flight. Y = 2: a local COMM_CHANGE taken in S50 (E63), not yet sent. Y = 3: sent, waiting for the response (set by
// hand, with one send counted). Setup sets token_fail_n by hand; a real link may not reach this state.
void test_half_s50_token_limit_resets_y_and_cvb()
{
  for (const bool caller : {true, false})
  {
    for (const std::uint8_t y : {std::uint8_t{2}, std::uint8_t{3}})
    {
      MacMib mb = test_mib();
      mb.maximum_failed_token_passes = 2;
      MacSession s{};
      macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
      Tick now = caller ? half_caller_to_s50(s) : half_responder_to_s50(s);
      MacCommValue cv{};
      cv.tx.encoding = kPhyEncodingBypass;
      cv.rx.encoding = kPhyEncodingBypass;
      macLoadPendingCommValue(s, cv);
      macLocalCommChange(s, now);
      CHECK(s.state == MacState::s50);
      CHECK(s.y == 2);  // E63: the change is in flight
      CHECK(s.pending_cv_valid);
      if (y == 3)
      {
        s.y = 3;
        s.comm_change_sends = 1;
      }
      s.token_fail_n = 2;
      (void)macPollNotify(s);
      now += s.mib.send_duration;
      macTick(s, now);
      CHECK(s.state == (caller ? MacState::s80 : MacState::s2));
      CHECK(s.y == 0);
      CHECK(s.comm_change_sends == 0);
      CHECK(s.pending_cv_valid);  // J10 N9: CVB clear dropped
      CHECK(!s.transmit_on);
      CHECK(macPollNotify(s) == MacNotify::comm_change_failed);  // Annex D #1, in flight
      CHECK(macPollNotify(s) == MacNotify::token_pass_limit);
    }
  }
}

void test_half_lost_partner_counts_to_limit()
{
  {  // responder: PA4
    MacMib mb = test_mib();
    mb.maximum_failed_token_passes = 3;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    const Tick now = half_responder_to_s50(s);
    int notes = 0;
    std::uint8_t max_fail = 0;
    MacState end = MacState::s1;
    run_lost_partner(s, now, notes, max_fail, end);
    CHECK(notes == 1);
    CHECK(max_fail == 3);
    CHECK(end == MacState::s2);
    CHECK(s.token_fail_n == 0);
    CHECK(s.mode == MacMode::connecting_l);
  }
  {  // caller: E83, then E84
    MacMib mb = test_mib();
    mb.maximum_failed_token_passes = 3;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    const Tick now = half_caller_to_s50(s);
    int notes = 0;
    std::uint8_t max_fail = 0;
    MacState end = MacState::s1;
    run_lost_partner(s, now, notes, max_fail, end);
    CHECK(notes == 1);
    CHECK(max_fail == 3);
    CHECK(end == MacState::s11);
    CHECK(s.token_fail_n == 0);  // E84 starts the count again
    CHECK(s.mode == MacMode::connecting_t);
  }
}

void test_half_s51_e40_and_s52_y0_full()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macOnHailReceived(s, 0);
  CHECK(s.state == MacState::s51);
  (void)macPollNotify(s);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s52, 0, false, true, true, true, 0, false, true,
                    s.mib.acquisition_idle_duration, MacNotify::none);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s50, 0, false, true, true, true, 0, false, true,
                    s.mib.send_duration, MacNotify::none);
}

// S52 E41 with Y=0 enters S50; E65 waits for real No_Frames_Pending.
void test_half_s52_y2_full()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_caller_to_s60(s);
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  macLoadPendingCommValue(s, cv);
  macOnRemoteCommChange(s, now);
  CHECK(s.state == MacState::s51);
  CHECK(s.y == 0);
  now += s.mib.carrier_only_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s52);
  (void)macPollNotify(s);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s50, 0, false, true, true, true, 0, true, true,
                    s.mib.send_duration, MacNotify::none);
  CHECK(!s.mac_frame_pending);
}

void test_half_s58_full()
{
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_comm_to_s58(s);
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s62, 3, true, true, false, false, 0, true, true,
                      s.mib.receive_duration, MacNotify::none);
  }
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_to_s58(s);
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s62, 0, false, false, false, false, 0, false, true,
                      s.mib.receive_duration, MacNotify::none);
  }
}

void test_half_s60_full()
{
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s60(s);
    macSetCarrierAcquired(s, true, now);
    (void)macPollNotify(s);
    now += s.mib.receive_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s60, 0, false, false, true, false, 0, false, true,
                      s.mib.receive_duration, MacNotify::sender_overran);
  }
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s60(s);
    CHECK(!s.carrier_acquired);
    (void)macPollNotify(s);
    now += s.mib.receive_duration;
    macTick(s, now);
    check_half_expiry(s, MacState::s51, 0, false, false, true, true, 0, false, true,
                      s.mib.carrier_only_duration, MacNotify::none);
  }
}

// E50 at S62 with Y=3 and Comm_Change_Lifetime 0 (no repeat) used up: caller
// PA1_S80 aborts (211.0 4.2.2.5.4) and PERSISTENCE false (4.2.2.5.5) to S80,
// keeping CVB (J5).
void test_half_s62_e50_y3_full()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_comm_to_s58(s);
  s.role = starcom::ccsds::MacRole::caller;
  (void)macPollNotify(s);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  (void)macPollNotify(s);
  now += s.mib.receive_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s80, 0, false, true, false, false, 1, true, true,
                    s.mib.drop_carrier_duration, MacNotify::comm_change_failed);
  CHECK(macPollNotify(s) == MacNotify::comm_change_revert);
}

void test_half_s62_e50_y0_full()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_to_s58(s);
  (void)macPollNotify(s);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s62);
  (void)macPollNotify(s);
  now += s.mib.receive_duration;
  macTick(s, now);
  check_half_expiry(s, MacState::s51, 0, false, false, false, true, 1, false, true,
                    s.mib.carrier_only_duration, MacNotify::no_carrier_this_contact);
}

void test_plcw_repeat_arms()
{
  MacSession s{};
  MacMib m = test_mib();
  m.plcw_repeat_interval = 4;
  macInit(s, m, MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_l, 0);
  macSetNeedPlcw(s, false);
  macTick(s, 1);
  CHECK(!macNeedPlcw(s));
  CHECK(s.plcw_left == 4);
  macTick(s, 5);
  CHECK(macNeedPlcw(s));
  CHECK(s.plcw_left == 4);
}

// 6.3.1.4.3: a PLCW sent reloads the PLCW TIMER from PLCW_Repeat_Interval.
void test_plcw_timer_reloads_on_plcw()
{
  MacSession s{};
  MacMib m = test_mib();
  m.plcw_repeat_interval = 1000;
  CoppSysVars& sys = noEndpointSys(0);
  macInit(s, m, MacDuplex::half, nullptr, &sys);
  macSetMode(s, MacMode::connecting_l, 0);
  macSetNeedPlcw(s, false);
  macTick(s, 1);  // first arm
  CHECK(s.plcw_left == 1000);
  macTick(s, 601);
  CHECK(s.plcw_left == 400);
  sys.plcw_timer_reload = true;
  macTick(s, 611);
  CHECK(s.plcw_left == 990);
  CHECK(!macNeedPlcw(s));
  CHECK(!sys.plcw_timer_reload);
}

// The reload is applied before the count-down, so an expiry in the same tick does not set NEED_PLCW.
void test_plcw_timer_reload_beats_expiry()
{
  MacSession s{};
  MacMib m = test_mib();
  m.plcw_repeat_interval = 1000;
  CoppSysVars& sys = noEndpointSys(0);
  macInit(s, m, MacDuplex::half, nullptr, &sys);
  macSetMode(s, MacMode::connecting_l, 0);
  macSetNeedPlcw(s, false);
  macTick(s, 1);
  macTick(s, 991);
  CHECK(s.plcw_left == 10);
  sys.plcw_timer_reload = true;
  macTick(s, 1011);  // dt 20 > 10
  CHECK(!macNeedPlcw(s));
  CHECK(s.plcw_left == 980);
}

// 6.2.4.19.2: interval 0 is infinite. The request is cleared and the timer stays off.
void test_plcw_timer_reload_interval_zero()
{
  MacSession s{};
  MacMib m = test_mib();
  m.plcw_repeat_interval = 0;
  CoppSysVars& sys = noEndpointSys(0);
  macInit(s, m, MacDuplex::half, nullptr, &sys);
  macSetMode(s, MacMode::connecting_l, 0);
  macSetNeedPlcw(s, false);
  sys.plcw_timer_reload = true;
  macTick(s, 10);
  CHECK(!sys.plcw_timer_reload);
  CHECK(s.plcw_left == 0);
  CHECK(!macNeedPlcw(s));
}

// Pins the four queueFromCv arms. PL flags add a SET PL EXTENSIONS
// directive before the matching SET TX or SET RX. 211.0-B-6 B1.1.2.
void test_hail_queue_pl_extensions()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  MacCommValue cv{};
  cv.tx.encoding = kPhyEncodingBypass;
  cv.rx.encoding = kPhyEncodingBypass;
  cv.tx.frequency = 3;
  cv.rx.frequency = 4;
  cv.has_pl_tx = true;
  cv.has_pl_rx = true;
  cv.pl_tx.direction = true;
  cv.pl_tx.rate_table = true;
  cv.pl_rx.freq_table = true;
  macLoadHailCommValue(s, cv);
  macSetMode(s, MacMode::connecting_t, 0);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s13);
  CHECK(s.mac_queue_len == 8);
  const std::span<const std::byte> q(s.mac_queue.data(), s.mac_queue_len);
  CHECK(spduDirectiveType(q.subspan(0, 2)) == kSetPlExtDirectiveType);
  CHECK(spduDirectiveType(q.subspan(2, 2)) == kSetTxDirectiveType);
  CHECK(spduDirectiveType(q.subspan(4, 2)) == kSetPlExtDirectiveType);
  CHECK(spduDirectiveType(q.subspan(6, 2)) == kSetRxDirectiveType);
  auto pl_tx = decodeSetPlExt(q.subspan(0, 2));
  CHECK(pl_tx.has_value());
  CHECK(pl_tx->direction);
  CHECK(pl_tx->rate_table);
  bool is_tx = false;
  auto phy_tx = decodeSetPhy(q.subspan(2, 2), &is_tx);
  CHECK(phy_tx.has_value());
  CHECK(is_tx);
  CHECK(phy_tx->frequency == 3);
  auto pl_rx = decodeSetPlExt(q.subspan(4, 2));
  CHECK(pl_rx.has_value());
  CHECK(!pl_rx->direction);
  CHECK(pl_rx->freq_table);
  auto phy_rx = decodeSetPhy(q.subspan(6, 2), &is_tx);
  CHECK(phy_rx.has_value());
  CHECK(!is_tx);
  CHECK(phy_rx->frequency == 4);
}

// Active, and no state arm matches. A valid frame clears token_fail_n.
void test_valid_frame_active_clears_token()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  macOnFifoEmpty(s, now);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s36);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  CHECK(s.mode == MacMode::active);
  (void)macPollNotify(s);
  s.token_fail_n = 4;
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  CHECK(s.token_fail_n == 0);
  CHECK(macPollNotify(s) == MacNotify::none);
}

// Full-duplex E12, then E16 (Z=1), then E17 on a valid frame.
void test_valid_frame_s48_e17()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  Tick now = s.mib.carrier_only_duration;
  macTick(s, now);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  macOnFifoEmpty(s, now);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s35);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s41);
  now += s.mib.carrier_only_duration;
  macTick(s, now);
  now += s.mib.acquisition_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s40);
  (void)macPollNotify(s);
  macLocalCommChange(s, now);
  CHECK(s.state == MacState::s48);
  CHECK(s.y == 1);
  CHECK(s.persistence);
  macSetSymbolInlock(s, false, now);
  CHECK(s.z == 1);
  s.modulation = true;
  s.token_fail_n = 3;
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s41);
  CHECK(s.y == 0);
  CHECK(s.z == 0);
  CHECK(!s.persistence);
  CHECK(!s.modulation);
  CHECK(s.token_fail_n == 0);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.carrier_only_duration);
  CHECK(macPollNotify(s) == MacNotify::comm_change_ok);
}

// E46: valid frame in S61 while Y is not 3.
void test_valid_frame_s61_e46()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_to_s58(s);
  (void)macPollNotify(s);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 0);
  macSetCarrierAcquired(s, true, now);
  CHECK(s.state == MacState::s61);
  s.token_fail_n = 2;
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  CHECK(s.y == 0);
  CHECK(s.token_fail_n == 0);
  CHECK(macPollNotify(s) == MacNotify::none);
}

// E68 from S61 with Y=3. Neither case changes hail_cv (Annex C Hailing_*
// are Session static; E83 returns to the initial Hail settings): one with a
// pending COMM value that differs from it, one with pending_cv_valid clear.
void test_valid_frame_s61_e68()
{
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_comm_to_s58(s);
    const MacCommValue pending = s.pending_cv;
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s62);
    CHECK(s.y == 3);
    macSetCarrierAcquired(s, true, now);
    CHECK(s.state == MacState::s61);
    CHECK(s.y == 3);
    s.token_fail_n = 2;
    s.hail_cv.tx.frequency = 7;
    s.hail_cv.rx.frequency = 7;
    CHECK(pending.tx.frequency != 7);
    CHECK(pending.rx.frequency != 7);
    macOnValidFrame(s, now);
    CHECK(s.state == MacState::s60);
    CHECK(s.y == 0);
    CHECK(!s.persistence);
    CHECK(s.pending_cv_valid);
    CHECK(s.hail_cv.tx.frequency == 7);
    CHECK(s.hail_cv.rx.frequency == 7);
    CHECK(s.token_fail_n == 0);
    CHECK(macPollNotify(s) == MacNotify::comm_change_ok);
  }
  {
    MacSession s{};
    macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_comm_to_s58(s);
    (void)macPollNotify(s);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    macSetCarrierAcquired(s, true, now);
    CHECK(s.state == MacState::s61);
    CHECK(s.y == 3);
    s.pending_cv_valid = false;
    s.hail_cv.tx.frequency = 7;
    macOnValidFrame(s, now);
    CHECK(s.state == MacState::s60);
    CHECK(s.y == 0);
    CHECK(!s.pending_cv_valid);
    CHECK(s.hail_cv.tx.frequency == 7);
    CHECK(macPollNotify(s) == MacNotify::comm_change_ok);
  }
}

// S62 with Y not 3. A valid frame goes to S60 and does not notify.
// Project behavior: 211.0-B-6 has no row for a valid frame in S62 with Y not 3.
// No dispatcher: a valid frame in S62 at Y=3 still runs E47 then E68
// (carrier lock, then comm_change_ok in S60). Same order as the bound
// chart path. No direct S62 to S60 jump: carrier_acquired is set by E47.
void test_valid_frame_s62_y3_e47_then_e68()
{
  MacSession s{};
  Tick now = half_comm_change_to_s62(s, test_mib());
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  CHECK(s.chart_dispatch == nullptr);
  s.carrier_acquired = false;
  (void)macPollNotify(s);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  CHECK(s.y == 0);
  CHECK(!s.persistence);
  CHECK(s.pending_cv_valid);
  CHECK(s.carrier_acquired);  // E47
  CHECK(macPollNotify(s) == MacNotify::comm_change_ok);  // E68
}

// Bound dispatcher that declines every event: the core still runs
// E47 then E68. The frame is not swallowed.
void test_valid_frame_s62_y3_bound_decline_falls_back()
{
  MacSession s{};
  Tick now = half_comm_change_to_s62(s, test_mib());
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  s.carrier_acquired = false;
  auto decline = [](MacSession&, MacChartEvent) -> MacChartOutcome {
    return {};
  };
  macSetChartDispatch(s, +decline);
  (void)macPollNotify(s);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  CHECK(s.y == 0);
  CHECK(!s.persistence);
  CHECK(s.pending_cv_valid);
  CHECK(s.carrier_acquired);  // E47 fallback
  CHECK(macPollNotify(s) == MacNotify::comm_change_ok);  // E68 fallback
}

void test_valid_frame_s62_y0()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_to_s58(s);
  (void)macPollNotify(s);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 0);
  s.token_fail_n = 2;
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s60);
  CHECK(s.y == 0);
  CHECK(s.token_fail_n == 0);
  CHECK(macPollNotify(s) == MacNotify::none);
}

void test_heap()
{
  MacSession s{};
  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();
  macInit(s, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  macTick(s, 8);
  macTick(s, 10);
  macLocalNoMoreData(s, 10);
  macOnFifoEmpty(s, 10);
  macLocalCommChange(s, 10);
  macOnNoFramesPending(s, 10);
  macOnFifoEmpty(s, 10);
  std::array<std::byte, 2> buf{};
  (void)encodeSetVr(buf, 1, Pcid{0});
  starcom::test::heapTrapDisarm();
  CHECK(starcom::test::heapTrapCount() == 0);
}

// The on-air octet goldens (1.5.3), one test per Annex B directive group.
void run_book_octet_tests()
{
  test_book_octets_set_phy();
  test_book_octets_set_control();
  test_book_octets_set_pl_ext();
  test_book_octets_set_vr_plcw_header();
}


void test_hail_lifetime_fail_keeps_hail_fail()
{
  // c9(ii) / PA8: Hail_Lifetime expiry notifies hail_fail (Annex D #1),
  // sets PERSISTENCE false, and goes to S1 without end_session overwriting it.
  MacMib mb = test_mib();
  mb.hail_lifetime = 5;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  CHECK(s.hail_life_left == 5);
  CHECK(s.persistence);
  macTick(s, 0);
  CHECK(s.state != MacState::s1);
  macTick(s, 6);
  CHECK(s.state == MacState::s1);
  CHECK(!s.persistence);
  CHECK(s.hail_life_left == 0);
  CHECK(macPollNotify(s) == MacNotify::hail_fail);
  CHECK(macPollNotify(s) == MacNotify::none);
}

// 211.0-B-6 7.2.3.1.1 d: the MAC Initialize in enterS1 clears the Seq queue as well as
// the Sent queue. A frame still queued at the event must not go out after it, and the
// next command must get a fresh N(S) and its own payload.
namespace
{
CoppMib s1_copp_mib()
{
  CoppMib cm{};
  cm.transmission_window = 4;
  return cm;
}

void s1_submit(CoppEndpoint& e, std::byte tag)
{
  const std::array<std::byte, 4> sdu{tag, tag, tag, tag};
  CHECK(starcom::ccsds::coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false)
            .has_value());
}

// Command A is built and in the Sent queue; command B is still in the Seq queue.
void s1_queue_two(CoppEndpoint& e)
{
  std::array<std::byte, 128> wire{};
  e.sys.need_plcw = false;
  s1_submit(e, std::byte{0xA1});
  // test stand-in for selection, PLCW first; not the 4.1.3.3 order
  CHECK(starcom::ccsds::coppBytesToSend(e, wire, CoppOutput::u_frame).value_or(0U) > 0U);
  CHECK(e.fop.last_send_kind == starcom::ccsds::FopPSend::new_seq);
  CHECK(e.fop.sent_n == 1U);
  s1_submit(e, std::byte{0xB2});
  CHECK(e.seq_n == 1U);
}

// After the Initialize: both queues empty, and the next command C is the first new
// SEQ frame with N(S) = V(S) after Initialize and C's payload, not the stale B.
void s1_check_fresh_after_initialize(CoppEndpoint& e, std::uint32_t init_before)
{
  CHECK(e.seq_n == 0U);
  CHECK(e.fop.sent_n == 0U);
  CHECK(e.fop.initialize_n == init_before + 1U);
  std::array<std::byte, 128> wire{};
  e.sys.need_plcw = false;
  const std::uint8_t vs = e.fop.v_s;
  // test stand-in for selection, PLCW first; not the 4.1.3.3 order
  CHECK(starcom::ccsds::coppBytesToSend(e, wire, CoppOutput::u_frame).value_or(0U) == 0U);  // nothing stale goes out
  s1_submit(e, std::byte{0xC3});
  CHECK(starcom::ccsds::coppBytesToSend(e, wire, CoppOutput::u_frame).value_or(0U) > 0U);
  CHECK(e.fop.last_send_kind == starcom::ccsds::FopPSend::new_seq);
  CHECK(e.fop.last_send_fsn == vs);
  CHECK(e.fop.sent_n == 1U);
  CHECK(e.fop.sent_payload_len[0] == 4U);
  CHECK(e.fop.sent_payload[0][0] == std::byte{0xC3});
  CHECK(e.seq_n == 0U);
}
}  // namespace

void test_hail_fail_initialize_clears_seq_queue()
{
  MacMib mb = test_mib();
  mb.hail_lifetime = 5;
  CoppEndpoint e{};
  coppInit(e, s1_copp_mib(), Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  MacSession s{};
  macInit(s, mb, MacDuplex::half, &e);
  s1_queue_two(e);
  const std::uint32_t init_before = e.fop.initialize_n;
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 0);
  CHECK(s.state != MacState::s1);
  macTick(s, 6);  // Hail_Lifetime expiry: hail fail, enterS1
  CHECK(s.state == MacState::s1);
  CHECK(macPollNotify(s) == MacNotify::hail_fail);
  s1_check_fresh_after_initialize(e, init_before);
}

void test_e58_initialize_clears_seq_queue()
{
  MacMib mb = test_mib();
  mb.hail_lifetime = 1000;
  CoppEndpoint e{};
  coppInit(e, s1_copp_mib(), Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  MacSession s{};
  macInit(s, mb, MacDuplex::half, &e);
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  s1_queue_two(e);
  const std::uint32_t init_before = e.fop.initialize_n;
  s.x = 2;  // E58 row: S60, X = 2, remote no-more-data
  macOnRnmd(s, 6);
  CHECK(s.state == MacState::s1);
  s1_check_fresh_after_initialize(e, init_before);
}

void test_hail_ok_stops_hail_lifetime()
{
  // c9(i): a successful hail (E9) stops Hail_Lifetime so a later tick cannot
  // abort a live session.
  MacMib mb = test_mib();
  mb.hail_lifetime = 20;
  MacSession s{};
  macInit(s, mb, MacDuplex::full, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  CHECK(s.hail_life_left == 20);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  CHECK(s.state == MacState::s35);
  macOnValidFrame(s, 6);  // E9
  CHECK(s.state == MacState::s41);
  CHECK(s.hail_life_left == 0);
  CHECK(macPollNotify(s) == MacNotify::hail_ok);
  macTick(s, 40);
  CHECK(s.state != MacState::s1);
  CHECK(macPollNotify(s) != MacNotify::hail_fail);
}

void test_half_e38_sets_persistence_when_y_not_0()
{
  // J28: E38 has no Y guard. Send_Duration expiry in S50 at Y=2 sets
  // PERSISTENCE.
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_caller_to_s50(s);
  CHECK(s.state == MacState::s50);
  s.y = 2;
  s.persistence = false;
  now += s.mib.send_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s50);
  CHECK(s.persistence);
}

void test_e36_carrier_only_notice()
{
  // Table 6-10 E36: Annex D #11 only when CARRIER ONLY RECEIVED.
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  CHECK(s.state == MacState::s36);
  (void)macPollNotify(s);
  macTick(s, 9);  // E36, no carrier
  CHECK(s.state == MacState::s11);
  CHECK(macPollNotify(s) == MacNotify::none);

  MacSession t{};
  macInit(t, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(3));
  macSetMode(t, MacMode::connecting_t, 0);
  macTick(t, 2);
  macTick(t, 4);
  macOnFifoEmpty(t, 4);
  macTick(t, 6);
  CHECK(t.state == MacState::s36);
  (void)macPollNotify(t);
  macSetCarrierAcquired(t, true, 6);
  CHECK(t.carrier_only_received);
  macTick(t, 9);
  CHECK(t.state == MacState::s11);
  CHECK(macPollNotify(t) == MacNotify::carrier_only_heard);
}

void test_e85_notifies_carrier_loss_timer()
{
  MacSession s{};
  CoppEndpoint e{};
  coppInit(e, CoppMib{}, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
  macInit(s, test_mib(), MacDuplex::half, &e);
  macSetMode(s, MacMode::connecting_t, 0);
  macTick(s, 2);
  macTick(s, 4);
  macOnFifoEmpty(s, 4);
  macTick(s, 6);
  macOnValidFrame(s, 6);
  CHECK(s.state == MacState::s60);
  s.role = starcom::ccsds::MacRole::responder;
  (void)macPollNotify(s);
  macSetCarrierAcquired(s, true, 6);
  macSetCarrierAcquired(s, false, 7);
  macTick(s, 12);
  CHECK(s.state == MacState::s2);  // E85
  CHECK(macPollNotify(s) == MacNotify::carrier_loss_timer);
}

void test_token_pass_limit_notifies_comm_change_failed()
{
  MacMib mb = test_mib();
  mb.maximum_failed_token_passes = 1;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_caller_to_s50(s);
  s.y = 2;
  s.pending_cv_valid = true;
  s.token_fail_n = 1;
  (void)macPollNotify(s);
  now += s.mib.send_duration;
  macTick(s, now);
  CHECK(macPollNotify(s) == MacNotify::comm_change_failed);
  CHECK(macPollNotify(s) == MacNotify::token_pass_limit);
}


void test_r58_carrier_loss_loads_on_state_conditions()
{
  // R-58 (211.0-B-6 §6.3.1.3.2 & §6.3.1.3.3): timer loads whenever
  // CARRIER_ACQUIRED=false, timer==0, MODE==active, and half-duplex TRANSMIT=off,
  // even without a carrier falling edge.
  {
    MacMib mb = test_mib();
    mb.carrier_loss_timer_duration = 3;
    mb.receive_duration = 20;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    macSetMode(s, MacMode::connecting_t, 0);
    macTick(s, 2);
    macTick(s, 4);
    macOnFifoEmpty(s, 4);
    macTick(s, 6);
    CHECK(s.carrier_loss_left == 0);  // MODE connecting_t: not active (§6.3.1.3.2 c)
    macOnValidFrame(s, 6);
    CHECK(s.state == MacState::s60);
    CHECK(s.mode == MacMode::active);
    CHECK(!s.transmit_on);
    CHECK(s.carrier_loss_left == 3);  // §6.3.1.3.2 without falling edge
    s.role = starcom::ccsds::MacRole::responder;
    drainNotifies(s);
    macSetCarrierAcquired(s, true, 7);
    CHECK(s.carrier_loss_left == 0);  // §6.3.1.3.3 reset on CARRIER_ACQUIRED true
    macSetCarrierAcquired(s, false, 7);
    CHECK(s.carrier_loss_left == 3);
    macTick(s, 9);
    CHECK(s.state == MacState::s2);  // E85
    CHECK(macPollNotify(s) == MacNotify::carrier_loss_timer);
  }
  {
    // Enter S62 from S58 (E43) with no falling edge: loads on TRANSMIT off.
    MacMib mb = test_mib();
    mb.carrier_loss_timer_duration = 7;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_responder_to_s58(s);
    CHECK(s.transmit_on);
    CHECK(s.carrier_loss_left == 0);  // TRANSMIT on in S58 (§6.3.1.3.2 d)
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s62);
    CHECK(!s.transmit_on);
    CHECK(s.carrier_loss_left == 7);
  }
}

void test_pa1_responder_has_no_pa1_s2()
{
  // Ruling J5: Comm_Change_Lifetime is a caller activity only; responder in S62
  // with Y=3 does not execute PA1_S2 and instead continues via E50 to S51.
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = half_responder_comm_to_s58(s);
  CHECK(s.role == starcom::ccsds::MacRole::responder);
  (void)macPollNotify(s);
  now += s.mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s62);
  CHECK(s.y == 3);
  now += s.mib.receive_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s51);
  CHECK(s.token_fail_n == 1);
  CHECK(macPollNotify(s) == MacNotify::no_carrier_this_contact);
}

void test_first_tick_does_not_consume_uptime()
{
  // c12: a timer loaded before the first macTick must not expire just because
  // last_now was 0 and now is the uptime.
  MacMib mb = test_mib();
  mb.hail_lifetime = 20;
  MacSession s{};
  macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
  // Session starts at uptime 1000. The clock must be anchored there, not at 0.
  macSetMode(s, MacMode::connecting_t, 1000);
  CHECK(s.hail_life_left == 20);
  CHECK(s.state == MacState::s11);
  CHECK(s.last_now == 1000);
  macTick(s, 1000);
  CHECK(s.hail_life_left == 20);
  CHECK(s.state == MacState::s11);
  macTick(s, 1001);
  CHECK(s.hail_life_left == 19);
  CHECK(s.state == MacState::s11);
}

void test_reconnect_wait_duration_separate_and_boot_s80()
{
  // Reconnect_Wait_Duration takes precedence over Drop_Carrier_Duration for S80 WT;
  // zero falls back to Drop_Carrier_Duration.
  {
    MacMib mb = test_mib();
    mb.drop_carrier_duration = 5;
    mb.reconnect_wait_duration = 12;
    mb.hail_lifetime = 40;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    macStartReconnect(s, 100);
    CHECK(s.role == starcom::ccsds::MacRole::caller);
    CHECK(s.mode == MacMode::active);
    CHECK(s.state == MacState::s80);
    CHECK(!s.transmit_on);
    CHECK(s.wait_armed);
    CHECK(s.wait_left == 12);
    macTick(s, 111);
    CHECK(s.state == MacState::s80);
    macTick(s, 112);  // E84: S80 -> S11 after Reconnect_Wait_Duration
    CHECK(s.state == MacState::s11);
    CHECK(s.mode == MacMode::connecting_t);
    CHECK(s.transmit_on);
    CHECK(s.persistence);
    CHECK(s.hail_life_left == 40);
  }
  {
    // E83 uses reconnect_wait_duration when set, separate from drop_carrier_duration.
    MacMib mb = test_mib();
    mb.maximum_failed_token_passes = 2;
    mb.drop_carrier_duration = 5;
    mb.reconnect_wait_duration = 15;
    MacSession s{};
    macInit(s, mb, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s50(s);
    s.token_fail_n = 2;
    now += s.mib.send_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s80);
    CHECK(s.wait_left == 15);
  }
}

Tick full_caller_to_s40(MacSession& s, MacMib const& mib = test_mib(),
                        CoppEndpoint* copp = nullptr,
                        CoppSysVars* sys = nullptr)
{
  macInit(s, mib, MacDuplex::full, copp, sys != nullptr ? sys : &noEndpointSys(0));
  macSetMode(s, MacMode::connecting_t, 0);
  Tick now = mib.carrier_only_duration;
  macTick(s, now);
  now += mib.acquisition_idle_duration;
  macTick(s, now);
  macOnFifoEmpty(s, now);
  now += mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s35);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s41);
  now += mib.carrier_only_duration;
  macTick(s, now);
  now += mib.acquisition_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s40);
  drainNotifies(s);
  return now;
}

void test_r49_full_duplex_e14_e15_comm_change_queue_and_retry()
{
  MacSession s{};
  Tick now = full_caller_to_s40(s);

  MacCommValue pending{};
  pending.tx.data_rate = 3;
  pending.tx.frequency = 5;
  pending.rx.data_rate = 2;
  pending.rx.frequency = 6;
  pending.has_pl_tx = true;
  pending.pl_tx.direction = true;
  pending.pl_tx.rate_table = true;
  pending.pl_tx.mode_select = 2;
  pending.pl_tx.scrambler = 1;
  pending.has_pl_rx = true;
  pending.pl_rx.direction = false;
  pending.pl_rx.freq_table = true;
  pending.pl_rx.mode_select = 3;
  pending.pl_rx.rs_code = true;
  macLoadPendingCommValue(s, pending);

  // E12: S40 -> S48 (Y=1, PERSISTENCE=true); nothing queued yet.
  macLocalCommChange(s, now);
  CHECK(s.state == MacState::s48);
  CHECK(s.y == 1);
  CHECK(s.persistence);
  CHECK(!s.mac_frame_pending);
  CHECK(s.mac_queue_len == 0);

  // E14: S48 (Y=1) -> Y=2, load pending COMM_CHANGE directives into mac_queue.
  macOnNoFramesPending(s, now);
  CHECK(s.state == MacState::s48);
  CHECK(s.y == 2);
  CHECK(s.mac_frame_pending);
  CHECK(macFifoSource(s) == MacFifoSource::spdu);
  CHECK(s.mac_queue_len == 8);

  std::array<std::byte, kMacSpduWireCap> wire{};
  const auto spdu_len = macCopySpdu(s, wire);
  CHECK(spdu_len.has_value());
  CHECK(*spdu_len == 9);
  const std::span<const std::byte> spdu_span(wire.data(), *spdu_len);
  std::size_t pos = 0;
  const auto view = nextSpdu(spdu_span, pos);
  CHECK(view.has_value());
  CHECK(view->kind == SpduKind::type1);
  CHECK(pos == *spdu_len);
  CHECK(view->body.size() == 8);
  const auto dirs = extractType1Directives(spdu_span);
  CHECK(dirs.n == 4);
  const auto pl_tx = decodeSetPlExt(dirs.d[0]);
  CHECK(pl_tx.has_value());
  CHECK(pl_tx->direction);
  CHECK(pl_tx->rate_table);
  CHECK(pl_tx->mode_select == 2);
  CHECK(pl_tx->scrambler == 1);
  bool is_tx = false;
  const auto phy_tx = decodeSetPhy(dirs.d[1], &is_tx);
  CHECK(phy_tx.has_value());
  CHECK(is_tx);
  CHECK(phy_tx->data_rate == 3);
  CHECK(phy_tx->frequency == 5);
  const auto pl_rx = decodeSetPlExt(dirs.d[2]);
  CHECK(pl_rx.has_value());
  CHECK(!pl_rx->direction);
  CHECK(pl_rx->freq_table);
  CHECK(pl_rx->mode_select == 3);
  CHECK(pl_rx->rs_code);
  const auto phy_rx = decodeSetPhy(dirs.d[3], &is_tx);
  CHECK(phy_rx.has_value());
  CHECK(!is_tx);
  CHECK(phy_rx->data_rate == 2);
  CHECK(phy_rx->frequency == 6);

  // E15: FIFO empty in S48 (Y=2) clears mac_queue, enters Y=3, arms persistence_wait_time.
  macOnFifoEmpty(s, now);
  CHECK(s.state == MacState::s48);
  CHECK(s.y == 3);
  CHECK(!s.mac_frame_pending);
  CHECK(s.mac_queue_len == 0);
  CHECK(s.wait_armed);
  CHECK(s.wait_left == s.mib.persistence_wait_time);

  // E18: persistence_wait_time expires -> Y=1; second E14 reloads mac_queue.
  now += s.mib.persistence_wait_time;
  macTick(s, now);
  CHECK(s.state == MacState::s48);
  CHECK(s.y == 1);
  macOnNoFramesPending(s, now);
  CHECK(s.y == 2);
  CHECK(s.mac_frame_pending);
  CHECK(s.mac_queue_len == 8);

  // E16 while Y=2 before E15, then E17 clears stale COMM_CHANGE SPDU into S41.
  macSetSymbolInlock(s, false, now);
  CHECK(s.z == 1);
  macOnValidFrame(s, now);
  CHECK(s.state == MacState::s41);
  CHECK(s.y == 0);
  CHECK(s.z == 0);
  CHECK(!s.persistence);
  CHECK(!s.modulation);
  CHECK(!s.mac_frame_pending);
  CHECK(s.mac_queue_len == 0);
  CHECK(macPollNotify(s) == MacNotify::comm_change_ok);

  // Fallback to hail_cv when no pending_cv has been loaded.
  MacSession s2{};
  MacCommValue hail{};
  hail.tx.frequency = 4;
  hail.rx.frequency = 7;
  macInit(s2, test_mib(), MacDuplex::full, nullptr, &noEndpointSys(1));
  macLoadHailCommValue(s2, hail);
  macSetMode(s2, MacMode::connecting_t, 0);
  Tick now2 = s2.mib.carrier_only_duration;
  macTick(s2, now2);
  now2 += s2.mib.acquisition_idle_duration;
  macTick(s2, now2);
  macOnFifoEmpty(s2, now2);
  now2 += s2.mib.tail_idle_duration;
  macTick(s2, now2);
  macOnValidFrame(s2, now2);
  now2 += s2.mib.carrier_only_duration;
  macTick(s2, now2);
  now2 += s2.mib.acquisition_idle_duration;
  macTick(s2, now2);
  CHECK(s2.state == MacState::s40);
  CHECK(!s2.pending_cv_valid);
  macLocalCommChange(s2, now2);
  macOnNoFramesPending(s2, now2);
  CHECK(s2.mac_frame_pending);
  CHECK(s2.mac_queue_len == 4);
  const auto hail_spdu = macCopySpdu(s2, wire);
  CHECK(hail_spdu.has_value());
  CHECK(*hail_spdu == 5);
  const auto hail_dirs = extractType1Directives(std::span<const std::byte>(wire.data(), *hail_spdu));
  CHECK(hail_dirs.n == 2);
  const auto htx = decodeSetPhy(hail_dirs.d[0], &is_tx);
  CHECK(htx.has_value());
  CHECK(is_tx);
  CHECK(htx->frequency == 4);
  const auto hrx = decodeSetPhy(hail_dirs.d[1], &is_tx);
  CHECK(hrx.has_value());
  CHECK(!is_tx);
  CHECK(hrx->frequency == 7);
}

void test_r49_full_duplex_e21_e24_rnmd_queue_and_s40_fifo_empty()
{
  std::array<std::byte, kMacSpduWireCap> wire{};

  // (a) Local-first termination: E21 (X=0->2, load RNMD) -> S40 FIFO empty -> E23 -> E25 -> E26.
  {
    MacSession s{};
    Tick now = full_caller_to_s40(s);
    macLocalNoMoreData(s, now);
    CHECK(s.state == MacState::s40);
    CHECK(s.x == 2);
    CHECK(s.mac_frame_pending);
    CHECK(s.mac_queue_len == 2);
    CHECK(macFifoSource(s) == MacFifoSource::spdu);

    const auto spdu_len = macCopySpdu(s, wire);
    CHECK(spdu_len.has_value());
    CHECK(*spdu_len == 3);
    const std::span<const std::byte> spdu_span(wire.data(), *spdu_len);
    std::size_t pos = 0;
    const auto view = nextSpdu(spdu_span, pos);
    CHECK(view.has_value());
    CHECK(view->kind == SpduKind::type1);
    const auto dirs = extractType1Directives(spdu_span);
    CHECK(dirs.n == 1);
    const auto ctl = decodeSetControl(dirs.d[0]);
    CHECK(ctl.has_value());
    CHECK(!ctl->pass);
    CHECK(ctl->rnmd);

    macOnFifoEmpty(s, now);
    CHECK(s.state == MacState::s40);
    CHECK(s.x == 2);
    CHECK(!s.mac_frame_pending);
    CHECK(s.mac_queue_len == 0);

    macOnRnmd(s, now);
    CHECK(s.x == 5);
    macOnNoFramesPending(s, now);
    CHECK(s.state == MacState::s45);
    CHECK(s.wait_left == s.mib.tail_idle_duration);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s1);
    CHECK(macPollNotify(s) == MacNotify::end_session);
  }

  // (b) Remote-first termination: E22 (X=0->4) -> E24 (X=4->5, load RNMD) -> S40 FIFO empty -> E25 -> E26.
  {
    MacSession s{};
    Tick now = full_caller_to_s40(s);
    macOnRnmd(s, now);
    CHECK(s.state == MacState::s40);
    CHECK(s.x == 4);
    CHECK(!s.mac_frame_pending);
    CHECK(s.mac_queue_len == 0);

    macLocalNoMoreData(s, now);
    CHECK(s.state == MacState::s40);
    CHECK(s.x == 5);
    CHECK(s.mac_frame_pending);
    CHECK(s.mac_queue_len == 2);
    CHECK(macFifoSource(s) == MacFifoSource::spdu);

    const auto spdu_len = macCopySpdu(s, wire);
    CHECK(spdu_len.has_value());
    CHECK(*spdu_len == 3);
    const auto dirs = extractType1Directives(std::span<const std::byte>(wire.data(), *spdu_len));
    CHECK(dirs.n == 1);
    const auto ctl = decodeSetControl(dirs.d[0]);
    CHECK(ctl.has_value());
    CHECK(!ctl->pass);
    CHECK(ctl->rnmd);

    macOnFifoEmpty(s, now);
    CHECK(s.state == MacState::s40);
    CHECK(s.x == 5);
    CHECK(!s.mac_frame_pending);
    CHECK(s.mac_queue_len == 0);

    macOnNoFramesPending(s, now);
    CHECK(s.state == MacState::s45);
    CHECK(s.wait_left == s.mib.tail_idle_duration);
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s1);
    CHECK(macPollNotify(s) == MacNotify::end_session);
  }

  // (c) Full-duplex S40 SET V(R) resync removes only the SET V(R) directive on FIFO empty.
  {
    MacSession s{};
    CoppEndpoint e{};
    CoppMib cm{};
    cm.resync_local = true;
    coppInit(e, cm, Pcid{0}, Scid{1}, Scid{2}, PortId{0});
    Tick now = full_caller_to_s40(s, test_mib(), &e, &e.sys);
    e.fop.nn_r = 3;
    e.fop.v_s = 3;
    e.fop.vv_s = 3;
    e.fop.resync = true;
    e.fop.state = FopPState::s2_resync;
    macDriveSetVr(s, now);
    CHECK(s.resync_running);
    CHECK(s.setvr_queued);
    CHECK(s.mac_frame_pending);
    CHECK(s.mac_queue_len == 2);

    macOnFifoEmpty(s, now);
    CHECK(!s.setvr_queued);
    CHECK(!s.mac_frame_pending);
    CHECK(s.mac_queue_len == 0);
    CHECK(s.resync_running);
    CHECK(s.state == MacState::s40);
  }
}

void test_b126_phy_data_rate_codecs()
{
  // CCSDS 211.0-B-6 §B1.2.6.2-B1.2.6.3 default table (4-bit codes 0..15).
  CHECK(encodePhyDataRate(2000U) == 0x08U);
  CHECK(encodePhyDataRate(4000U) == 0x09U);
  CHECK(encodePhyDataRate(8000U, false) == 0x00U);
  CHECK(encodePhyDataRate(8000U, true) == 0x01U);
  CHECK(encodePhyDataRate(16000U) == 0x0CU);
  CHECK(encodePhyDataRate(32000U, false) == 0x02U);
  CHECK(encodePhyDataRate(32000U, true) == 0x03U);
  CHECK(encodePhyDataRate(64000U) == 0x0DU);
  CHECK(encodePhyDataRate(128000U, false) == 0x04U);
  CHECK(encodePhyDataRate(128000U, true) == 0x05U);
  CHECK(encodePhyDataRate(256000U, false) == 0x06U);
  CHECK(encodePhyDataRate(256000U, true) == 0x07U);
  CHECK(encodePhyDataRate(1000U, false, false) == kPhyRateInvalid);
  CHECK(encodePhyDataRate(512000U, false, false) == kPhyRateInvalid);

  // Reserved default table slots R1..R4.
  for (std::uint8_t rc : {std::uint8_t{0x0AU}, std::uint8_t{0x0BU},
                          std::uint8_t{0x0EU}, std::uint8_t{0x0FU}})
  {
    CHECK(decodePhyDataRateBps(rc, false) == 0U);
    CHECK(!phyDataRateMatchesModulation(rc, kPhyModNonCoherent, false));
    CHECK(!phyDataRateMatchesModulation(rc, kPhyModCoherent, false));
  }

  // Coherent vs non-coherent pairing for 8/32/128/256.
  CHECK(phyDataRateMatchesModulation(0x02U, kPhyModNonCoherent, false));
  CHECK(!phyDataRateMatchesModulation(0x02U, kPhyModCoherent, false));
  CHECK(phyDataRateMatchesModulation(0x03U, kPhyModCoherent, false));
  CHECK(!phyDataRateMatchesModulation(0x03U, kPhyModNonCoherent, false));
  CHECK(phyDataRateMatchesModulation(0x08U, kPhyModNonCoherent, false));
  CHECK(phyDataRateMatchesModulation(0x08U, kPhyModCoherent, false));

  // Extended table §B1.7.10.
  CHECK(encodePhyDataRate(1000U, false, true) == 0x00U);
  CHECK(encodePhyDataRate(2048000U, false, true) == 0x0BU);
  CHECK(decodePhyDataRateBps(0x08U, true) == 256000U);
  CHECK(decodePhyDataRateBps(0x0CU, true) == 0U);

  // §B1.2.6.4 / §B1.7.11 Rd <-> Rcs conversions.
  CHECK(phyCodedSymbolRate(32000U, kPhyEncodingBypass) == 32000U);
  CHECK(phyCodedSymbolRate(128000U, kPhyEncodingConv) == 256000U);
  CHECK(phyCodedSymbolRate(2048000U, kPhyEncodingConv) == 4096000U);
  CHECK(phyCodedSymbolRate(32000U, kPhyEncodingLdpc) == 0U);
  CHECK(phyDataRateFromCodedSymbolRate(256000U, kPhyEncodingBypass) == 256000U);
  CHECK(phyDataRateFromCodedSymbolRate(4096000U, kPhyEncodingBypass) == 0U);
  CHECK(phyDataRateFromCodedSymbolRate(256000U, kPhyEncodingConv) == 128000U);
  CHECK(phyDataRateFromCodedSymbolRate(1000U, kPhyEncodingConv) == 0U);
  CHECK(phyDataRateFromCodedSymbolRate(256000U, kPhyEncodingLdpc) == 124121U);
}

void test_mac_dynamic_maximum_frame_length()
{
  static CoppEndpoint copp{};
  static MacSession mac{};
  CoppMib cmib{};
  cmib.transmission_window = 2U;
  cmib.maximum_frame_length = 248U;  // LoRa MTU
  coppInit(copp, cmib, Pcid{0U}, Scid{1U}, Scid{2U}, PortId{1U});
  MacMib mmib{};
  mmib.maximum_frame_length = 248U;
  macInit(mac, mmib, MacDuplex::half, &copp);
  CHECK(macMaxFrameLength(mac) == 248U);
  CHECK(starcom::ccsds::coppMaxPacketSize(copp) == 243U);

  // Upgrade to FSK 2048 B MTU -> queue 250 B SDU, then shrink back to 248 B LoRa MTU.
  CHECK(macSetMaxFrameLength(mac, 2048U).value() == 0U);
  CHECK(macMaxFrameLength(mac) == 2048U);
  std::array<std::byte, 250U> big{};
  std::array<std::byte, 100U> small{};
  CHECK(starcom::ccsds::coppSubmitSdu(copp, big, true).has_value());
  CHECK(starcom::ccsds::coppSubmitSdu(copp, big, false).has_value());
  CHECK(starcom::ccsds::coppSubmitSdu(copp, small, false).has_value());

  const auto flushed = macSetMaxFrameLength(mac, 248U);
  CHECK(flushed.has_value());
  CHECK(*flushed == 2U);
  CHECK(!copp.exp_full);
  CHECK(copp.seq_n == 1U);
  CHECK(copp.seq_len[0] == 100U);
  CHECK(mac.sdu_pending);

  CHECK(macSetMaxFrameLength(mac, 4U).error() == starcom::ccsds::Error::v3_length_oob);
  CHECK(macSetMaxFrameLength(mac, 2049U).error() == starcom::ccsds::Error::v3_length_oob);
}

void test_type2_time_dist_spdu_codec()
{
  TimeDistSpdu td{};
  td.type = TimeDistType::time_transfer;
  td.clock_coarse_s = 0x123456789AULL;
  td.clock_fine = 0xABCDEFU;
  td.send_delay_coarse_s = 0x02U;
  td.send_delay_fine = 0x1234U;
  td.owlt_coarse_s = 0x01U;
  td.owlt_fine = 0x5678U;

  std::array<std::byte, kType2TimeDistWireOctets> wire{};
  const auto enc = encodeType2TimeDistSpdu(wire, td);
  CHECK(enc.has_value() && *enc == kType2TimeDistWireOctets);
  CHECK(std::to_integer<std::uint8_t>(wire[0]) == 0x1FU);

  std::size_t pos = 0U;
  const auto view = nextSpdu(wire, pos);
  CHECK(view.has_value());
  CHECK(view->kind == SpduKind::type2);
  CHECK(view->body.size() == kType2TimeDistDataOctets);
  CHECK(pos == kType2TimeDistWireOctets);
  CHECK(pFrameHasMacSpdu(wire));

  const auto dec_body = decodeType2TimeDistBody(view->body);
  CHECK(dec_body.has_value());
  CHECK(dec_body->type == TimeDistType::time_transfer);
  CHECK(dec_body->clock_coarse_s == td.clock_coarse_s);
  CHECK(dec_body->clock_fine == td.clock_fine);
  CHECK(dec_body->send_delay_coarse_s == td.send_delay_coarse_s);
  CHECK(dec_body->send_delay_fine == td.send_delay_fine);
  CHECK(dec_body->owlt_coarse_s == td.owlt_coarse_s);
  CHECK(dec_body->owlt_fine == td.owlt_fine);

  const auto dec_wire = decodeType2TimeDistSpdu(wire);
  CHECK(dec_wire.has_value());
  CHECK(dec_wire->clock_coarse_s == td.clock_coarse_s);

  // NULL distribution zeros clock/delay/OWLT per §B2.3.2-§B2.5.2.
  td.type = TimeDistType::null_dist;
  CHECK(encodeType2TimeDistSpdu(wire, td).has_value());
  for (std::size_t i = 2U; i < wire.size(); ++i)
  {
    CHECK(std::to_integer<std::uint8_t>(wire[i]) == 0U);
  }
  const auto dec_null = decodeType2TimeDistSpdu(wire);
  CHECK(dec_null.has_value() && dec_null->type == TimeDistType::null_dist);
  CHECK(dec_null->clock_coarse_s == 0ULL);

  // Reject reserved type and truncated buffer.
  wire[1] = std::byte{0x02U};
  CHECK(!decodeType2TimeDistSpdu(wire).has_value());
  std::array<std::byte, 4> short_buf{};
  CHECK(!decodeType2TimeDistBody(short_buf).has_value());
  CHECK(!encodeType2TimeDistSpdu(short_buf, td).has_value());
}

void test_section5_time_buffers_and_distribution()
{
  MacSession s{};
  macInit(s, test_mib(), MacDuplex::half, nullptr, &noEndpointSys(0));
  TimeDistSpdu td{};
  td.type = TimeDistType::time_transfer;
  td.clock_coarse_s = 1234567ULL;
  td.clock_fine = 0x102030U;

  // §5.2.5: inactive mode rejects all timing operations.
  CHECK(!macRequestTimeSample(s, 3U));
  CHECK(!macQueueTimeDistribution(s, td));
  CHECK(!macOnTimeDistributionReceived(s, td));
  CHECK(!macTimeTaggingActive(s, true));
  CHECK(!macRecordEgressTimeTag(s, 100ULL, 1U, false));
  CHECK(!macRecordIngressTimeTag(s, 200ULL, 2U, true));

  Tick now = half_caller_to_s50(s);
  CHECK(s.mode == MacMode::active);
  CHECK(macRequestTimeSample(s, 0U) == false);
  CHECK(macRequestTimeSample(s, 64U) == false);
  CHECK(macRequestTimeSample(s, 2U));
  CHECK(macFifoSource(s) == MacFifoSource::spdu);

  std::array<std::byte, kMacSpduWireCap> wire{};
  const auto spdu_len = macCopySpdu(s, wire);
  CHECK(spdu_len.has_value() && *spdu_len == 3U);
  const auto dirs = extractType1Directives(std::span<const std::byte>(wire.data(), *spdu_len));
  CHECK(dirs.n == 1U);
  const auto ctl = decodeSetControl(dirs.d[0]);
  CHECK(ctl.has_value() && ctl->time_sample == 2U);
  macOnFifoEmpty(s, now);
  CHECK(s.pending_time_sample_tx == 0U);

  // Two egress + two ingress captures succeed, 3rd stops.
  CHECK(macRecordEgressTimeTag(s, 1000ULL, 10U, false));
  CHECK(macRecordEgressTimeTag(s, 2000ULL, 11U, true));
  CHECK(!macRecordEgressTimeTag(s, 3000ULL, 12U, false));
  CHECK(macRecordIngressTimeTag(s, 1500ULL, 20U, true));
  CHECK(macRecordIngressTimeTag(s, 2500ULL, 21U, false));
  CHECK(!macRecordIngressTimeTag(s, 3500ULL, 22U, false));

  MacTimeTag tag{};
  CHECK(macPollSentTimeTag(s, tag) && tag.time_tag == 1000ULL && tag.fsn == 10U && !tag.qos_expedited && tag.egress);
  CHECK(macPollSentTimeTag(s, tag) && tag.time_tag == 2000ULL && tag.fsn == 11U && tag.qos_expedited && tag.egress);
  CHECK(!macPollSentTimeTag(s, tag));
  CHECK(macPollReceiveTimeTag(s, tag) && tag.time_tag == 1500ULL && tag.qos_expedited && !tag.egress);
  CHECK(macPollReceiveTimeTag(s, tag) && tag.time_tag == 2500ULL && !tag.qos_expedited && !tag.egress);
  CHECK(!macPollReceiveTimeTag(s, tag));

  // Ring overflow tracks dropped entries in continuous mode.
  macSetContinuousTimeTag(s, true);
  for (std::uint64_t i = 0U; i < kMacTimeBufferCap + 2U; ++i)
  {
    CHECK(macRecordEgressTimeTag(s, 100ULL + i, static_cast<std::uint8_t>(i), false));
  }
  CHECK(s.sent_time_buf.overflow_n == 2U);
  CHECK(macPollSentTimeTag(s, tag) && tag.time_tag == 102ULL);
  while (macPollSentTimeTag(s, tag)) {}
  macSetContinuousTimeTag(s, false);

  // Responder SET CONTROL Time Sample directive arms both egress & ingress capture.
  macOnTimeSampleDirective(s, 1U);
  CHECK(macTimeTaggingActive(s, false) && macTimeTaggingActive(s, true));
  CHECK(macRecordIngressTimeTag(s, 5000ULL, 3U, false));
  CHECK(!macTimeTaggingActive(s, false));

  // Queue and transmit Type 2 TIME DISTRIBUTION SPDU via MAC Frame Sublayer.
  CHECK(macQueueTimeDistribution(s, td));
  CHECK(macFifoSource(s) == MacFifoSource::spdu);
  const auto td_len = macCopySpdu(s, wire);
  CHECK(td_len.has_value() && *td_len == kType2TimeDistWireOctets);
  const auto dec_td = decodeType2TimeDistSpdu(std::span<const std::byte>(wire.data(), *td_len));
  CHECK(dec_td.has_value() && dec_td->clock_coarse_s == 1234567ULL);
  macOnFifoEmpty(s, now);
  CHECK(!s.time_dist_pending);

  // RX Time Distribution posts notification and stores payload.
  CHECK(macOnTimeDistributionReceived(s, td));
  TimeDistSpdu rx_td{};
  CHECK(macLastRxTimeDistribution(s, rx_td) && rx_td.clock_fine == 0x102030U);
  CHECK(macPollNotify(s) == MacNotify::time_distribution_rx);
}

void test_comm_change_waiting_period_dll156()
{
  auto run_e67 = [](Tick cc_wait_period, bool with_chart) -> Tick {
    MacSession s{};
    MacMib mib = test_mib();
    mib.comm_change_waiting_period = cc_wait_period;
    macInit(s, mib, MacDuplex::half, nullptr, &noEndpointSys(0));
    Tick now = half_caller_to_s50(s);
    if (with_chart)
    {
      macSetChartDispatch(s, [](MacSession& sess, MacChartEvent ev) -> MacChartOutcome {
        if (sess.state == MacState::s58 && ev == MacChartEvent::wt_timeout_tail_idle && sess.y == 2U)
        {
          sess.y = 3U;
          return MacChartOutcome{true, true, MacState::s62,
                                 starcom::ccsds::MacChartEffects::kLoadWtReceiveDuration |
                                     starcom::ccsds::MacChartEffects::kSwitchTxToRx};
        }
        return MacChartOutcome{};
      });
    }
    s.y = 2U;
    s.state = MacState::s58;
    s.wait_armed = true;
    s.wait_left = s.mib.tail_idle_duration;
    now += s.mib.tail_idle_duration;
    macTick(s, now);
    CHECK(s.state == MacState::s62);
    CHECK(s.y == 3U);
    return s.wait_left;
  };
  CHECK(run_e67(0U, false) == 5U);
  CHECK(run_e67(11U, false) == 11U);
  CHECK(run_e67(11U, true) == 11U);
}

void test_mib_p2_untested_rows_dll131_160_176_177_179()
{
  // DLL-160: Hail_Wait_Duration in S36 (E36) exact tick boundary.
  MacSession s{};
  MacMib mib = test_mib();
  mib.hail_wait_duration = 7U;
  macInit(s, mib, MacDuplex::half, nullptr, &noEndpointSys(0));
  Tick now = 0U;
  macSetMode(s, MacMode::connecting_t, now);
  now += mib.carrier_only_duration;
  macTick(s, now);
  now += mib.acquisition_idle_duration;
  macTick(s, now);
  macOnFifoEmpty(s, now);
  now += mib.tail_idle_duration;
  macTick(s, now);
  CHECK(s.state == MacState::s36);
  CHECK(s.wait_left == 7U);
  now += 6U;
  macTick(s, now);
  CHECK(s.state == MacState::s36);
  now += 1U;
  macTick(s, now);
  CHECK(s.state == MacState::s11);

  // Full duplex E8 also tests Hail_Wait_Duration -> hail_repeat notice.
  MacSession s_full{};
  macInit(s_full, mib, MacDuplex::full, nullptr, &noEndpointSys(1));
  Tick tf = 0U;
  macSetMode(s_full, MacMode::connecting_t, tf);
  tf += mib.carrier_only_duration;
  macTick(s_full, tf);
  tf += mib.acquisition_idle_duration;
  macTick(s_full, tf);
  macOnFifoEmpty(s_full, tf);
  tf += mib.tail_idle_duration;
  macTick(s_full, tf);
  CHECK(s_full.state == MacState::s35 && s_full.wait_left == 7U);
  tf += 7U;
  macTick(s_full, tf);
  CHECK(s_full.state == MacState::s31);
  CHECK(macPollNotify(s_full) == MacNotify::hail_repeat);

  // DLL-131, DLL-176, DLL-177, DLL-179: Resync_Waiting_Period repeats SET V(R) until Resync_Lifetime.
  static CoppEndpoint copp{};
  CoppMib cmib{};
  cmib.resync_local = true;
  cmib.synch_timeout = 5U;
  coppInit(copp, cmib, Pcid{0U}, Scid{1U}, Scid{2U}, PortId{1U});
  MacMib rmib = test_mib();
  rmib.resync_waiting_period = 4U;
  rmib.resync_lifetime = 9U;
  macInit(s, rmib, MacDuplex::half, &copp);
  Tick t = half_caller_to_s50(s);
  copp.fop.resync = true;
  copp.fop.state = FopPState::s2_resync;
  macTick(s, t);
  CHECK(s.resync_running && s.setvr_queued);
  CHECK(s.resync_wait_left == 4U && s.resync_life_left == 9U);
  macOnFifoEmpty(s, t);
  CHECK(!s.setvr_queued);
  t += 4U;
  macTick(s, t);
  CHECK(s.setvr_queued && s.resync_wait_left == 4U);  // DLL-179 repeat at period 4
  t += 5U;
  macTick(s, t);
  CHECK(s.resync_abort && !s.resync_running);          // DLL-176 expiry at lifetime 9
  CHECK(macPollNotify(s) == MacNotify::resync_fail);   // DLL-177 failure notification
}

void test_track_p1_source_and_frame_validation()
{
  using starcom::ccsds::FrameValidationStatus;
  using starcom::ccsds::macSetInitializeMode;
  using starcom::ccsds::macSetReceivingScidBuffer;
  using starcom::ccsds::macSetRemotePcid;
  using starcom::ccsds::macSetTestSource;
  using starcom::ccsds::macValidateRxFrame;

  // DLL-75 / DLL-174: remote_scid_buffer seeded from MIB (or COP-P).
  MacMib mib = test_mib();
  mib.local_scid = Scid{2U};
  mib.remote_scid = Scid{9U};
  mib.remote_pcid = Pcid{1U};
  mib.test_source = false;

  MacSession s{};
  macInit(s, mib, MacDuplex::half, nullptr, &noEndpointSys(0));
  CHECK(s.remote_scid_buffer == Scid{9U});
  CHECK(s.mib.remote_pcid == Pcid{1U});
  macSetRemotePcid(s, Pcid{0U});
  CHECK(s.mib.remote_pcid == Pcid{0U});

  // Start session in connecting_l.
  macSetMode(s, MacMode::connecting_l, 0U);
  CHECK(s.session_octets_received == 0U);

  // DLL-165 / DLL-113 b: destination=true validates SCID == local_scid.
  V3Fields wrong_dest{};
  wrong_dest.destination = true;
  wrong_dest.scid = Scid{99U};
  CHECK(macValidateRxFrame(s, wrong_dest, 10U) == FrameValidationStatus::invalid_dest_scid);
  CHECK(s.session_octets_received == 0U);

  V3Fields ok_dest{};
  ok_dest.destination = true;
  ok_dest.scid = Scid{2U};
  ok_dest.pcid = Pcid{1U};
  CHECK(macValidateRxFrame(s, ok_dest, 12U) == FrameValidationStatus::valid);
  CHECK(s.receiving_pcid_valid && s.receiving_pcid_buffer == Pcid{1U});
  CHECK(s.session_octets_received == 12U);

  // DLL-184 a: test_source=false accepts source frames with differing SCIDs.
  V3Fields src_a{};
  src_a.destination = false;
  src_a.scid = Scid{42U};
  CHECK(macValidateRxFrame(s, src_a, 8U) == FrameValidationStatus::valid);
  V3Fields src_b{};
  src_b.destination = false;
  src_b.scid = Scid{77U};
  CHECK(macValidateRxFrame(s, src_b, 8U) == FrameValidationStatus::valid);
  CHECK(s.session_octets_received == 28U);

  // DLL-77 / DLL-108 / DLL-113 c / DLL-184 b.2 / DLL-188: test_source=true auto-latches
  // first source SCID when RECEIVING_SCID_BUFFER is 0 and rejects subsequent mismatches.
  (void)macPollNotify(s);
  macSetTestSource(s, true);
  CHECK(s.receiving_scid_buffer == Scid{0U});
  CHECK(macValidateRxFrame(s, src_a, 10U) == FrameValidationStatus::valid);
  CHECK(s.receiving_scid_buffer == Scid{42U});
  CHECK(!s.receiving_scid_from_directive);
  CHECK(macValidateRxFrame(s, src_b, 10U) == FrameValidationStatus::invalid_source_scid);
  CHECK(s.invalid_frame_source_n == 1U);
  CHECK(macPollNotify(s) == MacNotify::invalid_frame_source);
  CHECK(s.session_octets_received == 38U);

  // Auto-latched RECEIVING_SCID_BUFFER & RECEIVING_PCID_BUFFER clear on enterS1, while
  // session_octets_received survives end_session for Annex D #10 (DLL-195) inspection.
  macSetInitializeMode(s, 50U);
  CHECK(s.receiving_scid_buffer == Scid{0U});
  CHECK(!s.receiving_pcid_valid);
  CHECK(s.session_octets_received == 38U);
  CHECK(macPollNotify(s) == MacNotify::end_session);

  // DLL-85 / DLL-92: SET RECEIVING SCID BUFFER pre-loads SCID and survives enterS1.
  macSetReceivingScidBuffer(s, Scid{55U});
  CHECK(s.receiving_scid_buffer == Scid{55U});
  CHECK(s.receiving_scid_from_directive);
  macSetMode(s, MacMode::connecting_l, 60U);
  CHECK(s.session_octets_received == 0U);
  CHECK(macValidateRxFrame(s, src_a, 6U) == FrameValidationStatus::invalid_source_scid);
  CHECK(s.invalid_frame_source_n == 2U);
  CHECK(macPollNotify(s) == MacNotify::invalid_frame_source);
  V3Fields src_55{};
  src_55.destination = false;
  src_55.scid = Scid{55U};
  CHECK(macValidateRxFrame(s, src_55, 6U) == FrameValidationStatus::valid);
  macSetInitializeMode(s, 70U);
  CHECK(s.receiving_scid_buffer == Scid{55U});
  CHECK(s.session_octets_received == 6U);
}

}  // namespace

int run_mac_tests()
{
  test_set_vr_codec();
  test_s1_initialize();
  test_full_hail_tables();
  test_full_responder_hail();
  test_half_and_simplex();
  test_set_duplex_s1_only();
  test_set_vr_persistent();
  test_mac_event_need_plcw_seen_by_copp();
  test_set_vr_once_then_response();
  test_resync_end_keeps_other_directives();
  test_inbound_set_vr();
  test_set_vr_on_air_round_trip();
  test_plcw_too_small_starts_new_session();
  test_plcw_too_small_retransmit_starts_new_session();
  test_plcw_keeps_counters_unless_too_small();
  test_carrier_loss_caller();
  test_annex_b_codecs();
  test_half_hail_octets();
  run_book_octet_tests();
  test_half_e30_keeps_cop_p();
  test_half_e85_then_hail_keeps_cop_p();
  test_half_e48_e49_carrier();
  test_half_e42_tail_e50_counts_miss();
  test_half_e83_rehail();
  test_half_e83_responder_listens();
  test_half_rehail_while_active();
  test_half_token_octets();
  test_fifo_source_sdu_or_idle_after_plcw();
  test_fifo_source_alternation();
  test_persistence_blocks_user_data_and_offers_owed_plcw();
  test_half_s50_e53_e55_before_e39();
  test_half_comm_change_and_revert();
  test_half_comm_change_ok();
  test_half_comm_change_lifetime_repeats();
  test_half_remote_comm_change_no_echo();
  test_s56_owed_plcw_defers_e66();
  test_half_comm_change_fifo_empty_leaves_s56();
  test_half_s50_e38_token_below_and_off();
  test_half_s52_e64_y1_and_y3();
  test_half_s55_e57_enter_s1();
  test_half_s61_e45_and_e50();
  test_half_s62_carrier_no_e50();
  test_half_wait_expired_other_state();
  test_half_s50_token_fail_caller_full();
  test_half_s50_token_fail_responder_full();
  test_half_s50_token_limit_unarmed_wait();
  test_half_s50_token_limit_one_below_no_notify();
  test_half_lost_partner_counts_to_limit();
  test_half_s50_token_limit_resets_y_and_cvb();
  test_half_s51_e40_and_s52_y0_full();
  test_half_s52_y2_full();
  test_half_s58_full();
  test_half_s60_full();
  test_half_s62_e50_y3_full();
  test_half_s62_e50_y0_full();
  test_plcw_repeat_arms();
  test_plcw_timer_reloads_on_plcw();
  test_plcw_timer_reload_beats_expiry();
  test_plcw_timer_reload_interval_zero();
  test_hail_queue_pl_extensions();
  test_valid_frame_active_clears_token();
  test_valid_frame_s48_e17();
  test_valid_frame_s61_e46();
  test_valid_frame_s61_e68();
  test_valid_frame_s62_y3_e47_then_e68();
  test_valid_frame_s62_y3_bound_decline_falls_back();
  test_valid_frame_s62_y0();
  test_hail_lifetime_fail_keeps_hail_fail();
  test_hail_fail_initialize_clears_seq_queue();
  test_e58_initialize_clears_seq_queue();
  test_hail_ok_stops_hail_lifetime();
  test_half_e38_sets_persistence_when_y_not_0();
  test_e36_carrier_only_notice();
  test_e85_notifies_carrier_loss_timer();
  test_token_pass_limit_notifies_comm_change_failed();
  test_r58_carrier_loss_loads_on_state_conditions();
  test_pa1_responder_has_no_pa1_s2();
  test_first_tick_does_not_consume_uptime();
  test_reconnect_wait_duration_separate_and_boot_s80();
  test_r49_full_duplex_e14_e15_comm_change_queue_and_retry();
  test_r49_full_duplex_e21_e24_rnmd_queue_and_s40_fifo_empty();
  test_b126_phy_data_rate_codecs();
  test_mac_dynamic_maximum_frame_length();
  test_type2_time_dist_spdu_codec();
  test_section5_time_buffers_and_distribution();
  test_comm_change_waiting_period_dll156();
  test_mib_p2_untested_rows_dll131_160_176_177_179();
  test_track_p1_source_and_frame_validation();
  test_heap();
  return g_fails;
}
