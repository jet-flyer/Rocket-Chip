// Host checks for COP-P.
// This file owns the check-fail count.
// No protocol state.
// Book: none.

// IVP increment 2 - COP-P (211.0 section 7 tables). docs/TESTING.md
// FARM-P RE0-RE6; FOP-P SE0-SE4, SE7; canned PLTU -> PLCW; host loop.

#include "heap_trap.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/spdu.h"
#include "starcom/ccsds/v3.h"
#include "starcom/ccsds/space_packet.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

using starcom::ccsds::coppClearQueue;
using starcom::ccsds::coppHandleRequest;
using starcom::ccsds::coppInitialize;
using starcom::ccsds::coppPcid;
using starcom::ccsds::CoppQueue;
using starcom::ccsds::decodePlcw;
using starcom::ccsds::decodePltu;
using starcom::ccsds::decodeUslp;
using starcom::ccsds::decodeV3;
using starcom::ccsds::coppBytesToSend;
using starcom::ccsds::CoppOutput;
using starcom::ccsds::CoppEndpoint;
using starcom::ccsds::CoppEvent;
using starcom::ccsds::coppInit;
using starcom::ccsds::coppInitUslp;
using starcom::ccsds::coppStartSession;
using starcom::ccsds::CoppMib;
using starcom::ccsds::coppMaxFrameLength;
using starcom::ccsds::coppMaxPacketSize;
using starcom::ccsds::coppNextExpFsn;
using starcom::ccsds::coppPollEvent;
using starcom::ccsds::coppReceiveBytes;
using starcom::ccsds::coppReset;
using starcom::ccsds::coppRetransmitCount;
using starcom::ccsds::coppSetMaxFrameLength;
using starcom::ccsds::coppSetPortRxSink;
using starcom::ccsds::coppSetRxSink;
using starcom::ccsds::coppSetSendNoticeSink;
using starcom::ccsds::CoppSendNoticeKind;
using starcom::ccsds::coppExpRadiatedCount;
using starcom::ccsds::coppSeqTransferredCount;
using starcom::ccsds::coppSubmitSdu;
using starcom::ccsds::coppSubmitUserDefined;
using starcom::ccsds::coppSyncLossCount;
using starcom::ccsds::coppPlcwTxCount;
using starcom::ccsds::coppTakeExpeditedSdu;
using starcom::ccsds::coppTakeSeqSdu;
using starcom::ccsds::coppTakeSdu;
using starcom::ccsds::coppTick;
using starcom::ccsds::encodePltu;
using starcom::ccsds::encodeSpacePacket;
using starcom::ccsds::encodeV3;
using starcom::ccsds::Error;
using starcom::ccsds::kCoppTxSduCap;
using starcom::ccsds::kCoppTxWindowCap;
using starcom::ccsds::kFopPSentCap;
using starcom::ccsds::kV3DataMax;
using starcom::ccsds::V3Fields;
using starcom::ccsds::FarmP;
using starcom::ccsds::FarmPDisposition;
using starcom::ccsds::CoppSysVars;
using starcom::ccsds::farmPInit;
using starcom::ccsds::farmPOnFrame;
using starcom::ccsds::farmPReport;
using starcom::ccsds::farmPSetVr;
using starcom::ccsds::FopP;
using starcom::ccsds::FopPSend;
using starcom::ccsds::FopPRequest;
using starcom::ccsds::FopPRequestKind;
using starcom::ccsds::FopPRequestResult;
using starcom::ccsds::FopPState;
using starcom::ccsds::fopPHandleRequest;
using starcom::ccsds::fopPInit;
using starcom::ccsds::fopPNeedFrame;
using starcom::ccsds::fopPOnPlcw;
using starcom::ccsds::fopPReset;
using starcom::ccsds::fopPSetSynchTimeout;
using starcom::ccsds::fopPSetTransmissionWindow;
using starcom::ccsds::fopPTick;
using starcom::ccsds::Pcid;
using starcom::ccsds::Plcw16;
using starcom::ccsds::PortId;
using starcom::ccsds::Scid;
using starcom::ccsds::seqLt;
using starcom::ccsds::SpacePacketFields;
using starcom::ccsds::Tick;
using starcom::ccsds::UslpScid;
using starcom::ccsds::Vcid;
using starcom::ccsds::MapId;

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

void test_seq_compare()
{
  CHECK(!seqLt(0, 0));
  CHECK(seqLt(0, 1));
  CHECK(seqLt(255, 0));
  CHECK(!seqLt(0, 255));
  CHECK(seqLt(10, 20));
  CHECK(!seqLt(20, 10));
}

void test_farm_p_table()
{
  FarmP f{};
  CoppSysVars sys{};
  sys.need_plcw = false;
  sys.need_status_report = false;
  farmPInit(f, sys);
  CHECK(f.v_r == 0);
  CHECK(!f.r_s);
  CHECK(sys.need_plcw);
  CHECK(sys.need_status_report);  // RE0 sets both (7.3.1)

  CHECK(farmPOnFrame(f, sys, false, false, 0) == FarmPDisposition::discarded);

  CHECK(farmPOnFrame(f, sys, true, true, 9) == FarmPDisposition::accepted);
  CHECK(f.expedited_frame_counter == 1);

  CHECK(farmPOnFrame(f, sys, true, false, 0) == FarmPDisposition::accepted);
  CHECK(f.v_r == 1);
  CHECK(!f.r_s);

  CHECK(farmPOnFrame(f, sys, true, false, 3) == FarmPDisposition::discarded);
  CHECK(f.r_s);

  CHECK(farmPOnFrame(f, sys, true, false, 0) == FarmPDisposition::discarded);

  CHECK(farmPOnFrame(f, sys, true, false, 1) == FarmPDisposition::accepted);
  CHECK(f.v_r == 2);
  CHECK(!f.r_s);

  farmPSetVr(f, sys, 10);
  CHECK(f.v_r == 10);
  CHECK(!f.r_s);

  const auto w = farmPReport(f, Pcid{1});
  CHECK(w.report_value == 10);
  CHECK(w.pcid == Pcid{1});
  CHECK(!w.retransmit);
}

void test_fop_p_send_and_ack()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 10;
  FopP f{};
  fopPInit(f, mib);
  CHECK(f.state == FopPState::s1_active);

  CHECK(fopPNeedFrame(f, false, true) == FopPSend::new_seq);
  CHECK(f.last_send_fsn == 0);
  CHECK(f.v_s == 1);
  CHECK(f.sent_n == 1);

  CHECK(fopPNeedFrame(f, true, false) == FopPSend::expedited);
  CHECK(f.last_send_fsn == 0);
  CHECK(f.ve_s == 1);

  // SE1 progressive retransmission: window full or no new SEQ -> resend from NN(R).
  FopP g{};
  CoppMib w1{};
  w1.transmission_window = 1;
  fopPInit(g, w1);
  CHECK(fopPNeedFrame(g, false, true) == FopPSend::new_seq);
  CHECK(fopPNeedFrame(g, false, true) == FopPSend::resend_seq);
  CHECK(g.last_send_fsn == 0);
  CHECK(g.v_s == 1);

  Plcw16 ack{};
  ack.report_value = 1;
  fopPOnPlcw(f, ack, true);
  CHECK(f.nn_r == 1);
  CHECK(f.sent_n == 0);
}

// 211.0-B-6 7.2.3.1.1: every Initialize (SE0, SE7) is counted and the count never
// goes back, so a caller that waits on a Sent-queue frame can see it.
void test_fop_p_initialize_count()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  FopP f{};
  fopPInit(f, mib);
  const std::uint32_t first = f.initialize_n;
  CHECK(first >= 1U);
  CHECK(fopPNeedFrame(f, false, true) == FopPSend::new_seq);
  fopPReset(f);
  CHECK(f.initialize_n == first + 1U);
  CHECK(f.sent_n == 0);

  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  const std::uint32_t base = e.fop.initialize_n;
  coppReset(e);
  CHECK(e.fop.initialize_n == base + 1U);
  coppStartSession(e);
  CHECK(e.fop.initialize_n == base + 2U);
  // coppInit and coppInitUslp continue the count too, so callers need no save and restore.
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  CHECK(e.fop.initialize_n == base + 3U);
  coppInitUslp(e, mib, UslpScid{1}, UslpScid{2}, Vcid{1}, MapId{0});
  CHECK(e.fop.initialize_n == base + 4U);
}

// 211.0-B-6 7.2.3.1.1 d: Initialize clears the Sent queue and the Seq queue.
// coppStartSession (SE0, PA5) used to reset only FopP and leave the Seq queue.
void test_copp_start_session_clears_seq_queue()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  CHECK(e.seq_n == 1U);
  coppStartSession(e);
  CHECK(e.seq_n == 0U);
  CHECK(e.fop.sent_n == 0U);
}

// 7.2.3.1.8 f: Send New SEQ Frame reports V(S). If the encode fails after FOP-P assigned
// the N(S) (here the output span is too small), the report still names that N(S), and the
// frame waits in the Sent queue. The next call sends it as a resend (SE1) with the same N(S).
void test_copp_encode_failure_still_reports_new_seq()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint a{};
  CoppEndpoint b{};
  coppInit(a, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  coppInit(b, mib, Pcid{0}, Scid{2}, Scid{1}, PortId{1});
  a.sys.need_plcw = false;
  b.sys.need_plcw = false;
  SpacePacketFields sp{};
  const std::array<std::byte, 1> user{std::byte{0xAA}};
  std::array<std::byte, 16> pkt{};
  const auto pn = encodeSpacePacket(pkt, sp, user);
  CHECK(pn.has_value());
  CHECK(coppSubmitSdu(a, std::span<const std::byte>(pkt.data(), pn.value_or(0U)), false).has_value());
  const std::uint8_t vs = a.fop.v_s;

  std::array<std::byte, 4> tiny{};
  CHECK(!coppBytesToSend(a, tiny, CoppOutput::u_frame).has_value());
  CHECK(a.fop.last_send_kind == FopPSend::new_seq);
  CHECK(a.fop.last_send_fsn == vs);
  CHECK(a.fop.sent_n == 1U);
  CHECK(a.seq_n == 0U);
  CHECK(coppRetransmitCount(a) == 0U);

  std::array<std::byte, 128> wire{};
  const auto n = coppBytesToSend(a, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(a.fop.last_send_kind == FopPSend::resend_seq);
  CHECK(a.fop.last_send_fsn == vs);
  CHECK(coppRetransmitCount(a) == 1U);
  coppReceiveBytes(b, std::span<const std::byte>(wire.data(), n.value_or(0U)));
  CHECK(b.farm.v_r == static_cast<std::uint8_t>(vs + 1U));
  std::array<std::byte, 16> got{};
  const auto gn = coppTakeSdu(b, got);
  CHECK(gn.has_value() && *gn == pn.value_or(0U));
}

void test_fop_p_invalid_plcw_and_timer()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 5;
  mib.resync_local = true;
  FopP f{};
  fopPInit(f, mib);
  CHECK(fopPNeedFrame(f, false, true) == FopPSend::new_seq);

  Plcw16 ok0{};
  ok0.report_value = 0;
  fopPOnPlcw(f, ok0, true);
  CHECK(f.plcw_heard);

  Plcw16 bad{};
  bad.report_value = 9;  // > V(S)=1
  fopPOnPlcw(f, bad, true);
  CHECK(f.synch_running);

  fopPTick(f, 0);
  CHECK(f.state == FopPState::s1_active);
  fopPTick(f, 5);
  CHECK(f.synch_expired_latched);
  CHECK(!f.plcw_heard);
  CHECK(f.state == FopPState::s2_resync);
  CHECK(fopPNeedFrame(f, false, true) == FopPSend::none);

  Plcw16 ok{};
  ok.report_value = 0;
  fopPOnPlcw(f, ok, true);
  CHECK(f.state == FopPState::s1_active);
  CHECK(f.plcw_heard);

  fopPReset(f);
  CHECK(f.v_s == 0);
  CHECK(f.state == FopPState::s1_active);
  CHECK(!f.plcw_heard);
}

void test_canned_pltu_to_plcw()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint rx{};
  coppInit(rx, mib, Pcid{0}, Scid{2}, Scid{1}, PortId{1});
  CoppEndpoint tx{};
  coppInit(tx, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});

  SpacePacketFields sp{};
  const std::array<std::byte, 1> user{std::byte{0xAA}};
  std::array<std::byte, 16> pkt{};
  const auto pn = encodeSpacePacket(pkt, sp, user);
  CHECK(pn.has_value());
  CHECK(coppSubmitSdu(tx, std::span<const std::byte>(pkt.data(), *pn), false)
            .has_value());

  std::array<std::byte, 128> wire{};
  // Both sides start with NEED_PLCW (RE0 / SE0). Drain those P-frames first.
  const auto p0 = coppBytesToSend(rx, wire, CoppOutput::plcw);
  CHECK(p0.has_value());
  CHECK(*p0 > 0);
  coppReceiveBytes(tx, std::span<const std::byte>(wire.data(), *p0));
  const auto t0 = coppBytesToSend(tx, wire, CoppOutput::plcw);
  CHECK(t0.has_value());
  CHECK(*t0 > 0);
  coppReceiveBytes(rx, std::span<const std::byte>(wire.data(), *t0));

  const auto p1 = coppBytesToSend(tx, wire, CoppOutput::u_frame);
  CHECK(p1.has_value());
  CHECK(*p1 > 0);
  coppReceiveBytes(rx, std::span<const std::byte>(wire.data(), *p1));
  CHECK(coppPollEvent(rx) == CoppEvent::farm_accepted);
  CHECK(rx.farm.v_r == 1);
  std::array<std::byte, 16> sdu{};
  const auto tn = coppTakeSdu(rx, sdu);
  CHECK(tn.has_value());
  CHECK(*tn == *pn);
  CHECK(std::equal(pkt.begin(), pkt.begin() + static_cast<std::ptrdiff_t>(*pn),
                   sdu.begin()));

  const auto p2 = coppBytesToSend(rx, wire, CoppOutput::plcw);
  CHECK(p2.has_value());
  coppReceiveBytes(tx, std::span<const std::byte>(wire.data(), *p2));
  CHECK(tx.fop.sent_n == 0);
  CHECK(tx.fop.nn_r == 1);
}

// A PLCW on the air (211.0-B-6 3.2.4.3.2) for every Report Value. The far
// FOP-P takes N(R) and acknowledges the one frame it sent (7.2.3.3 SE2); its
// FARM-P V(R) does not change. Report Value 3 put directive type '011' (SET
// V(R), B1.5) in the second octet; a receiver that did not read the Format ID
// first took that PLCW as SET V(R).
void test_plcw_on_air_every_report_value()
{
  for (unsigned r = 0; r < 256U; ++r)
  {
    const auto nr = static_cast<std::uint8_t>(r);
    CoppMib mib{};
    mib.transmission_window = 4;
    CoppEndpoint rx{};
    coppInit(rx, mib, Pcid{0}, Scid{2}, Scid{1}, PortId{1});
    CoppEndpoint tx{};
    coppInit(tx, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
    farmPSetVr(rx.farm, rx.sys, nr);
    const auto before = static_cast<std::uint8_t>(nr + 100U);
    tx.farm.v_r = before;
    tx.sys.need_plcw = false;
    tx.fop.v_s = nr;
    tx.fop.vv_s = nr;
    tx.fop.n_r = static_cast<std::uint8_t>(nr - 1U);
    tx.fop.nn_r = static_cast<std::uint8_t>(nr - 1U);
    tx.fop.sent[0] = static_cast<std::uint8_t>(nr - 1U);
    tx.fop.sent_n = 1;
    std::array<std::byte, 64> wire{};
    const auto n = coppBytesToSend(rx, wire, CoppOutput::plcw);
    CHECK(n.has_value() && *n > 0U);
    if (!n.has_value() || *n == 0U)
    {
      continue;
    }
    coppReceiveBytes(tx, std::span<const std::byte>(wire.data(), *n));
    CHECK(tx.fop.nn_r == nr);
    CHECK(tx.fop.sent_n == 0);
    CHECK(tx.farm.v_r == before);
  }
}

void test_uslp_host_loop()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint rx{};
  CoppEndpoint tx{};
  coppInitUslp(rx, mib, UslpScid{2}, UslpScid{1}, Vcid{1}, MapId{0});
  coppInitUslp(tx, mib, UslpScid{1}, UslpScid{2}, Vcid{1}, MapId{0});

  SpacePacketFields sp{};
  const std::array<std::byte, 1> user{std::byte{0xAA}};
  std::array<std::byte, 16> pkt{};
  const auto pn = encodeSpacePacket(pkt, sp, user);
  CHECK(pn.has_value());
  CHECK(coppSubmitSdu(tx, std::span<const std::byte>(pkt.data(), *pn), false)
            .has_value());

  std::array<std::byte, 128> wire{};
  const auto p0 = coppBytesToSend(rx, wire, CoppOutput::plcw);
  CHECK(p0.has_value());
  CHECK(*p0 > 0);
  coppReceiveBytes(tx, std::span<const std::byte>(wire.data(), *p0));
  const auto t0 = coppBytesToSend(tx, wire, CoppOutput::plcw);
  CHECK(t0.has_value());
  CHECK(*t0 > 0);
  coppReceiveBytes(rx, std::span<const std::byte>(wire.data(), *t0));

  const auto p1 = coppBytesToSend(tx, wire, CoppOutput::u_frame);
  CHECK(p1.has_value());
  CHECK(*p1 > 0);
  coppReceiveBytes(rx, std::span<const std::byte>(wire.data(), *p1));
  CHECK(coppPollEvent(rx) == CoppEvent::farm_accepted);
  std::array<std::byte, 16> sdu{};
  const auto tn = coppTakeSdu(rx, sdu);
  CHECK(tn.has_value());
  CHECK(*tn == *pn);
}

// 211.0-B-6 3.2.4.3.2.6.3: Retransmit Flag 1 asks for the expected frame again.
// 7.3.1 RE4 delivers only N(S) = V(R). RE5 drops a gap and sets R(S). RE6 drops a copy.
// 7.2.3.3 SE2, when R(R) is true, sets VV(S) = N(R). SE1 then resends while VV(S) < V(S).
// Turn order is one frame from B, then one from A.
// The second new SEQ PLTU of the four-SDU transfer is lost.
// The next SEQ PLTU opens the gap, so SE1 resends that lost frame and the frame that opened it.
// 7.2.2 d) and 7.3.2 a): after the ack, V(S) = N(R) = V(R).
// 7.2.3.1.3: Synch_Timeout 0 never expires. The timeout here is longer than the loop,
// so SE4 is not the path that recovers the loss.
// The base stays at 4 as before. Report Value 3 was skipped while SPDUs went on
// the air with no Format ID check (a PLCW with second octet 0x03 read as SET
// V(R)); test_plcw_on_air_every_report_value covers every Report Value now.
void test_copp_lossy_loop()
{
  constexpr int kWarm = 2;
  constexpr int kLoss = 4;
  constexpr int kBound = 48;
  constexpr std::uint8_t kBase = 4;
  constexpr std::uint8_t kSeqAfter =
      static_cast<std::uint8_t>(kBase + kWarm + kLoss);

  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 80;
  CoppEndpoint b{};
  CoppEndpoint a{};
  coppInitUslp(b, mib, UslpScid{2}, UslpScid{1}, Vcid{1}, MapId{0});
  coppInitUslp(a, mib, UslpScid{1}, UslpScid{2}, Vcid{1}, MapId{0});

  Tick now = 1;
  std::array<std::byte, 128> wire{};
  const auto pass_frame = [&](CoppEndpoint& from, CoppEndpoint& to, CoppOutput output) -> std::size_t
  {
    const auto n = coppBytesToSend(from, wire, output);
    CHECK(n.has_value());
    if (!n.has_value() || *n == 0)
    {
      return 0;
    }
    coppReceiveBytes(to, std::span<const std::byte>(wire.data(), *n));
    return *n;
  };
  const auto require_frame = [&](CoppEndpoint& from, CoppEndpoint& to, CoppOutput output)
  {
    CHECK(pass_frame(from, to, output) > 0);
  };

  coppTick(a, now);
  coppTick(b, now);
  require_frame(b, a, CoppOutput::plcw);
  require_frame(a, b, CoppOutput::plcw);
  CHECK(!a.sys.need_plcw);
  CHECK(!b.sys.need_plcw);

  // Both ends already agree at 0. Move the base to 4 before any user SDU.
  a.fop.v_s = kBase;
  a.fop.vv_s = kBase;
  a.fop.n_r = kBase;
  a.fop.nn_r = kBase;
  farmPSetVr(b.farm, b.sys, kBase);
  require_frame(b, a, CoppOutput::plcw);
  CHECK(a.fop.nn_r == kBase);
  CHECK(b.farm.v_r == kBase);
  CHECK(!b.sys.need_plcw);

  struct Held
  {
    std::array<std::byte, 16> bytes{};
    std::size_t n = 0;
  };
  std::array<Held, kWarm + kLoss> want{};
  int got = 0;
  std::array<Held, kWarm + kLoss> have{};

  const auto submit = [&](int index, std::uint8_t mark)
  {
    SpacePacketFields sp{};
    sp.seq_count = static_cast<std::uint16_t>(index);
    const std::array<std::byte, 1> user{std::byte{mark}};
    const auto pn = encodeSpacePacket(want[static_cast<std::size_t>(index)].bytes, sp,
                                       user);
    CHECK(pn.has_value());
    if (!pn.has_value())
    {
      return;
    }
    want[static_cast<std::size_t>(index)].n = *pn;
    const auto sub = coppSubmitSdu(
        a,
        std::span<const std::byte>(want[static_cast<std::size_t>(index)].bytes.data(),
                                   *pn),
        false);
    CHECK(sub.has_value());
  };
  const auto drain = [&]()
  {
    for (int k = 0; k < kLoss; ++k)
    {
      std::array<std::byte, 16> sdu{};
      const auto tn = coppTakeSdu(b, sdu);
      CHECK(tn.has_value());
      if (!tn.has_value() || *tn == 0)
      {
        return;
      }
      CHECK(got < kWarm + kLoss);
      if (got >= kWarm + kLoss)
      {
        return;
      }
      std::copy_n(sdu.begin(), *tn, have[static_cast<std::size_t>(got)].bytes.begin());
      have[static_cast<std::size_t>(got)].n = *tn;
      ++got;
    }
  };

  for (int i = 0; i < kWarm; ++i)
  {
    submit(i, static_cast<std::uint8_t>(0x10u + i));
    bool acked = false;
    for (int step = 0; step < kBound; ++step)
    {
      ++now;
      coppTick(a, now);
      coppTick(b, now);
      // test stand-in for selection, PLCW first; not the 4.1.3.3 order
      (void)pass_frame(b, a, b.sys.need_plcw ? CoppOutput::plcw : CoppOutput::u_frame);
      const bool plc = a.sys.need_plcw;
      const std::uint8_t vs = a.fop.v_s;
      const auto n = coppBytesToSend(a, wire, plc ? CoppOutput::plcw : CoppOutput::u_frame);
      CHECK(n.has_value());
      if (n.has_value() && *n > 0)
      {
        CHECK(plc || a.fop.v_s != vs);
        coppReceiveBytes(b, std::span<const std::byte>(wire.data(), *n));
      }
      drain();
      if (got == i + 1 && a.fop.sent_n == 0 && a.fop.v_s == a.fop.nn_r)
      {
        acked = true;
        break;
      }
    }
    CHECK(acked);
  }
  CHECK(got == kWarm);
  CHECK(a.fop.v_s == static_cast<std::uint8_t>(kBase + kWarm));
  CHECK(b.farm.v_r == static_cast<std::uint8_t>(kBase + kWarm));

  const std::uint32_t rtx_before = coppRetransmitCount(a);
  for (int i = 0; i < kLoss; ++i)
  {
    submit(kWarm + i, static_cast<std::uint8_t>(0x40u + i));
  }

  int new_seen = 0;
  int resend_n = 0;
  std::uint8_t dropped_fsn = 0;
  std::array<std::uint8_t, 4> resent_fsn{};
  bool done = false;
  for (int step = 0; step < kBound; ++step)
  {
    ++now;
    coppTick(a, now);
    coppTick(b, now);
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    (void)pass_frame(b, a, b.sys.need_plcw ? CoppOutput::plcw : CoppOutput::u_frame);
    const bool plc = a.sys.need_plcw;
    const std::uint8_t vs = a.fop.v_s;
    const auto n = coppBytesToSend(a, wire, plc ? CoppOutput::plcw : CoppOutput::u_frame);
    CHECK(n.has_value());
    if (n.has_value() && *n > 0 && !plc)
    {
      if (a.fop.v_s != vs)
      {
        ++new_seen;
        if (new_seen == 2)
        {
          dropped_fsn = a.fop.last_send_fsn;
        }
        else
        {
          coppReceiveBytes(b, std::span<const std::byte>(wire.data(), *n));
        }
      }
      else
      {
        CHECK(resend_n < 4);
        if (resend_n < 4)
        {
          resent_fsn[static_cast<std::size_t>(resend_n)] = a.fop.last_send_fsn;
        }
        ++resend_n;
        coppReceiveBytes(b, std::span<const std::byte>(wire.data(), *n));
      }
    }
    else if (n.has_value() && *n > 0)
    {
      coppReceiveBytes(b, std::span<const std::byte>(wire.data(), *n));
    }
    else
    {
      /* no action: A sent nothing on this step (no octets, or an error the CHECK above reports) */
    }
    drain();
    if (got == kWarm + kLoss && new_seen == kLoss && a.fop.sent_n == 0 &&
        a.fop.v_s == a.fop.nn_r)
    {
      done = true;
      break;
    }
  }
  CHECK(done);

  const std::uint32_t rtx_delta = coppRetransmitCount(a) - rtx_before;
  std::fprintf(stderr,
               "t0 lossy resend_pltu=%d counter_delta=%u dropped_fsn=%u "
               "resent_fsn=%u,%u v_s=%u n_r=%u v_r=%u\n",
               resend_n, rtx_delta, dropped_fsn,
               resend_n > 0 ? resent_fsn[0] : 0u, resend_n > 1 ? resent_fsn[1] : 0u,
               a.fop.v_s, a.fop.n_r, b.farm.v_r);

  CHECK(got == kWarm + kLoss);
  for (int i = 0; i < kWarm + kLoss; ++i)
  {
    CHECK(have[static_cast<std::size_t>(i)].n == want[static_cast<std::size_t>(i)].n);
    CHECK(std::equal(want[static_cast<std::size_t>(i)].bytes.begin(),
                     want[static_cast<std::size_t>(i)].bytes.begin() +
                         static_cast<std::ptrdiff_t>(want[static_cast<std::size_t>(i)].n),
                     have[static_cast<std::size_t>(i)].bytes.begin()));
  }
  CHECK(resend_n >= 1);
  CHECK(resend_n == 2);
  CHECK(dropped_fsn == static_cast<std::uint8_t>(kBase + kWarm + 1));
  CHECK(resent_fsn[0] == static_cast<std::uint8_t>(kBase + kWarm + 1));
  CHECK(resent_fsn[1] == static_cast<std::uint8_t>(kBase + kWarm + 2));
  CHECK(rtx_delta == static_cast<std::uint32_t>(resend_n));
  CHECK(a.fop.v_s == kSeqAfter);
  CHECK(a.fop.n_r == kSeqAfter);
  CHECK(a.fop.nn_r == kSeqAfter);
  CHECK(b.farm.v_r == kSeqAfter);
  CHECK(a.fop.state == FopPState::s1_active);
  CHECK(coppRetransmitCount(b) == 0u);
  CHECK(coppRetransmitCount(a) == static_cast<std::uint32_t>(resend_n));
  const std::uint32_t a_rtx = coppRetransmitCount(a);
  const std::uint32_t a_sync = coppSyncLossCount(a);
  coppReset(a);
  CHECK(coppRetransmitCount(a) == a_rtx);
  CHECK(coppSyncLossCount(a) == a_sync);
}

// The PLCW SPDU inside one PLTU on the wire (V-3 or USLP).
Plcw16 plcw_in_pltu(std::span<const std::byte> wire)
{
  Plcw16 w{};
  const auto pltu = decodePltu(wire);
  CHECK(pltu.has_value());
  if (!pltu.has_value())
  {
    return w;
  }
  std::span<const std::byte> data{};
  if (const auto u = decodeUslp(pltu->frame))
  {
    CHECK(u->fields.protocol_control);
    data = u->tfdz;
  }
  else if (const auto v3 = decodeV3(pltu->frame))
  {
    CHECK(v3->fields.p_frame);
    data = v3->data;
  }
  const auto plcw = decodePlcw(data);
  CHECK(plcw.has_value());
  if (plcw.has_value())
  {
    w = *plcw;
  }
  return w;
}

// The PCID bit of the V-3 frame header of one PLTU on the wire (211.0-B-6 3.2.2.7.1).
Pcid v3_header_pcid(std::span<const std::byte> wire)
{
  const auto pltu = decodePltu(wire);
  CHECK(pltu.has_value());
  if (!pltu.has_value())
  {
    return Pcid{0};
  }
  const auto v3 = decodeV3(pltu->frame);
  CHECK(v3.has_value());
  return v3.has_value() ? v3->fields.pcid : Pcid{0};
}

// Sends the next PLTU from `from` to `to`, unless drop is true. Returns the octets sent.
std::size_t pass_pltu(CoppEndpoint& from, CoppEndpoint& to, std::span<std::byte> wire, CoppOutput output,
                      bool drop = false)
{
  const auto n = coppBytesToSend(from, wire, output);
  CHECK(n.has_value() && *n > 0U);
  if (!n.has_value() || *n == 0U)
  {
    return 0U;
  }
  if (!drop)
  {
    coppReceiveBytes(to, wire.first(*n));
  }
  return *n;
}

// Before a reset: e has sent its PLCW and two SEQ frames, but only the first SEQ frame reached
// the peer. The peer's PLCW (Report Value 1) acknowledges it, so NN(R) is 1 and one frame stays
// in the Sent queue. One more SDU waits in the Seq queue. The peer has also sent one SEQ frame
// to e, so e's FARM-P V(R) is 1.
void load_before_reset(CoppEndpoint& e, CoppEndpoint& peer)
{
  std::array<std::byte, 256> wire{};
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  for (int i = 0; i < 3; ++i)
  {
    CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  }
  CHECK(e.seq_n == 3U);
  e.sys.need_plcw = true;
  // NEED_PLCW comes before any SDU (table 6-14): i 0 is the PLCW, i 1 and i 2 are SEQ frames.
  for (int i = 0; i < 3; ++i)
  {
    (void)pass_pltu(e, peer, wire, i == 0 ? CoppOutput::plcw : CoppOutput::u_frame, i != 1);
  }
  CHECK(e.fop.v_s == 2U);
  CHECK(e.fop.sent_n == 2U);
  CHECK(e.seq_n == 1U);
  CHECK(peer.farm.v_r == 1U);

  // The peer's PLCW back to e: FOP-P SE2, NN(R) 1.
  (void)pass_pltu(peer, e, wire, CoppOutput::plcw);
  CHECK(e.fop.nn_r == 1U);
  CHECK(e.fop.sent_n == 1U);

  // One SEQ frame from the peer to e: e's FARM-P V(R) 1, and the SDU waits in e's rx queue.
  CHECK(coppSubmitSdu(peer, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  for (int i = 0; i < 2; ++i)
  {
    // test stand-in for selection, PLCW first; not the 4.1.3.3 order
    (void)pass_pltu(peer, e, wire, peer.sys.need_plcw ? CoppOutput::plcw : CoppOutput::u_frame);  // the peer's PLCW if NEED_PLCW, then the SEQ frame
    if (e.farm.v_r == 1U)
    {
      break;
    }
  }
  CHECK(e.farm.v_r == 1U);
  CHECK(e.rx_n == 1U);
  CHECK(e.farm_accepted_latched);
}

void check_setup_kept(CoppEndpoint const& e, std::uint8_t window, Tick synch_timeout,
                      bool resync_local)
{
  CHECK(e.fop.mib.transmission_window == window);
  CHECK(e.fop.mib.synch_timeout == synch_timeout);
  CHECK(e.fop.mib.resync_local == resync_local);
}

// Session startup (coppReset): setup kept; V(S), NN(R), Sent and Seq cleared; FARM-P reset
// (RE0); initialize_n + 1; the I/O queues kept.
void check_session_startup_reset(CoppEndpoint& e, CoppEndpoint& peer)
{
  load_before_reset(e, peer);
  const std::uint8_t window = e.fop.mib.transmission_window;
  const Tick synch_timeout = e.fop.mib.synch_timeout;
  const bool resync_local = e.fop.mib.resync_local;
  const std::uint32_t initialize_n = e.fop.initialize_n;

  coppReset(e);

  check_setup_kept(e, window, synch_timeout, resync_local);
  CHECK(e.fop.v_s == 0U);
  CHECK(e.fop.nn_r == 0U);
  CHECK(e.fop.sent_n == 0U);
  CHECK(e.seq_n == 0U);
  CHECK(e.farm.v_r == 0U);
  CHECK(e.sys.need_plcw);
  CHECK(e.fop.initialize_n == initialize_n + 1U);
  CHECK(e.rx_n == 1U);
  CHECK(e.farm_accepted_latched);
}

void test_copp_reset_uslp_session_startup()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 10;
  mib.resync_local = true;
  CoppEndpoint e{};
  CoppEndpoint peer{};
  // VCID 0x20: the first bit (MSB) of the 6-bit VCID is 1, so the PCID is 1 (732.1-B-3 C1.7).
  coppInitUslp(e, mib, UslpScid{5}, UslpScid{6}, Vcid{0x20}, MapId{2});
  coppInitUslp(peer, mib, UslpScid{6}, UslpScid{5}, Vcid{0x20}, MapId{2});
  CHECK(e.uslp);
  CHECK(coppPcid(e) == Pcid{1});

  std::array<std::byte, 256> wire{};
  auto n = coppBytesToSend(e, wire, CoppOutput::plcw);  // NEED_PLCW: the PLCW
  CHECK(n.has_value() && *n > 0U);
  CHECK(plcw_in_pltu(std::span<const std::byte>(wire.data(), n.value_or(0U))).pcid == Pcid{1});
  e.sys.need_plcw = true;

  check_session_startup_reset(e, peer);

  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(plcw_in_pltu(std::span<const std::byte>(wire.data(), n.value_or(0U))).pcid == Pcid{1});
  CHECK(e.uslp);
  CHECK(e.uslp_local == UslpScid{5});
  CHECK(e.uslp_remote == UslpScid{6});
  CHECK(e.vcid == Vcid{0x20});
  CHECK(e.map_id == MapId{2});
}

void test_copp_reset_v3_session_startup()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 10;
  mib.resync_local = true;
  CoppEndpoint e{};
  CoppEndpoint peer{};
  coppInit(e, mib, Pcid{1}, Scid{1}, Scid{2}, PortId{3});
  coppInit(peer, mib, Pcid{1}, Scid{2}, Scid{1}, PortId{3});
  CHECK(!e.uslp);
  CHECK(coppPcid(e) == Pcid{1});

  std::array<std::byte, 256> wire{};
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  auto n = coppBytesToSend(e, wire, CoppOutput::plcw);  // NEED_PLCW: the PLCW
  CHECK(n.has_value() && *n > 0U);
  CHECK(plcw_in_pltu(std::span<const std::byte>(wire.data(), n.value_or(0U))).pcid == Pcid{1});
  e.sys.need_plcw = false;  // so the next PLTU is the expedited U-frame, not a PLCW
  // A V-3 U-frame (expedited) carries the PCID in its frame header, from the same accessor.
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), true).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(v3_header_pcid(std::span<const std::byte>(wire.data(), n.value_or(0U))) == Pcid{1});
  CHECK(!e.exp_full);

  check_session_startup_reset(e, peer);

  CHECK(!e.uslp);
  CHECK(e.pcid == Pcid{1});
  CHECK(e.local_scid == Scid{1});
  CHECK(e.remote_scid == Scid{2});
  CHECK(e.port_id == PortId{3});
  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(plcw_in_pltu(std::span<const std::byte>(wire.data(), n.value_or(0U))).pcid == Pcid{1});
}

// SE7 (Reset Request): Initialize only. FOP-P and the Sent and Seq queues reset; FARM-P, V(R)
// included, stays. Initialize sets NEED_PLCW and NEED_STATUS_REPORT true (7.2.3.1.1 c).
void test_copp_se7_initialize_keeps_farm_p()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 10;
  mib.resync_local = true;
  CoppEndpoint e{};
  CoppEndpoint peer{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  coppInit(peer, mib, Pcid{0}, Scid{2}, Scid{1}, PortId{1});
  load_before_reset(e, peer);
  const std::uint32_t initialize_n = e.fop.initialize_n;
  e.sys.need_plcw = false;  // the one NEED_PLCW: Initialize must set it again
  e.sys.need_status_report = false;

  coppInitialize(e);

  CHECK(e.fop.v_s == 0U);
  CHECK(e.fop.nn_r == 0U);
  CHECK(e.fop.sent_n == 0U);
  CHECK(e.seq_n == 0U);
  CHECK(e.fop.initialize_n == initialize_n + 1U);
  CHECK(e.farm.v_r == 1U);
  CHECK(e.sys.need_plcw);
  CHECK(e.sys.need_status_report);
  CHECK(!e.farm.r_s);
  CHECK(e.farm.expedited_frame_counter == 0U);
  CHECK(e.rx_n == 1U);
}

// A session startup keeps a queued expedited frame and an undelivered received SDU. The CLEAR
// QUEUE directive (coppClearQueue) empties them.
void test_copp_reset_keeps_io_queues()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  CoppEndpoint peer{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  coppInit(peer, mib, Pcid{0}, Scid{2}, Scid{1}, PortId{1});
  load_before_reset(e, peer);
  const std::array<std::byte, 3> exp{std::byte{7}, std::byte{8}, std::byte{9}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(exp.data(), exp.size()), true).has_value());
  CHECK(e.exp_full);
  CHECK(e.rx_n == 1U);

  coppReset(e);

  CHECK(e.exp_full);
  CHECK(e.exp_len == exp.size());
  CHECK(e.exp_q[0] == std::byte{7});
  CHECK(e.rx_n == 1U);

  coppClearQueue(e, CoppQueue::expedited);
  CHECK(!e.exp_full);
  CHECK(e.exp_len == 0U);
  CHECK(e.rx_n == 1U);
  coppClearQueue(e, CoppQueue::receive);
  CHECK(e.rx_n == 0U);
  CHECK(!e.farm_accepted_latched);
}
// R-50 Option A (6.2.3.6.2): selecting the PLCW for output clears NEED_PLCW and NEED_STATUS_REPORT. There is no
// Type 3 status report SPDU (DLL-24), so the PLCW is the status report. RE0 (farmPInit) and Initialize (SE7) set both.
void test_copp_plcw_clears_both_flags()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  e.sys.need_plcw = true;
  e.sys.need_status_report = true;
  std::array<std::byte, 64> wire{};
  const auto n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  const auto pltu = decodePltu(std::span<const std::byte>(wire.data(), n.value_or(0U)));
  CHECK(pltu.has_value());
  if (pltu.has_value())
  {
    const auto v3 = decodeV3(pltu->frame);
    CHECK(v3.has_value() && v3->fields.p_frame);
  }
  CHECK(!e.sys.need_plcw);
  CHECK(!e.sys.need_status_report);

  farmPInit(e.farm, e.sys);
  CHECK(e.sys.need_plcw);
  CHECK(e.sys.need_status_report);

  e.sys.need_plcw = false;
  e.sys.need_status_report = false;
  coppInitialize(e);
  CHECK(e.sys.need_plcw);
  CHECK(e.sys.need_status_report);
}

// 4.1.3.3 notes 2 and 3: a PLCW sent sets U-frame_last_sent false, a U-frame sent sets it true. Inside the U-frame
// request FOP-P SE1 (7.2.3.3) gives the expedited frame before the sequence-controlled one.
void test_copp_uframe_last_sent_alternation()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), true).has_value());
  std::array<std::byte, 128> wire{};
  auto n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(!e.sys.u_frame_last_sent);
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(e.fop.last_send_kind == FopPSend::expedited);
  CHECK(e.sys.u_frame_last_sent);
  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(!e.sys.u_frame_last_sent);
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(e.fop.last_send_kind == FopPSend::new_seq);
  CHECK(e.sys.u_frame_last_sent);
}

// 4.1.3.3 note 1: U-frame_last_sent is true at session start. Initialize alone (SE7) leaves it.
void test_copp_uframe_last_sent_session_start()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  e.sys.u_frame_last_sent = false;
  coppStartSession(e);
  CHECK(e.sys.u_frame_last_sent);
  e.sys.u_frame_last_sent = false;
  coppInitialize(e);
  CHECK(!e.sys.u_frame_last_sent);
  e.sys.u_frame_last_sent = true;
  std::array<std::byte, 128> wire{};
  auto n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(!e.sys.u_frame_last_sent);
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(e.sys.u_frame_last_sent);
}

// COP-P builds only the unit it is asked for. A U-frame request with nothing to send (or in S2, where SE1 is N/A)
// returns 0 and changes nothing; a PLCW request builds the PLCW and leaves the queues and V(S) alone.
void test_copp_output_refuses_unit_it_cannot_fill()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 5;
  mib.resync_local = true;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  e.sys.need_plcw = true;
  e.sys.need_status_report = true;
  const std::uint8_t vs = e.fop.v_s;
  const std::uint8_t vvs = e.fop.vv_s;
  const auto sent_n = e.fop.sent_n;
  const bool ufls = e.sys.u_frame_last_sent;
  std::array<std::byte, 128> wire{};
  auto n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n == 0U);
  CHECK(e.fop.last_send_kind == FopPSend::none);
  CHECK(e.fop.v_s == vs);
  CHECK(e.fop.vv_s == vvs);
  CHECK(e.fop.sent_n == sent_n);
  CHECK(e.sys.need_plcw);
  CHECK(e.sys.need_status_report);
  CHECK(e.sys.u_frame_last_sent == ufls);

  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(e.seq_n == 1U);
  CHECK(!e.exp_full);
  CHECK(e.fop.v_s == vs);
  CHECK(e.fop.sent_n == sent_n);

  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), true).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(e.fop.last_send_kind == FopPSend::expedited);
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(e.fop.last_send_kind == FopPSend::new_seq);

  // S2 Resync: an invalid PLCW, then the synch timer runs out (as in test_fop_p_invalid_plcw_and_timer).
  Plcw16 bad{};
  bad.report_value = 9;  // > V(S)=1
  fopPOnPlcw(e.fop, bad, true);
  fopPTick(e.fop, 0);
  fopPTick(e.fop, 5);
  CHECK(e.fop.state == FopPState::s2_resync);
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), true).has_value());
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  const std::uint8_t vs2 = e.fop.v_s;
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n == 0U);
  CHECK(e.exp_full);
  CHECK(e.seq_n == 1U);
  CHECK(e.fop.v_s == vs2);
  CHECK(e.fop.last_send_kind == FopPSend::none);
  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
}

// 6.3.1.4.3: a PLCW sent asks the MAC to reload the PLCW TIMER. A U-frame does not.
void test_copp_plcw_sets_timer_reload()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  CHECK(!e.sys.plcw_timer_reload);
  std::array<std::byte, 128> wire{};
  auto n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(e.sys.plcw_timer_reload);
  e.sys.plcw_timer_reload = false;
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(!e.sys.plcw_timer_reload);
}

// R-63 item 8a: each PLCW selected for output adds one to plcw_tx_n. A U-frame does not. Neither
// coppInitialize nor coppReset clears it. Both framings count.
void test_copp_plcw_tx_count()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  CHECK(coppPlcwTxCount(e) == 0U);
  std::array<std::byte, 128> wire{};
  auto n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(coppPlcwTxCount(e) == 1U);
  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(coppPlcwTxCount(e) == 2U);
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  CHECK(coppPlcwTxCount(e) == 2U);
  coppInitialize(e);
  CHECK(coppPlcwTxCount(e) == 2U);
  coppReset(e);
  CHECK(coppPlcwTxCount(e) == 2U);
  // USLP framing counts too.
  CoppEndpoint u{};
  coppInit(u, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  coppInitUslp(u, mib, UslpScid{1}, UslpScid{2}, Vcid{1}, MapId{0});
  n = coppBytesToSend(u, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  CHECK(coppPlcwTxCount(u) == 1U);
}

// 211.0-B-6 §3.2.2.11.3 (R-52, DLL-12): PLCWs and Expedited U-frames share one
// monotonic modulo-256 EXP_FSN (VE(S)) per PCID on both V-3 and USLP.
void test_r52_exp_fsn_monotonic_plcw_and_uframe()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  std::array<std::byte, 128> wire{};

  // Opening PLCW gets EXP_FSN 0.
  auto n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  auto pltu = decodePltu(std::span<const std::byte>(wire.data(), *n));
  CHECK(pltu.has_value());
  auto v3 = decodeV3(pltu->frame);
  CHECK(v3.has_value() && v3->fields.p_frame && v3->fields.qos_expedited);
  CHECK(v3->fields.fsn == 0U);
  CHECK(e.fop.ve_s == 1U);

  // Expedited U-frame gets EXP_FSN 1.
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), true).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  pltu = decodePltu(std::span<const std::byte>(wire.data(), *n));
  v3 = decodeV3(pltu->frame);
  CHECK(v3.has_value() && !v3->fields.p_frame && v3->fields.qos_expedited);
  CHECK(v3->fields.fsn == 1U);

  // Sequence Controlled U-frame keeps independent SEQ_CTRL_FSN 0.
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  n = coppBytesToSend(e, wire, CoppOutput::u_frame);
  CHECK(n.has_value() && *n > 0U);
  pltu = decodePltu(std::span<const std::byte>(wire.data(), *n));
  v3 = decodeV3(pltu->frame);
  CHECK(v3.has_value() && !v3->fields.qos_expedited && v3->fields.fsn == 0U);

  // Next PLCW gets EXP_FSN 2, and wrap 255 -> 0 works.
  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  v3 = decodeV3(decodePltu(std::span<const std::byte>(wire.data(), *n))->frame);
  CHECK(v3.has_value() && v3->fields.fsn == 2U);

  e.fop.ve_s = 255U;
  n = coppBytesToSend(e, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  v3 = decodeV3(decodePltu(std::span<const std::byte>(wire.data(), *n))->frame);
  CHECK(v3.has_value() && v3->fields.fsn == 255U && e.fop.ve_s == 0U);

  // USLP PLCW carries monotonic EXP_FSN in VCF count too.
  CoppEndpoint u{};
  coppInitUslp(u, mib, UslpScid{1}, UslpScid{2}, Vcid{1}, MapId{0});
  n = coppBytesToSend(u, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  auto uslp = decodeUslp(decodePltu(std::span<const std::byte>(wire.data(), *n))->frame);
  CHECK(uslp.has_value() && uslp->fields.vcf_count == 0U);
  n = coppBytesToSend(u, wire, CoppOutput::plcw);
  CHECK(n.has_value() && *n > 0U);
  uslp = decodeUslp(decodePltu(std::span<const std::byte>(wire.data(), *n))->frame);
  CHECK(uslp.has_value() && uslp->fields.vcf_count == 1U);
}

// 211.0-B-6 §7.3.3 (R-47, DLL-140): FARM-P passes every valid Expedited and
// in-sequence U-frame directly to the I/O-sublayer sink without internal rx_q
// depth limits or 64-octet truncation/drops (up to kV3DataMax = 2043 octets).
void test_r47_direct_rx_sink_no_drops_and_full_v3_max()
{
  struct SinkState
  {
    std::size_t count = 0;
    std::size_t last_len = 0;
    bool last_exp = false;
    std::byte last_first{};
    std::byte last_end{};
  };
  auto sink = [](void* ctx, std::span<const std::byte> data, bool exp) noexcept {
    auto* st = static_cast<SinkState*>(ctx);
    ++st->count;
    st->last_len = data.size();
    st->last_exp = exp;
    if (!data.empty())
    {
      st->last_first = data.front();
      st->last_end = data.back();
    }
  };

  CoppMib mib{};
  mib.transmission_window = 4;
  CoppEndpoint rx{};
  coppInit(rx, mib, Pcid{0}, Scid{2}, Scid{1}, PortId{1});
  SinkState st{};
  coppSetRxSink(rx, +sink, &st);

  // Send 10 back-to-back U-frames (well past legacy kCoppSeqSlots = 4), alternating
  // Sequence Controlled and Expedited, including a max-size 2043-octet V-3 frame.
  static std::array<std::byte, kV3DataMax> big_payload{};
  big_payload.front() = std::byte{0x5A};
  big_payload.back() = std::byte{0xA5};
  static std::array<std::byte, 2048> frame_buf{};
  static std::array<std::byte, 2060> pltu_buf{};

  std::uint8_t seq_fsn = 0;
  for (std::size_t i = 0; i < 10U; ++i)
  {
    const bool exp = (i % 2U) == 1U;
    const std::size_t len = (i == 9U) ? kV3DataMax : (100U + i);
    V3Fields hdr{};
    hdr.scid = Scid{2};
    hdr.destination = true;
    hdr.pcid = Pcid{0};
    hdr.port_id = PortId{1};
    hdr.qos_expedited = exp;
    hdr.fsn = exp ? static_cast<std::uint8_t>(i) : seq_fsn++;
    const auto vn = encodeV3(frame_buf, hdr, std::span<const std::byte>(big_payload.data(), len));
    CHECK(vn.has_value());
    const auto pn = encodePltu(pltu_buf, std::span<const std::byte>(frame_buf.data(), *vn));
    CHECK(pn.has_value());
    coppReceiveBytes(rx, std::span<const std::byte>(pltu_buf.data(), *pn));
    CHECK(st.count == i + 1U);
    CHECK(st.last_len == len);
    CHECK(st.last_exp == exp);
  }
  CHECK(rx.farm.v_r == 5U);
  CHECK(rx.farm.expedited_frame_counter == 5U);
  CHECK(rx.rx_n == 0U);  // bypassed rx_q
  CHECK(st.last_len == kV3DataMax);
  CHECK(st.last_first == std::byte{0x5A});
  CHECK(st.last_end == std::byte{0xA5});

  // coppReset / coppInitialize keep the registered sink wiring.
  coppReset(rx);
  CHECK(rx.rx_sink == +sink);
  CHECK(rx.rx_sink_ctx == &st);
}

// 211.0-B-6 §4.4.2.1 b (DLL-168): MIB Maximum_Packet_Size enforcement and
// compile-time TX window/SDU decoupling from kFopPSentCap (127).
void test_dll168_maximum_packet_size_and_tx_window_decoupling()
{
  CHECK(kFopPSentCap == 127U);
  CHECK(kCoppTxWindowCap <= kFopPSentCap);
  CHECK(kCoppTxSduCap >= 256U);

  CoppMib mib{};
  mib.transmission_window = 127U;  // exceeds compiled TX window -> clamped to kCoppTxWindowCap
  mib.maximum_packet_size = 120U;
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  CHECK(e.fop.mib.transmission_window == kCoppTxWindowCap);
  CHECK(coppMaxPacketSize(e) == 120U);

  std::array<std::byte, 121> buf{};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(buf.data(), 120U), true).has_value());
  const auto over_sp = coppSubmitSdu(e, std::span<const std::byte>(buf.data(), 121U), false);
  CHECK(!over_sp.has_value() && over_sp.error() == Error::v3_length_oob);
  const auto over_ud = coppSubmitUserDefined(e, std::span<const std::byte>(buf.data(), 121U), false);
  CHECK(!over_ud.has_value() && over_ud.error() == Error::v3_length_oob);

  // Default 0 resolves to kCoppTxSduCap.
  CoppMib def_mib{};
  coppInit(e, def_mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  CHECK(coppMaxPacketSize(e) == kCoppTxSduCap);
  CHECK(e.fop.mib.maximum_packet_size == kCoppTxSduCap);
}

// R-51 / DLL-125 / DLL-133 (211.0-B-6 §7.2.3.3): SE2 in S2 Resync checks only
// Resync_Response (R(R)=false and N(R)==NN(R)) and does not run S1 Store actions
// (sentPopFront, VV(S), NN(R), RR(R), Clear SYNCH_TIMER). Also tests RR(R) (DLL-125).
void test_r51_fop_p_s2_se2_no_s1_store_and_resync_response()
{
  CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = 5;
  mib.resync_local = true;
  FopP f{};
  fopPInit(f, mib);

  CHECK(fopPNeedFrame(f, false, true) == FopPSend::new_seq);
  CHECK(fopPNeedFrame(f, false, true) == FopPSend::new_seq);
  CHECK(f.v_s == 2U);
  CHECK(f.vv_s == 2U);
  CHECK(f.sent_n == 2U);
  CHECK(f.nn_r == 0U);

  // DLL-125: valid PLCW with R(R)=true sets RR(R)=true; subsequent R(R)=false with
  // N(R)==NN(R) is invalid per note 5e and triggers SE3.
  Plcw16 r_set{};
  r_set.report_value = 0;
  r_set.retransmit = true;
  fopPOnPlcw(f, r_set, true);
  CHECK(f.rr_r);
  CHECK(f.vv_s == 0U);
  CHECK(f.nn_r == 0U);
  CHECK(f.sent_n == 2U);
  CHECK(!f.synch_running);

  Plcw16 r_cleared_no_ack{};
  r_cleared_no_ack.report_value = 0;
  r_cleared_no_ack.retransmit = false;
  fopPOnPlcw(f, r_cleared_no_ack, true);
  CHECK(f.synch_running);

  CHECK(!fopPTick(f, 10));
  CHECK(fopPTick(f, 15));
  CHECK(f.state == FopPState::s2_resync);
  CHECK(f.resync);
  CHECK(!f.rr_r);
  CHECK(f.sent_n == 2U);
  CHECK(f.nn_r == 0U);
  CHECK(f.vv_s == 0U);

  // SE2 in S2 with N(R) > NN(R): not Resync_Response; S1 Store actions must not run.
  Plcw16 ack_one{};
  ack_one.report_value = 1;
  ack_one.retransmit = false;
  fopPOnPlcw(f, ack_one, true);
  CHECK(f.state == FopPState::s2_resync);
  CHECK(f.resync);
  CHECK(f.sent_n == 2U);
  CHECK(f.nn_r == 0U);
  CHECK(!f.rr_r);
  CHECK(f.vv_s == 0U);

  // SE2 in S2 with R(R)=true and N(R)==NN(R): not Resync_Response.
  Plcw16 r_true{};
  r_true.report_value = 0;
  r_true.retransmit = true;
  fopPOnPlcw(f, r_true, true);
  CHECK(f.state == FopPState::s2_resync);
  CHECK(f.resync);
  CHECK(!f.rr_r);
  CHECK(f.nn_r == 0U);
  CHECK(f.sent_n == 2U);

  // SE3 in S2: invalid PLCW is ignored.
  Plcw16 bad{};
  bad.report_value = 9;
  fopPOnPlcw(f, bad, true);
  CHECK(f.state == FopPState::s2_resync);
  CHECK(!f.synch_running);

  // SE2 in S2 with R(R)=false and N(R)==NN(R): Resync_Response -> S1.
  Plcw16 resync_ok{};
  resync_ok.report_value = 0;
  resync_ok.retransmit = false;
  fopPOnPlcw(f, resync_ok, true);
  CHECK(f.state == FopPState::s1_active);
  CHECK(!f.resync);
  CHECK(f.sent_n == 2U);
  CHECK(f.nn_r == 0U);
}

// R-53 / DLL-133 (211.0-B-6 §7.2.3.3): SE5 (Set Transmission_Window), SE6 (Set
// Synch_Timeout), SE7 (Reset Request), and SE8 (Invalid Request) in S1 and S2.
void test_r53_fop_p_se5_se6_se7_se8_requests()
{
  CoppMib mib{};
  mib.transmission_window = 2;
  mib.synch_timeout = 10;
  mib.resync_local = true;
  FopP f{};
  fopPInit(f, mib);

  // SE5 in S1: valid bounds [1, kCoppTxWindowCap].
  CHECK(fopPSetTransmissionWindow(f, 1U) == FopPRequestResult::accepted);
  CHECK(f.mib.transmission_window == 1U);
  const std::uint8_t max_win = static_cast<std::uint8_t>(
      kCoppTxWindowCap < kFopPSentCap ? kCoppTxWindowCap : kFopPSentCap);
  FopPRequest se5_max{};
  se5_max.kind = FopPRequestKind::set_transmission_window;
  se5_max.transmission_window = max_win;
  CHECK(fopPHandleRequest(f, se5_max) == FopPRequestResult::accepted);
  CHECK(f.mib.transmission_window == max_win);

  // SE8 in S1: invalid window values (0, > kCoppTxWindowCap, > 127) and invalid kind.
  CHECK(fopPSetTransmissionWindow(f, 0U) == FopPRequestResult::rejected);
  if (max_win < 255U)
  {
    CHECK(fopPSetTransmissionWindow(f, static_cast<std::uint8_t>(max_win + 1U)) ==
          FopPRequestResult::rejected);
  }
  CHECK(fopPSetTransmissionWindow(f, 128U) == FopPRequestResult::rejected);
  CHECK(f.mib.transmission_window == max_win);
  FopPRequest se8_req{};
  se8_req.kind = FopPRequestKind::invalid;
  CHECK(fopPHandleRequest(f, se8_req) == FopPRequestResult::rejected);

  // SE6 in S1: update synch_timeout; 0 clears running SYNCH_TIMER.
  FopPRequest se6_set{};
  se6_set.kind = FopPRequestKind::set_synch_timeout;
  se6_set.synch_timeout = 25U;
  CHECK(fopPHandleRequest(f, se6_set) == FopPRequestResult::accepted);
  CHECK(f.mib.synch_timeout == 25U);

  CHECK(fopPNeedFrame(f, false, true) == FopPSend::new_seq);
  Plcw16 bad{};
  bad.report_value = 9;
  fopPOnPlcw(f, bad, true);
  CHECK(f.synch_running);
  CHECK(fopPSetSynchTimeout(f, 0U) == FopPRequestResult::accepted);
  CHECK(f.mib.synch_timeout == 0U);
  CHECK(!f.synch_running);

  // Enter S2 Resync and test SE5, SE6, SE8, SE7 in S2.
  CHECK(fopPSetSynchTimeout(f, 5U) == FopPRequestResult::accepted);
  fopPOnPlcw(f, bad, true);
  CHECK(!fopPTick(f, 0));
  CHECK(fopPTick(f, 5));
  CHECK(f.state == FopPState::s2_resync);
  CHECK(f.resync);

  FopPRequest se5_s2{};
  se5_s2.kind = FopPRequestKind::set_transmission_window;
  se5_s2.transmission_window = (max_win >= 3U) ? 3U : 1U;
  CHECK(fopPHandleRequest(f, se5_s2) == FopPRequestResult::accepted);
  CHECK(f.mib.transmission_window == se5_s2.transmission_window);
  CHECK(f.state == FopPState::s2_resync);

  CHECK(fopPSetTransmissionWindow(f, 0U) == FopPRequestResult::rejected);
  CHECK(fopPHandleRequest(f, se8_req) == FopPRequestResult::rejected);
  CHECK(f.mib.transmission_window == se5_s2.transmission_window);
  CHECK(f.state == FopPState::s2_resync);

  FopPRequest se6_s2{};
  se6_s2.kind = FopPRequestKind::set_synch_timeout;
  se6_s2.synch_timeout = 12U;
  CHECK(fopPHandleRequest(f, se6_s2) == FopPRequestResult::accepted);
  CHECK(f.mib.synch_timeout == 12U);
  CHECK(f.state == FopPState::s2_resync);

  const std::uint32_t init_before = f.initialize_n;
  FopPRequest se7_req{};
  se7_req.kind = FopPRequestKind::reset;
  CHECK(fopPHandleRequest(f, se7_req) == FopPRequestResult::accepted);
  CHECK(f.state == FopPState::s1_active);
  CHECK(!f.resync);
  CHECK(f.sent_n == 0U);
  CHECK(f.initialize_n == init_before + 1U);

  // CoppEndpoint request dispatch: SE7 resets endpoint queues and sys flags.
  CoppEndpoint e{};
  coppInit(e, mib, Pcid{0}, Scid{1}, Scid{2}, PortId{1});
  const std::array<std::byte, 4> sdu{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
  CHECK(coppSubmitSdu(e, std::span<const std::byte>(sdu.data(), sdu.size()), false).has_value());
  e.sys.need_plcw = false;
  e.sys.need_status_report = false;
  CHECK(coppHandleRequest(e, se5_s2) == FopPRequestResult::accepted);
  CHECK(e.fop.mib.transmission_window == se5_s2.transmission_window);
  CHECK(coppHandleRequest(e, se6_s2) == FopPRequestResult::accepted);
  CHECK(e.fop.mib.synch_timeout == 12U);
  CHECK(coppHandleRequest(e, se8_req) == FopPRequestResult::rejected);
  CHECK(e.seq_n == 1U);
  CHECK(coppHandleRequest(e, se7_req) == FopPRequestResult::accepted);
  CHECK(e.seq_n == 0U);
  CHECK(e.fop.sent_n == 0U);
  CHECK(e.sys.need_plcw);
  CHECK(e.sys.need_status_report);
}

void test_heap()
{
  CoppMib mib{};
  FarmP farm{};
  FopP fop{};
  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();
  CoppSysVars sys{};
  farmPInit(farm, sys);
  fopPInit(fop, mib);
  (void)farmPOnFrame(farm, sys, true, false, 0);
  (void)fopPNeedFrame(fop, false, true);
  Plcw16 w{};
  w.report_value = 1;
  fopPOnPlcw(fop, w, true);
  fopPTick(fop, 1);
  FopPRequest req{};
  req.kind = FopPRequestKind::set_transmission_window;
  req.transmission_window = 1U;
  CHECK(fopPHandleRequest(fop, req) == FopPRequestResult::accepted);
  req.kind = FopPRequestKind::set_synch_timeout;
  req.synch_timeout = 5U;
  CHECK(fopPHandleRequest(fop, req) == FopPRequestResult::accepted);
  req.kind = FopPRequestKind::invalid;
  CHECK(fopPHandleRequest(fop, req) == FopPRequestResult::rejected);
  starcom::test::heapTrapDisarm();
  CHECK(starcom::test::heapTrapCount() == 0);
}

void test_dll167_maximum_frame_length_rx_and_tx()
{
  static CoppEndpoint tx_ep{};
  static CoppEndpoint rx_ep{};
  CoppMib mib{};
  mib.transmission_window = 2U;
  mib.maximum_frame_length = 248U;
  coppInit(tx_ep, mib, Pcid{0U}, Scid{1U}, Scid{2U}, PortId{1U});
  coppInit(rx_ep, mib, Pcid{0U}, Scid{2U}, Scid{1U}, PortId{1U});
  CHECK(coppMaxFrameLength(tx_ep) == 248U);
  CHECK(coppMaxPacketSize(tx_ep) == 243U);

  std::array<std::byte, 243U> ok_sdu{};
  std::array<std::byte, 244U> too_big{};
  CHECK(coppSubmitSdu(tx_ep, ok_sdu, true).has_value());
  CHECK(coppSubmitSdu(tx_ep, too_big, false).error() == Error::v3_length_oob);

  // RX rejects V-3 frame larger than rx_ep.maximum_frame_length (248 B).
  V3Fields hdr{};
  hdr.scid = Scid{2U};
  hdr.pcid = Pcid{0U};
  hdr.port_id = PortId{1U};
  hdr.destination = true;
  std::array<std::byte, 260U> v3{};
  std::array<std::byte, 270U> pltu{};
  const auto vn = encodeV3(v3, hdr, too_big);
  CHECK(vn.has_value() && *vn == 249U);
  const auto pn = encodePltu(pltu, std::span<const std::byte>(v3.data(), *vn));
  CHECK(pn.has_value());
  coppReceiveBytes(rx_ep, std::span<const std::byte>(pltu.data(), *pn));
  CHECK(!rx_ep.farm_accepted_latched);

  // Raising rx_ep MTU accepts a 249-byte frame cleanly.
  CHECK(coppSetMaxFrameLength(rx_ep, 2048U).value() == 0U);
  coppReceiveBytes(rx_ep, std::span<const std::byte>(pltu.data(), *pn));
  CHECK(rx_ep.farm_accepted_latched);
}

void test_copp_send_notices_and_separate_rx_queues()
{
  struct NoticeLog
  {
    std::array<CoppSendNoticeKind, 8> kinds{};
    std::array<std::uint8_t, 8> fsns{};
    std::size_t n = 0U;
  } notices{};
  struct PortLog
  {
    PortId last_port{};
    bool last_exp = false;
    std::size_t len = 0U;
    std::size_t n = 0U;
  } port_log{};

  static CoppEndpoint tx_ep{};
  static CoppEndpoint rx_ep{};
  CoppMib mib{};
  mib.transmission_window = 4U;
  coppInit(tx_ep, mib, Pcid{0U}, Scid{1U}, Scid{2U}, PortId{3U});
  coppInit(rx_ep, mib, Pcid{0U}, Scid{2U}, Scid{1U}, PortId{3U});
  coppSetSendNoticeSink(
      tx_ep,
      [](void* ctx, CoppSendNoticeKind kind, std::uint8_t fsn) noexcept {
        auto* log = static_cast<NoticeLog*>(ctx);
        if (log->n < log->kinds.size())
        {
          log->kinds[log->n] = kind;
          log->fsns[log->n] = fsn;
          ++log->n;
        }
      },
      &notices);

  std::array<std::byte, 4> payload{std::byte{0xAA}, std::byte{0xBB},
                                   std::byte{0xCC}, std::byte{0xDD}};
  std::array<std::byte, 64> pltu{};

  // DLL-39: Expedited frame emits exp_radiated notice on coppBytesToSend.
  CHECK(coppSubmitSdu(tx_ep, payload, true).has_value());
  const auto exp_n = coppBytesToSend(tx_ep, pltu, CoppOutput::u_frame);
  CHECK(exp_n.has_value() && *exp_n > 0U);
  CHECK(coppExpRadiatedCount(tx_ep) == 1U);
  CHECK(notices.n == 1U && notices.kinds[0] == CoppSendNoticeKind::exp_radiated);
  CHECK(notices.fsns[0] == 0U);

  // DLL-40: Two SEQ frames acknowledged by one PLCW emit seq_transferred for FSN 0 & 1.
  CHECK(coppSubmitSdu(tx_ep, payload, false).has_value());
  CHECK(coppSubmitSdu(tx_ep, payload, false).has_value());
  CHECK(coppBytesToSend(tx_ep, pltu, CoppOutput::u_frame).has_value());
  CHECK(coppBytesToSend(tx_ep, pltu, CoppOutput::u_frame).has_value());
  Plcw16 ack{};
  ack.report_value = 2U;
  coppOnPlcw(tx_ep, ack, true);
  CHECK(coppSeqTransferredCount(tx_ep) == 2U);
  CHECK(notices.n == 3U);
  CHECK(notices.kinds[1] == CoppSendNoticeKind::seq_transferred && notices.fsns[1] == 0U);
  CHECK(notices.kinds[2] == CoppSendNoticeKind::seq_transferred && notices.fsns[2] == 1U);

  // DLL-46 / DLL-142: Fill seq RX queue (4 slots) then receive Expedited frame on Port 5.
  std::array<std::byte, 64> v3{};
  for (std::uint8_t i = 0U; i < 4U; ++i)
  {
    V3Fields hdr{};
    hdr.scid = Scid{2U};
    hdr.destination = true;
    hdr.fsn = i;
    hdr.port_id = PortId{static_cast<std::uint8_t>(i + 1U)};
    payload[0] = std::byte{static_cast<std::uint8_t>(0x10U + i)};
    const auto vn = encodeV3(v3, hdr, payload);
    CHECK(vn.has_value());
    const auto pn = encodePltu(pltu, std::span<const std::byte>(v3.data(), *vn));
    CHECK(pn.has_value());
    coppReceiveBytes(rx_ep, std::span<const std::byte>(pltu.data(), *pn));
  }
  CHECK(rx_ep.rx_n == 4U);
  {
    V3Fields ehdr{};
    ehdr.scid = Scid{2U};
    ehdr.destination = true;
    ehdr.qos_expedited = true;
    ehdr.fsn = 0U;
    ehdr.port_id = PortId{5U};
    payload[0] = std::byte{0xEEU};
    const auto vn = encodeV3(v3, ehdr, payload);
    CHECK(vn.has_value());
    const auto pn = encodePltu(pltu, std::span<const std::byte>(v3.data(), *vn));
    CHECK(pn.has_value());
    coppReceiveBytes(rx_ep, std::span<const std::byte>(pltu.data(), *pn));
  }
  CHECK(rx_ep.rx_exp_full && rx_ep.rx_n == 4U);

  std::array<std::byte, 16> out{};
  PortId port_out{};
  const auto got_exp = coppTakeExpeditedSdu(rx_ep, out, &port_out);
  CHECK(got_exp.has_value() && *got_exp == 4U);
  CHECK(port_out == PortId{5U});
  CHECK(std::to_integer<std::uint8_t>(out[0]) == 0xEEU);
  for (std::uint8_t i = 0U; i < 4U; ++i)
  {
    const auto got_seq = coppTakeSeqSdu(rx_ep, out, &port_out);
    CHECK(got_seq.has_value() && *got_seq == 4U);
    CHECK(port_out == PortId{static_cast<std::uint8_t>(i + 1U)});
    CHECK(std::to_integer<std::uint8_t>(out[0]) == static_cast<std::uint8_t>(0x10U + i));
  }
  CHECK(coppTakeSdu(rx_ep, out).value() == 0U);

  // Port-aware sink routing.
  coppSetPortRxSink(
      rx_ep,
      [](void* ctx, PortId port, std::span<const std::byte> data, bool exp) noexcept {
        auto* log = static_cast<PortLog*>(ctx);
        log->last_port = port;
        log->last_exp = exp;
        log->len = data.size();
        ++log->n;
      },
      &port_log);
  V3Fields shdr{};
  shdr.scid = Scid{2U};
  shdr.destination = true;
  shdr.fsn = 4U;
  shdr.port_id = PortId{7U};
  const auto vn = encodeV3(v3, shdr, payload);
  CHECK(vn.has_value());
  const auto pn = encodePltu(pltu, std::span<const std::byte>(v3.data(), *vn));
  CHECK(pn.has_value());
  coppReceiveBytes(rx_ep, std::span<const std::byte>(pltu.data(), *pn));
  CHECK(port_log.n == 1U && port_log.last_port == PortId{7U} && !port_log.last_exp && port_log.len == 4U);
}

void test_track_p1_wrong_scid_and_multi_spdu_pframe()
{
  using starcom::ccsds::encodePlcw;
  using starcom::ccsds::encodeSetControl;
  using starcom::ccsds::encodeSetVr;
  using starcom::ccsds::encodeType1Spdus;
  using starcom::ccsds::encodeType2TimeDistSpdu;
  using starcom::ccsds::extractType1Directives;
  using starcom::ccsds::MacControlParams;
  using starcom::ccsds::nextSpdu;
  using starcom::ccsds::Plcw16;
  using starcom::ccsds::SpduKind;
  using starcom::ccsds::TimeDistSpdu;
  using starcom::ccsds::TimeDistType;

  static CoppEndpoint rx_ep{};
  CoppMib mib{};
  mib.transmission_window = 4U;
  coppInit(rx_ep, mib, Pcid{0U}, Scid{2U}, Scid{1U}, PortId{1U});

  // DLL-165 / DLL-113 b: coppReceiveBytes rejects wrong destination SCID.
  const std::array<std::byte, 4> payload{std::byte{1U}, std::byte{2U}, std::byte{3U}, std::byte{4U}};
  V3Fields bad_hdr{};
  bad_hdr.scid = Scid{99U};
  bad_hdr.destination = true;
  bad_hdr.fsn = 0U;
  std::array<std::byte, 32U> v3{};
  std::array<std::byte, 40U> pltu{};
  const auto bvn = encodeV3(v3, bad_hdr, payload);
  CHECK(bvn.has_value());
  const auto bpn = encodePltu(pltu, std::span<const std::byte>(v3.data(), *bvn));
  CHECK(bpn.has_value());
  coppReceiveBytes(rx_ep, std::span<const std::byte>(pltu.data(), *bpn));
  CHECK(!rx_ep.farm_accepted_latched);
  CHECK(rx_ep.rx_n == 0U && rx_ep.farm.v_r == 0U);

  // DLL-114 / R-38: Multi-SPDU P-frame containing BOTH Fixed PLCW (report_value=3 -> low byte 0x03)
  // AND a Type 1 SPDU carrying SET V(R)=42. Format ID bit cleanly separates them.
  const std::array<std::byte, 2> sdu{std::byte{0xAAU}, std::byte{0xBBU}};
  std::array<std::byte, 32U> out_tx{};
  for (int i = 0; i < 3; ++i)
  {
    CHECK(coppSubmitSdu(rx_ep, sdu, false).has_value());
    CHECK(coppBytesToSend(rx_ep, out_tx, CoppOutput::u_frame).has_value());
  }
  CHECK(rx_ep.fop.v_s == 3U && rx_ep.fop.nn_r == 0U);

  std::array<std::byte, 20U> spdus{};
  Plcw16 plcw{};
  plcw.report_value = 3U;  // note: second octet is 0x03 (would alias SET V(R) without Format ID)
  const auto p_len = encodePlcw(std::span<std::byte>(spdus).first(2U), plcw);
  CHECK(p_len.has_value() && *p_len == 2U);
  std::array<std::byte, 2> vr_dir{};
  CHECK(encodeSetVr(vr_dir, 42U, Pcid{0U}).has_value());
  const auto t1_len = encodeType1Spdus(std::span<std::byte>(spdus).subspan(2U), vr_dir);
  CHECK(t1_len.has_value() && *t1_len == 3U);

  V3Fields p_hdr{};
  p_hdr.p_frame = true;
  p_hdr.qos_expedited = true;
  p_hdr.scid = Scid{2U};
  p_hdr.destination = true;
  const auto pvn = encodeV3(v3, p_hdr, std::span<const std::byte>(spdus.data(), *p_len + *t1_len));
  CHECK(pvn.has_value());
  const auto ppn = encodePltu(pltu, std::span<const std::byte>(v3.data(), *pvn));
  CHECK(ppn.has_value());
  coppReceiveBytes(rx_ep, std::span<const std::byte>(pltu.data(), *ppn));
  CHECK(rx_ep.fop.nn_r == 3U);  // PLCW recognized (advanced NN(R) past seq 0..2)
  CHECK(rx_ep.farm.v_r == 42U); // Type 1 SET V(R) also processed from same P-frame

  // Multi-SPDU P-frame: Type 1 SET CONTROL + Type 2 TIME DISTRIBUTION delimited in one span.
  std::array<std::byte, 24U> mixed{};
  std::array<std::byte, 2> ctl_dir{};
  MacControlParams ctl{};
  ctl.time_sample = 5U;
  CHECK(encodeSetControl(ctl_dir, ctl).has_value());
  const auto mn1 = encodeType1Spdus(mixed, ctl_dir);
  CHECK(mn1.has_value() && *mn1 == 3U);
  TimeDistSpdu td{};
  td.type = TimeDistType::time_transfer;
  td.clock_coarse_s = 123456ULL;
  const auto mn2 = encodeType2TimeDistSpdu(std::span<std::byte>(mixed).subspan(*mn1), td);
  CHECK(mn2.has_value() && *mn2 == 16U);

  const auto mixed_span = std::span<const std::byte>(mixed.data(), *mn1 + *mn2);
  const auto dirs = extractType1Directives(mixed_span);
  CHECK(dirs.n == 1U);
  std::size_t walk_pos = 0U;
  const auto s0 = nextSpdu(mixed_span, walk_pos);
  const auto s1 = nextSpdu(mixed_span, walk_pos);
  CHECK(s0.has_value() && s0->kind == SpduKind::type1);
  CHECK(s1.has_value() && s1->kind == SpduKind::type2);
  CHECK(walk_pos == mixed_span.size());
}

}  // namespace

int run_copp_tests()
{
  test_seq_compare();
  test_farm_p_table();
  test_fop_p_send_and_ack();
  test_fop_p_initialize_count();
  test_copp_start_session_clears_seq_queue();
  test_copp_encode_failure_still_reports_new_seq();
  test_fop_p_invalid_plcw_and_timer();
  test_canned_pltu_to_plcw();
  test_plcw_on_air_every_report_value();
  test_uslp_host_loop();
  test_copp_lossy_loop();
  test_copp_reset_uslp_session_startup();
  test_copp_reset_v3_session_startup();
  test_copp_se7_initialize_keeps_farm_p();
  test_copp_reset_keeps_io_queues();
  test_copp_plcw_clears_both_flags();
  test_copp_uframe_last_sent_alternation();
  test_copp_uframe_last_sent_session_start();
  test_copp_output_refuses_unit_it_cannot_fill();
  test_copp_plcw_sets_timer_reload();
  test_copp_plcw_tx_count();
  test_r52_exp_fsn_monotonic_plcw_and_uframe();
  test_r47_direct_rx_sink_no_drops_and_full_v3_max();
  test_dll168_maximum_packet_size_and_tx_window_decoupling();
  test_r51_fop_p_s2_se2_no_s1_store_and_resync_response();
  test_r53_fop_p_se5_se6_se7_se8_requests();
  test_dll167_maximum_frame_length_rx_and_tx();
  test_copp_send_notices_and_separate_rx_queues();
  test_track_p1_wrong_scid_and_multi_spdu_pframe();
  test_heap();
  return g_fails;
}
