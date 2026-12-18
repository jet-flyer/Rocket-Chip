// COP-P send and receive for one Proximity-1 link.
// The caller owns CoppEndpoint.
// Book: CCSDS 211.0-B-6 section 7.

#include "starcom/ccsds/copp.h"

#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/uslp.h"
#include "starcom/ccsds/v3.h"
#include "starcom/ccsds/spdu.h"

#include <algorithm>
#include <cstring>
#include <type_traits>

namespace starcom::ccsds
{
namespace
{

void sentPush(FopP& f, std::uint8_t fsn) noexcept
{
  if (f.sent_n < kCoppTxWindowCap)
  {
    f.sent[f.sent_n] = fsn;
    ++f.sent_n;
  }
}

void sentPopFront(FopP& f, std::uint8_t n) noexcept
{
  if (n > f.sent_n)
  {
    n = f.sent_n;
  }
  if (n == 0)
  {
    return;
  }
  const std::uint8_t rest = static_cast<std::uint8_t>(f.sent_n - n);
  for (std::uint8_t i = 0; i < rest; ++i)
  {
    const auto src = static_cast<std::uint8_t>(i + n);
    f.sent[i] = f.sent[src];
    f.sent_payload[i] = f.sent_payload[src];
    f.sent_payload_len[i] = f.sent_payload_len[src];
    f.sent_payload_ud[i] = f.sent_payload_ud[src];
  }
  f.sent_n = rest;
}

bool plcwValid(FopP const& f, Plcw16 const& w) noexcept
{
  const std::uint8_t nr = w.report_value;
  if (seqLt(nr, f.nn_r))
  {
    return false;
  }
  if (seqLt(f.v_s, nr))
  {
    return false;
  }
  if (w.retransmit && seqEq(nr, f.v_s))
  {
    return false;
  }
  if (!w.retransmit && f.rr_r && seqEq(nr, f.nn_r))
  {
    return false;
  }
  return true;
}

void startSynch(FopP& f) noexcept
{
  if (!f.synch_running)
  {
    f.synch_running = true;
    f.synch_deadline = 0;  // armed; deadline set on tick if timeout > 0
  }
}

void clearSynch(FopP& f) noexcept
{
  f.synch_running = false;
  f.synch_deadline = 0;
}

}  // namespace

void farmPInit(FarmP& f, CoppSysVars& sys) noexcept
{
  f.r_s = false;
  f.v_r = 0;
  f.expedited_frame_counter = 0;
  sys.need_plcw = true;
  sys.need_status_report = true;  // RE0 (7.3.1) sets both
}

FarmPDisposition farmPOnFrame(FarmP& f, CoppSysVars& sys, bool valid, bool expedited,
                                 std::uint8_t n_s) noexcept
{
  if (!valid)
  {
    return FarmPDisposition::discarded;  // RE1
  }
  if (expedited)
  {
    f.expedited_frame_counter =
        static_cast<std::uint8_t>((f.expedited_frame_counter + 1U) & kPlcwExpeditedMask);
    return FarmPDisposition::accepted;  // RE3
  }
  if (seqEq(n_s, f.v_r))
  {
    f.r_s = false;
    f.v_r = static_cast<std::uint8_t>(f.v_r + 1U);
    sys.need_plcw = true;
    return FarmPDisposition::accepted;  // RE4
  }
  if (seqLt(f.v_r, n_s))
  {
    f.r_s = true;
    sys.need_plcw = true;
    return FarmPDisposition::discarded;  // RE5 gap
  }
  return FarmPDisposition::discarded;  // RE6 already received
}

void farmPSetVr(FarmP& f, CoppSysVars& sys, std::uint8_t seq_ctrl_fsn) noexcept
{
  f.r_s = false;
  f.v_r = seq_ctrl_fsn;
  sys.need_plcw = true;
}

Plcw16 farmPReport(FarmP const& f, Pcid pcid) noexcept
{
  Plcw16 w{};
  w.retransmit = f.r_s;
  w.pcid = pcid;
  w.expedited_counter = f.expedited_frame_counter;
  w.report_value = f.v_r;
  return w;
}

void fopPInit(FopP& f, CoppMib const& mib) noexcept
{
  const CoppMib keep = mib;
  const std::uint32_t initialize_n = f.initialize_n;
  std::memset(static_cast<void*>(&f), 0, sizeof(f));
  f.mib = keep;
  f.initialize_n = initialize_n + 1U;  // 7.2.3.1.1: count every Initialize (see FopP::initialize_n)
  f.state = FopPState::s1_active;
}

// The FOP-P part of Initialize (7.2.3.1.1): FOP-P variables and the Sent queue. coppInitialize
// is the full Initialize; use it on an endpoint.
void fopPReset(FopP& f) noexcept
{
  const CoppMib mib = f.mib;
  fopPInit(f, mib);
}

// CCSDS 211.0-B-6 §7.2.3.3 SE5 / SE8 (note 4: 1..127, bounded by kCoppTxWindowCap).
FopPRequestResult fopPSetTransmissionWindow(FopP& f, std::uint8_t window) noexcept
{
  constexpr std::size_t kMaxWindow =
      kCoppTxWindowCap < kFopPSentCap ? kCoppTxWindowCap : kFopPSentCap;
  if (window == 0U || static_cast<std::size_t>(window) > kMaxWindow)
  {
    return FopPRequestResult::rejected;  // SE8 Invalid Request
  }
  f.mib.transmission_window = window;
  return FopPRequestResult::accepted;
}

// CCSDS 211.0-B-6 §7.2.3.3 SE6; §7.2.3.1.3 note (0 disables expiry).
FopPRequestResult fopPSetSynchTimeout(FopP& f, Tick timeout) noexcept
{
  f.mib.synch_timeout = timeout;
  if (timeout == 0U)
  {
    clearSynch(f);
  }
  return FopPRequestResult::accepted;
}

// CCSDS 211.0-B-6 §7.2.3.3 SE5-SE8.
FopPRequestResult fopPHandleRequest(FopP& f, FopPRequest const& req) noexcept
{
  switch (req.kind)
  {
    case FopPRequestKind::set_transmission_window:
      return fopPSetTransmissionWindow(f, req.transmission_window);
    case FopPRequestKind::set_synch_timeout:
      return fopPSetSynchTimeout(f, req.synch_timeout);
    case FopPRequestKind::reset:
      fopPReset(f);
      return FopPRequestResult::accepted;
    case FopPRequestKind::invalid:
      return FopPRequestResult::rejected;
  }
  return FopPRequestResult::rejected;
}

FopPSend fopPNeedFrame(FopP& f, bool exp_available, bool seq_available) noexcept
{
  if (f.state != FopPState::s1_active)
  {
    return FopPSend::none;  // SE1 N/A in S2
  }
  if (exp_available)
  {
    f.last_send_fsn = f.ve_s;
    f.ve_s = static_cast<std::uint8_t>(f.ve_s + 1U);
    return FopPSend::expedited;
  }
  if (seqLt(f.vv_s, f.v_s))
  {
    f.last_send_fsn = f.vv_s;
    f.vv_s = static_cast<std::uint8_t>(f.vv_s + 1U);
    return FopPSend::resend_seq;
  }
  const std::uint8_t unacked = seqDelta(f.v_s, f.nn_r);
  if (seq_available && unacked < f.mib.transmission_window &&
      f.sent_n < kCoppTxWindowCap)
  {
    f.last_send_fsn = f.v_s;
    sentPush(f, f.v_s);
    f.v_s = static_cast<std::uint8_t>(f.v_s + 1U);
    f.vv_s = static_cast<std::uint8_t>(f.vv_s + 1U);
    return FopPSend::new_seq;
  }
  if (seqLt(f.nn_r, f.v_s))
  {
    f.vv_s = f.nn_r;
    f.last_send_fsn = f.vv_s;
    f.vv_s = static_cast<std::uint8_t>(f.vv_s + 1U);
    return FopPSend::resend_seq;
  }
  return FopPSend::none;
}

// CCSDS 211.0-B-6 §7.2.3.3 SE2 / SE3; §7.2.3.2.1 c.
void fopPOnPlcw(FopP& f, Plcw16 const& plcw, bool format_ok) noexcept
{
  if (!format_ok || !plcwValid(f, plcw))
  {
    if (f.state == FopPState::s1_active)
    {
      startSynch(f);
      f.vv_s = f.nn_r;
    }
    return;  // SE3 Ignore in S2
  }
  f.plcw_heard = true;
  f.n_r = plcw.report_value;
  f.r_r = plcw.retransmit;
  if (f.state == FopPState::s2_resync)
  {
    // SE2 in S2 Resync: only Resync_Response (R(R)=false and N(R)=NN(R))
    // clears Resync and returns to S1 (MAC clears Persistence on !resync).
    if (!f.r_r && seqEq(f.n_r, f.nn_r))
    {
      f.resync = false;
      f.state = FopPState::s1_active;
    }
    return;
  }
  if (seqLt(f.nn_r, f.n_r))
  {
    sentPopFront(f, seqDelta(f.n_r, f.nn_r));
  }
  if (f.r_r || seqLt(f.vv_s, f.n_r))
  {
    f.vv_s = f.n_r;
  }
  f.nn_r = f.n_r;
  f.rr_r = f.r_r;
  clearSynch(f);
}

void coppOnPlcw(CoppEndpoint& e, Plcw16 const& plcw, bool format_ok) noexcept
{
  // Project ruling PA5. 'Invalid N(R)-too small' (211.0-B-6 7.2.3.3 note
  // 5 b): N(R) < NN(R). In one session the far FARM-P V(R) only moves on
  // (RE4) or is set by this FOP-P (RE2), so the far end ran RE0 (7.3.1): it
  // started a new session. The book recovers only at SE4 (Resync if
  // Resync_Local, else the local controller decides: 4.3.3, Annex C), and
  // with Synch_Timeout 0 SE4 never comes (7.2.3.1.3). So this end starts a
  // new session too: FARM-P RE0 and FOP-P Initialize (SE7, 7.2.3.1.1).
  if (format_ok && e.fop.mib.synch_timeout == 0 && !e.fop.resync &&
      seqLt(plcw.report_value, e.fop.nn_r))
  {
    coppStartSession(e);
  }
  const bool was_active = (e.fop.state == FopPState::s1_active);
  const std::uint8_t prev_nn_r = e.fop.nn_r;
  const std::uint8_t prev_sent_n = e.fop.sent_n;
  std::array<std::uint8_t, kCoppTxWindowCap> prev_sent = e.fop.sent;
  fopPOnPlcw(e.fop, plcw, format_ok);
  if (was_active && format_ok && e.fop.state == FopPState::s1_active &&
      seqLt(prev_nn_r, e.fop.nn_r))
  {
    const std::uint8_t delta = seqDelta(e.fop.nn_r, prev_nn_r);
    const std::uint8_t count = (delta < prev_sent_n) ? delta : prev_sent_n;
    for (std::uint8_t i = 0U; i < count; ++i)
    {
      ++e.seq_transferred_n;
      if (e.send_notice_sink != nullptr)
      {
        e.send_notice_sink(e.send_notice_ctx, CoppSendNoticeKind::seq_transferred,
                           prev_sent[i]);
      }
    }
  }
}

void coppInitialize(CoppEndpoint& e) noexcept
{
  fopPReset(e.fop);  // FOP-P variables, Sent queue, initialize_n + 1
  e.seq_n = 0;       // Seq queue (7.2.3.1.1 d)
  e.sys.need_plcw = true;  // 7.2.3.1.1 c: NEED_PLCW and NEED_STATUS_REPORT are set true
  e.sys.need_status_report = true;
}

// CCSDS 211.0-B-6 §7.2.3.3 SE5-SE8 on CoppEndpoint.
FopPRequestResult coppHandleRequest(CoppEndpoint& e, FopPRequest const& req) noexcept
{
  if (req.kind == FopPRequestKind::reset)
  {
    coppInitialize(e);
    return FopPRequestResult::accepted;
  }
  return fopPHandleRequest(e.fop, req);
}

void coppStartSession(CoppEndpoint& e) noexcept
{
  farmPInit(e.farm, e.sys);  // RE0
  coppInitialize(e);  // SE0
  e.sys.u_frame_last_sent = true;  // 4.1.3.3 note 1: true at session initialization
}

void coppReset(CoppEndpoint& e) noexcept
{
  coppStartSession(e);
}

void coppClearQueue(CoppEndpoint& e, CoppQueue kind) noexcept
{
  if (kind == CoppQueue::expedited)
  {
    e.exp_full = false;
    e.exp_len = 0;
    e.exp_user_defined = false;
    return;
  }
  e.rx_exp_full = false;
  e.rx_exp_len = 0;
  e.rx_exp_port = PortId{};
  e.rx_n = 0;
  e.farm_accepted_latched = false;
}

Pcid coppPcid(CoppEndpoint const& e) noexcept
{
  if (e.uslp)
  {
    // 732.1-B-3 C1.7: the first bit (MSB) of the 6-bit VCID is the PCID.
    return Pcid{static_cast<std::uint8_t>((static_cast<std::uint32_t>(e.vcid) >> 5U) & 0x01U)};
  }
  return e.pcid;
}

std::uint8_t coppNextExpFsn(CoppEndpoint& e) noexcept
{
  const std::uint8_t fsn = e.fop.ve_s;
  e.fop.ve_s = static_cast<std::uint8_t>(e.fop.ve_s + 1U);
  return fsn;
}

std::size_t coppMaxPacketSize(CoppEndpoint const& e) noexcept
{
  const std::size_t mib_max = e.fop.mib.maximum_packet_size;
  const std::size_t cap =
      (mib_max == 0U || mib_max > kCoppTxSduCap) ? kCoppTxSduCap : mib_max;
  if (e.uslp)
  {
    return cap;
  }
  const std::size_t max_frame = coppMaxFrameLength(e);
  const std::size_t frame_data_cap =
      (max_frame > kV3HeaderSize) ? (max_frame - kV3HeaderSize) : 0U;
  return (frame_data_cap < cap) ? frame_data_cap : cap;
}

// CCSDS 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): effective Maximum_Frame_Length.
std::size_t coppMaxFrameLength(CoppEndpoint const& e) noexcept
{
  const std::size_t raw = e.fop.mib.maximum_frame_length;
  if (raw == 0U || raw > kTransferFrameMax)
  {
    return kTransferFrameMax;
  }
  if (raw < kTransferFrameMin)
  {
    return kTransferFrameMin;
  }
  return raw;
}

// CCSDS 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): update MTU and flush oversized queued SDUs.
Result<std::size_t> coppSetMaxFrameLength(CoppEndpoint& e,
                                          std::uint16_t max_frame_len) noexcept
{
  if (max_frame_len != 0U &&
      (max_frame_len < kTransferFrameMin || max_frame_len > kTransferFrameMax))
  {
    return tl::unexpected(Error::v3_length_oob);
  }
  const std::uint16_t norm =
      (max_frame_len == 0U) ? static_cast<std::uint16_t>(kTransferFrameMax) : max_frame_len;
  e.fop.mib.maximum_frame_length = norm;
  const std::size_t max_sdu = coppMaxPacketSize(e);
  std::size_t flushed = 0U;
  if (e.exp_full && e.exp_len > max_sdu)
  {
    e.exp_full = false;
    e.exp_len = 0U;
    e.exp_user_defined = false;
    ++flushed;
  }
  std::uint8_t keep = 0U;
  for (std::uint8_t i = 0U; i < e.seq_n; ++i)
  {
    if (e.seq_len[i] <= max_sdu)
    {
      if (keep != i)
      {
        e.seq_q[keep] = e.seq_q[i];
        e.seq_len[keep] = e.seq_len[i];
        e.seq_user_defined[keep] = e.seq_user_defined[i];
      }
      ++keep;
    }
    else
    {
      ++flushed;
    }
  }
  e.seq_n = keep;
  return flushed;
}

void coppSetRxSink(CoppEndpoint& e, CoppRxSink sink, void* ctx) noexcept
{
  e.rx_sink = sink;
  e.rx_sink_ctx = ctx;
}

void coppSetPortRxSink(CoppEndpoint& e, CoppPortRxSink sink, void* ctx) noexcept
{
  e.port_rx_sink = sink;
  e.port_rx_sink_ctx = ctx;
}

void coppSetSendNoticeSink(CoppEndpoint& e, CoppSendNoticeSink sink,
                           void* ctx) noexcept
{
  e.send_notice_sink = sink;
  e.send_notice_ctx = ctx;
}

bool fopPTick(FopP& f, Tick now) noexcept
{
  if (!f.synch_running || f.mib.synch_timeout == 0)
  {
    return false;
  }
  if (f.synch_deadline == 0)
  {
    f.synch_deadline = now + f.mib.synch_timeout;
    return false;
  }
  if (now < f.synch_deadline)
  {
    return false;
  }
  // SE4. 211.0-B-6 Annex D item 8: COP-P LOSS OF SYNCHRONIZATION.
  f.synch_expired_latched = true;
  f.plcw_heard = false;
  clearSynch(f);
  if (f.state == FopPState::s1_active && f.mib.resync_local)
  {
    f.rr_r = false;
    f.resync = true;
    f.state = FopPState::s2_resync;
  }
  return true;
}

namespace
{

void coppClear(CoppEndpoint& e) noexcept
{
  static_assert(std::is_trivially_copyable_v<CoppEndpoint>);
  // In-place zero. `e = CoppEndpoint{}` still exceeds Pico Core 0's 4 KiB
  // (FopP sent copies are kFopPSentCap x kCoppHold).
  std::memset(static_cast<void*>(&e), 0, sizeof(e));
  e.sys = CoppSysVars{};  // NEED_PLCW and NEED_STATUS_REPORT start true (7.2.3.1.1 c)
}

// Setup: clamp transmission_window to [1, min(kFopPSentCap, kCoppTxWindowCap)]
// (211.0 §7.2.3.3 note 4) and normalize maximum_packet_size to [1, kCoppTxSduCap]
// (211.0 §4.4.2.1 b / Annex C DLL-168).
CoppMib coppClampMib(CoppMib mib) noexcept
{
  constexpr std::size_t kMaxWindow =
      kCoppTxWindowCap < kFopPSentCap ? kCoppTxWindowCap : kFopPSentCap;
  if (mib.transmission_window > kMaxWindow)
  {
    mib.transmission_window = static_cast<std::uint8_t>(kMaxWindow);
  }
  if (mib.transmission_window == 0U)
  {
    mib.transmission_window = 1;
  }
  if (mib.maximum_packet_size == 0U || mib.maximum_packet_size > kCoppTxSduCap)
  {
    mib.maximum_packet_size = static_cast<std::uint16_t>(kCoppTxSduCap);
  }
  if (mib.maximum_frame_length == 0U || mib.maximum_frame_length > kTransferFrameMax)
  {
    mib.maximum_frame_length = static_cast<std::uint16_t>(kTransferFrameMax);
  }
  else if (mib.maximum_frame_length < kTransferFrameMin)
  {
    mib.maximum_frame_length = static_cast<std::uint16_t>(kTransferFrameMin);
  }
  return mib;
}

}  // namespace

void coppInit(CoppEndpoint& e, CoppMib const& mib, Pcid pcid, Scid local,
               Scid remote, PortId port) noexcept
{
  // coppClear zeroes the endpoint. Keep the Initialize count so fopPInit continues it.
  const std::uint32_t initialize_n = e.fop.initialize_n;
  coppClear(e);
  e.fop.initialize_n = initialize_n;
  e.pcid = pcid;
  e.local_scid = local;
  e.remote_scid = remote;
  e.port_id = port;
  farmPInit(e.farm, e.sys);
  fopPInit(e.fop, coppClampMib(mib));
}

void coppInitUslp(CoppEndpoint& e, CoppMib const& mib, UslpScid local,
                    UslpScid remote, Vcid vcid, MapId map) noexcept
{
  // coppClear zeroes the endpoint. Keep the Initialize count so fopPInit continues it.
  const std::uint32_t initialize_n = e.fop.initialize_n;
  coppClear(e);
  e.fop.initialize_n = initialize_n;
  e.uslp = true;
  e.uslp_local = local;
  e.uslp_remote = remote;
  e.vcid = vcid;
  e.map_id = map;
  farmPInit(e.farm, e.sys);
  fopPInit(e.fop, coppClampMib(mib));
}

void coppTick(CoppEndpoint& e, Tick now) noexcept
{
  if (fopPTick(e.fop, now))
  {
    ++e.sync_loss_n;
  }
}

CoppEvent coppPollEvent(CoppEndpoint& e) noexcept
{
  if (e.fop.synch_expired_latched)
  {
    e.fop.synch_expired_latched = false;
    return CoppEvent::synch_timeout;
  }
  if (e.farm_accepted_latched)
  {
    e.farm_accepted_latched = false;
    return CoppEvent::farm_accepted;
  }
  return CoppEvent::none;
}

[[nodiscard]] Result<std::size_t> coppTakeExpeditedSdu(CoppEndpoint& e,
                                                          std::span<std::byte> out,
                                                          PortId* port_out) noexcept
{
  if (!e.rx_exp_full)
  {
    return std::size_t{0};
  }
  const std::size_t n = e.rx_exp_len;
  if (out.size() < n)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  if (n > 0U)
  {
    std::copy(e.rx_exp_q.begin(), e.rx_exp_q.begin() + static_cast<std::ptrdiff_t>(n),
              out.begin());
  }
  if (port_out != nullptr)
  {
    *port_out = e.rx_exp_port;
  }
  e.rx_exp_full = false;
  e.rx_exp_len = 0U;
  e.rx_exp_port = PortId{};
  return n;
}

[[nodiscard]] Result<std::size_t> coppTakeSeqSdu(CoppEndpoint& e,
                                                    std::span<std::byte> out,
                                                    PortId* port_out) noexcept
{
  if (e.rx_n == 0)
  {
    return std::size_t{0};
  }
  const std::size_t n = e.rx_len[0];
  if (out.size() < n)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  if (n > 0U)
  {
    std::copy(e.rx_q[0].begin(), e.rx_q[0].begin() + static_cast<std::ptrdiff_t>(n),
              out.begin());
  }
  if (port_out != nullptr)
  {
    *port_out = e.rx_seq_port[0];
  }
  for (std::uint8_t i = 0; i + 1U < e.rx_n; ++i)
  {
    e.rx_q[i] = e.rx_q[i + 1U];
    e.rx_len[i] = e.rx_len[i + 1U];
    e.rx_seq_port[i] = e.rx_seq_port[i + 1U];
  }
  --e.rx_n;
  return n;
}

[[nodiscard]] Result<std::size_t> coppTakeSdu(CoppEndpoint& e,
                                  std::span<std::byte> out) noexcept
{
  if (e.rx_exp_full)
  {
    return coppTakeExpeditedSdu(e, out, nullptr);
  }
  return coppTakeSeqSdu(e, out, nullptr);
}

namespace
{

// Copies one SDU into the expedited slot or the next sequence slot.
[[nodiscard]] Result<std::size_t> coppHoldSubmit(CoppEndpoint& e,
                                    std::span<const std::byte> octets,
                                    bool expedited, bool user_defined) noexcept
{
  if (!user_defined && octets.empty())
  {
    return tl::unexpected(Error::truncated);
  }
  // 211.0-B-6 §4.4.2.1 b (DLL-168): enforce MIB Maximum_Packet_Size.
  if (octets.size() > coppMaxPacketSize(e))
  {
    return tl::unexpected(Error::v3_length_oob);
  }
  if (expedited)
  {
    if (e.exp_full)
    {
      return tl::unexpected(Error::buffer_too_small);
    }
    if (!octets.empty())
    {
      std::copy(octets.begin(), octets.end(), e.exp_q.begin());
    }
    e.exp_len = octets.size();
    e.exp_full = true;
    e.exp_user_defined = user_defined;
    return octets.size();
  }
  if (e.seq_n >= kCoppSeqSlots)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  if (!octets.empty())
  {
    std::copy(octets.begin(), octets.end(), e.seq_q[e.seq_n].begin());
  }
  e.seq_len[e.seq_n] = octets.size();
  e.seq_user_defined[e.seq_n] = user_defined;
  ++e.seq_n;
  return octets.size();
}

}  // namespace

[[nodiscard]] Result<std::size_t> coppSubmitSdu(CoppEndpoint& e,
                                    std::span<const std::byte> packet,
                                    bool expedited) noexcept
{
  return coppHoldSubmit(e, packet, expedited, false);
}

[[nodiscard]] Result<std::size_t> coppSubmitUserDefined(CoppEndpoint& e,
                                            std::span<const std::byte> octets,
                                            bool expedited) noexcept
{
  if (octets.size() > kV3DataMax)
  {
    return tl::unexpected(Error::v3_length_oob);
  }
  return coppHoldSubmit(e, octets, expedited, true);
}

namespace
{

// Pico Core 0 stack is 4 KiB. Do not put kTransferFrameMax (2048) on the
// stack in coppBytesToSend / coppSendPlcw (AO tick).
// This file owns g_tfScratch.
// Only coppBytesToSend uses it, directly or through coppSendPlcw and
// coppEncodeUslp, which nothing else calls.
std::array<std::byte, kTransferFrameMax> g_tfScratch{};

void coppDeliverRx(CoppEndpoint& e, std::span<const std::byte> data, bool expedited,
                   PortId port) noexcept
{
  e.farm_accepted_latched = true;
  if (e.port_rx_sink != nullptr)
  {
    e.port_rx_sink(e.port_rx_sink_ctx, port, data, expedited);
    return;
  }
  if (e.rx_sink != nullptr)
  {
    // 211.0-B-6 §7.3.3 (DLL-140): pass FARM-P accepted U-frames directly to
    // the I/O Sublayer without internal queue or 64-octet drops.
    e.rx_sink(e.rx_sink_ctx, data, expedited);
    return;
  }
  if (data.size() > kCoppTxSduCap)
  {
    return;
  }
  if (expedited)
  {
    if (e.rx_exp_full)
    {
      return;
    }
    if (!data.empty())
    {
      std::copy(data.begin(), data.end(), e.rx_exp_q.begin());
    }
    e.rx_exp_len = data.size();
    e.rx_exp_port = port;
    e.rx_exp_full = true;
    return;
  }
  if (e.rx_n >= kCoppSeqSlots)
  {
    return;
  }
  if (!data.empty())
  {
    std::copy(data.begin(), data.end(), e.rx_q[e.rx_n].begin());
  }
  e.rx_len[e.rx_n] = data.size();
  e.rx_seq_port[e.rx_n] = port;
  ++e.rx_n;
}

bool dest_is_local(CoppEndpoint const& e, bool destination,
                   std::uint16_t scid) noexcept
{
  if (!destination)
  {
    return true;
  }
  return scid == static_cast<std::uint16_t>(e.local_scid);
}

// 211.0-B-6 3.2.4: a P-frame data field holds SPDUs. Each is read by its
// Format ID (book bit 0) first. A fixed SPDU with Type Identifier '0' is a
// PLCW (3.2.4.3.1). A Type 1 SPDU holds 16-bit directives (3.2.4.4.2,
// B1.1.2); COP-P takes SET V(R) from them (B1.5, 7.2.3.2.2 b) and leaves the
// others to the MAC. Reserved SPDU types are skipped.
void coppSpduDirectives(CoppEndpoint& e, std::span<const std::byte> data) noexcept
{
  for (std::size_t i = 0; i + kSpduObjectOctets <= data.size(); i += kSpduObjectOctets)
  {
    const auto vr = decodeSetVr(data.subspan(i, kSpduObjectOctets), nullptr);
    if (vr)
    {
      farmPSetVr(e.farm, e.sys, *vr);  // RE2
    }
  }
}

void coppReceiveSpdus(CoppEndpoint& e, std::span<const std::byte> data) noexcept
{
  std::size_t pos = 0;
  while (pos < data.size())
  {
    const std::size_t at = pos;
    const auto s = nextSpdu(data, pos);
    if (!s)
    {
      // A cut-short fixed SPDU is a PLCW that does not match the PLCW format
      // (7.2.3.3 note 5 a). A cut-short variable SPDU ends the walk.
      if ((std::to_integer<std::uint8_t>(data[at]) & kSpduFormatIdBit) != 0U)
      {
        coppOnPlcw(e, Plcw16{}, false);
      }
      return;
    }
    if (s->kind == SpduKind::plcw)
    {
      const auto plcw = decodePlcw(s->body);
      coppOnPlcw(e, plcw.has_value() ? *plcw : Plcw16{}, plcw.has_value());
    }
    else if (s->kind == SpduKind::type1)
    {
      coppSpduDirectives(e, s->body);
    }
    else
    {
      /* No action: reserved SPDU types (tables 3-5 and 3-6). */
    }
  }
}

void coppReceiveUslp(CoppEndpoint& e, PltuView const& pltu) noexcept
{
  const auto u = decodeUslp(pltu.frame);
  if (!u)
  {
    if (farmPOnFrame(e.farm, e.sys, false, false, 0) != FarmPDisposition::accepted)
    {
      /* 211.0-B-6 7.3.1 RE1 discards an invalid frame. No FARM variable
         changes. This function returns and does not pass the frame on. */
    }
    return;
  }
  if (u->fields.protocol_control)
  {
    coppReceiveSpdus(e, u->tfdz);
    return;
  }
  const auto fsn = static_cast<std::uint8_t>(u->fields.vcf_count & 0xFFU);
  if (farmPOnFrame(e.farm, e.sys, true, u->fields.expedited, fsn) !=
      FarmPDisposition::accepted)
  {
    return;
  }
  coppDeliverRx(e, u->tfdz, u->fields.expedited, e.port_id);
}

void coppReceiveV3(CoppEndpoint& e, PltuView const& pltu) noexcept
{
  if (pltu.frame.size() > coppMaxFrameLength(e))
  {
    (void)farmPOnFrame(e.farm, e.sys, false, false, 0);
    return;
  }
  const auto v3 = decodeV3(pltu.frame);
  if (!v3)
  {
    if (farmPOnFrame(e.farm, e.sys, false, false, 0) != FarmPDisposition::accepted)
    {
      /* 211.0-B-6 7.3.1 RE1 discards an invalid frame. No FARM variable
         changes. This function returns and does not pass the frame on. */
    }
    return;
  }
  if (!dest_is_local(e, v3->fields.destination,
                     static_cast<std::uint16_t>(v3->fields.scid)))
  {
    return;
  }
  if (v3->fields.p_frame)
  {
    coppReceiveSpdus(e, v3->data);
    return;
  }
  if (farmPOnFrame(e.farm, e.sys, true, v3->fields.qos_expedited, v3->fields.fsn) !=
      FarmPDisposition::accepted)
  {
    return;
  }
  coppDeliverRx(e, v3->data, v3->fields.qos_expedited, v3->fields.port_id);
}

}  // namespace

void coppReceiveBytes(CoppEndpoint& e, std::span<const std::byte> octets) noexcept
{
  const auto pltu = decodePltu(octets);
  if (!pltu)
  {
    if (farmPOnFrame(e.farm, e.sys, false, false, 0) != FarmPDisposition::accepted)
    {
      /* 211.0-B-6 7.3.1 RE1 discards an invalid frame. No FARM variable
         changes. This function returns and does not pass the frame on. */
    }
    return;
  }
  if (e.uslp)
  {
    coppReceiveUslp(e, *pltu);
    return;
  }
  coppReceiveV3(e, *pltu);
}

namespace
{

[[nodiscard]] Result<std::size_t> coppEncodeUslp(CoppEndpoint& e, std::span<std::byte> out,
                                     bool p_frame, bool expedited, std::uint8_t fsn,
                                     std::span<const std::byte> payload) noexcept
{
  UslpFields hdr{};
  hdr.scid = e.uslp_remote;
  hdr.destination = true;
  hdr.vcid = e.vcid;
  hdr.map_id = e.map_id;
  hdr.expedited = expedited;
  hdr.protocol_control = p_frame;
  hdr.vcf_count_len = 1;  // 732.1 C1.11 Prox-1
  hdr.vcf_count = fsn;
  hdr.tfdz_construction = kUslpConstructionNoSeg;
  hdr.upid = kUslpUpidSpacePacket;
  const auto vn = encodeUslp(g_tfScratch, hdr, payload);
  if (!vn)
  {
    return vn;
  }
  return encodePltu(out, std::span<const std::byte>(g_tfScratch.data(), *vn));
}

[[nodiscard]] Result<std::size_t> coppSendPlcw(CoppEndpoint& e, std::span<std::byte> out) noexcept
{
  std::array<std::byte, kPlcwSize> raw{};
  const auto n = encodePlcw(raw, farmPReport(e.farm, coppPcid(e)));
  if (!n)
  {
    return n;
  }
  // 211.0-B-6 §3.2.2.11.3 / §3.2.4.3.2.1.2 (R-52, DLL-12): PLCW is an Expedited
  // P-frame and increments the PCID's monotonic modulo-256 EXP_FSN (VE(S)).
  const std::uint8_t exp_fsn = coppNextExpFsn(e);
  // 6.2.3.6.2: each flag goes false when its unit is selected for output. There is no Type 3 status report SPDU
  // (DLL-24): the PLCW is the status report, so selecting it clears both.
  e.sys.need_plcw = false;
  e.sys.need_status_report = false;
  e.sys.u_frame_last_sent = false;   // 4.1.3.3 note 2
  e.sys.plcw_timer_reload = true;    // 6.3.1.4.3: reload the PLCW TIMER when a PLCW is transmitted
  ++e.plcw_tx_n;                     // bench count: PLCWs selected for output (both framings)
  if (e.uslp)
  {
    return coppEncodeUslp(e, out, true, true, exp_fsn,
                            std::span<const std::byte>(raw.data(), *n));
  }
  V3Fields hdr{};
  hdr.p_frame = true;
  hdr.qos_expedited = true;
  hdr.pcid = coppPcid(e);
  hdr.scid = e.remote_scid;
  hdr.destination = true;
  hdr.port_id = PortId{0};
  hdr.fsn = exp_fsn;
  const auto vn = encodeV3(g_tfScratch, hdr, raw);
  if (!vn)
  {
    return vn;
  }
  return encodePltu(out, std::span<const std::byte>(g_tfScratch.data(), *vn));
}

void coppTakePayload(CoppEndpoint& e, FopPSend kind, V3Fields& hdr,
                       std::span<const std::byte>& payload, bool& user_defined) noexcept
{
  hdr.pcid = coppPcid(e);
  hdr.scid = e.remote_scid;
  hdr.destination = true;
  hdr.port_id = e.port_id;
  hdr.fsn = e.fop.last_send_fsn;
  if (kind == FopPSend::expedited)
  {
    hdr.qos_expedited = true;
    payload = std::span<const std::byte>(e.exp_q.data(), e.exp_len);
    user_defined = e.exp_user_defined;
    e.exp_full = false;
    e.exp_len = 0;
    e.exp_user_defined = false;
    return;
  }
  if (kind == FopPSend::new_seq && e.seq_n > 0)
  {
    const std::size_t n = e.seq_len[0];
    user_defined = e.seq_user_defined[0];
    if (e.fop.sent_n == 0)
    {
      payload = {};
      return;
    }
    const auto slot = static_cast<std::uint8_t>(e.fop.sent_n - 1U);
    if (n != 0)
    {
      std::copy(e.seq_q[0].begin(),
                e.seq_q[0].begin() + static_cast<std::ptrdiff_t>(n),
                e.fop.sent_payload[slot].begin());
    }
    e.fop.sent_payload_len[slot] = n;
    e.fop.sent_payload_ud[slot] = user_defined;
    payload = std::span<const std::byte>(e.fop.sent_payload[slot].data(), n);
    for (std::uint8_t i = 0; i + 1U < e.seq_n; ++i)
    {
      e.seq_q[i] = e.seq_q[i + 1U];
      e.seq_len[i] = e.seq_len[i + 1U];
      e.seq_user_defined[i] = e.seq_user_defined[i + 1U];
    }
    --e.seq_n;
    return;
  }
  const auto fsn = e.fop.last_send_fsn;
  for (std::uint8_t i = 0; i < e.fop.sent_n; ++i)
  {
    if (e.fop.sent[i] == fsn)
    {
      payload = std::span<const std::byte>(e.fop.sent_payload[i].data(),
                                           e.fop.sent_payload_len[i]);
      user_defined = e.fop.sent_payload_ud[i];
      return;
    }
  }
  payload = {};
}

}  // namespace

std::uint32_t coppRetransmitCount(CoppEndpoint const& e) noexcept
{
  return e.retransmit_n;
}

std::uint32_t coppSyncLossCount(CoppEndpoint const& e) noexcept
{
  return e.sync_loss_n;
}

std::uint32_t coppPlcwTxCount(CoppEndpoint const& e) noexcept
{
  return e.plcw_tx_n;
}

std::uint32_t coppExpRadiatedCount(CoppEndpoint const& e) noexcept
{
  return e.exp_radiated_n;
}

std::uint32_t coppSeqTransferredCount(CoppEndpoint const& e) noexcept
{
  return e.seq_transferred_n;
}

[[nodiscard]] Result<std::size_t> coppBytesToSend(CoppEndpoint& e, std::span<std::byte> out,
                                                  CoppOutput output) noexcept
{
  // 4.1.3.3: the Frame Sublayer selects the unit; COP-P builds it. FARM-P RE7 gives the PLCW contents.
  e.fop.last_send_kind = FopPSend::none;
  if (output == CoppOutput::plcw)
  {
    return coppSendPlcw(e, out);
  }
  // 7.2.3.3 SE1 fills the U-frame request, or gives none (nothing to send, or S2 where SE1 is N/A).
  const FopPSend kind = fopPNeedFrame(e.fop, e.exp_full, e.seq_n != 0);
  if (kind == FopPSend::none)
  {
    return std::size_t{0};
  }
  // FOP-P has assigned the frame: a new SEQ frame has its N(S) and is in the Sent queue
  // (7.2.3.1.8 f). Report that now, before the encode, so an encode failure cannot hide
  // the N(S). The frame stays in the Sent queue and goes out later as a resend (SE1),
  // so the caller can still match the PLCW that acknowledges it.
  e.fop.last_send_kind = kind;
  V3Fields hdr{};
  std::span<const std::byte> payload{};
  bool user_defined = false;
  coppTakePayload(e, kind, hdr, payload, user_defined);
  Result<std::size_t> n{std::size_t{0}};
  if (e.uslp)
  {
    n = coppEncodeUslp(e, out, false, hdr.qos_expedited, hdr.fsn, payload);
  }
  else
  {
    const auto vn = user_defined ? encodeV3UserDefined(g_tfScratch, hdr, payload)
                                 : encodeV3(g_tfScratch, hdr, payload);
    if (!vn)
    {
      return vn;
    }
    n = encodePltu(out, std::span<const std::byte>(g_tfScratch.data(), *vn));
  }
  // 211.0 section 7.2.3 SE1 resend. Count a frame that left the sender.
  if (kind == FopPSend::resend_seq && n.has_value() && *n > 0)
  {
    ++e.retransmit_n;
  }
  if (n.has_value() && *n > 0)
  {
    e.sys.u_frame_last_sent = true;  // 4.1.3.3 note 3: a U-frame was sent
    if (kind == FopPSend::expedited)
    {
      ++e.exp_radiated_n;
      if (e.send_notice_sink != nullptr)
      {
        e.send_notice_sink(e.send_notice_ctx, CoppSendNoticeKind::exp_radiated,
                           e.fop.last_send_fsn);
      }
    }
  }
  return n;
}

}  // namespace starcom::ccsds
