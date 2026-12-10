// Proximity-1 session control and its directive SPDUs.
// No state.
// The caller owns MacSession.
// Book: CCSDS 211.0-B-6 section 4.2 (MAC sublayer) and section 6 (state tables).

#include "starcom/ccsds/mac.h"

#include <bit>

namespace starcom::ccsds
{
namespace
{

void startIntervalClock(MacSession& m, Tick now) noexcept
{
  if (!m.interval_clock_started)
  {
    m.interval_clock_started = true;
    m.last_now = now;
  }
}

void loadWait(MacSession& m, Tick dur) noexcept
{
  m.wait_left = dur;
  m.wait_armed = dur != 0;
}

void clearWait(MacSession& m) noexcept
{
  m.wait_left = 0;
  m.wait_armed = false;
}

Tick reconnectWaitDuration(MacSession const& m) noexcept
{
  return (m.mib.reconnect_wait_duration != 0) ? m.mib.reconnect_wait_duration
                                              : m.mib.drop_carrier_duration;
}

bool isRadioRequest(MacNotify n) noexcept
{
  return n == MacNotify::comm_change_apply_rx || n == MacNotify::comm_change_ok ||
         n == MacNotify::comm_change_revert || n == MacNotify::token_pass_limit;
}

void notify(MacSession& m, MacNotify n) noexcept
{
  if (n == MacNotify::none)
  {
    return;
  }
  m.notify = n;
  if (isRadioRequest(n))
  {
    m.radio_request = n;  // latest PHY request wins
    return;
  }
  if (m.notify_q_len < kMacNotifyQueueCap)
  {
    const std::size_t i =
        (static_cast<std::size_t>(m.notify_q_head) + m.notify_q_len) % kMacNotifyQueueCap;
    m.notify_q[i] = n;
    ++m.notify_q_len;
  }
}

void applyTable66(MacSession& m) noexcept
{
  m.transmit_on = false;
  m.modulation = false;
  m.persistence = false;
  m.ss = 0;
  m.x = 0;
  m.y = 0;
  m.z = 0;
  clearWait(m);
  m.carrier_loss_left = 0;
  m.plcw_left = 0;
  m.hail_life_left = 0;
  m.resync_wait_left = 0;
  m.resync_life_left = 0;
  m.resync_running = false;
  m.resync_abort = false;
  m.mac_frame_pending = false;
  m.mac_queue_len = 0;
  m.setvr_queued = false;
  m.token_fail_n = 0;
  m.fifo_empty = true;
  macSetNeedPlcw(m, true);
  macSetNeedStatusReport(m, true);
  m.radio_request = MacNotify::none;
  m.carrier_only_received = false;
  // Annex D notices already posted (hail_fail at PA8) must survive enterS1.
}

struct StateFx
{
  MacState state;
  MacMode mode;
  bool tx;
  std::uint8_t ss;
};

constexpr StateFx kStateFx[] = {
    {MacState::s1, MacMode::inactive, false, kMacSs0},
    {MacState::s2, MacMode::connecting_l, false, kMacSs0},
    {MacState::s80, MacMode::active, false, kMacSs0},
    {MacState::s31, MacMode::connecting_t, true, kMacSs1},
    {MacState::s11, MacMode::connecting_t, true, kMacSs1},
    {MacState::s32, MacMode::connecting_t, true, kMacSs2},
    {MacState::s12, MacMode::connecting_t, true, kMacSs2},
    {MacState::s33, MacMode::connecting_t, true, kMacSs3},
    {MacState::s13, MacMode::connecting_t, true, kMacSs3},
    {MacState::s34, MacMode::connecting_t, true, kMacSs4},
    {MacState::s14, MacMode::connecting_t, true, kMacSs4},
    {MacState::s35, MacMode::connecting_t, false, kMacSs5},
    {MacState::s36, MacMode::connecting_t, false, kMacSs5},
    {MacState::s41, MacMode::active, true, kMacSs1},
    {MacState::s51, MacMode::active, true, kMacSs1},
    {MacState::s42, MacMode::active, true, kMacSs2},
    {MacState::s52, MacMode::active, true, kMacSs2},
    {MacState::s40, MacMode::active, true, kMacSs0},
    {MacState::s50, MacMode::active, true, kMacSs0},
    {MacState::s48, MacMode::active, true, kMacSs6},
    {MacState::s56, MacMode::active, true, kMacSs6},
    {MacState::s45, MacMode::active, true, kMacSs4},
    {MacState::s58, MacMode::active, true, kMacSs4},
    {MacState::s54, MacMode::active, true, kMacSs3},
    {MacState::s55, MacMode::active, true, kMacSs7},
    {MacState::s60, MacMode::active, false, kMacSs0},
    {MacState::s61, MacMode::active, false, kMacSs1},
    {MacState::s62, MacMode::active, false, kMacSs2},
};

void updateCarrierLossTimer(MacSession& m) noexcept;

void applyState(MacSession& m, MacState s) noexcept
{
  m.state = s;
  if (s == MacState::s71)
  {
    m.duplex = MacDuplex::simplex_transmit;
    m.mode = MacMode::active;
    m.transmit_on = true;
    m.ss = 0;
  }
  else if (s == MacState::s72)
  {
    m.duplex = MacDuplex::simplex_receive;
    m.mode = MacMode::active;
    m.transmit_on = false;
    m.ss = 0;
  }
  else
  {
    for (StateFx const& row : kStateFx)
    {
      if (row.state == s)
      {
        m.mode = row.mode;
        m.transmit_on = row.tx;
        m.ss = row.ss;
        break;
      }
    }
  }
  updateCarrierLossTimer(m);
}

// 211.0-B-6 §6.3.1.3.2 and §6.3.1.3.3 (R-58):
// Reset to 0 while CARRIER_ACQUIRED is true; otherwise load when all four
// state conditions hold simultaneously.
void updateCarrierLossTimer(MacSession& m) noexcept
{
  if (m.carrier_acquired)
  {
    m.carrier_loss_left = 0;
    return;
  }
  const bool rx_phase =
      (m.duplex == MacDuplex::full) ||
      (m.duplex == MacDuplex::half && !m.transmit_on);
  if (m.carrier_loss_left == 0 && m.mode == MacMode::active && rx_phase)
  {
    m.carrier_loss_left = m.mib.carrier_loss_timer_duration;
  }
}

void startHailLife(MacSession& m) noexcept
{
  m.hail_life_left = m.mib.hail_lifetime;
}

bool appendQueue(MacSession& m, std::span<const std::byte> src) noexcept;

// 211.0-B-6 4.2.2.6.3: a frame leaves the queue when it is sent. Only the SET V(R) frame goes here; the other
// queued directives stay.
void removeSetVr(MacSession& m) noexcept
{
  if (!m.setvr_queued)
  {
    return;
  }
  m.setvr_queued = false;
  const std::size_t end = m.setvr_pos + m.setvr_len;
  if (end > m.mac_queue_len)
  {
    return;
  }
  for (std::size_t i = end; i < m.mac_queue_len; ++i)
  {
    m.mac_queue[i - m.setvr_len] = m.mac_queue[i];
  }
  m.mac_queue_len -= m.setvr_len;
  m.mac_frame_pending = m.mac_queue_len > 0;
}

void queueSetVr(MacSession& m) noexcept
{
  if (m.copp == nullptr)
  {
    return;
  }
  removeSetVr(m);  // a repeat replaces the SET V(R) that is still queued
  std::array<std::byte, kMacQueueCap> buf{};
  const auto n = encodeSetVr(buf, m.copp->fop.nn_r, m.copp->pcid);
  if (!n || !appendQueue(m, std::span<const std::byte>(buf.data(), *n)))
  {
    return;
  }
  m.setvr_pos = m.mac_queue_len - *n;
  m.setvr_len = *n;
  m.setvr_queued = true;
  m.mac_frame_pending = true;
  m.persistence = true;
}

// 211.0-B-6 1.5.3: bit 0 is the first bit sent and, in a value, the MSB. A
// directive word holds its 16 book bits in that order: book bit k is word bit
// 15 - k. bookPut places a field that starts at book bit `first` and is as
// wide as `mask`, MSB first; bookGet reads it back.
std::uint16_t bookPut(std::uint32_t value, std::uint32_t first, std::uint32_t mask) noexcept
{
  const auto width = static_cast<std::uint32_t>(std::bit_width(mask));
  return static_cast<std::uint16_t>((value & mask) << (kDirectiveBits - first - width));
}

std::uint32_t bookGet(std::uint16_t word, std::uint32_t first, std::uint32_t mask) noexcept
{
  const auto width = static_cast<std::uint32_t>(std::bit_width(mask));
  return (static_cast<std::uint32_t>(word) >> (kDirectiveBits - first - width)) & mask;
}

// Sends the word bit 0 first: octet 0 is book bits 0-7, octet 1 bits 8-15,
// bit k of an octet at 0x80 >> k.
[[nodiscard]] Result<std::size_t> writeBook16(std::span<std::byte> out, std::uint16_t book) noexcept
{
  if (out.size() < 2)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  out[0] = std::byte{static_cast<std::uint8_t>(book >> 8U)};
  out[1] = std::byte{static_cast<std::uint8_t>(book)};
  return std::size_t{2};
}

[[nodiscard]] Result<std::uint16_t> readBook16(std::span<const std::byte> octets) noexcept
{
  if (octets.size() < 2)
  {
    return tl::unexpected(Error::truncated);
  }
  const auto hi = std::to_integer<std::uint32_t>(octets[0]);
  const auto lo = std::to_integer<std::uint32_t>(octets[1]);
  return static_cast<std::uint16_t>((hi << 8U) | lo);
}

bool appendQueue(MacSession& m, std::span<const std::byte> src) noexcept
{
  if (src.empty() || m.mac_queue_len + src.size() > kMacQueueCap)
  {
    return false;
  }
  for (std::size_t i = 0; i < src.size(); ++i)
  {
    m.mac_queue[m.mac_queue_len + i] = src[i];
  }
  m.mac_queue_len += src.size();
  return true;
}

void clearMacQueue(MacSession& m) noexcept
{
  m.mac_queue_len = 0;
  m.setvr_queued = false;
  m.mac_frame_pending = false;
  m.fifo_empty = true;
}

void appendEncoded(MacSession& m, std::array<std::byte, 2> const& buf,
                   Result<std::size_t> const n) noexcept
{
  if (n)
  {
    if (!appendQueue(m, std::span<const std::byte>(buf.data(), *n)))
    {
      /* No action. queueFromCv starts at length 0. Each directive is
         2 octets, and four of them fit in kMacQueueCap. 211.0-B-6
         B1.1.2 names concatenation. It does not name a local-buffer
         failure. */
    }
  }
}

void queueFromCv(MacSession& m, MacCommValue const& cv) noexcept
{
  m.mac_queue_len = 0;
  m.setvr_queued = false;
  std::array<std::byte, 2> buf{};
  if (cv.has_pl_tx)
  {
    appendEncoded(m, buf, encodeSetPlExt(buf, cv.pl_tx));
  }
  appendEncoded(m, buf, encodeSetPhy(buf, cv.tx, true));
  if (cv.has_pl_rx)
  {
    appendEncoded(m, buf, encodeSetPlExt(buf, cv.pl_rx));
  }
  appendEncoded(m, buf, encodeSetPhy(buf, cv.rx, false));
  m.mac_frame_pending = m.mac_queue_len > 0;
  m.fifo_empty = !m.mac_frame_pending;
}

void queueHailSpdus(MacSession& m) noexcept
{
  queueFromCv(m, m.hail_cv);
}

void queueCommChangeSpdus(MacSession& m) noexcept
{
  queueFromCv(m, m.pending_cv_valid ? m.pending_cv : m.hail_cv);
}

void queueControl(MacSession& m, bool pass, bool rnmd) noexcept
{
  MacControlParams p{};
  p.pass = pass;
  p.rnmd = rnmd;
  m.mac_queue_len = 0;
  m.setvr_queued = false;
  const auto n = encodeSetControl(m.mac_queue, p);
  if (!n)
  {
    return;
  }
  m.mac_queue_len = *n;
  m.mac_frame_pending = true;
  m.fifo_empty = false;
}

void enterS1(MacSession& m, Tick /*now*/, bool end) noexcept
{
  // Annex D #10 is the end of a session, not a no-op return to S1 (pump_start_session
  // first sets MODE inactive while already in S1).
  const bool was_session = (m.state != MacState::s1);
  applyTable66(m);
  applyState(m, MacState::s1);
  if (m.copp != nullptr)
  {
    // Session startup: FARM-P RE0 (7.3.1), then Initialize (7.2.3.1.1), which empties the Sent
    // and Seq queues. Every enterS1 caller goes through here: hail fail, E26, E57, SET
    // INITIALIZE MODE, E28 / E61 / E73 and E58.
    coppStartSession(*m.copp);
  }
  if (end && was_session)
  {
    notify(m, MacNotify::end_session);
  }
}

// Counts t down by dt. True only on the call that takes t to 0.
bool tickDec(Tick& t, Tick dt) noexcept
{
  if (t == 0 || dt == 0)
  {
    return false;
  }
  if (dt >= t)
  {
    t = 0;
    return true;
  }
  t = t - dt;
  return t == 0;
}

void macTickPlcw(MacSession& m, Tick dt) noexcept
{
  // 6.3.1.4.3 first: a PLCW sent since the last tick restarts the count, so an expiry in this same tick does not
  // set NEED_PLCW just after a PLCW went out.
  macApplyPlcwTimerReload(m);
  if (m.mode == MacMode::inactive || m.mib.plcw_repeat_interval == 0)
  {
    return;
  }
  // applyTable66 leaves plcw_left at 0, so the MIB interval never armed.
  if (m.plcw_left == 0)
  {
    m.plcw_left = m.mib.plcw_repeat_interval;
    return;
  }
  if (tickDec(m.plcw_left, dt))
  {
    macSetNeedPlcw(m, true);
    m.plcw_left = m.mib.plcw_repeat_interval;
  }
}

bool macTickHail(MacSession& m, Tick now, Tick dt) noexcept
{
  if (m.hail_life_left != 0 && tickDec(m.hail_life_left, dt))
  {
    // PA8 / 211.0-B-6 section 4.2.2.5.4-5 and Annex D #1 (DLL-186): abort, notify
    // failure, PERSISTENCE false. Destination S1 is a project choice.
    // enterS1(..., false) so hail_fail is not overwritten by end_session (c9(ii)).
    m.persistence = false;
    m.hail_life_left = 0;
    notify(m, MacNotify::hail_fail);
    enterS1(m, now, false);
    return true;
  }
  return false;
}

// 211.0-B-6 7.2.3.2.2 e: the SET V(R) activity ends at the Resync_Response.
// FOP-P SE2 in S2 (7.2.3.3) has already set Resync false and State S1;
// here the MAC side ends: PERSISTENCE false (4.2.2.5.5), Resync_Notification
// of success (7.2.3.2.1 d). The SET V(R) frame leaves the queue if it is still
// there; the other queued directives stay (4.2.2.6.3).
void endResync(MacSession& m) noexcept
{
  removeSetVr(m);
  m.persistence = false;
  m.resync_wait_left = 0;
  m.resync_life_left = 0;
  m.resync_running = false;
  notify(m, MacNotify::resync_ok);
}

void macTickResync(MacSession& m, Tick dt) noexcept
{
  if (m.resync_life_left != 0 && tickDec(m.resync_life_left, dt))
  {
    // 4.2.2.5.4 and 4.2.2.5.5: the activity fails and is aborted, and the controller gets the failure notice.
    // FOP-P has no S2 exit on failure (7.2.3.3: SE2 or SE7 only), so FOP-P is left in S2. The controller
    // issues the Reset Request (SE7); the pump does it (pump_tick).
    notify(m, MacNotify::resync_fail);
    removeSetVr(m);
    m.resync_running = false;
    m.resync_wait_left = 0;
    m.persistence = false;
    m.resync_abort = true;
  }
  if (m.resync_wait_left != 0 && tickDec(m.resync_wait_left, dt) &&
      m.copp != nullptr && m.copp->fop.resync)
  {
    queueSetVr(m);
    m.resync_wait_left = m.mib.resync_waiting_period;
  }
}

bool runChart(MacSession& m, MacChartEvent ev) noexcept;

bool macTickCarrierLoss(MacSession& m, Tick dt) noexcept
{
  updateCarrierLossTimer(m);
  if (m.carrier_loss_left == 0 || !tickDec(m.carrier_loss_left, dt))
  {
    return false;
  }
  if (m.duplex == MacDuplex::full && m.state == MacState::s40)
  {
    if (m.role == MacRole::caller)
    {  // E80
      applyState(m, MacState::s80);
      loadWait(m, reconnectWaitDuration(m));
    }
    else
    {  // E82
      applyState(m, MacState::s2);
    }
    m.transmit_on = false;
    notify(m, MacNotify::carrier_loss_timer);
    return true;
  }
  // 211.0 table 6-10 E85 is the *responder's* carrier-loss, S60->S2.
  // Caller in S60 must not become connecting-L (both listen, no hail).
  if (m.duplex == MacDuplex::half && m.state == MacState::s60 &&
      m.role == MacRole::responder)
  {  // E85
    if (runChart(m, MacChartEvent::carrier_loss_timer_expires))
    {
      return true;
    }
    applyState(m, MacState::s2);
    m.transmit_on = false;
    notify(m, MacNotify::carrier_loss_timer);  // Annex D #9, DLL-194
    return true;
  }
  return false;
}

void macWaitExpiredConnect(MacSession& m) noexcept
{
  switch (m.state)
  {
    case MacState::s31:  // E4
      applyState(m, MacState::s32);
      m.modulation = true;
      loadWait(m, m.mib.acquisition_idle_duration);
      break;
    case MacState::s32:  // E5
      applyState(m, MacState::s33);
      queueHailSpdus(m);
      break;
    case MacState::s34:  // E7
      applyState(m, MacState::s35);
      m.transmit_on = false;
      loadWait(m, m.mib.hail_wait_duration);
      break;
    case MacState::s35:  // E8
      applyState(m, MacState::s31);
      m.modulation = false;
      m.transmit_on = true;
      loadWait(m, m.mib.carrier_only_duration);
      notify(m, MacNotify::hail_repeat);
      break;
    case MacState::s11:  // E32
      applyState(m, MacState::s12);
      m.modulation = true;
      loadWait(m, m.mib.acquisition_idle_duration);
      break;
    case MacState::s12:  // E33
      applyState(m, MacState::s13);
      queueHailSpdus(m);
      break;
    case MacState::s14:  // E35
      applyState(m, MacState::s36);
      m.modulation = false;
      m.transmit_on = false;
      m.carrier_only_received = false;
      loadWait(m, m.mib.hail_wait_duration);
      break;
    case MacState::s36:  // E36
      applyState(m, MacState::s11);
      m.transmit_on = true;
      loadWait(m, m.mib.carrier_only_duration);
      // Table 6-10 E36: send Annex D #11 only if CARRIER ONLY RECEIVED.
      if (m.carrier_only_received)
      {
        notify(m, MacNotify::carrier_only_heard);
        m.carrier_only_received = false;
      }
      break;
    default:
      break;
  }
}

void macWaitExpiredFull(MacSession& m, Tick now) noexcept
{
  switch (m.state)
  {
    case MacState::s41:  // E10
      applyState(m, MacState::s42);
      m.modulation = true;
      loadWait(m, m.mib.acquisition_idle_duration);
      break;
    case MacState::s42:  // E11
      applyState(m, MacState::s40);
      break;
    case MacState::s80:
      if (m.duplex == MacDuplex::half &&
          runChart(m, MacChartEvent::wt_timeout_reconnect_wait))
      {
        break;
      }
      if (m.duplex == MacDuplex::full)
      {  // E81
        applyState(m, MacState::s31);
      }
      else
      {  // E84
        applyState(m, MacState::s11);
      }
      m.persistence = true;
      m.transmit_on = true;
      m.token_fail_n = 0;
      loadWait(m, m.mib.carrier_only_duration);
      startHailLife(m);
      break;
    case MacState::s45:  // E26
      enterS1(m, now, true);
      break;
    case MacState::s48:
      if (m.y == 3)
      {  // E18
        m.y = 1;
      }
      else if (m.y == kMacYActOnRccd)
      {  // E20
        m.y = 0;
        m.persistence = false;
        macSetNeedPlcw(m, true);
        m.modulation = false;
        applyState(m, MacState::s41);
        loadWait(m, m.mib.carrier_only_duration);
        notify(m, MacNotify::comm_change_ok);
      }
      else
      {
        /* no action: Y is not 3 and not 5, so wait expiry in S48 does nothing */
      }
      break;
    default:
      break;
  }
}

// 211.0 6.2.4.10.2: Comm_Change_Lifetime is "a maximum number of times this
// activity is to be repeated before the activity is aborted". The first send
// is not a repeat, so a repeat is left while sends <= lifetime.
bool commChangeLifetimeLeft(MacSession const& m) noexcept
{
  return m.comm_change_sends <= m.mib.comm_change_lifetime;
}

void applyChartEffects(MacSession& m, std::uint32_t effects) noexcept
{
  if ((effects & MacChartEffects::kQueueCommChange) != 0U)
  {
    queueCommChangeSpdus(m);
  }
  if ((effects & MacChartEffects::kQueueToken) != 0U)
  {
    queueControl(m, true, false);
  }
  if ((effects & MacChartEffects::kQueueRnmd) != 0U)
  {
    queueControl(m, false, true);
  }
  if ((effects & MacChartEffects::kLoadWtSendDuration) != 0U)
  {
    loadWait(m, m.mib.send_duration);
  }
  if ((effects & MacChartEffects::kLoadWtTailIdle) != 0U)
  {
    loadWait(m, m.mib.tail_idle_duration);
  }
  if ((effects & MacChartEffects::kLoadWtReceiveDuration) != 0U)
  {
    loadWait(m, m.mib.receive_duration);
  }
  if ((effects & MacChartEffects::kLoadWtCarrierOnly) != 0U)
  {
    loadWait(m, m.mib.carrier_only_duration);
  }
  if ((effects & MacChartEffects::kLoadWtReconnectWait) != 0U)
  {
    loadWait(m, reconnectWaitDuration(m));
  }
  if ((effects & MacChartEffects::kStartHailLife) != 0U)
  {
    m.token_fail_n = 0;
    startHailLife(m);
  }
  if ((effects & MacChartEffects::kNotifyTokenPassLimit) != 0U)
  {
    if (m.role != MacRole::caller)
    {
      m.token_fail_n = 0;
      macSetNeedPlcw(m, true);
    }
    notify(m, MacNotify::token_pass_limit);
  }
  if ((effects & MacChartEffects::kNotifyCommChangeRevert) != 0U)
  {
    notify(m, MacNotify::comm_change_revert);
  }
  if ((effects & MacChartEffects::kNotifyCarrierLoss) != 0U)
  {
    notify(m, MacNotify::carrier_loss_timer);
  }
}

// Run one event through the registered STARS dispatcher, seeded from m.state.
// False: no dispatcher, or the chart declined (no row fired). The core then
// runs its fallback. On true, an external row and any returned effects have
// been applied.
bool runChart(MacSession& m, MacChartEvent ev) noexcept
{
  if (m.chart_dispatch == nullptr)
  {
    return false;
  }
  MacChartOutcome const o = m.chart_dispatch(m, ev);
  if (!o.handled)
  {
    return false;
  }
  if (o.state_changed)
  {
    applyState(m, o.state_after);
  }
  applyChartEffects(m, o.effects);
  return true;
}

// 211.0-B-6 4.2.2.5.4 / 4.2.2.5.5 + PA1_S80 (ruling J5): caller abort to S80;
// responder has no PA1 row and recovers via E85 or PA4.
bool dispatchCommChangeLifetimeExpiry(MacSession& m) noexcept
{
  if (runChart(m, MacChartEvent::comm_change_lifetime_expires))
  {
    return true;
  }
  if (m.role != MacRole::caller || (m.y != 2 && m.y != 3))
  {
    return false;
  }
  m.y = 0;
  m.persistence = false;
  m.comm_change_sends = 0;
  m.transmit_on = false;
  applyState(m, MacState::s80);
  loadWait(m, reconnectWaitDuration(m));
  notify(m, MacNotify::comm_change_failed);
  notify(m, MacNotify::comm_change_revert);
  return true;
}

// 211.0-B-6 Annex C: Maximum_Failed_Token_Passes counts the S50-S56-S58-S62-E50-S51-S52-S50 cycles (++token_fail_n
// in halfExpiredS62) "before E83 is triggered". 0 = no limit (the parameter is Optional, no book default).
bool tokenPassLimitReached(MacSession const& m) noexcept
{
  return m.mib.maximum_failed_token_passes != 0 &&
         m.token_fail_n >= m.mib.maximum_failed_token_passes;
}

// Token Pass attempts exceeded (Maximum_Failed_Token_Passes), from S50.
// Dispatches E83 (caller -> S80) or PA4 (responder -> S2) through the chart
// seam first, keeping CVB untouched (ruling J10 N9).
void dispatchTokenPassLimit(MacSession& m) noexcept
{
  if (runChart(m, MacChartEvent::token_pass_attempts_exceeded))
  {
    return;
  }
  const bool comm_change_in_flight = (m.y != 0);
  m.transmit_on = false;
  m.y = 0;
  m.comm_change_sends = 0;
  if (m.role == MacRole::caller)
  {  // E83
    applyState(m, MacState::s80);
    loadWait(m, reconnectWaitDuration(m));
  }
  else
  {  // PA4
    applyState(m, MacState::s2);
    macSetNeedPlcw(m, true);
    m.persistence = false;
    m.token_fail_n = 0;
  }
  if (comm_change_in_flight)
  {
    m.persistence = false;
    notify(m, MacNotify::comm_change_failed);  // Annex D #1, DLL-186
  }
  notify(m, MacNotify::token_pass_limit);
}

void halfExpiredS50(MacSession& m) noexcept
{
  if (tokenPassLimitReached(m))
  {  // E83 (caller) or PA4 (responder)
    dispatchTokenPassLimit(m);
    return;
  }
  // Table 6-10 E38 sets PERSISTENCE and does not reload Send_Duration.
  // E39 needs NEED_PLCW false. Project choice for the book's E38/E39 hole (PICS exception X108 on
  // DLL-28): while PERSISTENCE is true, macFifoSource still offers a PLCW when NEED_PLCW is true
  // (COP-P makes it; it is not in the MAC queue, 4.1.3.3 b/e), so E39 can complete.
  // 4.2.2.5.2 read literally would select only MAC-queue frames.
  // J28 / W1: the book has no Y guard (Y=0 is in the resulting-state column).
  m.persistence = true;
}

void halfExpiredS52(MacSession& m) noexcept
{
  // E41 (S52 to S50). E64 is the guarded entry action of S50 (Y is 1 or 3).
  // E65 runs on real No_Frames_Pending (211.0 6.3.2.3), not assumed on S50 entry.
  if (runChart(m, MacChartEvent::wt_timeout_acquisition_idle))
  {
    return;
  }
  applyState(m, MacState::s50);
  loadWait(m, m.mib.send_duration);
  if (m.y == 1 || m.y == 3)
  {  // E64
    m.y = 2;
    m.persistence = true;
    notify(m, MacNotify::comm_change_apply_rx);
  }
}

void halfExpiredS58(MacSession& m) noexcept
{
  if (m.y == 2)
  {  // E67
    if (!runChart(m, MacChartEvent::wt_timeout_tail_idle))
    {
      m.y = 3;
      if (commChangeLifetimeLeft(m))
      {  // the count stops at the lifetime
        ++m.comm_change_sends;
      }
      applyState(m, MacState::s62);
      loadWait(m, m.mib.receive_duration);
    }
  }
  else
  {  // E43
    applyState(m, MacState::s62);
    m.persistence = false;
    m.modulation = false;
    loadWait(m, m.mib.receive_duration);
  }
}

void halfExpiredS60(MacSession& m) noexcept
{
  if (m.carrier_acquired)
  {  // E44
    loadWait(m, m.mib.receive_duration);
    notify(m, MacNotify::sender_overran);
  }
  else
  {  // E48
    applyState(m, MacState::s51);
    loadWait(m, m.mib.carrier_only_duration);
  }
}

void halfExpiredS61(MacSession& m) noexcept
{
  if (m.carrier_acquired)
  {  // E45
    loadWait(m, m.mib.receive_duration);
    notify(m, MacNotify::no_data_this_contact);
    return;
  }
  // J10 Dev 3 removed: S61 -> E50 does not increment token_fail_n.
  if (m.y == 3 && !commChangeLifetimeLeft(m) &&
      dispatchCommChangeLifetimeExpiry(m))
  {
    return;
  }
  // E50 (S61 -> S51)
  applyState(m, MacState::s51);
  loadWait(m, m.mib.carrier_only_duration);
  notify(m, MacNotify::no_data_this_contact);
}

void halfExpiredS62(MacSession& m) noexcept
{
  if (m.carrier_acquired)
  {
    return;
  }
  // 211.0-B-6 Annex C counts the S50-S56-S58-S62-E50-S51-S52-S50 cycle.
  ++m.token_fail_n;
  if (m.y == 3 && !commChangeLifetimeLeft(m) &&
      dispatchCommChangeLifetimeExpiry(m))
  {
    return;
  }
  // E50 (S62 -> S51)
  applyState(m, MacState::s51);
  loadWait(m, m.mib.carrier_only_duration);
  notify(m, MacNotify::no_carrier_this_contact);
}

void macWaitExpiredHalf(MacSession& m, Tick now) noexcept
{
  switch (m.state)
  {
    case MacState::s50:  // E38 211.0 table 6-10 (from S50, Y=0)
      halfExpiredS50(m);
      break;
    case MacState::s51:  // E40
      applyState(m, MacState::s52);
      m.modulation = true;
      loadWait(m, m.mib.acquisition_idle_duration);
      break;
    case MacState::s52:  // E41
      halfExpiredS52(m);
      break;
    case MacState::s58:
      halfExpiredS58(m);
      break;
    case MacState::s55:  // E57
      enterS1(m, now, true);
      break;
    case MacState::s60:
      halfExpiredS60(m);
      break;
    case MacState::s61:
      halfExpiredS61(m);
      break;
    case MacState::s62:
      halfExpiredS62(m);
      break;
    default:
      break;
  }
}

void macOnWaitExpired(MacSession& m, Tick now) noexcept
{
  switch (m.state)
  {
    case MacState::s31:
    case MacState::s32:
    case MacState::s34:
    case MacState::s35:
    case MacState::s11:
    case MacState::s12:
    case MacState::s14:
    case MacState::s36:
      macWaitExpiredConnect(m);
      break;
    case MacState::s41:
    case MacState::s42:
    case MacState::s80:
    case MacState::s45:
    case MacState::s48:
      macWaitExpiredFull(m, now);
      break;
    default:
      macWaitExpiredHalf(m, now);
      break;
  }
}

void macOnValidS48(MacSession& m) noexcept
{
  // E17
  m.y = 0;
  m.z = 0;
  m.persistence = false;
  m.modulation = false;
  applyState(m, MacState::s41);
  loadWait(m, m.mib.carrier_only_duration);
  notify(m, MacNotify::comm_change_ok);
}

// Table 6-10 E47 (S62 to S61). A valid frame proves the carrier is
// locked even if the polled flag lags. False: still in S62, so E68
// must not run (no non-book S62 to S60 row).
bool runE47FromValidFrame(MacSession& m) noexcept
{
  m.carrier_acquired = true;
  m.carrier_loss_left = 0;
  if (runChart(m, MacChartEvent::carrier_lock_true))
  {
    return m.state != MacState::s62;
  }
  // No dispatcher, or the chart declined. Core E47: S62 to S61.
  applyState(m, MacState::s61);
  return true;
}

void macOnValidCommChange(MacSession& m) noexcept
{
  // Table 6-11 E68 is from S61 only. In S62, E47 first, then E68.
  if (m.state == MacState::s62)
  {
    if (!runE47FromValidFrame(m))
    {
      return;
    }
  }
  if (runChart(m, MacChartEvent::valid_frame))
  {
    return;
  }
  // No dispatcher, or the chart declined. E68 from S61 (E47 already
  // ran if we started in S62). Do not jump S62 to S60.
  m.y = 0;
  m.persistence = false;
  applyState(m, MacState::s60);
  // The consumer retunes TX to the Comm Value Buffer on comm_change_ok. hail_cv
  // and CVB stay untouched per Table 6-11 E68 and Rocket Chip ruling HC1.
  notify(m, MacNotify::comm_change_ok);
}

}  // namespace

void macInit(MacSession& m, MacMib const& mib, MacDuplex duplex,
              CoppEndpoint* copp, CoppSysVars* sys) noexcept
{
  m = MacSession{};
  m.mib = mib;
  m.duplex = duplex;
  m.copp = copp;
  m.sys = (copp != nullptr) ? &copp->sys : sys;
  macSetNeedPlcw(m, true);
  macSetNeedStatusReport(m, true);
  applyTable66(m);
  applyState(m, MacState::s1);
}

void macSetInitializeMode(MacSession& m, Tick now) noexcept
{
  startIntervalClock(m, now);
  enterS1(m, now, true);
}

void macSetDuplex(MacSession& m, MacDuplex duplex) noexcept
{
  if (m.state != MacState::s1)
  {
    return;  // session duplex change is SET CONTROL PARAMETERS
  }
  m.duplex = duplex;
}

void macSetSduPending(MacSession& m, bool pending) noexcept
{
  m.sdu_pending = pending;
}

void macSetMode(MacSession& m, MacMode mode, Tick now) noexcept
{
  startIntervalClock(m, now);
  if (mode == MacMode::inactive)
  {
    enterS1(m, now, true);  // E28 / E61 / E73
    return;
  }
  if (m.state != MacState::s1)
  {
    return;
  }
  if (mode == MacMode::connecting_l)
  {
    applyState(m, MacState::s2);  // E1 / E29
    if (m.duplex == MacDuplex::half)
    {
      macSetNeedPlcw(m, true);
    }
    m.role = MacRole::responder;
    return;
  }
  if (mode == MacMode::connecting_t)
  {
    m.role = MacRole::caller;
    m.persistence = true;
    startHailLife(m);
    if (m.duplex == MacDuplex::full)
    {
      applyState(m, MacState::s31);  // E2
    }
    else if (m.duplex == MacDuplex::half)
    {
      applyState(m, MacState::s11);  // E31
    }
    else
    {
      return;
    }
    loadWait(m, m.mib.carrier_only_duration);
    return;
  }
  if (mode == MacMode::active)
  {
    if (m.duplex == MacDuplex::simplex_transmit)
    {
      applyState(m, MacState::s71);  // E71
      m.modulation = true;
    }
    else if (m.duplex == MacDuplex::simplex_receive)
    {
      applyState(m, MacState::s72);  // E72
    }
    else
    {
      /* no action: duplex is full or half, so active mode does not enter S71 or S72 */
    }
  }
}

void macStartReconnect(MacSession& m, Tick now) noexcept
{
  startIntervalClock(m, now);
  enterS1(m, now, false);
  m.role = MacRole::caller;
  applyState(m, MacState::s80);
  loadWait(m, reconnectWaitDuration(m));
}

void macOnHailReceived(MacSession& m, Tick now) noexcept
{
  (void)now;
  if (m.state == MacState::s2 && m.duplex == MacDuplex::full)
  {
    applyState(m, MacState::s41);  // E3
    macSetNeedPlcw(m, true);
    m.transmit_on = true;
    loadWait(m, m.mib.carrier_only_duration);
    m.hail_life_left = 0;  // c9(i): stop Hail_Lifetime once the hail succeeds
    notify(m, MacNotify::hail_ok);
    return;
  }
  if (m.state == MacState::s2 && m.duplex == MacDuplex::half)
  {
    applyState(m, MacState::s51);  // E30
    m.transmit_on = true;
    clearMacQueue(m);
    loadWait(m, m.mib.carrier_only_duration);
    // E30 does not reset COP-P. A hail heard in S2 can be a reconnect (E84
    // after E83, or after the responder's E85), and a reconnect keeps the
    // FARM-P and FOP-P variables (Table 6-2 S80; E85 'Utilize (do not
    // reset)'). If one end started a new session (a reboot), its PLCWs are
    // invalid at the other end: SE3 starts SYNCH_TIMER, and with Synch_Timeout
    // > 0 SE4 starts the SET V(R) activity (7.2.3.2, 7.2.3.3).
    m.hail_life_left = 0;  // c9(i): stop Hail_Lifetime once the hail succeeds
    notify(m, MacNotify::hail_ok);
  }
}

void macOnValidFrame(MacSession& m, Tick now) noexcept
{
  (void)now;
  // Token pass succeeded if the peer radiated. E83 counts failures only.
  if (m.mode == MacMode::active)
  {
    m.token_fail_n = 0;
  }
  if (m.state == MacState::s35)
  {  // E9
    applyState(m, MacState::s41);
    m.modulation = false;
    m.persistence = false;
    loadWait(m, m.mib.carrier_only_duration);
    m.hail_life_left = 0;  // c9(i): stop Hail_Lifetime once the hail succeeds (E9)
    notify(m, MacNotify::hail_ok);
    return;
  }
  if (m.state == MacState::s36)
  {  // E37
    applyState(m, MacState::s60);
    m.persistence = false;
    clearMacQueue(m);  // 6.3.2: hail SPDUs already left the FIFO (E34)
    loadWait(m, m.mib.receive_duration);
    m.hail_life_left = 0;  // c9(i): stop Hail_Lifetime once the hail succeeds (E37)
    notify(m, MacNotify::hail_ok);
    return;
  }
  if (m.state == MacState::s48 && m.z == 1)
  {  // E17
    macOnValidS48(m);
    return;
  }
  if (m.state == MacState::s61 && m.y != 3)
  {  // E46
    applyState(m, MacState::s60);
    return;
  }
  if ((m.state == MacState::s61 || m.state == MacState::s62) &&
      m.y == 3)
  {  // E68, from S61 only. S62 first runs E47 (carrier lock).
    macOnValidCommChange(m);
    return;
  }
  if (m.state == MacState::s62)
  {  // E47 followed by E46 (211.0 table 6-10): carrier lock S62 to S61,
     // then a valid frame with Y!=3 S61 to S60.
    m.carrier_acquired = true;
    m.carrier_loss_left = 0;
    applyState(m, MacState::s60);
  }
}

void macOnFifoEmpty(MacSession& m, Tick now) noexcept
{
  (void)now;
  m.fifo_empty = true;
  if (m.state == MacState::s33)
  {  // E6
    clearMacQueue(m);
    applyState(m, MacState::s34);
    loadWait(m, m.mib.tail_idle_duration);
    return;
  }
  if (m.state == MacState::s13)
  {  // E34
    // 6.3.2.2: FIFO empty + hail SPDUs radiated. Leaving mac_frame_pending
    // re-sends SET TX/RX/PL on the first data-services send contact, which
    // the peer (S60/S61) treats as E69 COMM_CHANGE (table 6-11).
    clearMacQueue(m);
    applyState(m, MacState::s14);
    loadWait(m, m.mib.tail_idle_duration);
    return;
  }
  if (m.state == MacState::s56)
  {
    m.mac_frame_pending = false;
    m.mac_queue_len = 0;
    m.setvr_queued = false;
    // 211.0-B-6 6.3.2.3 / 6.6.5: E42/E66 fire on No_Frames_Pending, not merely
    // on MAC-queue empty when an owed PLCW is still selectable.
    if (!macHasSelectableFrame(m))
    {
      macOnNoFramesPending(m, now);
    }
    return;
  }
  // A SET V(R) sent from S50: the frame leaves the queue when it is sent
  // (4.2.2.6.3; 7.2.3.2.2 c), and the other queued directives stay. PERSISTENCE
  // stays true until the Resync_Response or the Resync_Lifetime (7.2.3.2.2 e);
  // a repeat waits for Resync_Waiting_Period (macTickResync). Without this
  // MAC_FRAME_PENDING sticks, E39 never passes the token, and the
  // Resync_Response is never heard.
  if (m.state == MacState::s50 && m.y == 0 && m.resync_running)
  {
    removeSetVr(m);
    return;
  }
  if (m.state == MacState::s48 && m.y == 2)
  {  // E15
    m.y = 3;
    loadWait(m, m.mib.persistence_wait_time);
    return;
  }
  if (m.state == MacState::s48 && m.y == 4)
  {  // E19
    m.y = kMacYActOnRccd;
    loadWait(m, m.mib.tail_idle_duration);
  }
}

static void halfNoFramesPendingFallback(MacSession& m) noexcept
{
  // PC1 / W5: in S50, E53 and E55 first, then E65, then E39. The book gives
  // no priority; this is the only order that lets the RNMD go out (J8).
  if (m.state == MacState::s50 && m.x == 1)
  {  // E53
    m.x = 2;
    queueControl(m, false, true);
    return;
  }
  if (m.state == MacState::s50 && m.x == 4)
  {  // E55
    m.x = kMacXNoMoreData;
    applyState(m, MacState::s54);
    queueControl(m, false, true);
    return;
  }
  if (m.state == MacState::s50 && m.y == 2)
  {  // E65
    applyState(m, MacState::s56);
    queueCommChangeSpdus(m);
    return;
  }
  if (m.state == MacState::s50 && m.y == 0 && !macNeedPlcw(m))
  {  // E39
    applyState(m, MacState::s56);
    queueControl(m, true, false);
    return;
  }
  if (m.state == MacState::s56 && (m.y == 0 || m.y == 2))
  {  // E42 / E66
    applyState(m, MacState::s58);
    loadWait(m, m.mib.tail_idle_duration);
    return;
  }
  if (m.state == MacState::s54 && m.x == kMacXNoMoreData)
  {  // E56
    m.x = 0;
    applyState(m, MacState::s55);
    loadWait(m, m.mib.tail_idle_duration);
  }
}

void macOnNoFramesPending(MacSession& m, Tick now) noexcept
{
  (void)now;
  m.no_frames_pending = true;
  if (m.state == MacState::s40 && m.x == kMacXNoMoreData)
  {  // E25
    applyState(m, MacState::s45);
    loadWait(m, m.mib.tail_idle_duration);
    return;
  }
  if (m.state == MacState::s48 && m.y == 1)
  {  // E14
    m.y = 2;
    m.mac_frame_pending = true;
    return;
  }
  if (m.duplex == MacDuplex::half &&
      (m.state == MacState::s50 || m.state == MacState::s56 || m.state == MacState::s54) &&
      runChart(m, MacChartEvent::no_frames_pending))
  {
    return;
  }
  halfNoFramesPendingFallback(m);
}

void macLocalNoMoreData(MacSession& m, Tick now) noexcept
{
  (void)now;
  if (m.duplex == MacDuplex::full && m.state == MacState::s40)
  {
    if (m.x == 0)
    {  // E21
      m.x = 2;
      m.mac_frame_pending = true;
    }
    else if (m.x == 4)
    {  // E24
      m.x = kMacXNoMoreData;
      m.mac_frame_pending = true;
    }
    else
    {
      /* no action: X is not 0 and not 4, so local no-more-data in full-duplex S40 does nothing */
    }
    return;
  }
  if (m.duplex == MacDuplex::half)
  {
    if (m.x == 0)
    {  // E51
      m.x = 1;
    }
    else if (m.x == 3)
    {  // E52
      m.x = 4;
    }
    else
    {
      /* no action: X is not 0 and not 3, so local no-more-data in half duplex does nothing */
    }
  }
}

void macOnRnmd(MacSession& m, Tick now) noexcept
{
  if (m.duplex == MacDuplex::full && m.state == MacState::s40)
  {
    if (m.x == 0)
    {  // E22
      m.x = 4;
    }
    else if (m.x == 2)
    {  // E23
      m.x = kMacXNoMoreData;
    }
    else
    {
      /* no action: X is not 0 and not 2, so remote no-more-data in full-duplex S40 does nothing */
    }
    return;
  }
  if (m.duplex == MacDuplex::half)
  {
    if ((m.state == MacState::s60 || m.state == MacState::s61) && m.x == 2)
    {
      enterS1(m, now, true);  // E58
      return;
    }
    if ((m.state == MacState::s60 || m.state == MacState::s61) && m.x == 0)
    {
      m.x = 3;
      applyState(m, MacState::s51);
      loadWait(m, m.mib.carrier_only_duration);
      return;
    }
    if ((m.state == MacState::s60 || m.state == MacState::s61) && m.x == 1)
    {
      m.x = 4;
      applyState(m, MacState::s51);
      loadWait(m, m.mib.carrier_only_duration);
    }
  }
}

void macLocalCommChange(MacSession& m, Tick now) noexcept
{
  (void)now;
  if (m.duplex == MacDuplex::full && m.state == MacState::s40 && m.y == 0)
  {
    applyState(m, MacState::s48);  // E12
    m.y = 1;
    m.persistence = true;
    return;
  }
  if (m.duplex == MacDuplex::half)
  {
    if (m.state == MacState::s50)
    {  // E63
      m.y = 2;
      m.comm_change_sends = 0;  // a new activity (Comm_Change_Lifetime)
      m.persistence = true;
      notify(m, MacNotify::comm_change_apply_rx);
    }
    else if (m.y == 0)
    {  // E62
      m.y = 1;
      m.comm_change_sends = 0;
    }
    else
    {
      /* no action: state is not S50 and Y is not 0, so a local COMM_CHANGE in half duplex does nothing */
    }
  }
}

void macOnRemoteCommChange(MacSession& m, Tick now) noexcept
{
  (void)now;
  if (m.duplex == MacDuplex::full && m.state == MacState::s40 && m.y == 0)
  {
    applyState(m, MacState::s48);  // E13
    m.y = 4;
    m.persistence = true;
    return;
  }
  if (m.duplex == MacDuplex::half &&
      (m.state == MacState::s60 || m.state == MacState::s61))
  {  // E69
    if (!runChart(m, MacChartEvent::receive_comm_change))
    {
      applyState(m, MacState::s51);
      macSetNeedPlcw(m, true);
    }
    loadWait(m, m.mib.carrier_only_duration);
  }
}

void macOnToken(MacSession& m, Tick now) noexcept
{
  (void)now;
  if (m.state == MacState::s60 || m.state == MacState::s61)
  {  // E49
    applyState(m, MacState::s51);
    loadWait(m, m.mib.carrier_only_duration);
  }
}

void macSetCarrierAcquired(MacSession& m, bool acquired, Tick now) noexcept
{
  (void)now;
  m.carrier_acquired = acquired;
  if (acquired)
  {
    m.carrier_loss_left = 0;
    if (m.state == MacState::s36)
    {
      m.carrier_only_received = true;  // E36 / Annex D #11
    }
    if (m.state == MacState::s62)
    {  // E47
      applyState(m, MacState::s61);
    }
  }
  updateCarrierLossTimer(m);
}

void macSetSymbolInlock(MacSession& m, bool inlock, Tick now) noexcept
{
  m.symbol_inlock = inlock;
  if (!inlock && m.state == MacState::s48 &&
      (m.y == 1 || m.y == 2 || m.y == 3))
  {  // E16
    m.z = 1;
  }
  if (inlock && m.state == MacState::s35)
  {
    macOnValidFrame(m, now);  // Hail_Response option
  }
}

void macTick(MacSession& m, Tick now) noexcept
{
  Tick dt = 0;
  if (!m.interval_clock_started)
  {
    // c12: last_now starts at 0 from macInit. The first tick after init (or
    // re-init) must not take the whole uptime as dt (211.0 6.3.1.1.2 / 6.3.1.2).
    m.interval_clock_started = true;
    dt = 0;
  }
  else if (now > m.last_now)
  {
    dt = now - m.last_now;
  }
  m.last_now = now;
  if (m.copp != nullptr)
  {
    coppTick(*m.copp, now);
    macDriveSetVr(m, now);
  }
  macTickPlcw(m, dt);
  if (macTickHail(m, now, dt))
  {
    return;
  }
  macTickResync(m, dt);
  if (macTickCarrierLoss(m, dt))
  {
    return;  // one event; do not also expire Drop_Carrier_Duration this tick
  }
  if (!m.wait_armed || m.wait_left == 0)
  {
    if (tokenPassLimitReached(m) && m.state == MacState::s50)
    {  // E83 (caller) or PA4 (responder)
      dispatchTokenPassLimit(m);
    }
    updateCarrierLossTimer(m);
    return;
  }
  if (!tickDec(m.wait_left, dt))
  {
    updateCarrierLossTimer(m);
    return;
  }
  m.wait_armed = false;
  macOnWaitExpired(m, now);
  updateCarrierLossTimer(m);
}

void macPostNotify(MacSession& m, MacNotify n) noexcept
{
  notify(m, n);
}

MacNotify macPollNotify(MacSession& m) noexcept
{
  if (m.notify_q_len > 0)
  {
    const MacNotify n = m.notify_q[m.notify_q_head];
    m.notify_q_head = static_cast<std::uint8_t>(
        (static_cast<std::size_t>(m.notify_q_head) + 1U) % kMacNotifyQueueCap);
    --m.notify_q_len;
    if (m.notify_q_len > 0)
    {
      m.notify = m.notify_q[m.notify_q_head];
    }
    else
    {
      m.notify = m.radio_request;
    }
    return n;
  }
  const MacNotify n = m.radio_request;
  m.radio_request = MacNotify::none;
  m.notify = MacNotify::none;
  return n;
}

MacPhy macPhy(MacSession const& m) noexcept
{
  MacPhy p{};
  p.transmit = m.transmit_on;
  p.modulation = m.modulation && m.transmit_on;
  switch (m.state)
  {
    case MacState::s1:
    case MacState::s11:
    case MacState::s12:
    case MacState::s13:
    case MacState::s14:
    case MacState::s50:
    case MacState::s51:
    case MacState::s52:
    case MacState::s54:
    case MacState::s55:
    case MacState::s56:
    case MacState::s58:
    case MacState::s71:
      p.receive = false;
      break;
    default:
      p.receive = true;
      break;
  }
  return p;
}

bool macNeedPlcw(MacSession const& m) noexcept
{
  return m.sys != nullptr && m.sys->need_plcw;
}

void macSetNeedPlcw(MacSession& m, bool v) noexcept
{
  if (m.sys != nullptr)
  {
    m.sys->need_plcw = v;
  }
}

bool macNeedStatusReport(MacSession const& m) noexcept
{
  return m.sys != nullptr && m.sys->need_status_report;
}

void macSetNeedStatusReport(MacSession& m, bool v) noexcept
{
  if (m.sys != nullptr)
  {
    m.sys->need_status_report = v;
  }
}

bool macUFrameLastSent(MacSession const& m) noexcept
{
  return m.sys == nullptr || m.sys->u_frame_last_sent;
}

void macApplyPlcwTimerReload(MacSession& m) noexcept
{
  if (m.sys != nullptr && m.sys->plcw_timer_reload)
  {
    m.sys->plcw_timer_reload = false;
    m.plcw_left = m.mib.plcw_repeat_interval;  // 0 stays 0: infinite (6.2.4.19.2)
  }
}

static MacFifoSource macFifoSourceDataState(MacSession const& m) noexcept
{
  // 4.1.3.3 a: a frame from the MAC queue.
  if (m.mac_frame_pending)
  {
    return MacFifoSource::spdu;
  }
  const bool owed = macNeedPlcw(m) || macNeedStatusReport(m);
  // 4.1.3.3 b: PLCW/status when U-frame_last_sent is true. Under PERSISTENCE only NEED_PLCW lets a PLCW out:
  // project choice for the E38/E39 hole (DLL-28 exception X108), since E39 needs NEED_PLCW false.
  if (m.persistence ? macNeedPlcw(m) : (owed && macUFrameLastSent(m)))
  {
    return MacFifoSource::plcw;
  }
  // 4.2.2.5.2: while PERSISTENCE is true, no user data.
  if (m.persistence)
  {
    return MacFifoSource::idle;
  }
  // 4.1.3.3 c, d: a U-frame (COP-P orders expedited before sequence-controlled).
  if (m.sdu_pending)
  {
    return MacFifoSource::sdu;
  }
  // 4.1.3.3 e: PLCW/status when U-frame_last_sent is false.
  if (owed)
  {
    return MacFifoSource::plcw;
  }
  return MacFifoSource::idle;
}

MacFifoSource macFifoSource(MacSession const& m) noexcept
{
  if (!m.transmit_on || !m.modulation)
  {
    if (m.ss == kMacSs1 && m.transmit_on)
    {
      return MacFifoSource::carrier_only;
    }
    return MacFifoSource::none;
  }
  if (m.ss == kMacSs2 || m.ss == kMacSs4 || m.ss == kMacSs7)
  {
    return MacFifoSource::idle;
  }
  if (m.ss == kMacSs0 || m.ss == kMacSs3 || m.ss == kMacSs6)
  {
    return macFifoSourceDataState(m);
  }
  if (m.ss == kMacSs1)
  {
    return MacFifoSource::carrier_only;
  }
  return MacFifoSource::none;
}

bool macHasSelectableFrame(MacSession const& m) noexcept
{
  const MacFifoSource src = macFifoSource(m);
  return src == MacFifoSource::spdu ||
         src == MacFifoSource::plcw ||
         src == MacFifoSource::sdu;
}

[[nodiscard]] Result<std::size_t> encodeSetVr(std::span<std::byte> out, std::uint8_t seq_ctrl_fsn,
                                  Pcid /*pcid*/) noexcept
{
  // B1.5: 16 bits. Bit 0-7 SEQ_CTRL_FSN, 8-12 spare 0, 13-15 type 011.
  // PCID is associated with the FOP-P on the MAC that queues this (7.2.3.2.2 b).
  if (out.size() < 2)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  out[0] = static_cast<std::byte>(seq_ctrl_fsn);
  out[1] = static_cast<std::byte>(kSetVrDirectiveType);
  return std::size_t{2};
}

[[nodiscard]] Result<std::uint8_t> decodeSetVr(std::span<const std::byte> octets,
                                   Pcid* /*pcid_out*/) noexcept
{
  if (octets.size() < 2)
  {
    return tl::unexpected(Error::truncated);
  }
  const auto b1 = static_cast<std::uint8_t>(octets[1]);
  if ((b1 & kSpduTypeMask) != kSetVrDirectiveType || (b1 & kSetVrSpareMask) != 0)
  {
    return tl::unexpected(Error::truncated);
  }
  return static_cast<std::uint8_t>(octets[0]);
}

void macOnSetVrDirective(MacSession& m, std::uint8_t seq_ctrl_fsn) noexcept
{
  if (m.copp != nullptr)
  {
    farmPSetVr(m.copp->farm, m.copp->sys, seq_ctrl_fsn);  // RE2
  }
}

void macDriveSetVr(MacSession& m, Tick now) noexcept
{
  (void)now;
  if (m.copp == nullptr)
  {
    return;
  }
  if (!m.copp->fop.resync)
  {
    m.resync_abort = false;
    // The PLCW that ended the resync can reach FOP-P without macOnPlcw (a
    // caller that hands the received bytes to COP-P), so the MAC checks here.
    if (m.resync_running)
    {
      endResync(m);
    }
    return;
  }
  if (m.resync_abort)
  {
    return;  // failed: FOP-P stays in S2 until the controller issues SE7
  }
  if (m.resync_running)
  {
    return;  // a repeat waits for Resync_Waiting_Period (7.2.3.2.1 b, macTickResync)
  }
  // 7.2.3.2.2 a to d: FOP-P SE4 set Resync true. Build SET V(R) with NN(R),
  // load it in the MAC queue, MAC_FRAME_PENDING and PERSISTENCE true. Once.
  m.resync_running = true;
  queueSetVr(m);
  m.resync_wait_left = m.mib.resync_waiting_period;
  m.resync_life_left = m.mib.resync_lifetime;
}

void macOnPlcw(MacSession& m, Plcw16 const& w, bool format_ok, Tick now) noexcept
{
  (void)now;
  if (m.copp == nullptr)
  {
    return;
  }
  coppOnPlcw(*m.copp, w, format_ok);
  // 7.2.3.2.1 c / FOP-P SE2 S2: only a *valid* PLCW is Resync_Response.
  if (m.resync_running && !m.copp->fop.resync)
  {
    endResync(m);
  }
}

void macLoadHailCommValue(MacSession& m, MacCommValue const& cv) noexcept
{
  m.hail_cv = cv;
}

void macSetChartDispatch(MacSession& m, MacChartDispatch fn) noexcept
{
  m.chart_dispatch = fn;
}

void macLoadPendingCommValue(MacSession& m, MacCommValue const& cv) noexcept
{
  m.pending_cv = cv;
  m.pending_cv_valid = true;
}

// The queue holds bare 16-bit directives. On the air they go behind a Type 1
// SPDU header (3.2.4.2.2), so a receiver can tell them from a PLCW by the
// Format ID (3.2.4.3.1, 3.2.4.4.1).
[[nodiscard]] Result<std::size_t> macCopySpdu(MacSession const& m, std::span<std::byte> out) noexcept
{
  return encodeType1Spdus(out, std::span<const std::byte>(m.mac_queue.data(), m.mac_queue_len));
}

[[nodiscard]] Result<std::size_t> encodeType1Spdus(std::span<std::byte> out,
                                                   std::span<const std::byte> directives) noexcept
{
  if (directives.size() % kSpduObjectOctets != 0U)
  {
    return tl::unexpected(Error::truncated);
  }
  std::size_t at = 0;
  std::size_t in = 0;
  while (in < directives.size())
  {
    const std::size_t left = directives.size() - in;
    const std::size_t len = left < kType1MaxDataOctets ? left : kType1MaxDataOctets;
    if (out.size() - at < 1U + len)
    {
      return tl::unexpected(Error::buffer_too_small);
    }
    // Header: bit 0 Format ID '0', bits 1-3 '000' (Type 1), bits 4-7 length.
    out[at] = static_cast<std::byte>(
        (static_cast<unsigned>(kSpduType1) << kSpduVarTypeShift) | static_cast<unsigned>(len));
    for (std::size_t i = 0; i < len; ++i)
    {
      out[at + 1U + i] = directives[in + i];
    }
    at += 1U + len;
    in += len;
  }
  return at;
}

[[nodiscard]] Result<SpduView> nextSpdu(std::span<const std::byte> data, std::size_t& pos) noexcept
{
  if (pos >= data.size())
  {
    return tl::unexpected(Error::truncated);
  }
  const auto rest = data.subspan(pos);
  const auto head = std::to_integer<std::uint8_t>(rest[0]);
  if ((head & kSpduFormatIdBit) != 0U)
  {
    // Format ID '1': 16 bits, Type Identifier in bit 1 (3.2.4.3.1).
    if (rest.size() < kSpduFixedOctets)
    {
      return tl::unexpected(Error::truncated);
    }
    pos += kSpduFixedOctets;
    const bool plcw = (head & kSpduFixedTypeIdBit) == 0U;
    return SpduView{plcw ? SpduKind::plcw : SpduKind::fixed_reserved,
                    rest.first(kSpduFixedOctets)};
  }
  // Format ID '0': one header octet, then Data Field Length octets (3.2.4.2.2).
  const std::size_t len = head & kSpduVarLengthMask;
  if (rest.size() < 1U + len)
  {
    return tl::unexpected(Error::truncated);
  }
  pos += 1U + len;
  const auto type = static_cast<std::uint8_t>(
      (static_cast<unsigned>(head) >> kSpduVarTypeShift) & static_cast<unsigned>(kSpduVarTypeMask));
  return SpduView{type == kSpduType1 ? SpduKind::type1 : SpduKind::variable_other,
                  rest.subspan(1, len)};
}

std::uint8_t spduDirectiveType(std::span<const std::byte> octets) noexcept
{
  if (octets.size() < 2)
  {
    return 0xFF;
  }
  return static_cast<std::uint8_t>(std::to_integer<std::uint32_t>(octets[1]) & kSpduTypeMask);
}

[[nodiscard]] Result<std::size_t> encodeSetPhy(std::span<std::byte> out, MacPhyParams const& p,
                                  bool transmitter) noexcept
{
  // B1.2 and B1.4: mode 0-2, data rate 3-6, modulation 7, encoding 8-9,
  // frequency 10-12, Directive Type 13-15 ('000' TX, '010' RX).
  std::uint16_t book = 0;
  book |= bookPut(p.mode, 0U, kPhyModeMask);
  book |= bookPut(p.data_rate, 3U, kPhyRateMask);
  book |= bookPut(p.modulation, kPhyModBit, 0x01U);
  book |= bookPut(p.encoding, 8U, 0x03U);
  book |= bookPut(p.frequency, kPhyFreqShift, kPhyFreqMask);
  book |= bookPut(transmitter ? kSetTxDirectiveType : kSetRxDirectiveType, kDirTypeMsb, kSpduTypeMask);
  return writeBook16(out, book);
}

[[nodiscard]] Result<MacPhyParams> decodeSetPhy(std::span<const std::byte> octets,
                                   bool* transmitter_out) noexcept
{
  const auto book = readBook16(octets);
  if (!book)
  {
    return tl::unexpected(book.error());
  }
  const std::uint16_t w = *book;
  const std::uint32_t type = bookGet(w, kDirTypeMsb, kSpduTypeMask);
  if (type != kSetTxDirectiveType && type != kSetRxDirectiveType)
  {
    return tl::unexpected(Error::truncated);
  }
  if (transmitter_out != nullptr)
  {
    *transmitter_out = (type == kSetTxDirectiveType);
  }
  MacPhyParams p{};
  p.mode = static_cast<std::uint8_t>(bookGet(w, 0U, kPhyModeMask));
  p.data_rate = static_cast<std::uint8_t>(bookGet(w, 3U, kPhyRateMask));
  p.modulation = static_cast<std::uint8_t>(bookGet(w, kPhyModBit, 0x01U));
  p.encoding = static_cast<std::uint8_t>(bookGet(w, 8U, 0x03U));
  p.frequency = static_cast<std::uint8_t>(bookGet(w, kPhyFreqShift, kPhyFreqMask));
  return p;
}

[[nodiscard]] Result<std::size_t> encodeSetControl(std::span<std::byte> out,
                                      MacControlParams const& p) noexcept
{
  // Figure B-1, B1.3: time sample 0-5, duplex 6-8, reserved 9-10, Remote No
  // More Data 11, Token 12, Directive Type 13-15 '001'.
  std::uint16_t book = 0;
  book |= bookPut(p.time_sample, 0U, kCtrlTimeMask);
  book |= bookPut(p.duplex, kCtrlDuplexShift, kCtrlDuplexMask);
  book |= bookPut(p.rnmd ? 1U : 0U, kCtrlRnmdBit, 0x01U);
  book |= bookPut(p.pass ? 1U : 0U, kCtrlPassBit, 0x01U);
  book |= bookPut(kSetControlDirectiveType, kDirTypeMsb, kSpduTypeMask);
  return writeBook16(out, book);
}

[[nodiscard]] Result<MacControlParams> decodeSetControl(std::span<const std::byte> octets) noexcept
{
  const auto book = readBook16(octets);
  if (!book)
  {
    return tl::unexpected(book.error());
  }
  const std::uint16_t w = *book;
  if (bookGet(w, kDirTypeMsb, kSpduTypeMask) != kSetControlDirectiveType)
  {
    return tl::unexpected(Error::truncated);
  }
  MacControlParams p{};
  p.time_sample = static_cast<std::uint8_t>(bookGet(w, 0U, kCtrlTimeMask));
  p.duplex = static_cast<std::uint8_t>(bookGet(w, kCtrlDuplexShift, kCtrlDuplexMask));
  p.rnmd = bookGet(w, kCtrlRnmdBit, 0x01U) != 0;
  p.pass = bookGet(w, kCtrlPassBit, 0x01U) != 0;
  return p;
}

[[nodiscard]] Result<std::size_t> encodeSetPlExt(std::span<std::byte> out, MacPlExt const& p) noexcept
{
  // Figure B-1, B1.7: direction 0, frequency table 1, rate table 2, carrier
  // modulation 3-4, data modulation 5-6, mode select 7-8, scrambler 9-10,
  // differential encoding 11, R-S code 12, Directive Type 13-15 '110'.
  std::uint16_t book = 0;
  book |= bookPut(p.direction ? 1U : 0U, 0U, 0x01U);
  book |= bookPut(p.freq_table ? 1U : 0U, 1U, 0x01U);
  book |= bookPut(p.rate_table ? 1U : 0U, 2U, 0x01U);
  book |= bookPut(p.carrier_mod, 3U, 0x03U);
  book |= bookPut(p.data_mod, kPlExtDataShift, 0x03U);
  book |= bookPut(p.mode_select, kPlExtModeShift, 0x03U);
  book |= bookPut(p.scrambler, kPlExtScramShift, 0x03U);
  book |= bookPut(p.diff_mark ? 1U : 0U, kPlExtDiffBit, 0x01U);
  book |= bookPut(p.rs_code ? 1U : 0U, kPlExtRsBit, 0x01U);
  book |= bookPut(kSetPlExtDirectiveType, kDirTypeMsb, kSpduTypeMask);
  return writeBook16(out, book);
}

[[nodiscard]] Result<MacPlExt> decodeSetPlExt(std::span<const std::byte> octets) noexcept
{
  const auto book = readBook16(octets);
  if (!book)
  {
    return tl::unexpected(book.error());
  }
  const std::uint16_t w = *book;
  if (bookGet(w, kDirTypeMsb, kSpduTypeMask) != kSetPlExtDirectiveType)
  {
    return tl::unexpected(Error::truncated);
  }
  MacPlExt p{};
  p.direction = bookGet(w, 0U, 0x01U) != 0;
  p.freq_table = bookGet(w, 1U, 0x01U) != 0;
  p.rate_table = bookGet(w, 2U, 0x01U) != 0;
  p.carrier_mod = static_cast<std::uint8_t>(bookGet(w, 3U, 0x03U));
  p.data_mod = static_cast<std::uint8_t>(bookGet(w, kPlExtDataShift, 0x03U));
  p.mode_select = static_cast<std::uint8_t>(bookGet(w, kPlExtModeShift, 0x03U));
  p.scrambler = static_cast<std::uint8_t>(bookGet(w, kPlExtScramShift, 0x03U));
  p.diff_mark = bookGet(w, kPlExtDiffBit, 0x01U) != 0;
  p.rs_code = bookGet(w, kPlExtRsBit, 0x01U) != 0;
  return p;
}

}  // namespace starcom::ccsds
