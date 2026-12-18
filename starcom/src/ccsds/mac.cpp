// Proximity-1 session control and its directive SPDUs.
// No state.
// The caller owns MacSession.
// Book: CCSDS 211.0-B-6 section 4.2 (MAC sublayer) and section 6 (state tables).

#include "starcom/ccsds/mac.h"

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
  m.tx_time_sample_left = 0U;
  m.rx_time_sample_left = 0U;
  m.pending_time_sample_tx = 0U;
  m.time_dist_pending = false;
  m.receiving_pcid_valid = false;
  m.receiving_pcid_buffer = Pcid{0};
  if (!m.receiving_scid_from_directive)
  {
    m.receiving_scid_buffer = Scid{0};
  }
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
    const Tick wait = (m.y == 3U && m.mib.comm_change_waiting_period != 0U)
        ? m.mib.comm_change_waiting_period
        : m.mib.receive_duration;
    loadWait(m, wait);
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
      const Tick wait = (m.mib.comm_change_waiting_period != 0U)
          ? m.mib.comm_change_waiting_period
          : m.mib.receive_duration;
      loadWait(m, wait);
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
  clearMacQueue(m);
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
  if (m.mib.maximum_frame_length == 0U || m.mib.maximum_frame_length > kTransferFrameMax)
  {
    m.mib.maximum_frame_length = static_cast<std::uint16_t>(kTransferFrameMax);
  }
  else if (m.mib.maximum_frame_length < kTransferFrameMin)
  {
    m.mib.maximum_frame_length = static_cast<std::uint16_t>(kTransferFrameMin);
  }
  m.duplex = duplex;
  m.copp = copp;
  m.sys = (copp != nullptr) ? &copp->sys : sys;
  m.remote_scid_buffer = (m.mib.remote_scid != Scid{0})
      ? m.mib.remote_scid
      : ((copp != nullptr) ? copp->remote_scid : Scid{0});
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
    m.session_octets_received = 0U;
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
    m.session_octets_received = 0U;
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
  if (m.state == MacState::s40 && m.resync_running && m.setvr_queued)
  {
    removeSetVr(m);
    return;
  }
  if (m.state == MacState::s40 && m.mac_frame_pending)
  {
    clearMacQueue(m);
    return;
  }
  if (m.mac_queue_len == 0 && (m.state == MacState::s50 || m.state == MacState::s40))
  {
    m.pending_time_sample_tx = 0U;
    m.time_dist_pending = false;
    return;
  }
  if (m.state == MacState::s48 && m.y == 2)
  {  // E15
    clearMacQueue(m);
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
    queueCommChangeSpdus(m);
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
      queueControl(m, false, true);
    }
    else if (m.x == 4)
    {  // E24
      m.x = kMacXNoMoreData;
      queueControl(m, false, true);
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

// CCSDS 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): effective Maximum_Frame_Length.
std::size_t macMaxFrameLength(MacSession const& m) noexcept
{
  const std::size_t raw = m.mib.maximum_frame_length;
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

// CCSDS 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): update dynamic Maximum_Frame_Length.
Result<std::size_t> macSetMaxFrameLength(MacSession& m, std::uint16_t max_frame_len) noexcept
{
  if (max_frame_len != 0U &&
      (max_frame_len < kTransferFrameMin || max_frame_len > kTransferFrameMax))
  {
    return tl::unexpected(Error::v3_length_oob);
  }
  const std::uint16_t norm =
      (max_frame_len == 0U) ? static_cast<std::uint16_t>(kTransferFrameMax) : max_frame_len;
  m.mib.maximum_frame_length = norm;
  if (m.copp == nullptr)
  {
    return std::size_t{0U};
  }
  const auto res = coppSetMaxFrameLength(*m.copp, max_frame_len);
  if (res)
  {
    m.sdu_pending = m.copp->exp_full || m.copp->seq_n != 0U ||
                    seqLt(m.copp->fop.nn_r, m.copp->fop.v_s);
  }
  return res;
}

void macLoadPendingCommValue(MacSession& m, MacCommValue const& cv) noexcept
{
  m.pending_cv = cv;
  m.pending_cv_valid = true;
}

namespace
{

void pushTimeRing(MacTimeRing& ring, MacTimeTag const& tag) noexcept
{
  if (ring.count == kMacTimeBufferCap)
  {
    ++ring.overflow_n;
    ring.entries[ring.head] = tag;
    ring.head = static_cast<std::uint8_t>((ring.head + 1U) % kMacTimeBufferCap);
    return;
  }
  const std::size_t idx =
      (static_cast<std::size_t>(ring.head) + ring.count) % kMacTimeBufferCap;
  ring.entries[idx] = tag;
  ++ring.count;
}

bool pollTimeRing(MacTimeRing& ring, MacTimeTag& out) noexcept
{
  if (ring.count == 0U)
  {
    return false;
  }
  out = ring.entries[ring.head];
  ring.head = static_cast<std::uint8_t>((ring.head + 1U) % kMacTimeBufferCap);
  --ring.count;
  return true;
}

[[nodiscard]] Result<std::size_t> copyActiveTimeSpdus(MacSession const& m,
                                                        std::span<std::byte> out) noexcept
{
  const bool in_tx_state = (m.state == MacState::s50 || m.state == MacState::s40);
  if (m.mode != MacMode::active || !in_tx_state)
  {
    return std::size_t{0U};
  }
  std::size_t written = 0U;
  if (m.pending_time_sample_tx > 0U)
  {
    std::array<std::byte, kSpduObjectOctets> ctl_raw{};
    MacControlParams ctl{};
    ctl.time_sample = static_cast<std::uint8_t>(m.pending_time_sample_tx & kCtrlTimeMask);
    const auto cn = encodeSetControl(ctl_raw, ctl);
    if (!cn)
    {
      return cn;
    }
    const auto sn = encodeType1Spdus(out, std::span<const std::byte>(ctl_raw.data(), *cn));
    if (!sn)
    {
      return sn;
    }
    written += *sn;
  }
  if (m.time_dist_pending)
  {
    const auto tn = encodeType2TimeDistSpdu(out.subspan(written), m.pending_time_dist);
    if (!tn)
    {
      return tn;
    }
    written += *tn;
  }
  return written;
}

}  // namespace

bool macRequestTimeSample(MacSession& m, std::uint8_t sample_count) noexcept
{
  if (m.mode != MacMode::active || sample_count == 0U || sample_count > kCtrlTimeMask)
  {
    return false;
  }
  m.pending_time_sample_tx = sample_count;
  m.tx_time_sample_left = sample_count;
  m.rx_time_sample_left = sample_count;
  return true;
}

void macOnTimeSampleDirective(MacSession& m, std::uint8_t sample_count) noexcept
{
  const std::uint8_t clamped = static_cast<std::uint8_t>(sample_count & kCtrlTimeMask);
  if (m.mode != MacMode::active || clamped == 0U)
  {
    return;
  }
  m.rx_time_sample_left = clamped;
  m.tx_time_sample_left = clamped;
}

void macSetContinuousTimeTag(MacSession& m, bool enable) noexcept
{
  m.continuous_time_tag = enable;
}

bool macTimeTaggingActive(MacSession const& m, bool egress) noexcept
{
  if (m.mode != MacMode::active)
  {
    return false;
  }
  if (m.continuous_time_tag)
  {
    return true;
  }
  return egress ? (m.tx_time_sample_left > 0U) : (m.rx_time_sample_left > 0U);
}

bool macRecordEgressTimeTag(MacSession& m, std::uint64_t time_tag,
                            std::uint8_t fsn, bool qos_expedited) noexcept
{
  if (!macTimeTaggingActive(m, true))
  {
    return false;
  }
  pushTimeRing(m.sent_time_buf, MacTimeTag{time_tag, fsn, qos_expedited, true});
  if (m.tx_time_sample_left > 0U)
  {
    --m.tx_time_sample_left;
  }
  return true;
}

bool macRecordIngressTimeTag(MacSession& m, std::uint64_t time_tag,
                             std::uint8_t fsn, bool qos_expedited) noexcept
{
  if (!macTimeTaggingActive(m, false))
  {
    return false;
  }
  pushTimeRing(m.recv_time_buf, MacTimeTag{time_tag, fsn, qos_expedited, false});
  if (m.rx_time_sample_left > 0U)
  {
    --m.rx_time_sample_left;
  }
  return true;
}

bool macPollSentTimeTag(MacSession& m, MacTimeTag& out) noexcept
{
  return pollTimeRing(m.sent_time_buf, out);
}

bool macPollReceiveTimeTag(MacSession& m, MacTimeTag& out) noexcept
{
  return pollTimeRing(m.recv_time_buf, out);
}

bool macQueueTimeDistribution(MacSession& m, TimeDistSpdu const& td) noexcept
{
  if (m.mode != MacMode::active)
  {
    return false;
  }
  m.pending_time_dist = td;
  m.time_dist_pending = true;
  return true;
}

bool macOnTimeDistributionReceived(MacSession& m, TimeDistSpdu const& td) noexcept
{
  if (m.mode != MacMode::active)
  {
    return false;
  }
  m.last_rx_time_dist = td;
  m.has_rx_time_dist = true;
  notify(m, MacNotify::time_distribution_rx);
  return true;
}

bool macLastRxTimeDistribution(MacSession const& m, TimeDistSpdu& out) noexcept
{
  if (!m.has_rx_time_dist)
  {
    return false;
  }
  out = m.last_rx_time_dist;
  return true;
}

void macSetReceivingScidBuffer(MacSession& m, Scid scid) noexcept
{
  m.receiving_scid_buffer = scid;
  m.receiving_scid_from_directive = (scid != Scid{0});
}

void macSetTestSource(MacSession& m, bool enable) noexcept
{
  m.mib.test_source = enable;
}

void macSetRemotePcid(MacSession& m, Pcid pcid) noexcept
{
  m.mib.remote_pcid = pcid;
}

FrameValidationStatus macValidateRxFrame(MacSession& m, V3Fields const& fields,
                                           std::size_t frame_octets) noexcept
{
  if (fields.destination)
  {
    const Scid expected_local = (m.mib.local_scid != Scid{0})
        ? m.mib.local_scid
        : ((m.copp != nullptr) ? m.copp->local_scid : Scid{0});
    if (expected_local != Scid{0} && fields.scid != expected_local)
    {
      return FrameValidationStatus::invalid_dest_scid;
    }
  }
  else if (m.mib.test_source)
  {
    if (m.receiving_scid_buffer == Scid{0})
    {
      m.receiving_scid_buffer = fields.scid;
      m.receiving_scid_from_directive = false;
    }
    else if (fields.scid != m.receiving_scid_buffer)
    {
      ++m.invalid_frame_source_n;
      notify(m, MacNotify::invalid_frame_source);
      return FrameValidationStatus::invalid_source_scid;
    }
  }
  if (!m.receiving_pcid_valid)
  {
    m.receiving_pcid_buffer = fields.pcid;
    m.receiving_pcid_valid = true;
  }
  m.session_octets_received += static_cast<std::uint32_t>(frame_octets);
  return FrameValidationStatus::valid;
}

// The queue holds bare 16-bit directives. On the air they go behind a Type 1
// SPDU header (3.2.4.2.2), so a receiver can tell them from a PLCW by the
// Format ID (3.2.4.3.1, 3.2.4.4.1).
[[nodiscard]] Result<std::size_t> macCopySpdu(MacSession const& m, std::span<std::byte> out) noexcept
{
  if (m.mac_queue_len > 0U)
  {
    return encodeType1Spdus(out, std::span<const std::byte>(m.mac_queue.data(), m.mac_queue_len));
  }
  return copyActiveTimeSpdus(m, out);
}

}  // namespace starcom::ccsds
