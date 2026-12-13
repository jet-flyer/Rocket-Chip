// FOP-1 sender state machine for one virtual channel.
// No state.
// The caller owns Fop1.
// Book: CCSDS 232.1-B-2 section 5 (FOP-1).

#include "starcom/ccsds/fop1.h"

#include <cstring>

namespace starcom::ccsds
{
namespace
{

void sentPopFront(Fop1& f, std::uint8_t n) noexcept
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
    f.to_retransmit[i] = f.to_retransmit[src];
    f.sent_payload[i] = f.sent_payload[src];
    f.sent_payload_len[i] = f.sent_payload_len[src];
  }
  f.sent_n = rest;
}

void startT1(Fop1& f) noexcept
{
  if (f.mib.t1_initial == 0)
  {
    return;
  }
  if (!f.t1_running)
  {
    f.t1_running = true;
    f.t1_deadline = 0;
  }
}

void cancelT1(Fop1& f) noexcept
{
  f.t1_running = false;
  f.t1_deadline = 0;
}

void fopInitialize(Fop1& f) noexcept
{
  f.sent_n = 0;
  f.v_s = 0;
  f.nn_r = 0;
  f.transmission_count = 1;
  f.pending_bc = Fop1Bc::none;
  f.set_vr_value = 0;
  f.bc_to_send = false;
  f.ss = 0;
  cancelT1(f);
}

void fopAlert(Fop1& f) noexcept
{
  fopInitialize(f);
  f.alert_latched = true;
  f.state = Fop1State::s6_initial;
}

void fopSuspend(Fop1& f, std::uint8_t ss) noexcept
{
  f.ss = ss;
  f.suspend_latched = true;
  cancelT1(f);
  f.state = Fop1State::s6_initial;
}

void initiateAdRetrans(Fop1& f) noexcept
{
  for (std::uint8_t i = 0; i < f.sent_n; ++i)
  {
    f.to_retransmit[i] = true;
  }
  ++f.transmission_count;
  startT1(f);
  if (f.state != Fop1State::s1_active && f.state != Fop1State::s2_retransmit)
  {
    f.state = Fop1State::s2_retransmit;
  }
}

bool nrInRange(Fop1 const& f, std::uint8_t nr) noexcept
{
  if (nr == f.v_s)
  {
    return true;
  }
  if (nr == f.nn_r)
  {
    return true;
  }
  return cop1SeqLt(f.nn_r, nr) && (cop1SeqLt(nr, f.v_s) || nr == f.v_s);
}

void fop1OnClcwInit(Fop1& f, Clcw32 const& w) noexcept
{
  const std::uint8_t nr = w.report_value;
  if (w.lockout)
  {
    if (f.state == Fop1State::s4_init_no_bc)
    {
      fopAlert(f);  // E14 S4
    }
    return;  // E14 S5 Ignore
  }
  if (w.wait)
  {
    fopAlert(f);  // E3
    return;
  }
  if (w.retransmit)
  {
    if (f.state == Fop1State::s4_init_no_bc)
    {
      fopAlert(f);  // E4 S4
    }
    return;  // E4 S5 Ignore
  }
  if (nr == f.v_s)
  {
    cancelT1(f);
    f.pending_bc = Fop1Bc::none;
    f.state = Fop1State::s1_active;  // E1 S4/S5
  }
}

void fop1OnClcwEqVs(Fop1& f, Clcw32 const& w, std::uint8_t nr) noexcept
{
  if (w.retransmit)
  {
    fopAlert(f);  // E4
    return;
  }
  if (w.wait)
  {
    fopAlert(f);  // E3
    return;
  }
  if (nr != f.nn_r)
  {
    sentPopFront(f, cop1SeqDelta(nr, f.nn_r));
    f.nn_r = nr;
    f.transmission_count = 1;
    cancelT1(f);
  }
}

void fop1OnClcwLtVs(Fop1& f, Clcw32 const& w, std::uint8_t nr) noexcept
{
  if (w.retransmit)
  {
    if (f.mib.transmission_limit <= 1U)
    {
      fopAlert(f);  // E101/E102
      return;
    }
    if (nr != f.nn_r)
    {
      sentPopFront(f, cop1SeqDelta(nr, f.nn_r));
      f.nn_r = nr;
    }
    if (w.wait)
    {
      f.state = Fop1State::s3_retransmit_wait;
      return;
    }
    for (std::uint8_t i = 0; i < f.sent_n; ++i)
    {
      f.to_retransmit[i] = true;
    }
    ++f.transmission_count;
    startT1(f);
    f.state = Fop1State::s2_retransmit;  // E8
    return;
  }
  if (w.wait)
  {
    fopAlert(f);  // E7
    return;
  }
  if (nr != f.nn_r)
  {
    sentPopFront(f, cop1SeqDelta(nr, f.nn_r));
    f.nn_r = nr;
    f.transmission_count = 1;
  }
}

// Alert or retransmit when the S5 timer expires.
void fop1TickInitBc(Fop1& f, bool at_limit) noexcept
{
  if (at_limit)
  {
    fopAlert(f);  // E17/E18 S5 Alert [T1]
    return;
  }
  ++f.transmission_count;
  f.bc_to_send = true;  // E16/E104 S5 Initiate BC retransmission
  startT1(f);
}

// Suspend or alert when the S4 timer expires.
void fop1TickInitNoBc(Fop1& f, bool tt1) noexcept
{
  if (tt1)
  {
    fopSuspend(f, 4);  // E104/E18 S4
    return;
  }
  fopAlert(f);  // E16/E17 S4 Alert [T1]
}

// Suspend or alert when the transmission count is at the limit.
void fop1TickAtLimit(Fop1& f, bool tt1) noexcept
{
  if (tt1)
  {
    std::uint8_t ss = 1;
    if (f.state == Fop1State::s2_retransmit)
    {
      ss = 2;
    }
    else if (f.state == Fop1State::s3_retransmit_wait)
    {
      ss = 3;
    }
    else
    {
      /* no action: state is not S2 or S3, so the suspend substate stays 1 */
    }
    fopSuspend(f, ss);  // E18
    return;
  }
  fopAlert(f);  // E17
}

}  // namespace

// 232.1-B-2 section 5.1: zero FOP-1 in place (sent copies exceed 4 KiB stack).
void fop1Init(Fop1& f, Cop1Mib const& mib) noexcept
{
  std::memset(static_cast<void*>(&f), 0, sizeof(f));
  f.mib = mib;
  if (f.mib.k == 0U)
  {
    f.mib.k = 1;
  }
  if (f.mib.transmission_limit == 0U)
  {
    f.mib.transmission_limit = 1;
  }
  f.state = Fop1State::s6_initial;
  f.transmission_count = 1;
  f.ad_out_ready = true;
  f.bc_out_ready = true;
  f.bd_out_ready = true;
}

// 232.1-B-2 Table 5-1 event E23: Initiate AD Service (without CLCW check).
bool fop1InitiateAd(Fop1& f) noexcept
{
  if (f.state != Fop1State::s6_initial)
  {
    return false;  // E23 Reject except S6
  }
  fopInitialize(f);
  f.state = Fop1State::s1_active;
  return true;
}

// 232.1-B-2 Table 5-1 event E24: Initiate AD Service (with CLCW check).
bool fop1InitiateAdWithClcwCheck(Fop1& f) noexcept
{
  if (f.state != Fop1State::s6_initial)
  {
    return false;  // E24
  }
  fopInitialize(f);
  startT1(f);
  f.state = Fop1State::s4_init_no_bc;
  return true;
}

// 232.1-B-2 Table 5-1 events E25-E26: Initiate AD Service (with Unlock).
bool fop1InitiateAdUnlock(Fop1& f) noexcept
{
  if (f.state != Fop1State::s6_initial)
  {
    return false;  // E25
  }
  if (!f.bc_out_ready)
  {
    return false;  // E26
  }
  fopInitialize(f);
  f.pending_bc = Fop1Bc::unlock;
  f.bc_to_send = true;
  startT1(f);
  f.state = Fop1State::s5_init_bc;
  return true;
}

// 232.1-B-2 Table 5-1 events E27-E28: Initiate AD Service (with Set V(R)).
bool fop1InitiateAdSetVr(Fop1& f, std::uint8_t v_star) noexcept
{
  if (f.state != Fop1State::s6_initial)
  {
    return false;  // E27
  }
  if (!f.bc_out_ready)
  {
    return false;  // E28
  }
  fopInitialize(f);
  f.v_s = v_star;
  f.nn_r = v_star;
  f.set_vr_value = v_star;
  f.pending_bc = Fop1Bc::set_vr;
  f.bc_to_send = true;
  startT1(f);
  f.state = Fop1State::s5_init_bc;
  return true;
}

// 232.1-B-2 Table 5-1 event E29: Terminate AD Service.
void fop1TerminateAd(Fop1& f) noexcept
{
  if (f.state == Fop1State::s6_initial)
  {
    return;  // E29 S6: Confirm, remain (incl. suspended)
  }
  fopAlert(f);  // E29 S1-S5 Alert [term] -> S6
}

// 232.1-B-2 Table 5-1 events E30-E34: Resume AD Service.
bool fop1ResumeAd(Fop1& f) noexcept
{
  if (f.ss == 0U || f.state != Fop1State::s6_initial)
  {
    return false;  // E30
  }
  Fop1State dest = Fop1State::s1_active;
  if (f.ss == 2U)
  {
    dest = Fop1State::s2_retransmit;
  }
  else if (f.ss == 3U)
  {
    dest = Fop1State::s3_retransmit_wait;
  }
  else if (f.ss == 4U)
  {
    dest = Fop1State::s4_init_no_bc;
  }
  else
  {
    /* no action: Suspend_State is not 2, 3, or 4, so resume stays in S1 */
  }
  f.ss = 0;
  startT1(f);  // 5.2.17 Resume
  f.state = dest;
  return true;
}

// 232.1-B-2 Table 5-1 event E35: Set V(S).
bool fop1SetVs(Fop1& f, std::uint8_t v_star) noexcept
{
  if (f.state != Fop1State::s6_initial || f.ss != 0U)
  {
    return false;  // E35
  }
  f.v_s = v_star;
  f.nn_r = v_star;
  return true;
}

// 232.1-B-2 Table 5-1 event E36: Set FOP_Sliding_Window_Width (K).
void fop1SetK(Fop1& f, std::uint8_t k) noexcept
{
  // 232.1-B-2 5.1.12: 1 <= K <= PW and K < 256 (only K >= 1 enforced here)
  f.mib.k = (k == 0U) ? 1U : k;  // E36
}

// 232.1-B-2 Table 5-1 event E37: Set T1_Initial.
void fop1SetT1Initial(Fop1& f, Tick t1) noexcept
{
  f.mib.t1_initial = t1;
}

// 232.1-B-2 Table 5-1 event E38: Set Transmission_Limit.
void fop1SetTransmissionLimit(Fop1& f, std::uint8_t n) noexcept
{
  f.mib.transmission_limit = (n == 0U) ? 1U : n;
}

// 232.1-B-2 Table 5-1 event E39: Set Timeout_Type.
void fop1SetTimeoutType(Fop1& f, std::uint8_t tt) noexcept
{
  f.mib.timeout_type = (tt == 0U) ? 0U : 1U;
}

void fop1AdAccept(Fop1& f) noexcept
{
  f.ad_out_ready = true;
}

void fop1AdReject(Fop1& f) noexcept
{
  fopAlert(f);
}

void fop1BcAccept(Fop1& f) noexcept
{
  f.bc_out_ready = true;
}

void fop1BcReject(Fop1& f) noexcept
{
  fopAlert(f);
}

void fop1BdAccept(Fop1& f) noexcept
{
  f.bd_out_ready = true;
}

void fop1BdReject(Fop1& f) noexcept
{
  fopAlert(f);
}

// 232.1-B-2 section 5.2: choose next BD, BC, retransmit AD, or new AD frame.
Fop1Send fop1NeedFrame(Fop1& f, bool bd_available, bool ad_available) noexcept
{
  if (bd_available && f.bd_out_ready)
  {
    return Fop1Send::bd;  // E21
  }
  if (f.state == Fop1State::s5_init_bc && f.bc_to_send && f.bc_out_ready)
  {
    f.bc_to_send = false;
    if (f.pending_bc == Fop1Bc::unlock)
    {
      return Fop1Send::bc_unlock;
    }
    if (f.pending_bc == Fop1Bc::set_vr)
    {
      return Fop1Send::bc_set_vr;
    }
  }
  if (f.state == Fop1State::s2_retransmit)
  {
    for (std::uint8_t i = 0; i < f.sent_n; ++i)
    {
      if (f.to_retransmit[i])
      {
        f.to_retransmit[i] = false;
        f.last_send_ns = f.sent[i];
        startT1(f);
        return Fop1Send::resend_ad;
      }
    }
    f.state = Fop1State::s1_active;
  }
  if (f.state != Fop1State::s1_active)
  {
    return Fop1Send::none;
  }
  const std::uint8_t unacked = cop1SeqDelta(f.v_s, f.nn_r);
  if (ad_available && f.ad_out_ready && unacked < f.mib.k &&
      f.sent_n < kFop1SentCap)
  {
    f.last_send_ns = f.v_s;
    f.sent[f.sent_n] = f.v_s;
    f.to_retransmit[f.sent_n] = false;
    ++f.sent_n;
    f.v_s = static_cast<std::uint8_t>(f.v_s + 1U);
    if (f.sent_n == 1)
    {
      f.transmission_count = 1;
    }
    startT1(f);
    return Fop1Send::ad;
  }
  return Fop1Send::none;
}

// 232.1-B-2 Table 5-1 events E1-E15: valid or invalid CLCW arrival.
void fop1OnClcw(Fop1& f, Clcw32 const& w, bool format_ok) noexcept
{
  if (!format_ok || w.cop_in_effect != 0b01)
  {
    if (f.state != Fop1State::s6_initial)
    {
      fopAlert(f);  // E15
    }
    return;
  }
  if (f.state == Fop1State::s6_initial)
  {
    return;
  }
  if (f.state == Fop1State::s4_init_no_bc ||
      f.state == Fop1State::s5_init_bc)
  {
    fop1OnClcwInit(f, w);
    return;
  }
  const std::uint8_t nr = w.report_value;
  if (w.lockout || !nrInRange(f, nr))
  {
    fopAlert(f);
    return;
  }
  if (nr == f.v_s)
  {
    fop1OnClcwEqVs(f, w, nr);  // E1 or E2
    return;
  }
  fop1OnClcwLtVs(f, w, nr);
}

// 232.1-B-2 Table 5-1 events E16-E18, E104: Timer T1 expiry handling.
void fop1Tick(Fop1& f, Tick now) noexcept
{
  if (!f.t1_running || f.mib.t1_initial == 0)
  {
    return;
  }
  if (f.t1_deadline == 0)
  {
    f.t1_deadline = now + f.mib.t1_initial;
    return;
  }
  if (now < f.t1_deadline)
  {
    return;
  }
  f.t1_expired_latched = true;
  cancelT1(f);
  const bool tt1 = f.mib.timeout_type == 1U;
  const bool at_limit = f.transmission_count >= f.mib.transmission_limit;
  if (f.state == Fop1State::s5_init_bc)
  {
    fop1TickInitBc(f, at_limit);
    return;
  }
  if (f.state == Fop1State::s3_retransmit_wait)
  {
    return;  // E16/E104 S3 Ignore
  }
  if (f.state == Fop1State::s4_init_no_bc)
  {
    fop1TickInitNoBc(f, tt1);
    return;
  }
  if (at_limit)
  {
    fop1TickAtLimit(f, tt1);
    return;
  }
  initiateAdRetrans(f);  // E16/E104 S1/S2
}

}  // namespace starcom::ccsds
