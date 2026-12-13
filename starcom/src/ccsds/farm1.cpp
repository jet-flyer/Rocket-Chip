// FARM-1 receiver state machine for one virtual channel.
// No state.
// The caller owns Farm1.
// Book: CCSDS 232.1-B-2 section 6 (FARM-1).

#include "starcom/ccsds/farm1.h"

namespace starcom::ccsds
{
namespace
{

std::uint8_t farmPw(Farm1 const& f) noexcept
{
  return static_cast<std::uint8_t>(f.mib.w / 2U);
}

std::uint8_t farmNw(Farm1 const& f) noexcept
{
  return farmPw(f);
}

void farmEnterOpen(Farm1& f) noexcept
{
  f.state = Farm1State::s1_open;
  f.lockout_flag = false;
  f.wait_flag = false;
}

}  // namespace

// 232.1-B-2 section 6.1.8: clamp window W to even [2, 254] and enter S1 Open.
void farm1Init(Farm1& f, Farm1Mib const& mib) noexcept
{
  f = Farm1{};
  f.mib = mib;
  if (f.mib.w < 2U)
  {
    f.mib.w = 2;
  }
  if (f.mib.w > kFarm1WindowMax)
  {
    f.mib.w = static_cast<std::uint8_t>(kFarm1WindowMax);
  }
  if ((f.mib.w % 2U) != 0)
  {
    --f.mib.w;
  }
  farmEnterOpen(f);
}

// 232.1-B-2 Table 6-1 events E1-E5: AD transfer frame arrival.
Farm1Disposition farm1OnAd(Farm1& f, std::uint8_t n_s, bool buffer_ok) noexcept
{
  if (n_s == f.v_r)
  {
    if (f.state == Farm1State::s1_open && buffer_ok)
    {
      f.v_r = static_cast<std::uint8_t>(f.v_r + 1U);
      f.retransmit_flag = false;
      f.need_clcw = true;
      return Farm1Disposition::accepted;  // E1
    }
    if (f.state == Farm1State::s1_open && !buffer_ok)
    {
      f.retransmit_flag = true;
      f.wait_flag = true;
      f.state = Farm1State::s2_wait;
      f.need_clcw = true;
      return Farm1Disposition::discarded;  // E2
    }
    return Farm1Disposition::discarded;  // S2/S3
  }
  if (f.state == Farm1State::s3_lockout)
  {
    return Farm1Disposition::discarded;
  }
  const std::uint8_t pw = farmPw(f);
  const std::uint8_t nw = farmNw(f);
  const std::uint8_t dpos = cop1SeqDelta(n_s, f.v_r);
  if (dpos >= 1U && pw > 1U && dpos <= static_cast<std::uint8_t>(pw - 1U))
  {
    f.retransmit_flag = true;
    f.need_clcw = true;
    return Farm1Disposition::discarded;  // E3
  }
  const std::uint8_t dneg = cop1SeqDelta(f.v_r, n_s);
  if (dneg >= 1U && dneg <= nw)
  {
    return Farm1Disposition::discarded;  // E4
  }
  f.lockout_flag = true;
  f.state = Farm1State::s3_lockout;
  f.need_clcw = true;
  return Farm1Disposition::discarded;  // E5
}

// 232.1-B-2 Table 6-1 event E6: BD frame accepted in all states.
Farm1Disposition farm1OnBd(Farm1& f) noexcept
{
  f.farm_b_counter = static_cast<std::uint8_t>((f.farm_b_counter + 1U) & 0x03U);
  f.need_clcw = true;
  return Farm1Disposition::accepted;  // E6 all states
}

// 232.1-B-2 Table 6-1 event E7: BC Unlock directive.
void farm1OnUnlock(Farm1& f) noexcept
{
  f.farm_b_counter = static_cast<std::uint8_t>((f.farm_b_counter + 1U) & 0x03U);
  f.retransmit_flag = false;
  f.wait_flag = false;
  f.lockout_flag = false;
  farmEnterOpen(f);
  f.need_clcw = true;
}

// 232.1-B-2 Table 6-1 event E8: BC Set V(R) directive.
void farm1OnSetVr(Farm1& f, std::uint8_t v_star) noexcept
{
  f.farm_b_counter = static_cast<std::uint8_t>((f.farm_b_counter + 1U) & 0x03U);
  if (f.state == Farm1State::s3_lockout)
  {
    f.need_clcw = true;
    return;  // E8 S3: count only
  }
  f.retransmit_flag = false;
  f.wait_flag = false;
  f.v_r = v_star;
  farmEnterOpen(f);
  f.need_clcw = true;
}

// 232.1-B-2 Table 6-1 event E9: invalid frame (ignored).
void farm1OnInvalid(Farm1& f) noexcept
{
  (void)f;
}

// 232.1-B-2 Table 6-1 event E10: receive buffer released.
void farm1BufferRelease(Farm1& f) noexcept
{
  if (f.state == Farm1State::s2_wait)
  {
    f.wait_flag = false;
    farmEnterOpen(f);
    f.need_clcw = true;
  }
}

// 232.1-B-2 Table 6-1 event E11: format CLCW report for this virtual channel.
Clcw32 farm1Report(Farm1 const& f, std::uint8_t vcid) noexcept
{
  Clcw32 w{};
  w.cop_in_effect = 0b01;
  w.vcid = static_cast<std::uint8_t>(vcid & kClcwVcidMask);
  w.lockout = f.lockout_flag;
  w.wait = f.wait_flag;
  w.retransmit = f.retransmit_flag;
  w.farm_b_counter = static_cast<std::uint8_t>(f.farm_b_counter & 0x03U);
  w.report_value = f.v_r;
  return w;
}

}  // namespace starcom::ccsds
