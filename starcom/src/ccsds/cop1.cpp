// COP-1 endpoint wrapper wiring FOP-1 and FARM-1 over USLP/PLTU.
// The caller owns Cop1Endpoint.
// Book: CCSDS 232.1-B-2 sections 5 (FOP-1) and 6 (FARM-1); 732.1-B-3 Table 4-1.

#include "starcom/ccsds/cop1.h"

#include "starcom/ccsds/pltu.h"

#include <algorithm>
#include <cstring>
#include <type_traits>

namespace starcom::ccsds
{
namespace
{

// This file owns g_cop1TfScratch.
// cop1BytesToSend is the only caller.
// The buffer stays off the stack. Pico Core 0 stack is 4 KiB.
std::array<std::byte, kTransferFrameMax> g_cop1TfScratch{};

// Pass the frame CLCW to FOP-1 when the OCF field is present.
void cop1TakeClcw(Cop1Endpoint& e, UslpView const& u) noexcept
{
  if (!u.ocf.empty())
  {
    const auto clcw = decodeClcw(u.ocf);
    fop1OnClcw(e.fop, clcw.has_value() ? *clcw : Clcw32{}, clcw.has_value());
  }
}

// Apply one BC directive. The caller returns after this call.
void cop1ApplyBc(Cop1Endpoint& e, UslpView const& u) noexcept
{
  if (u.tfdz.size() == 1 && u.tfdz[0] == kCop1Unlock)
  {
    farm1OnUnlock(e.farm);
  }
  else if (u.tfdz.size() == 3 && u.tfdz[0] == kCop1SetVr0 &&
             u.tfdz[1] == kCop1SetVr1)
  {
    farm1OnSetVr(e.farm, std::to_integer<std::uint8_t>(u.tfdz[2]));
  }
  else
  {
    farm1OnInvalid(e.farm);
  }
}

// Store an accepted frame in the receive queue.
void cop1QueueAccepted(Cop1Endpoint& e, UslpView const& u) noexcept
{
  e.farm_accepted_latched = true;
  if (e.rx_n >= kCop1SeqSlots || u.tfdz.size() > kCop1Hold)
  {
    return;
  }
  std::copy(u.tfdz.begin(), u.tfdz.end(), e.rx_q[e.rx_n].begin());
  e.rx_len[e.rx_n] = u.tfdz.size();
  ++e.rx_n;
}

void cop1FillHdr(Cop1Endpoint const& e, UslpFields& hdr) noexcept
{
  hdr.scid = e.remote_scid;
  hdr.destination = true;
  hdr.vcid = e.vcid;
  hdr.map_id = e.map_id;
  hdr.ocf_present = true;
  hdr.vcf_count_len = 1;
  hdr.tfdz_construction = kUslpConstructionNoSeg;
  hdr.upid = kUslpUpidSpacePacket;
}

void cop1TakeAd(Cop1Endpoint& e, UslpFields& hdr,
                std::span<const std::byte>& tfdz) noexcept
{
  const auto ns = e.fop.last_send_ns;
  tfdz = std::span<const std::byte>(e.ad_q[0].data(), e.ad_len[0]);
  if (e.fop.sent_n > 0)
  {
    const auto slot = static_cast<std::uint8_t>(e.fop.sent_n - 1U);
    std::copy(e.ad_q[0].begin(),
              e.ad_q[0].begin() + static_cast<std::ptrdiff_t>(e.ad_len[0]),
              e.fop.sent_payload[slot].begin());
    e.fop.sent_payload_len[slot] = e.ad_len[0];
  }
  for (std::uint8_t i = 0; i + 1U < e.ad_n; ++i)
  {
    e.ad_q[i] = e.ad_q[i + 1U];
    e.ad_len[i] = e.ad_len[i + 1U];
  }
  --e.ad_n;
  hdr.vcf_count = ns;
}

void cop1SelectUnlock(UslpFields& hdr, std::span<const std::byte>& tfdz,
                      std::array<std::byte, 3>& bc) noexcept
{
  hdr.expedited = true;
  hdr.protocol_control = true;
  hdr.upid = kUslpUpidCop1Control;
  bc[0] = kCop1Unlock;
  tfdz = std::span<const std::byte>(bc.data(), 1);
}

void cop1SelectSetVr(Cop1Endpoint const& e, UslpFields& hdr,
                     std::span<const std::byte>& tfdz,
                     std::array<std::byte, 3>& bc) noexcept
{
  hdr.expedited = true;
  hdr.protocol_control = true;
  hdr.upid = kUslpUpidCop1Control;
  bc[0] = kCop1SetVr0;
  bc[1] = kCop1SetVr1;
  bc[2] = std::byte{e.fop.set_vr_value};
  tfdz = std::span<const std::byte>(bc.data(), 3);
}

void cop1SelectBd(Cop1Endpoint& e, UslpFields& hdr,
                  std::span<const std::byte>& tfdz) noexcept
{
  hdr.expedited = true;
  tfdz = std::span<const std::byte>(e.bd_q.data(), e.bd_len);
  e.bd_full = false;
  e.bd_len = 0;
}

void cop1SelectResendAd(Cop1Endpoint const& e, UslpFields& hdr,
                        std::span<const std::byte>& tfdz) noexcept
{
  const auto ns = e.fop.last_send_ns;
  tfdz = {};
  bool found = false;
  std::uint8_t i = 0;
  while (i < e.fop.sent_n && !found)
  {
    if (e.fop.sent[i] == ns)
    {
      tfdz = std::span<const std::byte>(e.fop.sent_payload[i].data(),
                                        e.fop.sent_payload_len[i]);
      found = true;
    }
    if (!found)
    {
      ++i;
    }
  }
  hdr.vcf_count = ns;
}

void cop1SelectTfdz(Cop1Endpoint& e, Fop1Send kind, UslpFields& hdr,
                    std::span<const std::byte>& tfdz,
                    std::array<std::byte, 3>& bc) noexcept
{
  if (kind == Fop1Send::bc_unlock)
  {
    cop1SelectUnlock(hdr, tfdz, bc);
    return;
  }
  if (kind == Fop1Send::bc_set_vr)
  {
    cop1SelectSetVr(e, hdr, tfdz, bc);
    return;
  }
  if (kind == Fop1Send::bd)
  {
    cop1SelectBd(e, hdr, tfdz);
    return;
  }
  if (kind == Fop1Send::ad && e.ad_n > 0)
  {
    cop1TakeAd(e, hdr, tfdz);
    return;
  }
  if (kind == Fop1Send::resend_ad)
  {
    cop1SelectResendAd(e, hdr, tfdz);
    return;
  }
  hdr.expedited = true;  // CLCW-only: BD empty TFDZ
}

}  // namespace

void cop1Init(Cop1Endpoint& e, Cop1Mib const& mib, UslpScid local, UslpScid remote,
              Vcid vcid, MapId map) noexcept
{
  static_assert(std::is_trivially_copyable_v<Cop1Endpoint>);
  // Same as coppInit: Fop1 sent copies are kFop1SentCap x kCop1Hold. Do not
  // `e = Cop1Endpoint{}` on a 4 KiB MCU stack.
  std::memset(static_cast<void*>(&e), 0, sizeof(e));
  e.local_scid = local;
  e.remote_scid = remote;
  e.vcid = vcid;
  e.map_id = map;
  farm1Init(e.farm, mib.farm);
  fop1Init(e.fop, mib);
}

bool cop1InitiateAd(Cop1Endpoint& e) noexcept
{
  return fop1InitiateAd(e.fop);
}

bool cop1InitiateAdWithClcwCheck(Cop1Endpoint& e) noexcept
{
  return fop1InitiateAdWithClcwCheck(e.fop);
}

bool cop1InitiateAdUnlock(Cop1Endpoint& e) noexcept
{
  return fop1InitiateAdUnlock(e.fop);
}

bool cop1InitiateAdSetVr(Cop1Endpoint& e, std::uint8_t v_star) noexcept
{
  return fop1InitiateAdSetVr(e.fop, v_star);
}

void cop1TerminateAd(Cop1Endpoint& e) noexcept
{
  fop1TerminateAd(e.fop);
}

bool cop1ResumeAd(Cop1Endpoint& e) noexcept
{
  return fop1ResumeAd(e.fop);
}

bool cop1SetVs(Cop1Endpoint& e, std::uint8_t v_star) noexcept
{
  return fop1SetVs(e.fop, v_star);
}

void cop1SetK(Cop1Endpoint& e, std::uint8_t k) noexcept
{
  fop1SetK(e.fop, k);
}

void cop1SetT1Initial(Cop1Endpoint& e, Tick t1) noexcept
{
  fop1SetT1Initial(e.fop, t1);
}

void cop1SetTransmissionLimit(Cop1Endpoint& e, std::uint8_t n) noexcept
{
  fop1SetTransmissionLimit(e.fop, n);
}

void cop1SetTimeoutType(Cop1Endpoint& e, std::uint8_t tt) noexcept
{
  fop1SetTimeoutType(e.fop, tt);
}

void cop1AdAccept(Cop1Endpoint& e) noexcept
{
  fop1AdAccept(e.fop);
}

void cop1AdReject(Cop1Endpoint& e) noexcept
{
  fop1AdReject(e.fop);
}

void cop1BcAccept(Cop1Endpoint& e) noexcept
{
  fop1BcAccept(e.fop);
}

void cop1BcReject(Cop1Endpoint& e) noexcept
{
  fop1BcReject(e.fop);
}

void cop1BdAccept(Cop1Endpoint& e) noexcept
{
  fop1BdAccept(e.fop);
}

void cop1BdReject(Cop1Endpoint& e) noexcept
{
  fop1BdReject(e.fop);
}

void cop1Tick(Cop1Endpoint& e, Tick now) noexcept
{
  fop1Tick(e.fop, now);
}

Cop1Event cop1PollEvent(Cop1Endpoint& e) noexcept
{
  if (e.fop.alert_latched)
  {
    e.fop.alert_latched = false;
    return Cop1Event::fop_alert;
  }
  if (e.fop.suspend_latched)
  {
    e.fop.suspend_latched = false;
    return Cop1Event::suspend;
  }
  if (e.fop.t1_expired_latched)
  {
    e.fop.t1_expired_latched = false;
    return Cop1Event::t1_expired;
  }
  if (e.farm_accepted_latched)
  {
    e.farm_accepted_latched = false;
    return Cop1Event::farm_accepted;
  }
  return Cop1Event::none;
}

[[nodiscard]] Result<std::size_t> cop1SubmitSdu(Cop1Endpoint& e,
                                                std::span<const std::byte> packet,
                                                bool expedited) noexcept
{
  if (packet.empty() || packet.size() > kCop1Hold)
  {
    return tl::unexpected(Error::truncated);
  }
  if (expedited)
  {
    if (e.bd_full)
    {
      return tl::unexpected(Error::buffer_too_small);
    }
    std::copy(packet.begin(), packet.end(), e.bd_q.begin());
    e.bd_len = packet.size();
    e.bd_full = true;
    return packet.size();
  }
  if (e.ad_n >= kCop1SeqSlots)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  std::copy(packet.begin(), packet.end(), e.ad_q[e.ad_n].begin());
  e.ad_len[e.ad_n] = packet.size();
  ++e.ad_n;
  return packet.size();
}

[[nodiscard]] Result<std::size_t> cop1TakeSdu(Cop1Endpoint& e,
                                              std::span<std::byte> out) noexcept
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
  std::copy(e.rx_q[0].begin(), e.rx_q[0].begin() + static_cast<std::ptrdiff_t>(n),
            out.begin());
  for (std::uint8_t i = 0; i + 1U < e.rx_n; ++i)
  {
    e.rx_q[i] = e.rx_q[i + 1U];
    e.rx_len[i] = e.rx_len[i + 1U];
  }
  --e.rx_n;
  return n;
}

void cop1ReceiveBytes(Cop1Endpoint& e, std::span<const std::byte> octets) noexcept
{
  const auto pltu = decodePltu(octets);
  if (!pltu)
  {
    farm1OnInvalid(e.farm);
    return;
  }
  const auto u = decodeUslp(pltu->frame);
  if (!u)
  {
    farm1OnInvalid(e.farm);
    return;
  }
  cop1TakeClcw(e, *u);
  const bool bd = u->fields.expedited && !u->fields.protocol_control;
  const bool bc = u->fields.expedited && u->fields.protocol_control;
  const bool ad = !u->fields.expedited && !u->fields.protocol_control;
  Farm1Disposition d = Farm1Disposition::discarded;
  if (bc)
  {
    cop1ApplyBc(e, *u);
    return;
  }
  if (bd)
  {
    d = farm1OnBd(e.farm);
  }
  else if (ad)
  {
    const std::uint8_t ns = static_cast<std::uint8_t>(u->fields.vcf_count & 0xFFU);
    d = farm1OnAd(e.farm, ns, e.rx_n < kCop1SeqSlots);
  }
  else
  {
    /* bypass 0 / control 1 is reserved (732.1-B-3 Table 4-1): discard */
  }
  if (d != Farm1Disposition::accepted)
  {
    return;
  }
  cop1QueueAccepted(e, *u);
}

[[nodiscard]] Result<std::size_t> cop1BytesToSend(Cop1Endpoint& e,
                                                  std::span<std::byte> out) noexcept
{
  const Fop1Send kind = fop1NeedFrame(e.fop, e.bd_full, e.ad_n != 0);
  if (kind == Fop1Send::none && !e.farm.need_clcw)
  {
    return std::size_t{0};
  }
  UslpFields hdr{};
  cop1FillHdr(e, hdr);
  std::array<std::byte, 3> bc{};
  std::span<const std::byte> tfdz{};
  cop1SelectTfdz(e, kind, hdr, tfdz, bc);
  std::array<std::byte, kClcwSize> ocf{};
  const auto on =
      encodeClcw(ocf, farm1Report(e.farm, static_cast<std::uint8_t>(e.vcid)));
  if (!on)
  {
    return on;
  }
  e.farm.need_clcw = false;
  const auto vn = encodeUslp(g_cop1TfScratch, hdr, tfdz, ocf);
  if (!vn)
  {
    return vn;
  }
  return encodePltu(out, std::span<const std::byte>(g_cop1TfScratch.data(), *vn));
}

}  // namespace starcom::ccsds
