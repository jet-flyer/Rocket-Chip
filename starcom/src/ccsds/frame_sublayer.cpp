// Proximity-1 Frame Sublayer: TX frame selection, MAC P-frame wrapping,
// RX PLTU/V-3/SPDU demux, and No_Frames_Pending evaluation.
// No state; caller owns MacSession and CoppEndpoint.
// Book: CCSDS 211.0-B-6 section 4.1 (Frame Sublayer) and section 6.3.2.3.

#include "starcom/ccsds/frame_sublayer.h"

#include <array>

namespace starcom::ccsds
{
namespace
{

MacFifoSource macFifoSourceDataState(MacSession const& m) noexcept
{
  // 4.1.3.3 a: a frame from the MAC queue or active §5 timing directives/SPDUs.
  const bool time_spdu_pending =
      !m.persistence && (m.state == MacState::s50 || m.state == MacState::s40) &&
      (m.pending_time_sample_tx > 0U || m.time_dist_pending);
  if (m.mac_frame_pending || time_spdu_pending)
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

}  // namespace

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

bool frameSublayerSduPending(CoppEndpoint const& copp) noexcept
{
  // Table 6-14 note 3: a U-frame is available, including FOP-P progressive
  // retransmission demand (NN(R) < V(S)).
  return copp.exp_full || copp.seq_n != 0U || seqLt(copp.fop.nn_r, copp.fop.v_s);
}

void frameSublayerSyncSduPending(MacSession& mac, CoppEndpoint const& copp) noexcept
{
  macSetSduPending(mac, frameSublayerSduPending(copp));
}

bool frameSublayerCoppBlocked(MacSession const& mac, MacPhy const& phy,
                              MacFifoSource src) noexcept
{
  if (mac.mode == MacMode::connecting_l || mac.mode == MacMode::connecting_t)
  {
    return true;
  }
  if (mac.mode == MacMode::active && !phy.transmit)
  {
    return true;
  }
  // Table 6-10 E38 stops user data. An owed PLCW or queued SPDU still leaves.
  if (src == MacFifoSource::plcw || src == MacFifoSource::spdu)
  {
    return false;
  }
  const bool active = mac.mode == MacMode::active;
  return active && (mac.persistence ||
                    src == MacFifoSource::none ||
                    src == MacFifoSource::idle ||
                    src == MacFifoSource::carrier_only);
}

bool frameSublayerCheckNoFramesPending(MacSession& mac, CoppEndpoint const& copp,
                                       Tick now, bool tx_busy) noexcept
{
  if (tx_busy || !mac.fifo_empty)
  {
    return false;
  }
  if (mac.mode != MacMode::active || !mac.transmit_on || !mac.modulation)
  {
    return false;
  }
  frameSublayerSyncSduPending(mac, copp);
  const bool data_finished =
      mac.persistence || mac.state == MacState::s56 ||
      mac.state == MacState::s54 ||
      (mac.state == MacState::s50 && (mac.x == 1U || mac.x == 4U));
  if (!data_finished || macHasSelectableFrame(mac))
  {
    return false;
  }
  macOnNoFramesPending(mac, now);
  return true;
}

Result<std::size_t> encodeMacPFramePltu(std::span<std::byte> out, Scid remote_scid,
                                        Pcid pcid, std::span<const std::byte> spdu,
                                        std::uint8_t exp_fsn) noexcept
{
  V3Fields hdr{};
  hdr.p_frame = true;
  hdr.qos_expedited = true;
  hdr.pcid = pcid;
  hdr.scid = remote_scid;
  hdr.destination = true;
  hdr.fsn = exp_fsn;
  std::array<std::byte, kV3HeaderSize + kMacSpduWireCap> frame{};
  const auto vn = encodeV3(frame, hdr, spdu);
  if (!vn)
  {
    return vn;
  }
  return encodePltu(out, std::span<const std::byte>(frame.data(), *vn));
}

Result<std::size_t> encodeMacPFramePltu(std::span<std::byte> out, CoppEndpoint& copp,
                                        std::span<const std::byte> spdu) noexcept
{
  const auto res =
      encodeMacPFramePltu(out, copp.remote_scid, coppPcid(copp), spdu, copp.fop.ve_s);
  if (res.has_value())
  {
    (void)coppNextExpFsn(copp);
  }
  return res;
}

bool pFrameHasMacSpdu(std::span<const std::byte> data) noexcept
{
  const auto fd = extractType1Directives(data);
  for (std::size_t i = 0; i < fd.n; ++i)
  {
    if (isMacDirectiveType(spduDirectiveType(fd.d[i])))
    {
      return true;
    }
  }
  std::size_t pos = 0U;
  while (pos < data.size())
  {
    const auto s = nextSpdu(data, pos);
    if (!s)
    {
      break;
    }
    if (s->kind == SpduKind::type2)
    {
      return true;
    }
  }
  return false;
}

Result<FrameSublayerRxUnit> decodeFrameSublayerRx(std::span<const std::byte> octets) noexcept
{
  const auto pltu = decodePltu(octets);
  if (!pltu)
  {
    return tl::unexpected(pltu.error());
  }
  const auto v3 = decodeV3(pltu->frame);
  if (!v3)
  {
    return tl::unexpected(v3.error());
  }
  FrameSublayerRxUnit unit{};
  unit.pltu = *pltu;
  unit.v3 = *v3;
  unit.is_mac_spdu = v3->fields.p_frame && !v3->data.empty() && pFrameHasMacSpdu(v3->data);
  return unit;
}

}  // namespace starcom::ccsds
