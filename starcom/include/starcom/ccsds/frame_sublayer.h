// Proximity-1 Frame Sublayer: TX frame selection, MAC P-frame wrapping,
// RX PLTU/V-3/SPDU demux, and No_Frames_Pending evaluation.
// No state; caller owns MacSession and CoppEndpoint.
// Book: CCSDS 211.0-B-6 section 4.1 (Frame Sublayer) and section 6.3.2.3.

#ifndef STARCOM_CCSDS_FRAME_SUBLAYER_H_
#define STARCOM_CCSDS_FRAME_SUBLAYER_H_

#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/spdu.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/v3.h"
#include "starcom/result.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// Decoded receive unit at the Frame Sublayer boundary (211.0-B-6 §4.1.2.2).
struct FrameSublayerRxUnit
{
  PltuView pltu{};
  V3View v3{};
  bool is_mac_spdu = false;  // true when P-frame data holds a MAC directive SPDU
};

// Note: macFifoSource (211.0-B-6 §4.1.3.3 / Table 6-14) and
// macHasSelectableFrame (§6.3.2.3 / §6.6.5) are implemented in
// frame_sublayer.cpp and declared in mac.h (included above) so existing mac.h
// callers remain source-compatible without duplicate declarations.

// 211.0-B-6 Table 6-14 note 3: true when COP-P has an Expedited U-frame, a
// queued Sequence Controlled U-frame, or an unacknowledged frame to retransmit.
[[nodiscard]] bool frameSublayerSduPending(CoppEndpoint const& copp) noexcept;

// Copies frameSublayerSduPending(copp) into mac.sdu_pending.
void frameSublayerSyncSduPending(MacSession& mac, CoppEndpoint const& copp) noexcept;

// 211.0-B-6 §6.5.1 / Table 6-14: true when COP-P frame transmission is blocked
// by the MAC sublayer state (connecting, RX-only, persistence, or idle/carrier).
[[nodiscard]] bool frameSublayerCoppBlocked(MacSession const& mac, MacPhy const& phy,
                                            MacFifoSource src) noexcept;

// 211.0-B-6 §6.3.2.3 / §6.6.5: evaluate No_Frames_Pending and fire
// macOnNoFramesPending when the active TX contact is draining and no frame is
// selectable. Returns true if macOnNoFramesPending fired.
[[nodiscard]] bool frameSublayerCheckNoFramesPending(MacSession& mac, CoppEndpoint const& copp,
                                                     Tick now, bool tx_busy) noexcept;

// 211.0-B-6 §3.2.2 / §3.2.3.6 / §4.1.2: wrap encoded MAC SPDU bytes into an
// Expedited V-3 P-frame and PLTU with an explicit EXP_FSN.
[[nodiscard]] Result<std::size_t> encodeMacPFramePltu(std::span<std::byte> out, Scid remote_scid,
                                                      Pcid pcid, std::span<const std::byte> spdu,
                                                      std::uint8_t exp_fsn = 0) noexcept;

// 211.0-B-6 §3.2.2.11.3 / §4.1.2 (R-52, DLL-12): wrap encoded MAC SPDU bytes
// into an Expedited V-3 P-frame and PLTU using copp's single monotonic VE(S)
// counter for the PCID (advancing VE(S) on successful encode).
[[nodiscard]] Result<std::size_t> encodeMacPFramePltu(std::span<std::byte> out, CoppEndpoint& copp,
                                                      std::span<const std::byte> spdu) noexcept;

// 211.0-B-6 §3.2.4: true when a P-frame data field carries at least one MAC
// directive (SET PL EXTENSIONS, SET CONTROL, SET RX, or SET TX) in a Type 1 SPDU.
[[nodiscard]] bool pFrameHasMacSpdu(std::span<const std::byte> data) noexcept;

// 211.0-B-6 §4.1.2.2: decode PLTU and V-3 header and classify whether a P-frame
// carries MAC directive SPDUs (as opposed to a COP-P PLCW / SET V(R)).
[[nodiscard]] Result<FrameSublayerRxUnit> decodeFrameSublayerRx(
    std::span<const std::byte> octets) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_FRAME_SUBLAYER_H_
