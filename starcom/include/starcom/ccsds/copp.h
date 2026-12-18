// COP-P types and calls for one Proximity-1 link.
// No state.
// The caller owns CoppEndpoint.
// Book: CCSDS 211.0-B-6 section 7.

#ifndef STARCOM_CCSDS_COPP_H_
#define STARCOM_CCSDS_COPP_H_

#include "starcom/ccsds/plcw.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/uslp.h"
#include "starcom/result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// Caller clock. Intervals are in the same unit as `now` (211.0 Annex C names, not defaults).
using Tick = std::uint32_t;

// 211.0 section 7.1 modulo-256 compare: B < A iff (A-B) is 1..127.
inline constexpr std::uint8_t seqDelta(std::uint8_t a, std::uint8_t b) noexcept
{
  return static_cast<std::uint8_t>(a - b);
}
inline constexpr bool seqLt(std::uint8_t b, std::uint8_t a) noexcept
{
  const std::uint8_t d = seqDelta(a, b);
  return d >= 1U && d <= kSeqHalfRange;
}
inline constexpr bool seqEq(std::uint8_t b, std::uint8_t a) noexcept
{
  return seqDelta(a, b) == 0U;
}

struct CoppMib
{
  std::uint8_t transmission_window = 1;  // 1..127 (211.0 section 7.2.3.3 note 4)
  Tick synch_timeout = 0;                // 0 = SYNCH_TIMER never expires
  bool resync_local = true;
  // 211.0-B-6 §4.4.2.1 b / Annex C (DLL-168): maximum SDU/packet octets accepted
  // for transfer. 0 resolves to the endpoint's compiled SDU capacity (kCoppTxSduCap).
  std::uint16_t maximum_packet_size = 0;
  // 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): maximum Transfer Frame octets
  // allowed on TX and RX (5..2048; 0 resolves to kTransferFrameMax).
  std::uint16_t maximum_frame_length = 0;
};

enum class FarmPDisposition : std::uint8_t
{
  discarded = 0,
  accepted,
};

// The COP-P system variables NEED_PLCW and NEED_STATUS_REPORT (211.0-B-6 7.2.2 h, 6.2.3.6). Each is one
// variable: FARM-P sets NEED_PLCW, Initialize sets both (7.2.3.1.1 c), and the MAC reads them for data
// selection. They live once, on the endpoint (CoppEndpoint::sys). The MAC reaches them through
// MacSession::sys (macNeedPlcw / macSetNeedPlcw), which macInit points at the endpoint's copy.
struct CoppSysVars
{
  bool need_plcw = true;
  bool need_status_report = true;
  // 4.1.3.3 U-frame_last_sent: true at session start (note 1), false when a PLCW is sent (note 2), true for every
  // other frame sent (note 3). The MAC reads it to choose between cases b and e. COP-P writes it for PLCWs and
  // U-frames; the adapter's air_to_send writes it for MAC-queue frames (211.0 4.1.3.3 note 3).
  bool u_frame_last_sent = true;
  // 6.3.1.4.3: the PLCW TIMER reloads whenever a PLCW is transmitted. Set when a PLCW is selected for output
  // (coppSendPlcw); the MAC applies and clears it (macApplyPlcwTimerReload).
  bool plcw_timer_reload = false;
};

struct FarmP
{
  std::uint8_t v_r = 0;
  bool r_s = false;
  std::uint8_t expedited_frame_counter = 0;  // modulo 8
};

// FARM-P events that set NEED_PLCW write the one variable in sys.
void farmPInit(FarmP& f, CoppSysVars& sys) noexcept;  // RE0: V(R), R(S), counter 0; NEED_PLCW and NEED_STATUS_REPORT true
FarmPDisposition farmPOnFrame(FarmP& f, CoppSysVars& sys, bool valid, bool expedited,
                                 std::uint8_t n_s) noexcept;
void farmPSetVr(FarmP& f, CoppSysVars& sys, std::uint8_t seq_ctrl_fsn) noexcept;  // RE2
Plcw16 farmPReport(FarmP const& f, Pcid pcid) noexcept;          // RE7

enum class FopPState : std::uint8_t
{
  s1_active = 0, s2_resync
};

enum class FopPSend : std::uint8_t
{
  none = 0,
  expedited,
  new_seq,
  resend_seq,
};

inline constexpr std::size_t kFopPSentCap = 127;  // 211.0 section 7.2.3.3 window <=127

// Compile-time TX storage caps decoupled from the protocol maximum kFopPSentCap (127)
// so MCU SRAM scales with the mission's actual window x SDU size rather than 127 x MTU.
#ifndef STARCOM_COPP_TX_WINDOW_CAP
#define STARCOM_COPP_TX_WINDOW_CAP 8U
#endif
#ifndef STARCOM_COPP_TX_SDU_CAP
#define STARCOM_COPP_TX_SDU_CAP 256U
#endif
inline constexpr std::size_t kCoppTxWindowCap = STARCOM_COPP_TX_WINDOW_CAP;
inline constexpr std::size_t kCoppTxSduCap = STARCOM_COPP_TX_SDU_CAP;
static_assert(kCoppTxWindowCap >= 1U && kCoppTxWindowCap <= kFopPSentCap);
static_assert(kCoppTxSduCap >= 64U &&
              kCoppTxSduCap <= (kTransferFrameMax - kTransferFrameMin));

inline constexpr std::size_t kCoppHold = kCoppTxSduCap;  // compatibility alias for TX SDU cap
inline constexpr std::size_t kCoppSeqSlots = 4;          // host-loop cap, not MIB

struct FopP
{
  FopPState state = FopPState::s1_active;
  std::uint8_t ve_s = 0;
  std::uint8_t v_s = 0;
  std::uint8_t vv_s = 0;
  std::uint8_t n_r = 0;
  std::uint8_t nn_r = 0;
  bool r_r = false;
  bool rr_r = false;
  bool resync = false;
  bool synch_running = false;
  bool plcw_heard = false;  // at least one format-ok in-range PLCW (peer lock)
  Tick synch_deadline = 0;
  CoppMib mib{};
  std::array<std::uint8_t, kCoppTxWindowCap> sent{};
  std::array<std::array<std::byte, kCoppTxSduCap>, kCoppTxWindowCap> sent_payload{};
  std::array<std::size_t, kCoppTxWindowCap> sent_payload_len{};
  std::array<bool, kCoppTxWindowCap> sent_payload_ud{};
  std::uint8_t sent_n = 0;
  std::uint8_t last_send_fsn = 0;  // FSN assigned by last Send EXP/SEQ/Resend
  // Kind of the frame FOP-P assigned in the last coppBytesToSend (none for a PLCW or nothing). Send New SEQ Frame
  // reports V(S) to the I/O sublayer (211.0-B-6 7.2.3.1.8 f): when this is new_seq, last_send_fsn is that N(S).
  // It is set even when the encode then fails: the frame is in the Sent queue and goes out later as a resend.
  FopPSend last_send_kind = FopPSend::none;
  bool synch_expired_latched = false;
  // Initialize count (211.0-B-6 7.2.3.1.1, SE0 and SE7). Each Initialize empties the Sent queue, so a caller that
  // waits on a frame must compare this count: after an Initialize, NN(R) restarts at 0 and says nothing about
  // the old frame. Every Initialize path adds one and keeps the old value: fopPInit, fopPReset, coppStartSession,
  // coppReset, coppInit and coppInitUslp. Callers do not need to save and restore it.
  std::uint32_t initialize_n = 0;
};

// FOP-P part of setup/Initialize. The setup functions (coppInit, coppInitUslp) do the transmission-window
// clamp, so fopPInit does not. It stays public for the unit tests of a bare FopP.
void fopPInit(FopP& f, CoppMib const& mib) noexcept;
FopPSend fopPNeedFrame(FopP& f, bool exp_available, bool seq_available) noexcept;
void fopPOnPlcw(FopP& f, Plcw16 const& plcw, bool format_ok) noexcept;
bool fopPTick(FopP& f, Tick now) noexcept;
void fopPReset(FopP& f) noexcept;  // SE7

// CCSDS 211.0-B-6 §7.2.3.3 FOP-P management requests (SE5-SE8).
enum class FopPRequestKind : std::uint8_t
{
  set_transmission_window = 0,  // SE5: Set Transmission_Window Request
  set_synch_timeout,            // SE6: Set Synch_Timeout Request
  reset,                        // SE7: Reset Request
  invalid,                      // SE8: Invalid Request
};

enum class FopPRequestResult : std::uint8_t
{
  accepted = 0,
  rejected,
};

struct FopPRequest
{
  FopPRequestKind kind = FopPRequestKind::invalid;
  std::uint8_t transmission_window = 0;
  Tick synch_timeout = 0;
};

// CCSDS 211.0-B-6 §7.2.3.3 SE5 / SE8: set Transmission_Window in S1 or S2.
// Rejects (SE8) values outside [1, min(kFopPSentCap, kCoppTxWindowCap)].
[[nodiscard]] FopPRequestResult fopPSetTransmissionWindow(
    FopP& f, std::uint8_t window) noexcept;
// CCSDS 211.0-B-6 §7.2.3.3 SE6: set Synch_Timeout in S1 or S2 (0 disables expiry).
[[nodiscard]] FopPRequestResult fopPSetSynchTimeout(
    FopP& f, Tick timeout) noexcept;
// CCSDS 211.0-B-6 §7.2.3.3 SE5-SE8: dispatch a FOP-P request in S1 or S2.
[[nodiscard]] FopPRequestResult fopPHandleRequest(
    FopP& f, FopPRequest const& req) noexcept;

enum class CoppEvent : std::uint8_t
{
  none = 0,
  synch_timeout,
  farm_accepted,
};

// 211.0-B-6 §7.3.3 (DLL-140): direct I/O-sublayer delivery sink for every
// FARM-P accepted Expedited or in-sequence U-frame. Receives the full transfer
// frame data field (up to kV3DataMax / USLP TFDZ) with zero internal queue drops.
using CoppRxSink = void (*)(void* ctx, std::span<const std::byte> data,
                            bool expedited) noexcept;

// 211.0-B-6 §4.4.2.1 / §8.3 (DLL-46, DLL-142): Port-ID-aware I/O delivery sink.
using CoppPortRxSink = void (*)(void* ctx, PortId port,
                                std::span<const std::byte> data,
                                bool expedited) noexcept;

// 211.0-B-6 §4.4.2.1 c/d / §8.2 (DLL-39, DLL-40, DLL-141): SDU radiation / transfer notice.
enum class CoppSendNoticeKind : std::uint8_t
{
  exp_radiated = 0U,     // DLL-39: Expedited U-frame selected and encoded for radiation
  seq_transferred = 1U,  // DLL-40: Sequence-controlled U-frame acknowledged via PLCW NN(R)
};

using CoppSendNoticeSink = void (*)(void* ctx, CoppSendNoticeKind kind,
                                    std::uint8_t fsn) noexcept;

// One COP-P endpoint (FOP-P + FARM-P). Wait/rx queues are host-loop caps,
// not MIB. Sent copies live on FopP (kFopPSentCap), not a 256-FSN table.
//
// The members fall in four groups:
// - Setup: written only by coppInit / coppInitUslp. The mode (uslp), the V-3 SCIDs, PCID and
//   port, the USLP SCIDs, VCID and MAP ID, and the MIB (fop.mib). The transmission-window clamp
//   is done once, in setup. No reset changes setup.
// - Protocol state: the FOP-P variables and the Sent queue (in fop), the Seq queue, and the
//   FARM-P state including V(R). Initialize (7.2.3.1.1) resets the FOP-P part and empties the
//   Sent and Seq queues. RE0 (7.3.1) resets FARM-P.
// - I/O queues: exp_q / exp_full, rx_q / rx_n, and farm_accepted_latched. Neither Initialize nor
//   RE0 touches them. Only setup and coppClearQueue clear them.
// - Counts since process start: retransmit_n, sync_loss_n, plcw_tx_n, and fop.initialize_n. Never cleared.

struct CoppEndpoint
{
  // Protocol state: FARM-P (RE0).
  FarmP farm{};
  // Protocol state: NEED_PLCW and NEED_STATUS_REPORT, one copy. Initialize sets both true.
  CoppSysVars sys{};
  // Protocol state: FOP-P variables and the Sent queue. Setup: fop.mib. Count: fop.initialize_n.
  FopP fop{};
  // Setup.
  bool uslp = false;  // IVP 11: Version-4 VC/MAP; PLCW still the Prox report
  Pcid pcid{};        // V-3 PCID as given to coppInit. Read it through coppPcid.
  Scid local_scid{};
  Scid remote_scid{};
  PortId port_id{};
  UslpScid uslp_local{};
  UslpScid uslp_remote{};
  Vcid vcid{};
  MapId map_id{};
  // I/O: direct FARM-P -> I/O-sublayer delivery sink (211.0-B-6 §7.3.3).
  // When non-null, accepted U-frames bypass rx queues with no size/depth drops.
  CoppRxSink rx_sink = nullptr;
  void* rx_sink_ctx = nullptr;
  CoppPortRxSink port_rx_sink = nullptr;
  void* port_rx_sink_ctx = nullptr;
  CoppSendNoticeSink send_notice_sink = nullptr;
  void* send_notice_ctx = nullptr;
  // I/O: set when FARM-P accepts a U-frame.
  bool farm_accepted_latched = false;
  // Protocol state: the Sequence Controlled queue (Initialize empties it, 7.2.3.1.1 d).
  std::array<std::array<std::byte, kCoppTxSduCap>, kCoppSeqSlots> seq_q{};
  std::array<std::size_t, kCoppSeqSlots> seq_len{};
  std::array<bool, kCoppSeqSlots> seq_user_defined{};
  std::uint8_t seq_n = 0;
  // I/O: the expedited queue.
  std::array<std::byte, kCoppTxSduCap> exp_q{};
  std::size_t exp_len = 0;
  bool exp_full = false;
  bool exp_user_defined = false;
  // Wait + sent copies exceed a 4 KiB Pico stack. coppInit memsets
  // in place - do not `e = CoppEndpoint{}`.
  // I/O: separate Expedited and Sequence Controlled fallback receive queues (DLL-46, DLL-142).
  std::array<std::byte, kCoppTxSduCap> rx_exp_q{};
  std::size_t rx_exp_len = 0;
  bool rx_exp_full = false;
  PortId rx_exp_port{};
  std::array<std::array<std::byte, kCoppTxSduCap>, kCoppSeqSlots> rx_q{};
  std::array<std::size_t, kCoppSeqSlots> rx_len{};
  std::array<PortId, kCoppSeqSlots> rx_seq_port{};
  std::uint8_t rx_n = 0;
  // Counts. Sequence-controlled resends since process start. coppReset does not clear it.
  std::uint32_t retransmit_n = 0;
  // Counts. 211.0-B-6 Annex D item 8. One count per SE4 notification. coppReset does not clear it.
  std::uint32_t sync_loss_n = 0;
  // Counts. PLCWs selected for output (coppSendPlcw), since process start. coppReset does not clear it.
  std::uint32_t plcw_tx_n = 0;
  // Counts. I/O notices (DLL-39, DLL-40): expedited frames radiated & seq frames acknowledged.
  std::uint32_t exp_radiated_n = 0;
  std::uint32_t seq_transferred_n = 0;
};

// The PCID this endpoint puts in its PLCW (211.0-B-6 3.2.4.3.2.5.1) and in its V-3 frame header
// (3.2.2.7.1). V-3: the PCID given to coppInit. USLP: the first bit (MSB) of the 6-bit VCID
// (732.1-B-3 C1.7).
Pcid coppPcid(CoppEndpoint const& e) noexcept;

// 211.0-B-6 §3.2.2.11.3 / §7.2.2 a (DLL-12): allocate the next modulo-256
// Expedited FSN (VE(S)) for this PCID. Shared across Expedited U-frames, PLCWs,
// and MAC P-frames.
std::uint8_t coppNextExpFsn(CoppEndpoint& e) noexcept;

// 211.0-B-6 §4.4.2.1 b (DLL-168): effective Maximum_Packet_Size in octets.
std::size_t coppMaxPacketSize(CoppEndpoint const& e) noexcept;

// 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): effective Maximum_Frame_Length in octets.
std::size_t coppMaxFrameLength(CoppEndpoint const& e) noexcept;

// 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): dynamically update Maximum_Frame_Length
// (5..2048; 0 -> kTransferFrameMax) and flush any oversized queued TX SDUs.
// Returns the count of flushed SDUs.
[[nodiscard]] Result<std::size_t> coppSetMaxFrameLength(CoppEndpoint& e,
                                                        std::uint16_t max_frame_len) noexcept;

// 211.0-B-6 §7.3.3 (DLL-140): register or clear the direct I/O-sublayer delivery
// sink invoked synchronously when FARM-P accepts an Expedited or in-sequence U-frame.
void coppSetRxSink(CoppEndpoint& e, CoppRxSink sink, void* ctx = nullptr) noexcept;
void coppSetPortRxSink(CoppEndpoint& e, CoppPortRxSink sink, void* ctx = nullptr) noexcept;
void coppSetSendNoticeSink(CoppEndpoint& e, CoppSendNoticeSink sink,
                           void* ctx = nullptr) noexcept;

void coppInit(CoppEndpoint& e, CoppMib const& mib, Pcid pcid, Scid local,
               Scid remote, PortId port) noexcept;
// Initialize (211.0-B-6 7.2.3.1.1 a-d): the FOP-P variables, and the Sent and Seq queues are
// emptied. initialize_n adds one. FARM-P, setup and the I/O queues are not touched. The SE7
// Reset Request runs Initialize only.
void coppInitialize(CoppEndpoint& e) noexcept;
// CCSDS 211.0-B-6 §7.2.3.3 SE5-SE8 on a CoppEndpoint (SE7 runs coppInitialize).
[[nodiscard]] FopPRequestResult coppHandleRequest(
    CoppEndpoint& e, FopPRequest const& req) noexcept;
// Session startup: FARM-P RE0 (211.0-B-6 7.3.1), then Initialize (SE0, 7.2.3.3 note 1,
// 7.2.3.1.1). Setup, the I/O queues and the counts are kept. coppReset and the MAC enterS1
// (SET INITIALIZE MODE) are the same session startup.
void coppStartSession(CoppEndpoint& e) noexcept;
// Session startup, same as coppStartSession (211.0 7.2.3 SE0 / 7.3.1 RE0). The Rocket-Chip
// adapter calls it at power-on and at a new session.
void coppReset(CoppEndpoint& e) noexcept;
// The CLEAR QUEUE local directive (211.0-B-6 4.4.4.3 note, 7.2.1 note 2) for the expedited
// queue or the receive queue (with farm_accepted_latched).
enum class CoppQueue : std::uint8_t
{
  expedited = 0,
  receive,
};
void coppClearQueue(CoppEndpoint& e, CoppQueue kind) noexcept;
// A received PLCW: project ruling PA5, then FOP-P (7.2.3.3 SE2/SE3).
void coppOnPlcw(CoppEndpoint& e, Plcw16 const& plcw, bool format_ok) noexcept;
void coppInitUslp(CoppEndpoint& e, CoppMib const& mib, UslpScid local,
                    UslpScid remote, Vcid vcid, MapId map) noexcept;
void coppTick(CoppEndpoint& e, Tick now) noexcept;
void coppReceiveBytes(CoppEndpoint& e, std::span<const std::byte> octets) noexcept;
// The output unit the Frame Sublayer asks COP-P to build (4.1.3.3). The Frame Sublayer is the single selector:
// COP-P supplies the content it is asked for (FARM-P RE7, FOP-P SE1) and never chooses between the two.
enum class CoppOutput : std::uint8_t { plcw, u_frame };

// Builds the requested unit. plcw: the PLCW (FARM-P RE7), always available. u_frame: the frame FOP-P SE1 gives
// (7.2.3.3: expedited, continue a retransmission, new sequence-controlled, start a Progressive Retransmission).
// Returns 0, with nothing changed, when FOP-P has no such frame (also in S2 Resync, where SE1 is N/A).
[[nodiscard]] Result<std::size_t> coppBytesToSend(CoppEndpoint& e, std::span<std::byte> out,
                                                  CoppOutput output) noexcept;
// Sequence-controlled resends since process start. coppReset does not clear it.
// LoRa and a later FSK bearer share this count.
std::uint32_t coppRetransmitCount(CoppEndpoint const& e) noexcept;
// 211.0-B-6 Annex D item 8. One count per SE4 notification.
// coppReset does not clear it. Separate from coppRetransmitCount.
std::uint32_t coppSyncLossCount(CoppEndpoint const& e) noexcept;
// PLCWs selected for output since process start (each coppBytesToSend(..., CoppOutput::plcw) that built one).
// coppReset and coppInitialize do not clear it.
std::uint32_t coppPlcwTxCount(CoppEndpoint const& e) noexcept;
std::uint32_t coppExpRadiatedCount(CoppEndpoint const& e) noexcept;
std::uint32_t coppSeqTransferredCount(CoppEndpoint const& e) noexcept;
[[nodiscard]] Result<std::size_t> coppSubmitSdu(CoppEndpoint& e, std::span<const std::byte> packet,
                                    bool expedited) noexcept;
// User Defined Data (211.0 3.2.3.5 / 2.2.2.3): opaque octets, DFC 11 on V-3
// U-frames. Same hold/slots as coppSubmitSdu. Empty data field is valid.
// Caller chops at kV3DataMax; library does not reassemble.
[[nodiscard]] Result<std::size_t> coppSubmitUserDefined(CoppEndpoint& e,
                                            std::span<const std::byte> octets,
                                            bool expedited) noexcept;
[[nodiscard]] Result<std::size_t> coppTakeSdu(CoppEndpoint& e, std::span<std::byte> out) noexcept;
[[nodiscard]] Result<std::size_t> coppTakeExpeditedSdu(CoppEndpoint& e,
                                                          std::span<std::byte> out,
                                                          PortId* port_out = nullptr) noexcept;
[[nodiscard]] Result<std::size_t> coppTakeSeqSdu(CoppEndpoint& e,
                                                    std::span<std::byte> out,
                                                    PortId* port_out = nullptr) noexcept;
CoppEvent coppPollEvent(CoppEndpoint& e) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_COPP_H_
