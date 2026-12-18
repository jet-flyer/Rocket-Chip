// Proximity-1 session control and its directive SPDUs.
// No state.
// The caller owns MacSession.
// Book: CCSDS 211.0-B-6 section 4.2 (MAC sublayer) and section 6 (state tables).

#ifndef STARCOM_CCSDS_MAC_H_
#define STARCOM_CCSDS_MAC_H_

#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/spdu.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/v3.h"
#include "starcom/result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// 211.0-B-6 section 6 MAC. Sans-I/O. Caller owns now, COP-P, and PHY bits.
// DUPLEX / MODE / TRANSMIT / SS are the book variables (6.2.2).
// Timers are Annex C names in Tick; 0 = inactive / never expire (6.3.1, 6.2.4.19.2).

enum class MacMode : std::uint8_t
{
  inactive = 0,
  connecting_l,
  connecting_t,
  active,
};

enum class MacDuplex : std::uint8_t
{
  full = 0,
  half,
  simplex_transmit,
  simplex_receive,
};

enum class MacState : std::uint8_t
{
  s1 = 1,
  s2 = 2,
  s11 = 11,
  s12 = 12,
  s13 = 13,
  s14 = 14,
  s31 = 31,
  s32 = 32,
  s33 = 33,
  s34 = 34,
  s35 = 35,
  s36 = 36,
  s40 = 40,
  s41 = 41,
  s42 = 42,
  s45 = 45,
  s48 = 48,
  s50 = 50,
  s51 = 51,
  s52 = 52,
  s54 = 54,
  s55 = 55,
  s56 = 56,
  s58 = 58,
  s60 = 60,
  s61 = 61,
  s62 = 62,
  s71 = 71,
  s72 = 72,
  s80 = 80,
};

enum class MacNotify : std::uint8_t
{
  none = 0,
  hail_ok,
  hail_repeat,          // Hail_Wait timeout; activity still live
  hail_fail,            // Annex D #1 (DLL-186): Hail_Lifetime elapsed
  comm_change_apply_rx, // PHY request, 6-11 E63/E64: apply pending RX now; TX still old
  comm_change_ok,       // PHY request, 6-11 E68: valid frame on new RX; apply pending TX
  comm_change_revert,   // PHY request, no E68 in receive_duration: restore hail/boot PHY
  end_session,          // Annex D #10 (DLL-195)
  carrier_only_heard,   // Annex D #11 (DLL-196)
  sender_overran,       // Annex D #7 (DLL-192), E44
  no_data_this_contact, // Annex D #6 (DLL-191), E45 / E50
  no_carrier_this_contact,  // Annex D #5 (DLL-190)
  resync_ok,            // Annex D #1 (DLL-186)
  resync_fail,          // Annex D #1 (DLL-186)
  // 211.0 4.2.2.5.4-4.2.2.5.5: Comm_Change_Lifetime ran out after a token
  // pass (E49) with no Comm_Change_Response. The activity is aborted.
  comm_change_failed,
  // 211.0-B-6 Annex C Maximum_Failed_Token_Passes reached in S50. Caller: Table 6-10 E83 (to S80). Responder:
  // project addition PA4 (to S2). Both reconfigure the transceiver back to the initial Hail settings (hail_cv); the
  // core does not drive the PHY, so the adapter applies hail_cv on this notify.
  token_pass_limit,
  // Annex D #9 (DLL-194): CARRIER_LOSS_TIMER underflows (E85; E80/E82 full duplex).
  carrier_loss_timer,
  // 211.0-B-6 §5.4.2.4 (DLL-64): Type 2 TIME DISTRIBUTION SPDU received in active mode.
  time_distribution_rx,
  // 211.0-B-6 §6.7.2 c / Annex D #3 (DLL-188): received frame failed Test_Source SCID check.
  invalid_frame_source,
};

inline constexpr std::size_t kMacNotifyQueueCap = 4;

enum class MacFifoSource : std::uint8_t
{
  none = 0,     // TRANSMIT off or SS=5
  carrier_only, // SS=1
  idle,         // table 6-14 acquisition/tail/persistence
  spdu,         // MAC queue / hail / SET V(R) / RNMD / token
  plcw,
  sdu,          // FOP-P U-frame
};

enum class MacRole : std::uint8_t
{
  caller = 0, responder
};

// Annex C MAC / data-services timers. No library milliseconds.
struct MacMib
{
  Tick carrier_only_duration = 0;
  Tick acquisition_idle_duration = 0;
  Tick tail_idle_duration = 0;
  Tick hail_wait_duration = 0;
  Tick hail_lifetime = 0;  // 0 = no abort is a project convention, not book text (6.2.4.14.2)
  Tick drop_carrier_duration = 0;    // 211.0-B-6 Table 6-2 S80, Annex C DLL-172 (M)
  Tick reconnect_wait_duration = 0;  // 211.0-B-6 Tables 6-7 (E80/E81) and 6-10 (E83/E84) WT load in S80
  Tick carrier_loss_timer_duration = 0;
  Tick persistence_wait_time = 0;  // table 6-8 E18
  Tick send_duration = 0;
  Tick receive_duration = 0;
  Tick comm_change_waiting_period = 0;  // 211.0-B-6 §6.2.4.7 (DLL-156); 0 falls back to receive_duration
  Tick plcw_repeat_interval = 0;
  Tick resync_waiting_period = 0;
  Tick resync_lifetime = 0;
  std::uint8_t maximum_failed_token_passes = 0;  // Annex C, Optional, no book default; 0 = unlimited
  // 211.0 6.2.4.10.2: Comm_Change_Lifetime "may be locally defined in terms
  // of a duration or a maximum number of times this activity is to be
  // repeated before the activity is aborted". Here: the number of repeats.
  // 0 = send once, no repeat.
  std::uint8_t comm_change_lifetime = 0;
  // 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): maximum Transfer Frame octets (5..2048; 0 = 2048).
  std::uint16_t maximum_frame_length = 0;
  Scid local_scid{};
  Pcid local_pcid{};
  Scid remote_scid{};       // 211.0-B-6 §3.2.2.9.3 / §6.2.3.7 (DLL-75, DLL-174)
  Pcid remote_pcid{};       // 211.0-B-6 §3.2.2.7 (DLL-173)
  bool test_source = false; // 211.0-B-6 §6.2.4.2 (DLL-184)
};

struct MacPhy
{
  bool receive = false;
  bool transmit = false;
  bool modulation = false;
};

// MAC directive queue capacity and maximum wire size emitted by macCopySpdu.
// Includes room for Type 1 directives and one Type 2 TIME DISTRIBUTION SPDU.
inline constexpr std::size_t kMacQueueCap = 16;  // 16-bit directives; a hail is 4
inline constexpr std::size_t kMacSpduWireCap =
    kMacQueueCap + ((kMacQueueCap + kType1MaxDataOctets - 1U) / kType1MaxDataOctets) +
    kType2TimeDistWireOctets;

// 211.0-B-6 §4.2.4.1 / §4.2.4.2 / §5.2 (DLL-31, DLL-32, DLL-52..58): time-tag ring buffers.
inline constexpr std::size_t kMacTimeBufferCap = 8U;

struct MacTimeTag
{
  std::uint64_t time_tag = 0ULL;
  std::uint8_t fsn = 0U;
  bool qos_expedited = false;
  bool egress = false;
};

struct MacTimeRing
{
  std::array<MacTimeTag, kMacTimeBufferCap> entries{};
  std::uint8_t head = 0U;
  std::uint8_t count = 0U;
  std::uint32_t overflow_n = 0U;
};

// Core event seam for the STARS-generated half-duplex machine
// (item 3 phase 3.3). No RC or QP types. Events E64-E69, reconnect
// rows E83/E84/E85/PA4, and lifetime abort PA1_S80 dispatch here. A
// valid frame heard in S62 at Y=3 first posts carrier_lock_true
// (Table 6-10 E47) so valid_frame (E68) is taken only from S61.
enum class MacChartEvent : std::uint8_t
{
  receive_comm_change = 0,           // E69
  no_frames_pending,                 // E65, E66
  wt_timeout_tail_idle,              // E67
  valid_frame,                       // E68
  wt_timeout_acquisition_idle,       // E41; E64 is the guarded entry of S50
  carrier_lock_true,                 // E47: S62 to S61
  token_pass_attempts_exceeded,      // E83, PA4
  carrier_loss_timer_expires,        // E85
  wt_timeout_reconnect_wait,         // E84
  comm_change_lifetime_expires,      // PA1_S80
};

struct MacSession;

// Typed mechanical effects returned by MacChartDispatch so portable
// starcom::ccsds stays decoupled from Rocket-Chip STARS hook strings.
struct MacChartEffects
{
  static constexpr std::uint32_t kNone = 0x0000U;
  static constexpr std::uint32_t kQueueCommChange = 0x0001U;         // E65
  static constexpr std::uint32_t kQueueToken = 0x0002U;              // E39
  static constexpr std::uint32_t kQueueRnmd = 0x0004U;               // E53, E55
  static constexpr std::uint32_t kQueueHail = 0x0008U;               // E31, E36, E84
  static constexpr std::uint32_t kLoadWtSendDuration = 0x0010U;      // E41
  static constexpr std::uint32_t kLoadWtTailIdle = 0x0020U;          // E34, E42, E56, E66
  static constexpr std::uint32_t kLoadWtReceiveDuration = 0x0040U;   // E37, E43, E44, E45, E67
  static constexpr std::uint32_t kLoadWtCarrierOnly = 0x0080U;       // E30, E31, E36, E48-E50, E59-E60, E84
  static constexpr std::uint32_t kLoadWtReconnectWait = 0x0100U;     // E83, PA1_S80
  static constexpr std::uint32_t kSwitchTxToRx = 0x0200U;            // E43, E67
  static constexpr std::uint32_t kSwitchRxToTx = 0x0400U;            // E48-E50
  static constexpr std::uint32_t kApplyCvbRx = 0x0800U;              // E63, E64
  static constexpr std::uint32_t kApplyCvbTx = 0x1000U;              // E68
  static constexpr std::uint32_t kApplyCvbBoth = 0x2000U;            // E69 (ruling J4)
  static constexpr std::uint32_t kRevertToHail = 0x4000U;            // E83, PA1_S80, PA4
  static constexpr std::uint32_t kNotifyTokenPassLimit = 0x8000U;    // E83, PA4
  static constexpr std::uint32_t kNotifyCommChangeRevert = 0x10000U; // PA1_S80
  static constexpr std::uint32_t kNotifyCarrierLoss = 0x20000U;      // E85
  static constexpr std::uint32_t kStartHailLife = 0x40000U;          // E84
};

struct MacChartOutcome
{
  bool handled = false;       // a chart row fired; the core must not also run the row
  bool state_changed = false; // an external row ran
  MacState state_after = MacState::s1;
  std::uint32_t effects = MacChartEffects::kNone;
};

// Seeded from session.state. The hooks write public MacSession fields
// (Y, CVB, PERSISTENCE, notify, ...). The dispatcher does not itself
// change session.state; the core applies state_after (and the timers).
using MacChartDispatch = MacChartOutcome (*)(MacSession& session,
                                             MacChartEvent ev);

struct MacSession
{
  MacMib mib{};
  MacDuplex duplex = MacDuplex::full;
  MacMode mode = MacMode::inactive;
  bool transmit_on = false;
  bool modulation = false;
  bool persistence = false;
  // NEED_PLCW and NEED_STATUS_REPORT are COP-P system variables with one copy, on the endpoint (CoppSysVars).
  // macInit points this at the endpoint's copy, or at caller-owned storage when there is no endpoint (unit tests,
  // the proximity checker). Read and write them with macNeedPlcw / macSetNeedPlcw and the status-report pair.
  CoppSysVars* sys = nullptr;
  bool carrier_acquired = false;
  bool symbol_inlock = false;
  std::uint8_t ss = 0;
  std::uint8_t x = 0;
  std::uint8_t y = 0;
  std::uint8_t z = 0;
  MacState state = MacState::s1;
  MacRole role = MacRole::caller;
  Tick last_now = 0;
  bool interval_clock_started = false;
  Tick wait_left = 0;
  Tick carrier_loss_left = 0;
  Tick plcw_left = 0;
  Tick hail_life_left = 0;
  Tick resync_wait_left = 0;
  Tick resync_life_left = 0;
  bool resync_running = false;  // the SET V(R) persistent activity (7.2.3.2) is in progress
  // Resync_Lifetime ran out (Annex D #1). FOP-P has no S2 exit on failure (only SE2 or SE7), so the controller
  // issues the Reset Request (SE7); macDriveSetVr starts no new activity until Resync is false again.
  bool resync_abort = false;
  // The SET V(R) frame in mac_queue (4.2.2.6.3: a frame leaves the queue when it is sent; the other
  // directives stay).
  bool setvr_queued = false;
  std::size_t setvr_pos = 0;
  std::size_t setvr_len = 0;
  bool wait_armed = false;
  bool mac_frame_pending = false;
  bool fifo_empty = true;
  bool no_frames_pending = true;
  bool sdu_pending = false;
  std::uint8_t token_fail_n = 0;
  std::uint16_t comm_change_sends = 0;  // E67 count for Comm_Change_Lifetime
  std::array<std::byte, kMacQueueCap> mac_queue{};
  std::size_t mac_queue_len = 0;
  MacCommValue hail_cv{};     // session / S80 revert target
  MacCommValue pending_cv{};  // 6-11 Comm Value Buffer
  bool pending_cv_valid = false;
  MacNotify notify = MacNotify::none;  // last posted; poll the queue via macPollNotify
  // PHY requests (latest wins) plus a 4-entry ring for Annex D notifications.
  MacNotify radio_request = MacNotify::none;
  std::array<MacNotify, kMacNotifyQueueCap> notify_q{};
  std::uint8_t notify_q_head = 0;
  std::uint8_t notify_q_len = 0;
  bool carrier_only_received = false;  // E36 / Annex D #11, during Hail_Wait in S36
  // 211.0-B-6 §4.2.4 / §5 Timing Services (Track P2: DLL-30..32, DLL-52..64, DLL-98).
  MacTimeRing sent_time_buf{};
  MacTimeRing recv_time_buf{};
  std::uint8_t tx_time_sample_left = 0U;
  std::uint8_t rx_time_sample_left = 0U;
  bool continuous_time_tag = false;
  std::uint8_t pending_time_sample_tx = 0U;
  bool time_dist_pending = false;
  TimeDistSpdu pending_time_dist{};
  bool has_rx_time_dist = false;
  TimeDistSpdu last_rx_time_dist{};
  // 211.0-B-6 §6.2.3.7..10, §6.7.2, Annex D #3/#10 (Track P1: DLL-75/77/78/113/173/174/184/188/195).
  Scid remote_scid_buffer{};
  Scid receiving_scid_buffer{};
  bool receiving_scid_from_directive = false;
  Pcid receiving_pcid_buffer{};
  bool receiving_pcid_valid = false;
  std::uint32_t session_octets_received = 0U;
  std::uint32_t invalid_frame_source_n = 0U;
  CoppEndpoint* copp = nullptr;  // caller-owned; null = no COP this sitting
  // Core event seam (item 3 phase 3.3). Sans-I/O, no RC or QP types. The
  // adapter may register a dispatcher that runs the STARS-generated
  // half-duplex machine, seeded from state on each call (one source of
  // truth). Null: the core runs the same rows itself (starcom.unit).
  // Dispatches COMM_CHANGE (E64-E69), reconnect (E83/E84/E85/PA4), and PA1_S80.
  MacChartDispatch chart_dispatch = nullptr;
};

void macInit(MacSession& m, MacMib const& mib, MacDuplex duplex,
              CoppEndpoint* copp = nullptr, CoppSysVars* sys = nullptr) noexcept;
// With an endpoint, sys is ignored and the endpoint's variables are used. With neither, a read gives false
// and a write is dropped: a MAC with no COP-P endpoint has no PLCW or status report to send.
bool macNeedPlcw(MacSession const& m) noexcept;
void macSetNeedPlcw(MacSession& m, bool v) noexcept;
bool macNeedStatusReport(MacSession const& m) noexcept;
void macSetNeedStatusReport(MacSession& m, bool v) noexcept;
// 4.1.3.3 U-frame_last_sent (CoppSysVars). With no sys storage it reads true (note 1, session start).
bool macUFrameLastSent(MacSession const& m) noexcept;
// 6.3.1.4.3: if a PLCW was selected since the last call (CoppSysVars::plcw_timer_reload), reload the PLCW TIMER
// from PLCW_Repeat_Interval (0 stays 0, infinite, 6.2.4.19.2) and clear the request.
void macApplyPlcwTimerReload(MacSession& m) noexcept;

// 6.3.3.1.2 - SET MODE inactive + COP-P SE0/RE0
void macSetInitializeMode(MacSession& m, Tick now) noexcept;

// 6.3.3.1.1
void macSetMode(MacSession& m, MacMode mode, Tick now) noexcept;

// 211.0-B-6 Table 6-2 S80 / E83-E84: initialize session (enterS1 -> COP-P startup)
// and hold caller transmitter off in S80 for Reconnect_Wait_Duration before E84 hails.
void macStartReconnect(MacSession& m, Tick now) noexcept;

// 6.3.3.1.6 - local; S1 only (session changes use SET CONTROL PARAMETERS)
void macSetDuplex(MacSession& m, MacDuplex duplex) noexcept;

void macSetCarrierAcquired(MacSession& m, bool acquired, Tick now) noexcept;
void macSetSymbolInlock(MacSession& m, bool inlock, Tick now) noexcept;
void macLocalNoMoreData(MacSession& m, Tick now) noexcept;
void macLocalCommChange(MacSession& m, Tick now) noexcept;
void macOnHailReceived(MacSession& m, Tick now) noexcept;
void macOnValidFrame(MacSession& m, Tick now) noexcept;
void macOnRemoteCommChange(MacSession& m, Tick now) noexcept;
void macOnRnmd(MacSession& m, Tick now) noexcept;
void macOnToken(MacSession& m, Tick now) noexcept;
void macOnFifoEmpty(MacSession& m, Tick now) noexcept;
void macOnNoFramesPending(MacSession& m, Tick now) noexcept;
void macSetSduPending(MacSession& m, bool pending) noexcept;
void macLoadHailCommValue(MacSession& m, MacCommValue const& cv) noexcept;
void macLoadPendingCommValue(MacSession& m, MacCommValue const& cv) noexcept;
void macSetChartDispatch(MacSession& m, MacChartDispatch fn) noexcept;
// 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): effective Maximum_Frame_Length in octets.
[[nodiscard]] std::size_t macMaxFrameLength(MacSession const& m) noexcept;
// 211.0-B-6 §3.2.3.1 c / Annex C (DLL-167): dynamically update Maximum_Frame_Length
// (5..2048; 0 -> kTransferFrameMax) on MAC and attached COP-P endpoint (flushing oversized SDUs).
[[nodiscard]] Result<std::size_t> macSetMaxFrameLength(MacSession& m,
                                                       std::uint16_t max_frame_len) noexcept;
[[nodiscard]] Result<std::size_t> macCopySpdu(MacSession const& m, std::span<std::byte> out) noexcept;

void macTick(MacSession& m, Tick now) noexcept;
void macPostNotify(MacSession& m, MacNotify n) noexcept;
MacNotify macPollNotify(MacSession& m) noexcept;
MacPhy macPhy(MacSession const& m) noexcept;
// Frame Sublayer selectors (implemented in frame_sublayer.cpp, declared here
// for existing mac.h callers; see starcom/ccsds/frame_sublayer.h).
MacFifoSource macFifoSource(MacSession const& m) noexcept;  // table 6-14
[[nodiscard]] bool macHasSelectableFrame(MacSession const& m) noexcept;  // 211.0 6.3.2.3 / 6.6.5

// CCSDS 211.0-B-6 6.2.2.4 and table 6-14.
inline constexpr std::uint8_t kMacSs0 = 0;
inline constexpr std::uint8_t kMacSs1 = 1;
inline constexpr std::uint8_t kMacSs2 = 2;
inline constexpr std::uint8_t kMacSs3 = 3;
inline constexpr std::uint8_t kMacSs4 = 4;
inline constexpr std::uint8_t kMacSs5 = 5;
inline constexpr std::uint8_t kMacSs6 = 6;
inline constexpr std::uint8_t kMacSs7 = 7;

// CCSDS 211.0-B-6 6.2.3.1. X=5: both sides have no more data to send.
inline constexpr std::uint8_t kMacXNoMoreData = 5;
// CCSDS 211.0-B-6 6.2.3.2. Y=5: act upon the received remote COMM_CHANGE.
inline constexpr std::uint8_t kMacYActOnRccd = 5;

void macOnSetVrDirective(MacSession& m, std::uint8_t seq_ctrl_fsn) noexcept;
void macDriveSetVr(MacSession& m, Tick now) noexcept;  // 7.2.3.2
void macOnPlcw(MacSession& m, Plcw16 const& w, bool format_ok, Tick now) noexcept;

// 211.0-B-6 §5 Timing Services (DLL-30..32, DLL-52..64, DLL-98).
[[nodiscard]] bool macRequestTimeSample(MacSession& m, std::uint8_t sample_count) noexcept;
void macOnTimeSampleDirective(MacSession& m, std::uint8_t sample_count) noexcept;
void macSetContinuousTimeTag(MacSession& m, bool enable) noexcept;
[[nodiscard]] bool macTimeTaggingActive(MacSession const& m, bool egress) noexcept;
[[nodiscard]] bool macRecordEgressTimeTag(MacSession& m, std::uint64_t time_tag,
                                          std::uint8_t fsn, bool qos_expedited) noexcept;
[[nodiscard]] bool macRecordIngressTimeTag(MacSession& m, std::uint64_t time_tag,
                                           std::uint8_t fsn, bool qos_expedited) noexcept;
[[nodiscard]] bool macPollSentTimeTag(MacSession& m, MacTimeTag& out) noexcept;
[[nodiscard]] bool macPollReceiveTimeTag(MacSession& m, MacTimeTag& out) noexcept;
[[nodiscard]] bool macQueueTimeDistribution(MacSession& m, TimeDistSpdu const& td) noexcept;
[[nodiscard]] bool macOnTimeDistributionReceived(MacSession& m,
                                                 TimeDistSpdu const& td) noexcept;
[[nodiscard]] bool macLastRxTimeDistribution(MacSession const& m,
                                               TimeDistSpdu& out) noexcept;

// 211.0-B-6 §6.2.3.9..10, §6.3.3.1.7, §6.7.2 Source & Frame Validation (Track P1).
enum class FrameValidationStatus : std::uint8_t
{
  valid = 0,
  invalid_tfvn,
  invalid_dest_scid,
  invalid_source_scid,
};

void macSetReceivingScidBuffer(MacSession& m, Scid scid) noexcept;
void macSetTestSource(MacSession& m, bool enable) noexcept;
void macSetRemotePcid(MacSession& m, Pcid pcid) noexcept;
[[nodiscard]] FrameValidationStatus macValidateRxFrame(
    MacSession& m, V3Fields const& fields, std::size_t frame_octets = 0U) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_MAC_H_
