// Proximity-1 session control and its directive SPDUs.
// No state.
// The caller owns MacSession.
// Book: CCSDS 211.0-B-6 section 4.2 (MAC sublayer) and section 6 (state tables).

#ifndef STARCOM_CCSDS_MAC_H_
#define STARCOM_CCSDS_MAC_H_

#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/types.h"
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
  Tick plcw_repeat_interval = 0;
  Tick resync_waiting_period = 0;
  Tick resync_lifetime = 0;
  std::uint8_t maximum_failed_token_passes = 0;  // Annex C, Optional, no book default; 0 = unlimited
  // 211.0 6.2.4.10.2: Comm_Change_Lifetime "may be locally defined in terms
  // of a duration or a maximum number of times this activity is to be
  // repeated before the activity is aborted". Here: the number of repeats.
  // 0 = send once, no repeat.
  std::uint8_t comm_change_lifetime = 0;
  Scid local_scid{};
  Pcid local_pcid{};
};

struct MacPhy
{
  bool receive = false;
  bool transmit = false;
  bool modulation = false;
};

// Annex B directives: the 16-bit protocol objects inside a Type 1 SPDU data
// field (3.2.4.4.2, B1.1.2). 1.5.3: bit 0 is the first bit sent and, in a
// value, the most significant bit. So octet[0] holds book bits 0-7 and
// octet[1] bits 8-15, bit k of an octet at 0x80 >> k; a field of several bits
// holds its value MSB first; the Directive Type (bits 13-15) is the low three
// bits of octet[1]. The same numbering as encodeSetVr, encodePlcw and the
// SPDU header.
inline constexpr std::uint8_t kSetTxDirectiveType = 0x00;
inline constexpr std::uint8_t kSetControlDirectiveType = 0x01;
inline constexpr std::uint8_t kSetRxDirectiveType = 0x02;
inline constexpr std::uint8_t kSetPlExtDirectiveType = 0x06;
inline constexpr std::uint8_t kPhyEncodingBypass = 0x02;  // Annex B '10'
inline constexpr std::uint8_t kPhyModeProximity1 = 0x01;
inline constexpr std::size_t kMacQueueCap = 16;  // 16-bit directives; a hail is 4

// CCSDS 211.0-B-6 3.2.4. Every SPDU names its own format in book bit 0 (the
// first bit sent, 0x80 of its first octet): the SPDU Format ID.
// - '1' (3.2.4.2.1, 3.2.4.3.1, table 3-5): a 16-bit fixed-length SPDU. Bit 1
//   is the SPDU Type Identifier: '0' = PLCW (Type F1), '1' = reserved (F2).
// - '0' (3.2.4.2.2, 3.2.4.4.1, table 3-6): a variable-length SPDU. Its header
//   is one octet: bit 0 Format ID, bits 1-3 SPDU Type Identifier ('000' =
//   Type 1, directives and reports), bits 4-7 Data Field Length, the number
//   of octets in the data field (0-15, not length minus one). The data field
//   follows the header.
// 3.2.4.4.2 and B1.1.2: a Type 1 data field holds zero to seven 16-bit
// directives or reports, concatenated.
inline constexpr std::uint8_t kSpduFormatIdBit = 0x80U;     // book bit 0
inline constexpr std::uint8_t kSpduFixedTypeIdBit = 0x40U;  // book bit 1 (fixed)
inline constexpr std::uint8_t kSpduVarTypeShift = 4U;       // book bits 1-3 (variable)
inline constexpr std::uint8_t kSpduVarTypeMask = 0x07U;
inline constexpr std::uint8_t kSpduVarLengthMask = 0x0FU;   // book bits 4-7 (variable)
inline constexpr std::uint8_t kSpduType1 = 0x00U;           // '000'
inline constexpr std::size_t kSpduFixedOctets = 2U;
inline constexpr std::size_t kSpduObjectOctets = 2U;        // one directive or report
inline constexpr std::size_t kType1MaxDataOctets = 14U;     // seven 16-bit objects
// The most octets macCopySpdu writes: the queue plus one header octet for
// each Type 1 SPDU it needs.
inline constexpr std::size_t kMacSpduWireCap =
    kMacQueueCap + ((kMacQueueCap + kType1MaxDataOctets - 1U) / kType1MaxDataOctets);

// One SPDU read from a P-frame data field.
enum class SpduKind : std::uint8_t
{
  plcw,            // fixed, Type Identifier '0' (Type F1)
  fixed_reserved,  // fixed, Type Identifier '1' (Type F2, reserved)
  type1,           // variable, '000': directives and reports
  variable_other,  // variable, Type 2 to Type 8
};

struct SpduView
{
  SpduKind kind = SpduKind::plcw;
  // Fixed: both octets of the SPDU. Variable: the data field, header removed.
  std::span<const std::byte> body{};
};

struct MacPhyParams
{
  std::uint8_t mode = kPhyModeProximity1;  // bits 0-2; 001 = Prox-1
  std::uint8_t data_rate = 0;              // bits 3-6; 211.1 kb/s table, not LoRa
  std::uint8_t modulation = 1;             // bit 7; 1 = non-coherent PSK
  std::uint8_t encoding = kPhyEncodingBypass;  // bits 8-9
  std::uint8_t frequency = 0;              // bits 10-12; 211.1 Ch0-7, not enacted
};

struct MacControlParams
{
  std::uint8_t time_sample = 0;  // bits 0-5
  std::uint8_t duplex = 0;       // bits 6-8; 0 = no change, 2 = half
  bool rnmd = false;             // bit 11
  bool pass = false;             // bit 12 Token = Transmit
};

struct MacPlExt
{
  bool direction = false;        // bit 0
  bool freq_table = false;       // bit 1
  bool rate_table = false;       // bit 2
  std::uint8_t carrier_mod = 0;  // bits 3-4
  std::uint8_t data_mod = 0;     // bits 5-6
  std::uint8_t mode_select = 0;  // bits 7-8
  std::uint8_t scrambler = 0;    // bits 9-10
  bool diff_mark = false;        // bit 11
  bool rs_code = false;          // bit 12
};

// Hail / COMM_CHANGE working set. LoRa SF/BW live in PL EXTENSIONS at the
// consumer; this library only stores the 16-bit SPDUs.
struct MacCommValue
{
  MacPhyParams tx{};
  MacPhyParams rx{};
  MacPlExt pl_tx{};
  MacPlExt pl_rx{};
  bool has_pl_tx = false;
  bool has_pl_rx = false;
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
[[nodiscard]] Result<std::size_t> macCopySpdu(MacSession const& m, std::span<std::byte> out) noexcept;

void macTick(MacSession& m, Tick now) noexcept;
void macPostNotify(MacSession& m, MacNotify n) noexcept;
MacNotify macPollNotify(MacSession& m) noexcept;
MacPhy macPhy(MacSession const& m) noexcept;
MacFifoSource macFifoSource(MacSession const& m) noexcept;  // table 6-14
[[nodiscard]] bool macHasSelectableFrame(MacSession const& m) noexcept;  // 211.0 6.3.2.3 / 6.6.5

// Annex B1.5 SET V(R): type 011, spare 0, SEQ_CTRL_FSN.
inline constexpr std::uint8_t kSetVrDirectiveType = 0x03;

// CCSDS 211.0-B-6 B1.1.2: each directive is 16 bits. B1.2.1: bit 15 is the
// least significant bit, bit 0 the most significant (1.5.3).
inline constexpr std::uint32_t kDirectiveBits = 16U;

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

// CCSDS 211.0-B-6 B1.5.2. Directive Type is 3 bits. B1.5.3 spare bits are zero.
inline constexpr std::uint32_t kSpduTypeMask = 0x07U;
inline constexpr std::uint32_t kSetVrSpareMask = 0xF8U;

// CCSDS 211.0-B-6 figure B-1. Directive Type occupies bits 13, 14, and 15;
// bit 13 is its most significant bit (1.5.3). Width: kSpduTypeMask.
inline constexpr std::uint32_t kDirTypeMsb = 13U;

// CCSDS 211.0-B-6 figure B-1 and B1.2. SET TRANSMITTER / SET RECEIVER.
// A *Shift or *Bit name is the field's first book bit (its MSB); a *Mask
// name is the field's width.
inline constexpr std::uint32_t kPhyModeMask = 0x07U;
inline constexpr std::uint32_t kPhyRateMask = 0x0FU;
inline constexpr std::uint32_t kPhyModBit = 7U;
inline constexpr std::uint32_t kPhyFreqMask = 0x07U;
inline constexpr std::uint32_t kPhyFreqShift = 10U;

// CCSDS 211.0-B-6 figure B-1. SET CONTROL PARAMETERS.
inline constexpr std::uint32_t kCtrlTimeMask = 0x3FU;
inline constexpr std::uint32_t kCtrlDuplexMask = 0x07U;
inline constexpr std::uint32_t kCtrlDuplexShift = 6U;
inline constexpr std::uint32_t kCtrlRnmdBit = 11U;
inline constexpr std::uint32_t kCtrlPassBit = 12U;

// CCSDS 211.0-B-6 figure B-1. SET PL EXTENSIONS.
inline constexpr std::uint32_t kPlExtDataShift = 5U;
inline constexpr std::uint32_t kPlExtModeShift = 7U;
inline constexpr std::uint32_t kPlExtScramShift = 9U;
inline constexpr std::uint32_t kPlExtDiffBit = 11U;
inline constexpr std::uint32_t kPlExtRsBit = 12U;
[[nodiscard]] Result<std::size_t> encodeSetVr(std::span<std::byte> out, std::uint8_t seq_ctrl_fsn,
                                  Pcid pcid) noexcept;
[[nodiscard]] Result<std::uint8_t> decodeSetVr(std::span<const std::byte> octets, Pcid* pcid_out) noexcept;
[[nodiscard]] Result<std::size_t> encodeSetPhy(std::span<std::byte> out, MacPhyParams const& p,
                                  bool transmitter) noexcept;
[[nodiscard]] Result<MacPhyParams> decodeSetPhy(std::span<const std::byte> octets,
                                   bool* transmitter_out) noexcept;
[[nodiscard]] Result<std::size_t> encodeSetControl(std::span<std::byte> out,
                                      MacControlParams const& p) noexcept;
[[nodiscard]] Result<MacControlParams> decodeSetControl(std::span<const std::byte> octets) noexcept;
[[nodiscard]] Result<std::size_t> encodeSetPlExt(std::span<std::byte> out, MacPlExt const& p) noexcept;
[[nodiscard]] Result<MacPlExt> decodeSetPlExt(std::span<const std::byte> octets) noexcept;
std::uint8_t spduDirectiveType(std::span<const std::byte> octets) noexcept;
// 3.2.4: reads the SPDU that starts at data[pos] by its Format ID and moves pos
// past it. Error::truncated if the SPDU runs past the end of data.
[[nodiscard]] Result<SpduView> nextSpdu(std::span<const std::byte> data, std::size_t& pos) noexcept;
// 3.2.4.2.2 and 3.2.4.4.2: puts 16-bit directives behind Type 1 headers, seven
// at most in each SPDU. Returns the octets written (0 for no directives).
[[nodiscard]] Result<std::size_t> encodeType1Spdus(std::span<std::byte> out,
                                                   std::span<const std::byte> directives) noexcept;
void macOnSetVrDirective(MacSession& m, std::uint8_t seq_ctrl_fsn) noexcept;
void macDriveSetVr(MacSession& m, Tick now) noexcept;  // 7.2.3.2
void macOnPlcw(MacSession& m, Plcw16 const& w, bool format_ok, Tick now) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_MAC_H_
