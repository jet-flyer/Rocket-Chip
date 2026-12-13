// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// AO byte pump. RC-owned. SX1276 stays in RC. No Starcom default pin map.
// Soak SCIDs are RC IDs, not a Starcom MIB.
// Air path is 211.0 §6 MAC (DUPLEX=half) + COP-P inside a send contact.
// The firmware drain uses pump_air_to_send: the MAC selects the output
// (211.0-B-6 4.1.3.3, table 6-14) and COP-P builds the unit it is asked for.

#ifndef ROCKETCHIP_STARCOM_BYTE_PUMP_H
#define ROCKETCHIP_STARCOM_BYTE_PUMP_H


#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/v3.h"
#include "starcom/result.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/telemetry_state.h"
#include "rocketchip/telemetry_encoder.h"
#include "starcom_adapt/cmd_sdu.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include "flight_director/mission_profile.h"
#include "starcom_adapt/prox/prox_config.h"
#include "rocketchip/radio_top_edge.h"

namespace rc::starcom_adapt {

// SX1276 FIFO is 255 octets. Consumer MTU, not a Starcom book cap.
inline constexpr std::size_t kAirMtu = 255;
// Maximum Version-3 Transfer Frame Data Field that fits inside one kAirMtu PLTU:
// 255 - 3 (ASM) - 5 (V-3 header) - 4 (CRC-32) = 243 octets (211.0-B-6 §4.4.2.1 b).
inline constexpr std::size_t kMaxAirSduBytes =
    kAirMtu - starcom::ccsds::kPltuAsmSize - starcom::ccsds::kV3HeaderSize -
    starcom::ccsds::kPltuCrcSize;
// Carrier_Only_Duration, Acquisition_Idle_Duration and Tail_Idle_Duration:
// parameters per CCSDS 211.0-B-6 6.2.4.3, 6.2.4.4 and 6.2.4.5. The value is
// a project choice.
inline constexpr starcom::ccsds::Tick kMacIdleTickMs = 10;
// Period of the AO_Radio and AO_Telemetry ticks: both run on every QF tick
// (100 Hz, src/diag/qf_tick.cpp kQfTickPeriodUs).
inline constexpr starcom::ccsds::Tick kAoTickMs = 10;
// Worst-case time the peer cannot hear after its last frame of a contact
// ends on air (its TX to RX turnaround): TxDone waits for the next AO_Radio
// tick, then S58 Tail_Idle_Duration with TRANSMIT on (211.1-B-4 Table 3-3),
// the S58 wait ends on an AO_Telemetry tick, and RX is armed on the next
// AO_Radio tick after TRANSMIT goes off.
inline constexpr starcom::ccsds::Tick kPeerDeafWindowMs =
    kAoTickMs + kMacIdleTickMs + kAoTickMs + kAoTickMs;
// Receiver preamble detect margin: 5 LoRa symbols at the slowest table preset.
// SX1276 datasheet, RegSymbTimeout: 4 symbols is the minimum time for the
// modem to acquire lock on a preamble; 5 is one above that.
inline constexpr std::uint32_t kPreambleDetectSymbols = 5;
constexpr std::uint32_t slowest_symbol_us() noexcept {
  std::uint32_t worst = 0;
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto& e = rc::kRadioConfigTable[i];
    const std::uint32_t us = ((1UL << e.sf) * 1000UL) / e.bw_khz;
    worst = (us > worst) ? us : worst;
  }
  return worst;
}
inline constexpr starcom::ccsds::Tick kPreambleDetectMs =
    static_cast<starcom::ccsds::Tick>(
        ((kPreambleDetectSymbols * slowest_symbol_us()) + 999U) / 1000U);
// Carrier_Only and Acquisition_Idle are defined in 211.0-B-6 6.2.4.3 and
// 6.2.4.4 (acquisition idle lets the receiver reach symbol sync and decoder
// lock). 210.0-G-2 3.3.6.3 (informative) says these durations regulate
// half-duplex turnarounds and their MIB values are chosen for the link, so
// this project sizes them to cover the peer deaf window plus preamble
// detect, rounded up to the tick: 40 + 6 (5 x 1.024 ms at SF7/125 kHz) = 46,
// so 10 + 40 = 50 ms. The book does not require this value.
inline constexpr starcom::ccsds::Tick kCarrierOnlyMs = kMacIdleTickMs;
inline constexpr starcom::ccsds::Tick kAcquisitionIdleMs =
    ((kPeerDeafWindowMs + kPreambleDetectMs - kCarrierOnlyMs + kAoTickMs - 1U) /
     kAoTickMs) * kAoTickMs;
static_assert(kCarrierOnlyMs + kAcquisitionIdleMs >=
                  kPeerDeafWindowMs + kPreambleDetectMs,
              "MAC lead-in shorter than the peer TX to RX turnaround");
// Slack added to Hail_Wait_Duration: parameter per CCSDS 211.0-B-6 6.2.4.11.
// The value is a project choice.
inline constexpr starcom::ccsds::Tick kHailWaitSlackMs = 20;
// Hail_Wait_Duration (211.0-B-6 6.2.4.11; Annex C: session static). One fixed
// value for every preset: the largest over the presets that fit their nav
// rate. Sized so that two vehicle frames can arrive before the hail is sent
// again, following the intent of 210.0-G-2 Annex C Lesson 3(b)
// (informative). Any valid frame completes the hail (211.0-B-6 6.2.4.12).
// Terms for one preset, in ms:
//   R                        nav interval, 1000 / nav_rate_hz
//   2 x (CO + AI + A69)      two vehicle frames, each with the full lead-in
//                            (the doubled lead-in is project margin) and the
//                            nav PLTU time on air
//   kPeerDeafWindowMs (40)   project value
//   kHailWaitSlackMs (20)    project value
// idx4 (125 kHz, 2 Hz): 500 + 2 x (10 + 40 + 129) + 40 + 20 = 918.
// Per-preset values are plan step 4.5.
constexpr starcom::ccsds::Tick hail_wait_for_preset_ms(
    rc::RadioConfigEntry const& e) noexcept {
  if (e.nav_rate_hz == 0U) {
    return 0U;
  }
  const starcom::ccsds::Tick nav_ms = 1000U / e.nav_rate_hz;
  const starcom::ccsds::Tick nav_air_ms =
      (rc::radio_config_nav_airtime_us(e.sf, e.bw_khz,
                                       rc::kRadioConfigNavPltuBytes) +
       999U) /
      1000U;
  return nav_ms + (2U * (kCarrierOnlyMs + kAcquisitionIdleMs + nav_air_ms)) +
         kPeerDeafWindowMs + kHailWaitSlackMs;
}
constexpr starcom::ccsds::Tick worst_hail_wait_ms() noexcept {
  starcom::ccsds::Tick worst = 0;
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto& e = rc::kRadioConfigTable[i];
    if (rc::radio_config_nav_fits_hz(e.bw_khz, e.nav_rate_hz, e.sf,
                                     rc::kRadioConfigNavPltuBytes)) {
      const starcom::ccsds::Tick t = hail_wait_for_preset_ms(e);
      worst = (t > worst) ? t : worst;
    }
  }
  return worst;
}
inline constexpr starcom::ccsds::Tick kHailWaitMs = worst_hail_wait_ms();
static_assert(kHailWaitMs == 918U,
              "Hail_Wait_Duration drifted from 918 ms (push 1 option B')");
// Drop_Carrier_Duration (CCSDS 211.0-B-6 6.2.1 Table 6-2 S80; Annex C DLL-172,
// Mandatory, session static) and Reconnect_Wait_Duration (Tables 6-7 E80/E81,
// 6-10 E83/E84) are computed in flight_mac_mib() from the active token cycle
// as (Maximum_Failed_Token_Passes + 1) * token_cycle (rulings J12, J13).
// Comm_Change_Lifetime as a repeat count. The value and its reasoning live in prox/prox_config.h with the other open
// half-duplex comm-change values.
inline constexpr std::uint8_t kCommChangeLifetime = prox::kCommChangeLifetime;

// Hail_Lifetime as a duration (project choice, W5). About 20 s: almost twice the
// S80 Reconnect_Wait_Duration (10.456 s). 0 would mean no abort; that is a project
// convention, not book text (211.0 6.2.4.14.2).
inline constexpr starcom::ccsds::Tick kHailLifetimeMs = 20000;
// Rocket Chip project decision (not a CCSDS 211.0-B-6 mandate):
// User-facing link loss-of-signal timeout lives in MissionProfile (seconds).
inline constexpr starcom::ccsds::Tick kLosTimeoutMs =
    static_cast<starcom::ccsds::Tick>(
        (rc::kDefaultRocketProfile.los_timeout_s * 1000.0F) + 0.5F);
static_assert(kLosTimeoutMs == 7000U,
              "Default rocket profile LOS_TIMEOUT_S drifted from 7.0 s");
// Rocket Chip project decision (not a CCSDS 211.0-B-6 mandate):
// Derive 211.0-B-6 Annex C Maximum_Failed_Token_Passes (Optional, no book default)
// from active LOS timeout and token cycle = ceil(los_timeout_ms / token_cycle_ms),
// clamped to [2, 255] so Comm_Change_Lifetime + 1 < Maximum_Failed_Token_Passes remains valid.
constexpr std::uint8_t derive_max_failed_token_passes(
    starcom::ccsds::Tick los_timeout_ms,
    starcom::ccsds::Tick token_cycle_ms) noexcept {
  if (token_cycle_ms == 0U || los_timeout_ms == 0U) {
    return 2U;
  }
  const starcom::ccsds::Tick turns =
      (los_timeout_ms + token_cycle_ms - 1U) / token_cycle_ms;
  if (turns < 2U) {
    return 2U;
  }
  if (turns > 255U) {
    return 255U;
  }
  return static_cast<std::uint8_t>(turns);
}
// Default LoRa token cycle in ms: carrier_loss (1983) + veh_recv (631) = 2614 ms.
inline constexpr starcom::ccsds::Tick kDefaultTokenCycleMs = 2614;
inline constexpr std::uint8_t kMaxFailedTokenPasses =
    derive_max_failed_token_passes(kLosTimeoutMs, kDefaultTokenCycleMs);
static_assert(kMaxFailedTokenPasses == 3U,
              "Derived Maximum_Failed_Token_Passes drifted from 3 turns at default cycle");
// Rocket Chip project decision (not a CCSDS 211.0-B-6 mandate):
// Comm_Change_Lifetime (repeats) + 1 (initial send) < Maximum_Failed_Token_Passes
// so COMM_CHANGE abort (PA1_S80 + Annex D #1) completes strictly before token-pass disconnect.
static_assert(static_cast<unsigned>(kCommChangeLifetime) + 1U <
                  static_cast<unsigned>(kMaxFailedTokenPasses),
              "Comm_Change_Lifetime + 1 must stay strictly below Maximum_Failed_Token_Passes");
// ASM 3 + Version-3 header 5 + 2-octet SPDU + CRC-32 4.
// CCSDS 211.2-B-3 3.2.3 and 3.2.5, and 211.0-B-6 3.2.1.
inline constexpr std::uint8_t kReportPltuBytes = 14;
inline constexpr starcom::ccsds::Apid kNavApid{0x001};
// RC kApidCmdAck (include/rocketchip/telemetry_encoder.h). TC=command, TM=ACK.
inline constexpr starcom::ccsds::Apid kCmdApid{0x003};
// 133.0-B-2 §4.1.3.4.3.4: Packet Sequence Count is continuous modulo 16384.
inline constexpr std::uint16_t kSpaceSeqMask = 0x3FFFU;
inline constexpr starcom::ccsds::Pcid kSoakPcid{0};
inline constexpr starcom::ccsds::PortId kSoakPort{1};

// One APID on this end. TX and RX are separate directions.
// 133.0-B-2 §4.1.3.4.3.3: counts are not shared across APIDs.
// pump_init does not clear these (§4.1.3.4.3.4).
struct SpaceSeqLane {
  std::uint16_t tx = 0;
  std::uint16_t rx_expect = 0;
  std::uint32_t rx_lost = 0;
};

// R-37 logs. How this side got its send turn (211.0-B-6 table 6-10):
// E49 token, E48 or E50 timer back-up, E30 hail, or table 6-11 E69.
enum class TurnCause : std::uint8_t {
  none = 0,
  token,
  timer_e48,
  timer_e50,
  hail,
  remote_comm_change,
};

// R-37 logs. Why a received COMM_CHANGE did not start E69 (table 6-11).
enum class CommChangeDrop : std::uint8_t {
  none = 0,
  not_s60_61, // table 6-11 E69 starts only in S60 or S61
};

// R-37 logs. A MAC turn event (211.0-B-6 table 6-10) or a state entry.
enum class TurnEvent : std::uint8_t {
  none = 0,  // the event is a COMM_CHANGE drop, not a turn event
  enter_s50,
  enter_s60,
  enter_s61,
  enter_s62,
  e44,  // Receive_Duration ended with carrier: stay in S60
  e45,  // Receive_Duration ended with carrier: stay in S61
  e48,  // Receive_Duration ended in S60 without carrier: take the turn
  e49,  // token received: take the turn
  e50,  // Receive_Duration ended in S61 or S62 without carrier: take the turn
  // R-63 bench logs, not turn events. They share the ring.
  s50_dwell,  // the board left S50 (any exit): dwell_ms, y and sd_ms are set
  plcw_tx,    // a PLCW was selected for output (coppBytesToSend, CoppOutput::plcw)
};

// R-37 logs. One pump event for the AO log, with the device time in ms.
// A drop has turn == none. The AO drains the ring in its poll loop.
struct PumpEvent {
  starcom::ccsds::Tick t = 0;
  TurnEvent turn = TurnEvent::none;
  starcom::ccsds::MacState state = starcom::ccsds::MacState::s1;
  CommChangeDrop why = CommChangeDrop::none;
  std::uint8_t idx = 0;       // catalog idx of the frame; kNoCatalogIdx: none
  std::uint8_t cmd_pos = 0;   // 1-based position of the SPDU in the frame
  std::uint8_t cmd_n = 0;     // SPDUs in the frame
  std::uint8_t cmd_type = 0;  // 211.0 directive type of the dropped SPDU
  std::uint32_t drop_n = 0;   // cc_drop_n after this drop
  std::uint32_t dwell_ms = 0;  // s50_dwell: time from the S50 entry to its exit
  std::uint8_t y = 0;          // s50_dwell: the last MAC Y seen while in S50
  std::uint32_t sd_ms = 0;     // s50_dwell: the session send_duration from the MIB
};

// Project choice: 16 events hold more than one contact cycle of turn events
// (about 6) and the 3 drops of one frame. The AO drains every tick.
inline constexpr std::uint8_t kPumpEventCap = 16;
inline constexpr std::uint8_t kNoCatalogIdx = 0xFF;

struct BytePump {
  starcom::ccsds::CoppEndpoint copp{};
  starcom::ccsds::MacSession mac{};
  starcom::ccsds::Scid local_scid{};
  starcom::ccsds::Scid remote_scid{};
  std::uint8_t pending_catalog_idx = 0;
  bool pending_catalog_valid = false;
  bool remote_apply_now = false;
  bool local_comm_change = false;
  // A local COMM_CHANGE pressed in S56 with Y=0. The book has no row that lets Y=1 leave S56 (E42 needs Y=0, E66 needs
  // Y=2), so the press is held here and given to the machine (E62) when S56 ends. See docs/plans/ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md.
  bool cc_held = false;
  std::uint8_t cc_held_idx = 0;
  bool air_heard = false;
  starcom::ccsds::Tick last_air_tick = 0;
  // 211.1-B-4 §3.2 CARRIER_ACQUIRED and SYMBOL_INLOCK_STATUS (item 3 phase 3.1, rows C2 to C4). Evidence comes from
  // the radio's receiver status polls (pump_note_modem_sample) and from each decoded frame (pump_handle_air). Carrier
  // loss is Tail_Idle_Duration with no evidence (C4), checked in pump_tick. phy.contact holds this contact's receive
  // counts; pump_init and pump_on_phy_applied end the contact and keep its counts in phy.last_contact.
  rc::radio_top::SignalTracker phy{};
  // W4: the receiver is off for our own transmit (radio_top::receiver_off_for_transmit of the MAC controls), as
  // the pump last followed it. While true, receiver evidence sets neither signal.
  bool rx_off_for_tx = false;
  // The one clock for phy: the latest time a caller gave (pump_tick, pump_note_modem_sample), never earlier. A decoded
  // frame carries no time of its own, so it is stamped with this, not with mac.last_now (one tick old).
  starcom::ccsds::Tick phy_now = 0;
  // 211.0 6.3.2.3: FIFO empty after PHY TxDone. Host tests empty at post.
  bool defer_spdu_fifo_empty = false;
  bool spdu_on_air = false;
  // APID 0x001 nav. APID 0x003 is this end only (vehicle ACK or station command).
  SpaceSeqLane seq_nav{};
  SpaceSeqLane seq_cmd{};
  // R-37 logs. The AO reads and clears the *_new flags.
  TurnCause turn_cause = TurnCause::none;
  bool cc_sent_new = false;  // a COMM_CHANGE P-frame left (E65 contact)
  starcom::ccsds::MacState cc_sent_state = starcom::ccsds::MacState::s1;
  TurnCause cc_sent_turn = TurnCause::none;
  std::uint16_t cc_sent_n = 0;  // E67 count at the send (Comm_Change_Lifetime)
  bool cc_drop_new = false;
  starcom::ccsds::MacState cc_drop_state = starcom::ccsds::MacState::s1;
  CommChangeDrop cc_drop_why = CommChangeDrop::none;
  std::uint32_t cc_drop_n = 0;
  // R-37 logs. pump_init does not clear the ring.
  std::array<PumpEvent, kPumpEventCap> ev{};
  std::uint8_t ev_head = 0;  // next event to read
  std::uint8_t ev_len = 0;
  std::uint32_t ev_lost = 0;  // events not kept because the ring was full
  starcom::ccsds::MacState ev_state = starcom::ccsds::MacState::s1;
  // R-63 S50 dwell log: the S50 entry seen by note_state, until its exit is logged.
  starcom::ccsds::Tick s50_enter_t = 0;
  std::uint8_t s50_y = 0;
  bool s50_open = false;
};

void pump_init(BytePump& p, starcom::ccsds::Scid local,
               starcom::ccsds::Scid remote) noexcept;
void pump_init_for_this_job(BytePump& p) noexcept;

starcom::ccsds::Result<std::size_t> pump_encode_pltu(
    std::span<std::byte> out, std::span<const std::byte> frame) noexcept;
starcom::ccsds::Result<std::size_t> pump_repeat_pltu(
    std::span<std::byte> out, std::span<const std::byte> octets) noexcept;
starcom::ccsds::Result<std::size_t> pump_encode_nav(
    BytePump& p, std::span<std::byte> out,
    const TelemetryState& telem) noexcept;

starcom::ccsds::Result<std::size_t> pump_pack_nav_packet(
    BytePump& p, std::span<std::byte> out, const TelemetryState& telem) noexcept;
starcom::ccsds::Result<std::size_t> pump_pack_cmd_packet(
    BytePump& p, std::span<std::byte> out, const CmdSduFields& f) noexcept;
starcom::ccsds::Result<std::size_t> pump_pack_ack_packet(
    BytePump& p, std::span<std::byte> out,
    const ccsds::CommandAckPayload& ack) noexcept;
// 133.0-B-2 §4.3.2: gap is (seq - expected) mod 16384, added to rx_lost.
void pump_note_rx_seq(BytePump& p, starcom::ccsds::Apid apid,
                      std::uint16_t seq_count) noexcept;

starcom::ccsds::Result<std::size_t> pump_submit_sdu(
    BytePump& p, std::span<const std::byte> packet, bool expedited) noexcept;
void pump_receive_bytes(BytePump& p, std::span<const std::byte> octets) noexcept;
void pump_handle_air(BytePump& p, std::span<const std::byte> octets) noexcept;
// 3.1 top edge: one receiver status poll from the radio, as a modem-neutral ModemSample (rows C2, C3). Carrier
// evidence sets CARRIER_ACQUIRED, lock evidence sets SYMBOL_INLOCK_STATUS (211.1-B-4 §3.2.3.3, §3.2.3.4). Its
// header and packet counts add to phy.contact.
void pump_note_modem_sample(BytePump& p, rc::radio_top::ModemSample const& s,
                            starcom::ccsds::Tick now) noexcept;
// 211.0-B-6 §7.3.3 (DLL-140): bind a direct I/O-sublayer delivery sink for
// FARM-P accepted U-frames (bypasses rx_q with no size/depth drops).
void pump_set_rx_sink(BytePump& p, starcom::ccsds::CoppRxSink sink,
                      void* ctx = nullptr) noexcept;
starcom::ccsds::Result<std::size_t> pump_take_sdu(
    BytePump& p, std::span<std::byte> out) noexcept;
void pump_tick(BytePump& p, starcom::ccsds::Tick now,
               bool tx_busy = false) noexcept;
// 211.0-B-6 §6.3.2.3 / §6.6.5: detect No_Frames_Pending when the Output FIFO
// is empty and no frame is selectable (after Persistence / MAC-queue exits).
void pump_check_no_frames_pending(BytePump& p, starcom::ccsds::Tick now,
                                  bool tx_busy = false) noexcept;
void pump_start_session(BytePump& p, bool caller,
                        starcom::ccsds::Tick now) noexcept;
// Power-on (211.0-B-6 Table 6-2 S80 / E84, rulings J12, J13). The responder starts in S2.
// The caller starts in S80 (transmitter off) for pump_reconnect_wait_ms(), then E84 hails.
void pump_power_on_session(BytePump& p, bool caller,
                           starcom::ccsds::Tick now) noexcept;
// W6. The radio now runs new settings (AO_Telemetry_on_radio_phy_applied). The session goes on: the MAC state,
// its MIB and the COP-P values (FARM-P and FOP-P) are kept. Ends the adapter's hop flags (as
// pump_cancel_comm_change) and the receive counts of the old settings (phy.last_contact).
void pump_on_phy_applied(BytePump& p) noexcept;
// Reconnect_Wait_Duration / Drop_Carrier_Duration, in ms: (Maximum_Failed_Token_Passes + 1)
// token cycles of the active windows (211.0-B-6 Table 6-2 S80, DLL-172, E83/E84).
starcom::ccsds::Tick pump_reconnect_wait_ms() noexcept;
// COP-P Synch_Timeout (211.0-B-6 7.2.2 i): two token cycles. See byte_pump.cpp.
starcom::ccsds::Tick pump_synch_timeout_ms() noexcept;
starcom::ccsds::Result<std::size_t> pump_air_to_send(
    BytePump& p, std::span<std::byte> out) noexcept;
void pump_spdu_air_complete(BytePump& p,
                            starcom::ccsds::Tick now) noexcept;
starcom::ccsds::MacPhy pump_mac_phy(BytePump const& p) noexcept;
// The four 211.1-B-4 §3.2 control variables for the radio (MODE, DUPLEX, TRANSMIT, MODULATION), read from the MAC
// at the call. Takes the pump, not a saved MacPhy, so a change in between (a session start, a COMM_CHANGE) is always seen.
rc::radio_top::Controls pump_radio_controls(BytePump const& p) noexcept;
starcom::ccsds::MacFifoSource pump_fifo_source(BytePump const& p) noexcept;
starcom::ccsds::MacNotify pump_poll_mac_notify(BytePump& p) noexcept;

// Catalog idx packed in SET PL EXTENSIONS (consumer LoRa, not 211.1).
starcom::ccsds::MacCommValue pump_comm_value_for_catalog(
    std::uint8_t idx) noexcept;
bool pump_catalog_fits(std::uint8_t idx) noexcept;
// False when idx does not fit, or when a change is already in progress (PA2,
// CONFORMANCE C8: Y != 0, or a press is already held). A press in S56 with Y=0
// is accepted and held until S56 ends (211.0 table 6-10 E42 leaves S56 only
// with Y=0, and E62 would set Y=1 there). Half duplex goes through the
// generated Prox machine (E62, E63, PA2).
bool pump_begin_comm_change(BytePump& p, std::uint8_t idx,
                            starcom::ccsds::Tick now,
                            bool tx_busy = false) noexcept;
// R-37: end a local hop after MacNotify::comm_change_failed. Clears the hop
// flags and loads the hail value again. The hail value is a project choice:
// 211.0 does not say which settings the caller keeps after the abort.
void pump_cancel_comm_change(BytePump& p) noexcept;
std::uint8_t pump_catalog_from_pl(
    starcom::ccsds::MacPlExt const& pl) noexcept;
// The catalog row of the session's Hailing_Channel / Hailing_Data_Rate setting, read from the hail value the MAC
// holds (MacSession::hail_cv). pump_init loads prox::kHailingCatalogIdx, the row of kDefaultRocketRadioConfig
// (ruling HC1, Nathan + Duke 2026-11-28). kNoCatalogIdx if no hail value is loaded.
std::uint8_t pump_hail_catalog_idx(BytePump const& p) noexcept;
// R-37 logs. Takes the oldest pump event. False when the ring is empty.
bool pump_take_event(BytePump& p, PumpEvent& out) noexcept;

}  // namespace rc::starcom_adapt

#endif  // ROCKETCHIP_STARCOM_BYTE_PUMP_H
