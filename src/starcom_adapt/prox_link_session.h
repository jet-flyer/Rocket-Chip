// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Thin Rocket-Chip Proximity-1 session binding Starcom's MacSession,
// CoppEndpoint, SpacePacketEndpoint<4>, frame_sublayer, STARS prox_comm,
// and the focused RC adapter modules (bearer_timing, phy_signal_bridge,
// comm_catalog_map, starcom_diag_events).

#ifndef ROCKETCHIP_STARCOM_PROX_LINK_SESSION_H
#define ROCKETCHIP_STARCOM_PROX_LINK_SESSION_H

#include "rocketchip/radio_top_edge.h"
#include "rocketchip/command_ack.h"
#include "rocketchip/telemetry_state.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/frame_sublayer.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/ccsds/space_packet_service.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/v3.h"
#include "starcom/result.h"
#include "starcom_adapt/bearer_timing.h"
#include "starcom_adapt/comm_catalog_map.h"
#include "starcom_adapt/phy_signal_bridge.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include "starcom_adapt/starcom_diag_events.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace rc::starcom_adapt {

// Directional APIDs (CCSDS 133.0-B-2 §3.3.2.2, §4.1.3.3.4.2; Item 4 Step 4.4a / G-M1):
//   0x001 Nav TM, 0x002 reserved Diag TM, 0x003 Cmd TC, 0x006 CmdAck TM.
//   Legacy 0x004 retired; 0x005 parked.
inline constexpr starcom::ccsds::Apid kNavApid{0x001};
inline constexpr starcom::ccsds::Apid kDiagApid{0x002};
inline constexpr starcom::ccsds::Apid kCmdApid{0x003};
inline constexpr starcom::ccsds::Apid kCmdAckApid{0x006};
inline constexpr starcom::ccsds::Apid kCfdpApid{0x01F};
// 133.0-B-2 §4.1.3.4.3.4: Packet Sequence Count is continuous modulo 16384.
inline constexpr std::uint16_t kSpaceSeqMask = starcom::ccsds::kSpacePacketSeqMask;

// Bounded managed Space Packet endpoint capacity (Nav, Diag, Cmd, CmdAck, CFDP).
inline constexpr std::size_t kProxSpPathCap = 5U;

// 211.0-B-6 DLL-167 per-modem V-3 Maximum_Frame_Length (C5 / §4.3).
inline constexpr std::uint16_t kLoRaMaxFrameLength = 248U;
inline constexpr std::uint16_t kFskMaxFrameLength = 2048U;

struct ProxLinkSession {
  starcom::ccsds::CoppEndpoint copp{};
  starcom::ccsds::MacSession mac{};
  // 133.0-B-2 §3.4 / §4.1.3.4.3.4 (T1-F): bounded per-APID Space Packet endpoint.
  // pump_init preserves registered path sequence counters across sessions.
  starcom::ccsds::SpacePacketEndpoint<kProxSpPathCap> sp{};
  starcom::ccsds::Scid local_scid{};
  starcom::ccsds::Scid remote_scid{};
  std::uint8_t pending_catalog_idx = 0;
  bool pending_catalog_valid = false;
  CommCatalogSelection pending_selection{};
  bool remote_apply_now = false;
  bool local_comm_change = false;
  // Local COMM_CHANGE held while S56 with Y=0 finishes (released on pump_tick).
  bool cc_held = false;
  std::uint8_t cc_held_idx = 0;
  CommCatalogSelection cc_held_selection{};
  // §9.5 Station listen-before-hail state while waiting in S80.
  bool lbh_active = false;
  bool lbh_carrier_heard = false;
  starcom::ccsds::Tick lbh_deadline = 0;
  bool air_heard = false;
  starcom::ccsds::Tick last_air_tick = 0;
  // 211.1-B-4 §3.2 CARRIER_ACQUIRED and SYMBOL_INLOCK_STATUS tracker.
  rc::radio_top::SignalTracker phy{};
  bool rx_off_for_tx = false;
  starcom::ccsds::Tick phy_now = 0;
  // 211.0 6.3.2.3: FIFO empty after PHY TxDone. Host tests empty at post.
  bool defer_spdu_fifo_empty = false;
  bool spdu_on_air = false;
  // R-37 / R-63 diagnostic state (pump_init preserves the event ring).
  TurnCause turn_cause = TurnCause::none;
  bool cc_sent_new = false;
  starcom::ccsds::MacState cc_sent_state = starcom::ccsds::MacState::s1;
  TurnCause cc_sent_turn = TurnCause::none;
  std::uint16_t cc_sent_n = 0;
  bool cc_drop_new = false;
  starcom::ccsds::MacState cc_drop_state = starcom::ccsds::MacState::s1;
  CommChangeDrop cc_drop_why = CommChangeDrop::none;
  std::uint32_t cc_drop_n = 0;
  std::array<PumpEvent, kPumpEventCap> ev{};
  std::uint8_t ev_head = 0;
  std::uint8_t ev_len = 0;
  std::uint32_t ev_lost = 0;
  starcom::ccsds::MacState ev_state = starcom::ccsds::MacState::s1;
  starcom::ccsds::Tick s50_enter_t = 0;
  std::uint8_t s50_y = 0;
  bool s50_open = false;
};

// Compatibility alias for existing callers migrating from byte_pump.h.
using BytePump = ProxLinkSession;

void pump_init(ProxLinkSession& p, starcom::ccsds::Scid local,
               starcom::ccsds::Scid remote) noexcept;
void pump_init_for_this_job(ProxLinkSession& p) noexcept;

starcom::ccsds::Result<std::size_t> pump_encode_pltu(
    std::span<std::byte> out, std::span<const std::byte> frame) noexcept;
starcom::ccsds::Result<std::size_t> pump_repeat_pltu(
    std::span<std::byte> out, std::span<const std::byte> octets) noexcept;
starcom::ccsds::Result<std::size_t> pump_encode_nav(
    ProxLinkSession& p, std::span<std::byte> out,
    const TelemetryState& telem) noexcept;

starcom::ccsds::Result<std::size_t> pump_pack_nav_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const TelemetryState& telem) noexcept;
starcom::ccsds::Result<std::size_t> pump_pack_cmd_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const CmdSduFields& f) noexcept;
starcom::ccsds::Result<std::size_t> pump_pack_ack_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const ccsds::CommandAckPayload& ack) noexcept;
starcom::ccsds::Result<std::size_t> pump_pack_diag_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const DiagTmFields& diag) noexcept;

// 133.0-B-2 §4.3.2: track RX sequence continuity on p.sp for apid.
void pump_note_rx_seq(ProxLinkSession& p, starcom::ccsds::Apid apid,
                      std::uint16_t seq_count) noexcept;

starcom::ccsds::Result<std::size_t> pump_submit_sdu(
    ProxLinkSession& p, std::span<const std::byte> packet,
    bool expedited) noexcept;
void pump_receive_bytes(ProxLinkSession& p,
                        std::span<const std::byte> octets) noexcept;
void pump_handle_air(ProxLinkSession& p,
                     std::span<const std::byte> octets) noexcept;
void pump_note_modem_sample(ProxLinkSession& p,
                            rc::radio_top::ModemSample const& s,
                            starcom::ccsds::Tick now) noexcept;
// 211.0-B-6 §7.3.3 (DLL-140): bind a direct I/O-sublayer delivery sink for
// FARM-P accepted U-frames (bypasses rx_q with no size/depth drops).
void pump_set_rx_sink(ProxLinkSession& p, starcom::ccsds::CoppRxSink sink,
                      void* ctx = nullptr) noexcept;
starcom::ccsds::Result<std::size_t> pump_take_sdu(
    ProxLinkSession& p, std::span<std::byte> out) noexcept;
void pump_tick(ProxLinkSession& p, starcom::ccsds::Tick now,
               bool tx_busy = false) noexcept;
void pump_check_no_frames_pending(ProxLinkSession& p, starcom::ccsds::Tick now,
                                  bool tx_busy = false) noexcept;
void pump_start_session(ProxLinkSession& p, bool caller,
                        starcom::ccsds::Tick now) noexcept;
void pump_power_on_session(ProxLinkSession& p, bool caller,
                           starcom::ccsds::Tick now) noexcept;
// §9.5 Listen-Before-Hail: caller enters S80 and listens for listen_window_ms;
// quiet channel hails immediately, heard carrier completes full reconnect_wait.
void pump_power_on_listen_before_hail(
    ProxLinkSession& p, bool caller, starcom::ccsds::Tick now,
    starcom::ccsds::Tick listen_window_ms) noexcept;
void pump_on_phy_applied(ProxLinkSession& p) noexcept;
starcom::ccsds::Tick pump_reconnect_wait_ms() noexcept;
starcom::ccsds::Tick pump_synch_timeout_ms() noexcept;
starcom::ccsds::Result<std::size_t> pump_air_to_send(
    ProxLinkSession& p, std::span<std::byte> out) noexcept;
void pump_spdu_air_complete(ProxLinkSession& p,
                            starcom::ccsds::Tick now) noexcept;
starcom::ccsds::MacPhy pump_mac_phy(ProxLinkSession const& p) noexcept;
rc::radio_top::Controls pump_radio_controls(ProxLinkSession const& p) noexcept;
starcom::ccsds::MacFifoSource pump_fifo_source(ProxLinkSession const& p) noexcept;
starcom::ccsds::MacNotify pump_poll_mac_notify(ProxLinkSession& p) noexcept;

starcom::ccsds::MacCommValue pump_comm_value_for_catalog(
    std::uint8_t idx) noexcept;
bool pump_catalog_fits(std::uint8_t idx) noexcept;
bool pump_begin_comm_change(ProxLinkSession& p, std::uint8_t idx,
                            starcom::ccsds::Tick now,
                            bool tx_busy = false) noexcept;
bool pump_begin_fsk_comm_change(ProxLinkSession& p, std::uint8_t tx_fsk_idx,
                                std::uint8_t rx_fsk_idx,
                                starcom::ccsds::Tick now,
                                bool tx_busy = false) noexcept;
bool pump_begin_modem_comm_change(ProxLinkSession& p,
                                  CommCatalogSelection const& sel,
                                  starcom::ccsds::Tick now,
                                  bool tx_busy = false) noexcept;
void pump_cancel_comm_change(ProxLinkSession& p) noexcept;
std::uint8_t pump_catalog_from_pl(
    starcom::ccsds::MacPlExt const& pl) noexcept;
std::uint8_t pump_hail_catalog_idx(ProxLinkSession const& p) noexcept;
bool pump_set_max_frame_length(ProxLinkSession& p,
                               std::uint16_t max_len) noexcept;
std::uint16_t pump_max_frame_length(ProxLinkSession const& p) noexcept;
bool pump_record_egress_time_tag(ProxLinkSession& p, std::uint64_t time_tag,
                                 std::uint8_t fsn, bool qos_expedited) noexcept;
bool pump_record_ingress_time_tag(ProxLinkSession& p, std::uint64_t time_tag,
                                  std::uint8_t fsn, bool qos_expedited) noexcept;
bool pump_request_time_sample(ProxLinkSession& p,
                              std::uint8_t sample_count) noexcept;
bool pump_queue_time_distribution(
    ProxLinkSession& p, starcom::ccsds::TimeDistSpdu const& td) noexcept;
bool pump_take_event(ProxLinkSession& p, PumpEvent& out) noexcept;

}  // namespace rc::starcom_adapt

#endif  // ROCKETCHIP_STARCOM_PROX_LINK_SESSION_H
