// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project

#include "starcom_adapt/prox_link_session.h"

#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/host_build.h"
#include "rocketchip/job.h"
#include "starcom/error.h"
#include "starcom_adapt/prox/prox_comm.h"
#include "starcom_adapt/rc_sdu_codecs.h"

#include <tl/expected.hpp>

namespace rc::starcom_adapt {

namespace {

void ensure_sp_paths(ProxLinkSession& p) noexcept {
  // 133.0-B-2 §4.1.3.4.3.4: registerPath preserves existing counters.
  (void)p.sp.registerPath(kNavApid, starcom::ccsds::ServiceType::octet_string);
  (void)p.sp.registerPath(kDiagApid,
                          starcom::ccsds::ServiceType::octet_string);
  (void)p.sp.registerPath(kCmdApid, starcom::ccsds::ServiceType::octet_string);
  (void)p.sp.registerPath(kCmdAckApid,
                          starcom::ccsds::ServiceType::octet_string);
  (void)p.sp.registerPath(kCfdpApid, starcom::ccsds::ServiceType::octet_string);
}

void copy_user(std::span<std::byte> dst, const uint8_t* src,
               std::size_t n) noexcept {
  for (std::size_t i = 0; i < n; ++i) {
    dst[i] = std::byte{src[i]};
  }
}

void load_pending_selection(ProxLinkSession& p,
                            CommCatalogSelection const& sel) noexcept {
  p.pending_selection = sel;
  p.pending_catalog_idx = sel.tx_idx;
  p.pending_catalog_valid = true;
  starcom::ccsds::macLoadPendingCommValue(p.mac,
                                          comm_value_for_selection(sel));
}

bool selection_valid_for_comm_change(CommCatalogSelection const& sel) noexcept {
  if (sel.is_fsk) {
    return fsk_rate_pair_valid(sel.tx_idx, sel.rx_idx, true);
  }
  return catalog_idx_fits_nav_rate(sel.tx_idx);
}

bool dispatch_local_comm_change(ProxLinkSession& p,
                                CommCatalogSelection const& sel,
                                starcom::ccsds::Tick now) noexcept {
  const auto r = proxLocalCommChange(p.mac, comm_value_for_selection(sel));
  if (!r.routed) {
    load_pending_selection(p, sel);
    starcom::ccsds::macLocalCommChange(p.mac, now);
    return true;
  }
  if (r.refused) {
    return false;
  }
  p.pending_selection = sel;
  p.pending_catalog_idx = sel.tx_idx;
  p.pending_catalog_valid = true;
  return true;
}

void release_held_comm_change(ProxLinkSession& p, starcom::ccsds::Tick now,
                              bool tx_busy) noexcept {
  p.cc_held = false;
  if (!dispatch_local_comm_change(p, p.cc_held_selection, now)) {
    p.local_comm_change = false;
    return;
  }
  pump_check_no_frames_pending(p, now, tx_busy);
}

void clear_lbh(ProxLinkSession& p) noexcept {
  p.lbh_active = false;
  p.lbh_carrier_heard = false;
  p.lbh_deadline = 0U;
}

void update_lbh_tick(ProxLinkSession& p, starcom::ccsds::Tick now) noexcept {
  if (!p.lbh_active) {
    return;
  }
  if (p.mac.state != starcom::ccsds::MacState::s80) {
    p.lbh_active = false;
    return;
  }
  if (now < p.lbh_deadline) {
    return;
  }
  p.lbh_active = false;
  if (!p.lbh_carrier_heard) {
    pump_start_session(p, true, now);
  }
}

DiagRingRef ring_ref(ProxLinkSession& p) noexcept {
  return DiagRingRef{p.ev, p.ev_head, p.ev_len, p.ev_lost};
}

void note_state(ProxLinkSession& p) noexcept {
  phy_bridge_follow_transmit(p.phy, p.rx_off_for_tx, p.phy_now, p.mac);
  const DiagStateRef st{p.ev_state, p.s50_enter_t, p.s50_y, p.s50_open};
  diag_note_state(ring_ref(p), st, p.mac);
}

void note_comm_change_drop(ProxLinkSession& p, CommChangeDrop why,
                           SpduPos const& at) noexcept {
  p.cc_drop_new = true;
  p.cc_drop_state = p.mac.state;
  p.cc_drop_why = why;
  ++p.cc_drop_n;
  PumpEvent e{};
  e.t = p.mac.last_now;
  e.state = p.mac.state;
  e.why = why;
  e.idx = at.idx;
  e.cmd_pos = at.pos;
  e.cmd_n = at.n;
  e.cmd_type = at.type;
  e.drop_n = p.cc_drop_n;
  diag_push_event(ring_ref(p), e);
}

enum class DirectiveRole : std::uint8_t {
  hail,           // S2 Waiting for Hail, MODE connecting-L: table 6-10 E30
  comm_change,    // S60 or S61, MODE active: table 6-11 E69
  not_listening,  // S50 to S52: this end holds the send turn
  none,           // any other state, including a hail sender (MODE connecting-T)
};

DirectiveRole classify_directive(ProxLinkSession const& p) noexcept {
  using starcom::ccsds::MacState;
  if (p.mac.mode == starcom::ccsds::MacMode::connecting_t) {
    return DirectiveRole::none;
  }
  switch (p.mac.state) {
    case MacState::s2:
      return DirectiveRole::hail;
    case MacState::s60:
    case MacState::s61:
      return DirectiveRole::comm_change;
    case MacState::s50:
    case MacState::s51:
    case MacState::s52:
      return DirectiveRole::not_listening;
    default:
      return DirectiveRole::none;
  }
}

void on_comm_change_spdu(ProxLinkSession& p, starcom::ccsds::Tick now,
                         CommCatalogSelection const* sel,
                         SpduPos const& at, bool& state_accepted) noexcept {
  if (state_accepted) {
    return;
  }
  switch (classify_directive(p)) {
    case DirectiveRole::hail:
      starcom::ccsds::macOnHailReceived(p.mac, now);
      state_accepted = true;
      break;
    case DirectiveRole::comm_change:
      if (sel != nullptr) {
        load_pending_selection(p, *sel);
      }
      starcom::ccsds::macOnRemoteCommChange(p.mac, now);
      if (p.mac.state == starcom::ccsds::MacState::s51) {
        p.turn_cause = TurnCause::remote_comm_change;
      }
      p.remote_apply_now = p.pending_catalog_valid;
      state_accepted = true;
      break;
    case DirectiveRole::not_listening:
      note_comm_change_drop(p, CommChangeDrop::not_s60_61, at);
      break;
    case DirectiveRole::none:
      break;
  }
}

void dispatch_set_control(ProxLinkSession& p, std::span<const std::byte> chunk,
                          starcom::ccsds::Tick now, bool& consumed) noexcept {
  const auto ctl = starcom::ccsds::decodeSetControl(chunk);
  if (!ctl) {
    return;
  }
  consumed = true;
  if (ctl->time_sample > 0U) {
    starcom::ccsds::macOnTimeSampleDirective(p.mac, ctl->time_sample);
  }
  if (ctl->pass) {
    // Table 6-10 E47 before E49. Other directives still see S62.
    phy_bridge_note_frame_evidence(p.phy, p.rx_off_for_tx, p.phy_now, p.mac);
    const auto before = p.mac.state;
    starcom::ccsds::macOnToken(p.mac, now);
    if (before != p.mac.state &&
        p.mac.state == starcom::ccsds::MacState::s51) {
      p.turn_cause = TurnCause::token;
      diag_push_turn(ring_ref(p), p.mac, TurnEvent::e49);
    }
  }
  if (ctl->rnmd) {
    starcom::ccsds::macOnRnmd(p.mac, now);
  }
}

bool dispatch_p_frame_spdu(ProxLinkSession& p, std::span<const std::byte> data,
                           starcom::ccsds::Tick now) noexcept {
  bool consumed = false;
  bool state_accepted = false;
  const auto fd = starcom::ccsds::extractType1Directives(data);
  CommCatalogSelection decoded_sel{};
  const bool has_sel = decode_comm_directives(fd, decoded_sel);
  const CommCatalogSelection* sel_ptr = has_sel ? &decoded_sel : nullptr;
  SpduPos at{};
  at.idx = has_sel ? decoded_sel.tx_idx : kNoCatalogIdx;
  at.n = static_cast<std::uint8_t>(fd.n);
  for (std::size_t i = 0; i < fd.n; ++i) {
    const auto chunk = fd.d[i];
    const auto type = starcom::ccsds::spduDirectiveType(chunk);
    at.pos = static_cast<std::uint8_t>(i + 1U);
    at.type = type;
    if (type == starcom::ccsds::kSetPlExtDirectiveType) {
      const auto pl = starcom::ccsds::decodeSetPlExt(chunk);
      if (pl) {
        consumed = true;
        on_comm_change_spdu(p, now, sel_ptr, at, state_accepted);
      }
    } else if (type == starcom::ccsds::kSetTxDirectiveType ||
               type == starcom::ccsds::kSetRxDirectiveType) {
      bool is_tx = false;
      if (starcom::ccsds::decodeSetPhy(chunk, &is_tx)) {
        consumed = true;
        on_comm_change_spdu(p, now, sel_ptr, at, state_accepted);
      }
    } else if (type == starcom::ccsds::kSetControlDirectiveType) {
      dispatch_set_control(p, chunk, now, consumed);
    } else {
      /* no action: directive type is not SET PL, SET TX, SET RX, or SET CONTROL */
    }
  }
  std::size_t pos = 0U;
  while (pos < data.size()) {
    const auto view = starcom::ccsds::nextSpdu(data, pos);
    if (!view) {
      break;
    }
    if (view->kind == starcom::ccsds::SpduKind::type2) {
      const auto td = starcom::ccsds::decodeType2TimeDistBody(view->body);
      if (td && starcom::ccsds::macOnTimeDistributionReceived(p.mac, *td)) {
        consumed = true;
      }
    }
  }
  return consumed;
}

void handle_air_frame(ProxLinkSession& p,
                      std::span<const std::byte> octets) noexcept {
  if (p.mac.state == starcom::ccsds::MacState::s80) {
    return;  // 211.0-B-6 Table 6-2 S80 Reconnect: ignore dying-session frames
  }
  const auto rx = starcom::ccsds::decodeFrameSublayerRx(octets);
  if (!rx) {
    starcom::ccsds::coppReceiveBytes(p.copp, octets);
    return;
  }
  if (starcom::ccsds::macValidateRxFrame(p.mac, rx->v3.fields,
                                         rx->pltu.frame.size()) !=
      starcom::ccsds::FrameValidationStatus::valid) {
    return;
  }
  const auto now = p.mac.last_now;
  p.air_heard = true;
  p.last_air_tick = now;
  bool valid_handled = false;
  if (p.mac.y == 3 && (p.mac.state == starcom::ccsds::MacState::s61 ||
                       p.mac.state == starcom::ccsds::MacState::s62)) {
    phy_bridge_note_frame_evidence(p.phy, p.rx_off_for_tx, p.phy_now, p.mac);
    starcom::ccsds::macOnValidFrame(p.mac, now);
    valid_handled = true;
  }
  if (rx->v3.fields.p_frame && !rx->v3.data.empty()) {
    const bool s2_hail = (p.mac.state == starcom::ccsds::MacState::s2);
    if (s2_hail || rx->is_mac_spdu) {
      phy_bridge_note_frame_evidence(p.phy, p.rx_off_for_tx, p.phy_now, p.mac);
      if (dispatch_p_frame_spdu(p, rx->v3.data, now)) {
        const auto st = p.mac.state;
        const bool session_rx = (st == starcom::ccsds::MacState::s60 ||
                                 st == starcom::ccsds::MacState::s61);
        if (!valid_handled &&
            (session_rx || st == starcom::ccsds::MacState::s36)) {
          starcom::ccsds::macOnValidFrame(p.mac, now);
        }
        return;
      }
    }
  }
  if (!valid_handled) {
    starcom::ccsds::macOnValidFrame(p.mac, now);
  }
  phy_bridge_note_frame_evidence(p.phy, p.rx_off_for_tx, p.phy_now, p.mac);
  starcom::ccsds::coppReceiveBytes(p.copp, octets);
}

void finish_copp_air_send(ProxLinkSession& p,
                          starcom::ccsds::Result<std::size_t> n) noexcept {
  if (!n.has_value() || *n == 0U) {
    return;
  }
  p.mac.fifo_empty = false;
  if (!p.defer_spdu_fifo_empty) {
    p.mac.fifo_empty = true;
    pump_check_no_frames_pending(p, p.mac.last_now, false);
  }
}

starcom::ccsds::Result<std::size_t> send_queued_spdu(
    ProxLinkSession& p, std::span<std::byte> out) noexcept {
  if (p.spdu_on_air) {
    return std::size_t{0};
  }
  std::array<std::byte, starcom::ccsds::kMacSpduWireCap> spdu{};
  const auto n = starcom::ccsds::macCopySpdu(p.mac, spdu);
  if (!n || *n == 0U) {
    return std::size_t{0};
  }
  // 4.1.3.3 note 3: a MAC-queue frame sets U-frame_last_sent true.
  p.copp.sys.u_frame_last_sent = true;
  const auto pltu = starcom::ccsds::encodeMacPFramePltu(
      out, p.copp, std::span<const std::byte>(spdu.data(), *n));
  if (pltu && *pltu > 0U) {
    p.mac.fifo_empty = false;
    if (p.mac.y == 2) {
      p.cc_sent_new = true;
      p.cc_sent_state = p.mac.state;
      p.cc_sent_turn = p.turn_cause;
      p.cc_sent_n = p.mac.comm_change_sends;
    }
    p.spdu_on_air = true;
    if (!p.defer_spdu_fifo_empty) {
      p.spdu_on_air = false;
      starcom::ccsds::macOnFifoEmpty(p.mac, p.mac.last_now);
    }
  }
  return pltu;
}

starcom::ccsds::Result<std::size_t> air_to_send(
    ProxLinkSession& p, std::span<std::byte> out) noexcept {
  p.copp.fop.last_send_kind = starcom::ccsds::FopPSend::none;
  starcom::ccsds::frameSublayerSyncSduPending(p.mac, p.copp);
  const auto phy = starcom::ccsds::macPhy(p.mac);
  const auto src = starcom::ccsds::macFifoSource(p.mac);
  if (src == starcom::ccsds::MacFifoSource::spdu) {
    return send_queued_spdu(p, out);
  }
  if (starcom::ccsds::frameSublayerCoppBlocked(p.mac, phy, src)) {
    return std::size_t{0};
  }
  if (src == starcom::ccsds::MacFifoSource::plcw) {
    const std::uint32_t plcw_before = starcom::ccsds::coppPlcwTxCount(p.copp);
    const auto n = starcom::ccsds::coppBytesToSend(
        p.copp, out, starcom::ccsds::CoppOutput::plcw);
    if (starcom::ccsds::coppPlcwTxCount(p.copp) != plcw_before) {
      diag_push_turn(ring_ref(p), p.mac, TurnEvent::plcw_tx);
    }
    starcom::ccsds::macApplyPlcwTimerReload(p.mac);
    finish_copp_air_send(p, n);
    return n;
  }
  if (src == starcom::ccsds::MacFifoSource::sdu) {
    const auto n = starcom::ccsds::coppBytesToSend(
        p.copp, out, starcom::ccsds::CoppOutput::u_frame);
    finish_copp_air_send(p, n);
    return n;
  }
  return std::size_t{0};
}

}  // namespace

void pump_init(ProxLinkSession& p, starcom::ccsds::Scid local,
               starcom::ccsds::Scid remote) noexcept {
  ensure_sp_paths(p);
  p.local_scid = local;
  p.remote_scid = remote;
  p.pending_catalog_valid = false;
  p.pending_selection = CommCatalogSelection{};
  p.remote_apply_now = false;
  p.local_comm_change = false;
  p.cc_held = false;
  p.cc_held_selection = CommCatalogSelection{};
  clear_lbh(p);
  p.air_heard = false;
  p.last_air_tick = 0;
  p.rx_off_for_tx = false;
  rc::radio_top::tracker_close_contact(p.phy);
  p.defer_spdu_fifo_empty = false;
  p.spdu_on_air = false;
  p.turn_cause = TurnCause::none;
  p.cc_sent_new = false;
  p.cc_drop_new = false;
  starcom::ccsds::CoppMib mib{};
  mib.transmission_window = 4;
  mib.synch_timeout = pump_synch_timeout_ms();
  mib.resync_local = true;
  mib.maximum_packet_size = 0U;
  const std::uint32_t retransmit_n = p.copp.retransmit_n;
  const std::uint32_t sync_loss_n = p.copp.sync_loss_n;
  const std::uint32_t plcw_tx_n = p.copp.plcw_tx_n;
  starcom::ccsds::coppInit(p.copp, mib, kSoakPcid, local, remote, kSoakPort);
  p.copp.retransmit_n = retransmit_n;
  p.copp.sync_loss_n = sync_loss_n;
  p.copp.plcw_tx_n = plcw_tx_n;
  auto mac_mib = flight_mac_mib(local);
  mac_mib.remote_scid = remote;
  starcom::ccsds::macInit(p.mac, mac_mib,
                          starcom::ccsds::MacDuplex::half, &p.copp);
  proxBindMacChart(p.mac);
  starcom::ccsds::macLoadHailCommValue(
      p.mac, comm_value_for_catalog_idx(prox::kHailingCatalogIdx));
  (void)pump_set_max_frame_length(p, kLoRaMaxFrameLength);
  p.ev_state = p.mac.state;
  p.s50_open = false;
}

void pump_init_for_this_job(ProxLinkSession& p) noexcept {
  if constexpr (job::kRole == job::DeviceRole::kStation) {
    pump_init(p, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
  } else {
    pump_init(p, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
  }
  if constexpr (!rc::kHostTest) {
    p.defer_spdu_fifo_empty = true;
  }
}

starcom::ccsds::Result<std::size_t> pump_encode_pltu(
    std::span<std::byte> out, std::span<const std::byte> frame) noexcept {
  return starcom::ccsds::encodePltu(out, frame);
}

starcom::ccsds::Result<std::size_t> pump_repeat_pltu(
    std::span<std::byte> out, std::span<const std::byte> octets) noexcept {
  return starcom::ccsds::repeatPltu(out, octets);
}

void pump_note_rx_seq(ProxLinkSession& p, starcom::ccsds::Apid apid,
                      std::uint16_t seq_count) noexcept {
  ensure_sp_paths(p);
  (void)p.sp.noteRxSeq(apid, seq_count);
}

starcom::ccsds::Result<std::size_t> pump_pack_nav_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const TelemetryState& telem) noexcept {
  ensure_sp_paths(p);
  uint8_t user[kNavSduUserBytes] = {};
  if (pack_nav_sdu_user(user, sizeof(user), telem) != kNavSduUserBytes) {
    return starcom::ccsds::Result<std::size_t>{
        tl::unexpect, starcom::ccsds::Error::buffer_too_small};
  }
  std::array<std::byte, kNavSduUserBytes> user_b{};
  copy_user(user_b, user, user_b.size());
  starcom::ccsds::OctetStringRequest req{};
  req.octets = user_b;
  req.apid = kNavApid;
  req.secondary_header = true;  // 6-byte CUC Level 2 (4,2) secondary header
  req.telecommand = false;
  return p.sp.octetStringRequest(out, req);
}

starcom::ccsds::Result<std::size_t> pump_pack_cmd_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const CmdSduFields& f) noexcept {
  ensure_sp_paths(p);
  uint8_t user[kCmdSduUserBytes] = {};
  if (pack_cmd_sdu_user(user, sizeof(user), f) != kCmdSduUserBytes) {
    return starcom::ccsds::Result<std::size_t>{
        tl::unexpect, starcom::ccsds::Error::buffer_too_small};
  }
  std::array<std::byte, kCmdSduUserBytes> user_b{};
  copy_user(user_b, user, user_b.size());
  starcom::ccsds::OctetStringRequest req{};
  req.octets = user_b;
  req.apid = kCmdApid;
  req.secondary_header = false;
  req.telecommand = true;
  return p.sp.octetStringRequest(out, req);
}

starcom::ccsds::Result<std::size_t> pump_pack_ack_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const ccsds::CommandAckPayload& ack) noexcept {
  ensure_sp_paths(p);
  uint8_t user[kAckSduMaxUserBytes] = {};
  const uint8_t n = pack_ack_sdu_user(user, sizeof(user), ack);
  if (n == 0U) {
    return starcom::ccsds::Result<std::size_t>{
        tl::unexpect, starcom::ccsds::Error::buffer_too_small};
  }
  std::array<std::byte, kAckSduMaxUserBytes> user_b{};
  copy_user(user_b, user, n);
  starcom::ccsds::OctetStringRequest req{};
  req.octets = std::span<const std::byte>(user_b.data(), n);
  req.apid = kCmdAckApid;
  req.secondary_header = false;
  req.telecommand = false;
  return p.sp.octetStringRequest(out, req);
}

starcom::ccsds::Result<std::size_t> pump_pack_diag_packet(
    ProxLinkSession& p, std::span<std::byte> out,
    const DiagTmFields& diag) noexcept {
  ensure_sp_paths(p);
  uint8_t user[kDiagSduUserBytes] = {};
  if (pack_diag_sdu_user(user, sizeof(user), diag) != kDiagSduUserBytes) {
    return starcom::ccsds::Result<std::size_t>{
        tl::unexpect, starcom::ccsds::Error::buffer_too_small};
  }
  std::array<std::byte, kDiagSduUserBytes> user_b{};
  copy_user(user_b, user, user_b.size());
  starcom::ccsds::OctetStringRequest req{};
  req.octets = user_b;
  req.apid = kDiagApid;
  req.secondary_header = true;  // 6-byte CUC Level 2 (4,2) secondary header
  req.telecommand = false;
  return p.sp.octetStringRequest(out, req);
}

starcom::ccsds::Result<std::size_t> pump_encode_nav(
    ProxLinkSession& p, std::span<std::byte> out,
    const TelemetryState& telem) noexcept {
  std::array<std::byte, 6U + kNavSduUserBytes> packet{};
  const auto pn = pump_pack_nav_packet(p, packet, telem);
  if (!pn) {
    return pn;
  }
  starcom::ccsds::V3Fields v3{};
  v3.scid = p.local_scid;
  std::array<std::byte, 5U + 6U + kNavSduUserBytes> frame{};
  const auto fn = starcom::ccsds::encodeV3(
      frame, v3, std::span<const std::byte>(packet.data(), *pn));
  if (!fn) {
    return fn;
  }
  return starcom::ccsds::encodePltu(
      out, std::span<const std::byte>(frame.data(), *fn));
}

starcom::ccsds::Result<std::size_t> pump_submit_sdu(
    ProxLinkSession& p, std::span<const std::byte> packet,
    bool expedited) noexcept {
  return starcom::ccsds::coppSubmitSdu(p.copp, packet, expedited);
}

void pump_receive_bytes(ProxLinkSession& p,
                        std::span<const std::byte> octets) noexcept {
  starcom::ccsds::coppReceiveBytes(p.copp, octets);
}

void pump_handle_air(ProxLinkSession& p,
                     std::span<const std::byte> octets) noexcept {
  handle_air_frame(p, octets);
  note_state(p);
}

void pump_note_modem_sample(ProxLinkSession& p,
                            rc::radio_top::ModemSample const& s,
                            starcom::ccsds::Tick now) noexcept {
  const auto t = phy_bridge_advance_clock(p.phy_now, now);
  phy_bridge_note_evidence(p.phy, p.rx_off_for_tx, p.phy_now, p.mac, s, t);
  if (p.lbh_active && p.mac.carrier_acquired) {
    p.lbh_carrier_heard = true;
  }
  note_state(p);
}

void pump_cancel_comm_change(ProxLinkSession& p) noexcept {
  p.local_comm_change = false;
  p.cc_held = false;
  p.remote_apply_now = false;
  p.pending_catalog_valid = false;
  p.pending_selection = CommCatalogSelection{};
  if (p.mac.hail_cv.has_pl_tx && pl_ext_is_fsk(p.mac.hail_cv.pl_tx)) {
    starcom::ccsds::macLoadHailCommValue(p.mac, p.mac.hail_cv);
    return;
  }
  starcom::ccsds::macLoadHailCommValue(
      p.mac, comm_value_for_catalog_idx(pump_hail_catalog_idx(p)));
}

void pump_set_rx_sink(ProxLinkSession& p, starcom::ccsds::CoppRxSink sink,
                      void* ctx) noexcept {
  starcom::ccsds::coppSetRxSink(p.copp, sink, ctx);
}

starcom::ccsds::Result<std::size_t> pump_take_sdu(
    ProxLinkSession& p, std::span<std::byte> out) noexcept {
  return starcom::ccsds::coppTakeSdu(p.copp, out);
}

void pump_check_no_frames_pending(ProxLinkSession& p, starcom::ccsds::Tick now,
                                  bool tx_busy) noexcept {
  if (starcom::ccsds::frameSublayerCheckNoFramesPending(
          p.mac, p.copp, now, tx_busy || p.spdu_on_air)) {
    note_state(p);
  }
}

void pump_tick(ProxLinkSession& p, starcom::ccsds::Tick now,
               bool tx_busy) noexcept {
  if (phy_bridge_tick(p.phy, p.phy_now, p.mac, now)) {
    p.air_heard = false;
  }
  const auto before = p.mac.state;
  const auto notify_before = p.mac.notify;
  starcom::ccsds::macTick(p.mac, now);
  diag_note_tick_turn(ring_ref(p), p.turn_cause, p.mac, before, notify_before);
  update_lbh_tick(p, now);
  note_state(p);
  if (p.mac.resync_abort) {
    starcom::ccsds::coppInitialize(p.copp);
    p.mac.resync_abort = false;
  }
  pump_check_no_frames_pending(p, now, tx_busy);
  if (p.cc_held && p.mac.state != starcom::ccsds::MacState::s56) {
    release_held_comm_change(p, now, tx_busy);
  }
  note_state(p);
}

starcom::ccsds::Tick pump_reconnect_wait_ms() noexcept {
  return kLoraMacWindows.reconnect_wait;
}

starcom::ccsds::Tick pump_synch_timeout_ms() noexcept {
  return kLoraMacWindows.synch_timeout;
}

void pump_power_on_session(ProxLinkSession& p, bool caller,
                           starcom::ccsds::Tick now) noexcept {
  clear_lbh(p);
  if (!caller) {
    pump_start_session(p, false, now);
    return;
  }
  p.local_comm_change = false;
  p.cc_held = false;
  p.remote_apply_now = false;
  starcom::ccsds::macStartReconnect(p.mac, now);
  note_state(p);
}

void pump_power_on_listen_before_hail(
    ProxLinkSession& p, bool caller, starcom::ccsds::Tick now,
    starcom::ccsds::Tick listen_window_ms) noexcept {
  if (!caller) {
    pump_start_session(p, false, now);
    return;
  }
  pump_power_on_session(p, true, now);
  if (listen_window_ms > 0U) {
    p.lbh_active = true;
    p.lbh_carrier_heard = false;
    p.lbh_deadline = now + listen_window_ms;
  }
}

void pump_on_phy_applied(ProxLinkSession& p) noexcept {
  pump_cancel_comm_change(p);
  rc::radio_top::tracker_roll_contact(p.phy);
}

void pump_start_session(ProxLinkSession& p, bool caller,
                        starcom::ccsds::Tick now) noexcept {
  clear_lbh(p);
  p.local_comm_change = false;
  p.cc_held = false;
  p.remote_apply_now = false;
  starcom::ccsds::macSetMode(p.mac, starcom::ccsds::MacMode::inactive, now);
  starcom::ccsds::macSetMode(
      p.mac,
      caller ? starcom::ccsds::MacMode::connecting_t
             : starcom::ccsds::MacMode::connecting_l,
      now);
  note_state(p);
}

starcom::ccsds::Result<std::size_t> pump_air_to_send(
    ProxLinkSession& p, std::span<std::byte> out) noexcept {
  const auto r = air_to_send(p, out);
  note_state(p);
  return r;
}

void pump_spdu_air_complete(ProxLinkSession& p,
                            starcom::ccsds::Tick now) noexcept {
  p.mac.fifo_empty = true;
  if (p.spdu_on_air) {
    p.spdu_on_air = false;
    starcom::ccsds::macOnFifoEmpty(p.mac, now);
    note_state(p);
  } else {
    pump_check_no_frames_pending(p, now, false);
  }
}

starcom::ccsds::MacPhy pump_mac_phy(ProxLinkSession const& p) noexcept {
  return starcom::ccsds::macPhy(p.mac);
}

rc::radio_top::Controls pump_radio_controls(ProxLinkSession const& p) noexcept {
  return phy_bridge_controls(p.mac);
}

starcom::ccsds::MacFifoSource pump_fifo_source(
    ProxLinkSession const& p) noexcept {
  return starcom::ccsds::macFifoSource(p.mac);
}

starcom::ccsds::MacNotify pump_poll_mac_notify(ProxLinkSession& p) noexcept {
  return starcom::ccsds::macPollNotify(p.mac);
}

starcom::ccsds::MacCommValue pump_comm_value_for_catalog(
    std::uint8_t idx) noexcept {
  return comm_value_for_catalog_idx(idx);
}

bool pump_catalog_fits(std::uint8_t idx) noexcept {
  return catalog_idx_fits_nav_rate(idx);
}

bool pump_begin_modem_comm_change(ProxLinkSession& p,
                                  CommCatalogSelection const& sel,
                                  starcom::ccsds::Tick now,
                                  bool tx_busy) noexcept {
  if (!selection_valid_for_comm_change(sel)) {
    return false;
  }
  if (p.cc_held) {
    return false;
  }
  if (p.mac.duplex == starcom::ccsds::MacDuplex::half &&
      p.mac.state == starcom::ccsds::MacState::s56 && p.mac.y == 0) {
    p.cc_held = true;
    p.cc_held_idx = sel.tx_idx;
    p.cc_held_selection = sel;
    p.local_comm_change = true;
    p.remote_apply_now = false;
    return true;
  }
  if (!dispatch_local_comm_change(p, sel, now)) {
    return false;
  }
  p.local_comm_change = true;
  p.remote_apply_now = false;
  pump_check_no_frames_pending(p, now, tx_busy);
  note_state(p);
  return true;
}

bool pump_begin_comm_change(ProxLinkSession& p, std::uint8_t idx,
                            starcom::ccsds::Tick now, bool tx_busy) noexcept {
  return pump_begin_modem_comm_change(
      p, CommCatalogSelection{false, idx, idx}, now, tx_busy);
}

bool pump_begin_fsk_comm_change(ProxLinkSession& p, std::uint8_t tx_fsk_idx,
                                std::uint8_t rx_fsk_idx,
                                starcom::ccsds::Tick now,
                                bool tx_busy) noexcept {
  return pump_begin_modem_comm_change(
      p, CommCatalogSelection{true, tx_fsk_idx, rx_fsk_idx}, now, tx_busy);
}

std::uint8_t pump_catalog_from_pl(
    starcom::ccsds::MacPlExt const& pl) noexcept {
  return catalog_idx_from_pl_ext(pl);
}

std::uint8_t pump_hail_catalog_idx(ProxLinkSession const& p) noexcept {
  if (!p.mac.hail_cv.has_pl_tx) {
    return kNoCatalogIdx;
  }
  if (pl_ext_is_fsk(p.mac.hail_cv.pl_tx)) {
    return rc::fsk_catalog_find_by_phy(
        p.mac.hail_cv.tx.data_rate, p.mac.hail_cv.tx.encoding,
        p.mac.hail_cv.pl_tx.rate_table);
  }
  return catalog_idx_from_pl_ext(p.mac.hail_cv.pl_tx);
}

bool pump_set_max_frame_length(ProxLinkSession& p,
                               std::uint16_t max_len) noexcept {
  const auto copp_r = starcom::ccsds::coppSetMaxFrameLength(p.copp, max_len);
  const auto mac_r = starcom::ccsds::macSetMaxFrameLength(p.mac, max_len);
  return copp_r.has_value() && mac_r.has_value();
}

std::uint16_t pump_max_frame_length(ProxLinkSession const& p) noexcept {
  return static_cast<std::uint16_t>(starcom::ccsds::macMaxFrameLength(p.mac));
}

bool pump_record_egress_time_tag(ProxLinkSession& p, std::uint64_t time_tag,
                                 std::uint8_t fsn, bool qos_expedited) noexcept {
  return starcom::ccsds::macRecordEgressTimeTag(p.mac, time_tag, fsn,
                                                qos_expedited);
}

bool pump_record_ingress_time_tag(ProxLinkSession& p, std::uint64_t time_tag,
                                  std::uint8_t fsn,
                                  bool qos_expedited) noexcept {
  return starcom::ccsds::macRecordIngressTimeTag(p.mac, time_tag, fsn,
                                                 qos_expedited);
}

bool pump_request_time_sample(ProxLinkSession& p,
                              std::uint8_t sample_count) noexcept {
  return starcom::ccsds::macRequestTimeSample(p.mac, sample_count);
}

bool pump_queue_time_distribution(
    ProxLinkSession& p, starcom::ccsds::TimeDistSpdu const& td) noexcept {
  return starcom::ccsds::macQueueTimeDistribution(p.mac, td);
}

bool pump_take_event(ProxLinkSession& p, PumpEvent& out) noexcept {
  return diag_take_event(p.ev, p.ev_head, p.ev_len, out);
}

}  // namespace rc::starcom_adapt
