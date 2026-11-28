// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written hook bodies for the generated Prox machine (src/starcom_adapt/prox_gen). Actions of 211.0-B-6
// Table 6-11 E62 to E69 and of the project rows PA1 and PA2. Guards are in prox_guards_impl.cpp. Rows outside this
// table are in prox_other_rows_impl.cpp.
//
// One book reference per hook, as a comment. Do not edit prox_gen. A new or renamed hook is a link error here.
//
// The Comm Value Buffer (CVB) is MacSession::pending_cv (+ pending_cv_valid).
// Effects that need the MAC's own mechanics (WT loads, TX/RX switches, queueing the COMM_CHANGE directives) are
// recorded with request(). mac.cpp still does them today (see docs/tools/STARS_CODEGEN_APPROACH.md, section 8).

#include "ProxImpl.h"

#include "starcom/ccsds/mac.h"

namespace sc = starcom::ccsds;

namespace {

sc::MacSession& mac(ProxImpl* self) noexcept {
  return *static_cast<sc::MacSession*>(self->mac);
}

void request(ProxImpl* self, const char* name) noexcept {
  if (self->effect_n < PROX_EFFECT_CAP) {
    self->effects[self->effect_n++] = name;
  } else {
    ++self->effects_lost;
  }
}

void paNotify(ProxImpl* self) noexcept {
  mac(self).notify = sc::MacNotify::comm_change_failed;
}

// The value the event carries goes into the CVB.
void loadCvbFromRequest(ProxImpl* self) noexcept {
  if (self->request != nullptr) {
    sc::macLoadPendingCommValue(mac(self), *static_cast<sc::MacCommValue const*>(self->request));
  }
}

// A new COMM_CHANGE activity starts the Comm_Change_Lifetime count (211.0-B-6 6.2.4.10). Project bookkeeping.
void startLifetime(sc::MacSession& m) noexcept {
  m.comm_change_sends = 0;
}

}  // namespace

extern "C" {

// ---- Table 6-11 ----------------------------------------------------------------------------------------------

// E62, 211.0-B-6 Table 6-11 p.6-30: Comm Value Buffer := the local request
void ProxImpl_E62_CVB_set_SET_TRANSMITTER_AND_RECEIVER_PARAMETERS(ProxImpl* self) {
  loadCvbFromRequest(self);
}

// E62, 211.0-B-6 Table 6-11 p.6-30: Y := 1
void ProxImpl_E62_Y_set_1(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  m.y = 1;
  startLifetime(m);
}

// E63, 211.0-B-6 Table 6-11 p.6-30: PERSISTENCE := true
void ProxImpl_E63_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E63, 211.0-B-6 Table 6-11 p.6-30: set the receiver from the CVB. The book row has no CVB step: the request is the
// event's value, so it goes into the CVB here, then the receiver change is posted to the adapter (comm_change_apply_rx).
void ProxImpl_E63_SET_RECEIVER_PARAMETERS_FROM_CVB(ProxImpl* self) {
  loadCvbFromRequest(self);
  mac(self).notify = sc::MacNotify::comm_change_apply_rx;
}

// E63, 211.0-B-6 Table 6-11 p.6-30: Y := 2
void ProxImpl_E63_Y_set_2(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  m.y = 2;
  startLifetime(m);
}

// E64, 211.0-B-6 Table 6-11 p.6-30: entry action of S50. The guard (Y is 1 or 3) is here because STARS Entry: takes
// no guard. Then Y := 2, PERSISTENCE := true, set the receiver from the CVB.
void ProxImpl_E64_entry(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  if (m.y == 1 || m.y == 3) {
    m.y = 2;
    m.persistence = true;
    m.notify = sc::MacNotify::comm_change_apply_rx;
  }
}

// E65, 211.0-B-6 Table 6-11 p.6-30: form the COMM_CHANGE directives from the CVB and queue them (mac.cpp does it)
void ProxImpl_E65_CVB_set_COMM_CHANGE_directives(ProxImpl* self) {
  request(self, "E65_CVB_set_COMM_CHANGE_directives");
}

// E66, 211.0-B-6 Table 6-11 p.6-30: WT := Tail_Idle_Duration
void ProxImpl_E66_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E66_WT_set_Tail_Idle_Duration");
}

// E67, 211.0-B-6 Table 6-11 p.6-30: switch transmit to receive
void ProxImpl_E67_SWITCH_TRANSMIT_TO_RECEIVE(ProxImpl* self) {
  request(self, "E67_SWITCH_TRANSMIT_TO_RECEIVE");
}

// E67, 211.0-B-6 Table 6-11 p.6-30: WT := Receive_Duration
void ProxImpl_E67_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E67_WT_set_Receive_Duration");
}

// E67, 211.0-B-6 Table 6-11 p.6-30: Y := 3. The send count stops at the lifetime (6.2.4.10.1, as in mac.cpp).
void ProxImpl_E67_Y_set_3(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  m.y = 3;
  if (m.comm_change_sends <= m.mib.comm_change_lifetime) {
    ++m.comm_change_sends;
  }
}

// E68, 211.0-B-6 Table 6-11 p.6-30: PERSISTENCE := false
void ProxImpl_E68_PERSISTENCE_set_false(ProxImpl* self) {
  mac(self).persistence = false;
}

// E68, 211.0-B-6 Table 6-11 p.6-30: set the transmitter from the CVB (the adapter applies it on comm_change_ok). The
// CVB becomes the session value, which is the revert target (project bookkeeping, as in mac.cpp).
void ProxImpl_E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  if (m.pending_cv_valid) {
    m.hail_cv = m.pending_cv;
    m.pending_cv_valid = false;
  }
  m.notify = sc::MacNotify::comm_change_ok;
}

// E68, 211.0-B-6 Table 6-11 p.6-30: Y := 0
void ProxImpl_E68_Y_set_0(ProxImpl* self) {
  mac(self).y = 0;
}

// E69, 211.0-B-6 Table 6-11 p.6-30: CVB := the received transmitter and receiver parameters
void ProxImpl_E69_CVB_set_TRANSMITTER_AND_RECEIVER_PARAMETERS(ProxImpl* self) {
  loadCvbFromRequest(self);
}

// E69, 211.0-B-6 Table 6-11 p.6-30: NEED_PLCW := true
void ProxImpl_E69_NEED_PLCW_set_true(ProxImpl* self) {
  mac(self).need_plcw = true;
}

// ---- project rows --------------------------------------------------------------------------------------------

// PA2, project addition (CONFORMANCE C8): reply "change in progress". CVB and Y stay as they are.
void ProxImpl_PA2_REPLY_change_in_progress(ProxImpl* self) {
  self->refused = true;
}

// PA1, project addition (CONFORMANCE C5). Book: 211.0-B-6 4.2.2.5.3 to 4.2.2.5.5 (notify, PERSISTENCE false).
// Project: Y := 0, clear the CVB, return both radios to the hailing channel and rate (precedent E83, E85).
// PA1 (caller to S80, with the E83 action list)
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_NOTIFY_comm_change_failed_vehicle_controller(ProxImpl* self) { paNotify(self); }
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_PERSISTENCE_set_false(ProxImpl* self) { mac(self).persistence = false; }
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_Y_set_0(ProxImpl* self) {
  mac(self).y = 0;
  mac(self).comm_change_sends = 0;
}
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_CVB_set_clear(ProxImpl* self) {
  mac(self).pending_cv_valid = false;
  mac(self).pending_cv = sc::MacCommValue{};
}
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl* self) {
  request(self, "PA1_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE");
}
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_WT_set_Reconnect_Wait_Duration(ProxImpl* self) {
  request(self, "PA1_S80_WT_set_Reconnect_Wait_Duration");
}
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_TRANSMIT_set_off(ProxImpl* self) { mac(self).transmit_on = false; }
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S80_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  (void)self;  // keep: nothing to do
}

// PA1 (responder to S2, with the E85 action list)
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S2_NOTIFY_comm_change_failed_vehicle_controller(ProxImpl* self) { paNotify(self); }
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S2_PERSISTENCE_set_false(ProxImpl* self) { mac(self).persistence = false; }
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S2_Y_set_0(ProxImpl* self) {
  mac(self).y = 0;
  mac(self).comm_change_sends = 0;
}
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S2_CVB_set_clear(ProxImpl* self) {
  mac(self).pending_cv_valid = false;
  mac(self).pending_cv = sc::MacCommValue{};
}
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S2_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl* self) {
  request(self, "PA1_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE");
}
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S2_TRANSMIT_set_off(ProxImpl* self) { mac(self).transmit_on = false; }
// PA1, project addition (CONFORMANCE C5)
void ProxImpl_PA1_S2_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  (void)self;  // keep: nothing to do
}

}  // extern "C"
