// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written hook bodies for the generated Prox machine (src/starcom_adapt/prox_gen). Actions of 211.0-B-6
// Table 6-11 E62 to E69 and of the project rows PA1 and PA2. Guards are in prox_guards_impl.cpp. Rows outside this
// table are in prox_other_rows_impl.cpp.
//
// Every hook carries its book words as a tag (// <row>: <book text> [ruling <id>: <why>]), checked word for word against the book
// by tools/stars_prox/prox_check.py. Do not edit prox_gen. A new or renamed hook is a link error here.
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
  sc::macPostNotify(mac(self), sc::MacNotify::comm_change_failed);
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

// E62: Load SET TRANSMITTER/SET RECEIVER PARAMETERS Directives values into Comm Value Buffer
void ProxImpl_E62_CVB_set_SET_TRANSMITTER_AND_RECEIVER_PARAMETERS(ProxImpl* self) {
  loadCvbFromRequest(self);
}

// E62: Y=1 [ruling U3: a result-cell value is an assignment]
void ProxImpl_E62_Y_set_1(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  m.y = 1;
  startLifetime(m);
}

// E63: Set PERSISTENCE = true
void ProxImpl_E63_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E63: SET RECEIVER PARAMETERS from Comm Value Buffer
// event's value, so it goes into the CVB here, then the receiver change is posted to the adapter (comm_change_apply_rx).
void ProxImpl_E63_SET_RECEIVER_PARAMETERS_FROM_CVB(ProxImpl* self) {
  loadCvbFromRequest(self);
  request(self, "E63_SET_RECEIVER_PARAMETERS_FROM_CVB");
  sc::macPostNotify(mac(self), sc::MacNotify::comm_change_apply_rx);
}

// E63: Y=2 [ruling U3: a result-cell value is an assignment]
void ProxImpl_E63_Y_set_2(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  m.y = 2;
  startLifetime(m);
}

// E64: Y = 1 .OR. Y=3 | Set Y = 2 | Set PERSISTENCE = true | SET RECEIVER PARAMETERS from Comm Value Buffer [ruling U5: an entry action of S50 that runs when Y is 1 or 3]
// no guard. Then Y := 2, PERSISTENCE := true, set the receiver from the CVB.
void ProxImpl_E64_entry(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  if (m.y == 1 || m.y == 3) {
    m.y = 2;
    m.persistence = true;
    request(self, "E64_SET_RECEIVER_PARAMETERS_FROM_CVB");
    sc::macPostNotify(m, sc::MacNotify::comm_change_apply_rx);
  }
}

// E65: Form and load into the Comm Value Buffer the COMM_CHANGE Directives
void ProxImpl_E65_CVB_set_COMM_CHANGE_directives(ProxImpl* self) {
  request(self, "E65_CVB_set_COMM_CHANGE_directives");
}

// E66: WT = Tail_Idle_Duration | COMM_CHANGE Sent [ruling U6: a comment; sending COMM_CHANGE is the job of S56 (Table 6-4)]
void ProxImpl_E66_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E66_WT_set_Tail_Idle_Duration");
}

// E67: Switch transmit to receive
void ProxImpl_E67_SWITCH_TRANSMIT_TO_RECEIVE(ProxImpl* self) {
  request(self, "E67_SWITCH_TRANSMIT_TO_RECEIVE");
}

// E67: WT = Receive_Duration
void ProxImpl_E67_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E67_WT_set_Receive_Duration");
}

// E67: Y=3 [ruling U3: a result-cell value is an assignment]
void ProxImpl_E67_Y_set_3(ProxImpl* self) {
  sc::MacSession& m = mac(self);
  m.y = 3;
  if (m.comm_change_sends <= m.mib.comm_change_lifetime) {
    ++m.comm_change_sends;
  }
}

// E68: PERSISTENCE = false
void ProxImpl_E68_PERSISTENCE_set_false(ProxImpl* self) {
  ProxImpl_note_hook(self, "E68_PERSISTENCE_set_false");
  mac(self).persistence = false;
}

// E68: SET TRANSMITTER PARAMETERS from Comm Value Buffer
// The adapter retunes the transceiver to the CVB on comm_change_ok. The CVB does not become the hail value: that
// stays the boot default (ruling HC1; Annex C Hailing_Channel / Hailing_Data_Rate are Session static), and it is the
// E83 / PA1 return target.
void ProxImpl_E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB(ProxImpl* self) {
  ProxImpl_note_hook(self, "E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB");
  sc::MacSession& m = mac(self);
  m.pending_cv_valid = false;
  request(self, "E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB");
  sc::macPostNotify(m, sc::MacNotify::comm_change_ok);
}

// E68: Set Y = 0
void ProxImpl_E68_Y_set_0(ProxImpl* self) {
  ProxImpl_note_hook(self, "E68_Y_set_0");
  mac(self).y = 0;
}

// E69: Set Transmitter and Receiver Parameters into Comm Value Buffer
void ProxImpl_E69_CVB_set_TRANSMITTER_AND_RECEIVER_PARAMETERS(ProxImpl* self) {
  loadCvbFromRequest(self);
  request(self, "E69_SET_TRANSMITTER_AND_RECEIVER_PARAMETERS_FROM_CVB");
}

// E69: Set NEED_PLCW = true
void ProxImpl_E69_NEED_PLCW_set_true(ProxImpl* self) {
  sc::macSetNeedPlcw(mac(self), true);
}

// ---- project rows --------------------------------------------------------------------------------------------

// PA2: Reply to the local controller: change in progress
void ProxImpl_PA2_REPLY_change_in_progress(ProxImpl* self) {
  self->refused = true;
}

// PA1_S80: Notify vehicle controller: Comm_Change failed
// 211.0-B-6 4.2.2.5.3 to 4.2.2.5.5 (notify, PERSISTENCE false).
// Project: Y := 0, clear the CVB, return both radios to the hailing channel and rate (precedent E83, E85).
// PA1 (caller to S80, with the E83 action list)
void ProxImpl_PA1_S80_NOTIFY_comm_change_failed_vehicle_controller(ProxImpl* self) { paNotify(self); }
// PA1_S80: Set PERSISTENCE = false
void ProxImpl_PA1_S80_PERSISTENCE_set_false(ProxImpl* self) { mac(self).persistence = false; }
// PA1_S80: Set Y = 0 [ruling N2: project addition: Y := 0 after the abort]
void ProxImpl_PA1_S80_Y_set_0(ProxImpl* self) {
  mac(self).y = 0;
  mac(self).comm_change_sends = 0;
}
// PA1_S80: Clear the Comm Value Buffer
void ProxImpl_PA1_S80_CVB_set_clear(ProxImpl* self) {
  mac(self).pending_cv_valid = false;
  mac(self).pending_cv = sc::MacCommValue{};
}
// PA1_S80: Reconfigure the transceiver back to the hailing channel and rate [ruling HC1: the one Hailing_Channel and Hailing_Data_Rate setting, the row of kDefaultRocketRadioConfig, Nathan + Duke 2026-11-28]
void ProxImpl_PA1_S80_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl* self) {
  request(self, "PA1_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE");
}
// PA1_S80: WT = Reconnect_Wait_Duration
void ProxImpl_PA1_S80_WT_set_Reconnect_Wait_Duration(ProxImpl* self) {
  request(self, "PA1_S80_WT_set_Reconnect_Wait_Duration");
}
// PA1_S80: Set TRANSMIT = off
void ProxImpl_PA1_S80_TRANSMIT_set_off(ProxImpl* self) { mac(self).transmit_on = false; }
// PA1_S80: Utilize (do not reset) existing FARM-P and FOP-P variable values
void ProxImpl_PA1_S80_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  (void)self;  // keep: nothing to do
}

// PA1_S2: Notify vehicle controller: Comm_Change failed
void ProxImpl_PA1_S2_NOTIFY_comm_change_failed_vehicle_controller(ProxImpl* self) { paNotify(self); }
// PA1_S2: Set PERSISTENCE = false
void ProxImpl_PA1_S2_PERSISTENCE_set_false(ProxImpl* self) { mac(self).persistence = false; }
// PA1_S2: Set Y = 0 [ruling N2: project addition: Y := 0 after the abort]
void ProxImpl_PA1_S2_Y_set_0(ProxImpl* self) {
  mac(self).y = 0;
  mac(self).comm_change_sends = 0;
}
// PA1_S2: Clear the Comm Value Buffer
void ProxImpl_PA1_S2_CVB_set_clear(ProxImpl* self) {
  mac(self).pending_cv_valid = false;
  mac(self).pending_cv = sc::MacCommValue{};
}
// PA1_S2: Reconfigure the transceiver back to the hailing channel and rate [ruling HC1: the one Hailing_Channel and Hailing_Data_Rate setting, the row of kDefaultRocketRadioConfig, Nathan + Duke 2026-11-28]
void ProxImpl_PA1_S2_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl* self) {
  request(self, "PA1_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE");
}
// PA1_S2: Set TRANSMIT = off
void ProxImpl_PA1_S2_TRANSMIT_set_off(ProxImpl* self) { mac(self).transmit_on = false; }
// PA1_S2: Utilize (do not reset) existing FARM-P and FOP-P variable values
void ProxImpl_PA1_S2_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  (void)self;  // keep: nothing to do
}

}  // extern "C"
