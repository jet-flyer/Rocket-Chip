// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written hook bodies for the generated Prox machine (src/starcom_adapt/prox_gen). Actions of every row OUTSIDE Table 6-11 E62-E69, PA1 and PA2. NOT WIRED: mac.cpp owns these rows until phase 3.3. A hook writes a plain MacSession variable (X, NEED_PLCW, PERSISTENCE, TRANSMIT, MODULATION) or records a request for the mechanics.
// One book reference per hook, as a comment. Do not edit prox_gen. A new or renamed hook is a link error here.

#include "ProxImpl.h"

#include "starcom/ccsds/mac.h"

namespace sc = starcom::ccsds;

namespace {

sc::MacSession& mac(ProxImpl* self) noexcept {
  return *static_cast<sc::MacSession*>(self->mac);
}

// Mechanical effect: the owner of the mechanics (mac.cpp today) does it. The hook records the request.
void request(ProxImpl* self, const char* name) noexcept {
  if (self->effect_n < PROX_EFFECT_CAP) {
    self->effects[self->effect_n++] = name;
  } else {
    ++self->effects_lost;
  }
}

}  // namespace

extern "C" {

// E29, 211.0-B-6 Table 6-10 p.6-27: NEED_PLCW:=true
void ProxImpl_E29_NEED_PLCW_set_true(ProxImpl* self) {
  mac(self).need_plcw = true;
}

// E30, 211.0-B-6 Table 6-10 p.6-27: WT:=Carrier_Only_Duration
void ProxImpl_E30_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E30_WT_set_Carrier_Only_Duration");
}

// E30, 211.0-B-6 Table 6-10 p.6-27: SET_RECEIVER_AND_TRANSMITTER_VALUES_PER_HAIL
void ProxImpl_E30_SET_RECEIVER_AND_TRANSMITTER_VALUES_PER_HAIL(ProxImpl* self) {
  request(self, "E30_SET_RECEIVER_AND_TRANSMITTER_VALUES_PER_HAIL");
}

// E30, 211.0-B-6 Table 6-10 p.6-27: TRANSMIT:=on
void ProxImpl_E30_TRANSMIT_set_on(ProxImpl* self) {
  mac(self).transmit_on = true;
}

// E30, 211.0-B-6 Table 6-10 p.6-27: NOTIFY(Hail_Notification,C&DH)
void ProxImpl_E30_NOTIFY_Hail_Notification_C_DH(ProxImpl* self) {
  request(self, "E30_NOTIFY_Hail_Notification_C_DH");
}

// E31, 211.0-B-6 Table 6-10 p.6-27: WT:=Carrier_Only_Duration
void ProxImpl_E31_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E31_WT_set_Carrier_Only_Duration");
}

// E31, 211.0-B-6 Table 6-10 p.6-27: CVB:=HAIL_directives
void ProxImpl_E31_CVB_set_HAIL_directives(ProxImpl* self) {
  request(self, "E31_CVB_set_HAIL_directives");
}

// E31, 211.0-B-6 Table 6-10 p.6-27: PERSISTENCE:=true
void ProxImpl_E31_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E31, 211.0-B-6 Table 6-10 p.6-27: SET_RECEIVER_VALUES_PER_HAIL
void ProxImpl_E31_SET_RECEIVER_VALUES_PER_HAIL(ProxImpl* self) {
  request(self, "E31_SET_RECEIVER_VALUES_PER_HAIL");
}

// E32, 211.0-B-6 Table 6-10 p.6-27: WT:=Acquisition_Idle_Duration
void ProxImpl_E32_WT_set_Acquisition_Idle_Duration(ProxImpl* self) {
  request(self, "E32_WT_set_Acquisition_Idle_Duration");
}

// E32, 211.0-B-6 Table 6-10 p.6-27: MODULATION:=on
void ProxImpl_E32_MODULATION_set_on(ProxImpl* self) {
  mac(self).modulation = true;
}

// E33, 211.0-B-6 Table 6-10 p.6-27: RADIATE_HAIL
void ProxImpl_E33_RADIATE_HAIL(ProxImpl* self) {
  request(self, "E33_RADIATE_HAIL");
}

// E33, 211.0-B-6 Table 6-10 p.6-27: TRANSMIT_PL_EXT_TX_SET_TRANSMITTER_PARAMETERS_PL_EXT_RX_SET_RECEIVER_PARAMETERS_IF_PRESENT
void ProxImpl_E33_TRANSMIT_PL_EXT_TX_SET_TRANSMITTER_PARAMETERS_PL_EXT_RX_SET_RECEIVER_PARAMETERS_IF_PRESENT(ProxImpl* self) {
  request(self, "E33_TRANSMIT_PL_EXT_TX_SET_TRANSMITTER_PARAMETERS_PL_EXT_RX_SET_RECEIVER_PARAMETERS_IF_PRESENT");
}

// E34, 211.0-B-6 Table 6-10 p.6-27: WT:=Tail_Idle_Duration
void ProxImpl_E34_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E34_WT_set_Tail_Idle_Duration");
}

// E35, 211.0-B-6 Table 6-10 p.6-27: WT:=Hail_Wait_Duration
void ProxImpl_E35_WT_set_Hail_Wait_Duration(ProxImpl* self) {
  request(self, "E35_WT_set_Hail_Wait_Duration");
}

// E35, 211.0-B-6 Table 6-10 p.6-27: MODULATION:=off
void ProxImpl_E35_MODULATION_set_off(ProxImpl* self) {
  mac(self).modulation = false;
}

// E35, 211.0-B-6 Table 6-10 p.6-27: TRANSMIT:=off
void ProxImpl_E35_TRANSMIT_set_off(ProxImpl* self) {
  mac(self).transmit_on = false;
}

// E36, 211.0-B-6 Table 6-10 p.6-27: TRANSMIT:=on
void ProxImpl_E36_TRANSMIT_set_on(ProxImpl* self) {
  mac(self).transmit_on = true;
}

// E36, 211.0-B-6 Table 6-10 p.6-27: WT:=Carrier_Only_Duration
void ProxImpl_E36_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E36_WT_set_Carrier_Only_Duration");
}

// E36, 211.0-B-6 Table 6-10 p.6-27: CVB:=HAIL_directives
void ProxImpl_E36_CVB_set_HAIL_directives(ProxImpl* self) {
  request(self, "E36_CVB_set_HAIL_directives");
}

// E36, 211.0-B-6 Table 6-10 p.6-27: NOTIFY(carrier_received,C&DH) if CARRIER_ONLY_RECEIVED
void ProxImpl_E36_NOTIFY_carrier_received_C_DH_if_CARRIER_ONLY_RECEIVED(ProxImpl* self) {
  request(self, "E36_NOTIFY_carrier_received_C_DH_if_CARRIER_ONLY_RECEIVED");
}

// E37, 211.0-B-6 Table 6-10 p.6-27: SET_TRANSMITTER_VALUES_FROM_CVB
void ProxImpl_E37_SET_TRANSMITTER_VALUES_FROM_CVB(ProxImpl* self) {
  request(self, "E37_SET_TRANSMITTER_VALUES_FROM_CVB");
}

// E37, 211.0-B-6 Table 6-10 p.6-27: PERSISTENCE:=false
void ProxImpl_E37_PERSISTENCE_set_false(ProxImpl* self) {
  mac(self).persistence = false;
}

// E37, 211.0-B-6 Table 6-10 p.6-27: WT:=Receive_Duration
void ProxImpl_E37_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E37_WT_set_Receive_Duration");
}

// E37, 211.0-B-6 Table 6-10 p.6-27: NOTIFY(Hail_Notification,C&DH)
void ProxImpl_E37_NOTIFY_Hail_Notification_C_DH(ProxImpl* self) {
  request(self, "E37_NOTIFY_Hail_Notification_C_DH");
}

// E38, 211.0-B-6 Table 6-10 p.6-28: PERSISTENCE:=true
void ProxImpl_E38_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E39, 211.0-B-6 Table 6-10 p.6-28: MAC_QUEUE:=token_via_SET_CONTROL_PARAMETERS
void ProxImpl_E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS(ProxImpl* self) {
  request(self, "E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS");
}

// E40, 211.0-B-6 Table 6-10 p.6-28: WT:=Acquisition_Idle_Duration
void ProxImpl_E40_WT_set_Acquisition_Idle_Duration(ProxImpl* self) {
  request(self, "E40_WT_set_Acquisition_Idle_Duration");
}

// E40, 211.0-B-6 Table 6-10 p.6-28: MODULATION:=on
void ProxImpl_E40_MODULATION_set_on(ProxImpl* self) {
  mac(self).modulation = true;
}

// E41, 211.0-B-6 Table 6-10 p.6-28: WT:=Send_Duration
void ProxImpl_E41_WT_set_Send_Duration(ProxImpl* self) {
  request(self, "E41_WT_set_Send_Duration");
}

// E42, 211.0-B-6 Table 6-10 p.6-28: WT:=Tail_Idle_Duration
void ProxImpl_E42_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E42_WT_set_Tail_Idle_Duration");
}

// E43, 211.0-B-6 Table 6-10 p.6-28: WT:=Receive_Duration
void ProxImpl_E43_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E43_WT_set_Receive_Duration");
}

// E43, 211.0-B-6 Table 6-10 p.6-28: PERSISTENCE:=false
void ProxImpl_E43_PERSISTENCE_set_false(ProxImpl* self) {
  mac(self).persistence = false;
}

// E43, 211.0-B-6 Table 6-10 p.6-28: MODULATION:=off
void ProxImpl_E43_MODULATION_set_off(ProxImpl* self) {
  mac(self).modulation = false;
}

// E43, 211.0-B-6 Table 6-10 p.6-28: SWITCH_TRANSMIT_TO_RECEIVE
void ProxImpl_E43_SWITCH_TRANSMIT_TO_RECEIVE(ProxImpl* self) {
  request(self, "E43_SWITCH_TRANSMIT_TO_RECEIVE");
}

// E44, 211.0-B-6 Table 6-10 p.6-28: WT:=Receive_Duration
void ProxImpl_E44_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E44_WT_set_Receive_Duration");
}

// E44, 211.0-B-6 Table 6-10 p.6-28: NOTIFY(sender_exceeded_prescribed_transmission_interval)
void ProxImpl_E44_NOTIFY_sender_exceeded_prescribed_transmission_interval(ProxImpl* self) {
  request(self, "E44_NOTIFY_sender_exceeded_prescribed_transmission_interval");
}

// E45, 211.0-B-6 Table 6-10 p.6-28: WT:=Receive_Duration
void ProxImpl_E45_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E45_WT_set_Receive_Duration");
}

// E45, 211.0-B-6 Table 6-10 p.6-28: NOTIFY(no_data_transferred_during_contact_period)
void ProxImpl_E45_NOTIFY_no_data_transferred_during_contact_period(ProxImpl* self) {
  request(self, "E45_NOTIFY_no_data_transferred_during_contact_period");
}

// E48, 211.0-B-6 Table 6-10 p.6-28: WT:=Carrier_Only_Duration
void ProxImpl_E48_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E48_WT_set_Carrier_Only_Duration");
}

// E48, 211.0-B-6 Table 6-10 p.6-28: SWITCH_RECEIVE_TO_TRANSMIT
void ProxImpl_E48_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl* self) {
  request(self, "E48_SWITCH_RECEIVE_TO_TRANSMIT");
}

// E49, 211.0-B-6 Table 6-10 p.6-28: WT:=Carrier_Only_Duration
void ProxImpl_E49_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E49_WT_set_Carrier_Only_Duration");
}

// E49, 211.0-B-6 Table 6-10 p.6-28: SWITCH_RECEIVE_TO_TRANSMIT
void ProxImpl_E49_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl* self) {
  request(self, "E49_SWITCH_RECEIVE_TO_TRANSMIT");
}

// E50, 211.0-B-6 Table 6-10 p.6-28: WT:=Carrier_Only_Duration
void ProxImpl_E50_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E50_WT_set_Carrier_Only_Duration");
}

// E50, 211.0-B-6 Table 6-10 p.6-28: NOTIFY(S62:no_carrier_received_for_contact_period)
void ProxImpl_E50_NOTIFY_S62_no_carrier_received_for_contact_period(ProxImpl* self) {
  request(self, "E50_NOTIFY_S62_no_carrier_received_for_contact_period");
}

// E50, 211.0-B-6 Table 6-10 p.6-28: SWITCH_RECEIVE_TO_TRANSMIT
void ProxImpl_E50_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl* self) {
  request(self, "E50_SWITCH_RECEIVE_TO_TRANSMIT");
}

// E50, 211.0-B-6 Table 6-10 p.6-28: NOTIFY(S61:no_data_transferred_during_contact_period)
void ProxImpl_E50_NOTIFY_S61_no_data_transferred_during_contact_period(ProxImpl* self) {
  request(self, "E50_NOTIFY_S61_no_data_transferred_during_contact_period");
}

// E83, 211.0-B-6 Table 6-10 p.6-29: WT:=Reconnect_Wait_Duration
void ProxImpl_E83_WT_set_Reconnect_Wait_Duration(ProxImpl* self) {
  request(self, "E83_WT_set_Reconnect_Wait_Duration");
}

// E83, 211.0-B-6 Table 6-10 p.6-29: TRANSMIT:=off
void ProxImpl_E83_TRANSMIT_set_off(ProxImpl* self) {
  mac(self).transmit_on = false;
}

// E83, 211.0-B-6 Table 6-10 p.6-29: RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS
void ProxImpl_E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS(ProxImpl* self) {
  request(self, "E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS");
}

// E83, 211.0-B-6 Table 6-10 p.6-29: KEEP_FARM_P_AND_FOP_P_VALUES
void ProxImpl_E83_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  request(self, "E83_KEEP_FARM_P_AND_FOP_P_VALUES");
}

// E84, 211.0-B-6 Table 6-10 p.6-29: TRANSMIT:=on
void ProxImpl_E84_TRANSMIT_set_on(ProxImpl* self) {
  mac(self).transmit_on = true;
}

// E84, 211.0-B-6 Table 6-10 p.6-29: WT:=Carrier_Only_Duration
void ProxImpl_E84_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E84_WT_set_Carrier_Only_Duration");
}

// E84, 211.0-B-6 Table 6-10 p.6-29: PERSISTENCE:=true
void ProxImpl_E84_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E84, 211.0-B-6 Table 6-10 p.6-29: CVB:=HAIL_directives
void ProxImpl_E84_CVB_set_HAIL_directives(ProxImpl* self) {
  request(self, "E84_CVB_set_HAIL_directives");
}

// E85, 211.0-B-6 Table 6-10 p.6-29: TRANSMIT:=off
void ProxImpl_E85_TRANSMIT_set_off(ProxImpl* self) {
  mac(self).transmit_on = false;
}

// E85, 211.0-B-6 Table 6-10 p.6-29: KEEP_FARM_P_AND_FOP_P_VALUES
void ProxImpl_E85_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  request(self, "E85_KEEP_FARM_P_AND_FOP_P_VALUES");
}

// E51, 211.0-B-6 Table 6-12 p.6-30: X:=1
void ProxImpl_E51_X_set_1(ProxImpl* self) {
  mac(self).x = 1;
}

// E52, 211.0-B-6 Table 6-12 p.6-30: X:=4
void ProxImpl_E52_X_set_4(ProxImpl* self) {
  mac(self).x = 4;
}

// E53, 211.0-B-6 Table 6-12 p.6-30: MAC_QUEUE:=RNMD
void ProxImpl_E53_MAC_QUEUE_set_RNMD(ProxImpl* self) {
  request(self, "E53_MAC_QUEUE_set_RNMD");
}

// E53, 211.0-B-6 Table 6-12 p.6-30: X:=2
void ProxImpl_E53_X_set_2(ProxImpl* self) {
  mac(self).x = 2;
}

// E53, 211.0-B-6 Table 6-12 p.6-30: SEND_RNMD
void ProxImpl_E53_SEND_RNMD(ProxImpl* self) {
  request(self, "E53_SEND_RNMD");
}

// E55, 211.0-B-6 Table 6-12 p.6-31: MAC_QUEUE:=RNMD
void ProxImpl_E55_MAC_QUEUE_set_RNMD(ProxImpl* self) {
  request(self, "E55_MAC_QUEUE_set_RNMD");
}

// E55, 211.0-B-6 Table 6-12 p.6-31: X:=5
void ProxImpl_E55_X_set_5(ProxImpl* self) {
  mac(self).x = 5;
}

// E55, 211.0-B-6 Table 6-12 p.6-31: SEND_RNMD
void ProxImpl_E55_SEND_RNMD(ProxImpl* self) {
  request(self, "E55_SEND_RNMD");
}

// E56, 211.0-B-6 Table 6-12 p.6-31: WT:=Tail_Idle_Duration
void ProxImpl_E56_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E56_WT_set_Tail_Idle_Duration");
}

// E56, 211.0-B-6 Table 6-12 p.6-31: X:=0
void ProxImpl_E56_X_set_0(ProxImpl* self) {
  mac(self).x = 0;
}

// E57, 211.0-B-6 Table 6-12 p.6-31: SET_MODE_INACTIVE
void ProxImpl_E57_SET_MODE_INACTIVE(ProxImpl* self) {
  request(self, "E57_SET_MODE_INACTIVE");
}

// E57, 211.0-B-6 Table 6-12 p.6-31: NOTIFY(end_of_session_octets_received)
void ProxImpl_E57_NOTIFY_end_of_session_octets_received(ProxImpl* self) {
  request(self, "E57_NOTIFY_end_of_session_octets_received");
}

// E58, 211.0-B-6 Table 6-12 p.6-31: SET_MODE_INACTIVE
void ProxImpl_E58_SET_MODE_INACTIVE(ProxImpl* self) {
  request(self, "E58_SET_MODE_INACTIVE");
}

// E58, 211.0-B-6 Table 6-12 p.6-31: X:=0
void ProxImpl_E58_X_set_0(ProxImpl* self) {
  mac(self).x = 0;
}

// E58, 211.0-B-6 Table 6-12 p.6-31: NOTIFY(end_of_session_octets_received)
void ProxImpl_E58_NOTIFY_end_of_session_octets_received(ProxImpl* self) {
  request(self, "E58_NOTIFY_end_of_session_octets_received");
}

// E59, 211.0-B-6 Table 6-12 p.6-31: X:=3
void ProxImpl_E59_X_set_3(ProxImpl* self) {
  mac(self).x = 3;
}

// E59, 211.0-B-6 Table 6-12 p.6-31: WT:=Carrier_Duration_Only
void ProxImpl_E59_WT_set_Carrier_Duration_Only(ProxImpl* self) {
  request(self, "E59_WT_set_Carrier_Duration_Only");
}

// E60, 211.0-B-6 Table 6-12 p.6-31: X:=4
void ProxImpl_E60_X_set_4(ProxImpl* self) {
  mac(self).x = 4;
}

// E60, 211.0-B-6 Table 6-12 p.6-31: WT:=Carrier_Duration_Only
void ProxImpl_E60_WT_set_Carrier_Duration_Only(ProxImpl* self) {
  request(self, "E60_WT_set_Carrier_Duration_Only");
}

// E61, 211.0-B-6 Table 6-12 p.6-31: SET_MODE_INACTIVE
void ProxImpl_E61_SET_MODE_INACTIVE(ProxImpl* self) {
  request(self, "E61_SET_MODE_INACTIVE");
}

// E61, 211.0-B-6 Table 6-12 p.6-31: NOTIFY(end_of_session_octets_received)
void ProxImpl_E61_NOTIFY_end_of_session_octets_received(ProxImpl* self) {
  request(self, "E61_NOTIFY_end_of_session_octets_received");
}

}  // extern "C"
