// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written hook bodies for the generated Prox machine (src/starcom_adapt/prox_gen). Actions of every row OUTSIDE Table 6-11 E62-E69, PA1 and PA2. When the chart is bound, these hooks run for the row the chart takes. A hook writes a plain MacSession variable (X, NEED_PLCW, PERSISTENCE, TRANSMIT, MODULATION) or records a request; the dispatcher drops hook-requested WT, MAC-queue and RNMD actions, and mac.cpp still owns rows the chart does not handle.
// Every hook carries its book words as a tag (// <row>: <book text> [ruling <id>: <why>]), checked word for word against the book
// by tools/stars_prox/prox_check.py. Do not edit prox_gen. A new or renamed hook is a link error here.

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

// E29: Set NEED_PLCW = true
void ProxImpl_E29_NEED_PLCW_set_true(ProxImpl* self) {
  mac(self).need_plcw = true;
}

// E30: WT = Carrier_Only_Duration
void ProxImpl_E30_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E30_WT_set_Carrier_Only_Duration");
}

// E30: Set Receiver and Transmitter values per HAIL directives
void ProxImpl_E30_SET_RECEIVER_AND_TRANSMITTER_VALUES_PER_HAIL(ProxImpl* self) {
  request(self, "E30_SET_RECEIVER_AND_TRANSMITTER_VALUES_PER_HAIL");
}

// E30: Set TRANSMIT = on
void ProxImpl_E30_TRANSMIT_set_on(ProxImpl* self) {
  mac(self).transmit_on = true;
}

// E30: Send Hail_Notification to C&DH
void ProxImpl_E30_NOTIFY_Hail_Notification_C_DH(ProxImpl* self) {
  request(self, "E30_NOTIFY_Hail_Notification_C_DH");
}

// E30: Start a new COP-P session (FARM-P RE0, FOP-P SE0 Initialize) [ruling PA7: the hail alone does not tell a new session from a reconnect, so every hail heard in S2 starts one; coppStartSession in macOnHailReceived]
void ProxImpl_E30_START_NEW_COP_P_SESSION(ProxImpl* self) {
  request(self, "E30_START_NEW_COP_P_SESSION");
}

// E31: WT = Carrier_Only_Duration [ruling PA6: after power-on the local controller issues SET MODE connecting-T only after the post-boot wait, pump_power_on_session]
void ProxImpl_E31_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E31_WT_set_Carrier_Only_Duration");
}

// E31: Load HAIL directives to Comm Value Buffer
void ProxImpl_E31_CVB_set_HAIL_directives(ProxImpl* self) {
  request(self, "E31_CVB_set_HAIL_directives");
}

// E31: Set PERSISTENCE = true
void ProxImpl_E31_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E31: Set Receiver Values per HAIL directive
void ProxImpl_E31_SET_RECEIVER_VALUES_PER_HAIL(ProxImpl* self) {
  request(self, "E31_SET_RECEIVER_VALUES_PER_HAIL");
}

// E32: WT = Acquisition_Idle_Duration
void ProxImpl_E32_WT_set_Acquisition_Idle_Duration(ProxImpl* self) {
  request(self, "E32_WT_set_Acquisition_Idle_Duration");
}

// E32: Set MODULATION = on
void ProxImpl_E32_MODULATION_set_on(ProxImpl* self) {
  mac(self).modulation = true;
}

// E33: Radiate Hail
void ProxImpl_E33_RADIATE_HAIL(ProxImpl* self) {
  request(self, "E33_RADIATE_HAIL");
}

// E33: Transmit (if present) SET PL EXTENSIONS (TX), SET_TRANSMITTER_PARAMETERS | (if present) SET PL EXTENSIONS (RX), SET_RECEIVER_PARAMETERS Directives
void ProxImpl_E33_TRANSMIT_PL_EXT_TX_SET_TRANSMITTER_PARAMETERS_PL_EXT_RX_SET_RECEIVER_PARAMETERS_IF_PRESENT(ProxImpl* self) {
  request(self, "E33_TRANSMIT_PL_EXT_TX_SET_TRANSMITTER_PARAMETERS_PL_EXT_RX_SET_RECEIVER_PARAMETERS_IF_PRESENT");
}

// E34: WT = Tail_Idle_Duration | Hail Radiated [ruling U1: undashed line, a comment and not an action]
void ProxImpl_E34_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E34_WT_set_Tail_Idle_Duration");
}

// E35: WT = Hail_Wait_Duration (see 6.2.4.11)
void ProxImpl_E35_WT_set_Hail_Wait_Duration(ProxImpl* self) {
  request(self, "E35_WT_set_Hail_Wait_Duration");
}

// E35: Set MODULATION = off
void ProxImpl_E35_MODULATION_set_off(ProxImpl* self) {
  mac(self).modulation = false;
}

// E35: Set TRANSMIT = off
void ProxImpl_E35_TRANSMIT_set_off(ProxImpl* self) {
  mac(self).transmit_on = false;
}

// E36: Set TRANSMIT = on
void ProxImpl_E36_TRANSMIT_set_on(ProxImpl* self) {
  mac(self).transmit_on = true;
}

// E36: WT = Carrier_Only_Duration
void ProxImpl_E36_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E36_WT_set_Carrier_Only_Duration");
}

// E36: Set Load HAIL directives to Comm Value Buffer [ruling U2: 'Set' is stray; the action loads the HAIL directives into the Comm Value Buffer, as E31 and E84]
void ProxImpl_E36_CVB_set_HAIL_directives(ProxImpl* self) {
  request(self, "E36_CVB_set_HAIL_directives");
}

// E36: If CARRIER ONLY RECEIVED, send carrier received notification to C&DH
void ProxImpl_E36_NOTIFY_carrier_received_C_DH_if_CARRIER_ONLY_RECEIVED(ProxImpl* self) {
  request(self, "E36_NOTIFY_carrier_received_C_DH_if_CARRIER_ONLY_RECEIVED");
}

// E37: Set Transmitter values per Comm Value Buffer | Valid Transfer Frame Received (or SYMBOL_INLOCK_STATUS = true)—implementation option. (See Hail_Response MIB parameter.) [ruling U11: VALID_FRAME is the Hail_Response setting, an implementation choice]
void ProxImpl_E37_SET_TRANSMITTER_VALUES_FROM_CVB(ProxImpl* self) {
  request(self, "E37_SET_TRANSMITTER_VALUES_FROM_CVB");
}

// E37: Set PERSISTENCE = false (get ready for next transmit contact)
void ProxImpl_E37_PERSISTENCE_set_false(ProxImpl* self) {
  mac(self).persistence = false;
}

// E37: WT = Receive_Duration
void ProxImpl_E37_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E37_WT_set_Receive_Duration");
}

// E37: Send Hail_Notification to C&DH
void ProxImpl_E37_NOTIFY_Hail_Notification_C_DH(ProxImpl* self) {
  request(self, "E37_NOTIFY_Hail_Notification_C_DH");
}

// E38: Set PERSISTENCE = true | Setting PERSISTENCE blocks the transmission of data from data services. Now only send from the MAC queue. Therefore, no frames pending occurs. | S50 Y=0 [ruling U1: undashed line, a comment and not an action] [ruling U3: the result cell assigns nothing; book ambiguity kept, Y stays unchanged]
void ProxImpl_E38_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E39: Form and load the token via SET CONTROL PARAMETERS Directive into the MAC queue
void ProxImpl_E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS(ProxImpl* self) {
  request(self, "E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS");
}

// E40: WT = Acquisition_Idle_Duration
void ProxImpl_E40_WT_set_Acquisition_Idle_Duration(ProxImpl* self) {
  request(self, "E40_WT_set_Acquisition_Idle_Duration");
}

// E40: Set MODULATION = on
void ProxImpl_E40_MODULATION_set_on(ProxImpl* self) {
  mac(self).modulation = true;
}

// E41: WT = Send_Duration
void ProxImpl_E41_WT_set_Send_Duration(ProxImpl* self) {
  request(self, "E41_WT_set_Send_Duration");
}

// E42: WT = Tail_Idle_Duration
void ProxImpl_E42_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E42_WT_set_Tail_Idle_Duration");
}

// E43: WT = Receive_Duration
void ProxImpl_E43_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E43_WT_set_Receive_Duration");
}

// E43: Set PERSISTENCE = false
void ProxImpl_E43_PERSISTENCE_set_false(ProxImpl* self) {
  mac(self).persistence = false;
}

// E43: Set MODULATION = off
void ProxImpl_E43_MODULATION_set_off(ProxImpl* self) {
  mac(self).modulation = false;
}

// E43: Switch transmit to receive
void ProxImpl_E43_SWITCH_TRANSMIT_TO_RECEIVE(ProxImpl* self) {
  request(self, "E43_SWITCH_TRANSMIT_TO_RECEIVE");
}

// E44: WT = Receive_Duration
void ProxImpl_E44_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E44_WT_set_Receive_Duration");
}

// E44: Notify vehicle controller: Sender exceeded prescribed transmission interval
void ProxImpl_E44_NOTIFY_sender_exceeded_prescribed_transmission_interval(ProxImpl* self) {
  request(self, "E44_NOTIFY_sender_exceeded_prescribed_transmission_interval");
}

// E45: WT = Receive_Duration
void ProxImpl_E45_WT_set_Receive_Duration(ProxImpl* self) {
  request(self, "E45_WT_set_Receive_Duration");
}

// E45: Notify vehicle controller: No data transferred during contact period
void ProxImpl_E45_NOTIFY_no_data_transferred_during_contact_period(ProxImpl* self) {
  request(self, "E45_NOTIFY_no_data_transferred_during_contact_period");
}

// E48: WT = Carrier_Only_Duration | back-up action for missed token [ruling U7: a comment, not an action]
void ProxImpl_E48_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E48_WT_set_Carrier_Only_Duration");
}

// E48: Switch receive to transmit
void ProxImpl_E48_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl* self) {
  request(self, "E48_SWITCH_RECEIVE_TO_TRANSMIT");
}

// E49: WT = Carrier_Only_Duration
void ProxImpl_E49_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E49_WT_set_Carrier_Only_Duration");
}

// E49: Switch receive to transmit
void ProxImpl_E49_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl* self) {
  request(self, "E49_SWITCH_RECEIVE_TO_TRANSMIT");
}

// E50: WT = Carrier_Only_Duration
void ProxImpl_E50_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E50_WT_set_Carrier_Only_Duration");
}

// E50: Notify vehicle controller: S62: No carrier received for contact period / S61: No data transferred during contact period
void ProxImpl_E50_NOTIFY_S62_no_carrier_received_for_contact_period(ProxImpl* self) {
  request(self, "E50_NOTIFY_S62_no_carrier_received_for_contact_period");
}

// E50: Switch receive to transmit
void ProxImpl_E50_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl* self) {
  request(self, "E50_SWITCH_RECEIVE_TO_TRANSMIT");
}

// E50: Notify vehicle controller: S62: No carrier received for contact period / S61: No data transferred during contact period
void ProxImpl_E50_NOTIFY_S61_no_data_transferred_during_contact_period(ProxImpl* self) {
  request(self, "E50_NOTIFY_S61_no_data_transferred_during_contact_period");
}

// E83: WT = Reconnect_Wait_Duration
void ProxImpl_E83_WT_set_Reconnect_Wait_Duration(ProxImpl* self) {
  request(self, "E83_WT_set_Reconnect_Wait_Duration");
}

// E83: Set TRANSMIT = off
void ProxImpl_E83_TRANSMIT_set_off(ProxImpl* self) {
  mac(self).transmit_on = false;
}

// E83: Set Y = 0 [ruling N9: project addition: Y := 0 at the token pass limit, as N2 for PA1]
void ProxImpl_E83_Y_set_0(ProxImpl* self) {
  mac(self).y = 0;
  mac(self).comm_change_sends = 0;
}

// E83: Clear the Comm Value Buffer [ruling N9: project addition: the buffer of the ended COMM_CHANGE, as N2 for PA1]
void ProxImpl_E83_CVB_set_clear(ProxImpl* self) {
  mac(self).pending_cv_valid = false;
  mac(self).pending_cv = sc::MacCommValue{};
}

// E83: Reconfigure caller’s Transceiver back to initial Hail settings as detailed in the SET TRANSMITTER and SET RECEIVER PARAMETERS directives [ruling HC1: the initial Hail settings are the one Hailing_Channel and Hailing_Data_Rate setting, the row of kDefaultRocketRadioConfig, Nathan + Duke 2026-11-28]
void ProxImpl_E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS(ProxImpl* self) {
  request(self, "E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS");
}

// E83: Utilize (do not reset) existing FARM-P and FOP-P variable values [ruling PA5: kept until a PLCW with N(R) < NN(R) shows the far end started a new session; then COP-P starts one here, coppOnPlcw]
void ProxImpl_E83_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  request(self, "E83_KEEP_FARM_P_AND_FOP_P_VALUES");
}

// PA4: Reconfigure the transceiver back to the hailing channel and rate [ruling HC1: the one Hailing_Channel and Hailing_Data_Rate setting, the row of kDefaultRocketRadioConfig, Nathan + Duke 2026-11-28]
void ProxImpl_PA4_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl* self) {
  request(self, "PA4_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE");
}

// PA4: Set TRANSMIT = off
void ProxImpl_PA4_TRANSMIT_set_off(ProxImpl* self) {
  mac(self).transmit_on = false;
}

// PA4: Set Y = 0 [ruling N9: project addition: Y := 0 at the token pass limit, as N2 for PA1]
void ProxImpl_PA4_Y_set_0(ProxImpl* self) {
  mac(self).y = 0;
  mac(self).comm_change_sends = 0;
}

// PA4: Clear the Comm Value Buffer [ruling N9: project addition: the buffer of the ended COMM_CHANGE, as N2 for PA1]
void ProxImpl_PA4_CVB_set_clear(ProxImpl* self) {
  mac(self).pending_cv_valid = false;
  mac(self).pending_cv = sc::MacCommValue{};
}

// PA4: Utilize (do not reset) existing FARM-P and FOP-P variable values [ruling PA5: kept until a PLCW with N(R) < NN(R) shows the far end started a new session; then COP-P starts one here, coppOnPlcw]
void ProxImpl_PA4_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  request(self, "PA4_KEEP_FARM_P_AND_FOP_P_VALUES");
}

// E84: Set TRANSMIT = on | Implementations may consider alternative values for: Carrier_Only_Duration, Acquisition_Idle_Duration, Tail_Idle_Duration, Hail_Wait_Duration for reconnections. [ruling N4: states an option, not an action]
void ProxImpl_E84_TRANSMIT_set_on(ProxImpl* self) {
  mac(self).transmit_on = true;
}

// E84: WT = Carrier_Only_Duration [ruling N1: the undashed WT line is an action]
void ProxImpl_E84_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E84_WT_set_Carrier_Only_Duration");
}

// E84: Set PERSISTENCE = true
void ProxImpl_E84_PERSISTENCE_set_true(ProxImpl* self) {
  mac(self).persistence = true;
}

// E84: Form and load HAIL directives into Comm Value Buffer
void ProxImpl_E84_CVB_set_HAIL_directives(ProxImpl* self) {
  request(self, "E84_CVB_set_HAIL_directives");
}

// E85: Set TRANSMIT = off | Responder’s CARRIER_LOSS_TIMER expires [ruling N8: the event exists only for the responder, so no role condition]
void ProxImpl_E85_TRANSMIT_set_off(ProxImpl* self) {
  mac(self).transmit_on = false;
}

// E85: Utilize (do not reset) existing FARM-P and FOP-P variable values [ruling PA5: kept until a PLCW with N(R) < NN(R) shows the far end started a new session; then COP-P starts one here, coppOnPlcw]
void ProxImpl_E85_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl* self) {
  request(self, "E85_KEEP_FARM_P_AND_FOP_P_VALUES");
}

// E51: Set X = 1
void ProxImpl_E51_X_set_1(ProxImpl* self) {
  mac(self).x = 1;
}

// E52: Set X = 4
void ProxImpl_E52_X_set_4(ProxImpl* self) {
  mac(self).x = 4;
}

// E53: Form and Load RNMD into the MAC queue
void ProxImpl_E53_MAC_QUEUE_set_RNMD(ProxImpl* self) {
  request(self, "E53_MAC_QUEUE_set_RNMD");
}

// E53: Set X = 2
void ProxImpl_E53_X_set_2(ProxImpl* self) {
  mac(self).x = 2;
}

// E53: Send RNMD
void ProxImpl_E53_SEND_RNMD(ProxImpl* self) {
  request(self, "E53_SEND_RNMD");
}

// E55: Form and Load RNMD into the MAC queue
void ProxImpl_E55_MAC_QUEUE_set_RNMD(ProxImpl* self) {
  request(self, "E55_MAC_QUEUE_set_RNMD");
}

// E55: Set X = 5
void ProxImpl_E55_X_set_5(ProxImpl* self) {
  mac(self).x = 5;
}

// E55: Send RNMD
void ProxImpl_E55_SEND_RNMD(ProxImpl* self) {
  request(self, "E55_SEND_RNMD");
}

// E56: WT = Tail_Idle_Duration | Transmission of RNMD complete [ruling U7: a comment, not an action]
void ProxImpl_E56_WT_set_Tail_Idle_Duration(ProxImpl* self) {
  request(self, "E56_WT_set_Tail_Idle_Duration");
}

// E56: Set X = 0
void ProxImpl_E56_X_set_0(ProxImpl* self) {
  mac(self).x = 0;
}

// E57: SET MODE Inactive | WT = 1 Tail_Duration Timeout [ruling U10: Tail_Duration means Tail_Idle_Duration, 211.0-B-6 section 6.2.4.5]
void ProxImpl_E57_SET_MODE_INACTIVE(ProxImpl* self) {
  request(self, "E57_SET_MODE_INACTIVE");
}

// E57: Notify vehicle controller: End of Session(# octets received)
void ProxImpl_E57_NOTIFY_end_of_session_octets_received(ProxImpl* self) {
  request(self, "E57_NOTIFY_end_of_session_octets_received");
}

// E58: SET MODE Inactive | Both nodes have no more data to send [ruling N5: a comment, not an action]
void ProxImpl_E58_SET_MODE_INACTIVE(ProxImpl* self) {
  request(self, "E58_SET_MODE_INACTIVE");
}

// E58: Set X = 0
void ProxImpl_E58_X_set_0(ProxImpl* self) {
  mac(self).x = 0;
}

// E58: Notify vehicle controller: End of Session(# octets received)
void ProxImpl_E58_NOTIFY_end_of_session_octets_received(ProxImpl* self) {
  request(self, "E58_NOTIFY_end_of_session_octets_received");
}

// E59: Set X = 3
void ProxImpl_E59_X_set_3(ProxImpl* self) {
  mac(self).x = 3;
}

// E59: WT = Carrier_Duration_Only [ruling U10: Carrier_Duration_Only means Carrier_Only_Duration, 211.0-B-6 section 6.2.4.3]
void ProxImpl_E59_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E59_WT_set_Carrier_Only_Duration");
}

// E60: Set X = 4
void ProxImpl_E60_X_set_4(ProxImpl* self) {
  mac(self).x = 4;
}

// E60: WT = Carrier_Duration_Only [ruling U10: Carrier_Duration_Only means Carrier_Only_Duration, 211.0-B-6 section 6.2.4.3]
void ProxImpl_E60_WT_set_Carrier_Only_Duration(ProxImpl* self) {
  request(self, "E60_WT_set_Carrier_Only_Duration");
}

// E61: SET MODE Inactive | Not shown on half duplex state transition diagram [ruling N5: a comment, not an action]
void ProxImpl_E61_SET_MODE_INACTIVE(ProxImpl* self) {
  request(self, "E61_SET_MODE_INACTIVE");
}

// E61: Notify vehicle controller: End of Session(# octets received)
void ProxImpl_E61_NOTIFY_end_of_session_octets_received(ProxImpl* self) {
  request(self, "E61_NOTIFY_end_of_session_octets_received");
}

// E47: (blank in book) | Carrier Lock = true [ruling U9: Carrier Lock means CARRIER_ACQUIRED, 211.0-B-6 6.5.2]
// Table 6-10 E47 draws a transition and prints no effect. This hook keeps the row number on the chart line.
void ProxImpl_E47_no_effect(ProxImpl* self) {
  ProxImpl_note_hook(self, "E47_no_effect");
}

}  // extern "C"
