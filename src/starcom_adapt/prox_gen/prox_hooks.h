/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by tools/stars_prox/prox_check.py from tools/stars_prox/ProxHalfDuplex.plantuml, the book tables and the project rulings
 * input chart sha256 3412c6b608cc54079f3734a5579fd5981dc21ca836e273cab19bc5c7be4eb55f
 * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check
 */

#ifndef PROX_HOOKS_H_
#define PROX_HOOKS_H_

/* Every hook the generated code calls. ProxImpl.h (hand-written) defines struct ProxImpl and includes this file. */
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool ProxImpl_E39_guard(ProxImpl *self);
bool ProxImpl_E42_guard(ProxImpl *self);
bool ProxImpl_E43_guard(ProxImpl *self);
bool ProxImpl_E44_guard(ProxImpl *self);
bool ProxImpl_E45_guard(ProxImpl *self);
bool ProxImpl_E46_guard(ProxImpl *self);
bool ProxImpl_E48_guard(ProxImpl *self);
bool ProxImpl_E50_guard(ProxImpl *self);
bool ProxImpl_E51_guard(ProxImpl *self);
bool ProxImpl_E52_guard(ProxImpl *self);
bool ProxImpl_E53_guard(ProxImpl *self);
bool ProxImpl_E55_guard(ProxImpl *self);
bool ProxImpl_E56_guard(ProxImpl *self);
bool ProxImpl_E58_guard(ProxImpl *self);
bool ProxImpl_E59_guard(ProxImpl *self);
bool ProxImpl_E60_guard(ProxImpl *self);
bool ProxImpl_E62_guard(ProxImpl *self);
bool ProxImpl_E63_guard(ProxImpl *self);
bool ProxImpl_E65_guard(ProxImpl *self);
bool ProxImpl_E66_guard(ProxImpl *self);
bool ProxImpl_E67_guard(ProxImpl *self);
bool ProxImpl_E68_guard(ProxImpl *self);
bool ProxImpl_E83_guard(ProxImpl *self);
bool ProxImpl_PA1_S2_guard(ProxImpl *self);
bool ProxImpl_PA1_S80_guard(ProxImpl *self);
bool ProxImpl_PA2_guard(ProxImpl *self);
bool ProxImpl_PA4_guard(ProxImpl *self);

void ProxImpl_E29_NEED_PLCW_set_true(ProxImpl *self);
void ProxImpl_E30_NOTIFY_Hail_Notification_C_DH(ProxImpl *self);
void ProxImpl_E30_SET_RECEIVER_AND_TRANSMITTER_VALUES_PER_HAIL(ProxImpl *self);
void ProxImpl_E30_START_NEW_COP_P_SESSION(ProxImpl *self);
void ProxImpl_E30_TRANSMIT_set_on(ProxImpl *self);
void ProxImpl_E30_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E31_CVB_set_HAIL_directives(ProxImpl *self);
void ProxImpl_E31_PERSISTENCE_set_true(ProxImpl *self);
void ProxImpl_E31_SET_RECEIVER_VALUES_PER_HAIL(ProxImpl *self);
void ProxImpl_E31_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E32_MODULATION_set_on(ProxImpl *self);
void ProxImpl_E32_WT_set_Acquisition_Idle_Duration(ProxImpl *self);
void ProxImpl_E33_RADIATE_HAIL(ProxImpl *self);
void ProxImpl_E33_TRANSMIT_PL_EXT_TX_SET_TRANSMITTER_PARAMETERS_PL_EXT_RX_SET_RECEIVER_PARAMETERS_IF_PRESENT(ProxImpl *self);
void ProxImpl_E34_WT_set_Tail_Idle_Duration(ProxImpl *self);
void ProxImpl_E35_MODULATION_set_off(ProxImpl *self);
void ProxImpl_E35_TRANSMIT_set_off(ProxImpl *self);
void ProxImpl_E35_WT_set_Hail_Wait_Duration(ProxImpl *self);
void ProxImpl_E36_CVB_set_HAIL_directives(ProxImpl *self);
void ProxImpl_E36_NOTIFY_carrier_received_C_DH_if_CARRIER_ONLY_RECEIVED(ProxImpl *self);
void ProxImpl_E36_TRANSMIT_set_on(ProxImpl *self);
void ProxImpl_E36_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E37_NOTIFY_Hail_Notification_C_DH(ProxImpl *self);
void ProxImpl_E37_PERSISTENCE_set_false(ProxImpl *self);
void ProxImpl_E37_SET_TRANSMITTER_VALUES_FROM_CVB(ProxImpl *self);
void ProxImpl_E37_WT_set_Receive_Duration(ProxImpl *self);
void ProxImpl_E38_PERSISTENCE_set_true(ProxImpl *self);
void ProxImpl_E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS(ProxImpl *self);
void ProxImpl_E40_MODULATION_set_on(ProxImpl *self);
void ProxImpl_E40_WT_set_Acquisition_Idle_Duration(ProxImpl *self);
void ProxImpl_E41_WT_set_Send_Duration(ProxImpl *self);
void ProxImpl_E42_WT_set_Tail_Idle_Duration(ProxImpl *self);
void ProxImpl_E43_MODULATION_set_off(ProxImpl *self);
void ProxImpl_E43_PERSISTENCE_set_false(ProxImpl *self);
void ProxImpl_E43_SWITCH_TRANSMIT_TO_RECEIVE(ProxImpl *self);
void ProxImpl_E43_WT_set_Receive_Duration(ProxImpl *self);
void ProxImpl_E44_NOTIFY_sender_exceeded_prescribed_transmission_interval(ProxImpl *self);
void ProxImpl_E44_WT_set_Receive_Duration(ProxImpl *self);
void ProxImpl_E45_NOTIFY_no_data_transferred_during_contact_period(ProxImpl *self);
void ProxImpl_E45_WT_set_Receive_Duration(ProxImpl *self);
void ProxImpl_E47_no_effect(ProxImpl *self);
void ProxImpl_E48_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl *self);
void ProxImpl_E48_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E49_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl *self);
void ProxImpl_E49_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E50_NOTIFY_S61_no_data_transferred_during_contact_period(ProxImpl *self);
void ProxImpl_E50_NOTIFY_S62_no_carrier_received_for_contact_period(ProxImpl *self);
void ProxImpl_E50_SWITCH_RECEIVE_TO_TRANSMIT(ProxImpl *self);
void ProxImpl_E50_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E51_X_set_1(ProxImpl *self);
void ProxImpl_E52_X_set_4(ProxImpl *self);
void ProxImpl_E53_MAC_QUEUE_set_RNMD(ProxImpl *self);
void ProxImpl_E53_SEND_RNMD(ProxImpl *self);
void ProxImpl_E53_X_set_2(ProxImpl *self);
void ProxImpl_E55_MAC_QUEUE_set_RNMD(ProxImpl *self);
void ProxImpl_E55_SEND_RNMD(ProxImpl *self);
void ProxImpl_E55_X_set_5(ProxImpl *self);
void ProxImpl_E56_WT_set_Tail_Idle_Duration(ProxImpl *self);
void ProxImpl_E56_X_set_0(ProxImpl *self);
void ProxImpl_E57_NOTIFY_end_of_session_octets_received(ProxImpl *self);
void ProxImpl_E57_SET_MODE_INACTIVE(ProxImpl *self);
void ProxImpl_E58_NOTIFY_end_of_session_octets_received(ProxImpl *self);
void ProxImpl_E58_SET_MODE_INACTIVE(ProxImpl *self);
void ProxImpl_E58_X_set_0(ProxImpl *self);
void ProxImpl_E59_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E59_X_set_3(ProxImpl *self);
void ProxImpl_E60_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E60_X_set_4(ProxImpl *self);
void ProxImpl_E61_NOTIFY_end_of_session_octets_received(ProxImpl *self);
void ProxImpl_E61_SET_MODE_INACTIVE(ProxImpl *self);
void ProxImpl_E62_CVB_set_SET_TRANSMITTER_AND_RECEIVER_PARAMETERS(ProxImpl *self);
void ProxImpl_E62_Y_set_1(ProxImpl *self);
void ProxImpl_E63_PERSISTENCE_set_true(ProxImpl *self);
void ProxImpl_E63_SET_RECEIVER_PARAMETERS_FROM_CVB(ProxImpl *self);
void ProxImpl_E63_Y_set_2(ProxImpl *self);
void ProxImpl_E65_CVB_set_COMM_CHANGE_directives(ProxImpl *self);
void ProxImpl_E66_WT_set_Tail_Idle_Duration(ProxImpl *self);
void ProxImpl_E67_SWITCH_TRANSMIT_TO_RECEIVE(ProxImpl *self);
void ProxImpl_E67_WT_set_Receive_Duration(ProxImpl *self);
void ProxImpl_E67_Y_set_3(ProxImpl *self);
void ProxImpl_E68_PERSISTENCE_set_false(ProxImpl *self);
void ProxImpl_E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB(ProxImpl *self);
void ProxImpl_E68_Y_set_0(ProxImpl *self);
void ProxImpl_E69_CVB_set_TRANSMITTER_AND_RECEIVER_PARAMETERS(ProxImpl *self);
void ProxImpl_E69_NEED_PLCW_set_true(ProxImpl *self);
void ProxImpl_E83_CVB_set_clear(ProxImpl *self);
void ProxImpl_E83_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl *self);
void ProxImpl_E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS(ProxImpl *self);
void ProxImpl_E83_TRANSMIT_set_off(ProxImpl *self);
void ProxImpl_E83_WT_set_Reconnect_Wait_Duration(ProxImpl *self);
void ProxImpl_E83_Y_set_0(ProxImpl *self);
void ProxImpl_E84_CVB_set_HAIL_directives(ProxImpl *self);
void ProxImpl_E84_PERSISTENCE_set_true(ProxImpl *self);
void ProxImpl_E84_TRANSMIT_set_on(ProxImpl *self);
void ProxImpl_E84_WT_set_Carrier_Only_Duration(ProxImpl *self);
void ProxImpl_E85_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl *self);
void ProxImpl_E85_TRANSMIT_set_off(ProxImpl *self);
void ProxImpl_PA1_S2_CVB_set_clear(ProxImpl *self);
void ProxImpl_PA1_S2_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl *self);
void ProxImpl_PA1_S2_NOTIFY_comm_change_failed_vehicle_controller(ProxImpl *self);
void ProxImpl_PA1_S2_PERSISTENCE_set_false(ProxImpl *self);
void ProxImpl_PA1_S2_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl *self);
void ProxImpl_PA1_S2_TRANSMIT_set_off(ProxImpl *self);
void ProxImpl_PA1_S2_Y_set_0(ProxImpl *self);
void ProxImpl_PA1_S80_CVB_set_clear(ProxImpl *self);
void ProxImpl_PA1_S80_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl *self);
void ProxImpl_PA1_S80_NOTIFY_comm_change_failed_vehicle_controller(ProxImpl *self);
void ProxImpl_PA1_S80_PERSISTENCE_set_false(ProxImpl *self);
void ProxImpl_PA1_S80_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl *self);
void ProxImpl_PA1_S80_TRANSMIT_set_off(ProxImpl *self);
void ProxImpl_PA1_S80_WT_set_Reconnect_Wait_Duration(ProxImpl *self);
void ProxImpl_PA1_S80_Y_set_0(ProxImpl *self);
void ProxImpl_PA2_REPLY_change_in_progress(ProxImpl *self);
void ProxImpl_PA4_CVB_set_clear(ProxImpl *self);
void ProxImpl_PA4_KEEP_FARM_P_AND_FOP_P_VALUES(ProxImpl *self);
void ProxImpl_PA4_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(ProxImpl *self);
void ProxImpl_PA4_TRANSMIT_set_off(ProxImpl *self);
void ProxImpl_PA4_Y_set_0(ProxImpl *self);

void ProxImpl_E64_entry(ProxImpl *self);

#ifdef __cplusplus
}
#endif

#endif /* PROX_HOOKS_H_ */
