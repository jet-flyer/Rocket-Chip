/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_prox/ProxHalfDuplex.plantuml (hand-written; checked by tools/stars_prox/prox_check.py)
 * input chart sha256 3412c6b608cc54079f3734a5579fd5981dc21ca836e273cab19bc5c7be4eb55f
 * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check
 */
    
#include <assert.h>
#include <Prox.h>
#include <ProxImpl.h>

/**
 * Prox Constructor
 */
Prox *Prox_Constructor (Prox *me, ProxImpl *implObj, QActive *active) {
    QActive_ctor((QActive *)me, (QStateHandler )&Prox_initial);
    me->impl = implObj;
    if (0 == active) {  // self IS the active object
        me->active = (QActive *)me;
    } else {  // set containing machine as active object
        me->active = active;
    }
    ProxImpl_set_qactive(me->impl, me->active);  // give impl access to parent QActive

    // State is initially at TOP
    me->myState = PROX__TOP__;

    return me;
}

ProxImpl *Prox_getImpl (Prox *me) {
    return me->impl;
}

Prox_state Prox_getCurrentState (Prox *me) {
    return me->myState;
}

/**
 * Initial pseudostate of the state machine.
 *
 * This routine handles initial events of the state-machine.
 */
QState Prox_initial (Prox *me, QEvent *e) {
    return Q_TRAN(&Prox_HalfDuplex);

}
    
/**
 * State HalfDuplex
 */
QState Prox_HalfDuplex (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
            return Q_TRAN(&Prox_HalfDuplex_S1_Inactive);

        break;


    case LOCAL_COMM_CHANGE_SIG:
            if ( ProxImpl_E62_guard(me->impl) ) {
        ProxImpl_E62_CVB_set_SET_TRANSMITTER_AND_RECEIVER_PARAMETERS(me->impl);
        ProxImpl_E62_Y_set_1(me->impl);
        return Q_HANDLED();
    }
    if ( ProxImpl_PA2_guard(me->impl) ) {
        ProxImpl_PA2_REPLY_change_in_progress(me->impl);
        return Q_HANDLED();
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case RECEIVE_LNMD_SIG:
            if ( ProxImpl_E51_guard(me->impl) ) {
        ProxImpl_E51_X_set_1(me->impl);
        return Q_HANDLED();
    }
    if ( ProxImpl_E52_guard(me->impl) ) {
        ProxImpl_E52_X_set_4(me->impl);
        return Q_HANDLED();
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case LOCAL_SET_MODE_INACTIVE_SIG:
            ProxImpl_E61_SET_MODE_INACTIVE(me->impl);
    ProxImpl_E61_NOTIFY_end_of_session_octets_received(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S1_Inactive);

        return Q_HANDLED();
    
    case COMM_CHANGE_LIFETIME_EXPIRES_SIG:
            if ( ProxImpl_PA1_S80_guard(me->impl) ) {
        ProxImpl_PA1_S80_NOTIFY_comm_change_failed_vehicle_controller(me->impl);
        ProxImpl_PA1_S80_PERSISTENCE_set_false(me->impl);
        ProxImpl_PA1_S80_Y_set_0(me->impl);
        ProxImpl_PA1_S80_CVB_set_clear(me->impl);
        ProxImpl_PA1_S80_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(me->impl);
        ProxImpl_PA1_S80_WT_set_Reconnect_Wait_Duration(me->impl);
        ProxImpl_PA1_S80_TRANSMIT_set_off(me->impl);
        ProxImpl_PA1_S80_KEEP_FARM_P_AND_FOP_P_VALUES(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S80_Reconnect);
    }
    if ( ProxImpl_PA1_S2_guard(me->impl) ) {
        ProxImpl_PA1_S2_NOTIFY_comm_change_failed_vehicle_controller(me->impl);
        ProxImpl_PA1_S2_PERSISTENCE_set_false(me->impl);
        ProxImpl_PA1_S2_Y_set_0(me->impl);
        ProxImpl_PA1_S2_CVB_set_clear(me->impl);
        ProxImpl_PA1_S2_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(me->impl);
        ProxImpl_PA1_S2_TRANSMIT_set_off(me->impl);
        ProxImpl_PA1_S2_KEEP_FARM_P_AND_FOP_P_VALUES(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S2_WaitingForHail);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&QHsm_top);
}

/**
 * State HalfDuplex_S1_Inactive
 */
QState Prox_HalfDuplex_S1_Inactive (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S1_INACTIVE;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case LOCAL_SET_MODE_CONNECTING_L_SIG:
            ProxImpl_E29_NEED_PLCW_set_true(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S2_WaitingForHail);

        return Q_HANDLED();
    
    case LOCAL_SET_MODE_CONNECTING_T_SIG:
            ProxImpl_E31_WT_set_Carrier_Only_Duration(me->impl);
    ProxImpl_E31_CVB_set_HAIL_directives(me->impl);
    ProxImpl_E31_PERSISTENCE_set_true(me->impl);
    ProxImpl_E31_SET_RECEIVER_VALUES_PER_HAIL(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S11_StartHailAction);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S2_WaitingForHail
 */
QState Prox_HalfDuplex_S2_WaitingForHail (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S2_WAITINGFORHAIL;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case HAIL_RECEIVED_SIG:
            ProxImpl_E30_WT_set_Carrier_Only_Duration(me->impl);
    ProxImpl_E30_SET_RECEIVER_AND_TRANSMITTER_VALUES_PER_HAIL(me->impl);
    ProxImpl_E30_TRANSMIT_set_on(me->impl);
    ProxImpl_E30_NOTIFY_Hail_Notification_C_DH(me->impl);
    ProxImpl_E30_START_NEW_COP_P_SESSION(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S11_StartHailAction
 */
QState Prox_HalfDuplex_S11_StartHailAction (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S11_STARTHAILACTION;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_CARRIER_ONLY_DURATION_SIG:
            ProxImpl_E32_WT_set_Acquisition_Idle_Duration(me->impl);
    ProxImpl_E32_MODULATION_set_on(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S12_SendHailAcquisition);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S12_SendHailAcquisition
 */
QState Prox_HalfDuplex_S12_SendHailAcquisition (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S12_SENDHAILACQUISITION;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_ACQUISITION_IDLE_DURATION_SIG:
            ProxImpl_E33_RADIATE_HAIL(me->impl);
    ProxImpl_E33_TRANSMIT_PL_EXT_TX_SET_TRANSMITTER_PARAMETERS_PL_EXT_RX_SET_RECEIVER_PARAMETERS_IF_PRESENT(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S13_SendHailDirectives);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S13_SendHailDirectives
 */
QState Prox_HalfDuplex_S13_SendHailDirectives (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S13_SENDHAILDIRECTIVES;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case OUTPUT_FIFO_EMPTY_SIG:
            ProxImpl_E34_WT_set_Tail_Idle_Duration(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S14_SendHailTail);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S14_SendHailTail
 */
QState Prox_HalfDuplex_S14_SendHailTail (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S14_SENDHAILTAIL;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_TAIL_IDLE_DURATION_SIG:
            ProxImpl_E35_WT_set_Hail_Wait_Duration(me->impl);
    ProxImpl_E35_MODULATION_set_off(me->impl);
    ProxImpl_E35_TRANSMIT_set_off(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S36_WaitForHailResponse);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S36_WaitForHailResponse
 */
QState Prox_HalfDuplex_S36_WaitForHailResponse (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S36_WAITFORHAILRESPONSE;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_HAIL_WAIT_DURATION_SIG:
            ProxImpl_E36_TRANSMIT_set_on(me->impl);
    ProxImpl_E36_WT_set_Carrier_Only_Duration(me->impl);
    ProxImpl_E36_CVB_set_HAIL_directives(me->impl);
    ProxImpl_E36_NOTIFY_carrier_received_C_DH_if_CARRIER_ONLY_RECEIVED(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S11_StartHailAction);

        return Q_HANDLED();
    
    case VALID_FRAME_SIG:
            ProxImpl_E37_SET_TRANSMITTER_VALUES_FROM_CVB(me->impl);
    ProxImpl_E37_PERSISTENCE_set_false(me->impl);
    ProxImpl_E37_WT_set_Receive_Duration(me->impl);
    ProxImpl_E37_NOTIFY_Hail_Notification_C_DH(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S60_DataServicesReceive);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S50_DataServicesSend
 */
QState Prox_HalfDuplex_S50_DataServicesSend (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S50_DATASERVICESSEND;
        ProxImpl_E64_entry(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_SEND_DURATION_SIG:
            ProxImpl_E38_PERSISTENCE_set_true(me->impl);

        return Q_HANDLED();
    
    case LOCAL_COMM_CHANGE_SIG:
            if ( ProxImpl_E63_guard(me->impl) ) {
        ProxImpl_E63_PERSISTENCE_set_true(me->impl);
        ProxImpl_E63_SET_RECEIVER_PARAMETERS_FROM_CVB(me->impl);
        ProxImpl_E63_Y_set_2(me->impl);
        return Q_HANDLED();
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case NO_FRAMES_PENDING_SIG:
            if ( ProxImpl_E53_guard(me->impl) ) {
        ProxImpl_E53_MAC_QUEUE_set_RNMD(me->impl);
        ProxImpl_E53_X_set_2(me->impl);
        ProxImpl_E53_SEND_RNMD(me->impl);
        return Q_HANDLED();
    }
    if ( ProxImpl_E39_guard(me->impl) ) {
        ProxImpl_E39_MAC_QUEUE_set_token_via_SET_CONTROL_PARAMETERS(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S56_TokenPassOrCOMMCHANGE);
    }
    if ( ProxImpl_E65_guard(me->impl) ) {
        ProxImpl_E65_CVB_set_COMM_CHANGE_directives(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S56_TokenPassOrCOMMCHANGE);
    }
    if ( ProxImpl_E55_guard(me->impl) ) {
        ProxImpl_E55_MAC_QUEUE_set_RNMD(me->impl);
        ProxImpl_E55_X_set_5(me->impl);
        ProxImpl_E55_SEND_RNMD(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S54_TerminateReply);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case TOKEN_PASS_ATTEMPTS_EXCEEDED_MAXIMUM_FAILED_TOKEN_PASSES_SIG:
            if ( ProxImpl_E83_guard(me->impl) ) {
        ProxImpl_E83_WT_set_Reconnect_Wait_Duration(me->impl);
        ProxImpl_E83_TRANSMIT_set_off(me->impl);
        ProxImpl_E83_Y_set_0(me->impl);
        ProxImpl_E83_CVB_set_clear(me->impl);
        ProxImpl_E83_RECONFIGURE_TRANSCEIVER_TO_INITIAL_HAIL_SETTINGS(me->impl);
        ProxImpl_E83_KEEP_FARM_P_AND_FOP_P_VALUES(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S80_Reconnect);
    }
    if ( ProxImpl_PA4_guard(me->impl) ) {
        ProxImpl_PA4_SET_TX_RX_TO_HAILING_CHANNEL_AND_RATE(me->impl);
        ProxImpl_PA4_TRANSMIT_set_off(me->impl);
        ProxImpl_PA4_Y_set_0(me->impl);
        ProxImpl_PA4_CVB_set_clear(me->impl);
        ProxImpl_PA4_KEEP_FARM_P_AND_FOP_P_VALUES(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S2_WaitingForHail);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S51_RadiateCarrierOnly
 */
QState Prox_HalfDuplex_S51_RadiateCarrierOnly (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S51_RADIATECARRIERONLY;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_CARRIER_ONLY_DURATION_SIG:
            ProxImpl_E40_WT_set_Acquisition_Idle_Duration(me->impl);
    ProxImpl_E40_MODULATION_set_on(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S52_RadiateAcquisitionIdle);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S52_RadiateAcquisitionIdle
 */
QState Prox_HalfDuplex_S52_RadiateAcquisitionIdle (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S52_RADIATEACQUISITIONIDLE;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_ACQUISITION_IDLE_DURATION_SIG:
            ProxImpl_E41_WT_set_Send_Duration(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S50_DataServicesSend);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S54_TerminateReply
 */
QState Prox_HalfDuplex_S54_TerminateReply (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S54_TERMINATEREPLY;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case NO_FRAMES_PENDING_SIG:
            if ( ProxImpl_E56_guard(me->impl) ) {
        ProxImpl_E56_WT_set_Tail_Idle_Duration(me->impl);
        ProxImpl_E56_X_set_0(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S55_TailBeforeQuit);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S55_TailBeforeQuit
 */
QState Prox_HalfDuplex_S55_TailBeforeQuit (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S55_TAILBEFOREQUIT;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_TAIL_IDLE_DURATION_SIG:
            ProxImpl_E57_SET_MODE_INACTIVE(me->impl);
    ProxImpl_E57_NOTIFY_end_of_session_octets_received(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S1_Inactive);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S56_TokenPassOrCOMMCHANGE
 */
QState Prox_HalfDuplex_S56_TokenPassOrCOMMCHANGE (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S56_TOKENPASSORCOMMCHANGE;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case NO_FRAMES_PENDING_SIG:
            if ( ProxImpl_E42_guard(me->impl) ) {
        ProxImpl_E42_WT_set_Tail_Idle_Duration(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S58_TailBeforeSwitch);
    }
    if ( ProxImpl_E66_guard(me->impl) ) {
        ProxImpl_E66_WT_set_Tail_Idle_Duration(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S58_TailBeforeSwitch);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S58_TailBeforeSwitch
 */
QState Prox_HalfDuplex_S58_TailBeforeSwitch (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S58_TAILBEFORESWITCH;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_TAIL_IDLE_DURATION_SIG:
            if ( ProxImpl_E43_guard(me->impl) ) {
        ProxImpl_E43_WT_set_Receive_Duration(me->impl);
        ProxImpl_E43_PERSISTENCE_set_false(me->impl);
        ProxImpl_E43_MODULATION_set_off(me->impl);
        ProxImpl_E43_SWITCH_TRANSMIT_TO_RECEIVE(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S62_WaitForCarrier);
    }
    if ( ProxImpl_E67_guard(me->impl) ) {
        ProxImpl_E67_WT_set_Receive_Duration(me->impl);
        ProxImpl_E67_SWITCH_TRANSMIT_TO_RECEIVE(me->impl);
        ProxImpl_E67_Y_set_3(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S62_WaitForCarrier);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S60_DataServicesReceive
 */
QState Prox_HalfDuplex_S60_DataServicesReceive (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S60_DATASERVICESRECEIVE;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_RECEIVE_DURATION_SIG:
            if ( ProxImpl_E44_guard(me->impl) ) {
        ProxImpl_E44_WT_set_Receive_Duration(me->impl);
        ProxImpl_E44_NOTIFY_sender_exceeded_prescribed_transmission_interval(me->impl);
        return Q_HANDLED();
    }
    if ( ProxImpl_E48_guard(me->impl) ) {
        ProxImpl_E48_WT_set_Carrier_Only_Duration(me->impl);
        ProxImpl_E48_SWITCH_RECEIVE_TO_TRANSMIT(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case RECEIVE_TOKEN_SET_CONTROL_PARAMETERS_SIG:
            ProxImpl_E49_WT_set_Carrier_Only_Duration(me->impl);
    ProxImpl_E49_SWITCH_RECEIVE_TO_TRANSMIT(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);

        return Q_HANDLED();
    
    case CARRIER_LOSS_TIMER_EXPIRES_SIG:
            ProxImpl_E85_TRANSMIT_set_off(me->impl);
    ProxImpl_E85_KEEP_FARM_P_AND_FOP_P_VALUES(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S2_WaitingForHail);

        return Q_HANDLED();
    
    case RECEIVE_COMM_CHANGE_SIG:
            ProxImpl_E69_CVB_set_TRANSMITTER_AND_RECEIVER_PARAMETERS(me->impl);
    ProxImpl_E69_NEED_PLCW_set_true(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);

        return Q_HANDLED();
    
    case RECEIVE_RNMD_SIG:
            if ( ProxImpl_E58_guard(me->impl) ) {
        ProxImpl_E58_SET_MODE_INACTIVE(me->impl);
        ProxImpl_E58_X_set_0(me->impl);
        ProxImpl_E58_NOTIFY_end_of_session_octets_received(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S1_Inactive);
    }
    if ( ProxImpl_E59_guard(me->impl) ) {
        ProxImpl_E59_X_set_3(me->impl);
        ProxImpl_E59_WT_set_Carrier_Only_Duration(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);
    }
    if ( ProxImpl_E60_guard(me->impl) ) {
        ProxImpl_E60_X_set_4(me->impl);
        ProxImpl_E60_WT_set_Carrier_Only_Duration(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S61_AwaitingFirstFrame
 */
QState Prox_HalfDuplex_S61_AwaitingFirstFrame (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S61_AWAITINGFIRSTFRAME;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_RECEIVE_DURATION_SIG:
            if ( ProxImpl_E45_guard(me->impl) ) {
        ProxImpl_E45_WT_set_Receive_Duration(me->impl);
        ProxImpl_E45_NOTIFY_no_data_transferred_during_contact_period(me->impl);
        return Q_HANDLED();
    }
    if ( ProxImpl_E50_guard(me->impl) ) {
        ProxImpl_E50_WT_set_Carrier_Only_Duration(me->impl);
        ProxImpl_E50_NOTIFY_S61_no_data_transferred_during_contact_period(me->impl);
        ProxImpl_E50_SWITCH_RECEIVE_TO_TRANSMIT(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case VALID_FRAME_SIG:
            if ( ProxImpl_E46_guard(me->impl) ) {
        return Q_TRAN(&Prox_HalfDuplex_S60_DataServicesReceive);
    }
    if ( ProxImpl_E68_guard(me->impl) ) {
        ProxImpl_E68_SET_TRANSMITTER_PARAMETERS_FROM_CVB(me->impl);
        ProxImpl_E68_Y_set_0(me->impl);
        ProxImpl_E68_PERSISTENCE_set_false(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S60_DataServicesReceive);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case RECEIVE_TOKEN_SET_CONTROL_PARAMETERS_SIG:
            ProxImpl_E49_WT_set_Carrier_Only_Duration(me->impl);
    ProxImpl_E49_SWITCH_RECEIVE_TO_TRANSMIT(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);

        return Q_HANDLED();
    
    case RECEIVE_COMM_CHANGE_SIG:
            ProxImpl_E69_CVB_set_TRANSMITTER_AND_RECEIVER_PARAMETERS(me->impl);
    ProxImpl_E69_NEED_PLCW_set_true(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);

        return Q_HANDLED();
    
    case RECEIVE_RNMD_SIG:
            if ( ProxImpl_E58_guard(me->impl) ) {
        ProxImpl_E58_SET_MODE_INACTIVE(me->impl);
        ProxImpl_E58_X_set_0(me->impl);
        ProxImpl_E58_NOTIFY_end_of_session_octets_received(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S1_Inactive);
    }
    if ( ProxImpl_E59_guard(me->impl) ) {
        ProxImpl_E59_X_set_3(me->impl);
        ProxImpl_E59_WT_set_Carrier_Only_Duration(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);
    }
    if ( ProxImpl_E60_guard(me->impl) ) {
        ProxImpl_E60_X_set_4(me->impl);
        ProxImpl_E60_WT_set_Carrier_Only_Duration(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S62_WaitForCarrier
 */
QState Prox_HalfDuplex_S62_WaitForCarrier (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S62_WAITFORCARRIER;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case CARRIER_LOCK_TRUE_SIG:
            ProxImpl_E47_no_effect(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S61_AwaitingFirstFrame);

        return Q_HANDLED();
    
    case WT_TIMEOUT_RECEIVE_DURATION_SIG:
            if ( ProxImpl_E50_guard(me->impl) ) {
        ProxImpl_E50_WT_set_Carrier_Only_Duration(me->impl);
        ProxImpl_E50_NOTIFY_S62_no_carrier_received_for_contact_period(me->impl);
        ProxImpl_E50_SWITCH_RECEIVE_TO_TRANSMIT(me->impl);
        return Q_TRAN(&Prox_HalfDuplex_S51_RadiateCarrierOnly);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}

/**
 * State HalfDuplex_S80_Reconnect
 */
QState Prox_HalfDuplex_S80_Reconnect (Prox *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = PROX_HALFDUPLEX_S80_RECONNECT;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case WT_TIMEOUT_RECONNECT_WAIT_DURATION_SIG:
            ProxImpl_E84_TRANSMIT_set_on(me->impl);
    ProxImpl_E84_WT_set_Carrier_Only_Duration(me->impl);
    ProxImpl_E84_PERSISTENCE_set_true(me->impl);
    ProxImpl_E84_CVB_set_HAIL_directives(me->impl);
    return Q_TRAN(&Prox_HalfDuplex_S11_StartHailAction);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&Prox_HalfDuplex);
}
