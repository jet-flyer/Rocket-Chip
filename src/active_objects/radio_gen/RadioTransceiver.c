/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_radio/RadioTransceiver.plantuml (hand-written)
 * input chart sha256 9d68965018fd824ac09dc4a9b1cd5754e60b0068137d6475385cfc86ce67a88c
 * Regenerate: python tools/stars_radio/regenerate.py   Check: python tools/stars_radio/regenerate.py --check
 */
    
#include <assert.h>
#include <RadioTransceiver.h>
#include <RadioTransceiverImpl.h>

/**
 * RadioTransceiver Constructor
 */
RadioTransceiver *RadioTransceiver_Constructor (RadioTransceiver *me, RadioTransceiverImpl *implObj, QActive *active) {
    QActive_ctor((QActive *)me, (QStateHandler )&RadioTransceiver_initial);
    me->impl = implObj;
    if (0 == active) {  // self IS the active object
        me->active = (QActive *)me;
    } else {  // set containing machine as active object
        me->active = active;
    }
    RadioTransceiverImpl_set_qactive(me->impl, me->active);  // give impl access to parent QActive

    // State is initially at TOP
    me->myState = RADIOTRANSCEIVER__TOP__;

    return me;
}

RadioTransceiverImpl *RadioTransceiver_getImpl (RadioTransceiver *me) {
    return me->impl;
}

RadioTransceiver_state RadioTransceiver_getCurrentState (RadioTransceiver *me) {
    return me->myState;
}

/**
 * Initial pseudostate of the state machine.
 *
 * This routine handles initial events of the state-machine.
 */
QState RadioTransceiver_initial (RadioTransceiver *me, QEvent *e) {
    return Q_TRAN(&RadioTransceiver_Active);

}
    
/**
 * State Active
 */
QState RadioTransceiver_Active (RadioTransceiver *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = RADIOTRANSCEIVER_ACTIVE;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
            return Q_TRAN(&RadioTransceiver_Active_Off);

        break;


    case EV_TX_REQ_SIG:
            RadioTransceiverImpl_act_hold_tx(me->impl);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&QHsm_top);
}

/**
 * State Active_Off
 */
QState RadioTransceiver_Active_Off (RadioTransceiver *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = RADIOTRANSCEIVER_ACTIVE_OFF;
        RadioTransceiverImpl_on_enter_off(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_CONFIG_REQ_SIG:
            if ( RadioTransceiverImpl_guard_initialized(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Retune);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_TX_REQ_SIG:
            if ( RadioTransceiverImpl_guard_can_start_tx(me->impl) ) {
        RadioTransceiverImpl_act_start_tx(me->impl);
        return Q_TRAN(&RadioTransceiver_Active_TxModulated);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_CONTROLS_SIG:
            if ( RadioTransceiverImpl_guard_want_retune(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Retune);
    }
    if ( RadioTransceiverImpl_guard_want_tx_carrier(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_TxCarrierOnly);
    }
    if ( RadioTransceiverImpl_guard_want_rx(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_RxListening);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_TICK_SIG:
            if ( RadioTransceiverImpl_guard_has_held_tx_ready(me->impl) ) {
        RadioTransceiverImpl_act_start_held_tx(me->impl);
        return Q_TRAN(&RadioTransceiver_Active_TxModulated);
    }
    if ( RadioTransceiverImpl_guard_want_rx(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_RxListening);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&RadioTransceiver_Active);
}

/**
 * State Active_RxListening
 */
QState RadioTransceiver_Active_RxListening (RadioTransceiver *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = RADIOTRANSCEIVER_ACTIVE_RXLISTENING;
        RadioTransceiverImpl_on_enter_rx(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        RadioTransceiverImpl_on_exit_rx(me->impl);
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_CONFIG_REQ_SIG:
            return Q_TRAN(&RadioTransceiver_Active_Retune);

        return Q_HANDLED();
    
    case EV_TX_REQ_SIG:
            if ( RadioTransceiverImpl_guard_can_start_tx(me->impl) ) {
        RadioTransceiverImpl_act_start_tx(me->impl);
        return Q_TRAN(&RadioTransceiver_Active_TxModulated);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_CONTROLS_SIG:
            if ( RadioTransceiverImpl_guard_want_tx_carrier(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_TxCarrierOnly);
    }
    if ( RadioTransceiverImpl_guard_want_off(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Off);
    }
    if ( RadioTransceiverImpl_guard_want_retune(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Retune);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_TICK_SIG:
            if ( RadioTransceiverImpl_guard_want_off(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Off);
    }
    if ( RadioTransceiverImpl_guard_want_retune(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Retune);
    }
    if ( RadioTransceiverImpl_guard_rx_tick_started_tx(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_TxModulated);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&RadioTransceiver_Active);
}

/**
 * State Active_TxCarrierOnly
 */
QState RadioTransceiver_Active_TxCarrierOnly (RadioTransceiver *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = RADIOTRANSCEIVER_ACTIVE_TXCARRIERONLY;
        RadioTransceiverImpl_on_enter_tx_carrier(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        RadioTransceiverImpl_on_exit_tx_carrier(me->impl);
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_CONTROLS_SIG:
            if ( RadioTransceiverImpl_guard_want_tx_mod_start(me->impl) ) {
        RadioTransceiverImpl_act_start_tx_from_carrier(me->impl);
        return Q_TRAN(&RadioTransceiver_Active_TxModulated);
    }
    if ( RadioTransceiverImpl_guard_want_retune(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Retune);
    }
    if ( RadioTransceiverImpl_guard_want_rx(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_RxListening);
    }
    if ( RadioTransceiverImpl_guard_want_off(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Off);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_TICK_SIG:
            if ( RadioTransceiverImpl_guard_tx_hard_fault(me->impl) ) {
        RadioTransceiverImpl_act_handle_tx_fault(me->impl);
        return Q_TRAN(&RadioTransceiver_Active_Off);
    }
    if ( RadioTransceiverImpl_guard_want_tx_mod_start(me->impl) ) {
        RadioTransceiverImpl_act_start_tx_from_carrier(me->impl);
        return Q_TRAN(&RadioTransceiver_Active_TxModulated);
    }
    if ( RadioTransceiverImpl_guard_want_off(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Off);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&RadioTransceiver_Active);
}

/**
 * State Active_TxModulated
 */
QState RadioTransceiver_Active_TxModulated (RadioTransceiver *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = RADIOTRANSCEIVER_ACTIVE_TXMODULATED;
        RadioTransceiverImpl_on_enter_tx_mod(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        RadioTransceiverImpl_on_exit_tx_mod(me->impl);
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_TICK_SIG:
            if ( RadioTransceiverImpl_guard_tx_done_need_retune(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Retune);
    }
    if ( RadioTransceiverImpl_guard_tx_done_want_carrier(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_TxCarrierOnly);
    }
    if ( RadioTransceiverImpl_guard_tx_done_want_rx(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_RxListening);
    }
    if ( RadioTransceiverImpl_guard_tx_done_want_off(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Off);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&RadioTransceiver_Active);
}

/**
 * State Active_Retune
 */
QState RadioTransceiver_Active_Retune (RadioTransceiver *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = RADIOTRANSCEIVER_ACTIVE_RETUNE;
        RadioTransceiverImpl_on_enter_retune(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_CONFIG_REQ_SIG:
            return Q_TRAN(&RadioTransceiver_Active_Retune);

        return Q_HANDLED();
    
    case EV_RETUNE_DONE_SIG:
            if ( RadioTransceiverImpl_guard_has_held_tx_ready(me->impl) ) {
        RadioTransceiverImpl_act_start_held_tx(me->impl);
        return Q_TRAN(&RadioTransceiver_Active_TxModulated);
    }
    if ( RadioTransceiverImpl_guard_want_tx_carrier(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_TxCarrierOnly);
    }
    if ( RadioTransceiverImpl_guard_want_rx(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_RxListening);
    }
    if ( RadioTransceiverImpl_guard_want_off(me->impl) ) {
        return Q_TRAN(&RadioTransceiver_Active_Off);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&RadioTransceiver_Active);
}
