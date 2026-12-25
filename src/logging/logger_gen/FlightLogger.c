/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_logger/FlightLogger.plantuml (hand-written)
 * input chart sha256 721793d86954fe7568fee03332e0b222dce13112c07258f1553940959f664b2f
 * Regenerate: python tools/stars_logger/regenerate.py   Check: python tools/stars_logger/regenerate.py --check
 */
    
#include <assert.h>
#include <FlightLogger.h>
#include <FlightLoggerImpl.h>

/**
 * FlightLogger Constructor
 */
FlightLogger *FlightLogger_Constructor (FlightLogger *me, FlightLoggerImpl *implObj, QActive *active) {
    QActive_ctor((QActive *)me, (QStateHandler )&FlightLogger_initial);
    me->impl = implObj;
    if (0 == active) {  // self IS the active object
        me->active = (QActive *)me;
    } else {  // set containing machine as active object
        me->active = active;
    }
    FlightLoggerImpl_set_qactive(me->impl, me->active);  // give impl access to parent QActive

    // State is initially at TOP
    me->myState = FLIGHTLOGGER__TOP__;

    return me;
}

FlightLoggerImpl *FlightLogger_getImpl (FlightLogger *me) {
    return me->impl;
}

FlightLogger_state FlightLogger_getCurrentState (FlightLogger *me) {
    return me->myState;
}

/**
 * Initial pseudostate of the state machine.
 *
 * This routine handles initial events of the state-machine.
 */
QState FlightLogger_initial (FlightLogger *me, QEvent *e) {
    return Q_TRAN(&FlightLogger_Active);

}
    
/**
 * State Active
 */
QState FlightLogger_Active (FlightLogger *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = FLIGHTLOGGER_ACTIVE;
        
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
            return Q_TRAN(&FlightLogger_Active_Idle);

        break;


    }
    return Q_SUPER(&QHsm_top);
}

/**
 * State Active_Idle
 */
QState FlightLogger_Active_Idle (FlightLogger *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = FLIGHTLOGGER_ACTIVE_IDLE;
        FlightLoggerImpl_on_enter_idle(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_ERASE_REQ_SIG:
            if ( FlightLoggerImpl_guard_can_erase(me->impl) ) {
        FlightLoggerImpl_act_begin_erase(me->impl);
        return Q_HANDLED();
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_ARM_SIG:
            if ( FlightLoggerImpl_guard_has_space(me->impl) ) {
        FlightLoggerImpl_act_prepare_armed(me->impl);
        return Q_TRAN(&FlightLogger_Active_Armed);
    }
    if ( FlightLoggerImpl_guard_storage_full(me->impl) ) {
        FlightLoggerImpl_act_mark_full(me->impl);
        return Q_TRAN(&FlightLogger_Active_Full);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_MANUAL_START_SIG:
            if ( FlightLoggerImpl_guard_has_space(me->impl) ) {
        FlightLoggerImpl_act_open_manual_session(me->impl);
        return Q_TRAN(&FlightLogger_Active_Logging);
    }
    if ( FlightLoggerImpl_guard_storage_full(me->impl) ) {
        FlightLoggerImpl_act_mark_full(me->impl);
        return Q_TRAN(&FlightLogger_Active_Full);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_RECOVERY_START_SIG:
            if ( FlightLoggerImpl_guard_has_space(me->impl) ) {
        FlightLoggerImpl_act_open_recovery_session(me->impl);
        return Q_TRAN(&FlightLogger_Active_Logging);
    }
    if ( FlightLoggerImpl_guard_storage_full(me->impl) ) {
        FlightLoggerImpl_act_mark_full(me->impl);
        return Q_TRAN(&FlightLogger_Active_Full);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&FlightLogger_Active);
}

/**
 * State Active_Armed
 */
QState FlightLogger_Active_Armed (FlightLogger *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = FLIGHTLOGGER_ACTIVE_ARMED;
        FlightLoggerImpl_on_enter_armed(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        FlightLoggerImpl_on_exit_armed(me->impl);
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_TRIGGER_SIG:
            if ( FlightLoggerImpl_guard_has_space(me->impl) ) {
        FlightLoggerImpl_act_open_triggered_session(me->impl);
        return Q_TRAN(&FlightLogger_Active_Logging);
    }
    if ( FlightLoggerImpl_guard_storage_full(me->impl) ) {
        FlightLoggerImpl_act_mark_full(me->impl);
        return Q_TRAN(&FlightLogger_Active_Full);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_DISARM_SIG:
            FlightLoggerImpl_act_discard_pretrigger(me->impl);
    return Q_TRAN(&FlightLogger_Active_Idle);

        return Q_HANDLED();
    
    case EV_MEDIA_FULL_SIG:
            FlightLoggerImpl_act_mark_full(me->impl);
    return Q_TRAN(&FlightLogger_Active_Full);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&FlightLogger_Active);
}

/**
 * State Active_Logging
 */
QState FlightLogger_Active_Logging (FlightLogger *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = FLIGHTLOGGER_ACTIVE_LOGGING;
        FlightLoggerImpl_on_enter_logging(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        FlightLoggerImpl_on_exit_logging(me->impl);
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_LANDED_SIG:
            FlightLoggerImpl_act_start_post_landing(me->impl);

        return Q_HANDLED();
    
    case EV_TICK_SIG:
            if ( FlightLoggerImpl_guard_post_landing_elapsed(me->impl) ) {
        FlightLoggerImpl_act_close_stopped(me->impl);
        return Q_TRAN(&FlightLogger_Active_Stopped);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    case EV_STOP_REQ_SIG:
            FlightLoggerImpl_act_close_stopped(me->impl);
    return Q_TRAN(&FlightLogger_Active_Stopped);

        return Q_HANDLED();
    
    case EV_DISARM_SIG:
            FlightLoggerImpl_act_close_stopped(me->impl);
    return Q_TRAN(&FlightLogger_Active_Stopped);

        return Q_HANDLED();
    
    case EV_MEDIA_FULL_SIG:
            FlightLoggerImpl_act_close_full(me->impl);
    return Q_TRAN(&FlightLogger_Active_Full);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&FlightLogger_Active);
}

/**
 * State Active_Stopped
 */
QState FlightLogger_Active_Stopped (FlightLogger *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = FLIGHTLOGGER_ACTIVE_STOPPED;
        FlightLoggerImpl_on_enter_stopped(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_RESET_IDLE_SIG:
            FlightLoggerImpl_act_reset_idle(me->impl);
    return Q_TRAN(&FlightLogger_Active_Idle);

        return Q_HANDLED();
    
    case EV_DISARM_SIG:
            FlightLoggerImpl_act_reset_idle(me->impl);
    return Q_TRAN(&FlightLogger_Active_Idle);

        return Q_HANDLED();
    
    case EV_ARM_SIG:
            if ( FlightLoggerImpl_guard_has_space(me->impl) ) {
        FlightLoggerImpl_act_prepare_armed(me->impl);
        return Q_TRAN(&FlightLogger_Active_Armed);
    }
    if ( FlightLoggerImpl_guard_storage_full(me->impl) ) {
        FlightLoggerImpl_act_mark_full(me->impl);
        return Q_TRAN(&FlightLogger_Active_Full);
    }

#ifdef Q_UNHANDLED
        return Q_UNHANDLED();
#else
        break;
#endif
    
    }
    return Q_SUPER(&FlightLogger_Active);
}

/**
 * State Active_Full
 */
QState FlightLogger_Active_Full (FlightLogger *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = FLIGHTLOGGER_ACTIVE_FULL;
        FlightLoggerImpl_on_enter_full(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case EV_RESET_IDLE_SIG:
            FlightLoggerImpl_act_reset_idle(me->impl);
    return Q_TRAN(&FlightLogger_Active_Idle);

        return Q_HANDLED();
    
    case EV_DISARM_SIG:
            FlightLoggerImpl_act_reset_idle(me->impl);
    return Q_TRAN(&FlightLogger_Active_Idle);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&FlightLogger_Active);
}
