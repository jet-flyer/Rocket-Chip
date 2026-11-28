/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Order probe: STARS output for tools/stars_prox/probes/order/Mach.plantuml
 * (STARS commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03). Regenerate: python tools/stars_prox/regenerate.py */
    
#include <assert.h>
#include <Mach.h>
#include <MachImpl.h>

/**
 * Mach Constructor
 */
Mach *Mach_Constructor (Mach *me, MachImpl *implObj, QActive *active) {
    QActive_ctor((QActive *)me, (QStateHandler )&Mach_initial);
    me->impl = implObj;
    if (0 == active) {  // self IS the active object
        me->active = (QActive *)me;
    } else {  // set containing machine as active object
        me->active = active;
    }
    MachImpl_set_qactive(me->impl, me->active);  // give impl access to parent QActive

    // State is initially at TOP
    me->myState = MACH__TOP__;

    return me;
}

MachImpl *Mach_getImpl (Mach *me) {
    return me->impl;
}

Mach_state Mach_getCurrentState (Mach *me) {
    return me->myState;
}

/**
 * Initial pseudostate of the state machine.
 *
 * This routine handles initial events of the state-machine.
 */
QState Mach_initial (Mach *me, QEvent *e) {
    return Q_TRAN(&Mach_StA);

}
    
/**
 * State StA
 */
QState Mach_StA (Mach *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = MACH_STA;
        MachImpl_eA(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        MachImpl_xA(me->impl);
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    case GO_SIG:
            MachImpl_tA(me->impl);
    return Q_TRAN(&Mach_StB);

        return Q_HANDLED();
    
    }
    return Q_SUPER(&QHsm_top);
}

/**
 * State StB
 */
QState Mach_StB (Mach *me, QEvent *e) {

    switch (e->sig) {

    case Q_ENTRY_SIG:
        me->myState = MACH_STB;
        MachImpl_eB(me->impl);
        return Q_HANDLED();

    case Q_EXIT_SIG:
        
        return Q_HANDLED();
        
    case Q_INIT_SIG:
        
        break;


    }
    return Q_SUPER(&QHsm_top);
}
