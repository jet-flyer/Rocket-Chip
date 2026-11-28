/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Order probe: STARS output for tools/stars_prox/probes/order/Mach.plantuml
 * (STARS commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03). Regenerate: python tools/stars_prox/regenerate.py */
#ifndef MACH_H_
#define MACH_H_

#include <stdbool.h>
#include <qf_port.h>
#include <qassert.h>
#include <StatechartSignals.h>
#include <MachImpl.h>

/**
 * Enumerate all the states that the state machine may be in at any given time.
 * An addition to the Samek pattern, state enums facilitate convenient
 * query of current state a State Machine is in at a given moment.
 */
typedef enum Mach_state {
    MACH__TOP__, /* Top = 0 */
    MACH_STA,    /* State = 1 */
    MACH_STB,    /* State = 2 */
} Mach_state;

/**
 * Declare the state machine struct, encapsulating the extended state variables.
 * It tracks any timers, owned orthogonal regions, history states, substates.
 */
typedef struct Mach {
    QActive super;  // C-style inheritance
    QActive *active;  // containing machine if this is a submachine instance
    MachImpl *impl;
    enum Mach_state myState;
} Mach;

/** 
 * Mach Constructor
 *
 * This State machine constructor is responsible for initializing
 * the object, allocating and initializing any orthogonal regions, 
 * and initializing the timers.
 */
Mach *Mach_Constructor (Mach *me, MachImpl *implObj, QActive *active);

/**
  * Returns the instance of the Implementation class for this QActive.
  */
MachImpl *Mach_getImpl (Mach *me);

/**
 * Returns the unique enum representing the current state of this machine.
 */
Mach_state Mach_getCurrentState (Mach *me);

/**
 * Method to initialize state machine to the initial pseudostate
 */
QState Mach_initial (Mach *me, QEvent *e);

/**
 * State-handler methods
 */
QState Mach_StA (Mach *me, QEvent *e);     
QState Mach_StB (Mach *me, QEvent *e);     

#endif /* MACH_H_ */
