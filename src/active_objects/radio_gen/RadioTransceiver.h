/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_radio/RadioTransceiver.plantuml (hand-written)
 * input chart sha256 9d68965018fd824ac09dc4a9b1cd5754e60b0068137d6475385cfc86ce67a88c
 * Regenerate: python tools/stars_radio/regenerate.py   Check: python tools/stars_radio/regenerate.py --check
 */
#ifndef RADIOTRANSCEIVER_H_
#define RADIOTRANSCEIVER_H_

#include <stdbool.h>
#include <qf_port.h>
#include <qassert.h>
#include <StatechartSignals.h>
#include <RadioTransceiverImpl.h>

/**
 * Enumerate all the states that the state machine may be in at any given time.
 * An addition to the Samek pattern, state enums facilitate convenient
 * query of current state a State Machine is in at a given moment.
 */
typedef enum RadioTransceiver_state {
    RADIOTRANSCEIVER__TOP__, /* Top = 0 */
    RADIOTRANSCEIVER_ACTIVE,    /* State = 1 */
    RADIOTRANSCEIVER_ACTIVE_OFF,    /* State = 2 */
    RADIOTRANSCEIVER_ACTIVE_RXLISTENING,    /* State = 3 */
    RADIOTRANSCEIVER_ACTIVE_TXCARRIERONLY,    /* State = 4 */
    RADIOTRANSCEIVER_ACTIVE_TXMODULATED,    /* State = 5 */
    RADIOTRANSCEIVER_ACTIVE_RETUNE,    /* State = 6 */
} RadioTransceiver_state;

/**
 * Declare the state machine struct, encapsulating the extended state variables.
 * It tracks any timers, owned orthogonal regions, history states, substates.
 */
typedef struct RadioTransceiver {
    QActive super;  // C-style inheritance
    QActive *active;  // containing machine if this is a submachine instance
    RadioTransceiverImpl *impl;
    enum RadioTransceiver_state myState;
} RadioTransceiver;

/** 
 * RadioTransceiver Constructor
 *
 * This State machine constructor is responsible for initializing
 * the object, allocating and initializing any orthogonal regions, 
 * and initializing the timers.
 */
RadioTransceiver *RadioTransceiver_Constructor (RadioTransceiver *me, RadioTransceiverImpl *implObj, QActive *active);

/**
  * Returns the instance of the Implementation class for this QActive.
  */
RadioTransceiverImpl *RadioTransceiver_getImpl (RadioTransceiver *me);

/**
 * Returns the unique enum representing the current state of this machine.
 */
RadioTransceiver_state RadioTransceiver_getCurrentState (RadioTransceiver *me);

/**
 * Method to initialize state machine to the initial pseudostate
 */
QState RadioTransceiver_initial (RadioTransceiver *me, QEvent *e);

/**
 * State-handler methods
 */
QState RadioTransceiver_Active (RadioTransceiver *me, QEvent *e);     
QState RadioTransceiver_Active_Off (RadioTransceiver *me, QEvent *e);     
QState RadioTransceiver_Active_RxListening (RadioTransceiver *me, QEvent *e);     
QState RadioTransceiver_Active_TxCarrierOnly (RadioTransceiver *me, QEvent *e);     
QState RadioTransceiver_Active_TxModulated (RadioTransceiver *me, QEvent *e);     
QState RadioTransceiver_Active_Retune (RadioTransceiver *me, QEvent *e);     

#endif /* RADIOTRANSCEIVER_H_ */
