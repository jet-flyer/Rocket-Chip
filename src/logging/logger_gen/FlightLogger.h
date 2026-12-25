/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_logger/FlightLogger.plantuml (hand-written)
 * input chart sha256 721793d86954fe7568fee03332e0b222dce13112c07258f1553940959f664b2f
 * Regenerate: python tools/stars_logger/regenerate.py   Check: python tools/stars_logger/regenerate.py --check
 */
#ifndef FLIGHTLOGGER_H_
#define FLIGHTLOGGER_H_

#include <stdbool.h>
#include <qf_port.h>
#include <qassert.h>
#include <StatechartSignals.h>
#include <FlightLoggerImpl.h>

/**
 * Enumerate all the states that the state machine may be in at any given time.
 * An addition to the Samek pattern, state enums facilitate convenient
 * query of current state a State Machine is in at a given moment.
 */
typedef enum FlightLogger_state {
    FLIGHTLOGGER__TOP__, /* Top = 0 */
    FLIGHTLOGGER_ACTIVE,    /* State = 1 */
    FLIGHTLOGGER_ACTIVE_IDLE,    /* State = 2 */
    FLIGHTLOGGER_ACTIVE_ARMED,    /* State = 3 */
    FLIGHTLOGGER_ACTIVE_LOGGING,    /* State = 4 */
    FLIGHTLOGGER_ACTIVE_STOPPED,    /* State = 5 */
    FLIGHTLOGGER_ACTIVE_FULL,    /* State = 6 */
} FlightLogger_state;

/**
 * Declare the state machine struct, encapsulating the extended state variables.
 * It tracks any timers, owned orthogonal regions, history states, substates.
 */
typedef struct FlightLogger {
    QActive super;  // C-style inheritance
    QActive *active;  // containing machine if this is a submachine instance
    FlightLoggerImpl *impl;
    enum FlightLogger_state myState;
} FlightLogger;

/** 
 * FlightLogger Constructor
 *
 * This State machine constructor is responsible for initializing
 * the object, allocating and initializing any orthogonal regions, 
 * and initializing the timers.
 */
FlightLogger *FlightLogger_Constructor (FlightLogger *me, FlightLoggerImpl *implObj, QActive *active);

/**
  * Returns the instance of the Implementation class for this QActive.
  */
FlightLoggerImpl *FlightLogger_getImpl (FlightLogger *me);

/**
 * Returns the unique enum representing the current state of this machine.
 */
FlightLogger_state FlightLogger_getCurrentState (FlightLogger *me);

/**
 * Method to initialize state machine to the initial pseudostate
 */
QState FlightLogger_initial (FlightLogger *me, QEvent *e);

/**
 * State-handler methods
 */
QState FlightLogger_Active (FlightLogger *me, QEvent *e);     
QState FlightLogger_Active_Idle (FlightLogger *me, QEvent *e);     
QState FlightLogger_Active_Armed (FlightLogger *me, QEvent *e);     
QState FlightLogger_Active_Logging (FlightLogger *me, QEvent *e);     
QState FlightLogger_Active_Stopped (FlightLogger *me, QEvent *e);     
QState FlightLogger_Active_Full (FlightLogger *me, QEvent *e);     

#endif /* FLIGHTLOGGER_H_ */
