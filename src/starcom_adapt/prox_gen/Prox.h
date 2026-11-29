/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_prox/ProxHalfDuplex.plantuml (hand-written; checked by tools/stars_prox/prox_check.py)
 * input chart sha256 9a1f50509ffa0f7f2d8e9c105a6f37e262f7e59aaab31b52472a80c2487d9f84
 * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check
 */
#ifndef PROX_H_
#define PROX_H_

#include <stdbool.h>
#include <qf_port.h>
#include <qassert.h>
#include <StatechartSignals.h>
#include <ProxImpl.h>

/**
 * Enumerate all the states that the state machine may be in at any given time.
 * An addition to the Samek pattern, state enums facilitate convenient
 * query of current state a State Machine is in at a given moment.
 */
typedef enum Prox_state {
    PROX__TOP__, /* Top = 0 */
    PROX_HALFDUPLEX,    /* State = 1 */
    PROX_HALFDUPLEX_S1_INACTIVE,    /* State = 2 */
    PROX_HALFDUPLEX_S2_WAITINGFORHAIL,    /* State = 3 */
    PROX_HALFDUPLEX_S11_STARTHAILACTION,    /* State = 4 */
    PROX_HALFDUPLEX_S12_SENDHAILACQUISITION,    /* State = 5 */
    PROX_HALFDUPLEX_S13_SENDHAILDIRECTIVES,    /* State = 6 */
    PROX_HALFDUPLEX_S14_SENDHAILTAIL,    /* State = 7 */
    PROX_HALFDUPLEX_S36_WAITFORHAILRESPONSE,    /* State = 8 */
    PROX_HALFDUPLEX_S50_DATASERVICESSEND,    /* State = 9 */
    PROX_HALFDUPLEX_S51_RADIATECARRIERONLY,    /* State = 10 */
    PROX_HALFDUPLEX_S52_RADIATEACQUISITIONIDLE,    /* State = 11 */
    PROX_HALFDUPLEX_S54_TERMINATEREPLY,    /* State = 12 */
    PROX_HALFDUPLEX_S55_TAILBEFOREQUIT,    /* State = 13 */
    PROX_HALFDUPLEX_S56_TOKENPASSORCOMMCHANGE,    /* State = 14 */
    PROX_HALFDUPLEX_S58_TAILBEFORESWITCH,    /* State = 15 */
    PROX_HALFDUPLEX_S60_DATASERVICESRECEIVE,    /* State = 16 */
    PROX_HALFDUPLEX_S61_AWAITINGFIRSTFRAME,    /* State = 17 */
    PROX_HALFDUPLEX_S62_WAITFORCARRIER,    /* State = 18 */
    PROX_HALFDUPLEX_S80_RECONNECT,    /* State = 19 */
} Prox_state;

/**
 * Declare the state machine struct, encapsulating the extended state variables.
 * It tracks any timers, owned orthogonal regions, history states, substates.
 */
typedef struct Prox {
    QActive super;  // C-style inheritance
    QActive *active;  // containing machine if this is a submachine instance
    ProxImpl *impl;
    enum Prox_state myState;
} Prox;

/** 
 * Prox Constructor
 *
 * This State machine constructor is responsible for initializing
 * the object, allocating and initializing any orthogonal regions, 
 * and initializing the timers.
 */
Prox *Prox_Constructor (Prox *me, ProxImpl *implObj, QActive *active);

/**
  * Returns the instance of the Implementation class for this QActive.
  */
ProxImpl *Prox_getImpl (Prox *me);

/**
 * Returns the unique enum representing the current state of this machine.
 */
Prox_state Prox_getCurrentState (Prox *me);

/**
 * Method to initialize state machine to the initial pseudostate
 */
QState Prox_initial (Prox *me, QEvent *e);

/**
 * State-handler methods
 */
QState Prox_HalfDuplex (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S1_Inactive (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S2_WaitingForHail (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S11_StartHailAction (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S12_SendHailAcquisition (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S13_SendHailDirectives (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S14_SendHailTail (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S36_WaitForHailResponse (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S50_DataServicesSend (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S51_RadiateCarrierOnly (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S52_RadiateAcquisitionIdle (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S54_TerminateReply (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S55_TailBeforeQuit (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S56_TokenPassOrCOMMCHANGE (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S58_TailBeforeSwitch (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S60_DataServicesReceive (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S61_AwaitingFirstFrame (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S62_WaitForCarrier (Prox *me, QEvent *e);     
QState Prox_HalfDuplex_S80_Reconnect (Prox *me, QEvent *e);     

#endif /* PROX_H_ */
