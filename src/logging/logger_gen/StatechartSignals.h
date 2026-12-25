/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_logger/FlightLogger.plantuml (hand-written)
 * input chart sha256 721793d86954fe7568fee03332e0b222dce13112c07258f1553940959f664b2f
 * Regenerate: python tools/stars_logger/regenerate.py   Check: python tools/stars_logger/regenerate.py --check
 */
#ifndef STATECHARTSIGNALS_H_
#define STATECHARTSIGNALS_H_

enum StatechartSignals {
    /* "During" signal */
    DURING = Q_USER_SIG,

    /* User defined signals */
    EV_ERASE_REQ_SIG,  /* 5 */
    EV_ARM_SIG,  /* 6 */
    EV_MANUAL_START_SIG,  /* 7 */
    EV_RECOVERY_START_SIG,  /* 8 */
    EV_TRIGGER_SIG,  /* 9 */
    EV_DISARM_SIG,  /* 10 */
    EV_MEDIA_FULL_SIG,  /* 11 */
    EV_LANDED_SIG,  /* 12 */
    EV_TICK_SIG,  /* 13 */
    EV_STOP_REQ_SIG,  /* 14 */
    EV_RESET_IDLE_SIG,  /* 15 */
    /* Maximum signal id */
    Q_BAIL_SIG = 0x7FFFFFF-1 /* Internal: terminate region/submachine */,
    MAX_SIG    = 0x7FFFFFF   /* Last possible ID! */
};
#endif /* STATECHARTSIGNALS_H_ */
