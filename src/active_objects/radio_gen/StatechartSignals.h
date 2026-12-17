/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_radio/RadioTransceiver.plantuml (hand-written)
 * input chart sha256 9d68965018fd824ac09dc4a9b1cd5754e60b0068137d6475385cfc86ce67a88c
 * Regenerate: python tools/stars_radio/regenerate.py   Check: python tools/stars_radio/regenerate.py --check
 */
#ifndef STATECHARTSIGNALS_H_
#define STATECHARTSIGNALS_H_

enum StatechartSignals {
    /* "During" signal */
    DURING = Q_USER_SIG,

    /* User defined signals */
    EV_CONFIG_REQ_SIG,  /* 5 */
    EV_TX_REQ_SIG,  /* 6 */
    EV_CONTROLS_SIG,  /* 7 */
    EV_TICK_SIG,  /* 8 */
    EV_RETUNE_DONE_SIG,  /* 9 */
    /* Maximum signal id */
    Q_BAIL_SIG = 0x7FFFFFF-1 /* Internal: terminate region/submachine */,
    MAX_SIG    = 0x7FFFFFF   /* Last possible ID! */
};
#endif /* STATECHARTSIGNALS_H_ */
