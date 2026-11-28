/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Order probe: STARS output for tools/stars_prox/probes/order/Mach.plantuml
 * (STARS commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03). Regenerate: python tools/stars_prox/regenerate.py */
#ifndef STATECHARTSIGNALS_H_
#define STATECHARTSIGNALS_H_

enum StatechartSignals {
    /* "During" signal */
    DURING = Q_USER_SIG,

    /* User defined signals */
    GO_SIG,  /* 5 */
    /* Maximum signal id */
    Q_BAIL_SIG = 0x7FFFFFF-1 /* Internal: terminate region/submachine */,
    MAX_SIG    = 0x7FFFFFF   /* Last possible ID! */
};
#endif /* STATECHARTSIGNALS_H_ */
