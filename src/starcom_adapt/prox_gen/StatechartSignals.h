/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * tools/stars_prox/ProxHalfDuplex.plantuml (hand-written; checked by tools/stars_prox/prox_check.py)
 * input chart sha256 3412c6b608cc54079f3734a5579fd5981dc21ca836e273cab19bc5c7be4eb55f
 * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check
 */
#ifndef STATECHARTSIGNALS_H_
#define STATECHARTSIGNALS_H_

enum StatechartSignals {
    /* "During" signal */
    DURING = Q_USER_SIG,

    /* User defined signals */
    LOCAL_SET_MODE_CONNECTING_L_SIG,  /* 5 */
    LOCAL_SET_MODE_CONNECTING_T_SIG,  /* 6 */
    HAIL_RECEIVED_SIG,  /* 7 */
    WT_TIMEOUT_CARRIER_ONLY_DURATION_SIG,  /* 8 */
    WT_TIMEOUT_ACQUISITION_IDLE_DURATION_SIG,  /* 9 */
    OUTPUT_FIFO_EMPTY_SIG,  /* 10 */
    WT_TIMEOUT_TAIL_IDLE_DURATION_SIG,  /* 11 */
    WT_TIMEOUT_HAIL_WAIT_DURATION_SIG,  /* 12 */
    VALID_FRAME_SIG,  /* 13 */
    WT_TIMEOUT_SEND_DURATION_SIG,  /* 14 */
    LOCAL_COMM_CHANGE_SIG,  /* 15 */
    NO_FRAMES_PENDING_SIG,  /* 16 */
    TOKEN_PASS_ATTEMPTS_EXCEEDED_MAXIMUM_FAILED_TOKEN_PASSES_SIG,  /* 17 */
    WT_TIMEOUT_RECEIVE_DURATION_SIG,  /* 18 */
    RECEIVE_TOKEN_SET_CONTROL_PARAMETERS_SIG,  /* 19 */
    CARRIER_LOSS_TIMER_EXPIRES_SIG,  /* 20 */
    RECEIVE_COMM_CHANGE_SIG,  /* 21 */
    RECEIVE_RNMD_SIG,  /* 22 */
    CARRIER_LOCK_TRUE_SIG,  /* 23 */
    WT_TIMEOUT_RECONNECT_WAIT_DURATION_SIG,  /* 24 */
    RECEIVE_LNMD_SIG,  /* 25 */
    LOCAL_SET_MODE_INACTIVE_SIG,  /* 26 */
    COMM_CHANGE_LIFETIME_EXPIRES_SIG,  /* 27 */
    /* Maximum signal id */
    Q_BAIL_SIG = 0x7FFFFFF-1 /* Internal: terminate region/submachine */,
    MAX_SIG    = 0x7FFFFFF   /* Last possible ID! */
};
#endif /* STATECHARTSIGNALS_H_ */
