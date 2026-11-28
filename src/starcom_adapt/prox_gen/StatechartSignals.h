/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by STARS (qf backend, commit b2f356d99f3a35596631adb63ab51d5ba2af9e51, patches 01 to 03 of tools/stars_prox) from
 * docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml via tools/stars_prox/convert.py
 * input chart sha256 e5b60597663864075eb30c0d537e5979b4981aae70bfc4fc636394f776509793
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
    WT_TIMEOUT_TAIL_DURATION_SIG,  /* 18 */
    WT_TIMEOUT_RECEIVE_DURATION_SIG,  /* 19 */
    RECEIVE_TOKEN_SET_CONTROL_PARAMETERS_SIG,  /* 20 */
    CARRIER_LOSS_TIMER_EXPIRES_SIG,  /* 21 */
    RECEIVE_COMM_CHANGE_SIG,  /* 22 */
    RECEIVE_RNMD_SIG,  /* 23 */
    CARRIER_LOCK_TRUE_SIG,  /* 24 */
    WT_TIMEOUT_RECONNECT_WAIT_DURATION_SIG,  /* 25 */
    RECEIVE_LNMD_SIG,  /* 26 */
    LOCAL_SET_MODE_INACTIVE_SIG,  /* 27 */
    COMM_CHANGE_LIFETIME_EXPIRES_SIG,  /* 28 */
    /* Maximum signal id */
    Q_BAIL_SIG = 0x7FFFFFF-1 /* Internal: terminate region/submachine */,
    MAX_SIG    = 0x7FFFFFF   /* Last possible ID! */
};
#endif /* STATECHARTSIGNALS_H_ */
