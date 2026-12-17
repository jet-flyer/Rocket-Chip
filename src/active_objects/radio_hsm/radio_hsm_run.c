// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// QEP glue running the STARS-generated RadioTransceiver HSM.

#include "radio_hsm_run.h"

#include <stddef.h>
#include <string.h>

#include "RadioTransceiver.h"
#include "RadioTransceiverImpl.h"
#include "StatechartSignals.h"

typedef struct RadioHsmOpaque {
    RadioTransceiver sm;
    RadioTransceiverImpl impl;
} RadioHsmOpaque;

_Static_assert(sizeof(RadioHsmOpaque) <= sizeof(RadioHsmHandle),
               "RadioHsmHandle::opaque too small for RadioHsmOpaque");

typedef struct LeafSpec {
    RadioTransceiver_state state;
    QState (*handler)(RadioTransceiver*, QEvent*);
} LeafSpec;

static const LeafSpec kLeaves[RADIO_HSM_STATE_COUNT] = {
    {RADIOTRANSCEIVER_ACTIVE_OFF, &RadioTransceiver_Active_Off},
    {RADIOTRANSCEIVER_ACTIVE_RXLISTENING, &RadioTransceiver_Active_RxListening},
    {RADIOTRANSCEIVER_ACTIVE_TXCARRIERONLY, &RadioTransceiver_Active_TxCarrierOnly},
    {RADIOTRANSCEIVER_ACTIVE_TXMODULATED, &RadioTransceiver_Active_TxModulated},
    {RADIOTRANSCEIVER_ACTIVE_RETUNE, &RadioTransceiver_Active_Retune},
};

static int signal_for_event(RadioHsmEvent ev) {
    switch (ev) {
    case RADIO_HSM_EV_CONTROLS:
        return EV_CONTROLS_SIG;
    case RADIO_HSM_EV_TX_REQ:
        return EV_TX_REQ_SIG;
    case RADIO_HSM_EV_CONFIG_REQ:
        return EV_CONFIG_REQ_SIG;
    case RADIO_HSM_EV_RETUNE_DONE:
        return EV_RETUNE_DONE_SIG;
    case RADIO_HSM_EV_TICK:
        return EV_TICK_SIG;
    case RADIO_HSM_EV_COUNT:
    default:
        return Q_EMPTY_SIG;
    }
}

static RadioHsmState leaf_from_state(RadioTransceiver_state st) {
    for (int i = 0; i < (int)RADIO_HSM_STATE_COUNT; ++i) {
        if (kLeaves[i].state == st) {
            return (RadioHsmState)i;
        }
    }
    return RADIO_HSM_OFF;
}

void radio_hsm_init(RadioHsmHandle* h, const RadioHsmHooks* hooks, void* ctx) {
    RadioHsmOpaque* obj = (RadioHsmOpaque*)(void*)h->opaque;
    memset(obj, 0, sizeof(*obj));
    obj->impl.hooks = hooks;
    obj->impl.ctx = ctx;
    (void)RadioTransceiver_Constructor(&obj->sm, &obj->impl, 0);
    QASM_INIT(&obj->sm, (void*)0, 0U);
}

void radio_hsm_seed_state(RadioHsmHandle* h, RadioHsmState leaf) {
    if ((unsigned)leaf >= (unsigned)RADIO_HSM_STATE_COUNT) {
        leaf = RADIO_HSM_OFF;
    }
    RadioHsmOpaque* obj = (RadioHsmOpaque*)(void*)h->opaque;
    QAsm* const asmp = &obj->sm.super.super;
    asmp->state.fun = (QStateHandler)kLeaves[leaf].handler;
#ifndef Q_UNSAFE
    asmp->temp.uint = (uintptr_t)(~asmp->state.uint);
#else
    asmp->temp.fun = asmp->state.fun;
#endif
    obj->sm.myState = kLeaves[leaf].state;
}

RadioHsmState radio_hsm_dispatch(RadioHsmHandle* h, RadioHsmEvent ev) {
    RadioHsmOpaque* obj = (RadioHsmOpaque*)(void*)h->opaque;
    const QEvt e = QEVT_INITIALIZER(signal_for_event(ev));
    QASM_DISPATCH(&obj->sm, &e, 0U);
    return leaf_from_state(obj->sm.myState);
}

RadioHsmState radio_hsm_state(const RadioHsmHandle* h) {
    const RadioHsmOpaque* obj = (const RadioHsmOpaque*)(const void*)h->opaque;
    return leaf_from_state(obj->sm.myState);
}
