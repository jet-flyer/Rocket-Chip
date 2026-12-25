// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
//
// QEP glue running the STARS-generated FlightLogger HSM.

#include "logger_hsm_run.h"

#include <stddef.h>
#include <string.h>

#include "FlightLogger.h"
#include "FlightLoggerImpl.h"
#include "StatechartSignals.h"

typedef struct LoggerHsmOpaque {
    FlightLogger sm;
    FlightLoggerImpl impl;
} LoggerHsmOpaque;

_Static_assert(sizeof(LoggerHsmOpaque) <= sizeof(LoggerHsmHandle),
               "LoggerHsmHandle::opaque too small for LoggerHsmOpaque");

typedef struct LoggerLeafSpec {
    FlightLogger_state state;
    QState (*handler)(FlightLogger*, QEvent*);
} LoggerLeafSpec;

static const LoggerLeafSpec kLoggerLeaves[LOGGER_HSM_STATE_COUNT] = {
    {FLIGHTLOGGER_ACTIVE_IDLE, &FlightLogger_Active_Idle},
    {FLIGHTLOGGER_ACTIVE_ARMED, &FlightLogger_Active_Armed},
    {FLIGHTLOGGER_ACTIVE_LOGGING, &FlightLogger_Active_Logging},
    {FLIGHTLOGGER_ACTIVE_STOPPED, &FlightLogger_Active_Stopped},
    {FLIGHTLOGGER_ACTIVE_FULL, &FlightLogger_Active_Full},
};

static int signal_for_logger_event(LoggerHsmEvent ev) {
    switch (ev) {
    case LOGGER_HSM_EV_ARM:
        return EV_ARM_SIG;
    case LOGGER_HSM_EV_DISARM:
        return EV_DISARM_SIG;
    case LOGGER_HSM_EV_ERASE_REQ:
        return EV_ERASE_REQ_SIG;
    case LOGGER_HSM_EV_LANDED:
        return EV_LANDED_SIG;
    case LOGGER_HSM_EV_MANUAL_START:
        return EV_MANUAL_START_SIG;
    case LOGGER_HSM_EV_MEDIA_FULL:
        return EV_MEDIA_FULL_SIG;
    case LOGGER_HSM_EV_RECOVERY_START:
        return EV_RECOVERY_START_SIG;
    case LOGGER_HSM_EV_RESET_IDLE:
        return EV_RESET_IDLE_SIG;
    case LOGGER_HSM_EV_STOP_REQ:
        return EV_STOP_REQ_SIG;
    case LOGGER_HSM_EV_TICK:
        return EV_TICK_SIG;
    case LOGGER_HSM_EV_TRIGGER:
        return EV_TRIGGER_SIG;
    case LOGGER_HSM_EV_COUNT:
    default:
        return Q_EMPTY_SIG;
    }
}

static LoggerHsmState leaf_from_logger_state(FlightLogger_state st) {
    for (int i = 0; i < (int)LOGGER_HSM_STATE_COUNT; ++i) {
        if (kLoggerLeaves[i].state == st) {
            return (LoggerHsmState)i;
        }
    }
    return LOGGER_HSM_IDLE;
}

void logger_hsm_init(LoggerHsmHandle* h, const LoggerHsmHooks* hooks, void* ctx) {
    LoggerHsmOpaque* obj = (LoggerHsmOpaque*)(void*)h->opaque;
    memset(obj, 0, sizeof(*obj));
    obj->impl.hooks = hooks;
    obj->impl.ctx = ctx;
    (void)FlightLogger_Constructor(&obj->sm, &obj->impl, 0);
    QASM_INIT(&obj->sm, (void*)0, 0U);
}

void logger_hsm_seed_state(LoggerHsmHandle* h, LoggerHsmState leaf) {
    if ((unsigned)leaf >= (unsigned)LOGGER_HSM_STATE_COUNT) {
        leaf = LOGGER_HSM_IDLE;
    }
    LoggerHsmOpaque* obj = (LoggerHsmOpaque*)(void*)h->opaque;
    QAsm* const asmp = &obj->sm.super.super;
    asmp->state.fun = (QStateHandler)kLoggerLeaves[leaf].handler;
#ifndef Q_UNSAFE
    asmp->temp.uint = (uintptr_t)(~asmp->state.uint);
#else
    asmp->temp.fun = asmp->state.fun;
#endif
    obj->sm.myState = kLoggerLeaves[leaf].state;
}

LoggerHsmState logger_hsm_dispatch(LoggerHsmHandle* h, LoggerHsmEvent ev) {
    LoggerHsmOpaque* obj = (LoggerHsmOpaque*)(void*)h->opaque;
    const QEvt e = QEVT_INITIALIZER(signal_for_logger_event(ev));
    QASM_DISPATCH(&obj->sm, &e, 0U);
    return leaf_from_logger_state(obj->sm.myState);
}

LoggerHsmState logger_hsm_state(const LoggerHsmHandle* h) {
    const LoggerHsmOpaque* obj = (const LoggerHsmOpaque*)(const void*)h->opaque;
    return leaf_from_logger_state(obj->sm.myState);
}
