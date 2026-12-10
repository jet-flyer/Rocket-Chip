// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written. See prox_run.h. The seeding writes the QAsm current-state fields the way QHsm_init_ does at the end
// of the initial transition (qep_hsm.c: state.fun = the leaf; temp = its dual inverse when FuSa checks are on).
// prox_table_test runs every (leaf, event, variables) case twice, once reached by events and once seeded here, and
// they must agree. A QP upgrade that changes these fields fails that test.
#include "prox_run.h"

#include <stddef.h>

#include "Prox.h"
#include "ProxImpl.h"
#include "StatechartSignals.h"

typedef struct LeafRow {
  Prox_state state;
  QState (*handler)(Prox *, QEvent *);
} LeafRow;

// Index = ProxLeaf. Every name is generated: a rename or removal is a compile error here.
static const LeafRow kLeaf[PROX_LEAF_COUNT] = {
    {PROX_HALFDUPLEX_S1_INACTIVE, &Prox_HalfDuplex_S1_Inactive},
    {PROX_HALFDUPLEX_S2_WAITINGFORHAIL, &Prox_HalfDuplex_S2_WaitingForHail},
    {PROX_HALFDUPLEX_S11_STARTHAILACTION, &Prox_HalfDuplex_S11_StartHailAction},
    {PROX_HALFDUPLEX_S12_SENDHAILACQUISITION, &Prox_HalfDuplex_S12_SendHailAcquisition},
    {PROX_HALFDUPLEX_S13_SENDHAILDIRECTIVES, &Prox_HalfDuplex_S13_SendHailDirectives},
    {PROX_HALFDUPLEX_S14_SENDHAILTAIL, &Prox_HalfDuplex_S14_SendHailTail},
    {PROX_HALFDUPLEX_S36_WAITFORHAILRESPONSE, &Prox_HalfDuplex_S36_WaitForHailResponse},
    {PROX_HALFDUPLEX_S50_DATASERVICESSEND, &Prox_HalfDuplex_S50_DataServicesSend},
    {PROX_HALFDUPLEX_S51_RADIATECARRIERONLY, &Prox_HalfDuplex_S51_RadiateCarrierOnly},
    {PROX_HALFDUPLEX_S52_RADIATEACQUISITIONIDLE, &Prox_HalfDuplex_S52_RadiateAcquisitionIdle},
    {PROX_HALFDUPLEX_S54_TERMINATEREPLY, &Prox_HalfDuplex_S54_TerminateReply},
    {PROX_HALFDUPLEX_S55_TAILBEFOREQUIT, &Prox_HalfDuplex_S55_TailBeforeQuit},
    {PROX_HALFDUPLEX_S56_TOKENPASSORCOMMCHANGE, &Prox_HalfDuplex_S56_TokenPassOrCOMMCHANGE},
    {PROX_HALFDUPLEX_S58_TAILBEFORESWITCH, &Prox_HalfDuplex_S58_TailBeforeSwitch},
    {PROX_HALFDUPLEX_S60_DATASERVICESRECEIVE, &Prox_HalfDuplex_S60_DataServicesReceive},
    {PROX_HALFDUPLEX_S61_AWAITINGFIRSTFRAME, &Prox_HalfDuplex_S61_AwaitingFirstFrame},
    {PROX_HALFDUPLEX_S62_WAITFORCARRIER, &Prox_HalfDuplex_S62_WaitForCarrier},
    {PROX_HALFDUPLEX_S80_RECONNECT, &Prox_HalfDuplex_S80_Reconnect},
};

void ProxImpl_set_qactive(ProxImpl *self, QActive *active) {
  self->active = active;
}

static int signalOf(ProxEvent ev) {
  switch (ev) {
    case PROX_EV_LOCAL_COMM_CHANGE:
      return LOCAL_COMM_CHANGE_SIG;
    case PROX_EV_RECEIVE_COMM_CHANGE:
      return RECEIVE_COMM_CHANGE_SIG;
    case PROX_EV_NO_FRAMES_PENDING:
      return NO_FRAMES_PENDING_SIG;
    case PROX_EV_WT_TIMEOUT_TAIL_IDLE:
      return WT_TIMEOUT_TAIL_IDLE_DURATION_SIG;
    case PROX_EV_VALID_FRAME:
      return VALID_FRAME_SIG;
    case PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES:
      return COMM_CHANGE_LIFETIME_EXPIRES_SIG;
    case PROX_EV_WT_TIMEOUT_ACQUISITION_IDLE:
      return WT_TIMEOUT_ACQUISITION_IDLE_DURATION_SIG;
    case PROX_EV_CARRIER_LOCK_TRUE:
      return CARRIER_LOCK_TRUE_SIG;
    case PROX_EV_TOKEN_PASS_ATTEMPTS_EXCEEDED:
      return TOKEN_PASS_ATTEMPTS_EXCEEDED_MAXIMUM_FAILED_TOKEN_PASSES_SIG;
    case PROX_EV_CARRIER_LOSS_TIMER_EXPIRES:
      return CARRIER_LOSS_TIMER_EXPIRES_SIG;
    case PROX_EV_WT_TIMEOUT_RECONNECT_WAIT:
      return WT_TIMEOUT_RECONNECT_WAIT_DURATION_SIG;
    case PROX_EV_COUNT:
    default:
      return Q_EMPTY_SIG;
  }
}

ProxLeaf prox_run(ProxLeaf from, ProxEvent ev, void *mac, void const *request, ProxRunResult *out) {
  Prox sm;
  ProxImpl impl = {0};
  impl.mac = mac;
  impl.request = request;
  (void)Prox_Constructor(&sm, &impl, 0);
  // Seed: the machine is in `from`, as if the initial transition and the events before it had run.
  QAsm *const asmp = &sm.super.super;
  asmp->state.fun = (QStateHandler)kLeaf[from].handler;
#ifndef Q_UNSAFE
  asmp->temp.uint = (uintptr_t)(~asmp->state.uint);  // QP_DIS_UPDATE in qp_pkg.h
#else
  asmp->temp.fun = asmp->state.fun;
#endif
  sm.myState = kLeaf[from].state;

  const QEvt e = QEVT_INITIALIZER(signalOf(ev));
  QASM_DISPATCH(&sm, &e, 0U);

  ProxLeaf after = from;
  for (int i = 0; i < (int)PROX_LEAF_COUNT; ++i) {
    if (kLeaf[i].state == sm.myState) {
      after = (ProxLeaf)i;
    }
  }
  if (out != NULL) {
    out->leaf_after = after;
    out->refused = impl.refused;
    out->effect_n = impl.effect_n;
    out->effects_lost = impl.effects_lost;
    for (uint8_t i = 0; i < impl.effect_n; ++i) {
      out->effects[i] = impl.effects[i];
    }
    out->hook_n = impl.hook_n;
    for (uint8_t i = 0; i < impl.hook_n; ++i) {
      out->hooks[i] = impl.hooks[i];
    }
  }
  return after;
}
