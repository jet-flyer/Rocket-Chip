// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written. The context every hook of the generated Prox machine receives (the generated Prox.h includes this
// file). Plain C so that the generated C file can use it. The hooks themselves are C++ (prox_*_impl.cpp).
//
// The machine owns no state of its own. Every dispatch is seeded from MacSession::state (prox_comm.cpp), and the
// hooks read and write MacSession. That keeps one source of truth for X, Y, the Comm Value Buffer and the state.
#ifndef PROX_IMPL_H_
#define PROX_IMPL_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#include <qf_port.h>

#include "prox_run.h"  // PROX_EFFECT_CAP

// Mechanical effects (WT loads, TX/RX switches, directive queueing, ...) belong to the owner of the mechanics, not
// to a hook. A hook that cannot do the work itself records the hook name here, in order, for that owner.

typedef struct ProxImpl {
  QActive *active;      // set by the generated constructor
  void *mac;            // starcom::ccsds::MacSession *, valid during one dispatch
  void const *request;  // starcom::ccsds::MacCommValue const *: the value carried by the event, or NULL
  const char *effects[PROX_EFFECT_CAP];  // requested mechanical effects (hook names)
  uint8_t effect_n;
  uint8_t effects_lost;
  const char *hooks[PROX_EFFECT_CAP];  // hook names, in call order
  uint8_t hook_n;
  bool refused;  // PA2 reply "change in progress" was given
} ProxImpl;

void ProxImpl_set_qactive(ProxImpl *self, QActive *active);

static inline void ProxImpl_note_hook(ProxImpl *self, const char *name) {
  if ((self == NULL) || (name == NULL)) {
    return;
  }
  if (self->hook_n < PROX_EFFECT_CAP) {
    self->hooks[self->hook_n++] = name;
  }
}

#ifdef __cplusplus
}
#endif

#include "prox_hooks.h"  // generated: prototypes of every hook the generated code calls

#endif  // PROX_IMPL_H_
