// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Compat shim, hand-written. The STARS qf backend emits the QP 4.x API (QEvent, QHsm_init). The vendored engine is
// QP/C 8.1.3 (lib/qep). This header is found before any QP header when the generated Prox.c is compiled, so the
// generated file needs no edit. It is on the include path of the generated machine only.
#ifndef PROX_COMPAT_QF_PORT_H_
#define PROX_COMPAT_QF_PORT_H_

#include "qp_port.h"

typedef QEvt QEvent;  // 4.x name for QEvt

#endif  // PROX_COMPAT_QF_PORT_H_
