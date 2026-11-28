// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Compat shim, hand-written. The STARS qf backend includes the QP 4.x <qassert.h>. In QP/C 8.x the assertion
// macros come in through qp_port.h (qsafe.h), so this file adds nothing. See qf_port.h.
#ifndef PROX_COMPAT_QASSERT_H_
#define PROX_COMPAT_QASSERT_H_

#include "qp_port.h"

#endif  // PROX_COMPAT_QASSERT_H_
