/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (c) 2025-2026 Rocket Chip Project
 * Hooks of the order probe machine (test only). */
#ifndef MACHIMPL_H_
#define MACHIMPL_H_
#include <qf_port.h>
typedef struct MachImpl { QActive *active; } MachImpl;
void MachImpl_set_qactive(MachImpl *self, QActive *active);
void MachImpl_eA(MachImpl *self);
void MachImpl_xA(MachImpl *self);
void MachImpl_eB(MachImpl *self);
void MachImpl_tA(MachImpl *self);
#endif
