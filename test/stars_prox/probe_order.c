/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (c) 2025-2026 Rocket Chip Project
 *
 * Order probe (rule 3.D). The generated Mach machine (gen/, made by STARS from tools/stars_prox/probes/order) has a
 * transition StA --GO / tA()--> StB, an exit action xA on StA and an entry action eB on StB. UML order is exit,
 * transition action, entry. QEP order runs the transition action FIRST. This test pins what the toolchain does today:
 * tA, xA, eB. If a STARS or QP change alters it, this fails and 3.D must be re-read. The Prox chart has no exit
 * hooks, so it does not depend on the order; this probe is the guard that keeps it so. */
#include <stdio.h>
#include <string.h>

#include "qp_port.h"
#include "StatechartSignals.h"
#include "Mach.h"
#include "MachImpl.h"

static const char *g_log[8];
static int g_n;

void MachImpl_set_qactive(MachImpl *s, QActive *a) { s->active = a; }
void MachImpl_eA(MachImpl *s) { (void)s; g_log[g_n++] = "eA"; }
void MachImpl_xA(MachImpl *s) { (void)s; g_log[g_n++] = "xA"; }
void MachImpl_eB(MachImpl *s) { (void)s; g_log[g_n++] = "eB"; }
void MachImpl_tA(MachImpl *s) { (void)s; g_log[g_n++] = "tA"; }

int main(void) {
    static Mach m;
    static MachImpl im;
    (void)Mach_Constructor(&m, &im, 0);
    QASM_INIT(&m, (void const *)0, 0U);
    g_n = 0;
    QEvt e = QEVT_INITIALIZER(GO_SIG);
    QASM_DISPATCH(&m, &e, 0U);
    static const char *const want[] = {"tA", "xA", "eB"};
    int ok = g_n == 3;
    for (int i = 0; ok && i < 3; ++i) { ok = strcmp(g_log[i], want[i]) == 0; }
    printf("order on StA --GO/tA--> StB:");
    for (int i = 0; i < g_n; ++i) { printf(" %s", g_log[i]); }
    printf("  (QEP order: transition action first)  %s\n", ok ? "ok" : "CHANGED");
    return ok ? 0 : 1;
}
