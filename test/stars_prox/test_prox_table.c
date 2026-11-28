/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (c) 2025-2026 Rocket Chip Project
 *
 * Host test (C11) for the generated Prox machine (src/starcom_adapt/prox_gen), built by test/CMakeLists.txt.
 * The hooks here are test doubles made by tools/stars_prox/harness/gen_harness.py from the same chart rows.
 * Host test (C11) for STARS output of the book chart. Table = independent interpreter of the committed chart rows
 * (gen_harness.py). For every (leaf, trigger, variable assignment): reach the leaf, set the variables, dispatch, and compare
 * the next state, the X/Y variables and the hook log. A second pass calls the leaf handler directly and compares its return class
 * (S = super, U = Q_UNHANDLED, H = Q_HANDLED, T = Q_TRAN). */
#include <stdio.h>
#include <string.h>
#include "qp_port.h"
#include "StatechartSignals.h"
#include "Prox.h"
#include "ProxImpl.h"
#include "cases.inc"

static Prox g_sm; static ProxImpl g_impl;
static void reset(void) { ProxImplTest_reset(&g_impl); (void)Prox_Constructor(&g_sm, &g_impl, 0); QASM_INIT(&g_sm, (void const *)0, 0U); ProxImplTest_clearLog(); }
static void setv(int i) { int K = i % 2; i /= 2; int C = i % 2; i /= 2; int N = i % 2; i /= 2; int Y = i % 4; int X = i / 4; ProxImplTest_setVars(&g_impl, X, Y, N, C, K); }
static void getv(int *x, int *y, int *n) { ProxImplTest_getVars(&g_impl, x, y, n); }
static void dispatch(int sig) { QEvt e = QEVT_INITIALIZER(sig); QASM_DISPATCH(&g_sm, &e, 0U); }
static int leafIndex(int en) { for (int i = 0; i < kNumLeaves; ++i) { if (kLeafEnum[i] == en) { return i; } } return -1; }
static int reachLeaf(int l) {
    reset();
    for (const Step *s = kReach[l]; s->sig != -1; ++s) { setv(s->vars); dispatch(kSigEnum[s->sig]); }
    return leafIndex((int)Prox_getCurrentState(&g_sm)) == l;
}
static void logStr(char *b, size_t n) { b[0] = 0; for (int i = 0; i < ProxImplTest_logSize(); ++i) { if (i) { strncat(b, ",", n - strlen(b) - 1); } strncat(b, ProxImplTest_logAt(i), n - strlen(b) - 1); } }
static char retClass(QState r) { return r == Q_RET_SUPER ? 'S' : r == Q_RET_UNHANDLED ? 'U' : r == Q_RET_HANDLED ? 'H' : (r == Q_RET_TRAN) ? 'T' : '?'; }
int main(int argc, char **argv) {
    int verbose = argc > 1;
    int unreach = 0, n = 0, bad = 0, badState = 0, badVars = 0, badLog = 0, badRet = 0, shown = 0, shownS = 0;
    static int pairBad[kNumLeaves][kNumSigs];
    for (int l = 0; l < kNumLeaves; ++l) { if (!reachLeaf(l)) { ++unreach; printf("UNREACHABLE %s\n", kLeafNames[l]); } }
    for (int c = 0; c < kNumCases; ++c) {
        const Case *k = &kCases[c]; const Out *o = &kOuts[k->out];
        if (!reachLeaf(k->leaf)) { continue; }
        setv(k->vars); ProxImplTest_clearLog(); dispatch(kSigEnum[k->sig]);
        int got = leafIndex((int)Prox_getCurrentState(&g_sm)); int x, y, nn; getv(&x, &y, &nn); char lg[512]; logStr(lg, sizeof lg);
        int sOk = got == o->dst, vOk = x == o->x && y == o->y && nn == o->n, lOk = strcmp(lg, kLogs[o->log]) == 0;
        ++n;
        if (!sOk) { ++badState; } if (!vOk) { ++badVars; } if (!lOk) { ++badLog; }
        if (verbose && !sOk && shownS < 4) { ++shownS; printf("STATE-DIFF %s + %s vars=%d (X,Y,NEED_PLCW,CarrierLock,CALLER = %d,%d,%d,%d,%d): want dst=%s log=[%s] got dst=%s log=[%s]\n", kLeafNames[k->leaf], kSigNames[k->sig], k->vars, (k->vars/32), (k->vars/8)%4, (k->vars/4)%2, (k->vars/2)%2, k->vars%2, kLeafNames[o->dst], kLogs[o->log], kLeafNames[got < 0 ? 0 : got], lg); }
        if (!(sOk && vOk && lOk)) {
            ++bad; ++pairBad[k->leaf][k->sig];
            if (verbose && shown < 12) { ++shown; printf("DIFF %s + %s vars=%d: want dst=%s X=%d Y=%d log=[%s]  got dst=%s X=%d Y=%d log=[%s]\n", kLeafNames[k->leaf], kSigNames[k->sig], k->vars, kLeafNames[o->dst], o->x, o->y, kLogs[o->log], kLeafNames[got < 0 ? 0 : got], x, y, lg); }
        }
        /* second pass: leaf handler return class */
        (void)reachLeaf(k->leaf); setv(k->vars); { QEvt e = QEVT_INITIALIZER(kSigEnum[k->sig]); QState r = kHandlers[k->leaf](&g_sm, &e); static const char cl[] = "SUHT"; if (retClass(r) != cl[k->ret]) { ++badRet; } }
    }
    printf("cases run=%d  unreachable leaves=%d\n", n, unreach);
    printf("mismatching cases=%d  (state=%d, X/Y/NEED_PLCW=%d, hook log=%d)   leaf-handler return class mismatches=%d\n", bad, badState, badVars, badLog, badRet);
    int pairs = 0; for (int l = 0; l < kNumLeaves; ++l) { for (int s = 0; s < kNumSigs; ++s) { if (pairBad[l][s]) { ++pairs; if (verbose) { printf("  BAD PAIR %s + %s : %d cases\n", kLeafNames[l], kSigNames[s], pairBad[l][s]); } } } }
    printf("distinct (leaf, trigger) pairs with a mismatch=%d\n", pairs);
    return (bad || badRet || unreach) ? 1 : 0;
}
