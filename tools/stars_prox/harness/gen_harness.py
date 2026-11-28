#!/usr/bin/env python3
"""Generate the host harness for STARS output of the book chart.
Usage  : gen_harness.py <rows.json> <outdir>
Inputs : rows.json (made by convert.py from the committed chart, row order = chart order)
Outputs: <outdir>/ProxImpl.h, prox_impl.c (hooks: log + guard expressions copied from the chart text), cases.inc
The expected results come from an independent interpreter of the chart rows (UML semantics: first true guard in the
leaf wins; none true -> bubble to the root; internal = no exit/entry; entry hook runs on entry to S50).
Nothing here edits generated code."""
import json, re, sys, os, itertools, collections
rows_json, var = sys.argv[1], sys.argv[2]
D = json.load(open(rows_json))
rows, ROOT = D["rows"], D["root"]
leaves = list(D["states"].keys())
os.makedirs(var, exist_ok=True)
sigs = []
for r in rows:
    if r["sig"] and r["sig"] not in sigs: sigs.append(r["sig"])
# ---------------- python interpreter -----------------
def pyexpr(g, cur):
    e = g.replace("&&", " and ").replace("||", " or ")
    e = re.sub(r"\btrue\b", "1", e); e = re.sub(r"\bfalse\b", "0", e)
    e = re.sub(r"\bstate\b", "CUR", e)
    e = re.sub(r"\b(S\d+)\b", lambda m: repr(m.group(1)), e)
    return e
def gtrue(r, v, cur):
    if not r["guard"]: return True
    env = dict(X=v["X"], Y=v["Y"], NEED_PLCW=v["N"], CarrierLock=v["C"], CALLER=v["K"], CUR=cur.split("_")[0])
    return bool(eval(pyexpr(r["guard"], cur), {}, env))
ENTRY = [r for r in rows if r["kind"] == "entry"][0]
ENTRY_STATE = ENTRY["src_n"]
MUT = re.compile(r"^(X|Y|NEED_PLCW):=(\d+|true|false)$")
def apply_effects(r, v, log):
    for fn, txt in zip(r["effect_fns"], r["effects"]):
        log.append(fn)
        m = MUT.match(txt)
        if m:
            k = {"X": "X", "Y": "Y", "NEED_PLCW": "N"}[m.group(1)]
            val = {"true": 1, "false": 0}.get(m.group(2), None)
            v[k] = val if val is not None else int(m.group(2))
def order_in_state(s, sig):  # generated order: internal rows first, then external rows, each in chart order
    rs = [r for r in rows if r["src_n"] == s and r["sig"] == sig and r["kind"] in ("internal", "external")]
    return [r for r in rs if r["kind"] == "internal"] + [r for r in rs if r["kind"] == "external"]
def enter(target, v, log):
    if target == ENTRY_STATE:
        if v["Y"] in (1, 3):
            log.append("E64_entry:run")
            # effects of the entry row: Y:=2 (PERSISTENCE and CVB are not modelled variables)
            v["Y"] = 2
        else:
            log.append("E64_entry:skip")
def dispatch(cur, sig, v, nonexcl=None):
    v = dict(v); log = []
    for s in (cur, ROOT):
        cand = order_in_state(s, sig)
        tr = [r for r in cand if gtrue(r, v, cur)]
        if len(tr) > 1 and nonexcl is not None: nonexcl.add((s, sig, tuple(r["tag"] for r in tr)))
        if tr:
            r = tr[0]; apply_effects(r, v, log)
            if r["kind"] == "external":
                cur = r["dst_n"]; enter(cur, v, log)
            return cur, v, log, ("T" if r["kind"] == "external" else "H")
    return cur, v, log, "U"
def leaf_ret(cur, sig, v):  # what the LEAF handler itself should return
    cand = order_in_state(cur, sig)
    if not cand: return "S"
    tr = [r for r in cand if gtrue(r, v, cur)]
    if tr: return "T" if tr[0]["kind"] == "external" else "H"
    if any(r["guard"] for r in cand) and not any(not r["guard"] for r in cand): return "U"
    return "H"
X_, Y_, N_, C_, K_ = range(6), range(4), range(2), range(2), range(2)
def vidx(v): return (((v["X"] * 4 + v["Y"]) * 2 + v["N"]) * 2 + v["C"]) * 2 + v["K"]
def vdec(i):
    K = i % 2; i //= 2; C = i % 2; i //= 2; N = i % 2; i //= 2; Y = i % 4; X = i // 4
    return dict(X=X, Y=Y, N=N, C=C, K=K)
ALLV = [vdec(i) for i in range(6 * 4 * 2 * 2 * 2)]
# exclusivity of guards per (state, sig), without mutation
nonexcl = set()
for s in leaves + [ROOT]:
    for sig in sigs:
        for v in ALLV: dispatch(s, sig, v, nonexcl) if s != ROOT else None
        if s == ROOT:
            for v in ALLV:
                cand = order_in_state(ROOT, sig); tr = [r for r in cand if gtrue(r, v, ROOT)]
                if len(tr) > 1: nonexcl.add((ROOT, sig, tuple(r["tag"] for r in tr)))
# reach paths (BFS over leaves)
reach = {leaves[0] if False else D["init"]: []}
q = collections.deque([D["init"]])
while q:
    s = q.popleft()
    for sig in sigs:
        for v in ALLV:
            n, _, _, _ = dispatch(s, sig, v)
            if n != s and n not in reach:
                reach[n] = reach[s] + [(sig, v)]; q.append(n)
unreach = [l for l in leaves if l not in reach]
# expected-result table
outs, outidx, logs, logidx, cases = [], {}, [], {}, []
for s in leaves:
    if s not in reach: continue
    for si, sig in enumerate(sigs):
        for v in ALLV:
            n, nv, log, hk = dispatch(s, sig, v)
            ls = ",".join(log)
            if ls not in logidx: logidx[ls] = len(logs); logs.append(ls)
            o = (leaves.index(n), nv["X"], nv["Y"], nv["N"], logidx[ls], "THU".index(hk) if hk in "THU" else 2)
            if o not in outidx: outidx[o] = len(outs); outs.append(o)
            lr = leaf_ret(s, sig, v)
            cases.append((leaves.index(s), si, vidx(v), outidx[o], "SUHT".index(lr)))
def cs(x): return '"' + x.replace('"', '\\"') + '"'
with open(os.path.join(var, "cases.inc"), "w", newline="\n") as f:
    f.write("/* generated by gen_harness.py from the committed chart rows; do not edit */\n")
    f.write("enum { kNumLeaves = %d, kNumSigs = %d, kNumVars = %d, kNumCases = %d, kNumOuts = %d, kNumLogs = %d };\n" % (len(leaves), len(sigs), len(ALLV), len(cases), len(outs), len(logs)))
    f.write("static const char *const kLeafNames[kNumLeaves] = {%s};\n" % ",".join(cs(l) for l in leaves))
    f.write("static const int kLeafEnum[kNumLeaves] = {%s};\n" % ",".join("PROX_HALFDUPLEX_" + l.upper() for l in leaves))
    f.write("static const char *const kSigNames[kNumSigs] = {%s};\n" % ",".join(cs(x) for x in sigs))
    f.write("static const int kSigEnum[kNumSigs] = {%s};\n" % ",".join(x.upper() + "_SIG" for x in sigs))
    f.write("static const char *const kLogs[kNumLogs] = {%s};\n" % ",\n".join(cs(l) for l in logs))
    f.write("typedef struct { int dst, x, y, n, log, hk; } Out;\nstatic const Out kOuts[kNumOuts] = {%s};\n" % ",".join("{%d,%d,%d,%d,%d,%d}" % o for o in outs))
    f.write("typedef struct { int leaf, sig, vars, out, ret; } Case;\nstatic const Case kCases[kNumCases] = {%s};\n" % ",".join("{%d,%d,%d,%d,%d}" % c for c in cases))
    f.write("static QState (*const kHandlers[kNumLeaves])(Prox *, QEvent *) = {%s};\n" % ",".join("&Prox_HalfDuplex_" + l for l in leaves))
    # reach paths
    f.write("typedef struct { int sig, vars; } Step;\n")
    f.write("static const Step kReach[kNumLeaves][16] = {\n")
    for l in leaves:
        p = reach.get(l)
        if p is None: f.write("{{-1,0}},\n"); continue
        f.write("{" + ",".join("{%d,%d}" % (sigs.index(sg), vidx(v)) for sg, v in p) + ("," if p else "") + "{-1,0}},\n")
    f.write("};\n")
# hooks
fns_g = sorted({r["guard_fn"] for r in rows if r["guard_fn"]})
fns_a = sorted({fn for r in rows for fn in r["effect_fns"]})
H = ["/* generated by gen_harness.py: prototypes for the hooks the STARS output calls */", "#ifndef PROXIMPL_H_", "#define PROXIMPL_H_",
     "#include <stdbool.h>", "#include <qf_port.h>", "#include <qassert.h>",
     "typedef struct ProxImpl { QActive *active; int X, Y, NEED_PLCW, CarrierLock, CALLER; } ProxImpl;",
     "void ProxImpl_set_qactive(ProxImpl *self, QActive *active);"]
H += ["bool ProxImpl_%s(ProxImpl *self);" % g for g in fns_g]
H += ["void ProxImpl_%s(ProxImpl *self);" % a for a in fns_a] + ["void ProxImpl_E64_entry(ProxImpl *self);"]
H += ["void ProxImplTest_reset(ProxImpl *self);", "void ProxImplTest_setVars(ProxImpl *self, int x, int y, int n, int c, int k);",
      "void ProxImplTest_getVars(const ProxImpl *self, int *x, int *y, int *n);",
      "void ProxImplTest_clearLog(void);", "int ProxImplTest_logSize(void);", "const char *ProxImplTest_logAt(int i);", "#endif", ""]
open(os.path.join(var, "ProxImpl.h"), "w", newline="\n").write("\n".join(H))
def cexpr(g):
    e = re.sub(r"\btrue\b", "1", g); e = re.sub(r"\bfalse\b", "0", e)
    e = re.sub(r"\bstate\b", "cur", e)
    e = re.sub(r"\b(S\d+)\b", lambda m: "PROX_HALFDUPLEX_" + next(l for l in leaves if l.startswith(m.group(1) + "_")).upper(), e)
    for a, b in (("X", "self->X"), ("Y", "self->Y"), ("NEED_PLCW", "self->NEED_PLCW"), ("CarrierLock", "self->CarrierLock"), ("CALLER", "self->CALLER")):
        e = re.sub(r"(?<![\w>])%s(?!\w)" % a, b, e)
    return e
C = ['/* generated by gen_harness.py: hook bodies. Guards = the chart guard text. Effects = log + the X/Y/NEED_PLCW assignments. */',
     '#include <stddef.h>', '#include "Prox.h"', '#include "ProxImpl.h"',
     'static const char *g_log[64]; static int g_n;', 'static void rec(const char *s) { if (g_n < 64) { g_log[g_n++] = s; } }',
     'void ProxImpl_set_qactive(ProxImpl *self, QActive *active) { self->active = active; }',
     'static int curState(ProxImpl *self) { return (int)Prox_getCurrentState((Prox *)self->active); }']
done = set()
for r in rows:
    if r["guard_fn"] and r["guard_fn"] not in done:
        done.add(r["guard_fn"])
        C.append("bool ProxImpl_%s(ProxImpl *self) { const int cur = curState(self); (void)cur; return (%s) != 0; } /* %s */" % (r["guard_fn"], cexpr(r["guard"]), r["guard"]))
doneA = set()
for r in rows:
    for fn, txt in zip(r["effect_fns"], r["effects"]):
        if fn in doneA: continue
        doneA.add(fn); m = MUT.match(txt)
        body = 'rec("%s");' % fn
        if m:
            k = {"X": "X", "Y": "Y", "NEED_PLCW": "NEED_PLCW"}[m.group(1)]
            val = {"true": "1", "false": "0"}.get(m.group(2), m.group(2))
            body += " self->%s = %s;" % (k, val)
        C.append("void ProxImpl_%s(ProxImpl *self) { %s (void)self; } /* %s */" % (fn, body, txt))
C.append('void ProxImpl_E64_entry(ProxImpl *self) { if (self->Y == 1 || self->Y == 3) { rec("E64_entry:run"); self->Y = 2; } else { rec("E64_entry:skip"); } } /* [Y==1 || Y==3] / Y:=2; PERSISTENCE:=true; SET_RECEIVER_PARAMETERS_FROM_CVB (guard and effects live in this hook: Entry: takes no guard) */')
C += ['void ProxImplTest_reset(ProxImpl *self) { self->active = NULL; self->X = 0; self->Y = 0; self->NEED_PLCW = 0; self->CarrierLock = 0; self->CALLER = 0; g_n = 0; }',
      'void ProxImplTest_setVars(ProxImpl *self, int x, int y, int n, int c, int k) { self->X = x; self->Y = y; self->NEED_PLCW = n; self->CarrierLock = c; self->CALLER = k; }',
      'void ProxImplTest_getVars(const ProxImpl *self, int *x, int *y, int *n) { *x = self->X; *y = self->Y; *n = self->NEED_PLCW; }',
      'void ProxImplTest_clearLog(void) { g_n = 0; }', 'int ProxImplTest_logSize(void) { return g_n; }', 'const char *ProxImplTest_logAt(int i) { return g_log[i]; }', '']
open(os.path.join(var, "prox_impl.c"), "w", newline="\n").write("\n".join(C))
print("leaves", len(leaves), "sigs", len(sigs), "cases", len(cases), "outcomes", len(outs), "unique logs", len(logs), "unreachable", unreach)
print("non-exclusive guard groups (state, sig, rows):", sorted(nonexcl) if nonexcl else "none")
print("max reach path", max(len(p) for p in reach.values()))
