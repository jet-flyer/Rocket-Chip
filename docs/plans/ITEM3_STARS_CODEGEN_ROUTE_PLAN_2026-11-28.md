# Item 3: STARS generates the state machine (supersedes rule 3.B)

- **Date:** 2026-11-28 (America/Chicago)
- **Decision by:** Nathan (room, 2026-11-28 3:18 PM), option (a)
- **Supersedes:** section 3.B "Code route (locked)" of `ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md`, the "no codegen" line in 3.C, and 3.G's "not generated code". Section 3.F stops being history only: its trial result is now the generator verification record.
- **Does not change:** 3.A, 3.D (all of it), 3.E in spirit, 3.H scope, sections 4 to 13. The older plan file stays frozen. Read it together with this one.

## 1. What changes

| Old rule | New rule |
|---|---|
| 3.B: handlers hand-written in C++. STARS is not a build step. | STARS generates the QP handlers, the signal enum and the state enum from the book chart. Output is committed. STARS is still not a step of the firmware build. It runs only when someone regenerates (section 3). |
| 3.C: nothing is generated from the chart. | Flow is **book -> chart -> converter -> STARS -> committed C -> hand-written hook bodies**. The host test still checks the generated code against the chart through an independent interpreter. Nothing flows back from code to chart. |
| 3.G: handlers are native code. | The generated files are **generated code** under NPR 7150.2D SWE-146. The hook bodies are native code and meet `standards/CODING_STANDARDS.md`. |

## 2. Rules Nathan set

1. **Never hand-edit generated code.** A fix goes into the chart, the converter, a patch or the hook file. Then regenerate.
2. **Book references go around the generated code, not into it.** The converter writes a generated traceability header that maps every S, E, PA and PC id to its 211.0-B-6 table and page.
3. **Guard and action bodies are hand-written only because STARS emits calls, not bodies.** They live in their own impl files. Each hook carries a one-line book comment, for example `// E62, 211.0-B-6 Table 6-11 p.6-30`.

## 3. Route

1. Input: `docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml` (frozen, Duke-reviewed).
2. `tools/stars_prox/convert.py` renames states, events, guards and actions into the subset STARS parses, writes `Prox.plantuml`, `rows.json` and the traceability header. The book id sits in the guard and action names (`E62_guard`, `E62_Y_set_1`).
3. STARS qf backend, pinned commit `b2f356d99f3a35596631adb63ab51d5ba2af9e51`, with three patches, writes `Prox.c`, `Prox.h` and `StatechartSignals.h`.
   `tools/stars_prox/book_check.py` then checks the converted rows against `book_tables.md`, keyed by the E number: every book row is in the chart once per starting state, with the same from-state, to-state and X, Y, NEED_PLCW and Carrier Lock conditions. PA1 (two rows) and PA2 must be there. A transition drawn to the wrong target fails the check (negative test `test_book_check.py`).
4. `tools/stars_prox/regenerate.py` is the one script. Default run regenerates. `--check` regenerates into a scratch folder and diffs against the committed files.
5. Generated files carry a banner with the SHA-256 of the input chart. A ctest check fails if the banner hash does not match the chart.
6. Hand-written hooks implement the calls. The full approach, generator identity, verification and limits are in `docs/tools/STARS_CODEGEN_APPROACH.md`.

## 4. Rules that stay (3.D)

- **Guard false must bubble.** `Q_UNHANDLED()` when no branch handles. Patch 1 does this for external transitions. Patch 2 fixes the guarded internal transition case that patch 1 got wrong. Patch 3 makes STARS refuse a chart line it cannot parse instead of silently dropping the rest of the chart. The row-count check in `regenerate.py` stays as the second guard against truncation.
- **Self-transitions are internal.** E38, E44, E45, E53, E63 have no exit and no re-entry. E64 stays a guarded entry action on S50. STARS `Entry:` takes no guard, so E64's guard (Y is 1 or 3) lives in its hook. This is a known limit.
- **No order-dependent work in transition actions.** QEP runs the transition action before the exit actions. UML runs it after. The chart has no exit hooks, so there is no dependency. The order probe stays in the verification set and must keep passing.

## 5. Where the machine lives

The generated machine uses the QP/C API. The Starcom core is sans-I/O with no QP, QF, active-object or RC types. The machine therefore goes on the Rocket Chip side, in `src/starcom_adapt/`. It reads and writes the core's `MacSession` through public fields only. The core does not include any generated file.

## 6. Phase 3.4 under this route

Scope is unchanged (Table 6-11 E62 to E69, PA1, PA2, PC1, PC2). What changes is how it is built.

- Hook bodies for E62 to E69, PA1 and PA2 are hand-written. The Comm Value Buffer is `MacSession::pending_cv`.
- **Live wiring is limited to what is clean.** A local COMM_CHANGE (E62, E63, PA2) goes through the generated machine in half duplex. The machine is seeded from `MacSession::state` for each dispatch, so there is one source of truth for the state. Rows whose triggers sit inside core timers or shared core calls (E64 to E68, PA1, E69) have hook bodies and table tests, but stay live in `mac.cpp`. Moving them needs an event seam in the core. That is phase 3.3.
- The S56 refusal goes away. See the book gap in section 7.
- Open constants (Comm_Change_Lifetime, hailing channel, hailing rate) live in one config header, with today's defaults, each marked as an open value for Nathan.
- Dev hooks: none planned. Any that appear go behind `ROCKETCHIP_DEV_MODE`.

## 7. Book gap found while planning (for Duke)

Table 6-10 E42 leaves S56 only with Y=0. Table 6-11 E66 leaves S56 only with Y=2. E62 (not S50, Y=0) sets Y=1. A local COMM_CHANGE that arrives in S56 therefore leaves S56 with Y=1 and no row leaves the state. The chart reproduces this and the table test confirms it. The existing firmware refuses presses in S56 for this reason (R-37 comment in `byte_pump.cpp`).

**Project handling in 3.4 (adapter, not chart):** a press that arrives in S56 is held in the adapter and dispatched as soon as the state is no longer S56. The chart rows are unchanged. Duke should rule whether the book intends something else for Y=1 in S56. Until then this is recorded as a CONFORMANCE note.

## 8. Phases

| Phase | Work | Verified by |
|---|---|---|
| 3.4a | This plan, approach doc, tool chain, generated machine, traceability header | `regenerate.py --check`, table test in ctest |
| 3.4b | Hook bodies, live local COMM_CHANGE, constants, CONFORMANCE rows | host ctest, both flight roles build |
| 3.5 | PA1 live (needs a core event seam) | Not started here |

## 9. Evidence added before this plan was committed

- **Upstream behavior is recorded, nothing is submitted upstream.** None of the three STARS problems (false guard returns Q_HANDLED, rows silently dropped by the parser, rows sharing a trigger in one state emit duplicate `case` labels) is reported in the STARS issues or pull requests. The closest, open issue #7, is about the test harness, not code generation. The findings, the links and the test that guards each one are in section "Upstream STARS issues" of `docs/tools/STARS_CODEGEN_APPROACH.md`.
- **The false guard is a gap, not a design choice we disagree with.** With only the false-guard return changed back to the upstream value, the 82,944-case table test has 144 mismatching cases and 768 return-class mismatches. Unpatched STARS does not produce compilable C for this chart at all (15 duplicate `case` labels). The experiment is `tools/stars_prox/evidence/false_guard_experiment.py`.
- **The chart and converter are unchanged by this plan.** The converter stays the one place that names things. The book check is a separate script that reads the converter's `rows.json`.
