# STARS code generation approach (Prox half-duplex state machine)

- **Date:** 2026-11-28 (America/Chicago)
- **Status:** Current. This is a living document: it changes with the tool chain (section 10).
- **Requirement:** NPR 7150.2D section 3.8.1, SWE-146, items (a) to (g). The requirement text and how it applies here are in `standards/AUTO_GENERATED_SOURCE.md`. Section 11 maps each item to the place in this document that answers it.
- **Decision:** `docs/plans/ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md` (Nathan, option (a)). It supersedes rule 3.B of `docs/plans/ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md`.

## 1. Scope

**What is generated.** Three C files for the half-duplex MAC machine of CCSDS 211.0-B-6 Tables 6-10, 6-11 and 6-12 (18 states, 52 chart rows): the QP state handlers (`Prox.c`, `Prox.h`) and the signal enum (`StatechartSignals.h`). With them: the hook prototypes, the traceability table and a host test data set. A second, tiny STARS run makes the order probe machine (section 5.5).

**What is not generated.** The hook bodies (guards and actions), the glue that seeds and runs the machine, and everything in the Starcom core. STARS emits calls, not bodies, so the bodies are hand-written. They live in their own files, each with a one-line book comment.

**Allowed use.** The generated machine is the half-duplex rule table for the rows of the chart. It may not hold state of its own between calls, allocate, recurse, block, or include RC types. The Starcom core does not include any generated file (it is sans-I/O). The machine therefore lives on the Rocket Chip side, in `src/starcom_adapt/prox_gen/` (generated) and `src/starcom_adapt/prox/` (hand-written). The choice of side is the core's no-RC-types rule (`starcom/DESIGN.md`).

**Live today.** A local COMM_CHANGE in half duplex (E62, E63, PA2) runs through the generated machine. E64 to E68, E69 and PA1 have hooks and table tests but stay live in `starcom/src/ccsds/mac.cpp`, because their triggers sit inside core timers and shared core calls. Moving them needs an event seam in the core (plan, phase 3.5). Section 9 lists this as a known limit.

## 2. Generator identity (under configuration control)

The tool chain is controlled by files in `tools/stars_prox/`, and a record of what made the committed output is committed with it: `tools/stars_prox/generated/GENERATION_RECORD.json`.

| Part | Control | Where |
|---|---|---|
| STARS | URL and commit `b2f356d99f3a35596631adb63ab51d5ba2af9e51`, checked after the clone | `STARS_PIN.txt` |
| STARS license | Apache-2.0 (`LICENSE.txt` at that commit). Vendoring would be allowed. **Choice: fetch at tool time.** The committed generated files are what builds use, so nothing needs STARS at build time. Fetching keeps 21 MB of third-party tree out of the repo and avoids a vendored-code register entry. | `STARS_PIN.txt` |
| Python packages | 11 packages, every wheel or sdist pinned by SHA-256, installed with `pip install --require-hashes --no-deps`. The hash of `pip freeze` is in the record. | `requirements.txt` (made by `make_pins.py`) |
| Python | 3.13.x. The record holds the exact version (3.13.5 on both the box and the PC). `regenerate.py` compares output bytes, not the version string. | record, `python` |
| STARS patches | Three, applied with `git apply` after checkout. Each is hashed in the record. | `patches/01-qf-guard-bubble.patch`, `02-qf-guarded-internal-handled.patch`, `03-uml-parse-all.patch` |
| Converter | `convert.py`, hashed in the record | `convert.py` |
| Book check | `book_check.py` and its negative test, hashed in the record | `book_check.py`, `test_book_check.py` |
| Test harness generator | `harness/gen_harness.py`, `harness/mutate_prox.py`, hashed | `harness/` |
| One script | `regenerate.py` (default regenerates, `--check` diffs against the committed files) | `regenerate.py` |

`check_committed.py` (ctest `stars_prox_generated_files`, stdlib only, no STARS needed) re-hashes the patches, tools, inputs and outputs and compares them with the record. A hand edit of a generated file, a changed patch or a changed tool without regeneration fails it. The full proof is `python tools/stars_prox/regenerate.py --check`, which builds a fresh venv, clones STARS, regenerates and compares every byte. It passed on the box (Linux) and on the PC (Windows) on 2026-11-28.

## 3. Inputs and naming rules

**Inputs.**

- `docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml`: the book chart. It is frozen and was reviewed by Duke (D-STATES). It is written in the book's notation (state names with spaces, book trigger text, guards as expressions).
- `docs/plans/prox_half_duplex/book_tables.md`: the book rows (Tables 6-10 to 6-12) with file line numbers and printed pages. Made by `gen_book_tables.py` in the same folder from the PDF text. The book tables and the PDF stay the human reference.
- `tools/stars_prox/state_pages.json`: the printed page of each state name (from the `Page 6-N` footers of Tables 6-2 and 6-4).

**Naming rules** (`convert.py`). The book id sits in the generated names, so the generated code can be searched by book id.

| Chart element | Generated name | Example |
|---|---|---|
| state `S50 "Data Services (send)"` | `S50_DataServicesSend`, handler `Prox_HalfDuplex_S50_DataServicesSend` | |
| trigger (book text) | upper-case identifier, signal `<NAME>_SIG` | `NO_FRAMES_PENDING_SIG` |
| guard of row `E62` | `E62_guard`, hook `ProxImpl_E62_guard` | |
| action of row `E62` | row id plus the effect text | `ProxImpl_E62_Y_set_1` |
| entry row `E64` | `E64_entry` (STARS `Entry:` takes no guard) | `ProxImpl_E64_entry` |
| `PA1` (two rows, one id) | the destination is added | `PA1_S80`, `PA1_S2` |

`convert.py` changes only names. It drops PlantUML comments (STARS drops them anyway), the skin block and the note block. It stops with an error on any chart line it cannot parse (no silent drop) or on text left over after a guard and its effects.

## 4. Outputs

| Output | Location | Made by |
|---|---|---|
| `Prox.c`, `Prox.h`, `StatechartSignals.h` | `src/starcom_adapt/prox_gen/` | STARS (with patches), banner added |
| `prox_hooks.h` (every hook the generated code calls) | `src/starcom_adapt/prox_gen/` | `convert.py` |
| `prox_trace.h`, `prox_trace.c` (section 8) | `src/starcom_adapt/prox_gen/` | `convert.py` |
| `Prox.plantuml` (STARS input), `rows.json` (row table), `GENERATION_RECORD.json` | `tools/stars_prox/generated/` | `convert.py`, `regenerate.py` |
| Order probe machine `Mach.c`, `Mach.h`, `StatechartSignals.h` | `test/stars_prox/gen/` | STARS |
| Table test hooks and 82,944-case table (`ProxImpl.h`, `prox_impl.c`, `cases.inc`, about 1.4 MB) | the build folder | `harness/gen_harness.py` at build time, **not committed** |

All outputs are committed (except the table data), never hand-edited, and carry a banner with the SHA-256 of the input chart. The files are LF on every OS (`.gitattributes`). The generated files are **not** edited by the pre-commit hooks or by tidy fix-its. A finding in generated code goes into section 7.

**Regenerate-and-diff check.** `regenerate.py --check` regenerates into a scratch folder and compares each output and the record with the committed file. It writes nothing. A ctest check (`stars_prox_generated_files`) runs on every commit through the host ctest in the pre-commit hook.

## 5. Verification (SWE-146 a and d)

Validation of the generator is by checking its output, not its code. The checks run in ctest (host build, `test/CMakeLists.txt`) and in `regenerate.py`.

1. **82,944-case table test** (`test/stars_prox/test_prox_table.c`, ctest `stars_prox_table`). An independent interpreter of the chart rows (`harness/gen_harness.py`, UML semantics: first true guard wins, none true bubbles to the root, internal means no exit and no entry) gives the expected next state, X and Y, NEED_PLCW and the hook call log for every (leaf, trigger, variable assignment): 18 leaves, 24 triggers, 192 assignments of X, Y, NEED_PLCW, Carrier Lock and caller. The test reaches each leaf through the machine (longest path 8 steps), sets the variables in the test-double hooks, dispatches, and compares. A second pass calls each leaf handler directly and compares its **return class** (super, unhandled, handled, transition). Result on the committed output: 82,944 cases, 0 mismatches, 0 return-class mismatches, 0 unreachable leaves.
2. **Mutation check** (`harness/mutate_prox.py`, ctest `stars_prox_table_mutant_is_caught`, `WILL_FAIL`). The generated `Prox.c` with the first transition target changed (S56 to S54) must fail the table test. It does.
3. **Order probe** (`test/stars_prox/probe_order.c`, ctest `stars_prox_order_probe`). A two-state chart with an entry, an exit and a transition action. QEP runs the transition action, then the exit action, then the entry action (UML runs the exit first). The probe pins the observed order "tA xA eB", so a change of the QEP or of STARS that changes the order is caught. The chart has no exit hooks, so rule 3.D (no order-dependent work in transition actions) holds.
4. **Return-class check**: part of 1 (second pass). It is what exposes the false-guard behavior of unpatched STARS (section 12).
5. **Row-count check** (`regenerate.py`, `check_counts`). The generated code must contain exactly the hook call sites, signals, states, `Q_TRAN` transitions and handlers that `rows.json` says (this run: 52 rows, 152 hook call sites, 24 signals, 19 states including the root, 44 `Q_TRAN`, 20 handlers), and the converter must have written one STARS row line per chart row. This is the second guard against silent truncation (section 12, problem 2).
6. **Parser guard self-test** (`regenerate.py`, `parser_guard_selftest`). Three probe charts (`probes/parser/`): two must be refused by patched STARS with a parse error naming the line (a note block, a typo line), one with a comment must pass.
7. **Book check** (`book_check.py`, ctest `stars_prox_book_check`, also run by `regenerate.py`). Keyed by the E number: every E row of Tables 6-10 to 6-12 (43 events, 49 lines) is in the chart once per starting state of the book row, with the same from-state, to-state, kind (internal, external, entry), and every X, Y, NEED_PLCW and Carrier Lock condition that the book gives. No X or Y condition may be in a chart guard that the book does not give, except the project choices PC1 and PC2. Every X or Y result the book gives must be set (or pinned) by the chart row. PA1 (two rows) and PA2 must be present. One documented book ambiguity (E38, result "S50 Y=0", Duke ruling 3) is listed and checked. **Negative test** (`test_book_check.py`, ctest `stars_prox_book_check_negative`): 15 deliberate errors (a row dropped, a row duplicated, a transition drawn to the wrong target, the wrong target in one of two rows of E49, a wrong from-state, a wrong Y or X condition, a missing result, a lost E47, E61, E69 or PA2 row, an internal drawn as external, an extra X condition). Every one must fail and name the row.
8. **Real hooks on a real MacSession** (`test/test_starcom_prox.cpp`, 13 gtests). The seeded dispatch of the real hooks is compared with the same case table for the seven events the adapter dispatches (24,192 cases), and each row E62 to E69, PA1, PA2, PC1 and PC2 has its own test, including the book gap of S56 with Y=1.
9. **Adapter behavior** (`test/test_starcom_comm_change.cpp`): the press in S56, PA2 refusal and the 150-step press-time sweep.

## 6. Hand-written hooks

`src/starcom_adapt/prox/` holds the guard bodies (`prox_guards_impl.cpp`, 25 guards), the action bodies for E62 to E69, PA1, PA2 (`prox_comm_change_impl.cpp`), the bodies for the other rows (`prox_other_rows_impl.cpp`, 78 actions, **not wired**: STARS needs them to link and the table test covers the machine, not these bodies), the seeded dispatch (`prox_run.c`, `prox_comm.cpp`) and the open constants (`prox_config.h`). These files are native code and meet `standards/CODING_STANDARDS.md`. Each hook has a one-line book comment, for example `// E62, 211.0-B-6 Table 6-11 p.6-30`.

**Seeded dispatch.** The machine is built on the stack for each call. Its state function is set to the leaf handler for the MAC state that `MacSession` holds, then one event is dispatched. No state is kept between calls, so `MacSession` is the single source of truth. Entry actions of the seeded leaf do not run (the machine was not entered by a transition), which is why the state of a row is always written to `MacSession` by the hook or the caller, never read back from the machine.

## 7. Standards handling

- **clang-tidy.** The pre-commit hook runs it on the staged hand-written `.cpp` files. For the generated files the policy is: generated code is checked, findings are recorded, and the generated file is **not** edited. Result for `prox_gen/Prox.c` (LLVM 21.1.8, the repository `.clang-tidy`, 2026-11-28): 204 warnings in 6 checks: `readability-identifier-naming` 160 (STARS naming style), `bugprone-switch-missing-default-case` 19 and `hicpp-multiway-paths-covered` 19 (the event `switch` has no `default`; each handler ends with the `Q_SUPER` return), `readability-function-size` 4 (the four long handlers below), `readability-enum-initial-value` 1, `misc-unused-parameters` 1. The earlier audit of STARS output (`docs/reports/2026-11-28_hamilton_stars-edslib-standards-audit.md`, RadioAo) found the same kinds. The hand-written hook files pass the gated checks.
- **lizard** on `Prox.c` (thresholds CCN over 20 or length over 60): 23 functions, 570 NLOC, average CCN 7.0, **no function over CCN 20 (the maximum is 19), 4 functions over 60 lines**: `Prox_HalfDuplex` (91), `Prox_HalfDuplex_S50_DataServicesSend` (77), `Prox_HalfDuplex_S60_DataServicesReceive` (84) and `Prox_HalfDuplex_S61_AwaitingFirstFrame` (95). Each is one `switch` over the events of one state, with one `case` per chart row. The length follows the row count and cannot be shortened without editing generated code. **Recorded here as a deviation** from the 60-line rule. It is to be logged as CG-2 in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` once Nathan signs it off (that file holds only signed-off deviations, and CG-1 is the precedent: auto-generated code, NASA SWE section 8.11, one `switch` per state, no control flow beyond the event `case`). Proposed row: *CG-2 | `src/starcom_adapt/prox_gen/Prox.c`, four state handlers over 60 lines | length rule | Accepted | N/A | STARS output, one `case` per chart row; the length follows the book row count; assurance is on the input chart (book check, 49 rows) and on the output (82,944-case table test, mutation check, tidy and lizard records in this document).*
- **No heap, no recursion, no blocking:** the generated handlers call only hooks and `Q_TRAN`/`Q_HANDLED`/`Q_UNHANDLED`/`Q_SUPER`. The hooks do not allocate. The seeded dispatch is one bounded call chain (QEP caps nesting at `QHSM_MAX_NEST_DEPTH_`).
- **Both flight roles** (vehicle and station, `build_flight` and `build_station_flight`) build with the machine linked in, and host ctest passes.

## 8. Traceability

`prox_trace.h` and `prox_trace.c` (generated, in `prox_gen/`) map every S, E, PA and PC id to its table and printed page in CCSDS 211.0-B-6 EC1 (`state` ids: Table 6-2 or 6-4; `E` ids: Table 6-10, 6-11 or 6-12 with the file lines; PA and PC: "none (project addition or choice)" and the CONFORMANCE row). The data comes from `book_tables.md` and `state_pages.json`. `check_committed.py` fails if any id of the chart is missing from the table. Book references stay out of the generated machine: the hook files carry the one-line book comments, and the table carries the page map.

Traceability in the other direction: `starcom/docs/CONFORMANCE.md` rows C1, C5, C7 to C10 (and the S56 hold and E69 echo notes) name the code. `starcom/docs/COVERAGE.md` rows name the files and their tests.

## 9. Known limits

- **E64's guard is in its hook.** STARS `Entry:` takes no guard, so the guard (Y is 1 or 3) and both effects of E64 are in `ProxImpl_E64_entry`. The chart row and the hook comment say so.
- **E47 leaves no name.** E47 (S62 to S61, Carrier Lock true) has no guard and no action, so the generated code has no hook with the E number. Its id is on the chart row, in `rows.json`, in the traceability table and in the book check. (Open: whether the converter should add a named no-op hook so the generated code carries the number.)
- **Live wiring is partial.** Only LOCAL_COMM_CHANGE is live through the machine. E64 to E68, E69 and PA1 are live in `mac.cpp`. E69 stays there because the project echo (y=2 at the responder) would otherwise be lost. PA1 needs an event seam in the core.
- **Book gap, S56 with Y=1.** Table 6-10 E42 needs Y=0 and Table 6-11 E66 needs Y=2, so no row leaves S56 with Y=1. The chart reproduces the book, and the table test confirms it (`BookGapS56WithY1HasNoExit`). The adapter holds a press made in S56 until S56 ends.
- **STARS input is narrow.** The parser accepts one subset of PlantUML. A line outside it is an error (patch 03). Entry rows take no guard. Comments are dropped.
- **The generated code uses the QP 4.x API.** A compatibility shim (`src/starcom_adapt/prox/compat/`) maps it to the vendored QP/C 8.1.3.
- **Not exercised yet by a two-board bench:** live COMM_CHANGE through the machine. See the report for what a bench needs.

## 10. Change control

- A change to the chart, the converter, a patch, `requirements.txt`, `STARS_PIN.txt`, `state_pages.json` or a harness file is a change to the generator. It needs: regeneration (`python tools/stars_prox/regenerate.py`), the diff of the generated files in the same commit, a refreshed `GENERATION_RECORD.json`, host ctest, and both flight roles built.
- A STARS pin change also needs the patches re-applied and re-verified (they are `git apply` patches against one commit), the table test, and an update of section 12.
- A manual change to a generated file is **not allowed** (item (f)). The fix goes into the chart, converter, patch or hook file, then regenerate. `check_committed.py` fails on a hand edit.
- The book chart is frozen once reviewed. A change to it is a new dated plan file.
- The open constants (`prox_config.h`) and the CONFORMANCE rows are changed through the usual approval path.

## 11. SWE-146 items

| Item | Where |
|---|---|
| (a) V&V of the generation tools | Section 5, items 1 to 7 (output checked against an independent interpreter, mutation check, parser self-test, book check with a negative test); section 12 |
| (b) CM of the tools and associated data | Section 2 (pin, hashed requirements, patches, tool hashes, record); `check_committed.py` |
| (c) Limits and allowable scope | Section 1 (scope, allowed use), section 9 |
| (d) V&V of generated code under the same standards | Sections 5 and 7: tidy, lizard, tests, flight and host builds. One recorded deviation (CG-2) |
| (e) Monitoring actual use against planned use | Section 1 states the plan and today's live scope (one trigger). `starcom/docs/COVERAGE.md` and `CONFORMANCE.md` name every file and row that uses the machine. A new live row is a plan change. The `kProxTrace` table and `rows.json` row counts are checked on every commit, so a row cannot appear or vanish unseen. |
| (f) Policy for manual changes to generated code | Section 10: none allowed. A hand edit fails ctest. |
| (g) CM of input, output, and changes to the output | Inputs are hashed in the record. Outputs are committed with banners and hashed in the record. Changes to the output are not allowed, so there are none. |

Standards-library entry: `standards/AUTO_GENERATED_SOURCE.md`.

## 12. Upstream STARS issues

**Nothing was submitted upstream.** No issue, pull request or comment was made on `fprime-community/STARS`. The findings are recorded here so a maintainer or a later session can decide. Upstream state checked on 2026-11-28 at the pinned commit `b2f356d` (133 commits, last 2026-09-16): none of the problems below is in the 17 issues and pull requests (6 issues and 11 pull requests, open and closed; I listed them through the GitHub API, and Goddard read them first), the README, `PlantUML_UsersGuide.adoc` or the test models. The closest item is **open issue #7**, "Test harness doesn't report internal transitions" (https://github.com/fprime-community/STARS/issues/7). It is about the STARS test harness, not code generation. It is related, not the same.

The guarding tests below are in this repository. The evidence experiment (`tools/stars_prox/evidence/false_guard_experiment.py`) reproduces all numbers on a fresh clone.

### 12.1 False guard returns Q_HANDLED (the event is swallowed)

**Description.** In the QF (QP) backend a transition with a guard is emitted as `if (guard) { ... }` inside a `case`, and the `case` ends with `return Q_HANDLED();` whatever the guard said. The three returns are `autocoder/qf_backend/qftemplates.py` lines 95, 251 and 255. With a false guard no transition happens, and the event is still reported as handled, so QEP does not offer it to the parent state. A guarded row in a child state therefore hides a row for the same trigger in an ancestor (here: PA2 on the root, hidden by E63 in S50).

**Is it a bug or a deliberate difference?** Our assessment: an unintended gap, not a design choice. The evidence:

- *QP's documented contract.* `Q_UNHANDLED()` is for exactly this case: "must be called when a state-handler attempts to handle an event but a guard condition evaluates to 'false' and there is no other explicit way of handling the event" (https://www.state-machine.com/qpc/qp_8h.html, `Q_UNHANDLED`). QEP then passes the event to the superstate: `QHsm_dispatch_` has `if (r == Q_RET_UNHANDLED) { // unhandled due to a guard?` and asks for the superstate (https://github.com/QuantumLeaps/qpc/blob/master/src/qf/qep_hsm.c; line 281 in our vendored QP/C 8.1.3, `lib/qep/qep_hsm.c`). The QP requirements say a transition whose guards are all false is "disabled ... treated as though it were not present, so the triggering event is propagated to the higher-level states" (https://www.state-machine.com/qpc/srs-qp_sm.html, SRS_QP_REQ_237). Quantum Leaps' lesson 42 shows the same with a child guard `[me->foo]` and a parent guard `[NOT me->foo]` (https://www.state-machine.com/course/lesson-42.txt).
- *Nothing in STARS says it is intended.* I searched `README.md`, `PlantUML_UsersGuide.adoc`, the `Notes` folder, the test models and the test README for guard semantics, `Q_UNHANDLED`, "propagate", "bubble", "parent" and "false guard". The only guard text concerns the test harness (`set_guard`). `Q_HANDLED` appears in the three template lines and in the QP 4.2 harness header. There is no comment at the three returns.
- *How STARS handles guards.* The QF backend wires a guard only into `if`/`else` choice points (`qfcoder.py`, `printTransition`, the loop at lines 96 to 128, which asserts exactly one guarded choice). A plain guarded transition has an `if` and no `else`, and falls through to the template's return. QP's own model for a guard is a choice pseudostate (SRS_QP_REQ_237, 'a given choice pseudostate may have multiple attached guards') and says what a disabled transition does. STARS's models use guards on plain transitions too (`Multiple_Actions`, `Transitions`), but none puts the same trigger in an ancestor, so the tests cannot tell the two returns apart.
- *Upstream tests cannot see it.* STARS's own suite has 138 parametrized tests (pytest, `models/TestModels`). I ran 105 of them (everything except the 33 `fprime` tests, which fail here with `FileNotFoundError: 'fpp-check'` because the tool is not installed on the box): **105 passed on unpatched upstream and 105 passed on the patched tree.** No test model has a guarded transition whose event is also handled by an ancestor (for example `Transitions.plantuml`: the parent S1 has `Ev3[g1()]`, the child S11 has no Ev3), so bubbling and swallowing give the same output.
- *Backend status.* STARS's primary backend is F Prime / FPP, which handles guards its own way; the QF backend is a secondary one (per Goddard's review; not verified by me).
- STARS's own QF test harness uses a QP 4.2 `QHsm` (`QHsm/hsm_qf.c`), which has no `Q_UNHANDLED`. Patch 01 therefore emits `#ifdef Q_UNHANDLED ... #else break;` so the harness still builds. Against QP/C 7 and later the returned value is `Q_UNHANDLED()`.

**Upstream status.** Not reported. Closest: open issue #7 (related, not the same).

**Internal mitigation.** Patch 01 (`patches/01-qf-guard-bubble.patch`): the handler returns `Q_UNHANDLED()` when no path always consumes the event (`transitionAlwaysHandles`), else `Q_HANDLED()`. Patch 02 (`02-qf-guarded-internal-handled.patch`) fixes our own patch 01: a guarded **internal** branch must itself return `Q_HANDLED()` after its actions, or it falls through to the next guarded row of the same trigger (E62 would also run PA2).

**Guarding tests.** (1) The table test's second pass (return class, 82,944 cases) and its state, X/Y and hook-log comparison (ctest `stars_prox_table`). (2) The mutation check (`stars_prox_table_mutant_is_caught`). (3) The hand-written-hook test `StarcomProxRows.Pa2RefusesWhenAChangeIsInProgress` (PA2 in S50). (4) `check_committed.py` (patches hashed: an unpatched regeneration cannot be committed).

**Evidence run (2026-11-28, same chart, same harness).**

| Build | What it is | Result |
|---|---|---|
| A | Unpatched STARS at `b2f356d`, no patch (the chart parses; patch 03 is not needed for it to parse) | The generated C **does not compile**: 15 duplicate `case` labels in 11 (state, trigger) groups (problem 4 below). No comparison is possible. |
| B | Patches 01 and 02 with the single line that chooses `Q_UNHANDLED` replaced by `Q_HANDLED` (upstream's false-guard behavior). Patches 01 and 02 are also what make the output compile and keep E62 and PA2 from both running | Compiles. 82,944 cases: **144 mismatching cases** (state 0, X/Y/NEED_PLCW 0, hook log 144), **768 return-class mismatches** in 7 (leaf, trigger) pairs |
| C | Patches 01, 02 and 03 (what the repository uses) | 82,944 cases, 0 mismatches, 0 return-class mismatches |

Concrete cases from build B (the interpreter's expectation is UML semantics):

1. **S50 Data Services (send) + LOCAL_COMM_CHANGE, Y=1** (X=0, NEED_PLCW false, Carrier Lock false, responder; case vars=8). The guard of E63 (`Y==0`) is false. E63 is a transition of S50, so the event should go to the root, where PA2 (project addition, CONFORMANCE C8: `Y!=0`, reply "change in progress") has a true guard. Expected: leaf S50, X=0, Y=1, hook log `[PA2_REPLY_change_in_progress]`. Actual: leaf S50, X=0, Y=1, hook log `[]` (event swallowed in S50, the refusal is lost). The same for Y=2 and Y=3: 3 Y values times 48 other assignments = 144 cases. This is the only pair with a visible effect in this chart. PA2 is a project row, not a book row.
2. **S50 + NO_FRAMES_PENDING with no guard true** (for example X=0, Y=0, NEED_PLCW true, so E39 is false and no other S50 row applies). Expected: the leaf handler returns `Q_UNHANDLED` (the event goes to the root, which has no row for it). Actual: `Q_HANDLED`. 80 cases. No visible effect now. It would be one if the root ever gets a NO_FRAMES_PENDING row.
3. **S54 Terminate Reply + NO_FRAMES_PENDING, X not 5** (guard of E56 false): want `Q_UNHANDLED`, got `Q_HANDLED`, 160 cases. Same for S56 + NO_FRAMES_PENDING (96 cases), S60 and S61 + RECEIVE_RNMD (96 each) and S62 + WT_TIMEOUT(Receive_Duration) (96).

### 12.2 Rows silently dropped (truncation)

**Description.** If a chart line cannot be matched by the parser, STARS stops at that line, reports success, and generates code for the rows before it. The rest of the chart is missing from the output with no message.

**Cause.** `autocoder/UmlParser.py`, `getXmiModel`, line 398 at `b2f356d`: `parseResults = umlSyntax.parseFile(umlFile)` without `parseAll=True`. pyparsing then returns the partial parse as a success. (Goddard's note gave line 395, which is the first line of the hunk context in patch 03. The call is on line 398.)

**Upstream status.** Not reported. Related: issue #7 only in that it is also about silently missing behavior in tests.

**Internal mitigation.** Patch 03 (`patches/03-uml-parse-all.patch`) passes `parseAll=True`. A line the grammar cannot match now raises `Expected end of text, found ...` with the line and column. I checked that the Prox chart still parses with `parseAll=True` and that the generated output is byte-identical with and without it. The row-count check (section 5, item 5) stays as a second guard, and the converter raises on any chart line it cannot parse.

**Guarding tests.** The parser self-test in `regenerate.py` (probe charts `probes/parser/neg_note_block.plantuml` and `neg_typo_line.plantuml` must be refused, `pos_comment.plantuml` must pass); the row-count check; the converter's own error on an unparsed chart line; the book check (a dropped row is a missing E number).

### 12.3 Narrow parser drops unsupported lines, comments included

**Description.** The STARS PlantUML grammar is narrow (`createUmlSyntax()`): a note block, a typo or any other syntax outside the subset is not an error in pristine STARS, for the same reason as 12.2. Comments are the exception that is by design: `UmlParser.py` lines 393 and 394 build `comment = Literal("'") + restOfLine` and `.ignore(comment)`, so a `'` comment line is **skipped on purpose** and is not a defect. (A comment inside a state's row list also parses.)

**Upstream status.** Not reported. The comment handling is intentional. Everything else is the same defect as 12.2 (one cause, `parseAll`).

**Internal mitigation.** Patch 03 (as 12.2), plus the converter: it writes only the subset STARS accepts and raises on a chart line it cannot map. `convert.py` drops comments and notes itself and does not rely on STARS to do it.

**Guarding tests.** As 12.2, plus the row-count check, which compares the converter's row lines with the chart rows.

### 12.4 Additional finding: rows with the same trigger in one state emit duplicate `case` labels

Found while running the unpatched comparison. When a state (or the root) has two guarded rows with the same trigger (for example E62 and PA2 on LOCAL_COMM_CHANGE, or E39, E65, E53 and E55 on NO_FRAMES_PENDING in S50), pristine `qfcoder.py` writes one `case` per row, so the C has duplicate `case` labels and does not compile. It is a loud failure, not a silent one. Patch 01 groups the rows of one trigger into one `case` in document order. Upstream status: not reported. Guard: the generated C must compile (host build, both flight roles), and build A of the evidence run records the pristine failure (15 duplicate labels in 11 groups).

### 12.5 What is not claimed

- Whether the maintainers consider the false-guard return a bug. The documented QP contract says what a false guard must do. STARS's text says nothing either way.
- That the F Prime backend has the same gap.
- That the 33 `fprime` tests pass or fail (not run here).
