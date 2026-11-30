# STARS code generation approach (Prox half-duplex state machine)

- **Date:** 2026-11-28 (America/Chicago)
- **Status:** Current. This is a living document: it changes with the tool chain (section 10).
- **Requirement:** NPR 7150.2D section 3.8.1, SWE-146, items (a) to (g). The requirement text and how it applies here are in `standards/AUTO_GENERATED_SOURCE.md`. Section 11 maps each item to the place in this document that answers it.
- **Decision:** `docs/plans/ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md` (Nathan, option (a)). It supersedes rule 3.B of `docs/plans/ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md`.
- **Council answer 2026-11-28, B chosen:** the STARS chart is written by hand in STARS's own notation, and the book words sit beside the hook code. Record: section 13 and `docs/plans/ITEM3_STARS_CODEGEN_DECISION_B_2026-11-28.md`. It replaces the converter of the first version of this document (`convert.py`, last at commit `11897a80`, section 14).

## 1. Scope

**What is generated.** Three C files for the half-duplex MAC machine of CCSDS 211.0-B-6 Tables 6-10, 6-11 and 6-12 (18 states, 53 chart rows): the QP state handlers (`Prox.c`, `Prox.h`) and the signal enum (`StatechartSignals.h`). With them: the hook prototypes, the traceability table and a host test data set. A second, tiny STARS run makes the order probe machine (section 5.5).

**What is not generated.** The hook bodies (guards and actions), the glue that seeds and runs the machine, and everything in the Starcom core. STARS emits calls, not bodies, so the bodies are hand-written. They live in their own files, and each carries the book text it implements, word for word, in a tag (section 6).

**Allowed use.** The generated machine is the half-duplex rule table for the rows of the chart. It may not hold state of its own between calls, allocate, recurse, block, or include RC types. The Starcom core does not include any generated file (it is sans-I/O). The machine therefore lives on the Rocket Chip side, in `src/starcom_adapt/prox_gen/` (generated) and `src/starcom_adapt/prox/` (hand-written). The choice of side is the core's no-RC-types rule (`starcom/DESIGN.md`).

**Live today.** A local COMM_CHANGE in half duplex (E62, E63, PA2) runs through the generated machine. A core event seam in `mac.cpp` (item 3 phase 3.3) posts E64 to E68 and E69 to the adapter, which seeds the generated machine from `MacSession::state` on each dispatch. The Starcom core includes no generated file. The project echo (Y:=2, PERSISTENCE, `comm_change_sends` reset) is applied in `macOnRemoteCommChange` beside the book E69 hook until step 4. PA1 stays live in `mac.cpp` (route plan, phase 3.5).

## 2. Generator identity (under configuration control)

The tool chain is controlled by files in `tools/stars_prox/`, and a record of what made the committed output is committed with it: `tools/stars_prox/generated/GENERATION_RECORD.json`.

| Part | Control | Where |
|---|---|---|
| STARS | URL and commit `b2f356d99f3a35596631adb63ab51d5ba2af9e51`, checked after the clone | `STARS_PIN.txt` |
| STARS license | Apache-2.0 (`LICENSE.txt` at that commit). Vendoring would be allowed. **Choice: fetch at tool time.** The committed generated files are what builds use, so nothing needs STARS at build time. Fetching keeps 21 MB of third-party tree out of the repo and avoids a vendored-code register entry. | `STARS_PIN.txt` |
| Python packages | 11 packages, every wheel or sdist pinned by SHA-256, installed with `pip install --require-hashes --no-deps`. The hash of `pip freeze` is in the record. | `requirements.txt` (made by `make_pins.py`) |
| Python | 3.13.x. The record holds the exact version (3.13.5 on both the box and the PC). `regenerate.py` compares output bytes, not the version string. | record, `python` |
| STARS patches | Three, applied with `git apply` after checkout. Each is hashed in the record. | `patches/01-qf-guard-bubble.patch`, `02-qf-guarded-internal-handled.patch`, `03-uml-parse-all.patch` |
| Chart checker | `prox_check.py` (chart topology, hook tags, citations, output files) and its negative tests, hashed in the record | `prox_check.py`, `test_prox_check.py` |
| Book oracle | `book_model.py`: reads only `book_tables.md`, `project_rulings.md` and its three dated addenda, hashed in the record | `book_model.py` |
| Test harness generator | `harness/gen_harness.py`, `harness/mutate_prox.py`, hashed | `harness/` |
| One script | `regenerate.py` (default regenerates, `--check` diffs against the committed files) | `regenerate.py` |

`check_committed.py` (ctest `stars_prox_generated_files`, stdlib only, no STARS needed) re-hashes the patches, tools, inputs and outputs and compares them with the record. A hand edit of a generated file, a changed patch or a changed tool without regeneration fails it. The full proof is `python tools/stars_prox/regenerate.py --check`, which builds a fresh venv, clones STARS, regenerates and compares every byte. It passed on the box (Linux) and on the PC (Windows) on 2026-11-28.

## 3. Inputs and naming rules

**Inputs.**

- `tools/stars_prox/ProxHalfDuplex.plantuml`: the **hand-written STARS chart** (decision B). It is in the notation STARS reads (state ids `S50`, trigger names in upper case, `[guard()] / action()` hooks). It is the STARS input as it stands: `regenerate.py` copies it byte for byte to `Prox.plantuml` only because STARS names its files after the model file. A comment header says it is hand-written and checked. The book chart in `docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml` is frozen history (reviewed by Duke, D-STATES) and no longer an input.
- `docs/plans/prox_half_duplex/book_tables.md`: the book rows (Tables 6-10 to 6-12) with file line numbers and printed pages. Made by `gen_book_tables.py` in the same folder from the PDF text. The book tables and the PDF stay the human reference.
- `docs/plans/prox_half_duplex/project_rulings.md`: every place where the project reads the book in a particular way or adds to it, each with an id and its source: the unclear-text rulings U1 to U12 (for example E38 leaves Y unchanged), the name corrections N1 to N8 (for example `Carrier_Duration_Only` is `Carrier_Only_Duration`, 211.0-B-6 section 6.2.4), the project rows PA1 and PA2 and the project choices PC1 (S50 guard order) and PC2 (E63 guard Y==0). Sources: CONFORMANCE ids C8, C9, C10, the plan files and the room decisions. N4 to N8 were agent-derived readings; **Duke confirmed all five on 2026-11-28**. It is a **separate, labeled delta** on the book: nothing the book does not say is used unless it is listed there. It freezes on commit like other plan files.
- `docs/plans/prox_half_duplex/project_rulings_2026-11-28_hailing_default.md`: the **second dated addendum** (Nathan + Duke, 2026-11-28). Ruling HC1: the hailing channel and rate are the boot default (211.0-B-6 Annex C, E83, 6.2.4.15; 211.1-B-4 3.3.2.3 Note 2), one value with no fallback index. The hook tags of E83, PA1_S80 and PA1_S2 cite it.
- `docs/plans/prox_half_duplex/project_rulings_2026-11-28_token_pass_limit.md`: the **third dated addendum** (Duke, 2026-11-28). Ruling PA4: at Maximum_Failed_Token_Passes (Annex C) the responder goes from S50 to S2 (E83's event; actions from E83 and E85), and E83 carries the added condition Role = caller. Its project row has a From state, so the oracle makes it a leaf row of S50 (`book_model.py`), not a root row like PA1 and PA2. It amends HC1 to list PA4. Duke named it PA3; that id is the S56 ruling above, so it is PA4. Ruling N9 (Duke, 2026-11-28) adds Y := 0 and the Comm Value Buffer clear to E83 and PA4. For E83, a book row, it is a row of a new table, `Project actions added to a book row`: `book_model.py` adds the piece to the row's required effects and its assignment, as it does for a project row's actions. `prox_check.py` gained one check: a citation of an assignment ('Set Y = 0') passes a tag only if the row also carries that action, so a lost action row is caught by the checker (the table test uses test-double hooks built from the same oracle, so it cannot see it).
- `docs/plans/prox_half_duplex/project_rulings_2026-11-28_duke_addendum.md`: the **dated addendum** (Duke's review, 2026-11-28). `docs/plans/` freezes on commit (`PROTECTED_FILES.md`), so `project_rulings.md` was not edited; changes to the rulings are new dated files, and the oracle reads them in order. The addendum adds the ruling PA3 (a local COMM_CHANGE in S56 with Y=2 gets the PA2 refusal; extends PA2; a project ruling, not a book row), amends the source of N4 to N8 to "Duke, 2026-11-28", and takes E66 out of U3's list (N6: E66 makes no assignment). An amendment names the old value, and the oracle stops if the old value is not the current one, so nothing is overwritten silently. A `Ruling scopes` table says in which state and condition a behavior ruling decides a result, so the table test counts it as exercised only there (PA3: 48 cases).
- The hook files `src/starcom_adapt/prox/*.cpp` carry the tags (section 6). They are inputs of the checker, not of STARS.
- `tools/stars_prox/state_pages.json`: the printed page of each state name (from the `Page 6-N` footers of Tables 6-2 and 6-4).

**Naming rules.** The book id is the first part of every hook name, so the generated code can be searched by book id. The names are written by hand in the chart; `prox_check.py` fails if a row's hook names carry no row id, more than one, or an id other than the row's own.

| Chart element | Name | Example |
|---|---|---|
| state | `S50 "Data Services (send)"` is `S50_DataServicesSend`, handler `Prox_HalfDuplex_S50_DataServicesSend` | |
| trigger | upper-case identifier, signal `<NAME>_SIG` | `NO_FRAMES_PENDING_SIG` |
| guard of row `E62` | `E62_guard`, hook `ProxImpl_E62_guard` (a guard name that states the condition, such as `E62_Y_eq_0`, is allowed; none is used) | |
| action of row `E62` | row id plus the effect | `ProxImpl_E62_Y_set_1` |
| row without an effect (E47) | `E47_no_effect`, so the generated code carries the number | `ProxImpl_E47_no_effect` |
| entry row `E64` | `E64_entry` (STARS `Entry:` takes no guard) | `ProxImpl_E64_entry` |
| `PA1` (two rows, one id) | the destination is added | `PA1_S80`, `PA1_S2` |
| the section 6.2.4 timer parameters | the real names, not the book's typos | `E59_WT_set_Carrier_Only_Duration` |

`prox_check.py` has no converter role. It reads the chart in the one STARS subset and stops on any line it cannot parse (no silent drop).

## 4. Outputs

| Output | Location | Made by |
|---|---|---|
| `Prox.c`, `Prox.h`, `StatechartSignals.h` | `src/starcom_adapt/prox_gen/` | STARS (with patches), banner added |
| `prox_hooks.h` (every hook the generated code calls) | `src/starcom_adapt/prox_gen/` | `prox_check.py` |
| `prox_trace.h`, `prox_trace.c` (the book-reference table, section 8) | `src/starcom_adapt/prox_gen/` | `prox_check.py` |
| `rows.json` (row table, derived from the chart), `GENERATION_RECORD.json` | `tools/stars_prox/generated/` | `prox_check.py`, `regenerate.py` |
| Order probe machine `Mach.c`, `Mach.h`, `StatechartSignals.h` | `test/stars_prox/gen/` | STARS |
| Table test hooks and 79,488-case table (`ProxImpl.h`, `prox_impl.c`, `cases.inc`, `rulings_exercised.json`) | the build folder | `harness/gen_harness.py` at build time (the oracle `book_model.py`), **not committed** |

All outputs are committed (except the table data), never hand-edited, and carry a banner with the SHA-256 of the input chart (`ProxHalfDuplex.plantuml`). The files are LF on every OS (`.gitattributes`). The generated files are **not** edited by the pre-commit hooks or by tidy fix-its. A finding in generated code goes into section 7.

**Regenerate-and-diff check.** `regenerate.py --check` regenerates into a scratch folder and compares each output and the record with the committed file. It writes nothing. A ctest check (`stars_prox_generated_files`) runs on every commit through the host ctest in the pre-commit hook.

## 5. Verification (SWE-146 a and d)

Validation of the generator is by checking its output, not its code. The checks run in ctest (host build, `test/CMakeLists.txt`) and in `regenerate.py`.

1. **79,488-case table test** (`test/stars_prox/test_prox_table.c`, ctest `stars_prox_table`). The expected results come from an **independent oracle**: `tools/stars_prox/book_model.py` builds its own model of the rows from `book_tables.md` and `project_rulings.md` and from nothing else (not the chart, not `rows.json`, not the guard and action code). It gives the expected next state, X and Y, NEED_PLCW and the effects for every (leaf, trigger, variable assignment): 18 leaves, 23 triggers, 192 assignments of X, Y, NEED_PLCW, Carrier Lock and caller. The test reaches each leaf through the machine (longest path 8 steps), sets the variables in the test-double hooks, dispatches, and compares state, variables and the **sorted set of effect tokens** (`<row>|<printed effect>`). A second pass calls each leaf handler directly and compares its **return class** (super, unhandled, handled, transition). Result on the committed output: 79,488 cases, 0 mismatches, 0 return-class mismatches, 0 unreachable leaves. (The first version of the table had 82,944 cases, 24 triggers: it kept a misspelled timer name, `Tail_Duration`, as a trigger of its own. The oracle uses the real section 6.2.4 name, `Tail_Idle_Duration`, so the two merge.) The first version took its expectations from the chart. The new oracle agrees with it on 79,296 of the cases it shares and differs on 192, all of them the renamed E57 trigger.
   **Ruling accounting.** Every behavior ruling of `project_rulings.md` must be exercised by at least one case (`rulings_exercised.json`, ctest `stars_prox_rulings_exercised`). Structural and reading rulings must be cited in a hook tag (item 7). `book_model.py` stops with an error when it uses a ruling for a row the ruling does not list.
2. **Mutation check** (`harness/mutate_prox.py`, ctest `stars_prox_table_mutant_is_caught`, `WILL_FAIL`). The generated `Prox.c` with the first transition target changed (S56 to S54) must fail the table test. It does.
3. **Order probe** (`test/stars_prox/probe_order.c`, ctest `stars_prox_order_probe`). A two-state chart with an entry, an exit and a transition action. QEP runs the transition action, then the exit action, then the entry action (UML runs the exit first). The probe pins the observed order "tA xA eB", so a change of the QEP or of STARS that changes the order is caught. The chart has no exit hooks, so rule 3.D (no order-dependent work in transition actions) holds.
4. **Return-class check**: part of 1 (second pass). It is what exposes the false-guard behavior of unpatched STARS (section 12).
5. **Row-count check** (`regenerate.py`, `check_counts`). The generated code must contain exactly the hook call sites, signals, states, `Q_TRAN` transitions and handlers that `rows.json` says (this run: 53 rows, 162 hook call sites, 23 signals, 19 states including the root, 45 `Q_TRAN`, 20 handlers), and the chart must have as many row lines as the checker read rows. This is the second guard against silent truncation (section 12, problem 2).
6. **Parser guard self-test** (`regenerate.py`, `parser_guard_selftest`). Three probe charts (`probes/parser/`): two must be refused by patched STARS with a parse error naming the line (a note block, a typo line), one with a comment must pass.
7. **Chart and tag check** (`prox_check.py`, ctest `stars_prox_book_check`, also run by `regenerate.py`). One script, three jobs, all keyed by the S and E number against `book_tables.md` and `project_rulings.md`:
   - *Topology.* Every E row of Tables 6-10 to 6-12 (43 events, 49 lines) is in the chart exactly once per starting state of the book row, with the same from-state, to-state, kind (internal, external, entry) and event, and a chart row has a guard hook exactly where the book has a condition. PA1 (two rows) and PA2 must be present; a chart row the book and the rulings do not have is an error. E47 (its E number is in its `E47_no_effect` hook), E61 and E69 must be there.
   - *Tags.* Every hook function has a tag, and a missing, cut-short or unparseable tag is an error (section 6). The quoted words must be in the book row. Every printed effect and every condition of a row must be quoted by some hook of the row. A ruling citation (a row, a ruling id, the quoted text) must be present as listed in `project_rulings.md`.
   - *Outputs.* It writes `rows.json`, `prox_hooks.h` and the book-reference table (`prox_trace.h`, `prox_trace.c`).
   **Negative tests** (`test_prox_check.py`, ctest `stars_prox_book_check_negative`): 50 deliberate errors, each must fail and name the row. They include a **wrong target** (E55 drawn to S55, E39 to S54, the wrong target in one of the two E49 rows), a **wrong tag text** (E31, E42, a corrected typo in E59 and E57, a tag cut short), a **missing tag** (E43 guard, E47, an E83 action), a wrong from-state or event, a lost or doubled row (E43, E47, E61, E69, PA2, E64), a guard lost or added, an internal row drawn as external, a row the book does not have, a printed effect or condition with no tag, a lost or unknown ruling citation, a changed book text, a removed ruling, and a behavior ruling that no case exercises.
8. **Real hooks on a real MacSession** (`test/test_starcom_prox.cpp`, 13 gtests). The seeded dispatch of the real hooks is compared with the same oracle case table for the seven events the adapter dispatches (24,192 cases), and each row E62 to E69, PA1, PA2, PC1 and PC2 has its own test, including the book gap of S56 with Y=1.
9. **Adapter behavior** (`test/test_starcom_comm_change.cpp`): the press in S56, PA2 refusal and the 150-step press-time sweep.

## 6. Hand-written hooks

`src/starcom_adapt/prox/` holds the guard bodies (`prox_guards_impl.cpp`, 25 guards), the action bodies for E62 to E69, PA1, PA2 (`prox_comm_change_impl.cpp`, 32 hooks), the bodies for the other rows (`prox_other_rows_impl.cpp`, 79 actions including `E47_no_effect`, **not wired**: STARS needs them to link and the table test covers the machine, not these bodies), the seeded dispatch (`prox_run.c`, `prox_comm.cpp`) and the open constants (`prox_config.h`). These files are native code and meet `standards/CODING_STANDARDS.md`.

**Tags: the book words beside the code.** Each of the 136 hook functions carries one tag line directly above it, with the book text it implements, word for word (including the book's typos). Grammar: `// <row>: <text> | <text> ... [ruling <id>: <why>]`. Examples:

```
// E62: Any State other than State S50 Y=0 [ruling U4: means not S50 and Y == 0]
// E59: WT = Carrier_Duration_Only [ruling U10: Carrier_Duration_Only means Carrier_Only_Duration, 211.0-B-6 section 6.2.4.3]
// E47: (blank in book) | Carrier Lock = true [ruling U9: ...]
```

The rule: for a guard hook, each piece must be part of the book row's event or start-state cell, a ruled reading or a citation quote. For an action hook, each piece must be one printed effect of the row (or a ruled comment piece, or `(blank in book)`). A quoted piece is matched against `book_tables.md`, so a changed tag fails the check, and so does a changed book file. The corrected name (for example `Carrier_Only_Duration`) is in the function name and in the code, the book spelling is in the quote, and the ruling id says why they differ. `prox_check.py` runs in ctest and in `regenerate.py`.

Why in the code and not only in the chart (decision B, section 13): the condition that runs is hand-written, so the book words belong next to it, and a tag cannot drift from the code it sits on without a check noticing.

**Seeded dispatch.** The machine is built on the stack for each call. Its state function is set to the leaf handler for the MAC state that `MacSession` holds, then one event is dispatched. No state is kept between calls, so `MacSession` is the single source of truth. Entry actions of the seeded leaf do not run (the machine was not entered by a transition), which is why the state of a row is always written to `MacSession` by the hook or the caller, never read back from the machine.

## 7. Standards handling

- **clang-tidy.** The pre-commit hook runs it on the staged hand-written `.cpp` files. For the generated files the policy is: generated code is checked, findings are recorded, and the generated file is **not** edited. Result for `prox_gen/Prox.c` (LLVM 21.1.8, the repository `.clang-tidy`, 2026-11-28): 204 warnings in 6 checks: `readability-identifier-naming` 160 (STARS naming style), `bugprone-switch-missing-default-case` 19 and `hicpp-multiway-paths-covered` 19 (the event `switch` has no `default`; each handler ends with the `Q_SUPER` return), `readability-function-size` 4 (the four long handlers below), `readability-enum-initial-value` 1, `misc-unused-parameters` 1. The earlier audit of STARS output (`docs/reports/2026-11-28_hamilton_stars-edslib-standards-audit.md`, RadioAo) found the same kinds. The hand-written hook files pass the gated checks.
- **lizard** on `Prox.c` (thresholds CCN over 20 or length over 60): 23 functions, 584 NLOC, average CCN 7.1, **no function over CCN 20 (the maximum is 19), 4 functions over 60 lines**: `Prox_HalfDuplex` (91), `Prox_HalfDuplex_S50_DataServicesSend` (93; 77 before the PA4 row and the N9 actions, 2026-11-28), `Prox_HalfDuplex_S60_DataServicesReceive` (84) and `Prox_HalfDuplex_S61_AwaitingFirstFrame` (95). Each is one `switch` over the events of one state, with one `case` per chart row. The length follows the row count and cannot be shortened without editing generated code. **Recorded here as a deviation** from the 60-line rule. It is to be logged as CG-2 in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` once Nathan signs it off (that file holds only signed-off deviations, and CG-1 is the precedent: auto-generated code, NASA SWE section 8.11, one `switch` per state, no control flow beyond the event `case`). Proposed row: *CG-2 | `src/starcom_adapt/prox_gen/Prox.c`, four state handlers over 60 lines | length rule | Accepted | N/A | STARS output, one `case` per chart row; the length follows the book row count; assurance is on the input chart (chart and tag check, 53 rows) and on the output (79,488-case table test, mutation check, tidy and lizard records in this document).*
- **No heap, no recursion, no blocking:** the generated handlers call only hooks and `Q_TRAN`/`Q_HANDLED`/`Q_UNHANDLED`/`Q_SUPER`. The hooks do not allocate. The seeded dispatch is one bounded call chain (QEP caps nesting at `QHSM_MAX_NEST_DEPTH_`).
- **Both flight roles** (vehicle and station, `build_flight` and `build_station_flight`) build with the machine linked in, and host ctest passes.

## 8. Traceability

`prox_trace.h` and `prox_trace.c` (generated, in `prox_gen/`) map every S, E, PA and PC id to its table and printed page in CCSDS 211.0-B-6 EC1 (`state` ids: Table 6-2 or 6-4; `E` ids: Table 6-10, 6-11 or 6-12 with the file lines; PA and PC: "none (project addition or choice)" and the CONFORMANCE row). The data comes from `book_tables.md`, `project_rulings.md` (rulings are rows of kind R) and `state_pages.json`, and `prox_check.py` writes it. `check_committed.py` fails if any id of the chart or any ruling is missing from the table. Book references stay out of the generated machine: the hook files carry the book-text tags, and the table carries the page map.

Traceability in the other direction: `starcom/docs/CONFORMANCE.md` rows C1, C5, C7 to C10 (and the S56 hold and E69 echo notes) name the code. `starcom/docs/COVERAGE.md` rows name the files and their tests.

## 9. Known limits

- **E64's guard is in its hook.** STARS `Entry:` takes no guard, so the guard (Y is 1 or 3) and both effects of E64 are in `ProxImpl_E64_entry`. The chart row and the hook comment say so.
- **E47 has a named no-op hook.** E47 (S62 to S61, Carrier Lock true) has no guard and no action in the book. The chart row has the hook `E47_no_effect` (tag `(blank in book)`), so the generated code carries the number.
- **The diagram is less readable alone.** A reader sees the hook names in the chart, not the condition text. The book words are in the tags in the hook files and in `prox_trace.c`. This is the tradeoff of decision B (section 13).
- **Live wiring (phase 3.3 seam).** LOCAL_COMM_CHANGE (E62, E63, PA2) and, through the `mac.cpp` event seam, E64 to E68 and E69, run through the generated machine. The project echo stays beside the book E69 hook until step 4, so it is not lost. PA1 stays live in `mac.cpp` (phase 3.5).
- **Book gap, S56 with Y=1.** Table 6-10 E42 needs Y=0 and Table 6-11 E66 needs Y=2, so no row leaves S56 with Y=1. The chart reproduces the book, and the table test confirms it (`BookGapS56WithY1HasNoExit`). The adapter holds a press made in S56 until S56 ends.
- **STARS input is narrow.** The parser accepts one subset of PlantUML. A line outside it is an error (patch 03). Entry rows take no guard. Comments are dropped.
- **The generated code uses the QP 4.x API.** A compatibility shim (`src/starcom_adapt/prox/compat/`) maps it to the vendored QP/C 8.1.3.
- **Not exercised yet by a two-board bench:** live COMM_CHANGE through the machine. See the report for what a bench needs.

## 10. Change control

- A change to the chart, the checker or oracle (`prox_check.py`, `book_model.py`), the rulings file, a patch, `requirements.txt`, `STARS_PIN.txt`, `state_pages.json` or a harness file is a change to the generator. It needs: regeneration (`python tools/stars_prox/regenerate.py`), the diff of the generated files in the same commit, a refreshed `GENERATION_RECORD.json`, host ctest, and both flight roles built.
- A STARS pin change also needs the patches re-applied and re-verified (they are `git apply` patches against one commit), the table test, and an update of section 12.
- A manual change to a generated file is **not allowed** (item (f)). The fix goes into the chart, checker, patch or hook file, then regenerate. `check_committed.py` fails on a hand edit.
- The hand-written chart and the rulings file are reviewed against the book by `prox_check.py` on every commit. A change to the rulings is a new dated plan file (the rulings file freezes with the plans folder).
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

**Nothing was submitted upstream.** No issue, pull request or comment was made on `fprime-community/STARS`. The findings are recorded here so a maintainer or a later session can decide. Upstream state checked on 2026-11-28 at the pinned commit `b2f356d` (133 commits, last 2026-09-16): none of the four problems below is in the 17 issues and pull requests (6 issues and 11 pull requests, open and closed; I listed them through the GitHub API, and Goddard read them first), the README, `PlantUML_UsersGuide.adoc` or the test models. The closest item is **open issue #7**, "Test harness doesn't report internal transitions" (https://github.com/fprime-community/STARS/issues/7). It is about the STARS test harness, not code generation. It is related, not the same.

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

**Guarding tests.** (1) The table test's second pass (return class, 79,488 cases) and its state, X/Y and hook-log comparison (ctest `stars_prox_table`). (2) The mutation check (`stars_prox_table_mutant_is_caught`). (3) The hand-written-hook test `StarcomProxRows.Pa2RefusesWhenAChangeIsInProgress` (PA2 in S50). (4) `check_committed.py` (patches hashed: an unpatched regeneration cannot be committed).

**Evidence run (2026-11-28, same chart, expected results from the book oracle; re-run after decision B, the numbers are the same as with the first, chart-derived table).**

| Build | What it is | Result |
|---|---|---|
| A | Unpatched STARS at `b2f356d`, no patch (the chart parses; patch 03 is not needed for it to parse) | The generated C **does not compile**: 15 duplicate `case` labels in 11 (state, trigger) groups (problem 4 below). No comparison is possible. |
| B | Patches 01 and 02 with the single line that chooses `Q_UNHANDLED` replaced by `Q_HANDLED` (upstream's false-guard behavior). Patches 01 and 02 are also what make the output compile and keep E62 and PA2 from both running | Compiles. 79,488 cases: **144 mismatching cases** (state 0, X/Y/NEED_PLCW 0, hook log 144), **768 return-class mismatches** in 7 (leaf, trigger) pairs |
| C | Patches 01, 02 and 03 (what the repository uses) | 79,488 cases, 0 mismatches, 0 return-class mismatches |

Concrete cases from build B (the interpreter's expectation is UML semantics):

1. **S50 Data Services (send) + LOCAL_COMM_CHANGE, Y=1** (X=0, NEED_PLCW false, Carrier Lock false, responder; case vars=8). The guard of E63 (`Y==0`) is false. E63 is a transition of S50, so the event should go to the root, where PA2 (project addition, CONFORMANCE C8: `Y!=0`, reply "change in progress") has a true guard. Expected: leaf S50, X=0, Y=1, hook log `[PA2|Reply to the local controller: change in progress]`. Actual: leaf S50, X=0, Y=1, hook log `[]` (event swallowed in S50, the refusal is lost). The same for Y=2 and Y=3: 3 Y values times 48 other assignments = 144 cases. This is the only pair with a visible effect in this chart. PA2 is a project row, not a book row.
2. **S50 + NO_FRAMES_PENDING with no guard true** (for example X=0, Y=0, NEED_PLCW true, so E39 is false and no other S50 row applies). Expected: the leaf handler returns `Q_UNHANDLED` (the event goes to the root, which has no row for it). Actual: `Q_HANDLED`. 80 cases. No visible effect now. It would be one if the root ever gets a NO_FRAMES_PENDING row.
3. **S54 Terminate Reply + NO_FRAMES_PENDING, X not 5** (guard of E56 false): want `Q_UNHANDLED`, got `Q_HANDLED`, 160 cases. Same for S56 + NO_FRAMES_PENDING (96 cases), S60 and S61 + RECEIVE_RNMD (96 each) and S62 + WT_TIMEOUT(Receive_Duration) (96).

### 12.2 Rows silently dropped (truncation)

**Description.** If a chart line cannot be matched by the parser, STARS stops at that line, reports success, and generates code for the rows before it. The rest of the chart is missing from the output with no message.

**Cause.** `autocoder/UmlParser.py`, `getXmiModel`, line 398 at `b2f356d`: `parseResults = umlSyntax.parseFile(umlFile)` without `parseAll=True`. pyparsing then returns the partial parse as a success. (Goddard's note gave line 395, which is the first line of the hunk context in patch 03. The call is on line 398.)

**Upstream status.** Not reported. Related: issue #7 only in that it is also about silently missing behavior in tests.

**Internal mitigation.** Patch 03 (`patches/03-uml-parse-all.patch`) passes `parseAll=True`. A line the grammar cannot match now raises `Expected end of text, found ...` with the line and column. I checked that the Prox chart still parses with `parseAll=True` and that the generated output is byte-identical with and without it. The row-count check (section 5, item 5) stays as a second guard, and `prox_check.py` raises on any chart line it cannot parse.

**Guarding tests.** The parser self-test in `regenerate.py` (probe charts `probes/parser/neg_note_block.plantuml` and `neg_typo_line.plantuml` must be refused, `pos_comment.plantuml` must pass); the row-count check; `prox_check.py`'s own error on an unparsed chart line; the book check (a dropped row is a missing E number).

### 12.3 Narrow parser drops unsupported lines, comments included

**Description.** The STARS PlantUML grammar is narrow (`createUmlSyntax()`): a note block, a typo or any other syntax outside the subset is not an error in pristine STARS, for the same reason as 12.2. Comments are the exception that is by design: `UmlParser.py` lines 393 and 394 build `comment = Literal("'") + restOfLine` and `.ignore(comment)`, so a `'` comment line is **skipped on purpose** and is not a defect. (A comment inside a state's row list also parses.)

**Upstream status.** Not reported. The comment handling is intentional. Everything else is the same defect as 12.2 (one cause, `parseAll`).

**Internal mitigation.** Patch 03 (as 12.2). The chart is hand-written in the subset STARS accepts, and `prox_check.py` raises on a chart line it cannot parse. Comments in the chart are ignored by STARS by design, and the checker does not treat them as content.

**Guarding tests.** As 12.2, plus the row-count check, which compares the chart row lines with the rows the checker read.

### 12.4 Duplicate `case` labels when a state has several guarded rows on one event (fourth finding)

**Description.** `printSmCode` (`autocoder/qf_backend/qfcoder.py` lines 189 to 191 at `b2f356d`) loops over every `<tran>` of a state and calls `printStateTransition` (lines 137 to 141) once for each. That function writes one `case <EVENT>_SIG:` per transition, from the template in `qftemplates.py` (`stateTransition`, lines 91 to 95: `case $(signal):` ... `return Q_HANDLED();`). A state with two or more transitions on the same event therefore gets the same `case` label twice, and the C does not compile. On our chart this is 15 duplicate labels in 11 (state, event) groups (for example S50 on NO_FRAMES_PENDING has four rows: E53, E39, E65, E55). It is a loud failure, not a silent one. I verified the line numbers on the pinned checkout (`git rev-parse HEAD` is `b2f356d99f3a35596631adb63ab51d5ba2af9e51`).

**Is it a bug or a deliberate difference?** Probably a limit of the intended style, not a defect that anyone wrote down. STARS's own models send one event to **one choice node with if/else**: `printTransition` (lines 96 to 128) turns a choice node into `if (guard) {...} else {...}`, and it asserts (lines 107 and 112) that a node has exactly one guarded branch and at most one unguarded else. More guards are written as a chain of nested choice nodes (`Complex_Junction.plantuml`). Nothing in `README.md` or `PlantUML_UsersGuide.adoc` says that two guarded transitions on one event are unsupported, and there is no error message; the user just gets C that does not compile. Upstream status: not reported.

**Which patch fixes it.** **Patch 01** (`patches/01-qf-guard-bubble.patch`), confirmed from its diff: `printSmCode` groups the `<tran>` elements of a state by trigger, and `printStateTransition` takes the whole group and writes all of its transitions in document order inside **one** `case`. (The same patch also chooses the return value, section 12.1.) Patch 02 only fixes a guarded internal transition inside such a merged `case`. Patch 03 is not involved.

**Choice-point experiment (2026-11-28): can the idiom replace our patches?** Nathan asked whether the verification was fair. `tools/stars_prox/experiments/choice_points.py` (an experiment, not a ctest) rewrites our chart into the STARS idiom as a test-only variant, runs it through **pristine** STARS at the pin and through our patched STARS, compiles it with the table test and compares it with the book oracle (79,488 cases). The production chart is not changed and the variants are not committed (the script makes them). The `parseAll` patch was **not** needed to parse the variants: pristine and "pristine plus patch 03 only" give identical results.

| Chart | Pristine STARS | Patched STARS (01+02+03) |
|---|---|---|
| production (102 lines) | does not compile: 15 duplicate labels | 0 mismatches, 0 return-class mismatches |
| V1, literal: each of the 11 groups becomes a choice chain (153 lines); an internal row becomes a branch back to its own state; root rows are reached by bubbling | compiles; **4,320 mismatching cases** (state 4,160), 992 return-class mismatches | compiles; 4,320 mismatching (state 4,304), 224 return-class |
| V2, inlined: as V1, and the root rows of LOCAL_COMM_CHANGE and RECEIVE_LNMD are copied to the end of the chain of every leaf, so nothing depends on bubbling (45 chains, 359 lines) | compiles; **144 mismatching cases**, 7,760 return-class mismatches | compiles; 144 mismatching, 7,136 return-class |

What it shows:

- **The duplicate labels are not a STARS limit for a chart written in the idiom.** Both variants compile on pristine STARS. The first evidence run's build A (does not compile) shows that our chart uses a form that STARS does not support, not that STARS cannot do guards. Patch 01's grouping is only needed because the chart writes several guarded rows per event as separate transitions.
- **The idiom still does not give the book's behavior, even in the most generous variant.** A choice branch always ends in a target, so an internal row (no exit, no entry; ruling U12a) has no form. It becomes a self-transition, which runs the entry action again. Concrete case (V2, S50 + NO_FRAMES_PENDING, X=1, Y=1): E53 should leave Y=1 (internal); the generated machine re-enters S50, runs E64 and sets Y=2. The same for S50 + LOCAL_COMM_CHANGE (E63) and S50 + RECEIVE_LNMD (E51, E52): 144 cases in all, all in S50 (the only state with an entry action). In V1 the root rows (E62, PA2, E51, E52) become self-transitions of the root, which re-enters S1: 4,320 mismatching cases.
- **A false guard still swallows the event** (section 12.1). The last branch of a chain has no else, so the handler ends with `return Q_HANDLED()`; the return class differs from the oracle in thousands of cases. In V2 this has no visible effect only because the root rows were copied into every leaf. That is the price of the idiom: 359 chart lines instead of 102, with the root rows repeated 18 times.
- **Patch status.** Patch 01 is still needed (the return value, so that a false guard bubbles, and the grouping for the chart as written; the idiom does not replace the return value). Patch 02 is still needed for the guarded internal rows of the production chart. Patch 03 is still needed as the guard against a silently dropped line (section 12.2), not for parsing. **Plainly: choice points make patch 01's grouping unnecessary for compiling, but they do not make patch 01 or 02 unnecessary for the behavior the book asks for, because they cannot express an internal transition and they swallow the event on a false guard.**

- **The choice chains are the nested form the QP backend allows, and they do not shorten the handlers.** `printTransition` (`qfcoder.py` lines 96 to 128) accepts one guarded branch and an optional else per choice node, so a group of n same-event rows is a chain of n choice nodes, each with one guarded branch and an else that leads to the next node. Both variants are built that way and pristine STARS accepts them (an asserted second guarded branch never occurs). Generated line counts of `Prox.c` (the experiment prints them; same lizard counting: first line to closing brace). The same four handlers stay over 60 in every column; V2 adds more:

| Chart | Pristine STARS | Repository patches 01 to 03 |
|---|---|---|
| Production (flat rows) | does not compile; text: S61 98, S60 87, HalfDuplex root 87, S50 79 | S61 **95**, HalfDuplex **91**, S60 **84**, S50 **77** (the numbers in section 7) |
| V1, literal chains | S61 91, root 85, S60 82, S50 74 (4 over 60) | S61 103, root 97, S60 90, S50 83 (4 over 60) |
| V2, root rows copied into every leaf | S61 120, S60 111, S50 102, and five more over 60 (8 in all) | longest 140, 18 functions over 60 |

  A chain adds an `if`/`else` per row instead of removing a `case`, and V2 repeats the root rows in 18 leaves. A chart-only restructuring that keeps the book's flat state numbering therefore does not get under 60 here. Splitting the long states into substates would probably shorten them (not tried), but it would break the S numbers of the book. The four handlers are recorded as proposed deviation CG-2 (section 7), awaiting Nathan.

I did not switch the production chart.

### 12.5 What is not claimed

- Whether the maintainers consider the false-guard return a bug. The documented QP contract says what a false guard must do. STARS's text says nothing either way.
- That the F Prime backend has the same gap.
- That the 33 `fprime` tests pass or fail (not run here).

## 13. Decision B: hand-written chart, book words beside the code

**Council answer 2026-11-28, B chosen** (Council, relayed by Nathan at 4:04 PM, refined by Duke at 4:05 PM). The first version of this approach (option A, Nathan's earlier choice (a)) generated the STARS input from the book chart with `convert.py`. Option B replaces the converter with a hand-written STARS chart (`tools/stars_prox/ProxHalfDuplex.plantuml`) plus the tags in the hook files, checked by `prox_check.py`.

Reasons:

1. In both options the condition that actually runs is hand-written (the guard and action bodies). The book words must be where that code is.
2. In option A the converter checked the chart text, not the code. A tag in the hook file is checked against the book at the place the code is.
3. One place per fact: topology in the chart, book words in the tags, rulings in `project_rulings.md`, the book in `book_tables.md`.

Tradeoff: **the diagram is less readable alone** (it shows hook names, not the condition text). The tags and `prox_trace.c` carry the words.

Conditions that came with the decision, and where each is met:

| Condition | Where |
|---|---|
| Independent oracle: the table test's expected results come only from `book_tables.md` and `project_rulings.md`, never from the chart, `rows.json` or the hook code | `book_model.py`, `harness/gen_harness.py` (section 5, item 1) |
| PA1, PA2, PC1, PC2 and the U1 to U12 rulings are a separate, cited delta, and nothing is skipped silently; every ruling is exercised | `project_rulings.md`, `ruling_used()`, `stars_prox_rulings_exercised` |
| Tags quote the book exactly, typos included, plus the corrected name and the ruling | section 6, check item 7 |
| One small script checks topology by S and E number, every tag, and writes the reference table; it fails on a missing or unparseable tag or row | `prox_check.py` |
| `parseAll=True`, the generated row-count check, every book row once, including E47 (E number on its label), E61, E69 | patch 03, `check_counts`, `prox_check.py` |
| Negative tests: a wrong target, a wrong tag text, a missing tag | `test_prox_check.py` (50 cases) |
| `convert.py` retired, kept in git history | section 14 |
| 235.1 re-pointing planned, not built | section 14 |

## 14. Retired converter and the future 235.1 re-pointing

**Retired tools.** `convert.py`, `book_check.py` and `test_book_check.py` were retired by the Council's B decision on 2026-11-28. They are not lost: they were committed in `11897a80` (the last commit that has them, the first commit of the tool chain), and the commit that switches to the hand-written chart removes them. To read one: `git show 11897a80:tools/stars_prox/convert.py`.

**Future: re-pointing to CCSDS 211.0-B-6 revision 235.1 (not built now).** When the book is replaced by a new edition, S and E numbers may change. The planned way is one step: a table of old-to-new S and E numbers, applied by one script to the three places that carry a book number, and then the checker is run against the new `book_tables.md`:

| Old id | New id | Applied to |
|---|---|---|
| (stub: to be filled when 235.1 is read, for example `E62` to `E6x`) | | hook names and chart labels, tags (`// E62:`), `project_rulings.md` rows, `prox_trace.c` |

The mapping table is a new dated plan file. Nothing in the tool chain depends on a number being stable except through that table, because every place that has a number is checked by `prox_check.py` against `book_tables.md`. The old `convert.py` (commit `11897a80`) is the reference for how the first version made names from the book ids.

