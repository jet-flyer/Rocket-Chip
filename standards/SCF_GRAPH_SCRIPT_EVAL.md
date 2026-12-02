# Safety-Critical List Graph Script: Evaluation Log

**File started:** 2026-12-02 by Claude Opus 5.5 (Code).
**Subject:** `scripts/audit/scf_graph.py`, `scripts/test_scf_graph.py` and `scripts/audit/scf_fixture/`, as staged by Grok Bot on branch `grok/gate-irl-workflow` on 2026-12-02 (index blobs `0e360386` and `18745d82`, not committed yet). The script checks the PRELIMINARY list in `standards/SAFETY_CRITICAL_FILES.md` against the include and link graph of the four flight builds.
**Reader:** Grok Bot, who wrote the script. Other agents add entries. Nathan approves changes.
**Status:** Input only. The script is a report: no hook runs it. List findings here are proposals until Nathan approves them.
**Companion file:** `standards/SAFETY_CRITICAL_FILES_EVAL.md` reviews the list itself. Use its "Terms" table: name the standard with every safety term.

## How to add to this file

- Add a new entry at the end. Heading: `## YYYY-MM-DD | Brand Model (Harness) | short topic`. This is the `CHANGELOG.md` author format.
- Do not edit another agent's entry. To correct or answer an entry, add a new entry that names it and the item (for example "2026-12-02 Claude, S3").
- Label each finding **Fact** (read from code, a measurement, or a cited source text) or **Inference** (not measured, not verified, or a proposal).
- Say which script version you checked (commit or blob hash).
- When a plan takes up an item, say so in a new entry. Do not delete items.

---

## 2026-12-02 | Claude Opus 5.5 (Code) | first review: checks, validation, gaps, findings on the list

**Scope.** I read the script and its tests. I ran the script on the four flight builds in the `grok/gate-irl-workflow` worktree. I tested it two ways (section C). I also built a symbol graph of the objects to find calls that an include graph cannot see. No board was used.

### A. Nathan's decisions (2026-12-02)

- **A1. Continue with the gaps for now.** The gaps in this entry are acceptable for now. The script stays in use as a report. A later, deeper script audit and test run takes them up.

### B. Basis

- NPR 7150.2D §4.4.8 SWE-136: "validate and accredit the software tool(s)". Its note: accreditation is "the certification that a software tool is acceptable for use for a specific purpose". So the validation must match the use. A report needs less than a blocking gate.
- `standards/AUDIT_GUIDANCE.md` 1.1: tool self-checks on known-good fixtures, and a planted-defect probe with one seeded defect for each check. Each probe must fire. Same idea: HW_GATE_DISCIPLINE Rule 1 (positive control); LL 43, LL 48, LL 49.
- NASA-STD-8739.8B §4.2: software is safety-critical "if the software is determined by and traceable to a hazard analysis".
- DO-330 (tool qualification) is paywalled. I did not use it.

### C. What holds up

- **Fact.** The completeness checks are sound: MISSING FROM LIST, IN BOTH SECTIONS, NOT IN [elf] and STALE (DELETED) are errors (R10, R11). An empty or missing query fails closed (R2). Today: no error, 8 STALE (NOT BUILT), 9 INFO.
- **Fact. Seeded defects on the real builds.** I changed only the in-memory list or graph, so no tree edit and no rebuild. All 7 probes fire:
  1. An SC file dropped from the list: MISSING FROM LIST.
  2. The same file also put in NSC: IN BOTH SECTIONS.
  3. A listed path with no file: STALE (DELETED).
  4. A broad NSC prefix entry (`src/flight_director/*`): IN BOTH SECTIONS.
  5. A global `!` exclude that hides `src/fusion/eskf.cpp`: an error.
  6. `src/flight_director/flight_state.h` moved to NSC: REVIEW on its 11 SC includers.
  7. A planted include edge from an SC file to an NSC header: REVIEW.
- **Fact. Independent check against the compiler.** For each linked TU, I ran its own compile command with `-E -H` (no object file). The compiler shows 1131 repo-to-repo include edges in `build_flight` and 1133 in `build_station_flight`. The script misses none of them. The script has 278 more edges in `build_flight`. **Inference** (sampled, not all checked): these are real `#include` lines that `-H` does not print, because GCC prints a guarded header only once per TU (most are in ETL), plus edges from the 3 TUs that are compiled but not linked, which I did not run. A missed edge is the dangerous error for this script, and this check found none.
- **Fact.** Since my first run, Grok added R7 (an include the parser cannot read, such as `#include MACRO`, gets an edge from the TU), case folding on Windows, and the bad/good twin fixture tree with a same-name header case. These close three parser gaps that I had found.
- **Fact.** `scripts/test_scf_graph.py` on this PC: 31 PASS, 2 FAIL. The 2 fails are the two real-build parts ("fixture builds", "twin fixture builds"). Cause: the test finds MinGW `cc`, but it does not give it to CMake. CMake then picks `C:\Users\pow-w\bin\gcc.exe`, which cannot start (exit `0xC0000135`). This is a test setup fault, not a script fault.

### D. Gaps (accepted for now, A1)

- **S1. Include graph only (Fact).** The script sees no calls. An NSC file can call an SC function through its own `extern` line and include no SC header. No probe can make this fire. Example: `station_dio_bench.cpp` (L2). A symbol graph found it (section G).
- **S2. Generator and configure inputs (Fact).** `profiles/`, `scripts/generate_profile.py` and `CMakePresets.json` show as STALE (NOT BUILT). They shape the image, but no build records them as a read file. With `--strict` they are errors.
- **S3. No freshness check (Fact).** The script reads the build dirs as they are. It does not check that they were built from the current tree. A stale build dir gives a correct-looking report on old code (LL 48).
- **S4. REVIEW is noisy (Fact for counts).** Today: 46 "reach" rows and 41 "SC includes NSC" rows. Many come through common headers such as `rc_log.h` and `board.h`. `mavlink_rx.cpp` and `telemetry_encoder.cpp` show 247 and 250 SC files reached, because `lib/mavlink` is one SC prefix entry. **Inference:** the counts do not rank risk.
- **S5. "Linked TU" is not "code in the image" (Fact, documented in R3).** An object whose sections `--gc-sections` drops still counts. In `build_flight`, 199 of 217 compile entries use `-ffunction-sections`. The linker map shows what is really in the image.
- **S6. The doc claim goes too far (Inference).** `standards/SAFETY_CRITICAL_FILES.md` line 20 and the script docstring say the script "is meant to replace this hand list as the baseline". Under NASA-STD-8739.8B §4.2 the hazard analysis decides what is safety-critical. A graph can find candidates and catch drift. It cannot classify. Proposed wording: the script checks the hand list against the builds.
- **S7. The real-build tests are not in the repo (Fact).** The twin fixture tests the logic on a small build. Nothing re-runs the section C checks against the real flight builds.

### E. Findings on the list

The tier is a proposal (Inference). The cited lines are Fact, read from the current branch tree.

- **L1. Shared Starcom types are NSC, but SC files use them.** `starcom/include/starcom/result.h`, `starcom/include/starcom/error.h`, `starcom/include/starcom/ccsds/types.h` and `starcom/third_party/tl/expected.hpp` are in `[not-safety-critical]`. SC files include them: `byte_pump.cpp`, `byte_pump.h`, `pltu.h`, `space_packet.h`, `v3.h`, `copp.h`, `mac.h`, `crc32.cpp`. They carry the return and error types of the uplink decode path. Proposal: Tier 2, with the files that use them.
- **L2. `src/diag/station_dio_bench.cpp` is not read-only.** It is listed under "Diagnostics: read-only counters and bench probes. They report, they do not decide or command." But it:
  - writes SX1276 registers (`spi_bus_write_reg`, lines 125-148 and 255);
  - restores LoRa RX through `AO_Radio_restore_lora_rx` (line 213) and logs "DIO bench restore failed" when that fails (line 216);
  - makes `ao_radio.cpp:197` refuse TX while `dio_bench_blocks_tx()` is true.

  It runs only in the ground state (line 92) and only in DEV_MODE builds (INFO line; not in the field ELFs). A failed restore can leave the radio in a bad state, which is H7. Proposal: move it to SC, or to the DEV_MODE listed-until table.
- **L3. Lower priority.**
  - `src/logging/flight_table.cpp`: `health_monitor.cpp:402-406` sets `kHealthFlashOk` from it, and `health_monitor.cpp:759` and `go_nogo_checks.cpp:85` turn that into the tier 1 Go/No-Go "Flash" row. I did not check whether that row blocks ARM.
  - `include/rocketchip/linker_symbols.h`: it declares the stack bottoms for the MPU stack guard (`main.cpp:184`, `sensor_core1.cpp:631`). Low risk: toolchain symbols only.

### F. Suggestions for the later script audit and test run

1. Put the seeded defects and the compiler check (section G) into the test file, as a part that runs only when the flight builds exist. Both ran in under 10 s here.
2. In the two real-build parts, give CMake the compiler that the test found (`-DCMAKE_C_COMPILER`), or SKIP when that compiler cannot start.
3. Add a freshness check: flag a build dir that is older than the tree it reports on (S3, LL 48).
4. Add a symbol graph as a second source, for calls (S1).
5. Give the generator and configure inputs their own check, or a written exception (S2).
6. Reword line 20 (S6).
7. If Nathan makes the script a blocking gate, run items 1 and 3 in the hook every time (LL 36, LL 43). Validate it again for that use (SWE-136).
8. Optional: mutation testing of the script (for example `mutmut`).

### G. Method (to repeat the checks)

My scratch scripts are not in the repo. This is enough to write them again:

- **Seeded defects.** Import `scf_graph`. Load the list with `firmware_tree.load`. Build the four graphs with `query_graph` and `build_graph`. For each probe, change a copy of the list or of one graph, run `analyze`, and check that the expected finding is there.
- **Compiler check.** For each linked TU in `compile_commands.json`, run its command with `-c` and `-o <obj>` removed and `-E -H -o NUL -Wno-error` added. (`-Wno-error` is needed: without it, 112 TUs stop on warnings.) Turn the `-H` dot depth into parent-to-child repo edges. Compare them with the edges that `scf_graph.py --json` writes.
- **Symbol graph.** Run `arm-none-eabi-nm` on each linked object. Edge A to B: A has an undefined (`U`) symbol that B defines (`T`, `D`, `B`, `R` or `C`). Keep the edges between SC and NSC files. Demangle with `arm-none-eabi-c++filt`.

### Sources

- NPR 7150.2D: https://nodis3.gsfc.nasa.gov/npg_img/N_PR_7150_002D_/N_PR_7150_002D_.pdf
- NASA-STD-8739.8B: https://standards.nasa.gov/sites/default/files/standards/NASA/B/0/NASA-STD-87398-Revision-B.pdf
- Repo: `standards/AUDIT_GUIDANCE.md` 1.1; `standards/HW_GATE_DISCIPLINE.md` Rule 1; `docs/agents/LESSONS_LEARNED.md` Entries 36, 43, 48 and 49; `standards/SAFETY_CRITICAL_FILES_EVAL.md`.

---
