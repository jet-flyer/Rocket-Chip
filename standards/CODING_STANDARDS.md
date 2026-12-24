# RocketChip Standards and Protocols

## Coding Standards

**Coding standards are mandatory.** All code must adhere to these standards. Deviations require explicit approval and must be documented in the changelog with rationale. Approved exceptions are tracked in the Exceptions Table below.

### Foundation

This project draws from multiple safety-critical coding standards. None is treated as the supreme authority; each has a defined scope and the project applies a precedence rule when they conflict.

**This is the project's single coding standard — one consolidated "house" standard authored from multiple published safety-critical sources.** That is the recognized aerospace pattern: a project defines *one* Software Code Standard, which may be **derived from** published sources (DO-178C §11.8; NASA NPR 7150.2 / SWE-061 — "select, define, and adhere to" the project's standard; and JSF AV and JPL-C are themselves exactly this — one standard built from cited sources with inline provenance). The standards below are **inputs, not separate live standards run in parallel.** The per-rule mapping to each source is the *Cross-standard rule-equivalence map* further down — that map is the rule-to-source traceability.

**Source standards (timeline + lineage):**

| Year | Source | Lang | Built on / cites |
|---|---|---|---|
| 1998 / 2004 | **MISRA-C** | C | foundational (deferred — see chain-of-custody below) |
| **2005** | **JSF AV C++** (Rev C) | C++03 | built on MISRA-C:1998 + Ellemtel / Meyers / Stroustrup; cites DO-178B. **Our only adopted C++ source.** Frozen at Rev C (no successor). |
| **2006** | **Power of Ten** | C / general | standalone (Holzmann's 10-rule distillation); cites none |
| **2009** | **JPL-C** (D-60411) | C | **explicitly derives from MISRA-C:2004 + P10** (per-rule citations); JSF *consulted only*, not a basis |

**Lineage — the sources are interrelated (which is why consolidating them is coherent, not contradictory):** **JSF** built on MISRA-C:1998; **P10** is Holzmann's standalone distillation; **JPL-C** drew most heavily on MISRA-C:2004 + P10 **and explicitly lists JSF AV among the standards it consulted** in building its ruleset. They share DNA — they are refinements and re-syntheses of a common safety-critical lineage, not four independent rulebooks.

**How the three layer (they stack — they do not replace one another).** C++ is built *on* C, so a C standard's rules apply to the C-subset constructs and the general safety principles of our C++ code just as they do to C — they are **not** "C-only." So **P10** (fundamental safety principles — bounded loops, no recursion, return-checking, smallest scope, …) and **JPL-C** (C-language rules) **both apply to this codebase's C++ code**. Spacecraft code stays close to the silicon, which is exactly *why* the newer adopted standards are C-centric rather than C++-restricted — not a reason they don't apply. **JSF adds the C++-*specific* layer on top** — the rules for classes, templates, inheritance, RAII, namespaces, and exceptions that the C standards don't reach. This is the recognized **containment model** (NASA SWEHB: *fundamental practices ⊃ language-specific standards ⊃ project-specific standards*, each refining — not overriding — the layer above). JSF is therefore the C++-*specific* source, **not** "the" C++ standard governing the code alone.

JSF is frozen at C++03; where a later *still-compliant* practice refines a JSF rule, the house standard adopts the refinement **grounded in the adopted chain or the JSF rule's own stated intent** (never "modern is nicer") — see the worked consolidation decisions below. **C++ Core Guidelines** (free) is the modern-C++ reference for gaps JSF predates; **MISRA C++:2023** is the consolidated industry successor (it merged JSF/HIC++/AUTOSAR/CERT) but is paywalled — the eventual consolidation target, deferred per the chain-of-custody.

**MISRA-C chain-of-custody** (added 2026-05-13 per audit-coverage gap-fill cycle; council-approved with amendments):

MISRA-C is not directly audited as a separate standard. It is **absorbed by JPL C at LOC-5 and LOC-6** — the two MISRA-absorption tiers of JPL's six-level compliance framework:

- **LOC-5 (MISRA "shall" rules not already covered by LOC-1..4)** — 73 mandatory MISRA rules.
- **LOC-6 (MISRA "should" rules not already covered by LOC-1..4)** — 16 advisory MISRA rules.

Per JPL's institutional documentation, LOC-5 and LOC-6 rule text is MIRA Ltd. copyrighted and not included in the publicly distributed JPL Institutional Coding Standard PDF. Project policy 2026-05-13: **LOC-5 and LOC-6 are DEFERRED-WITH-RATIONALE.** Rationale:

1. **Paywalled rule source contradicts the open-source audit principle** stated in `standards/AUDIT_GUIDANCE.md` Appendix B.5 ("no proprietary or paywalled material required for routine audit work").
2. **~90% overlap with JSF AV C++ rules already fully audited** at Tier 3.1 — marginal new coverage relative to the paywall cost.
3. **Project tier is hobbyist / educational rocketry** (NAR / TRA scope, not airworthiness-certified). IEC 61508 HFT=0 framing applies; fault detection + safe-mode pivot, not formal fault tolerance.

**MISRA-C remains a candidate for full inclusion in any future formally-certified-code variant.** Specifically: a hypothetical Pro-tier / Gemini-class certification path (multi-MCU dual-core observer per `AGENT_WHITEBOARD.md` "In-flight fault recovery architecture") would naturally adopt LOC-5 and LOC-6 as part of formal verification work. See `docs/PROJECT_STATUS.md` "Side Projects & Future Product Lines" for the forward-looking pointer.

The deferral is **re-evaluated each cycle** at Tier 2.5a (deferred-with-rationale row walk) — 3-cycle stale-rationale threshold triggers explicit user re-disposition.

**Conflict resolution (case-by-case; conflicts are infrequent).** The sources rarely disagree — the full 2026-06 standards walk surfaced only a handful — so each conflict is resolved **once, at authoring time**, and the decision recorded here + in `docs/audits/RULE_VERIFIABILITY_TRIAGE.md`. The default and its two escape valves:

- **Default — the MORE-RESTRICTIVE rule applies** until the conflict is properly resolved. This is the conservative aerospace default (tighten, don't loosen, on incomplete information; mirrors MISRA's stricter-only re-categorization and IRL aviation practice — apply the most restrictive of two conflicting manuals until they're reconciled).
- **Escape (a) — not if prohibitively costly:** the more-restrictive rule is *not* imposed when compliance is prohibitively costly in code or mechanical terms; the conflict is then resolved deliberately, with the cost documented.
- **Escape (b) — not if a simple resolution is already apparent** from project needs + standard aerospace practice; adopt that resolution, documented.

> **Demoted (2026-06-23) from a hard rule to a soft factor: the former "newer standard automatically overrides older."** It is **retained as a consideration** — recency is real evidence in a conflict (a newer adopted standard *deliberately* relaxing an older rule — e.g. P10 explicitly declining single-exit — is a strong signal of a reconsidered judgment) — but it is **no longer automatic.** Research (aerospace standard-selection practice; DO-178C / NASA / JPL) found "newest always wins" is not a recognized pattern (projects **consolidate** sources rather than run a chronological precedence chain) and it produced unprovable compliance claims (you cannot be simultaneously "JSF-compliant" and "P10-compliant" where they disagree). So weigh recency as *one* input alongside restrictiveness, cost, project/aerospace practice, and source-scope (below) — don't let it auto-decide.

**Source-scope is also a soft factor — but a weak one for JSF specifically.** In a conflict, the breadth of a rule's source is a consideration: a principle from a broadly-scoped standard (P10 — general safety-critical code; JPL-C — JPL's institutional spacecraft standard) generally outweighs a rule that reflects one narrow system's quirks. **However, JSF is itself broadly intended** — its own Introduction states the purpose is *"to define a C++ programming style"* that is *correct, reliable, and maintainable* and *"portable to other architectures"*; it carries a permissive "any individual or institution" license; and it was adopted mostly by *non-military* embedded developers (Stroustrup later generalized its philosophy into the C++ Core Guidelines). The F-35 origin shows up mainly in the **domain constraints** it bakes in (hard-real-time, no free-store after init, no exceptions) — and our project **shares that exact profile** (deterministic flight code, no watchdog-restart mid-air). So for *this* project those constraints **strengthen** JSF's applicability, they don't weaken it. Net: source-scope rarely discounts a JSF rule, and here it largely reinforces JSF; it's a tiebreaker reserved for a genuinely single-system-specific rule, not JSF's general C++ guidance.

**Worked consolidation decisions** (source-grounded, from the 2026-06 standards walk):
- **Function pointers** — P10-9 (explicit ban) vs JSF-176 (typedef only): most-restrictive → **P10-9 governs**; FP-1 retired 2026-05-13 (`lm_solver.h` template dispatch).
- **Null pointer** — JSF-175 mandates literal `0`; the house standard uses `nullptr`, which **better satisfies JSF-175's own stated rationale** (a type-safe null, per Stroustrup, whom JSF-175 cites). Adopted via the rule's *intent*, not recency.
- **Single exit** — P10 *explicitly* states it does **not** require single-exit ("an early error return is the simpler solution"); JSF-113 carries its own early-return exception. House standard: **early-return / guard-clause permitted.**
- **Pointer casts (JSF-182)** — the rule bans casting to/from pointers, with **Exception 1** (`void*`→`T*` via `static_cast`, in low-level memory-management routines) and **Exception 2** (literal hardware-address→pointer). The 2026-06-23 L2-P5 walk inventoried every `reinterpret_cast` in `src/` and dispositioned per category: **literal/HW-address→pointer = compliant** (Exception 2, e.g. NVIC `0xE000E200`, `XIP_BASE`, PSRAM bases); **struct→`uint8_t*` for CRC = remediated** (CRC primitives take `const void*`; call sites convert implicitly; the lone internal cast is Exception 1); **buffer→header overlay = remediated** (`reinterpret_cast`→`static_cast`, Exception 1's low-level-memory-management domain); **QP/C `QEvt*`→derived event = centralized** into one `static_assert`-guarded `evt_cast<E>` helper. **Two native-code residuals** the rule bans with no applicable JSF exception — both justified by reasoning *external* to the ruleset (not a JSF exception clause), and therefore logged in `ACCEPTED_STANDARDS_DEVIATIONS.md`: **CAST-1** (MPU linker-symbol→`uintptr_t`; hardware-interface-required, truncation rationale provably inapplicable on a 32-bit target) and **CAST-2** (the `evt_cast` `QEvt*`→derived downcast; well-defined via the C++ standard-layout first-member guarantee, alignment-UB harm cannot occur; QP/C++ would retire it). The compliant categories above (Exception 1/2) are ruleset-internal and need no row. The earlier triage framing that "all of JSF-182 is a standing deviation" is an over-claim, corrected.
- **`continue` (JSF-190)** — P10/JPL are silent; JSF-190 governs by default coverage. More-restrictive applies and compliance is **cheap** (all 28 sites are mechanical guard-skip inversions, escape (a) not triggered) → **adopt the ban; remediate the sites.**
- **P10 Rule 2** (bounded loops) — Holzmann's own inverted-rule exemption for proven-non-terminating scheduler loops is part of P10 itself; the project's QF_run / Core-1 / fault-halt loops satisfy it (see `ACCEPTED_STANDARDS_DEVIATIONS.md` "Note on P10 Rule 2").
- **`<stdio.h>` (JSF-22)** — no source disagrees; applies (R-5 enforced project-wide).
- **Identifier naming (JSF 45/51/52)** — JSF 45 mandates underscore word-separation and 51/52 all-lowercase functions/variables/constants. The house convention deliberately uses **camelBack functions/variables, `k`-prefixed constants, `g_`-prefixed file-statics/globals, CamelCase types** and **supersedes JSF 45/51/52**; the `readability-identifier-naming` gate enforces the house scheme (not JSF). Earlier text citing this as "JSF AV 50-53" *compliance* (Pre-Commit Checklist) was an over-claim — corrected to reference this decision. (QP/Samek vs JSF house naming: AO statics use `g_` and state handlers use `lower_case` rather than Samek `l_` / `Xxx_initial`; safe because QP/C consumes function pointers and code is hand-written; revisit if QM codegen is ever adopted. See `docs/flight_director/QP_APPLICATION_GUIDE.md` §6.5 and `docs/decisions/QP_C_VS_QP_CPP_2026-09-07.md`.)

**References:**
- [JSF AV C++ Standards (PDF, 2005)](https://www.stroustrup.com/JSF-AV-rules.pdf) — foundational C++ catalog
- [JPL C Coding Standard (PDF, 2009)](https://yurichev.com/mirrors/C/JPL_Coding_Standard_C.pdf) — C-language refinement, newer
- Power of 10 Rules (Holzmann/JPL, 2006) — distilled top-10 safety-critical rules, newest
- [NASA Software Engineering Handbook (SWEHB)](https://swehb.nasa.gov/) — NASA-wide guidance (handbook, not a hard standard). Good general background for safety-critical software practice across the full project lifecycle (coding, safety, V&V, configuration management, etc.). The whole handbook is the reference; specific section citations live at the point where they're actually applied (e.g., a particular accepted-deviation row, an audit-procedure step, or a design-decision doc) rather than in this overview list.
- [NASA-STD-8739.8B, Software Assurance and Software Safety Standard (PDF)](https://standards.nasa.gov/sites/default/files/standards/NASA/B/0/NASA-STD-87398-Revision-B.pdf) — PRELIMINARY (Nathan, 2026-12-01). Not a coding standard. Section 4.2 is the test for the safety-critical file list: software is safety-critical when it causes or contributes to a hazard, controls a hazard function, mitigates a hazard, limits the damage, or detects, reports and corrects a hazard. The standard defines mission-critical as a separate class; the project puts logging there. The list and its reasons are in `standards/SAFETY_CRITICAL_FILES.md` (PRELIMINARY, to be approved by Nathan).
- [MIL-STD-882E, System Safety (PDF)](https://www.cto.mil/wp-content/uploads/2025/07/MIL-STD-882E-w_CHANGE-1.pdf) — PRELIMINARY (Nathan, 2026-12-01). Table IV software control categories (Autonomous, Semi-Autonomous, Redundant Fault Tolerant, Influential, No Safety Impact) and the Table V software criticality index. The safety file list uses the Table IV categories. An earlier version (MIL-STD-882C) is referenced by NASA-GB-8719.13 section 3.1.2.1 and FAA AC 450.141-1A. NASA-STD-8739.8B itself does not reference MIL-STD-882. The 882C levels (IA to IV) and the 882E categories use the same idea, but the labels and level limits are not a one-to-one match.
- [NASA-GB-8719.13, NASA Software Safety Guidebook (PDF)](https://s3vi.ndc.nasa.gov/ssri-kb/static/resources/nasa-gb-8719.13.pdf) — TO EVALUATE LATER (2026-12-01). Section 3.1.2.1 sorts software by how much control it has (the older MIL-STD-882C levels) and crosses that with hazard severity. This shows how the 882E control levels fit with NASA practice.
- [FAA AC 450.141-1A, Computing System Safety (PDF)](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_450.141-1A_Computing_System_Safety_20210816_v1_%28002%29.pdf) — TO EVALUATE LATER (2026-12-01). The FAA guide for commercial launch and reentry vehicles. It lets operators rank their software with the NASA guidebook levels. It is the closest of these sources to a rocket.
- **Domain-specific standards cited in sibling files:** other `standards/` and living tracking documents cite their own governing references at the point of use, including NASA NPR 7150.2D (SWE-146) in `standards/AUTO_GENERATED_SOURCE.md`, IEEE Std 1028-2008 in `standards/AUDIT_GUIDANCE.md`, and DO-178C / NASA-STD-8729.1 / IEC 61123 / MIL-HDBK-781A in `docs/PROBLEM_REPORTS.md`.

#### Cross-standard rule-equivalence map

*Amendment 2026-06-17.* This table maps rules across P10 / JPL-C / JSF AV that cover the **same property**, so a citation can be resolved to the standard that actually governs (per the precedence rule above) instead of whichever standard was checked first. It lists overlap clusters only — JSF-only and JPL-original rules with no cross-standard counterpart are omitted. Relation key: `==` equivalent wording/intent · `(` narrower (covers a subset) · `)` broader (covers a superset) · `~` related but distinct. Source: `docs/audits/RULE_VERIFIABILITY_TRIAGE.md` §5 (multi-agent triage of the full audited corpus; LOC-5/6 deferred-with-rationale per the MISRA chain-of-custody note above).

| Property | P10 | JPL-C | JSF AV | Governs | Relation |
|---|---|---|---|---|---|
| Function-pointer ban | 9 | — | 176 `(` | **P10-9** (broadest ban; JSF only requires typedef) | P10 `)` JSF |
| Pointer indirection ≤1 level | 9 | — | 170 | **P10-9** (single deref) vs JSF 170 (≤2 levels) | P10 `(` JSF |
| Check function return values | 7 | 14 | 115 `(` | **JPL-14 == P10-7**; JSF 115 narrower | == / `(` |
| Bounded loops (fixed upper bound) | 2 | 11 | — | **P10-2 == JPL-11** | == |
| No recursion | 1 | 4 | — | **P10-1 == JPL-4** | == |
| No dynamic allocation after init | 3 | 5 | 206 | **P10-3** == JPL-5; JSF 206 same intent | == |
| Limit preprocessor use | 8 | 20 | 26–32 `~` | **P10-8** == JPL-20; JSF 26–32 itemize specifics | == / `~` |
| Assertions / defensive checks | 5 | 16 | — | **P10-5 == JPL-16** | == |
| Declarations at smallest scope | 6 | 22 | 135 | **P10-6** == JPL-22 == JSF 135 | == |
| Fixed-width integer types | — | — | 209 | **JSF-209** (no P10/JPL counterpart) | JSF only |
| Compiler warnings = errors, clean | 10 | — | — | **P10-10** (no counterpart) | P10 only |
| One statement / declaration per line | — | — | 41–42 | **JSF-41/42** | JSF only* |
| Braces on all control blocks | — | — | 59 | **JSF-59** | JSF only* |
| `goto` prohibited | — | — | 189 | **JSF-189** (P10 silent; JPL via structured-flow) | JSF / `~` |
| No `<stdio.h>` | — | — | 22 | **JSF-22** (project-banned; see stdio retirement note) | JSF only |
| `const`-correctness | — | — | 134–138 | **JSF-134..138** | JSF only |
| No magic numbers / named constants | — | — | 151 | **JSF-151** | JSF only |
| Single point of exit (advisory) | — | — | 113 | **JSF-113** (project does not enforce SPoE) | JSF only* |
| Initialize before use | — | — | 142–143 | **JSF-142/143** (P10 implies via §init) | JSF / `~` |
| `enum` for related constants | — | — | 145–148 | **JSF-145..148** | JSF only |
| Header include-guard / one-definition | — | — | 27, 35 | **JSF-27/35** (`#ifndef` include guards used repo-wide) | JSF only |

\* JSF-only rows marked with `*` are areas where the newer standards (P10/JPL) are silent; per the precedence rule the older JSF text governs by default coverage. The full per-rule verifiability classification (Deterministic / Grey / Manual / Split / Compliant-by-construction), the LOC-5/6 deferral, and the open findings (over-claims, live violations, citation-count corrections) live in `docs/audits/RULE_VERIFIABILITY_TRIAGE.md`.

### JPL Additions (Pro Tier Goals)

These additional rules from JPL's standard are stretch goals for Pro tier:
- Mandatory `static_assert` for compile-time validation
- No uninitialized local variables
- Stricter `const`/`constexpr` usage
- Triple-voting on safety-critical variables

### Single-binary flight code

All code in `src/` on a production build is flight code. There is no compile-time flight/non-flight split and no per-file rigor tier. The same standards (this document + `standards/ACCEPTED_STANDARDS_DEVIATIONS.md`) apply uniformly. Pre-commit gates (host ctest, clang-tidy, flight target cross-compile) and the pre-push bench (bench_sim, once per push) run on any firmware-affecting change per the "categories not enumerations" policy (`scripts/ci/pre_commit_matrix.py`, paths in `scripts/ci/firmware_paths.txt`) — they do not branch on per-file classification.

**Per-file deviations are case-by-case.** When a particular file genuinely needs a documented exception to the project standards, the deviation is logged in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` with severity assessed at the time, not pre-allocated by a classification tier. The `src/fusion/eskf_codegen.cpp` CG-1 entry there (auto-generated codegen exceeding JSF AV Rule 1's L-SLOC limit) is the canonical example: the deviation is justified by the *specific* facts of that file (NASA SWEHB §8.11 auto-generated code), not by tagging it with a tier.

**Runtime access control** is the flight state machine's job, not a per-file label. When the system transitions from IDLE to ARMED, state-mutating CLI / diagnostic / test-mode paths are gated at runtime by `rc::test_mode_active()` and the state machine's phase checks (see the "R-25-exec test-mode audit invariant" section below). Read-only diagnostic paths remain available regardless of phase.

**stdio retired in src/*.cpp (2026-05-17, R-5 closure).** `<stdio.h>` is banned project-wide by the pre-commit hook. All diagnostic output uses `rc::rc_log` / `rc::rc_snprintf` / `rc::strbuf` from `include/rocketchip/rc_log.h`. `getchar_timeout_us` and `stdio_usb_connected` come from `pico/stdio.h` (SDK header, not libc `<stdio.h>`) and remain available for input/connection-state polling — they do not invoke `<stdio.h>`'s implementation-defined behaviors.

**History note (2026-05-21):** A three-tier table (Flight-Critical / Flight-Support / Ground) with per-tier rigor levels and a 12-row file roster was previously published in this section. Retired this commit. Original prescriptive levers (Ground stdio relaxation) were eliminated by R-5 (stdio removal, 2026-05-17). The remaining lever (per-tier descriptive labeling) was doing more documentation work than the table's accuracy / maintenance overhead justified — file role is better documented in per-file header doxygen and `docs/SCAFFOLDING.md` directory layout. The single-binary principle absorbs what the table was actually doing; case-by-case deviation logging handles the exception cases.

### R-25-exec test-mode audit invariant (2026-05-13)

Per council Approach A, the project enforces a mechanical audit invariant: **every state-mutating test affordance must check `rc::test_mode_active()` at entry**. Grep targets:

```
grep -rn "fault_force_" src/safety/      # every entry calls fi_test_mode_gate() (or fis_)
grep -rn "test_mode_active()" src/cli/   # every state-mutating Debug-menu branch
```

The host ctest `scripts_fault_force_gate_audit` (`scripts/audit/check_fault_force_gates.py`, landed 2026-05-21) mechanizes this: it walks every `fault_force_*` definition in `safety/fault_inject.cpp` + `safety/station_fault_inject.cpp` and verifies the first body line matches the `if (!fi_test_mode_gate("...")) { return; }` (or station-prefix `fis_`) pattern, with a documented allowlist for recovery actions (`fault_force_core0_stall_clear`, `fault_force_station_gps_restore`). It also verifies `rc_os_debug.cpp` state-mutating branches (`case 'l'/'L'`, `case '0'..'5'`) call `rc::test_mode_active()` before executing. Pre-commit hook runs ctest; the audit invariant cannot rot silently.

### Hardware-agnostic domain code (no product fork)

One codebase. No SKU fork. Domain code is hardware-agnostic **within the
compatible ARM class this tree already targets**: Pico-SDK RP2350 / Cortex-M33
boards selected by `PICO_BOARD` + `board_*.h` (Feather RP2350 HSTX, Fruit Jam,
scaffolded Pico 2 / Tiny 2350). That is not “any ARM,” not other ISAs, and not
a license to put pin maps in fusion.

**Edge (allowed to name silicon, pins, SKU, part):**
- `include/rocketchip/board.h` and `board_*.h` — pin maps, PSRAM presence, UART/LoRa wiring
- `include/rocketchip/job.h` and `job_*.h` — vehicle / station / relay role
- `src/drivers/*` that are named for a part (`icm20948`, `rfm95w`, `baro_dps310`)
- Pico SDK / QMI / XIP sequences that cannot exist without that peripheral

**Domain (must not name a board, pin, or SKU in the contract):**
- Flight director, guards, Go/No-Go, ESKF/math, calibration solvers, logging
  *layout* (flash as “some flash,” not Feather-era 8 MB)
- `version.h` firmware semver — board/job strings belong in board/job packs
- `config.h` is not a pin table and not a second `board.h`

**Forbidden:**
- Silent `else` → one flight board
- A driver or header titled as universal while it encodes one board’s GPIO/DIO/ADC
- Product I²C inventory (`switch` of part names) in a generic bus helper
- Domain comments that treat a sensor rate, IMU axis convention, or TRNG as
  the portable contract without saying which board/part it is tied to

A board-coupled init (PSRAM APS6404L, SX1276 DIO0, RP2350 TRNG shuffle) may
stay at the edge if the module banner says the part/board. Do not close a
leakage WN by adding “this is portable” to a Feather-only body.

L2-P5 sitting 4 (W-8 / HW-leakage cluster). Dispose those WNs against this rule;
do not close them against an unwritten standard.

### RP2350 Bare-Metal Platform Constraints

These constraints are non-negotiable. They exist because violations produce silent
crashes or USB failures that take hours to diagnose.
See `docs/agents/LESSONS_LEARNED.md` for the full debugging narratives behind each rule.
For silicon-errata compliance status (which errata affect us and how each is handled),
see `standards/RP2350_ERRATA.md`.

#### Memory

- **Large local variables (>1KB) must be `static` or heap-allocated.** Large locals
  cause silent stack corruption at function entry. *(LL Entry 1)*

#### USB CDC

- **Guard all USB I/O with `stdio_usb_connected()`.** When disconnected, do
  nothing — no printf, no getchar. *(LL Entry 15)*

- **Drain USB input buffer on terminal connection.** Garbage bytes from USB
  handshake trigger phantom commands. *(LL Entry 15)*

- **Let SDK handle USB.** Do not override SDK USB handling.

#### Flash

- **Flash ops make ALL flash inaccessible** — including USB IRQ handlers and code
  on both cores. Use `flash_safe_execute()` from `pico/flash.h` for all flash
  access. *(LL Entries 4, 12)*

#### Build System

- **CMake + Pico SDK only.** No PlatformIO, no Arduino.

- **All `#define` macros affecting class layout must be in global
  `add_compile_definitions()`.** Inconsistent macros across compilation units
  cause ODR violations — inline getters return garbage.

- **Board type before SDK import:**
  `set(PICO_BOARD "adafruit_feather_rp2350" CACHE STRING "Board type")`

#### Hardware

- **Verify I2C addresses against Adafruit defaults.** ICM-20948 is 0x69
  (AD0=HIGH), not 0x68. Run I2C scan to confirm. *(LL Entry 13)*

- **WS2812 requires `begin()` after construction.** Without it, `setPixel()` and
  `show()` silently no-op. *(LL Entry 6)*

#### Debugging

- **Use debug probe first** when USB is broken. Don't waste time on LED blink
  patterns. *(LL Entries 5, 11)*

- **Always include a version string** that changes with each significant build.
  During extended debugging sessions with multiple builds, use a monotonic build
  iteration tag (e.g., `Build: IVP30-fix-3`) and verify it in serial output
  before testing. `__DATE__ __TIME__` alone is insufficient — timestamps blur
  together across rapid rebuilds and the same binary flashed twice looks
  identical. *(LL Entry 2)*

#### General

- **No arbitrary numerical values.** Sample rates, buffer sizes, thresholds,
  timeouts — all must be justified by a source (datasheet, SDK docs, reference
  implementation, confirmed forum post). If no source exists, flag and ask.
  *Mechanical surface:* bare-literal candidates are gated by clang-tidy
  `readability-magic-numbers` (JSF 151; ignore list in `.clang-tidy`). When
  working that check’s output, require (1) a named constant and a *source* for
  non-obvious timeouts/sizes/thresholds, unless leaving the literal is impossible
  or highly impractical after review, and (2) flag ignore-list values that are
  still contextually magic — a clean tidy run does not mean every number is
  justified.

- **Research before implementing.** Before writing code that touches hardware
  interfaces or sensor drivers, check relevant documentation, datasheets, and
  recent forum posts for known issues.

- **Don't assume — ask.** If a task or design choice isn't covered by existing
  docs and research doesn't definitively answer it, ask before implementing.

### House Rules

Project-specific rules decided by the repo owner that supplement the external
coding standards above. Each rule is tagged with origin and date so it stays
distinct from adopted external standards and migrates cleanly into the planned
3-tier `standards/` split (tracked in `AGENT_WHITEBOARD.md`).

- **No in-band `0 = disabled` sentinels on config or physical-quantity APIs (Nathan, 2026-12-08):**
  Never overload `0` (or `(0, 0)`) to mean "disabled", "off", or "skip" on any
  mission profile setting, command parameter, or C++ API that takes a physical
  quantity (such as time, distance, speed, angle, coordinates, magnetic field,
  or temperature). A zero delay (for example, `0.0 s` on staging or separation
  charges) can be a real physical value ("fire immediately on trigger"). Separate
  enable or mode state from the numeric value (e.g., `OptionalParam<T>` in C++
  and explicit `ENABLED` / `DISABLED` enable keys in `.cfg` profiles, checked at
  generation and compile time).
  *Exemptions:* External wire formats that mandate `0` (CCSDS `hail_lifetime = 0`,
  NMEA/MAVLink enum `0`) and internal runtime counters or timestamps that are not
  configuration or physical inputs. Existing legacy sites in the tree are queued
  for a dedicated sweep in `AGENT_WHITEBOARD.md`.

- **Unvetted or WIP features do not link into field images (Nathan, 2026-12-05):**
  Any unfinished, unbench-verified, or experimental flight feature must be:
  1. Default **OFF** in `CMakeLists.txt` and in `profiles/*.cfg` (using
     `OptionalParam<T>` for optional numeric thresholds; no `0 = disabled`
     sentinels).
  2. Guarded behind an opt-in CMake flag that fails configure if enabled with
     `ROCKETCHIP_DEV_MODE=OFF` (reference pattern:
     `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` in `CMakeLists.txt`).
  3. Excluded from compilation (`target_sources`) or runtime initialization
     when `ROCKETCHIP_DEV_MODE=OFF`.
  4. Listed in `FORBIDDEN_FIELD_PATTERNS` inside
     `scripts/audit/check_field_elf_symbols.py` so Gate 4 fails closed if a
     WIP symbol leaks into either field ELF.
  5. Tagged in source with `WIP` or `VALIDATE` and linked to its active
     `AGENT_WHITEBOARD.md` or `docs/PROBLEM_REPORTS.md` entry.
  *Exemptions:* Stand-in values needed only for host unit tests must stay
  inside `#ifdef ROCKETCHIP_HOST_TEST` or `test/`. Any live stand-in constant
  in a flight build requires explicit owner approval and a tracked removal
  condition.
  *Graduation / retirement:* A WIP feature leaves this gate only by (a) explicit
  owner acceptance after hardware bench verification and removal of its `WIP`
  tag and field-symbol block, or (b) full deprecation and deletion from the
  tree.

### Prior Art Research

**Before implementing any hardware interface, driver, or novel functionality:**

1. **Check Pico SDK examples first** - For RP2350-specific implementations
   - SDK examples show idiomatic usage patterns
   - Hardware-specific quirks are often documented in examples

2. **Check Adafruit/SparkFun libraries** - These are our preferred hardware vendors
   - CircuitPython implementations often have clear, well-documented approaches
   - Arduino libraries show common patterns for similar MCUs
   - Check for errata workarounds they've already implemented

3. **Check ArduPilot as reference** - Useful for algorithms and sensor handling patterns
   - Calibration algorithms, sensor fusion approaches, flight state logic
   - Not a direct dependency — use as reference material, not imported code
   - Full ArduPilot integration (ArduRocket) is a future goal once ChibiOS RP2350 support ships

4. **Document findings** - When prior art influences implementation:
   - Reference source in code comments (e.g., "// Based on Pico SDK example...")
   - Note any deviations from prior art and rationale

**Rationale:** Proven solutions from established projects save time and reduce bugs. When millions of devices use a particular approach, that's strong evidence it works.

**See also:** `standards/VENDOR_GUIDELINES.md` — vendor-specific constraints, datasheet-sourced values, and OEM recommendations for all hardware components.

### Exceptions and Deviations

Approved deviations from coding standards are tracked in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md`. Compliance audit results are tracked in `standards/STANDARDS_AUDIT.md`.

### Adopted (Third-Party / Vendored / Toolchain) Code

These coding standards bind code the project **authors** ("native code"). Third-party, vendored, and toolchain-supplied code — Pico SDK, QP/C, lwGPS, MAVLink, ETL, and linker/CMSIS-provided symbols — is **"adopted code"**: it is **not re-derived to our standard**. It is assured at a *different level* — isolation behind a boundary/wrapper, interface + integration + behavioral/robustness testing, and service/field history. *(Basis: MISRA Compliance:2020 "adopted code"; DO-178C §12.1 Previously Developed Software; NASA SWE-027 / SWE-211; SEI CERT — compliance is defined only with respect to analyzer-visible source.)*

**NEVER auto-accept adopted code.** Bringing in any third-party code — and **every standards flag it raises** — requires individual evaluation before it may go on the accepted-via-vendoring list (the "Third-Party / Vendored Code" register in `ACCEPTED_STANDARDS_DEVIATIONS.md`): **(1)** the code is properly **sequestered / isolated**, and **(2)** it is **independently verified** that the rule's underlying *reason* no longer applies, or is satisfied at another level. Unevaluated vendor code is a finding, not an exemption. Excluding vendored code from a gate is legitimate **only if recorded** — silent exclusion is prohibited (it is the "looks-covered-but-isn't" failure mode the audit discipline exists to catch).

**Two registers, two justification logics.** A *deviation* is a justified rule-break in **our** code — we own the source line and justify the specific break. An *adopted-code acceptance* declines source-line ownership and justifies on the basis that the code is adopted + sequestered + does not compromise safety (MISRA Compliance:2020 deviation Reason 4). They are distinct lists with distinct logic; do not file vendor code as a deviation against our own code, or vice-versa.

**Hard floor.** A rule whose violation is an active safety hazard is never vendor-accepted — wrap or avoid the offending construct instead.

**Scalability (deliberate).** This register is the *seed* of a formal MISRA-style adopted-code Guideline Re-categorization Plan (GRP) + Guideline Compliance Summary (GCS) for higher-rigor tiers (Nova / RC-Pro / cubesat-rated, and Starcom). It is structured to **grow into** that formal process, not to be torn out — this project does not foreclose the path to formal certification.

### Auto-Generated Code

Code produced by a project generator — e.g. `scripts/generate_profile.py` → `src/flight_director/mission_profile_data.h` (mission-profile UX / setup wizard), and the ESKF SymPy codegen → `src/fusion/eskf_codegen.cpp` — is owned by its **generator + input**, which together are the single source of truth.

1. **Never hand-edit a generated file.** To change generated output, edit the generator and/or its input (`.cfg`, model, SymPy expressions) and regenerate — never patch the output directly, not even for a "quick" fix. A hand-edit silently couples the output to a change the generator cannot reproduce, and the next regeneration destroys it without warning. (Lived case: `mission_profile_data.h` drifted from its generator after a hand-added `#ifdef` protocol switch — surfaced 2026-06-23, L2-P5 walk; see `AGENT_WHITEBOARD.md` "Codegen audit".) If a generated file must carry something the generator doesn't yet produce, **add it to the generator/input**, then regenerate.
2. **Every generated file carries a banner** naming its generator + input source (ideally with the input's hash) and a "do not edit" notice.
3. **No silent drift.** Prefer wiring the generator into the build so the output is regenerated each build (it cannot drift from source). Where that is impractical, a gate/test must verify the committed output matches a fresh generation. Silent divergence between a generator and its committed output is the failure mode this rule exists to prevent.
4. **Standards bind the generator, not mechanically the output** (NASA SWE §8.11): the input model + generator script are held to this standard; the output is assured via the controlled generator + static analysis on the result. A generated file that exceeds a metric is an accepted deviation against the *output*, with the *generator* as the controlled artifact (see `ACCEPTED_STANDARDS_DEVIATIONS.md` CG-1).

### Comment Density

Target band: **15-25% comment density in `.cpp` files** (function-internal comment lines vs. total non-blank function lines).

**Why these numbers:**
- MathWorks Polyspace (MISRA/safety-critical static-analysis tool) defines `commentdensityfallsbelowthreshold` with a recommended **lower limit of 20%**.
- Arafati & Riehle 2009 ("The Comment Density of Open Source Software Code," ICSE NIER, 5,229 active OSS projects): mean = 19%, median = 17%, 15-25% is the empirically-observed healthy band.
- Elish & Offutt (100 Java OSS classes): mean = 15.2%, σ = 12.2.

**What counts in the measurement:**
- **Numerator:** lines starting with `//`, `/*`, or `*` (in-block).
- **Denominator:** total non-blank lines.
- **Scope:** `.cpp` files. **Header files (`.h`) are excluded** — Doxygen-heavy interface declarations naturally run 60-85% comments, and that's appropriate use of comments for API documentation.

**Per-context guidance:**
- **Flight-critical code** (per the File Classification table above): higher density is acceptable when the comment captures a hardware quirk, safety rationale, or load-bearing invariant. No upper limit codified for safety-critical contexts.
- **Ground / dev / test code**: 15-25% target applies strictly. Above ~30% in a single function is a smell — move multi-paragraph rationale to a decision doc (`docs/decisions/`), leave a 1-line pointer comment in the function.
- **Comments that paraphrase what well-named code already says** are noise regardless of density. Comments answer "why," not "what."

**When over-density is unjustified, do:**
1. Pull the multi-paragraph rationale out to a decision doc + a single-line pointer comment.
2. Delete comments that restate self-documenting code (well-named variables, obvious control flow).
3. Keep comments that explain hardware quirks, standards citations, lived-experience lessons (LL entry refs), or surprising invariants.

**Reference:** project policy 2026-05-13 (R-3 inlined fault handler shipped at ~41% density, refactored to extract rationale to `FAULT_HANDLER_DESIGN.md` and bring inline density down). Cycle-end audit 2026-05-13: src/ overall `.cpp` density = 21.8% (within band); all subdirs healthy.

### Scratch Tools and Dead-Code Discipline

Project policy 2026-05-22 (four-persona council: NASA/JPL Avionics Lead + Embedded Systems Professor + ArduPilot Core Contributor + Cubesat Engineer, unanimous on both rounds). Origin: WB grooming surfaced (a) one debug-tool scratch directory (`tools/i2c_bare_test/`) that had accumulated since 2026-04-18 without an explicit scratch designation, and (b) recurring evidence that dead code accumulates silently (R-5 Unit D caught `src/telemetry/telemetry_service.cpp` orphaned for ~6 weeks; LL Entry 36's bench_sim regex went stale for 5 days).

#### Scratch tools

One-off debug tools that surface during a debug episode and aren't part of the active build live in `tools/scratch/<name>/`. The path declares the status — readers (and future agents) treat anything under `tools/scratch/` as not maintained, not gated by CI, may not build under a newer SDK/toolchain.

Per-directory hygiene:

- **`_PURPOSE` file** (3-5 word description + date + LL reference if applicable). Lower overhead than a README; the path already carries the status declaration. Example: `Fruit Jam I2C probe, 2026-04-17, LL 41`.
- **Source-only.** No `build/`, no generated artifacts. The existing `.gitignore` rule `build/` (line 2) catches nested `tools/<name>/build/` correctly — verified 2026-05-22 via `git check-ignore`.
- **Graduation rule.** When a scratch tool sees 3+ uses by 2+ people, it graduates to `tools/<name>/` (drops the `scratch/` prefix). Adds a README at graduation time.

Stale-review fires mechanically at milestone close — see `docs/agents/SESSION_CHECKLIST.md` item 17a.

#### Dead-code discipline

Dead code is a **one-time-inventory + per-commit-discipline** problem, not a periodic-sweep problem. Scheduled sweeps don't run; commit discipline does.

**One-time inventory.** Run a thorough sweep when accumulated evidence (orphaned TUs surfaced at milestone audits, stale doc references caught during retroactive walks) indicates real accumulation. The inventory pillar: (a) **code dead-code** via `nm`/linker-output diff against `ROCKETCHIP_SOURCES`, layered with compiler `-Wunused-function`/`-Wunused-variable` for `static` symbols; (b) **doc references to removed code** via grep against state-of-system protected docs for symbols the (a) pass surfaces. Output is a markdown report under `docs/audits/`, **not a list to auto-delete**. Human walks the report; allowlist accretes for confirmed-not-dead findings.

Inventory tooling (`scripts/audit/find_dead_code.py` or similar) is in-scope for whole-TU orphans (high value, low false-positive rate) and compiler-warning aggregation. **Out of scope** for AST-walking dead-branch detection (false-positive rate too high; rely on `-flto` + `-Wunreachable-code` if needed), dead CLI command detection (no script can know what's "needed" — hand-walk dispatch switches against user-facing CLI docs), and dead global variable detection (semantic analysis required). Per ArduPilot's false-positive-asymmetry argument: a wrong "dead" classification produces an outage; a missed dead artifact produces a 1KB-flash waste. Bias toward false negatives.

**Per-commit discipline.** When a commit removes a function, file, or symbol, the same commit walks (a) callers (compiler catches), (b) callees that were only called by the removed symbol (one-line grep; no automation), and (c) protected-doc references (existing trigger-driven-edit rule per `SESSION_CHECKLIST.md`). The commit message cites the walk: "Removed X; verified Y, Z no longer referenced; SAD/SCAFFOLDING/AO_ARCHITECTURE clean."

**History trace before deletion.** Before deleting code surfaced as orphaned, trace its git/CHANGELOG history (`git log --all --oneline -- <file>` + `grep -ni <symbol> CHANGELOG.md`). The trace can reveal: (a) code intentionally kept in a partial state for a reason that still applies (don't delete; restore the intended metadata that drifted), (b) code that was already removed once and re-introduced (check whether the re-introduction was deliberate), or (c) no prior decision (straightforward deletion candidate). Added 2026-05-22 after a host-test cleanup pass where the "kept for tests" justification turned out to be ambivalence rather than a load-bearing decision.

---

## Communication Protocols

### Telemetry

| Protocol | Use Case | Notes |
|----------|----------|-------|
| **MAVLink v2** | Primary telemetry | Compatible with QGroundControl, Mission Planner |
| **RFM69HCW** | Physical layer for long-range | 915MHz ISM band (US), current testing board |
| **WiFi** | Short-range / ground testing | ESP32 variants only |
| **Bluetooth/BLE** | Config and data download | ESP32 variants, close-range |
| **NRF24L01** | Budget short-range option | 2.4GHz, mentioned as alternative |

### Sensor Buses

| Bus | Speed | Use Case | Notes |
|-----|-------|----------|-------|
| **I2C** | 400kHz (Fast Mode) | Most sensors | STEMMA QT connectors, easy daisy-chain |
| **SPI** | Up to 10MHz+ | High-speed sensors, SD card | Lower latency than I2C |
| **UART** | 9600-115200 baud | GPS, debug serial | GPS typically 9600 default |

### GPS Protocols

| Protocol | Notes |
|----------|-------|
| **NMEA** | Standard ASCII sentences, human-readable |
| **UBX** | u-blox binary protocol, higher precision/rate |

---

## Data Formats

### Logging

| Format | Use Case | Notes |
|--------|----------|-------|
| **CSV** | Human-readable logs | Easy post-flight analysis, larger file size |
| **Binary** | High-rate logging | Compact, requires parser, preserves precision |
| **MAVLink** | Structured telemetry logs | Compatible with existing analysis tools |

### Configuration

| Format | Use Case | Notes |
|--------|----------|-------|
| **YAML** | Changelogs, mission configs | Human-readable, good for structured data |
| **Header files** | Compile-time config | `config.h` style for build-time settings |

---

## Hardware Interface Standards

| Standard | Description |
|----------|-------------|
| **Feather** | Adafruit board form factor (50.8mm x 22.8mm) |
| **FeatherWing** | Expansion board standard for Feather |
| **STEMMA QT / Qwiic** | 4-pin JST SH connector for I2C (3.3V) |
| **SWD** | Serial Wire Debug interface for programming/debugging |

### Platform-Specific Coding Rules

| Rule | Correct | Incorrect | Rationale |
|------|---------|-----------|-----------|
| LED Pin | `PICO_DEFAULT_LED_PIN` | `7` or other hardcoded value | SDK defines correct pin per board variant |
| Delay | `sleep_ms()` | `busy_wait_ms()` | `sleep_ms` works with SDK timers |
| Large objects | `static ClassName g_obj;` | `ClassName obj;` in function | Stack space is limited; large objects cause overflow |

### Memory Allocation Rules

**Large Object Allocation:** Objects larger than ~1KB should use static allocation, not stack allocation:

```cpp
// CORRECT: Static allocation at file scope
static CompassCalibrator g_calibrator;

int main() {
    g_calibrator.start(...);  // Use the static instance
}

// INCORRECT: Stack allocation in function
int main() {
    CompassCalibrator calibrator;  // May cause stack overflow!
    calibrator.start(...);
}
```

**Why:** RP2350 default stack size is limited. The compiler pre-allocates stack space at function entry, so crashes appear to happen before any code executes. Symptoms include:
- Random-looking crash points (actually at function entry)
- Crash happens after some printf output, before the next
- No error message - device just stops responding

**Objects known to require static allocation:**
- Any object with large internal buffers (calibration matrices, sensor history, etc.)

**Debug tip:** When a crash appears random, try moving large local variables to static allocation.

---

## Safety and Regulatory

### RF Regulations (US)

| Band | Regulation | Limits |
|------|------------|--------|
| **915MHz ISM** | FCC Part 15 | Power and duty cycle limited, license-free |
| **2.4GHz ISM** | FCC Part 15 | WiFi, Bluetooth, NRF24L01 |

*Check local regulations for non-US deployments.*

### Rocketry Safety Codes

| Organization | Applies To |
|--------------|------------|
| **NAR** (National Association of Rocketry) | Low/mid power |
| **TRA** (Tripoli Rocketry Association) | High power |

### Pyro Channel Safety

Firmware handling pyro channels must implement:
- Software arm state (cannot fire unless armed)
- Physical arm switch recommended (Pro tier)
- Continuity checking before arm
- Timeout/auto-disarm after landing
- All pyro code requires council review before merge

### Watchdog Requirements

- Watchdog timer must be enabled in flight-critical code
- Watchdog timeout appropriate for loop rate
- Watchdog kick only in main loop (not in interrupts)

---

## Software Architecture

### Flight Director & Mission Profiles

The **Flight Director** is the runtime engine — event-action-state architecture that tracks flight state, processes events, and executes transitions. It contains a hierarchical state machine at its core:
- States: IDLE, ARMED, BOOST, COAST, DESCENT, LANDED, ERROR
- All transitions logged
- Timeout fallbacks for stuck states

The **Mission Profile** is the configuration data that feeds the Flight Director — it defines phases, transitions, guard conditions, actions, and hardware mappings for a specific vehicle type. Same hardware runs different Mission Profiles for different applications.

The Flight Director follows the Mission Profile. See `docs/flight_director/` and `docs/mission_profiles/` for details.

### Protocol Module Boundaries, External Tooling, and Air Endianness

- **Standard-guided module boundaries (soft rule):** When splitting or organizing protocol or standards-backed modules, use the governing specification's sublayers and section boundaries (for example CCSDS `211.0-B-6 §2.1.4` sublayers or `232.1-B-2 §5`–`§6`) as the primary guide for file boundaries so code layout aligns with requirement traceability (`starcom/CONTRIBUTING.md`).
- **External frameworks, code generators, and air endianness:** On MCU targets (`RP2350`, `STM32H7`, `ESP32-S3`), adopt external code generators only when they run offline on the host and emit zero-heap, non-virtual C/C++ with zero mandatory flight runtime. NASA `cFS` (`cFE`, `EdsLib`, `CCDD`, `CF`) and `JPL F´` (`FPP`) serve as design references, not MCU flight dependencies. Multi-byte CCSDS air SDU fields use explicit big-endian pack/unpack functions rather than raw host-struct `memcpy`. Full rationale and hardware threshold: `docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md`.

---

## Code Verification Process

All code changes must pass the verification checklist before merge to main.

### Pre-Commit Checklist

1. **Build Verification**
   - [ ] Code compiles without errors
   - [ ] Code compiles without warnings (`-Wall -Wextra`)
   - [ ] All affected targets build successfully

2. **Standards Compliance**
   - [ ] Naming conventions followed (project house convention — supersedes JSF 45/51/52; see Foundation → Worked consolidation decisions → Identifier naming):
     - Constants use `k` prefix: `kSampleRate`, `kMaxRetries`
     - Global variables use `g_` prefix: `g_sensorData`, `g_calibrationState`
     - Pointers use `p_` suffix in name: `p_buffer`, or `g_p_` for global pointers
   - [ ] No magic numbers (JSF AV Rule 151) - named constants required (not optional
         style); clang-tidy `readability-magic-numbers` is the mechanical check.
         On hits: name + source non-obvious values unless impossible/highly
         impractical after review; flag ignore-list hideouts for judgment (see
         `.clang-tidy` magic-numbers note + "No arbitrary numerical values" above)
   - [ ] No dynamic allocation after initialization (JSF AV Rule 206) for production code
   - [ ] Fixed-width types used (JSF AV Rule 209): `uint32_t`, `int16_t`, not `int`, `long`
   - [ ] No exceptions, RTTI disabled for embedded targets
   - [ ] If deviation required, documented in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md`

3. **DEBUG_OUTPUT.md Compliance** (for code with serial output)
   - [ ] USB CDC wait pattern followed (visual feedback, settle time)
   - [ ] Debug macros used (`DBG_PRINT`, `DBG_ERROR`) not raw `printf` in production
   - [ ] NeoPixel/LED status patterns match documented conventions

4. **Documentation**
   - [ ] CHANGELOG.md updated for significant changes
   - [ ] Code comments explain "why", not "what"
   - [ ] New modules have header file documentation

**Fresh `git worktree` / empty tree:** the pre-commit hook **silently skips** Gate 2 (clang-tidy) without `build/compile_commands.json` and Gate 3 (host ctest) without `build_host/` + `CTestTestfile.cmake`. A green commit then means “nothing was reported,” not “the checks ran.” Short-lived or docs-only worktrees can ignore this. Before committing `src/` from a new tree, configure it (`cmake -B build_host` and, for tidy, `cmake -B build -G Ninja`) or commit from a tree that already has those dirs. Gate 4 (flight target cross-compile) does **not** skip: a staged firmware path with no configured `build_flight/` or `build_station_flight/` blocks the commit (`cmake --preset vehicle-flight -G Ninja`, `cmake --preset station-flight -G Ninja`). Fast-forward onto `main` does not re-run the hook. See `scripts/hooks/pre-commit`.

### Pre-Merge Review

- [ ] Self-review completed using checklist above
- [ ] Any new standards deviations logged with severity assessment
- [ ] Safety-critical code (pyro, state machine) requires council review

### Deviations Tracking

All standards deviations must be logged in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` with:
- Location (file:line)
- Standard violated
- Severity level (Critical/High/Medium/Low/Accepted)
- Difficulty to fix (Trivial/Easy/Moderate/Hard)
- Rationale for deviation
- Remediation plan (if applicable)

See `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` for current deviation log and review schedule.
