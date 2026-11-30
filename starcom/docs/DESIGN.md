# Starcom - Canonical Design Record (Condensed)

**Condensed 2026-06-22 on feat/condense-starcom-ccsds-prelim-20260622.**  
This is the single canonical record consolidating:
- research/ccsds_domain_claude.md (Claude CCSDS domain research)
- research/ccsds_domain_grok.md (Grok CCSDS domain research)
- research/library_craft_claude.md (Claude library-craft research)
- research/library_craft_grok.md (Grok library-craft research)
- comparison.md (Claude Entry 1 + Grok Entry 2 + Grok Council Review)
- design_record_claude.md (Claude scope + council rounds + standing decisions)

**No substantive data loss rule:** Every load-bearing fact, table, enumerated list, decision (D-1..D-5), scope statement, state-machine description, coverage/gap note, prior-art item, conformance note, and council verdict from the six sources appears here either verbatim (small/precise items) or via explicit attributed inclusion with section reference. Historical research docs remain untouched as primary sources.

**Governing scope:** design_record_claude.md section 0 (lifted below) + refinements in Round 3.

**Sources remain historical.** Append-only spirit preserved by leaving comparison.md/design_record_claude.md as-is; this DESIGN synthesizes without rewriting them.

---

## Section 0 Canonical Scope & Audience (verbatim from design_record_claude.md section 0, governing)
## 0. Canonical Scope & Audience (the framing that governs everything below)

**Starcom is a standalone, universal CCSDS data-link library.** It is built for *any* consumer that needs CCSDS-conformant (or CCSDS-derived) telemetry and command links — cubesats, ground stations, high-altitude balloons, research platforms, drones, and high-power rocketry. **Rocket-Chip (RC) is the first consumer and the integration driver — it is not the owner, and it is not the boundary of the design.**

**What Starcom is, and why now (settled 2026-06-19):** *What* it is never changes — a **universal telemetry/command library that implements CCSDS data-link codecs and procedures (per-book scope in CONFORMANCE; not formally CCSDS-compliant).** The *why* and *when* are RC-specific: RC's **radio telemetry is currently broken** (improper half-duplex handling; MAVLink only works over direct serial), which is a **flight blocker**, and prior ad-hoc band-aids (a STOP-GAP retry/ACK layer + RadioScheduler TX-window hacks) have cost more time than a principled implementation would have. The universal goal and the RC blocker are *not* in tension: the blocker is *why we build it now*; the universal library is *what we build*. And doing it right is not a luxury — because band-aids mask the failure chain, a clean principled foundation is the **diagnostic instrument** that lets the real bug (and the next one behind it) finally surface. (See Round 3.)

**Two distinct goalposts — keep them separate:**
- **Library end goal = the CCSDS Blue Books.** Full standards compliance. This destination is *precisely defined* by the standards and reached *incrementally* — it is not fuzzy.
- **MVP goalpost = empirical.** "Minimum functionality — the telemetry link genuinely works, verified." Its exact location is *unknown until crossed*, because masked cascading issues only surface once the layer beneath them is genuinely fixed. Do not declare victory before crossing; the MVP "fires" when the real link works on the bench, not when a predefined feature checklist is ticked.

Consequences that bind every decision in this document:

1. **RC is one user among many.** Any argument that holds "because RC needs X" must be re-derived as "because the library serves many consumers, of whom RC is one." RC-specific facts (a particular MCU, a particular coding standard, a 915 MHz log-recovery use case) are *example* constraints, not the library's law.

2. **The strictest plausible adopter sets the floor.** When adopters' constraints differ, the library must satisfy the *most demanding* one, because that is a superset of compatibility. A flight cubesat program running MISRA / AUTOSAR C++14 / a NASA-class institutional standard is a realistic adopter. Therefore the *core* is exceptionless, no-RTTI, no-heap-after-init **by construction** — not because RC says so, but because anything less excludes the strict end of the market. Looser adopters simply don't exercise the strictness; they lose nothing.

   > **AUTOSAR C++14 / MISRA C++:2023** (referenced by the panel; user asked whether to adopt): AUTOSAR C++14 is the automotive-industry safe-C++ standard ("Guidelines for the use of the C++14 language in critical and safety-related systems," ~340 rules). It was **superseded by / merged into MISRA C++:2023**, the current modern safe-C++ standard for safety-critical C++ (automotive, aerospace, medical, industrial). Same family as JSF / JPL-C / Power-of-10 / MISRA-C.
   >
   > **Is MISRA C++:2023 appropriate, and should the project adopt it?** It is *more* appropriate than the project's current C++ standard — RC's adopted C++ standard is **JSF AV C++ (2005)**, which predates C++11; MISRA C++:2023 is the natural modern endpoint of `CODING_STANDARDS.md`'s own "newer-standard-wins" precedence chain. **Recommendation: do NOT formally adopt it now, but build Starcom to be compatible with it.** Reasons not to adopt now mirror the project's existing MISRA-C deferral (`CODING_STANDARDS.md` "MISRA-C chain-of-custody"): (a) **paywalled** — conflicts with the project's open-source-audit principle; (b) **heavy overlap** with JSF+P10+JPL already enforced, so low marginal coverage for real adoption cost; (c) hobbyist/educational tier — full MISRA C++ is certification-grade effort. **The Starcom-specific point:** this is the cleanest instance of §0 point 2. We don't *adopt* MISRA C++:2023 (that would impose it on all consumers and the project), but the sans-I/O, exceptionless, no-RTTI, no-heap core is built so a consumer who *has* adopted it is not blocked. Compatible-with, not adopted. MISRA C++:2023 remains the right future target if a formal-certification variant is ever pursued (same forward-pointer as the existing MISRA-C LOC-5/6 deferral).

3. **The ceiling is full CCSDS compliance** (= the *library end goal* above: the Blue Books). The long-term target is genuine standards conformance (data link, C&S, and — via the right hardware — the Physical Layer). We are **not** putting this through a formal NASA/mission-assurance review any time soon, and nothing here implies we are. But **nothing done in the meantime may foreclose that ceiling.** "Don't hurt future compliance" is a standing design constraint even for work that has nothing to do with compliance per se (see §3).

4. **Honesty about conformance is a hard requirement, not a doc footnote.** The library must never claim more conformance than it delivers — not even unintentionally. Conformance is declared **per component**, **machine-checkable**, and **tested for holes** (see §2). "Best effort" is not one thing; it is a spectrum, and the system must say *where on the spectrum* each build sits.

5. **RC appears as an example integration only.** Starcom's identity, namespace (`starcom::ccsds`), README, and core vocabulary present it as a standalone project. RC-specific glue (the Active-Object wrapper, QP/C events, the SX1276/PIO adapter) lives in *adapters/examples*, never in the core, and never in the framing.

6. **Pedagogical intent is foundational.** Starcom's development is *deliberately* also a **library-craft learning exercise** for the user (Nathan). Any agent working on Starcom — Claude, Grok, or otherwise — must work **pedagogically**: explain the *why*, teach the general software-engineering / library-design concept behind a decision (not just state the decision), correct the user's mental model when it's off and confirm it when it's right, and surface trade-offs as teaching moments. This is a standing requirement, not a one-off. (Example from the 2026-06-17 session: clarifying *passive/call-driven library* vs. *active/framework library* — and that a stateful, timer-driven protocol can still be a passive, self-contained library via a `tick(now)` method — was the conceptual unlock that resolved the "does an AO get forced into the library?" worry. That kind of concept-teaching is the expected default.)

---

## 1. Agreement / Conflict / Gaps Analysis Table
**Synthesized from comparison.md (Entries 1/2 + council) + design_record. Captured for verif plan step 3.**

| Item | Agreement (both docs) | Direct Conflict / Fork | Major Gap (one doc only) | Resolution / Status | Source Refs |
|------|-----------------------|------------------------|---------------------------|---------------------|-------------|
| PHY compliance claim | COTS 915MHz (SX1276) cannot do 211.1-B-4 residual-carrier Bi-Phase-L/PM 60 deg; value is data-link/C&S only. | None on verdict. | Claude stronger on exact Blue Book waveform reqs + OCF/PLCW distinction; Grok on PIO feasibility examples. | D-1 settled: no PHY claim; 3-tier adapters (none/best-effort/full) behind seam. Honest labeling. | Claude 2.x + 6.3/6.4; Grok 2.1-2.5; comparison D-1 |
| Core architecture (sans-I/O) | Core must be passive sans-I/O; bytes/time in, events/bytes out; no I/O in core. | Claude: pure seam at adapter; Grok initially sketched IPhysical in some places (pre-fix). | Grok added concrete IPhysical surface details + policy/template preference. | D-2: sans-I/O pure core; policy/templates in core, virtual only at adapter edge (P10). AO optional consumer adapter. Detailed Claude council Round 2 verdict (design_record_claude.md) ratified + elevated sans-I/O as structural enabler; same for policy-vs-vtable (virtual at adapter edge only). | comparison 2.B-(B); design_record_claude.md Round 2 council table (Â§2.4) + Â§2.7 |
| Framing (USLP vs V-3/PLTU) | Both agree USLP forward unifier (multi-VC, carries COP-1+COP-P); PLTU carries V-3; CRC details matter. | D-4 open in both: which is primary for MVP vs arch. | Claude bit tables + history for USLP header; Grok CMake patterns. | USLP strategic spine (arch); V-3/PLTU permanent second + likely MVP first. Reconcile CRC ownership in framing module. | comparison D-4 + Entry 1.E; Claude Â§6 USLP table; design_record D-4 |
| Return link reports (PLCW vs CLCW/OCF) | CLCW for COP-1; PLCW for COP-P. | None on split. | Claude: full 7-field 16-bit PLCW layout + proof no OCF in Prox-1 (correction); explicit SPDU vs OCF. | Separate Clcw32 / Plcw16 types + paths. No generic OCF. PLCW on supervisory, Expedited. | Claude 6.3/6.4 verbatim 7-field; comparison |
| State machines (FOP/FARM) | FOP-1 6 flat states, FARM-1 3; COP-P simpler; table-driven plain C++ (no QP/HSM in core). All prior art framework-free. | None. | Claude: exact Blue Book table refs + prior-art survey (OSDLP etc); decision text. | Summary table + prior-art + "6x46 events" note in DESIGN; full transition matrices are in 232.1-B-2 external (REF only). | design_record 2.7; comparison |
| CI / no-heap / packaging | Hard no-heap-after-init gate + size report (delta) required; static lib default; tl::expected + knob. | None on gates. | Grok: explicit malloc shim as positive control + RTOS example; Claude size spike. | D-5 + D-3: shim as hard gate; size report; static+header opt-in. | comparison D-3/D-5; design_record |
| Conformance / best-effort | Per-component, machine-checkable, tested; spectrum not single label. | None. | Claude elevates to first-class subsystem (descriptors + matrix + runtime query). | Principle kept; full subsystem deferred to post-MVP polish but design for it from start. | design_record Round 2 Â§2.2 |
| Gaps (coverage) | Both note open D-4 framing primary; exact MVP cut; header-vs-static default. | (resolved) I-prefix naming (e.g. ILink/IRadio) considered archaic per direction; modern plain names for seams (Radio, Bearer, etc.) preferred unless a specific standard (e.g. k-prefixed constants) requires otherwise. | Grok: concrete fetched CMake + F' ruling + broader prior art; Claude: 7-phase plan + pedagogical + council outputs. | All absorbed; D-4 left open with rec; naming follows modern conventions. | comparison Entry 1.F + 2 coverage; design_record |

**Full source comparison entries remain historical (append-only).**

**The CCSDS-mandated state machines (verified):**

| State machine | States | Shape | Doc / table | Notes |
|---|---|---|---|---|
| **FOP-1** (COP-1 sender) | **6**, flat | S1 Active, S2 Retransmit-w/o-Wait, S3 Retransmit-w/Wait, S4 Init-w/o-BC, S5 Init-w/BC, S6 Initial | 232.1-B-2 **Table 5-1** | 6 states × **46 events**; complexity is in the *actions* (Sent/Wait queues, T1 timer, window K, V(S)/NN(R)), not state nesting. Standard itself calls the table "large and complex." |
| **FARM-1** (COP-1 receiver) | **3**, flat | Open, Wait, Lockout | 232.1-B-2 **Table 6-1** | 3 × 11 events; V(R), PW/NW window, 3 flags, FARM-B counter, CLCW emit. |
| **FOP-P** (COP-P sender) | **2**, flat | Active, Resync | 211.0-B-6 §7.2 | go-back-N (`Transmission_Window` ≤127); simpler than COP-1. |
| **FARM-P** (COP-P receiver) | **stateless / data-driven** | (no named states) | 211.0-B-6 §7.3 | "simply reacts to what it receives." |
| **Proximity-1 session / MAC / hailing** | **~30**, partial hierarchy | per-DUPLEX (Full/Half/Simplex) tables | 211.0-B-6 §6 | The one genuinely large machine; ~8 timers, token-pass turnaround. Still normatively flat per-DUPLEX tables. |
| PHY transmitter / receiver | **not FSMs** — lookup tables | — | 211.1-B-4 Tables 3-2/3-3 | Out of the data-link core. |

**Prior-art survey — every reference implementation is framework-free:** OSDLP (C, `enum`+`switch`, handlers `fop_e1()`…`fop_e46()` named to the standard's events, queues/timers via weak functions), NASA `cop1.c` (C, switch, FARM-1 only), dariol83/ccsds (Java, GoF State pattern), yamcs (Java, plain `int state`). **Zero use QP/C, Boost.SML, or any statechart engine.**

More prior art (mission and network implementations): see [PRIOR_ART.md](PRIOR_ART.md).

**Decision (recommended; pending final user sign-off at framework-planning):**
- **Build COP-1/COP-P as plain, passive, table-driven C++ state machines** — transcribe the Blue-Book state×event tables into a `switch` or a `std::array` of transitions. This is **less** work than a framework (you're copying tables, not building an HSM engine), it's what 100% of the field does, and an HSM framework's value (deep hierarchy) does not apply to 2–6 flat states.
- **The core takes NO framework/QP dependency.** It is a **passive sans-I/O library** (`Starcom::FopEngine` etc.) driven by the consumer via `submit()` / `on_clcw()` / `tick(now)`. (Time handled the sans-I/O way: the engine checks its own deadlines against the `now` the caller passes to `tick()`; it owns no clock and no thread.)
- **The AO is a consumer-side OPTIONAL adapter, never in the core.** RC wraps the passive engine in RC's own QP AO; non-QP consumers drive it from their own loop. The earlier "does QP get forced on parent code?" worry is **void** — the AO was never in the library.
- **Maximal testability** (serves the standards-fidelity + robust-determinism goal): a passive table-driven SM is golden-vector-tested by dispatching events and asserting transitions directly against Table 5-1 / 6-1 — no framework, no hardware, no threads.

**Open scope question (for framework-planning, not resolved here):** whether the Starcom data-link "core" includes the **Proximity-1 §6 session/MAC/hailing machine (~30 states)** — by far the largest single chunk — or whether the first target is COP-1/COP-P only with session/MAC as a later/optional module. Even if included, it needs no HSM framework (flat per-DUPLEX tables + explicit sub-state variables).

**Supersedes** the over-strong "AO = optional adapter only / must NOT be an AO" language in earlier drafts of §2.5 #4: the sharper truth is **the core is a passive table-driven object with no framework; AO-ness is one optional way a consumer drives it.**

**Concrete decisions for the implementation plan:**

- **D-1 — PHY honesty / compliance claim (settled → Claude doc).** Starcom ships **NO "211.1-B-4 Physical Layer."** Headline deliverable = a Proximity-1/CCSDS **data-link + Coding & Sync** stack (211.2-B-3 PLTU, 211.0-B-6 COP-P/PLCW, USLP/COP-1 per 732.1-B-3 / 232.1-B-2) over an **honestly-labeled non-compliant COTS 915 MHz bearer**. Documentation states PHY non-compliance explicitly. **Do not claim any PHY compliance; do not add the AX5043 as a "closer" path** (verified category error, since caveated by Grok). True PHY is a deferred SDR (Pluto ~$186–230) / FPGA-IP (ComBlock ~$2,500) upgrade behind a **neutrally-named `IRadio`/`IBearer` seam** (non-blocking `begin_tx()`/`poll_tx()` tri-state, exposing carrier-acquired/symbol-inlock signals).

- **D-2 — Core architecture: sans-I/O pure core (settled → Claude doc).** Core API = `receive_bytes()`/`bytes_to_send()`/`poll_event()`/`handle_timeout(now)`/`submit_sdu()`, holding/calling **no I/O object**. State in caller-owned statically-allocated structs (Grok). Grok's semantic events (`CommandAccepted`/`LinkLost`/`LogOffloadComplete`) are the `poll_event()` vocabulary the Rocket-Chip AO consumes. The `IPhysicalLayer`/radio seam lives in the **adapter layer, not the core**; any in-core seam uses **policy/templates, not a virtual ABC** (P10 Rule 9 + `-fno-rtti`). *(This is the one genuine architecture fork between the two docs — 2.B-(B).)*

- **D-3 — Library form + error backport (one spike + one knob).** **Default = static library**; header-only INTERFACE as opt-in; build `-flto -ffunction-sections -fdata-sections -Wl,--gc-sections`. **Run the Claude header-vs-static spike in Phase 0/1** (compile both on arm-none-eabi, compare flash + compile time) — the CI size report (D-5) produces this data. **Ship `tl::expected` as the default backport** with a `STARCOM_USE_STD_EXPECTED` knob and a one-flag swap to a zero-dependency `starcom::Result`. Error objects trivially copyable, ≤16–32 bytes, core handling `noexcept` (Grok).

- **D-4 — Framing foundation: USLP-v4 vs native-v3 (THE remaining genuinely-open architectural question).** Both docs flag it; neither fully resolves it. Both agree USLP (732.1-B-3) is the forward-looking unifier and PLTU carries a Version-3 Transfer Frame. The plan must decide whether the core's primary frame is **USLP** (modern, multi-VC, carries both COP-1 and COP-P) or **classic Version-3 / TC-TM**, and reconcile **PLTU CRC-32 vs USLP FECF CRC-16** integrity-check ownership. **Recommendation:** design the framing module to **support USLP as primary with a Version-3/PLTU path**, using the Claude doc's §6 USLP header table as the bit-level spec. *(CRC-32 polynomial + 211.2-B-3 date now confirmed — Entry 1.E — so no remaining re-confirm TODO.)*

  **Status (2026-08-27 council freeze):** closed. Do not code from this “open” paragraph. Living lock (note 2026-08-25): on Prox-1, PLTU wraps Version-3 XOR USLP, never mixed, never nest USLP in the V-3 data field. CRC-32 is the PLTU field. This bullet stays as freeze history.

- **D-5 — CI / packaging hardening (settled → superset both).** Phase-0 CI MUST add: (a) a **no-heap-after-init malloc/operator-new trapping shim** as a **hard pass/fail gate** (positive control per `HW_GATE_DISCIPLINE` Rule 1); (b) a **flash/RAM/stack size report** for 1–2 fixed configs, pinned arm flags, gated on **delta-vs-baseline, not absolute threshold** (also feeds D-3's spike); plus the agreed matrix (GCC/Clang/MSVC × Debug/Release, arm cross, ASan/UBSan, fuzz-smoke, GoogleTest+FuzzTest). One RTOS example build = nightly/"should." Packaging: ship **install/export + a checked-in (not-upstreamed) `vcpkg.json`/`portfile.cmake` + a custom bare-metal triplet** now; **defer registry publication, Conan, and binary-cache infra to post-1.0.** Model the **CLCW (232.0-B-4 §4.2.1) and PLCW (211.0-B-6 §3.2.4.3.2.1.1, 16-bit/7-field SPDU) as two distinct return-link types** — separate `Clcw32`/`Plcw16` types and FARM-1/FARM-P paths, **no generic OCF abstraction** — as a hard design input.

## Standing decisions (current consolidated state — read this first)

For an implementer picking this up later, the current settled position after Round 3:

- **Purpose & goalposts:** *What* = universal CCSDS telemetry/command library; *why/when* = RC's broken half-duplex telemetry (a flight blocker). **Library end goal = the Blue Books** (defined, reached incrementally). **MVP goalpost = empirical** (the link genuinely works, verified) — discovered by crossing, not predefined; no premature victory (§0, §3.3).
- **Build philosophy:** **architecturally complete + feature-incremental.** Universal foundation built right from day one (NOT deferred); features sequenced blocker-first. MVP first cut ≈ **V-3/PLTU + COP-P + minimal half-duplex turnaround**, replacing the band-aids. Half-duplex turnaround pulled forward from the deferred §6 machine; **verified independently** of the reliability layer (§3.3).
- **Scope:** universal CCSDS library; RC is the first consumer, not the owner (§0).
- **Core:** sans-I/O, **passive** (call-driven via `submit()`/`on_clcw()`/`tick(now)`), exceptionless, no-RTTI, no-heap-after-init **by construction**. No HAL/SDK includes in the core (checked by `starcom/tests/check_core_includes.py`, which the Rocket-Chip host tests and the pre-commit hook run). State machines are **plain table-driven C++, no framework/QP dependency** (§2.7). Policy/template seams in core and at the adapter edges; no virtual dispatch (stricter reading of P10-9; see PR-23 and "Virtual calls at the adapter edge" in `audits/STARCOM_AUDIT_2026-10-29.md`). AO is an *optional consumer-side adapter*, never in the core.
- **PHY:** three first-class cases (none / best-effort 1–99% spectrum / compliant) behind one profile-parameterized service-contract seam. No blanket PHY claim ever.
- **Conformance:** a tested per-component subsystem (descriptors → published matrix + runtime capability query), with over-claim failing CI. "Best effort" always resolves to a specific spectrum point. *(Library-polish tier — defer the full subsystem to post-unblock; keep the principle from the start.)*
- **Compliance-safety:** CCSDS is positive/behavioral, so internal abstractions are compliance-neutral; keep approximations out of wire-format/state-table code and in swappable adapters; label-and-lockout anything unavoidably non-compliant. Standing principle, not an audit.
- **Framing:** **USLP is the strategic unifying spine** (PHY-agnostic; carries COP-1+COP-P per VC; covers both RC use cases) — revising Round-2's "neither primary." **V-3/PLTU is a permanent second codec** (native Prox-1 interop) **and** the likely **MVP-first** codec (smallest path to flight). "USLP-primary (architecture)" + "V-3-first (MVP sequencing)" coexist (§3.1, §3.3).
- **Four axes:** USLP framing · COP-1/COP-P ARQ (per VC) · Prox-1 §6 session/MAC (optional, mostly deferred — but minimal half-duplex turnaround pulled forward) · PHY tier.
- **Form:** ship static + header-only; default decided by the Phase-0 size spike (lean header-mostly). `tl::expected` default + zero-dep-`Result` knob.
- **CI:** malloc-after-init hard gate + published per-config size report.
- **MIB:** versioned public API. **Identity:** standalone; RC is an example integration.
- **Standards baseline:** keep JSF AV C++ / P10 / JPL-C as-is; **do not adopt MISRA C++:2023** (paywalled, ~90% overlap) — stay *compatible-with* it.
- **131.0-B pin (2026-08-19):** 211.2-B-3 §1.7 [2] is 131.0-B-3. Implement Prox-1 conv / (2048,1024) LDPC against that issue. Historical: written against 131.0-B-5, which was current TM-only when pinned (B-5 vs B-4 = §10 randomizer); as of 2026-10-01 the current issue is 131.0-B-6 (April 2026, section numbers shifted; see CONFORMANCE References). Do not rewrite historical research cites of B-3 as “the book 211.2 uses.”

**Open (need resolution before/within Phase 0 / framework-planning):**
- **MVP scope precise cut** — confirm V-3/PLTU + COP-P + minimal half-duplex turnaround; decide whether turnaround rides RC's existing RadioScheduler or a fresh minimal MAC.
- **CCSDS source-version pinning (residual):** 131.0 vs 211.2 is pinned above. Still lock the exact issue of the other referenced specs (USLP 732.1, 211.0, 232.x, …) before those types lock.
- The header-vs-static *default* (D-3) — settle with the Phase-0 size/compile spike.
- Grok-council cross-check on §2.1 (PHY three-way), §2.2 (conformance subsystem), §2.3 (compliance-neutrality), §2.4/§3.1 (framing). Convergence settles them; divergence comes to the user.

*(Disposition of this Open list: 2026-08-27 note after the 2026-08-25 living-map note. Do not treat the bullets above as current without that note.)*


## Note — 2026-08-21 (Researcher + Nathan): Starcom is a stack; the core is the library

Settled in conversation. Append-only: does not rewrite §0. It names what §0 already implied.

**Vocabulary**
- **Starcom** = the comms *stack* (the project / this tree): core + first-party ports + examples + conformance.
- **Core** (`starcom::ccsds`) = the *library*: passive, sans-I/O, hardware-agnostic. Bytes and `tick(now)` in; events and bytes out.
- **Port** = a first-party adapter that lives in Starcom because it is about CCSDS-on-a-link, not about this rocket (host UDP/loopback, a reference radio written against generic SPI/GPIO, …).
- **Integration** = Rocket-Chip (or any consumer): RadioScheduler, AO/QP, board pins, mission profile.

**Ownership test.** Would a cubesat person want this file without knowing Rocket-Chip? Yes → Starcom. Does it name RC types, pins, or the scheduler? → RC.

**D-1 vs D-2 (clarified).** PHY honesty (D-1) and sans-I/O (D-2) are separate decisions. D-2 is library-craft: the core is a passive box. D-1 is no blanket 211.1-B-4 PHY claim; PHY adapters declare none / best-effort / compliant. Round 2 later linked them because a sans-I/O core makes “no PHY” the default. That is a bonus, not the original reason for D-2.

**Build order (fundamentals).** Prove it is a library (host-only core) → pure codecs → state machines → host loopback → first-party ports → RC integration last.

## Note — 2026-08-27 (Hamilton + Nathan): duplex, stack vs core, repeater, Electra

Append-only. Does not rewrite §0.

**Sans-I/O is the core, not the stack.** `starcom::ccsds` stays bytes/`tick(now)` in, events/bytes out. Ports and RC integration may own radios, dual-radio, half- or full-duplex turnaround. “No hardware in Starcom” never meant the tree cannot have adapters.

**Duplex is not a codec concern.** 211.0 DUPLEX = full / half / simplex is a **§6 MAC** variable. 211.1-B-4 is the Prox-1 UHF PHY (forward 435–450 MHz, return 390–405 MHz — two frequencies, full duplex in the book sense). PLTU/V-3/CRC do not change. Do not bake RC’s single SX1276 half-duplex into the core. Dual-radio (two half-duplex transceivers, one TX / one RX) is a port layout. RC integration may lead **if it does not foreclose** full duplex, simplex, or a second radio.

**ELRS Gemini (hardware, not a Starcom protocol):** Gemini boards have two RF chains. In Gemini mode they **TX together then RX together** (frequency diversity / dual-band), not “radio A transmits while radio B receives.” So Gemini-as-ELRS is still TDD. The *chips* could be driven as true two-frequency full duplex in a Starcom port; that would not be running ExpressLRS. Not a PHY compliance claim (D-1).

**Repeater:** owner wants RP2350 + LoRa able to repeat a PLTU (envelope check, same octets out). Early RC-facing capability, **after** codecs exist. Bent-pipe vs buffered (133.0 §2.4) chosen by RAM/CPU; may skip bent-pipe if buffered is cheap. Not Electra-as-product.

**Electra / Odyssey:** good *reference* (211.0 Annex F, Green Book 210.0-G-2 test-campaign annex, Mars papers). Not public drop-in C. Read for interop and mission profiles; implement Annex C / §7 from the books. Do not copy Odyssey’s “Retransmit Flag always 0” as the codec.

**CMake / tests:** Starcom from scratch. Do not inherit Rocket-Chip’s firmware CMake or gtest harness. Already locked; not a leftover fork.

**Graphify:** Starcom-only pass after this docs cut, immediately before first `.cpp`.

## Note — 2026-08-25 (Grok Researcher): PHY, FPGA, compliance layers

Append-only. Does not rewrite `§0`. Hardware sitting 2026-08-25; primary sources in `starcom/standards/`.

- **Cheap ISM** (LoRa and not: RFM69, CC1101, Si4463, AX5043) cannot emit 211.1 residual-carrier PM. The lock-in is the analog front end, not LoRa.
- **Compliance is layered**, not a boolean. 211.0 COP-P, 211.2 C&S, 211.1 waveform, RF (1 ppm, RHCP, residual AM <2% RMS), MAC (`CARRIER_ACQUIRED`), operational access are independent. 211.2 PICS: PLTU mandatory; coding is at least one of uncoded / conv / LDPC.
- **Pluto** buys a lab 211.1 I/Q waveform (Zynq-7010 + AD9363). It is not a JPL User Terminal and does not hail MRO/Pathfinder. Clock path: 0.5 ppm VCTCXO or GPSDO, not a $10k rad-hard OCXO. RHCP is explicit in 211.1-B-4 §3.3.4 (current HW is linear).
- **Forgix T8 (~7.4k LE):** feasible C&S is conv encode + PLTU/ASM/CRC; Viterbi is a whole-chip problem; LDPC (2048,1024) decode does not fit. Encode might. GCS (Pi Zero 2 / RP400 / laptop) can decode in software. Snickerdoodle on hand is the one (~17.6k LUT). Its 1 MSPS DAC is housekeeping, not I/Q. That fabric is not a decode step up over Forgix.
- **FPGA pedagogy:** NASA-HDBK-4008 §7.3 + NASA-HDBK-4011 (not a JPL Power-of-Ten for HDL). DO-254 / device TMR is theater on a T8. MCU heartbeat + reconfig is the cubesat-scale scrubber.
- **Distributed boards:** Space Packets on UART/CAN-FD; not SpaceWire, not TM/Prox-1 as a backplane. First extra board is a Starcom appliance, not Gemini (Gemini stays dual-Core voting).
- **Next (not this wrap):** identity README, architecture map, core API ICD, conformance table, then Phase 0 CMake. Implementation is Hamilton; this agent stays research.

## Note — 2026-08-25 (Hamilton + Nathan): living map vs this file

Append-only. Does not rewrite §0 or the research freeze above.

Decisions from this sitting live in `SAD.md` (map), `ICD.md` (handshake), `CONFORMANCE.md` (claims), and `STATUS.md` (order). This file stays the condensed research record.

**Framing (was D-4):** closed for this cut. On a Prox-1 C&S stream, PLTU wraps Version-3 XOR Version-4 (USLP), never mixed, never USLP nested in the V-3 data field. CRC-32 is a PLTU field; USLP FECF is not the Prox-1 CRC. Implementation order: CMake, codecs (PLTU / V-3 / Space Packet / PLCW / CLCW pack), COP-P procedures, then USLP, then COP-1. See SAD and STATUS.

**C++ / errors:** C++20, `tl::expected` default with a knob, `std::span`, no exceptions across the core API.

**Closed with this sitting (not leftover forks):** static `Starcom::starcom` is the product (header-only is a later size spike, not a fork). Blue Book pins are the issues already in the SAD figure caption. Time typedef and ICD signatures land when COP-P / the first codec need them. CMake (`Starcom::starcom` + host ctest) lands with the first codec `.cpp`, not as a solo sitting.

**Prox-1 §6 session/MAC:** not decided. Full module vs out waits until we implement it. No stub in the meantime. Do not treat absence from the MVP sequence as a removal.

## Note — 2026-08-27 (Hamilton + Nathan): freeze “Open” list vs living locks

Append-only. Does not rewrite the freeze body. An implementer who stops at “Open (need resolution…)” above will re-open settled things.

| Freeze Open bullet | Living status |
|--------------------|---------------|
| MVP cut: V-3/PLTU + COP-P | Closed. STATUS / IVP increments 0–2. Repeater is **not** in that cut (whiteboard). |
| MVP cut: “minimal half-duplex turnaround” vs RadioScheduler vs a MAC slice | **Still open**, and **not the same as full §6**. Freeze wanted a small turnaround pulled forward for RC’s half-duplex pain, verified independent of COP-P. Living docs parked *all* of §6 as not decided (no stub). Do not silently pick RadioScheduler or invent a mini-MAC. Home: Starcom whiteboard. |
| CCSDS issue pins | Closed. SAD figure caption + CONFORMANCE: 211.2-B-3, 211.0-B-6, 133.0-B-2, 732.1-B-3, 232.0-B-4, 232.1-B-2. 131.0-B-3 remains the issue 211.2 cites for conv/LDPC (not this MVP). |
| Header-vs-static default (D-3) | Closed as **static `Starcom::starcom`**. Header-only is a later size spike, not Phase 0. No spike required to start codecs. |
| Grok-council cross-check §2.1–§2.4 / framing | Closed by the 2026-08-21 / 08-25 notes: PHY tiers, sans-I/O, PLTU wraps V-3 XOR USLP. Full conformance *subsystem* stays post-MVP polish (principle kept). |

ICD signatures, `now` typedef, CMake targets: still “with the first `.cpp` / COP-P,” not leftover architecture forks.

## Note — 2026-08-27 (Hamilton + Nathan): PLTU repeater is MVP

Append-only. Does not rewrite §0. Does not add a Prox-1-to-long-haul gateway.

The functional RC Job (IVP-98) was a same-link regenerative repeater: check the envelope, do not decode payload, re-TX the same bytes, drop a duplicate sequence. That shape belongs in the **core** at codec time, not after COP-P, and not only as an RC integration trick.

**Lock:** a Starcom node can **repeat a PLTU**. Valid ASM + CRC-32 → emit the original octets (bit-exact). Dedup on the Version-3 frame sequence number. No Space Packet parse. No FOP-P / FARM-P on that path (the repeater is not a Prox-1 endpoint). The consumer still owns half-duplex "radio is free." This is not an orbiter that terminates Prox-1 and originates a different Earth link.

**Two grades (same sitting, Nathan):**
- **Bent-pipe (MVP).** One PLTU. Right for a board that is already doing another job, or a pole/aerostat that only needs to punch through corn / LOS.
- **Buffered (deferred).** Caller-owned queue of valid PLTUs. 133.0-B-2 §2.4 assumes the *subnetwork* provides storage and forwarding; SPP does not specify the queue. The core stays sans-I/O (span of slots in). Rocket-Chip, when it fleshes the pure relay mission profile, may back that queue with PSRAM instead of IMU/fusion RAM. Not Bundle Protocol / DTN unless a later sitting opens 734.2. Do not pick a depth now.

Living map: `CONFORMANCE.md` rows, `SAD.md` repeater box, `ICD.md` repeater path, `docs/IVP.md` increment 0+1 step 3 + Not-yet buffered row, `STATUS.md` MVP cut.

## Note — 2026-08-27 (Hamilton + Nathan): repeater lock walked back

Append-only. Does not rewrite the note above.

Owner intent for that sitting was **awareness** (something like a same-link regenerative repeater is in mind for base functionality), not an MVP lock. It was written into living docs because there was no Starcom whiteboard. Home is now `starcom/AGENT_WHITEBOARD.md`. SAD / ICD / CONFORMANCE / IVP / STATUS no longer treat it as in-scope increment 0+1.

## Note — 2026-08-27 (Hamilton + Nathan): codec field maps

Append-only. Does not rewrite §0.

Increment 0+1 bit tables (PLTU / V-3 / Space Packet / PLCW / CLCW) live in `SAD.md` as **working copies** of 211.2-B-3, 211.0-B-6, 133.0-B-2, and public 232.0-B-4. Open the book first. The book wins.

**CRC-32 vs CRC-16 is not a guess about the PLTU.** 211.2 Annex C specifies CRC-32 for the PLTU. D-4 (now closed) was which field is the Prox-1 *link* CRC when USLP (optional FECF CRC-16) sits inside a PLTU (CRC-32). Answer: PLTU CRC-32. Annex C itself notes the init differs from the 16-bit CRC in other CCSDS books (those start at all-ones). Ethernet/ISO-HDLC CRC-32 is a third, unrelated algorithm — a software trap, not a standards fork.

Open CCSDS code (Yamcs `CcsdsPacket`, NASA cFS / `CFS_IO_LIB` `cop1.c`) implements Space Packet + TM/TC/COP-1, not 211.2 Annex C. The Blue Book fully specifies the encoder; there is just little open PLTU source to copy.


## 3. Unique Data by Source (verbatim excerpts â€” no paraphrase)

**Claude-only / stronger (ccsds_domain_claude + library_craft_claude + design_record):**
**Correction to any stale recollection:** the current USLP issue is **732.1-B-3 (June 2024)** — it supersedes 732.1-B-2 (Oct 2021) and B-1 (Oct 2018). Do **not** cite B-2 as latest.

USLP non-truncated Transfer Frame Primary Header (§4.1.2), bit 0 = MSB = first transmitted:

| Field | Bits | Notes |
|---|---|---|
| TFVN | 4 | Transfer Frame Version Number (= 0b1100 / Version-4) |
| SCID | 16 | Spacecraft ID |
| Source-or-Destination ID | 1 | 0 = SCID is source; 1 = SCID is destination |
| VCID | 6 | Virtual Channel ID (0–62; 63 reserved) |
| MAP ID | 4 | up to 16 MAP Channels per VC |
| End-of-Frame-Primary-Header Flag | 1 | 1 = truncated header (first 6 fields only) |
| Frame Length | 16 | value C = total octets − 1 (max 65536 octets) |
| Bypass/Sequence Control Flag | 1 | 0 = Sequence-Controlled (FARM checks); 1 = Expedited (bypass) |
| Protocol Control Command Flag | 1 | — |
| Reserve Spares | 2 | — |
| OCF Flag | 1 | signals presence of the 4-octet OCF |
| VCF Count Length | 3 | — |
| VC Frame Count | 0–56 (variable) | — |

Frame components (§4.1.1): Primary Header (4–14 octets) + optional Insert Zone + mandatory Transfer Frame Data Field + optional OCF (4 octets) + optional FECF (2 octets, CRC-16). Multiplexing hierarchy: Physical Channel ⊃ Master Channel (MCID = TFVN+SCID) ⊃ Virtual Channel (GVCID = MCID+VCID) ⊃ MAP Channel (GMAP ID = GVCID+MAP ID).

The **PLCW is a 16-bit fixed-length SPDU** comprising **seven contiguous fields** (§3.2.4.3.2.1.1, Fig 3-5) — structurally completely different from the 32-bit CLCW. Fields: Report Value 8 bits (bits 8–15) = V(R); Expedited Frame Counter 3 bits (bits 5–7, mod-8); Reserved Spare 1 bit (bit 4, set to `0`); PCID 1 bit (bit 3, selects one of two redundant receivers); Retransmit Flag 1 bit (bit 2); SPDU Type Identifier 1 bit (bit 1, `0`); SPDU Format ID 1 bit (bit 0, `1`). **Key differences vs. CLCW:** PLCW is 16 bits not 32; has **no** No-RF/No-Bit-Lock/Lockout/Wait flags and **no** COP-in-Effect/Version/Status/VCID fields; uses PCID + a 3-bit mod-8 Expedited Frame Counter instead of the CLCW's 2-bit FARM-B counter. Both carry an 8-bit Report Value = V(R) and a Retransmit flag. PLCW is transmitted only with Expedited QoS, on the supervisory channel (not in a Transfer-Frame OCF — see §6.4).

> **Verification correction (re-verify 2026-05-31):** the original draft listed six PLCW fields; the standard enumerates **seven** — the 1-bit Reserved Spare (bit 4) was added above. Verified against CCSDS 211.0-B-6 §3.2.4.3.2.1.1.

Proximity-1 session model (§6): session establishment → data services (with optional resynchronization / reconnect subphases) → session termination. **Hailing** establishes a link over the forward/return hailing-channel pair (not used in simplex). **Resynchronization** forces the responder to readjust Sequence-Controlled frame numbers via the `Set V(R)` directive (carried by a Type-1 SPDU); **reconnect** rehails mid-session without resetting FOP-P/FARM-P counters.

### 6.4 OCF (Operational Control Field) — and why Proximity-1 has none

In the **TM, AOS, and USLP** Space Data Link Protocols, the OCF is a **4-octet (32-bit) optional Transfer-Frame trailer field**, signaled by the **OCF Flag** in the frame primary header (TM 132.0-B-3 §4.1.5, §4.1.2.4; USLP 732.1-B-3 §4.1.1, USLP_MC_OCF Service). When it carries a **Type-1 Report** it holds the 32-bit **CLCW** for COP-1 status reporting on the return link (it may alternatively carry a Type-2 Report, e.g., an SDLS Frame Security Report). Its 32-bit width matches the CLCW because both are exactly 32 bits.

> **Verification correction (re-verify 2026-05-31) — important:** the original draft said the OCF carries "the CLCW (or, for Proximity-1, the PLCW)." **That is wrong.** **Proximity-1 (CCSDS 211.0-B) defines no Operational Control Field at all.** The PLCW is **not** carried in an OCF and is **not** 32 bits — it is the 16-bit fixed-length SPDU of §6.3, sent on the **supervisory channel** with Expedited QoS, not appended to a Transfer-Frame trailer and not signaled by any OCF Flag. So the OCF↔CLCW width identity holds **only** for the TM/AOS/USLP CLCW; it does **not** extend to the Proximity-1 PLCW. For Starcom this means COP-1 return-link reporting (CLCW-in-OCF) and COP-P return-link reporting (PLCW-as-SPDU) are **two distinct mechanisms**, not one parameterized field — a real design implication, not a cosmetic note.

### 7.2 915 MHz legality and band status

- **915 MHz ISM is not a CCSDS-authorized Proximity-1 band.** Prox-1 PHY frequencies are UHF 390–450 MHz (211.1-B-4, Mars) or the new S-band (~2 GHz). A Starcom 915 MHz LoRa link is a COTS bearer chosen for cost/availability — it can carry CCSDS data-link/COP framing, but it is **not** operating a CCSDS-compliant Physical Layer.
- **FCC Part 15.247 (47 CFR 15.247)** governs unlicensed 902–928 MHz use. The *digital-modulation* path (§15.247(a)(2)) requires ≥ 500 kHz of 6 dB bandwidth and is capped at **1 W (30 dBm) conducted** (§15.247(b)(3)); the FHSS path (§15.247(a)(1)/(g)) caps at 1 W (≥ 50 hop channels) or 0.25 W (25–49) and has *no* 500 kHz minimum. Antenna/EIRP: at ≤ 6 dBi no reduction is required and above 6 dBi the conducted power must be reduced dB-for-dB (§15.247(b)(4); no point-to-point relaxation in 902–928 MHz — that relaxation applies only to the 2.4 GHz and 5.8 GHz bands), so EIRP is effectively pinned at ~36 dBm. **Practical caveat (corrected re-verify 2026-05-31):** many cheap LoRa configs use 125/250 kHz bandwidth (< 500 kHz). This does **not** automatically relegate them to §15.249 — narrowband LoRa is routinely certified under §15.247's **FHSS** provisions (no bandwidth floor). §15.249 (a far lower ~50 mV/m field-strength limit, ≈ −1.2 dBm EIRP) is only *one* alternative route for non-hopping narrowband devices. Operators must verify their actual 6 dB bandwidth **and** which §15.247 sub-path their radio is certified under.
- **FCC Part 97 (amateur)** allows far higher power (e.g., 33 cm 902–928 MHz and 23 cm 1240–1300 MHz up to 1500 W PEP; 70 cm 420–450 MHz overlaps the Mars Prox UHF forward band) **but 97.113(a)(4) prohibits "messages encoded for the purpose of obscuring their meaning."** Documented public codes (CCSDS framing, FEC, CRC, randomization, Manchester) are fine; **payload content must not be encrypted.** If you encrypt on 902–928 MHz you must operate as a Part 15 user, not Part 97. The 33 cm band is secondary/shared with ISM and federal radiolocation.

### 7.3 COTS pricing anchors (HPR/cubesat audience)

RP2350 silicon ~$0.80 (reel) / ~$1.10 (single); Raspberry Pi Pico 2 board ~$5; Adafruit RFM95W (SX1276) 915 MHz breakout (PID 3072) ~$20; bare RFM95W modules ~$8–15. Attractive for HPR/research budgets — but, per §3, they deliver a LoRa/(G)FSK COTS link, not a 211.1-B-4 PHY.

---

## 8. Integration Note (Light) — Framework-Agnostic Starcom as an Active Object

This section is informed by a local scout review of an existing radio Active Object (the Rocket-Chip `AO_Radio`). It is **explicitly not** a design base — the Rocket-Chip telemetry/CCSDS/RF-manager specifics are out of scope, and Starcom must be framework-agnostic. The patterns below are generic run-to-completion / AO concepts, useful as integration *seams*, kept deliberately high-level.

**Grok-only / stronger (ccsds_domain_grok + library_craft_grok):**
Real-world evidence from the Raspberry Pi ecosystem and community (all portable to RP2350):

- Official `pico-examples/pio/manchester_encoding` and `differential_manchester` — complete bidirectional examples with precise timing state machines (one SM for TX encoding with side-set, one for RX edge detection and decode). This is production-quality starting material.
- Real RF deployments:
  - 433 MHz OOK Manchester decoders (PIO handles edge detection + Manchester decode + streams bits; CPU does sliding-window header/sync detection).
  - ADS-B (1090 MHz) receiver using **two PIO state machines**: one dedicated to preamble/sync pattern correlation on the pulse train from an RF frontend, second for Manchester decoding of the message. This is an extremely close analog to what we need for ASM detection + PLTU framing.
- High-speed bit-banged protocols (e.g., 100BASE-TX Ethernet on PIO) demonstrate that RP2350 PIO can handle complex encoding, preamble/SFD detection, and multi-level signaling at impressive rates with DMA offload.

**Conclusion for Starcom (with current 915 MHz hardware) — see corrected analysis in §2.5 below:**

Early assessment suggested that a useful "software-defined" approximation of Physical Layer *services* (symbol stream + basic lock indications via FSK Continuous Mode + PIO for timing/encoding) could support high-value COP-1/COP-P operation. 

**Important correction (see full analysis in the later §2.5 Corrected Analysis section):** This remains a best-effort adaptation only. It cannot produce a conformant CCSDS 211.1-B-4 waveform (residual-carrier Bi-Phase-L/PM at 60° ±5%, required spectral purity, phase noise, residual AM, stability). The early optimistic language in this subsection is superseded by the detailed corrected assessment later in the document. 

**Honest documentation recommendation (unchanged):** Clearly label any implementation as a non-conformant "best-effort COTS approximation" behind a narrow IPhysicalLayer boundary so future hardware upgrades can provide a true native PHY without changing the Data Link layer.

### 2.4 Recommended Next Concrete Steps for This Section

### 2.7 Practical In-Field Impact of Using a Best-Effort Physical Layer Approximation (for <50 km Use Cases)

**Written by:** Grok 4.3 (Build CLI) — 2026-05-30

**Question being answered:** If we cannot implement the full CCSDS 211.1-B-4 Physical Layer with current hardware (SX1276 + RP2350 PIO), what does that actually cost us in real operations at rocket-typical ranges (<50 km)?

#### What the Full CCSDS Physical Layer Actually Buys You

The specific waveform and requirements in 211.1-B-4 (residual carrier Bi-Phase-L at ~60° modulation index, tight phase noise, low residual AM, precise stability, etc.) are optimized for:

- Operating reliably at **very low SNR** (weak signals, long slant ranges, low power assets).
- Fast and robust **carrier and symbol acquisition** after long periods of silence or when the link geometry changes rapidly.
- Predictable behavior that the MAC and Data Link layers (hailing, session management, COP-P) can depend on.
- Support for coherent modes and ranging when needed.

This design comes from Mars relay experience, where an orbiter may only have a short pass over a lander/rover with limited power and unknown orientation after landing.

#### Realistic Assessment for Your Use Case (<50 km, 915 MHz, High-Power Rocketry)

At distances under 50 km on 915 MHz with reasonable transmit power (even 1–5 W) and decent antennas, you are usually operating with **significantly higher link margins** than a typical Mars proximity link.

**Areas where the difference is likely small:**
- Normal flight telemetry downlink while the link is solid.
- Command uplink during pre-launch, boost, or coast phases when the vehicle is still relatively close and oriented reasonably.
- Bulk data offload when the rocket is on the ground with good antenna visibility and you can wait for the link to stabilize.

**Areas where you will feel the limitation (even under 50 km):**

1. **Post-landing / recovery scenarios (the most relevant for Starcom goals)**
   - After landing the vehicle may be on its side, partially buried, or have a compromised antenna.
   - There can be long periods of silence.
   - You want the ground station to be able to reliably "wake up" the vehicle and pull the flight log with minimal operator intervention.
   - This is exactly the kind of intermittent, blackout-recovery use case Proximity-1 was designed for. A best-effort FSK approximation will generally have:
     - Longer or less reliable acquisition time after silence.
     - Higher chance of failing to acquire in marginal orientations/power levels where a proper compliant PHY would succeed.
     - Less efficient use of the available link margin.

2. **Edge-of-coverage or degraded conditions during descent**
   - Tumbling, changing aspect angle, or increasing range can push the link into lower SNR territory.
   - The full Physical Layer (especially the specific modulation + acquisition design) gives you more margin and more predictable behavior here.

3. **Future expansion**
   - If you ever want ranging, more sophisticated timing services, or move to S-band / true proximity operations, the gap becomes larger.

#### Rule of Thumb for Your Current Hardware + Best-Effort Approach

- **Strong links** (good antenna visibility, <10–15 km, decent power): The practical difference is small. Your current SX1276 + PIO approximation should work well for most telemetry and command needs.
- **Stressed links** (post-landing recovery, longer range, poor orientation, low power): You will notice reduced robustness compared to a true CCSDS Physical Layer implementation. Acquisition after long blackouts and performance at the edge of the link will be the main pain points.
- The **Data Link Layer + MAC** (COP-1/COP-P state machines, CLCW/PLCW, hailing logic, session management) still provide enormous value even with a non-compliant PHY. Many of the reliability benefits people associate with Proximity-1 come from those upper layers, not just the waveform.

**Bottom line recommendation:**
For your stated use cases and distance, a well-designed best-effort Physical Layer adapter (FSK continuous mode + PIO for symbol handling) is a very reasonable engineering choice today. It will not be as good as a full 211.1-B-4 implementation in the hardest recovery scenarios, but the gap is manageable and the alternative (buying or building real compliant hardware) is expensive.

Document the limitations clearly in Starcom so future users (or future hardware upgrades) know exactly where the approximation starts to cost them performance.

**Cross-verified (comparison):** All factual corrections recorded; no data dropped. D-1..D-5 + Grok council section preserved.

---

## 4. Migration / Usage Notes

- Research + comparison + design_record files = historical (append only; do not edit).
- This DESIGN.md is now the condensation target and prep for dev plan (per goal: "in preparation for the dev plan for the library itself (not building that yet)").
- Next (per STATUS): Phase 0 CMake skeleton, precise MVP scoping. 131.0-B pin is in §2 (2026-08-19).

**Verification of no loss (to be run):** Grep for 10+ unique tokens from each source (e.g. "16-bit fixed-length SPDU", "ADS-B (1090 MHz)", "FOP-1.*6.*states", "architecturally complete + feature-incremental", "D-5", "tl::expected", "no-heap-after-init hard gate", "LunaNet", "Part 97", "Table 5-1").

All modifications only on this branch; main untouched for starcom/.

---

*Condensation complete per plan. Sources: starcom/docs/* (moved 2026-06-18 from docs/research/). Only starcom/ files were modified for this condensation work. Pre-existing unrelated files (e.g. L2P5 audit docs, agent-tools/, mcps/) visible in broad git status are outside this scope and were not created or modified by the condensation commits.*

## Note — 2026-08-29 (Grok Researcher + Nathan): PICS levels, throughput, FSK path

Append-only. Does not rewrite §0 or the 2026-08-25 PHY note.

**Starcom “universal” is matching PICS, not every radio.** Cross-support is among implementations that tick the same book/option. Three levels: **0** (not implemented / out of scope), **Best effort** (non-conformant approximation — still not a PICS tick), **Full** (PICS-claimable for that book/option). Code `PhyTier` maps `none` / `best_effort` / `compliant` onto those. `PhyTier::compliant` would be the Full tier; it is not offered.

**Best-effort rule of thumb** (not a hard red line): only when it advances performance or features, especially if the work later transfers to Full. Do not add it just to have it. A lot of current radio Best-effort is Rocket-Chip-specific even when sequestered; RC pins and AO stay out of `starcom::ccsds`.

**LoRa airtime is the ceiling.** SF7/125 kHz is ~5 kbps with 50–100 ms packets. Wrapping 211.2 inside LoRa packets does not buy dB (packet erasures). FPGA SPI master adds no dB on LoRa. Bit-bang / LoRa / FSK ≠ 211.1 residual-carrier Bi-Phase-L PM (D-1).

**Throughput bearers vs LoRa (not a closer PHY):** RFD900x SiK UART (64–224 kbps, 1 W FHSS, `MAVLINK=0`); RFM69 / CC1200 / AX5043 as *bearers*. AX5043 is still not 211.1. Crossfire/ELRS are RC tunnels, not bulk TM. SX1262 is still LoRa. Pluto/AntSDR = ground/bench 211.1 I/Q + PA, too big for the rocket.

**Future path with current RC HW:** RFM95 FSK continuous bitstream (same chip as LoRa; don’t buy another LoRa). T8 may clock bits. 211.2 encode on RP/T8; decode on Pi. Transferable toward Pluto Full later. **Do not put T8 on the base RC board for comms.**

**§6 MAC:** the 2026-08-25 “not decided” sentence is superseded. Owner locked increment 13 as a full 211.0 §6 module (2026-08-27); it is landed.

## Note — 2026-10-01 (Grok 4.7 + Nathan): other PHY books, SatNOGS, range hardline

Append-only. Does not rewrite D-1 or the 2026-08-29 FSK note. FSK on the SX1276, both ends in FSK for a session, remains the next bearer sitting.

**Proximity-1 stays the 211 books.** The pad link is two nearby peers. 211.1-B-4 is still the physical-layer requirement for that stack: residual-carrier Bi-phase-L at 60° ± 5%. Distance alone does not move a radio into another book.

**CCSDS 401.0-B** is *Radio Frequency and Modulation Systems — Part 1: Earth Stations and Spacecraft*. The issue opened for the index is 32, October 2021 (`https://ccsds.org/Pubs/401x0b32.pdf`). It is not on the local shelf; the URL is in `starcom/standards/README.md`. Category A is a spacecraft within about 2 million km of Earth talking to an Earth station. Category B is deep space. Low-rate links may keep a residual carrier (PCM/PM/Bi-phase-L; the operating figures use about 1.0–1.4 radians, so 60° sits in that range). Where a residual carrier would exceed power-flux-density limits, or the rate is high, 401 recommends suppressed-carrier BPSK, QPSK, or GMSK. It has no proximity hail, carrier-only interval, or turnaround. 131.0-B-5 is already shelved as coding that 211.2 cites, not as this radio book. 231.0, the telecommand coding book that pairs with 401, is also absent and was not walked.

**SatNOGS-COMMS** (Libre Space, `gitlab.com/librespacefoundation/satnogs-comms`) is the open worked example of an AT86RF215 whose built-in IEEE 802.15.4 modem is bypassed so LVDS I/Q samples go to a Zynq-7020, with an STM32H7 beside the FPGA. The published image is FSK/MSK (the product page writes GMSK/GFSK), BPSK, and QPSK, with 802.15.4 or CCSDS telemetry/telecommand framing, line code off / NRZ-M / split-phase, and coding off, Reed-Solomon (223, 255), rate-1/2 convolutional, or both. The thesis FPGA names 401.0-B-32, 131, 231, and 232. Split-phase on that table is a baseband line code. Their BPSK is a suppressed carrier. That load does not emit Proximity-1. The same I/Q pins could hold a different load that does: a residual-carrier phase modulator, a carrier loop, then a symbol loop. The chip tunes 389.5–510 MHz, which covers both proximity UHF allocations. As of 2026-09-30 there was no public cart; ESA’s GSTP closeout says engineering-model and flight-model units were sold under contract. The SATA plugs on the Microchip ATREB215-XPRO eval board are a convenient two-pair connector for that LVDS data pair and clock pair. They do not speak SATA.

**Snickerdoodle.** Black is the Zynq-7020 (~53,200 LUT-6). The module on the desk is snickerdoodle one: Zynq-7010, 17,600 LUT-6, housekeeping DACs, no I/Q radio. It does not stand in for SatNOGS-COMMS.

**D-1’s Pluto and ComBlock lines are examples.** An I/Q radio plus a modem (samples from a host, or HDL in an FPGA) is the shape of a 211.1 waveform. COM-1852SOFT is a VHDL license, not a radio, and the license excludes aviation. The hobby SDRs do not implement CCSDS themselves.

**Ascent telemetry is RCC 106, not 401 and not 211.** Document 106-22 Chapter 2 standardizes PCM/FM, SOQPSK-TG, and ARTM CPM, all constant-envelope. Launch vehicles and sounding rockets use 2200–2290 MHz, one-way, to a range antenna. NASA/TP–20230006855 (810-HB-SRP, May 2023) is the sounding-rocket handbook. The umbilical circuit list from that handbook, and the RCC 319-25 flight-termination uplink (a separate receiver; telemetry only reports its health; loss of that uplink is a termination condition once fail-safe is enabled), live in `docs/hardware/HARDWARE.md` under Regulatory Notes. Command tones and ordnance stay in 319.

## Note — 2026-10-03 (Grok 4.7 + Nathan): which Proximity-1, from which year

Append-only. Does not rewrite D-1, the 2026-08-29 FSK note, or the 2026-10-01 note. The 2026-10-01 sentence stands: for the Proximity-1 stack, 211.1-B-4 is still residual-carrier bi-phase-L at 60° ± 5%. This note says which later documents changed which piece, and which of those pieces apply to the Earth 915 MHz radio. URLs: `starcom/standards/README.md`. Public SLS list checked 2026-10-03 still shows Blue Books 211.0-B-6, 211.1-B-4, and 211.2-B-3.

**Read a conflict by its date.** Three lines run side by side. The CCSDS Blue Books are the cross-support text. Agency lunar specs (Pathfinder, LunaNet, the 2026 pinks) are a later profile for a different band, and some of them fly before a Blue Book exists. College and Libre Space radios are a third line: CCSDS frames, or a mission named Prox-1, on ordinary FSK or GMSK. A sentence from one line does not update the other two.

**Blue Book line.** October 2002, 211.0-B-1, is the original combined book. It already describes the PLTU for short time delays, moderate signals, and short independent sessions. That sentence is about making a proximity contact efficient. It is still in 211.0-B-6. A pass that stays up uses the same books and leaves hail and teardown idle after the link is up. April 2003 splits the physical layer into 211.1-B-1: UHF 390–450 MHz, carrier-only until acquisition, then the data. On 6 February 2004 Spirit and Mars Express flew that protocol. May 2004, 211.1-B-2, still assigns only the UHF channels (Channel 0 is 437.1 / 401.585625 MHz, Channel 1 is 435.6 / 404.4 MHz) and leaves S-band and X-band “intentionally unspecified until a user need is identified.” August 2007, green book 210.0-G-1, adds Ka to that reserved list and says only UHF assignments exist. The same green book records the flight fact that still matters: Mars Odyssey and Mars Express use Channel 0 as both hail and working channel, because those radios were fixed, while the Recommended Standard reserves Channel 1 for interoperability hailing. That is an implementation beside the book, and both are still true. The 2007 green book’s informational summary also lists FSK beside the 60° PSK. The normative physical-layer books specify residual-carrier bi-phase. December 2013, 211.1-B-4, freezes cross-support at that one UHF waveform: bi-phase-L, 60° ± 5%, RHCP, Mars only. §1.2 says the physical layer currently defines UHF for Mars. §3.3.1 says the book is for a proximity link far from Earth, that the frequencies near 430 MHz cannot be used near Earth, and that near-Earth use means adding other frequencies and then following the ITU Radio Regulations. The sentence does not say “harmful interference,” and it gives no power floor. Cabled, terminated, or screened equipment testing is the case it leaves open. 211.1-B-4 was reconfirmed through June 2024. October 2019, 211.2-B-3, is the coding book Starcom implements. Its repeating pattern `352EF853` is idle, acquisition, and tail so the bit clock stays locked. It is not a ranging code. July 2020, 211.0-B-6 (editorial change September 2024), is the data-link book, and COP-P still lives there. Green book 210.0-G-2 (December 2013, editorial change January 2023) is the rationale for the 2013 set. A text search of the public 210.0-G-2 PDF found no GMSK.

**Lunar line, not yet a Blue Book.** The band reservation from 2004 is real. Filling it changed more than the carrier. Lunar Pathfinder Service Guide V004 (August 2022) already offers residual-carrier PCM/PM at about 60° or GMSK with BT = 0.25, on an S-band window narrower than the later pink, and it says RHCP. A later Pathfinder issue may have moved those figures. SFCG Recommendation 42-1 (June 2024) is the lunar channel plan the pink cites. CCSDS 883.0-B-2 (May 2024) lists lunar proximity frequency ranges and does not define the waveform. LunaNet Interoperability Specification v5 (29 January 2025) is a NASA agency spec, not a CCSDS book. It keeps residual-carrier profiles and adds GMSK with a pseudonoise ranging code so a range measurement survives after the carrier is suppressed. April 2026 pink 211.1-P-4.2 puts lunar S-band in Section 5, not in an annex: hail stays filtered bi-phase at π/3 radians, and GMSK at BT = 0.25 is the high-rate mode because a megasymbol bi-phase signal does not fit a channel about 1 MHz wide. The tone is a spectral line. Dropping it on that high-rate mode returns power to the data. Hail still spends the power. Uses outside the lunar environment are marked “not yet addressed.” The coding pink 211.2-P-3.2 and the data-link pink 211.0-P-6.2 are the same draft window. The data-link pink moves COP-P toward Red Book 235.1-R-1 (May 2026), whose Annex E is the Type 5 directive layout. The physical-layer pink’s “Annex E” pointer does not resolve there. The coding pink’s own document-control page calls 211.2-B-4 (July 2025) the current issue. The public SLS list still shows 211.2-B-3. Agency review for the April 2026 drafts ran 27 June–25 September 2026. Closing the review is not publication. No 211.1-B-5, no RID disposition, and no replacement Blue Book were on that list on 2026-10-03. Coherent turnaround 240/221 is still an open item on the Coding & Synchronization agenda at Matera, 21 October 2026. Polarization is also still open across documents that overlap in time: 211.1-B-4 and Pathfinder V004 say RHCP; LunaNet v5 and the pink’s Channel 0 hail say LHCP, and the pink’s Channel 9 hail says RHCP. Blue Ghost Mission 2 and Elytra Dark are the flight program described for this draft profile. That description is one mission. It does not ratify the pink, and it does not label every later Elytra.

**Cubesat line.** These radios did not implement either of the lines above. Georgia Tech Prox-1 (STP-2, 25 June 2019) is a proximity-operations satellite. The name means the mission. The radios were FM/FSK with AX.25. OreSat’s published ground station is a LimeSDR on amateur-satellite bands with GFSK. Curium-1 (Ariane 6, 9 July 2024) flew GMSK/MSK at 50 kbaud with CCSDS framing on an IARU channel at 436.240 MHz. That last pattern, frames on a COTS constant-envelope radio, is the one that resembles this project’s bearer. None of the three radiated residual-carrier Proximity-1.

**What applies here.** Starcom keeps claiming the ratified books on the public list: 211.0-B-6 for COP-P, 211.2-B-3 for the PLTU, and no 211.1 conformance. The pad emission stays in 902–928 MHz, with IREC 2026 Rev D (14 April 2026) as the student plan for 902.0–909.0 MHz, or on a licensed narrow channel in 420.6–438.0 MHz. Mars hail pairs and lunar 2025–2110 / 2200–2290 MHz are not pad frequencies. §3.3.1’s near-Earth escape is “change the frequency, then follow that band.” It does not import the 2013 waveform or the 2026 GMSK profile. The 60° tone is the radiometric feature from the 2003–2013 books: two-way coherent Doppler gives radial velocity, and integrating it from a known rail gives a change in slant range. One line of sight is not a position. A free-running SX1276 does not make the measurement. Building that coherent return is a separate radio from the FSK sitting. If a real range is ever added, a second station that knows its own position, plus barometric height, plus the rail azimuth, is what shrinks a landing patch. The stations take turns on one half-duplex radio. Two RSSI readings do not cross.

**SX1276 modulation stays unchosen.** Semtech Rev. 7 (May 2020) lists GMSK on the FSK modem. `RegPaRamp` offers Gaussian BT = 1.0, 0.5, and 0.3. The prose in §4.2.2.3 names 0.5 and 1. Index 0.5 means the deviation is one quarter of the bit rate, and §4.2.3.1 puts the demodulator’s efficient window from that index up to 10. Strict GMSK sits on the edge. The lunar BT = 0.25 is not a register value. Continuous mode with the filter on clocks bits from DCLK. The modem tops out at 300 kbps. There is no residual tone, no coherent turnaround, and no ranging correlator. `rfm95w.cpp` still selects LoRa. 211.1-B-4, the 2026 pink, and IREC Rev D do not pick GMSK over a wider FSK index for this chip. The FSK sitting measures them at the same occupied bandwidth before either one is locked in. Whether a pseudorandom sequence does anything useful on that modem waits for the same sitting.

## Note — 2026-10-04 (Grok 4.7): one unadopted hardware option

This is a research opinion. It is not a selected radio. The question was what a later dedicated article could be. The answer was not adopted.

The FSK pivot stays on the SX1276. IRIG 106 Chapter 2 PCM/FM, a peak deviation of 0.35 times the bit rate (index 0.7), is one point to measure on that chip beside index 0.5. The chip’s Gaussian filter is not the IRIG linear-phase premodulation filter at 0.7 times the bit rate. SOQPSK-TG and ARTM CPM are the other two Chapter 2 waveforms, and an FSK modem cannot form them. The 60° radiometric paragraph in the 2026-10-03 note is the physics of that tone. A GPS-less fix, and a second ground receiver, do not select the flight radio.

One later option, if a sitting needs a more dedicated FSK modem than the SX1276, is a Microchip AT86RF215 used as an MR-FSK transceiver. Filtered 2-FSK, indexes including 0.5 and 0.75, Gaussian BT of 0.5, 1.0, 1.5, or 2.0, symbol rates 50–400 ksymbol/s. It tunes 915 MHz and a licensed 70 cm channel. SPI control, frames stay on the RP2350. Receive is about 28 mA and transmit about 62 mA at +14 dBm. Some 900 MHz FSK settings need a power backoff to meet the eye diagram. In this option the LVDS I/Q pins stay unused unless a waveform will not fit that FSK core. An S-band IRIG transmitter is a separate one-way radio, and only after a range assigns 2200–2290 MHz.

## Note — 2026-11-29 (Nathan, Duke): re-check the CCSDS profile when the radio changes

Append-only. It does not change the 2026-10-04 option or any earlier note.

When Starcom moves to a dedicated SDR or full PHY, check again which CCSDS profile fits a mostly terrestrial and LEO link. Prox-1 211.x, USLP 732.1, and the 211.1-P-4.2 draft waveforms are written for Mars relay and S-band, so choose by use case and not by book (Duke, 2026-11-29). Nathan asked for this re-check at the radio change, so the choice is made for the new radio and not carried over from the SX1276.

Facts to carry into that check:

- Prox-1 at UHF keeps PCM/PM/Bi-Phase-L for the hail. Source: draft 211.1-P-4.2 §4.1.2.2 (Duke, 2026-11-29).
- The draft's GMSK (§5.1.6.3, BT 0.25 plus a precoder) is an S-band suppressed-carrier option. It is not a UHF waveform in that draft. An RFM95 FSK or GMSK link therefore stays our own declared UHF waveform, not a 211.1 one (Duke, 2026-11-29).
- Prox-1 assumes a continuous symbol stream, with the Idle pattern `352EF853` sent between PLTUs (211.2-B-3 §3.2, §3.3.2.2). The SX1276 FSK modem in continuous mode can send that stream. FSK packet mode and LoRa only approximate it: each PLTU goes out as its own packet (Duke, 2026-11-29).

### Duke (2026-11-29): framing, GMSK, and a full-PHY ground end

Append-only. It does not change the 2026-10-04 option, the note above, or any earlier note.

1. **One framing layer.** A modulation never adds framing. Prox-1 framing is always the 211.2-B-3 PLTU: the FAF320 sync marker (§3.2.3.2), then the frame, then a CRC-32 (§3.2.5.1), with Idle data 352EF853 between PLTUs (§3.3). Continuous FSK sends this as written. In packet mode, turn off the chip's CRC, length byte and address filter, and set its sync word to FAF320.
2. **GMSK is our own waveform at UHF.** The only CCSDS GMSK is in the 211.1-P-4.2 draft. It's specified for S-band and needs the precoder in Figure 5-2, and at UHF the draft keeps PCM/PM/Bi-Phase-L for the hail (§4.1.2.2). The Green Book 413.0-G-3 covers precoded GMSK as background reading.
3. **Minimum for a full-PHY ground end (211.1-B-4).** Compliance is judged per radio. The smallest two-way category is E2n with the full PCM/PM waveform; E2d still needs a PSK transmitter. Forward link 435-450 MHz, return link 390-405 MHz (§3.3.2.2), RHCP at both ends (§3.3.4). The RFM95 fits none of these categories.

211.2-B-3 (October 2019) is the current issue (Duke, checked ccsds.org 2026-11-29). 211.2-B-4 is only planned: Pink Book 211.2-P-3.2 carries a forthcoming-history row, and 211.0-P-6.2 cites B-4 as forthcoming. Its main change is new LDPC options; the PLTU, FAF320, CRC-32 and Idle clauses cited above are unchanged.

## Note — 2026-10-05 (Grok 4.7 + Nathan): lunar exciter shelf

Append-only. A research summary of one sitting. It is not a selected radio. It does not rewrite the 2026-10-04 option or the FSK sitting.

The question was which living board can carry a lunar Proximity-1 waveform when an FPGA or a host builds the samples. Draft 211.1-P-4.2 §5 asks for two waveforms. Hail is filtered PCM/PM/Bi-Phase-L at a peak index of π/3. The working channel may stay on that waveform or move to GMSK with BTs = 0.25. Hail is 2000 coded symbols/s. Working rates go up to 4.096 Msymbol/s. The book is still a draft. Do not build flight equipment to it. The pad stays on the SX1276.

The AT86RF215 is the wrong band for that job. It tunes 389.5–510 MHz, 779–1020 MHz, and 2400–2483.5 MHz. Its I/Q port runs at 4 Msample/s. The transmit low-pass cutoff range tops out at 1 MHz. A 2000-symbol/s hail fits that baseband. A 4.096 Msymbol/s working channel does not. A catalog check on 2026-10-05 found the die AT86RF215-ZU active at DigiKey, with 2,531 in stock. There is no castellated module. DigiKey lists the older ATREB215-XPRO as obsolete and lists ATREB215-XPRO-A as available. The -A card is 863–928 MHz and 2.4 GHz. The older card is the one whose front end included 70 cm. RS stock no. 177-9601, on the UK and South Africa sites, shows the banner “We don’t know if this item will be back in stock, it is being discontinued by the manufacturer.” Microchip Direct still listed the -A card in stock the same day. That RS banner is an RS listing. It is not a DigiKey status and it is not a Microchip end-of-life notice. The 2026-10-04 MR-FSK option is unchanged.

These boards tune both 2025–2110 MHz and 2200–2290 MHz. Catalog check 2026-10-05:

- ADALM-PLUTO uses an AD9363, 325 MHz–3.8 GHz, 12-bit samples, 61.44 MSPS, 20 MHz bandwidth, with a Zynq-7010 on the board. DigiKey listed it in stock. The owner rejected the bare PCB as a vehicle radio. It stays the bench example already named on 2026-08-29. “Pluto Full” in `CONFORMANCE.md` and `IVP.md` is the compliant tier. It is not this PCB on the rocket.
- bladeRF 2.0 micro xA4 uses an AD9361, 47 MHz–6 GHz, with a Cyclone V. Nuand listed it in stock. Stock use streams samples over USB 3. A finished image in on-board flash can run with the host disconnected.
- LimeSDR Mini 2.0 uses an LMS7002M, 10 MHz–3.5 GHz, and a Lattice ECP5 (44k LUT, 1944 Kb block RAM) on a 69 × 31.4 mm stick. Mouser listed CS-LIME-26 in stock. The FT601 is the USB 3 sample pipe. The ECP5 sits between that chip and the radio.
- ADRV9002NP/W1/PCBZ covers 30 MHz–3 GHz and sends digital I/Q over FMC. It wants a ZC706 or a ZCU102. DigiKey listed the radio card in stock. That pair stays on a bench.
- HackRF Pro covers 100 kHz–6 GHz, 8-bit samples at 20 MSPS, half duplex. Those samples are coarse for a 60° index measurement.

The vehicle sends frames. The replay profile’s fast sensors are an IMU near 1 kHz, a barometer near 100 Hz, and GPS near 10 Hz. A dump of every sample is a few hundred kilobits per second. The AD9363 data port still runs at 520 ksample/s or faster, because the ADC floor is 25 Msample/s. At 12-bit I and 12-bit Q that floor is about 12.5 Mbit/s for as long as the carrier is up. The top of the port is 61.44 Msample/s. Those samples are built beside the radio.

Pico-PIO-USB, the host on Adafruit 5723, is full speed, 12 Mbit/s on the wire. On the RP2040 that firmware takes the second core and one PIO block. The RP2350 has three PIO blocks. A full-speed host does not carry the AD9363 floor, and it does not enumerate the Mini’s FT601.

The snickerdoodle one has the same Zynq-7010 fabric as Pluto, 17,600 LUT-6, and it is not a radio. krtkl lets each FPGA bank, 50 pins, run from 1.2 V to 3.3 V, and the module’s 1.8 V rail can feed a bank. An AD9363 CMOS port at 1.8 V is on the order of 40 pins, so it uses both headers of one bank. No krtkl baseboard has that wiring. The A9 cores can stay stopped. The RP2350 remains the flight computer.

LimeSDR GW, announced 14 May 2025, is LiteX plus Lime digital blocks for the Mini family and the XTRX. Spare fabric can hold a user block. The published demo is an on-board FFT. The build can include a VexRiscv or a PicoRV32. That firmware does control, configuration, and board management. The Micro is absent from that list. The soft core can own the waveform. It does not hold the flight image. That image is a dual Cortex-M33 at 150 MHz, 520 KB of SRAM, 8 MB of PSRAM, the sensor pins, and the pyro lines. The Mini has configuration flash and no DDR, and it has no sensor connector.

The LimeSDR Micro is an M.2 2280 card: an LMS7002M plus an NXP LA9310, one lane of PCIe Gen 3, and no FPGA. The 8-pin FPC is accessory control. It carries four 3.3 V GPIO lines from the Cortex-M4 and an I2C bus shared with parts on the card. LimeFEA HF Micro uses that I2C bus and a TDD line. LimeFEA M.2 uses one GPIO to switch one antenna between transmit and receive. The 15-pin FPC is analog baseband.

A Raspberry Pi 5 is the small host with a PCIe lane. The official rate is Gen 2. The Micro trains down to that lane. Gen 2 carries on the order of 400 MB/s. A 4 Msymbol/s complex stream is about 16 MB/s. The card’s 160 Msample/s half-duplex peak does not fit. The official M.2 HAT+ takes 2230 and 2242 cards. This card is 2280 and about 4 mm tall, so the HAT has to list 2280. The Pi Zero 2 W in the Titan F´ note has no PCIe lane. F´ on a Pi 5 would be that note’s mission computer, and the RP2350 would stay the real-time computer. Neither the Micro nor that host is adopted.