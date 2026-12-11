# Contributing to Starcom

`starcom/` is a self-contained CCSDS communications stack incubating inside the Rocket-Chip monorepo for later standalone extraction.

- **Core (`starcom::ccsds`):** Portable sans-I/O protocol library in `include/starcom/ccsds/` and `src/ccsds/`.
- **Ports (`starcom::adapters`):** First-party host and generic hardware transports in `adapters/`.
- **Consumer (`Rocket-Chip`):** First integration consumer (`src/starcom_adapt/`), not the library design boundary.
- **Version:** [`STARCOM_VERSION`](STARCOM_VERSION) and [`VERSIONING.md`](VERSIONING.md).
- **License:** GPL-3.0-or-later ([`LICENSE`](LICENSE)).
- **Terms and book acronyms:** [`docs/GLOSSARY.md`](docs/GLOSSARY.md).

---

## 1. Boundaries and Architecture

1. **One-way dependency (`Rocket-Chip -> Starcom`):** `starcom/` must never `#include` Rocket-Chip headers, Active Object / QP types (`AO_*`, `QF_*`), board pin maps, mission profiles, or firmware drivers. Ask: *"Would a CubeSat developer understand this module without knowing Rocket-Chip?"* If not, keep it in `adapters/` or in Rocket-Chip `src/`.
2. **Sans-I/O core:** `src/ccsds/` takes octets and `tick(now)` in and produces octets and events out. Never put sockets, SPI, GPIO, delays, or virtual hardware interfaces inside `src/ccsds/`.
3. **Plain portable C++ state machines:** Core protocol state machines (`COP-P`, `COP-1`, `MAC`) stay table-testable C++20 with no RTOS or framework dependency.
4. **Book-guided module boundaries (soft rule):** When splitting or organizing protocol files, follow the governing CCSDS book sublayers and section boundaries (for example `211.0-B-6 §2.1.4` sublayers or `232.1-B-2 §5` `FOP-1` and `§6` `FARM-1`) so source files align directly with requirement traceability.
5. **Honest conformance levels:** Declare claims per component in [`docs/CONFORMANCE.md`](docs/CONFORMANCE.md) at three levels:
   - **`0` (`PhyTier::none`):** Not implemented or out of scope.
   - **`Best effort` (`PhyTier::best_effort`):** Non-conformant approximation (such as SX1276 LoRa or continuous-mode FSK). Never claim a `211.1-B-4` PICS tick on `Best effort` bearers.
   - **`Full` (`PhyTier::compliant`):** PICS-claimable for that book and option, backed by a unit test in `starcom/tests/`.
6. **PLTU repeater boundary:** Regenerative PLTU forwarding (`repeatPltu`, IVP 7 / IVP 12) validates the `211.2-B-3` PLTU envelope and forwards the same octets without running `COP-P` or decoding Space Packet user data. Do not model a same-link PLTU repeater as a two-protocol orbiter gateway.
7. **Managed parameters stay configurable:** Never hard-code `COP-1`, `COP-P`, or `MAC` MIB parameters (`T1_Initial`, window widths, `Send_Duration`, `Receive_Duration`) inside core codecs.

---

## 2. CCSDS Shelf and Documentation Rules

1. **Primary sources win:** The CCSDS books in [`standards/ccsds/`](standards/ccsds/README.md) govern over working summaries in `SAD.md`, `ICD.md`, or `DESIGN.md`. Query `python starcom/standards/ccsds/navigator/query_ccsds.py` and walk [`docs/COVERAGE.md`](docs/COVERAGE.md) neighbors **before** writing any MAC, COP-P, Frame, C&S, or PHY workaround. Never invent a dwell, retry layer, or token substitute when a book table names the event.
2. **Book color discipline:** Cite normative books (`Blue`, `Magenta`, `Orange`) for binding requirements. Consult `Green` books (`[informative]`) for architecture rationale and `Red`/`Pink` books (`[draft]`) for upcoming revisions. Never cite `Silver` (superseded) books for new work. Keep the `211.2-B-3` `[2]` `131.0-B-3` vs. `131.0-B-6` coding-reference pin accurate (`docs/CONFORMANCE.md`).
3. **Function-level book citations:** Every core function implementing a CCSDS clause cites the book ID (including issue) and section on a short comment line (for example `// CCSDS 211.2-B-3 §3.6.5`).
4. **Keep `COVERAGE.md` and `CONFORMANCE.md` distinct:** Update `docs/COVERAGE.md` in the same commit as the translation unit. Do not promote a `docs/CONFORMANCE.md` row to `Full` without a `starcom/tests/` verification pointer.
5. **Historical files are append-only:** Do not rewrite `docs/research/*`, `docs/comparison.md`, or `docs/design_record_claude.md`. Append `Status:` notes where needed, and put current design locks in `SAD.md`, `ICD.md`, `CONFORMANCE.md`, and `STATUS.md`.
6. **Pedagogy:** Explain *why* a design choice or trade-off was made, not only *what* changed.

---

## 3. Coding, Memory, and External Tooling Rules

1. **Language and standards bar:** Rocket-Chip [`standards/CODING_STANDARDS.md`](../standards/CODING_STANDARDS.md) applies in full (`Power of Ten`, `JPL-C`, `JSF AV C++`). Core code uses C++20 (`std::span`, `Result<T>`, `enum class`, `constexpr`) with `-fno-exceptions -fno-rtti` and zero dynamic allocation (`-Wl,--wrap=malloc/calloc/realloc` enforced in host tests).
2. **Identifiers and headers:** Public functions and variables use house `camelBack` (`decodePltu`), constants use `k` prefix (`kTfvnV3`), and types use `CamelCase`. All headers use `#ifndef` include guards (never `#pragma once`).
3. **MCU stack budget (`4 KiB` Core 0 stack):** GNU `-Wstack-usage=1024` is active (`cmake/CompilerWarnings.cmake`). Never place `kTransferFrameMax` (`2048`-octet) arrays on the stack, and never value-initialize large endpoint structs (`CoppEndpoint`, `Cop1Endpoint`) via temporary stack copies.
4. **External tools and code generators:** Follow [`docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md`](../docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md). Only standalone offline generators emitting zero-heap, non-virtual C/C++ with zero mandatory flight runtime are eligible for MCU targets; `cFS` (`EdsLib`, `CCDD`, `CF`) and `F´` (`FPP`) serve as references only.

---

## 4. Standalone Build, Test, and Pre-Review Checklist

Starcom must always configure, build, and pass unit tests on a desktop host without the Pico SDK:

```powershell
cmake -S starcom -B starcom/build_mingw -G Ninja -DCMAKE_CXX_COMPILER=g++
cmake --build starcom/build_mingw
ctest --test-dir starcom/build_mingw --output-on-failure
```

Before committing changes under `starcom/`:

- [ ] Standalone host build and `ctest` (`--wrap=malloc`) pass without Pico SDK?
- [ ] Zero Rocket-Chip headers included under `starcom/include/` or `starcom/src/`?
- [ ] Public symbols live in `starcom::` / `starcom::ccsds::`?
- [ ] CCSDS book clauses queried first, cited in code, and reflected in `COVERAGE.md` / `CONFORMANCE.md`?
- [ ] Historical docs appended rather than rewritten?

---

## 5. Directory and Tracking Map

| Path | Owns |
|---|---|
| `starcom/include/starcom/`, `starcom/src/ccsds/` | Portable sans-I/O CCSDS core |
| `starcom/adapters/host/` | Desktop UDP and file-replay transports (no sockets in core) |
| `starcom/adapters/rp2350/` | Generic SPI/GPIO/PIO radio port (board pins and AOs stay in Rocket-Chip) |
| `starcom/tests/` | Standalone host unit tests and heap-trap verification |
| `starcom/standards/ccsds/` | Local multi-color CCSDS PDF shelf and `query_ccsds.py` navigator |
| `starcom/docs/` | `USER_GUIDE.md`, `DESIGN.md`, `SAD.md`, `ICD.md`, `CONFORMANCE.md`, `COVERAGE.md`, `IVP.md`, `TESTING.md`, `GLOSSARY.md`, `PRIOR_ART.md` |
| `starcom/STATUS.md` & `starcom/AGENT_WHITEBOARD.md` | Library phase and Starcom-only active flags (keep RC firmware flags on root `AGENT_WHITEBOARD.md`) |
| `starcom/CHANGELOG.md` | Major library milestones only (do not duplicate Starcom-only sittings in root `CHANGELOG.md`) |
