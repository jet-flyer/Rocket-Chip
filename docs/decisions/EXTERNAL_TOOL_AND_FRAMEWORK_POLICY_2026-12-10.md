# External Flight-Software Frameworks, Code Generators, and Endianness Policy (2026-12-10)

- **Date:** 2026-12-10
- **Status:** Adopted (standing rule for Rocket-Chip and Starcom MCU targets)
- **Deciders:** Nathan (project owner), Antigravity
- **Related records:** `docs/reports/2026-11-28_hamilton_stars-edslib-standards-audit.md`, `docs/reports/2026-11-21_goddard_cfdp-reuse-study.md`, `docs/tools/STARS_CODEGEN_APPROACH.md`, `standards/AUTO_GENERATED_SOURCE.md`

---

## 1. Decision Summary

1. **NASA `cFS` (`cFE` + `OSAL` + `PSP`) and `cFS`-coupled tools (`nasa/EdsLib`, `nasa/CCDD`) are design references, not flight dependencies, on microcontroller (MCU) targets.**
2. **External code generators are adopted on MCU flight paths only when they run offline on the host and emit flat, zero-heap, non-virtual C or C++20 source with no mandatory framework runtime.**
3. **Rocket-Chip and Starcom air packets use explicit big-endian (CCSDS network byte order) pack/unpack functions on the little-endian RP2350, paired with `yamcs-pymdb` offline `660.0-B-2` XTCE generation on the ground.**

---

## 2. Discussion Context and Tool Evaluations

During Pre-FSK Item 4 planning, the project evaluated how real space missions generate packet codecs and ground dictionaries, and why `JPL STARS` integrated cleanly in Item 3 while `nasa/EdsLib`, `nasa/CCDD`, and `JPL F´` (`FPP`) hit structural friction.

### 2.1 Why verified off-the-shelf generators are preferred — and where bespoke generators lose simplicity

Project preference favors verified, flight-proven offline code generators over hand-written boilerplate when a tool fits our MCU constraints. Writing a custom compiler (for example, a bespoke `876.0-B-1` SEDS XML-to-C++ compiler) is permitted under `standards/AUTO_GENERATED_SOURCE.md` (`SWE-146`), but building and validating a custom parser/generator removes the integration simplicity that makes off-the-shelf tooling attractive for a small packet set (`3` air SDUs: `Nav`, `Cmd`, `CmdAck`).

### 2.2 NASA `cFS` / `cFE` tools (`nasa/EdsLib` and `nasa/CCDD`)

- **`cFS` vs. `cFE`:** `cFS` (Core Flight System) is NASA Goddard's flight-software ecosystem (`OSAL`, `PSP`, `cFE`, and apps). `cFE` (`nasa/cFE`, Core Flight Executive) is its runtime kernel (Software Bus, Executive, Time, Event, and Table services) designed for POSIX/RTOS application processors.
- **`nasa/EdsLib` (`876.0-B-1` SEDS):**
  - Marked experimental and disabled by default in `nasa/cFE` (`option(CFE_EDS_ENABLED "Use EDS framework" OFF)`).
  - Not a pure offline header generator: bit-packing and constraint checks live inside a `~7,360`-line C flight runtime (`edslib_datatypedb_pack_unpack.c`, `edslib_datatypedb_constraints.c`, etc.) that generated tables link against.
  - Our 2026-11-28 audit (`docs/reports/2026-11-28_hamilton_stars-edslib-standards-audit.md`) found direct conflicts with `standards/CODING_STANDARDS.md` inside that flight runtime: recursion (`Power of Ten` Rule 1), `while (true)` / `while (1)` loops (Rule 2), `malloc` in `edslib_binding_objects.c` (Rule 3), `38` `lizard` function-size/complexity warnings (Rule 4), `118` function-pointer table/typedef sites (Rule 9), and `clang-analyzer` null-dereference and uninitialized-value warnings.
  - Upstream open issues on `github.com/nasa/EdsLib/issues` corroborate its experimental state: `#1` (reserved leading-underscore identifiers violating CERT C `DCL37-C`), `#35` (unchecked return values), `#40` (opened by the lead author noting *"EdsLib does not currently have any validation tests"*), `#104` (implicit array sizing bug), and `#120` (unrecognized command function code returning `EDSLIB_NO_MATCHING_VALUE` and falling back to dispatch handler position `0`).
  - Does not emit `660.0-B-2` XTCE for ground systems.
- **`nasa/CCDD` (Command and Data Dictionary):**
  - Used on real NASA `cFS` missions (alongside bespoke spreadsheets, Python scripts, or Ball Aerospace `COSMOS` tables) to export C message headers (`*_msg.h`, `cfs_msgids.h`) and ground XTCE.
  - Requires a local **Java GUI + PostgreSQL database server** and only round-trips its own SEDS/XTCE subset reliably (`CCDD` issue `#94`), making it disproportionate for git-native embedded builds.

### 2.3 `JPL F´` (`FPP`) vs. `JPL STARS` and `yamcs-pymdb`

- **`JPL F´` (`FPP`):** Targets MCUs as well as CPUs, but uses a custom non-CCSDS modeling DSL (not `876.0-B-1` SEDS), does not emit `660.0-B-2` XTCE, and generates C++ classes inheriting `Fw::Serializable` with pure `virtual serializeTo()` / `deserializeFrom()` methods (vtable function-pointer dispatch, violating `Power of Ten` Rule 9, plus pulling in the `Fw::Types` runtime).
- **`JPL STARS` (`fprime-community/STARS`):** Succeeds on Rocket-Chip (`tools/stars_prox/`) because it is a standalone offline Python tool that reads standard PlantUML and emits flat, self-contained, zero-heap C with no `F´` runtime dependency.
- **`yamcs-pymdb` (`yamcs/pymdb`):** Official standalone offline Python library that generates valid `660.0-B-2` XTCE XML (`rocketchip.xml`) for Yamcs and OpenMCT with zero flight-binary footprint.

---

## 3. Standing 4-Question Filter for External Tools on MCU Targets

Before adopting any external flight library or code generator for Rocket-Chip or Starcom MCU builds, verify all four gates:

1. **Offline-only execution:** Does the tool run entirely on the host at build/generation time with **zero** mandatory third-party C/C++ runtime linked into the flight ELF?
2. **Standards-clean output:** Does any generated C/C++ compile cleanly under `standards/CODING_STANDARDS.md` (zero heap, zero recursion, bounded loops, no C++ `virtual` dispatch or function-pointer tables unless covered by a reviewed `SWE-146` deviation)?
3. **Standard input/output formats:** Does it consume or produce open standards (CCSDS Blue Books, PlantUML, `660.0-B-2` XTCE) without locking the repo into a heavy database server (such as PostgreSQL)?
4. **Upstream verification maturity:** Does the tool have an active test suite or an independent repo oracle (`tools/stars_prox/prox_check.py`, `ctest` golden byte-parity tests)?

Tools that fail this filter (`EdsLib`, `CCDD`, `FPP`, `nasa/CF`) remain valuable **architectural references** (for edge cases, table layouts, and prior-art surveys) without being linked into flight firmware.

---

## 4. Hardware Class Threshold (Future Platform Guidance)

- **MCU Class (`RP2350`, `STM32H7`, `ESP32-S3`):**
  - Runs bare-metal + QP/QV or lightweight RTOS in kilobytes/low-megabytes of SRAM with **no MMU** (virtual memory / process isolation).
  - Even on dual-core `ESP32-S3` with external SPI PSRAM, running `cFS` (`cFE` dynamic shared-object loader, POSIX `OSAL` queues/filesystems, and software bus tasks) sacrifices deterministic timing and safety-critical static analyzability. Keep `cFS` and its runtime libraries out of MCU-class designs.
- **Application-Processor / CPU Class (`Raspberry Pi` Cortex-A, `Jetson Orin`, Flight Linux / RTEMS SBCs):**
  - Has an MMU, megabytes-to-gigabytes of DRAM, hardware filesystem, and full POSIX or RTEMS kernel support.
  - Re-evaluate full `cFS` (`cFE` + `OSAL`) or full `F´` deployments only if a future upper-tier payload computer, ground gateway, or liquid/guided vehicle computer moves to an application-processor SBC.

---

## 5. Endianness and SDU Wire Format Rule (`RP2350` vs. CCSDS)

- **CCSDS on-air byte order is big-endian** (most-significant octet transmitted first: `133.0-B-2 §1.5.3`, `211.0-B-6 §1.5.3`, `301.0-B-4 §3.3`, and `660.0-B-2` XTCE default).
- **`RP2350` (dual ARM Cortex-M33 @ 150 MHz) and x86-64 hosts are little-endian** in RAM, and Cortex-M33 executes byte-reverse (`REV` / `REV16`) in **1 CPU cycle**.
- **Rule:** Never serialize multi-byte air SDU fields by `memcpy`ing host C/C++ structs onto the wire. Always use explicit big-endian shift/mask helpers (`writeBe16`, `writeBe32`, `readBe16`, `readBe32`). This eliminates host-vs-target endianness mismatches and allows Yamcs XTCE definitions to read every field natively with zero byte-swap workarounds.
