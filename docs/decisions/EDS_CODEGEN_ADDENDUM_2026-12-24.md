# Addendum: Offline `CCSDS 876.0-B-1` SEDS XML Packet Codegen (2026-12-24)

- **Date:** 2026-12-24
- **Status:** Adopted addendum to [`docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md`](EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md) (original snapshot left frozen per `docs/agents/PROTECTED_FILES.md`)
- **Deciders:** Nathan (project owner), Antigravity
- **Related records:** `docs/plans/active/LOGGING_REWORK_PLAN_2026-12-24.md`, `docs/reports/2026-11-28_hamilton_stars-edslib-standards-audit.md`, `standards/AUTO_GENERATED_SOURCE.md`

---

## 1. What Changed Since `2026-12-10`

Section 2.1 of `EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md` deferred writing an offline `CCSDS 876.0-B-1` SEDS XML packet generator because RocketChip had only **3** air SDUs (`Nav`, `Cmd`, `CmdAck`), making hand-written big-endian C++20 codecs plus standalone `yamcs-pymdb` XTCE generation simpler at that scale.

With the Phase 2 Flight Logging Rework (`docs/plans/active/LOGGING_REWORK_PLAN_2026-12-24.md`), RocketChip expands from **3** air SDUs to **11 Space Packet APIDs** (`0x001`–`0x006` + `0x010`–`0x016`) that must remain byte-identical across three consumers:
1. RP2350 C++20 firmware codecs (`src/starcom_adapt/` & `src/logging/`),
2. Ground `CCSDS 660.0-B-2` XTCE 1.2 Mission Database (`docs/gcs/yamcs/mdb/rocketchip.xml`), and
3. Host flight-log decoders (`scripts/decode_flight_log.py`).

Per **`CCSDS 870.0-G-1` (Green Book) `§3.2.3`** (*"The set of SEDS instances presented by the spacecraft at the link to mission control should be transformed by the tool chain into a standard language for description of communications between spacecraft and mission control centers, such as XTCE. ... In software SEDS, the description of behavior is typically omitted, but the description of interfaces is useful"*) and **`§6.3.5.2`**, `876.0-B-1` (EDS) and `660.0-B-2` (XTCE) are complementary layers of the same CCSDS pipeline rather than alternatives.

---

## 2. Decision

1. **Adopt an offline, XSD-validated `CCSDS 876.0-B-1` SEDS XML packet code generator (`tools/eds_codegen/`)** for RocketChip's Space Packet definitions (`DataTypeSet` + `ContainerDataType` + `ConstraintSet` + `ArrayDataType`/`EnumeratedDataType` subset, omitting behavior per `870.0-G-1 §3.2.3`).
2. **All standing rules of `EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md` remain fully in force:**
   - `nasa/cFS`, `nasa/EdsLib` (7,360-line C flight runtime), and `nasa/CCDD` (Java/PostgreSQL) remain **design references only** on MCU targets.
   - The offline generator must satisfy all **4 MCU filter gates** (§3): host-only execution with zero third-party flight runtime, flat zero-heap non-virtual big-endian C++20 output passing `standards/CODING_STANDARDS.md`, standard open formats (`876.0-B-1` XSD-validated XML -> `660.0-B-2` XTCE `rocketchip.xml`), and full `NPR 7150.2D SWE-146` verification (`--check` drift tests, negative/mutant tests, and Day-1 byte parity against existing `0x001`–`0x006` Yamcs golden vectors).
