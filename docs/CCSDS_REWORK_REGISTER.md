# CCSDS rework and Item 4 register

This register tracks CCSDS conformance candidates outside the active Pre-FSK Item 3 fix path and defines the expanded monolith-breakup scope for **Item 4**.

Use `python starcom/standards/ccsds/navigator/query_ccsds.py` across active Blue, Green (`[informative]`), and Red/Pink (`[draft]`) books before implementing any item below.

---

## 1. Unrelated or deferred CCSDS rework / replace candidates

| Candidate | Location | Current behavior | CCSDS book path | Target step |
|---|---|---|---|---|
| T-minus 40-bit binary packing | `src/active_objects/ao_telemetry.cpp`, `src/starcom_adapt/cmd_sdu.cpp` | House-made custom bit packing (`cfg_bw_khz`, `nav_hz`, `sf`, `cr`, T-minus) | Evaluate CCSDS `301.0-B-4` Time Code Formats (CUC `§3.2` / CDS `§3.3`) and SEDS (`876.0-B-1`) | **Item 4** |
| Sparse PLCW timer arming | `src/active_objects/ao_telemetry.cpp:270-305` (`station_arm_sparse_plcw`) | Station manually sets `sys.need_plcw = true` every `kStationPlcwEveryNthNav` (4) CRC-OK RX frames | Audit against working `211.0-B-6 §6.2.4.19` and `§6.3.1.4` `PLCW TIMER`; remove if redundant | **Step 3c** |
| `SET_RADIO_CONFIG` link-change flow | `src/active_objects/ao_telemetry.cpp`, `src/station/cmd_latch.h` | Pending switch (`R-68`) needs full `COMM_CHANGE` staging (`J27`) | `211.0-B-6 §6.3.3.1.3` (`LOCAL COMM_CHANGE`) and `§6.3.3.1.4` (`LOAD COMMUNICATIONS VALUE BUFFER`), `210.0-G-2 §4.1.5` `[informative]` | **Step 2b** |
| `R-47` COP-P accept-then-drop | `starcom/src/ccsds/copp.cpp:455-465` (`coppReceiveV3`, `coppPushRx`) | `farmPOnFrame` marks `need_plcw` / advances `V(R)` before `coppPushRx` checks buffer capacity (`kCoppSeqSlots` / `kCoppHold`) | `211.0-B-6 §7.3` FARM-P and I/O buffer backpressure; ensure delivery acceptance never precedes storage check | **Item 4** |
| Data Services interface codegen | `src/starcom_adapt/` SDUs and mission telemetry packets | Hand-written struct codecs and mission tables | CCSDS `876.0-B-1` (SEDS XML) and `870.0-G-1` `[informative]` schema-to-C generation + XTCE `660.0-B-2` | **Item 4** |

---

## 2. Expanded Item 4 kitchen-sink monolith breakup scope

| File | Current size (lines) | Mixed responsibilities currently inside | Target Item 4 split |
|---|---|---|---|
| `src/starcom_adapt/byte_pump.cpp` | 1,266 | Prox-1 frame/byte pump, MAC timer orchestration, `NO_MORE_DATA` / `COMM_CHANGE` helpers, repeater stats, and bench/debug log formatting | Separate sublayer codec adapters, MAC runner/timer driver, and diagnostic formatting |
| `src/active_objects/ao_telemetry.cpp` | 1,866 | Telemetry AO scheduling, station command tracking and retries, nav packet / CSV / MAVLink encoding, PLCW sparse cadence, and session lifecycle glue | Split station command coordinator, SDU encoder/decoder adapters, and thin QP AO wrapper |
| `starcom/docs/WORKING_HERE.md` | 203 | Contributor architecture boundary notes, C++/MISRA/naming rules, and session process dos/don'ts | Split into focused docs (architecture rules vs. onboarding/workflow checklists) |

---

## 3. Graphify semantic rebuild milestone

Do **not** run an expensive full AI `/graphify` semantic rebuild during Item 3 firmware churn. Schedule the next full AI semantic rebuild immediately **after Item 4 splits these monoliths and before FSK proper begins**, so the semantic cache reflects the new module boundaries cleanly.
