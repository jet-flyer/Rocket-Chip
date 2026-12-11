# CCSDS rework and Item 4 register

This register tracks CCSDS conformance candidates outside the finished Pre-FSK Item 3 path and defines the expanded monolith-breakup scope for **Item 4**. Active execution plan: `docs/plans/active/ITEM4_BOOK_SUBLAYERS_AND_SPLIT_PLAN_2026-12-10.md` (Step 4.0 complete; Step 4.1 next).

Use `python starcom/standards/ccsds/navigator/query_ccsds.py` across active Blue, Green (`[informative]`), and Red/Pink (`[draft]`) books before implementing any item below.

---

## 1. Unrelated or deferred CCSDS rework / replace candidates

| Candidate | Location | Current behavior | CCSDS book path | Target step |
|---|---|---|---|---|
| T-minus 40-bit binary packing | `src/active_objects/ao_telemetry.cpp`, `src/starcom_adapt/cmd_sdu.cpp` | House-made custom bit packing (`cfg_bw_khz`, `nav_hz`, `sf`, `cr`, T-minus) | Evaluate CCSDS `301.0-B-4` Time Code Formats (CUC `§3.2` / CDS `§3.3`) and SEDS (`876.0-B-1`) | **Item 4** |
| `R-47` COP-P accept-then-drop | `starcom/src/ccsds/copp.cpp:455-465` (`coppReceiveV3`, `coppPushRx`) | `farmPOnFrame` marks `need_plcw` / advances `V(R)` before `coppPushRx` checks buffer capacity (`kCoppSeqSlots` / `kCoppHold`) | `211.0-B-6 §7.3` FARM-P and I/O buffer backpressure; ensure delivery acceptance never precedes storage check | **Item 4** |
| Data Services interface codegen | `src/starcom_adapt/` SDUs and mission telemetry packets | Hand-written struct codecs and mission tables | CCSDS `876.0-B-1` (SEDS XML) and `870.0-G-1` `[informative]` schema-to-C generation + XTCE `660.0-B-2` | **Item 4** |
| Remaining Starcom core PRs (`R-49`, `R-51`, `R-52`, `R-53`) | `starcom/src/ccsds/{mac,copp}.cpp` | Pre-existing gaps: full-duplex `COMM_CHANGE`/`RNMD` queue (`DLL-100`), FOP-P `SE2` in `S2` / `SE5`/`SE6`/`SE8` (`DLL-133`), Expedited FSN increment (`DLL-12`) | `211.0-B-6 §3.2.2.11.3`, `§6.4.2`, `§7.2.3.3` | **Item 4 / Post-FSK** |
| `R-70` architectural follow-ups | `src/active_objects/ao_telemetry.cpp`, `ao_radio.cpp` | Remaining mutable static payload `QEvt` sites (`ao_flight_director.cpp` `g_pyroEvt`/`g_evt`, `ao_health_monitor.cpp`, `ao_led_engine.cpp`, `ao_notify.cpp`), pull-on-ready dispatch, `DLL-39` radiated notice | `211.0-B-6 §4.4.2.1 c` (`DLL-39`), `§6.3.1.4.3`, QV static-event hygiene (7 constant-signal sites fixed in `389dbdbc`) | **Item 4 / Post-FSK** |

**Closed during Pre-FSK Item 3:**
- **Sparse PLCW timer arming:** removed `station_arm_sparse_plcw` / `station_plcw_cadence_allows` in Step 3c (`c7bdb8e8`); `PLCW TIMER` (`211.0-B-6 §6.2.4.19`, `§6.3.1.4`) runs standalone (`plcw floor check: PASS`).
- **`SET_RADIO_CONFIG` link-change flow (`R-68`, `J27`):** closed in Step 2b (`b8c6eea3`); stages `CVB` and runs Prox-1 `COMM_CHANGE` after vehicle `kAccepted` ACK SDU.

---

## 2. Expanded Item 4 kitchen-sink monolith breakup scope

| File | Current size (lines) | Mixed responsibilities currently inside | Target Item 4 split |
|---|---|---|---|
| `src/starcom_adapt/byte_pump.cpp` | 1,281 | Prox-1 frame/byte pump, MAC timer orchestration, `NO_MORE_DATA` / `COMM_CHANGE` helpers, repeater stats, and bench/debug log formatting | Separate sublayer codec adapters, MAC runner/timer driver, and diagnostic formatting |
| `src/active_objects/ao_telemetry.cpp` | 1,873 | Telemetry AO scheduling, station command tracking and retries, nav packet / CSV / MAVLink encoding, and session lifecycle glue | Split station command coordinator, SDU encoder/decoder adapters, and thin QP AO wrapper |
| `starcom/docs/WORKING_HERE.md` | 202 (retired) | Contributor architecture boundary notes, C++/MISRA/naming rules, and session process dos/don'ts | **Done (Step 4.0):** Drained into `starcom/CONTRIBUTING.md` and `starcom/docs/GLOSSARY.md`; file deleted |

---

## 3. Graphify semantic rebuild milestone

Do **not** run an expensive full AI `/graphify` semantic rebuild during Item 3 firmware churn. Schedule the next full AI semantic rebuild immediately **after Item 4 splits these monoliths and before FSK proper begins**, so the semantic cache reflects the new module boundaries cleanly.

---

## 4. Pre-FSK Item 3 handoff status

- **Completed at commit:** `d5366356` (Steps 0–4 + Step 5a/5b audit & cleanup; `37/37` extended bench on `flight-389dbdbc`, `12/12` push gate on `flight-d5366356`, `1513/1513` host `ctest`, `3/3` Starcom MinGW).
- **`CG-2` (`Prox.c`) ceiling status:** within recorded limits (`Root 55 <= 69`, `S50 67 <= 71`, `S60 61 <= 61`, `S61 69 <= 70` K&R NLOC).
- **Next milestone:** **Item 4** (monolith splits + SEDS/`301.0-B-4` evaluation in Section 1–2 above), then AI semantic `/graphify` rebuild before FSK proper (`T1-A`/`T1-B`), followed by the full repo-wide coding-standards audit after the FSK pivot.
