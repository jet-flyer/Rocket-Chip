# CCSDS rework and Item 4 register

This register tracks CCSDS conformance candidates outside the finished Pre-FSK Item 3 path and defines the expanded monolith-breakup scope for **Item 4**. Active execution plan: `docs/plans/active/ITEM4_BOOK_SUBLAYERS_AND_SPLIT_PLAN_2026-12-10.md` (**Phase A complete: Steps 4.0–4.4b**; Phase A → Phase B decision gate pending).

Use `python starcom/standards/ccsds/navigator/query_ccsds.py` across active Blue, Green (`[informative]`), and Red/Pink (`[draft]`) books before implementing any item below.

---

## 1. Unrelated or deferred CCSDS rework / replace candidates

| Candidate | Location | Current behavior | CCSDS book path | Target step |
|---|---|---|---|---|
| T-minus 40-bit binary packing | `src/starcom_adapt/rc_sdu_codecs.{h,cpp}` | **Closed (Step 4.4a `72ee022e`):** Replaced with explicit big-endian C++20 SDU codecs (`NavTm` `0x001`, `CmdTc` `0x003`, typed `CmdAck` `0x006`) and CCSDS `301.0-B-4 §3.2` CUC L2 `(4,2)` + CUC L1 `(4,0)` TAI secondary header (`standards/TIME_STANDARD.md`). | `301.0-B-4 §3.2` CUC + `133.0-B-2` directional APIDs | **Done (Step 4.4a)** |
| `R-47` COP-P accept-then-drop | `starcom/src/ccsds/copp.cpp` (`coppReceiveV3`, `coppReceiveUslp`, `CoppRxSink`) | **Closed (Step 4.1c `63d19714`):** Replaced fixed 64-octet `rx_q` drop path with direct-delivery `CoppRxSink` supporting full `kV3DataMax` (`DLL-140` / `X98` closed) and `CoppMib::max_packet_size` (`DLL-168` / `X56` closed). | `211.0-B-6 §7.3.3` (`DLL-140`), `§4.4.2.1` (`DLL-168`) | **Done (Step 4.1c)** |
| Data Services interface / XTCE MDB | `docs/gcs/yamcs/mdb/generate_mdb.py`, `rocketchip.xml` | **Closed (Step 4.4b):** Python `yamcs-pymdb` generates CCSDS `660.0-B-2` XTCE 1.2 MDB verified against live C++ Space Packet bytes (`yamcs_mdb_parity` + `yamcs_live_xtce_oracle`). Full SEDS (`876.0-B-1`) C++ codegen deferred until post-FSK if needed. | XTCE `660.0-B-2` (live); SEDS `876.0-B-1` (deferred) | **Done (Step 4.4b)** |
| Remaining Starcom core PRs (`R-49`, `R-51`, `R-53`) | `starcom/src/ccsds/{mac,copp}.cpp` | **`R-52` closed (Step 4.1c `63d19714`, `DLL-12` / `X101`):** monotonic Expedited FSN (`VE(S)`) across U-frames, PLCWs, and MAC P-frames. **Still open:** `R-49` (full-duplex `COMM_CHANGE`/`RNMD`, `DLL-100`), `R-51`/`R-53` (FOP-P `SE2` in `S2`, `SE5`/`SE6`/`SE8`, `DLL-133`). | `211.0-B-6 §6.4.2`, `§7.2.3.3` | **Post-FSK** |
| `R-70` architectural follow-ups | `src/active_objects/ao_flight_director.cpp`, `ao_health_monitor.cpp`, `ao_led_engine.cpp`, `ao_notify.cpp` | Remaining mutable static payload `QEvt` sites, pull-on-ready dispatch, `DLL-39` radiated notice | `211.0-B-6 §4.4.2.1 c` (`DLL-39`), `§6.3.1.4.3`, QV static-event hygiene (7 constant-signal sites fixed in `389dbdbc`) | **Phase B / Post-FSK** |
| Native CCSDS / protocol health & gate diagnostics | `src/telemetry/starcom_log_printer.{h,cpp}`, `scripts/radio_link_bench/log_audit.py`, other debug/gate console prints | Audit ad-hoc console debug/gate outputs and replace TUI log scraping with native protocol health/diagnostic feedback. Example: `R-63` per-turnaround `[SC]` `MAC`/`plcw tx`/`s50 dwell` trace lines (defaulted OFF behind debug `t` for `radio_link_bench`) can move to on-board counters exposed via Prox-1 Type 3 Status Reports (`211.0-B-6 §3.2.4.4.4`, `§6.2.3.6 NEED_STATUS_REPORT`, `§B1.6 REPORT REQUEST`) and/or a dedicated `133.0-B-2` Housekeeping/Link-Diag Space Packet APID in XTCE (`660.0-B-2`). | `211.0-B-6 §3.2.4.4.4` (`DLL-24`), `§6.2.3.6` (`DLL-74`), `§B1.6` (`DLL-147`); `133.0-B-2 §3.3.2.2`; `660.0-B-2` | **Post-FSK / GCS refresh** |

**Closed during Item 4 Phase A (Steps 4.0–4.4b):**
- **`T1-A` (bearer timing isolation):** `src/starcom_adapt/bearer_timing.{h,cpp}` extracted in Step 4.2 (`6a670582`).
- **`T1-F` (`SpacePacketEndpoint` integration):** `SpacePacketEndpoint<4>` (`starcom/src/ccsds/space_packet_service.cpp`) integrated in `src/starcom_adapt/prox_link_session.cpp` (Step 4.2 `6a670582`).
- **`T1-H` (`spdu.{h,cpp}` + `frame_sublayer.{h,cpp}`):** book sublayers extracted into `starcom::ccsds` in Step 4.1a/4.1b (`9be635cd`, `72411d3d`).
- **`R-47` (`DLL-140` / `X98`), `R-52` (`DLL-12` / `X101`), `DLL-168` (`X56`):** closed in Step 4.1c (`63d19714`).
- **Directional APIDs (`0x001` / `0x003` / `0x006`), `301.0-B-4 §3.2` CUC L2+L1, `standards/TIME_STANDARD.md`, XTCE `660.0-B-2` MDB + Yamcs oracle:** closed in Steps 4.4a (`72ee022e`) and 4.4b.
- **Note on `X38` (`DLL-97`):** `comm_catalog_map.{h,cpp}` isolates the interim LoRa rate index; `X38` intentionally remains **open** until FSK `T1-B`/`T1-E` (`D13`).

**Closed during Pre-FSK Item 3:**
- **Sparse PLCW timer arming:** removed `station_arm_sparse_plcw` / `station_plcw_cadence_allows` in Step 3c (`c7bdb8e8`); `PLCW TIMER` (`211.0-B-6 §6.2.4.19`, `§6.3.1.4`) runs standalone (`plcw floor check: PASS`).
- **`SET_RADIO_CONFIG` link-change flow (`R-68`, `J27`):** closed in Step 2b (`b8c6eea3`); stages `CVB` and runs Prox-1 `COMM_CHANGE` after vehicle `kAccepted` ACK SDU.

---

## 2. Expanded Item 4 kitchen-sink monolith breakup scope

| File | Current size (lines) | Mixed responsibilities currently inside | Target Item 4 split |
|---|---|---|---|
| `src/starcom_adapt/byte_pump.cpp` | 1,281 (retired) | Prox-1 frame/byte pump, MAC timer orchestration, `NO_MORE_DATA` / `COMM_CHANGE` helpers, repeater stats, and bench/debug log formatting | **Done (Step 4.2 `6a670582`):** Split into `bearer_timing`, `phy_signal_bridge`, `comm_catalog_map`, `starcom_diag_events`, and `prox_link_session`; `byte_pump.{h,cpp}` deleted |
| `src/active_objects/ao_telemetry.cpp` | 1,883 → 1,008 | Telemetry AO scheduling, station command tracking and retries, nav packet / CSV / MAVLink encoding, and session lifecycle glue | **Done (Step 4.3 `326b6d39`):** Split into `starcom_log_printer`, `vehicle_cmd_dispatch`, `station_cmd_coordinator`, `usb_gcs_bridge`, and `mavlink_encoder`; `telemetry_encoder.{h,cpp}` deleted |
| `starcom/docs/WORKING_HERE.md` | 202 (retired) | Contributor architecture boundary notes, C++/MISRA/naming rules, and session process dos/don'ts | **Done (Step 4.0):** Drained into `starcom/CONTRIBUTING.md` and `starcom/docs/GLOSSARY.md`; file deleted |

---

## 3. Graphify semantic rebuild milestone

Do **not** run an expensive full AI `/graphify` semantic rebuild during Item 3 firmware churn. Schedule the next full AI semantic rebuild immediately **after Item 4 splits these monoliths and before FSK proper begins**, so the semantic cache reflects the new module boundaries cleanly.

---

## 4. Pre-FSK Item 3 handoff status

- **Completed at commit:** `d5366356` (Steps 0–4 + Step 5a/5b audit & cleanup; `37/37` extended bench on `flight-389dbdbc`, `12/12` push gate on `flight-d5366356`, `1513/1513` host `ctest`, `3/3` Starcom MinGW).
- **`CG-2` (`Prox.c`) ceiling status:** within recorded limits (`Root 55 <= 69`, `S50 67 <= 71`, `S60 61 <= 61`, `S61 69 <= 70` K&R NLOC).
- **Item 4 Phase A completed (Steps 4.0–4.4b):** `9be635cd` (4.1a), `72411d3d` (4.1b), `63d19714` (4.1c), `6a670582` (4.2, `33/33` 20-hop sweep), `326b6d39` (4.3, `12/12` gate bench), `72ee022e` (4.4a, `12/12` gate bench + live sensor/ACK verification), and Step 4.4b (`0` firmware: Yamcs XTCE `660.0-B-2` oracle + `standards/TIME_STANDARD.md` + traceability).
- **Next decision gate (Phase A → Phase B):** Decide whether to execute optional Step 4.4c (live Yamcs GCS bridge) and Phase B (`4.5`–`4.8` non-RF monolith splits) now or proceed straight to FSK `T1-B` (`G-D1` / `C-D2`), followed by the AI semantic `/graphify` rebuild and repo-wide coding-standards audit.
