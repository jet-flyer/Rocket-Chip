# Starcom & Rocket-Chip Master PICS Statement

**Status:** Draft (unsigned engineering conformance statement — no external third-party test house run claimed).  
**Checked against code at:** Commit `2daebbb0` (2026-12-17)  
**Components:**
- **Starcom core (`starcom::ccsds`):** Version `0.2.25` (`starcom/STARCOM_VERSION`), sans-I/O C++20 static-storage library (`starcom/include/starcom/ccsds/`, `starcom/src/ccsds/`).
- **Rocket-Chip consumer:** Version `0.16.3-dev` (`RC_VERSION`), RP2350 dual-core flight/station firmware (`src/starcom_adapt/prox_link_session.cpp`, `src/active_objects/ao_telemetry.cpp`, `src/active_objects/ao_radio.cpp`, `src/active_objects/ao_radio_fsk.cpp`, `src/drivers/sx1276_*`, `pio/sx1276_fsk_bitstream.pio`, `pio/rf_tx_kill.pio`) operating half-duplex on `902–928 MHz` (FSK continuous bitstream primary; LoRa packet-mode A/B and long-range fallback).

For row-by-row Annex A PICS tables, verbatim CCSDS RL text, and individual unit-test pointers (`test_*.cpp`), see [`CONFORMANCE.md`](CONFORMANCE.md). Clause-level implementation trace and machine-generated matrix reside in [`SHALL_MATRIX.md`](SHALL_MATRIX.md) (built from `starcom/standards/ccsds/navigator/data/`).

---

## 1. Executive Summary Across CCSDS Books

| Book | Title | Issue / Baseline | Mandatory Items Met | Overall Core / System Totals | Open Mandatory Exceptions / Notes |
|---|---|---|---|---|---|
| **CCSDS 133.0-B-2** | Space Packet Protocol | Issue 2 (Jun 2020, EC1 Oct 2020, EC2 Sep 2024) | **21 / 21 M** (+ C1, C2) | 23 Y, 3 O (`SPP-4, 5, 25`) N | **Zero mandatory exceptions.** `SpacePacketEndpoint<5>` (RF `0x001/0x002/0x003/0x006/0x01F`) + `LogSeqCounters` (Format 3 log `0x010`–`0x016`) + idle `0x7FF`. |
| **CCSDS 211.0-B-6** | Proximity-1 Data Link Layer | Issue 6 (Jul 2020, EC1 Sep 2024) | **170 / 179 M** | **182 Supported**, 6 Not supported (O/O.1), **8 Gap** (`196` rows) | `1` accepted deviation (`DLL-28` / `X108` `NEED_PLCW` under `PERSISTENCE`) + `8` Mandatory Gap (`DLL-37, 38, 41, 42, 43, 44` segmentation/DFC `01`; `DLL-169` full-duplex `E15`; `DLL-187` Annex D #2 push notify). |
| **CCSDS 211.1-B-4** | Proximity-1 Physical Layer | Issue 4 (Dec 2013, EC1 Jan 2018) | **4 / 13 M** (E2n; Note 4 satisfied on FSK) | **4 Supported**, **4 Accepted dev**, **6 Gap**, **4 Not supported** (`18` rows) | `902–928 MHz` ISM/amateur accepted dev (`3.1–3.3.1`); `4` RHCP antenna roll (`T1`/`T9`) and `6.3–6.4` direct Teensy `DCLK` rate capture **deferred for field day**; `7` kept as whole-`§3.4` (`N5`/`X84`); `5` Bi-Phase-L PM replaced by FSK/LoRa. |
| **CCSDS 211.2-B-3** | Proximity-1 Coding & Synchronization | Issue 3 (Oct 2019) | **8 / 8 M** (all 3 `O.1` + `O` Time Tag) | **11 / 11 Supported** (0 Gap, 0 Not supported) | Full PLTU + `0x352EF853` Idle (`§3.3`), Uncoded (`§3.4`), `K=7` Conv encode+decode (`§3.4.3`), `LDPC(2048,1024)` + randomizer + CSM encode+decode (`§3.4.4–3.4.5`), and Time Tag (`§3.5.6, §3.6.8`). |
| **CCSDS 301.0-B-4** | Time Code Formats | Issue 4 (Nov 2010) | Normative fields implemented | Adopted (no formal Annex A PICS) | CUC Level 2 `(4,2)` & Level 1 `(4,0)` TAI (`NavTm`, `LogSessionTm`), `(5,3)`/`(1,2)` (`TimeDistSpdu`), `(4,2)` (`DiagTm`, Format 3 log `0x010`–`0x016`). Validated by SEDS/XTCE & SDU byte tests. |
| **CCSDS 660.0-B-2** | XML Telemetric & Command Exchange (XTCE) | Issue 2 / XTCE 1.2 (Feb 2020) | Ground MDB parity | `rocketchip.xml` (`docs/gcs/yamcs/mdb/`) | Generated from SEDS XML; covers `0x001`–`0x003`, `0x006`, and Format 3 log `0x010`–`0x016` (incl. dynamic `ArrayParameterType` `LogImuBatchTm`); `yamcs_mdb_parity` + `yamcs_live_xtce_oracle`. |
| **CCSDS 876.0-B-1** | SOIS Electronic Data Sheets (SEDS) | Issue 1 (Apr 2019) | Software DataTypeSet/ContainerDataType subset (`870.0-G-1 §3.2.3`) | `tools/eds_codegen/` (`rocketchip_packets.eds.xml`) | XSD-validated (`seds_subset.xsd`) single source of truth generating C++20 codecs (`log_ccsds_codecs_gen.{h,cpp}`), `660.0-B-2` XTCE (`rocketchip.xml`), and Python specs (`log_format3_spec_gen.py`). |
| **CCSDS 727.0-B-5** | CCSDS File Delivery Protocol (CFDP) | Issue 5 (Jul 2020, EC1 Sep 2024) | Class 1 Closure (`§4.6.3`) + Class 2 Acknowledged (`§4.6.4`, `§4.7`, `§4.10`) | `starcom::cfdp` + [`CFDP_PICS.md`](CFDP_PICS.md) | Zero-heap (`--wrap=malloc`), sans-I/O Class 1 + Class 2 (`Table 5-8` ACK, `Tables 5-10/5-11` NAK, `Table 5-9` `0x40` closure bit, mandatory PDU CRC-16 `CFDP-1S-06`, Modular + Null checksum, Filestore Delete `Tables 5-15..5-18`, `APID 0x01F` USB + Proximity-1 RF offload). |
| **CCSDS 131.0-B-6** | TM Sync & Channel Coding | Issue 6 (Apr 2026, EC1 May 2026) | Referenced code definitions only | Referenced by `211.2-B-3` | Used for `K=7` (`G1=171`, `G2=133` inverted) and `LDPC(2048,1024)`/`CSM` definitions; `211.2-B-3 §1.7` cites `131.0-B-3` (historical). |
| **CCSDS 231.0-B-4** | TC Sync & Channel Coding | Issue 4 (Jul 2021, Cor.1 Jul 2026) | Referenced randomizer seq only | Referenced (`§6.2` / `§6.3.2`) | Matches `211.2-B-3 §3.4.5` LDPC 255-bit pseudo-randomizer `h(x) = x^8 + x^6 + x^4 + x^3 + x^2 + x + 1`, all-ones reset per codeword. |
| **CCSDS 210.0-G-2** | Proximity-1 Overview (Green Book) | Issue 2 (Dec 2013) | Informative | Operational & timing design guide | Guides half-duplex link-loss UX (`§2.3.4`), LDPC derandomize-before-decode (`§4.1.6.3.1`), and C&S interfaces. |

---

## 2. Per-Book PICS Profiles & Closures

### 2.1 CCSDS 133.0-B-2 — Space Packet Protocol (`SPP-1..SPP-26`)
- **Conformance:** `Yes` for all mandatory (`M`) and active conditional (`C1`, `C2`) items; zero exceptions required.
- **Implementation:** `starcom::ccsds` codec (`space_packet.cpp`) + `SpacePacketEndpoint<MaxPaths>` service layer (`space_packet_service.cpp`), unit-tested in `starcom/tests/unit/test_space_packet.cpp` and `test/test_space_packet_service.cpp`, integrated in `src/starcom_adapt/prox_link_session.cpp` (`SpacePacketEndpoint<4>`, `kLinkSeqLanes = 4`).
- **Managed Parameters (Table 5-1):**
  - Maximum Packet Length: RF `57 B` (`NavTm`), `43 B` (`DiagTm`), `30 B` (`CmdTc`), `12 / 18 / 20 B` (`CmdAck`); Format 3 flight log up to `200 B` (`LogImuBatchTm` 14-sample batch inside 236 B `SPG1` v3 page payload); enforced via `CoppMib::max_packet_size`, per-modem `Maximum_Frame_Length` (`248 B` LoRa / `2048 B` FSK), and `SPG1` page capacity (`236 B`).
  - Unidirectional APID Allocation (`§2.2.1 NOTE`, `§4.1.3.4.3.3`, `130.3-G-1 §2.4.2`):
    - `0x001` (`kNavApid`, `NavTm`, TM `0`, `sec_hdr = 1` CUC L2+L1, `57 B`, RF Expedited + Flight Log)
    - `0x002` (`kApidDiag`, `DiagTm`, TM `0`, `sec_hdr = 1` 6 B CUC L2 + 31 B link/time diag, `43 B`, RF Expedited + Flight Log)
    - `0x003` (`kCmdApid`, `CmdTc`, TC `1`, `sec_hdr = 0`, `30 B`, RF Sequence Controlled)
    - `0x006` (`kCmdAckApid`, `CmdAck`, TM `0`, `sec_hdr = 0`, `12/18/20 B`, RF Sequence Controlled)
    - `0x010` (`kApidLogSession`, `LogSessionTm`, TM `0`, `sec_hdr = 1` CUC L2, `44 B`, Format 3 Flight Log)
    - `0x011` (`kApidLogImuBatch`, `LogImuBatchTm`, TM `0`, `sec_hdr = 1` CUC L2, `31..200 B` for `1..14` raw `int16` IMU samples, Format 3 Flight Log)
    - `0x012` (`kApidLogBaro`, `LogBaroTm`, TM `0`, `sec_hdr = 1` CUC L2, `20 B`, Format 3 Flight Log)
    - `0x013` (`kApidLogMag`, `LogMagTm`, TM `0`, `sec_hdr = 1` CUC L2, `18 B`, Format 3 Flight Log)
    - `0x014` (`kApidLogStatus`, `LogStatusTm`, TM `0`, `sec_hdr = 1` CUC L2, `50 B`, Format 3 Flight Log)
    - `0x015` (`kApidLogEvent`, `LogEventTm`, TM `0`, `sec_hdr = 1` CUC L2, `17 B`, Format 3 Flight Log)
    - `0x016` (`kApidLogDiagTier2`, `LogDiagTier2Tm`, TM `0`, `sec_hdr = 1` CUC L2, `64 B`, Format 3 Flight Log opt-in Tier 2)
    - `0x01F` (`kApidCfdp`, CCSDS `727.0-B-5` CFDP Class 1 USB + Class 2 Proximity-1 RF offload PDUs, `src/logging/cfdp_usb_offload.{h,cpp}`, `src/logging/cfdp_rf_offload.{h,cpp}`)
    - `0x7FF` (`kIdleApid`, idle `sec_hdr = 0` enforced; not emitted on air or log)
- **Unimplemented Optional Items:** `SPP-4` (Packet Loss Indicator), `SPP-5` (QoS Parameter — managed in COP-P), `SPP-25` (Packet Multiplexing Scheme).

### 2.2 CCSDS 211.0-B-6 — Proximity-1 Data Link Layer (`DLL-1..DLL-196`)
- **Totals:** **182 Supported, 6 Not supported (`DLL-15, 16, 24, 93, 147, 149`), 8 Gap** across `196` PICS rows (`179 M / 17 O & O.1`).
- **Overhaul Closures on `main`:**
  - **Stage 1A (`774666ad`):** Closed `DLL-167` (`Maximum_Frame_Length`, dynamic per-modem MIB cap across `CoppEndpoint` and `MacSession`, verified by `test_copp.cpp::test_dll167_maximum_frame_length_rx_and_tx` and `test_mac.cpp::test_mac_dynamic_maximum_frame_length`).
  - **Track P2 (`dfadc678`) & Stage 4a (`da86975a`, `265258ee`):** Closed `29` rows:
    - Type 2 SPDU (`DLL-23`), MAC time buffers (`DLL-30, 31, 32`), `§5` timing services (`DLL-52..58, 60, 62..64`), `§6.3.3.2.5` Time Sample directive (`DLL-98`), and Annex D `#4` (`DLL-189`, via `MacNotify::time_distribution_rx` + pull-based `SENT_TIME_BUFFER`/`RECEIVE_TIME_BUFFER`) verified by `test_mac.cpp::test_type2_time_dist_spdu_codec` and `test_section5_time_buffers_and_distribution`.
    - System-level optional items `DLL-59` (`§5.3` Time Correlation Process) and `DLL-61` (`§5.4.2.1` Compute Enterprise Time) integrated in `ao_telemetry.cpp`, `fsk_time_cal.h`, and `rc_sdu_codecs.cpp`, live-verified `< 1 ms` across `2..256 ksym/s` (`scripts/stage4a_time_bench.py`: `11/11` PASS, `-154..+163 us`).
    - I/O send notices (`DLL-39, 40, 141`), separate TX/RX queues + port routing (`DLL-46, 142`) verified by `test_copp.cpp::test_copp_send_notices_and_separate_rx_queues`.
    - MAC MIB / resync edge cases (`DLL-131, 156, 160, 176, 177, 179`) verified by `test_mac.cpp::test_comm_change_waiting_period_dll156` and `test_mib_p2_untested_rows_dll131_160_176_177_179`.
  - **Track P1 (`2daebbb0`):** Closed `14` rows:
    - `REMOTE_SCID_BUFFER`, `RECEIVING_SCID_BUFFER`, `RECEIVING_PCID_BUFFER`, Local Directives + `SET RECEIVING SCID BUFFER`, `§6.6.1` Session Establishment, `Local_Spacecraft_ID`, `Remote_PCID`, `Remote_Spacecraft_ID`, `Test_Source`, Annex D `#3` `INVALID FRAME SOURCE` (`DLL-75, 77, 78, 85, 92, 108, 165, 173, 174, 184, 188`), and Annex D `#10` `session_octets_received` (`DLL-195`) verified by `test_mac.cpp::test_track_p1_source_and_frame_validation`.
    - `§6.7.2` Frame Validation Criteria + `§6.7.3` Validated Frame Processing / multi-SPDU P-frames (`DLL-113, 114`) verified by `test_copp.cpp::test_track_p1_wrong_scid_and_multi_spdu_pframe`.
- **Remaining Core Mandatory Exceptions (`1` Accepted Deviation + `8` Mandatory Gap = `9` total):**
  - `DLL-28` (`X108`, Accepted deviation): `macFifoSource` permits an owed `PLCW` (`NEED_PLCW`) when `PERSISTENCE` is true after `E38` so `E39` can run (project resolution of `§4.2.2.5.2` `E38`/`E39` hole).
  - `DLL-37, 38, 41, 42, 43, 44` (`Gap`): Segmentation/reassembly and packet-assembly I/O interface (`DFC 01` unused; caller uses `SpacePacketEndpoint` + DFC `00` / `11` up to per-modem `Maximum_Frame_Length`).
  - `DLL-169` (`Gap`): `Persistence_Wait_Time` full-duplex Table 6-8 `E15` wait untested (`MacMib` field exists; Rocket-Chip operates half-duplex).
  - `DLL-187` (`Gap`): Annex D `#2` `STATE CONTROL STATUS` push notification not emitted (controller reads `MacSession` directly).
- **Consumer-Level Configuration Differences (Rocket-Chip Half-Duplex):** `DUPLEX = half` only (`SX1276` half-duplex transceiver); interim PL-extensions rate encoding replaced by standard `211.0-B-6 §B1.2.6` coded data-rate codes (`Stage 3a 44f5b80f`, with 1 reserved PL-extensions bit for `OD-3` FSK/LoRa selection).

### 2.3 CCSDS 211.1-B-4 — Proximity-1 Physical Layer (`1.1..7`, Category `E2n`)
- **Totals:** **4 Supported (`2.1, 2.2, 6.1, 6.2`), 4 Accepted deviation (`3.1, 3.2, 3.3, 3.3.1`), 6 Gap (`1.2, 4, 5, 6.3, 6.4, 7`), 4 Not supported (`1.1, 1.3, 1.3.1, 1.4`)** (`18` rows; `9` mandatory not Supported + `O.1` `1.2`).
- **Key Physical Layer Rulings & Evidence:**
  - `2.1` / `2.2` (`Supported`): `macPhy` (`mac.cpp`) and `ao_radio_tx_allowed`/`ao_radio_rx_allowed` (`ao_radio.cpp`) enforce Tables 3-2 & 3-3 across all `MODE` values (`test_radio_top_edge.cpp`, `test_ao_radio_states.cpp`). Carrier-only (`TxState::carrier_only`) radiates unmodulated TX carrier in FSK continuous mode (`X72` closed for FSK; LoRa limitation remains when fallback active). FSK uses `PreambleDetect` + RSSI latch (`522e03f7`, `X88`/`X90` closed for FSK; LoRa stand-ins remain `Accepted deviation` on fallback).
  - `3.1, 3.2, 3.3, 3.3.1` (`Accepted deviation`, `X74..X77`): Rocket-Chip operates on `902–928 MHz` (ISM Part 15 / future Part 97 amateur) rather than `435–450 / 390–405 MHz` UHF. Single-channel use aligns with `Note 3`.
  - `6.1` & `6.2` (`Supported` per `211.1-B-4` Annex A **Note 4**, p. A-5): Note 4 states *"Support for at least one of the indicated 13 discrete values for the coded symbol rate is mandatory."* FSK supports `8` discrete CCSDS rates (`2000, 4000, 8000, 16000, 32000, 64000, 128000, 256000 sym/s`) in `tools/fsk_catalog/fsk_catalog.json` / `include/rocketchip/fsk_catalog.h`, live-verified end-to-end across all 8 rates (`scripts/stage3_fsk_bench.py`, [`2026-12-17_fsk-stage3-acceptance.md`](../../docs/reports/2026-12-17_fsk-stage3-acceptance.md)). `1000 sym/s` (min bit rate) and `512k–4096k sym/s` (max `250 kHz` / `300 ksym/s` SX1276 limit) are omitted; LoRa presets remain a fallback tier.
  - `7` (`Gap`, `N5` / `X84`): Per project decision `N5` (preserved verbatim from [`docs/plans/historical/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md`](../../docs/plans/historical/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md)), exception is stated against `§3.4` **as a whole** (not narrowed to `§3.4.1`). `§3.4.1` crystal stability is measured (`B3` thermal soak `< 13 ppm`, [`2026-12-16_fsk-stage0-b3-fei-soak.md`](../../docs/reports/2026-12-16_fsk-stage0-b3-fei-soak.md)), while `§3.4.2` (PM residual AM), `§3.4.3` (437.1 MHz spectrum template), and `§3.4.5` (UHF Doppler) do not apply to 915 MHz FSK/LoRa.
  - `5` (`Gap`, `X79`): Bi-Phase-L PM modulation not supported by `SX1276` (FSK continuous bitstream / LoRa CSS).
- **Open Field-Day Items (Explicitly Unclosed):**
  - `211.1-B-4 4` (`§3.3.4`, Polarization — RHCP, `X78`): **OPEN.** Bench runs with linear whips; outdoor **`T1` range walk** and **`T9` RHCP antenna roll check** with 915 MHz RHCP antennas remain scheduled for field day.
  - `211.1-B-4 6.3, 6.4` (`§3.3.6.2–3.3.6.3`, Symbol Rate Stability `<= 1%` / Offset `< 0.1%`, `X82, X83`): **OPEN (bench deferred).** Crystal offset meets `§3.4.1` (`< 13 ppm`), and RF symbol links close reliably across `2..256 ksym/s`, but direct wire `DCLK` rate-stability capture on the Teensy 4 analyzer was deferred.

### 2.4 CCSDS 211.2-B-3 — Proximity-1 Coding and Synchronization (`1..8`)
- **Totals:** **11 / 11 Supported (`8 / 8 M`, `3 / 3 O.1`, `1 / 1 O`; `0` Gap, `0` Not supported).**
- **Closures:**
  - `1, 7, 7.1, 7.2, 7.3, 8`: PLTU (`0xFAF320` ASM + V-3/USLP frame + CRC-32), TFVN, length validation, bad-CRC hunt (`test_pltu.cpp`, `test_uslp.cpp`, `test_cs_stream.cpp`).
  - `2` (`M`, Idle `§3.3`): **Supported.** Continuous `0x352EF853` PN idle sequence for acquisition, inter-frame, and tail phases generated in `CsTxStream` (`stage 1A 774666ad`, `test_cs_stream.cpp::test_tx_stream_phases_idle_and_marks`, live Stage 2/3/4).
  - `3` (`O.1`, Uncoded `§3.4`): **Supported.** (`test_pltu.cpp`, `test_cs_stream.cpp`, live Stage 3).
  - `4` (`O.1`, Convolutional `K=7, r=1/2` `§3.4.3`): **Supported.** Encode (`G1=171, G2=133` with `G2` inversion; exhaustive 64-state trellis proof caps identical-symbol run length at `14 < 16` per `K2`) + zero-heap SIMD Viterbi decode (`test_coding.cpp::test_conv_g2_inversion_max_run_14`, `test_conv_decode_roundtrip_and_errors`, `test_conv_decode_node_sync_phase1`; live RF verified in `scripts/stage4b_fec_bench.py`, [`2026-12-17_fsk-stage4b-fec-bench.md`](../../docs/reports/2026-12-17_fsk-stage4b-fec-bench.md)).
  - `5` (`O.1`, `LDPC(2048,1024)` + Randomizer + 64-bit CSM `034776C7272895B0`, `§3.4.4–3.4.5`): **Supported.** Encode + zero-heap normalized min-sum decoder + randomized CSM phase hunt (`test_coding.cpp::test_ldpc_csm_sync_phases_and_pltu`, `test_ldpc_decode_clean_and_noisy`; live RF `0` frame/CRC errors in `scripts/stage4b_fec_bench.py`).
  - `6` (`O`, Time Tag `§3.5.6, §3.6.8`): **Supported.** Egress/ingress `PIO1` `DCLK`/ASM trailing-bit hardware timestamping + calibrated `fsk_time_cal.h` per-rate modem offsets (`Stage 2a 72c17304` + `Stage 4a da86975a, 265258ee`), live-verified `< 1 ms` (`11/11` samples in `scripts/stage4a_time_bench.py`).

### 2.5 CCSDS 727.0-B-5 — CFDP Class 1 (USB) + Class 2 (Proximity-1 RF)
- **Profile:** Class 1 Unacknowledged + Transaction Closure (`§4.6.3`) AND Class 2 Acknowledged Mode (`§4.6.4`, `§4.7` Positive ACK, `§4.10` Inactivity Monitor, `Tables 5-8, 5-10, 5-11`), small files (`<= 4 GiB`), mandatory PDU CRC-16 (`CFDP-1S-06`), 32-bit Modular (`§4.2.2`) + Null (`CFDP-1S-25`) file checksums, and Filestore Request `DeleteFile` (`Tables 5-15..5-18`). Detailed Annex A proforma: [`CFDP_PICS.md`](CFDP_PICS.md).
- **Implementation & Tests:** `starcom/include/starcom/cfdp/{checksum,pdu,entity}.h`, `starcom/src/cfdp/{checksum,pdu,entity}.cpp`, `src/logging/cfdp_usb_offload.{h,cpp}`, `scripts/cfdp_offload.py`. Verified by `starcom/tests/unit/test_cfdp.cpp` (`STARCOM_HEAP_WRAP` zero-heap), `test/test_cfdp_usb_offload.cpp`, and `scripts/test_cfdp_offload.py`.

---

## 3. Related Documentation & Navigator Artifacts
- Detailed PICS Tables & Exceptions: [`CONFORMANCE.md`](CONFORMANCE.md)
- CFDP Annex A PICS Proforma: [`CFDP_PICS.md`](CFDP_PICS.md)
- Clause Coverage Matrix: [`SHALL_MATRIX.md`](SHALL_MATRIX.md)
- CCSDS Shelf & Navigator Evidence: [`starcom/standards/ccsds/navigator/data/evidence.json`](../standards/ccsds/navigator/data/evidence.json)
- Time Standard Definition: [`standards/TIME_STANDARD.md`](../../standards/TIME_STANDARD.md)
- RF Regulatory & Hardware Envelope: [`standards/RF_COMPLIANCE.md`](../../standards/RF_COMPLIANCE.md)
- Stage 3, 4a, 4b Acceptance Evidence: [`docs/reports/2026-12-17_fsk-stage3-acceptance.md`](../../docs/reports/2026-12-17_fsk-stage3-acceptance.md), [`docs/reports/2026-12-17_fsk-stage4b-fec-bench.md`](../../docs/reports/2026-12-17_fsk-stage4b-fec-bench.md)
