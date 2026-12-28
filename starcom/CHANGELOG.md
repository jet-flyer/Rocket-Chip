# Starcom Changelog

Format: [Keep a Changelog](https://keepachangelog.com/) + SemVer. See [`VERSIONING.md`](VERSIONING.md).

> **Scope (while incubating inside Rocket-Chip):** This file logs **Starcom library** changes only, and only on **major pushes** (first tagged cut, public extract, supported-API change). Ordinary codec sittings and graph snapshots do not mint a row. Work that stays entirely under `starcom/` is recorded **here only** when a row is warranted. Do not add a repo-root [`CHANGELOG.md`](../CHANGELOG.md) row for a Starcom-only sitting. **Rocket-Chip firmware and integration** belong in the root changelog, not here. For large uniform work over many commits, put the step rows (commits, what changed, how it was verified) in a separate record file, and keep the entry to a short summary that points to it, for example [`docs/audits/STARCOM_AUDIT_FIX_RECORD_2026-10-30_to_2026-10-31.md`](docs/audits/STARCOM_AUDIT_FIX_RECORD_2026-10-30_to_2026-10-31.md).

## Unreleased

### 2026-12-28-001 | Gemini (Antigravity) | feature, API, wire, tooling, docs

**Work date: 2026-12-28 (America/Chicago).** Upgraded the CCSDS standards shelf and Navigator (`72f4316c`) and added CCSDS `727.0-B-5` (Issue 5) CFDP Class 2 Acknowledged Mode (`0ae8b8c9`):

- **CCSDS shelf, SQLite FTS5 Navigator, and SANA (`72f4316c`):** Untracked cached PDFs, `standard.json`, and `index.html` (`~30.5 MiB` Git reduction) in favor of manifest `shelf.json` v2 (23 Tier 1 books including `727.0-B-5`, `720.1-G-4`, `660.0-B-2`, `355.0-B-2`, `121.0-B-3`), `sana_snapshot.json` + `SpaceSystem.xsd`, contentless SQLite FTS5 `standard.sqlite` (`2.47 MiB`), on-demand HTML (`build_navigator.py --html`), local Tier 2 `build_omnibus.py`, and verbatim `727.0-B-5` table fixes in `starcom/docs/CFDP_PICS.md` and `COVERAGE.md`.
- **`starcom::cfdp` Class 2 (`0ae8b8c9`):** Added zero-heap sans-I/O `AckPdu` (`Table 5-8`), `NakPdu` / `SegmentRequest` (`Tables 5-10/5-11`), `Class2Sender` (coalesced NAK retransmit, EOF Pos-ACK & Inactivity timers), and `Class2Receiver` (duplicate-safe merged extents, missing-Metadata detection, NAK/Finished timers) in `starcom/include/starcom/cfdp/{pdu,entity}.h` and `starcom/src/cfdp/{pdu,class2}.cpp`, with forced-drop/reordering/timer tests (`starcom/tests/unit/test_cfdp.cpp`) and `CFDP_PICS.md` / `PICS.md` / `CONFORMANCE.md` / Navigator `evidence.json` updates. See root `CHANGELOG.md` `2026-12-28-001` for Rocket-Chip Proximity-1 RF integration and live 2-board verification.

No version bump. No tag.

Verified: Starcom standalone `3/3 PASS` (`starcom.unit` with `--wrap=malloc` 0 allocs and `-Wstack-usage=1024`, `starcom.tidy_selftest`, `starcom.core_includes`), `verify_shelf.py --manifest-only --check-sana`, Navigator `test_navigator.py` `7/7 PASS`.

### 2026-12-25-001 | Gemini (Antigravity) | feature, API, wire, docs

**Work dates: 2026-12-24 to 2026-12-25 (America/Chicago).** Added zero-heap sans-I/O `starcom::cfdp` implementing CCSDS `727.0-B-5` (Issue 5) Class 1 Unacknowledged Mode with Transaction Closure (`§4.6.3`) and Filestore Delete (`Table 5-16`) (`25fd702e`): `starcom/include/starcom/cfdp/{checksum,pdu,entity}.h`, `starcom/src/cfdp/{checksum,pdu,entity}.cpp`, `starcom/tests/unit/test_cfdp.cpp` (Version `001`, `Table 5-9` `0x40` closure bit, mandatory PDU CRC-16, `§4.2.2` Modular and `CFDP-1S-25` Null checksums, `Table 5-7` Finished PDU), and `starcom/docs/CFDP_PICS.md` wired into `starcom/docs/PICS.md`, `CONFORMANCE.md`, and `SHALL_MATRIX.md` (`bafd21bb`, `25fd702e`). See root `CHANGELOG.md` `2026-12-25-001` for Rocket-Chip Format 3 integration and hardware verification.

No version bump. No tag.

Verified: Starcom standalone `3/3 PASS` (`starcom.unit` with `--wrap=malloc` 0 allocs and `-Wstack-usage=1024`, `starcom.tidy_selftest`, `starcom.core_includes`), `verify_shelf.py` `18/18`, `ccsds_navigator_tests` `6/6`.

### 2026-12-23-001 | Gemini (Antigravity) | build, versioning, docs

**Work date: 2026-12-23 (America/Chicago).** Bumped `STARCOM_VERSION` from `0.2.25` to `0.3.0` (`609eb811`, updating `starcom/VERSIONING.md` for post-IVP-25 minor capability milestones), added `-ffunction-sections -fdata-sections` under GCC/Clang in `starcom/cmake/CompilerWarnings.cmake` (`73b06aa3`) so downstream consumers linking with `--gc-sections` drop unused Starcom functions without removing library APIs, and closed `Dead code vs unused Starcom features` on `starcom/AGENT_WHITEBOARD.md` (retaining `cop1`/`clcw`, `ldpc`, `uslp`, and `adapters/rp2350` as library modules). See root `CHANGELOG.md` `2026-12-23-001` and `docs/plans/historical/STANDIN_AND_STARCOM_TRIM_PLAN_2026-12-23.md`.

Version bumped to `0.3.0`. No tag yet.

Verified: Starcom standalone `3/3 PASS` (`starcom.unit`, `starcom.tidy_selftest`, `starcom.core_includes`).

### 2026-12-22-001 | Gemini (Antigravity) | behavior, API, wire, docs

**Work dates: 2026-12-14 through 2026-12-22 (America/Chicago).** Catch-up entry covering Starcom library changes from the pre-FSK backlog sweep, the FSK continuous-bitstream & Proximity-1 PICS overhaul, the COP-P `SE4` fix, and the non-core CCSDS link notification adapter (`2900fafa..c9383ed0`). See root `CHANGELOG.md` entries `2026-12-14-002`, `2026-12-17-001`, `2026-12-17-002`, `2026-12-19-001`, and `2026-12-22-001` for Rocket-Chip integration and hardware bench records.

- **Pre-FSK PICS fixes & build gates (`2900fafa`, `a88db8f1`, `2f8a51d4`, `eb4a4611`):** Fixed FOP-P `S2 SE2` and added `SE5`–`SE8` requests (`R-51`, `R-53`); fixed full-duplex `E14` `COMM_CHANGE` and `E21`/`E24` RNMD MAC queue handling (`R-49`); added Starcom GNU CMake presets with fail-closed `--wrap=malloc` zero-heap guard and Holzmann K&R `lizard` size compliance.
- **211.2-B-3 continuous-stream C&S, FEC decoders, & B1.2.6 rates (`774666ad`, `24232250`, `e98fc367`, `6b39fcbb`, `bd023a04`, `0a729a26`):** Added `CsTxStream`/`CsRxSync` continuous-stream synchronization, `K=7, r=1/2` convolutional coding and SRAM-batched 4-way/16-pair SIMD Viterbi decoding, zero-heap `LDPC(2048,1024)` + 64-bit CSM decoding, `211.0-B-6 §B1.2.6` rate codes, and `DLL-167` dynamic `Maximum_Frame_Length`.
- **Track P1/P2 Proximity-1 PICS & Navigator closeout (`e87cbddc`, `dfadc678`, `2daebbb0`, `47011a8a`):** Implemented `211.0-B-6 §5` timing core, Type 2 SPDU, I/O notices, RX queues, source SCID/PCID frame validation, and multi-SPDU P-frame tests; published Master PICS (`starcom/docs/PICS.md`), `starcom/docs/CCSDS_FLOWCHART.md`, and refreshed `starcom/docs/CONFORMANCE.md` (`182/196` `211.0-B-6`, `11/11` `211.2-B-3`) and Navigator evidence.
- **COP-P sync & link-notify adapter (`b9c3c5ea`, `c9383ed0`):** Cleared `plcw_heard` on `SE4` (`SYNCH_TIMER` expiry) in `starcom/src/ccsds/copp.cpp`, and added non-core `starcom/include/starcom/adapters/link_notify.h` (`LinkNotifyKind`, `SignalGrade`, configurable `LinkNotifyThresholds`, `evaluateLinkNotify()`, `quantizeSignalLevel()`) with unit tests (`starcom/tests/unit/test_link_notify.cpp`, Starcom standalone `3/3 PASS`).

No version bump. No tag.

### 2026-12-13-001 | Gemini (Antigravity) | behavior, API, docs

**Work dates: 2026-12-12 to 2026-12-13 (America/Chicago).** Completed Pre-FSK Item 4 Phase A Starcom core sublayers and conformance updates across `9be635cd`, `72411d3d`, `63d19714`, and `bde78698`. Split `cop1` into `fop1`/`farm1`, added bounded `SpacePacketEndpoint<MaxPaths>` (`space_packet_service.{h,cpp}`, integrated by Rocket-Chip `prox_link_session.cpp`, closing `T1-F`), extracted Proximity-1 `spdu.{h,cpp}` and `frame_sublayer.{h,cpp}` (`T1-H`), fixed monotonic Expedited FSN (`VE(S)` across U-frames, PLCWs, and MAC P-frames; `R-52` / `DLL-12` / `X101`), replaced the fixed 64 B RX drop queue with direct-delivery `CoppRxSink` (`R-47` / `DLL-140` / `X98`), enforced `CoppMib::max_packet_size` (`DLL-168` / `X56`), and refreshed `starcom/docs/CONFORMANCE.md` (`Supported 134, Not supported 6, Gap 56; Mandatory not Supported 53`), `GLOSSARY.md`, and `USER_GUIDE.md`. See root `CHANGELOG.md` `2026-12-13-001` for Rocket-Chip integration and bench verification.

No version bump. No tag.

### 2026-12-09-002 | Orchestrator (Antigravity) | behavior, API, docs

**Work date: 2026-12-09 (America/Chicago).** Closed out Pre-FSK Item 3 Starcom core and conformance work across `9d8db0f0`, `e7c49ed7`, `c8ed6437`, `2b1e8b44`, `c7bdb8e8`, `389dbdbc`, and this documentation close-out. Added the `MacChartEffects` contract and split RX/TX `COMM_CHANGE` with `S50 No_Frames_Pending`, wired reconnect and `PA1_S80` into the STARS chart, fixed `R-58` `CARRIER_LOSS_TIMER` (`211.0-B-6 §6.3.1.3.2`), removed `J26` and `J10 Dev 3`, extracted `macFifoSourceDataState` for `clang-tidy`/`lizard` compliance, and updated `starcom/docs/CONFORMANCE.md`, `starcom/docs/COVERAGE.md`, and navigator data (`Supported 131, Not supported 6, Gap 59; Mandatory not Supported 56`). See root `CHANGELOG.md` `2026-12-09-002` for integration and bench results.

No version bump. No tag.

### 2026-12-08-002 | Gemini (Antigravity) | behavior, docs

**Work date: 2026-12-08 to 2026-12-09 (America/Chicago).** The held C3 commit from `2026-12-08-001` landed on `origin/main` as `2fb29f15` (`CoppEndpoint::plcw_tx_n` PLCW transmit count and unit test `test_copp_plcw_tx_count`), and `05a0019d` updated `starcom/docs/CONFORMANCE.md` (`DLL-26`, `DLL-109`, `DLL-28` exception `X108`, `DLL-74`, `DLL-82`, `DLL-170`), `starcom/docs/COVERAGE.md`, and `starcom/docs/SHALL_MATRIX.md`. See root `CHANGELOG.md` `2026-12-08-002` for integration and bench results.

No version bump. No tag.

### 2026-12-08-001 | Grok Hamilton (Grok Bot) | behavior, API

**Work dates: 2026-12-05 through 2026-12-08 (America/Chicago).** Prox-1 MAC and COP-P changes for the Rocket Chip item 3 steps W5 and W6b, the R-61 station command latch, and the R-63 redesign (C1, C2). Rocket Chip root changelog 2026-12-08-001 has the integration and the bench results.

- W5 (`747db984`, `e5ad8e7a`): notification split (latest-wins PHY slot, 4-entry Annex D ring); Hail_Lifetime stops on a successful hail and its expiry goes to S1 without `end_session` (PA8); first-tick interval clock.
- W6b (`90d227ff`): `coppReset` keeps the COP-P MIB; PA7 removed.
- R-61 (`5f063d8f`, `22e8c4bb`, `82589db8`): `FopP::initialize_n`; FOP-P reports the N(S) of a new SEQ frame; `coppClearSeqQueue` on session start and Initialize (7.2.3.1.1 d).
- R-63 C1 (`0b75324d`): `CoppSysVars` holds one NEED_PLCW and one NEED_STATUS_REPORT; `coppSendPlcw` clears both when the PLCW is selected (R-50 option A).
- R-63 C2 (`8621c4bb`): `coppBytesToSend` takes a `CoppOutput {plcw, u_frame}`, so the MAC is the only selector of the 4.1.3.3 order; U-frame_last_sent in `CoppSysVars`; PLCW timer reload at selection (project reading of 6.3.1.4.3; on a TX fault the next PLCW can be up to one interval late, see R-70).

Held, not on `origin/main`: C3 `d9276955` (PLCW transmit count), blocked by R-70 (see `docs/PROBLEM_REPORTS.md` R-70).

No version bump. No tag.

### 2026-11-28-004 | Grok Hamilton (Grok Bot) | behavior, API, wire

**Directive octets follow the book bit numbering, and a hail heard in S2 starts a new COP-P session.** Supported-API addition: `coppStartSession(CoppEndpoint&)` in `copp.h`. Rocket Chip root changelog 2026-11-28-004 has the integration (Duke, 2026-11-28).

- 211.0-B-6 1.5.3 (bit 0 first and the MSB): `writeBook16` and `readBook16` (`src/ccsds/mac.cpp`) now send a directive word big-endian, and the SET TRANSMITTER, SET RECEIVER, SET CONTROL and SET PL EXTENSIONS encoders and decoders place each field MSB first (`bookPut`, `bookGet`). Before, octet 0 went LSB first and multi-bit fields were reversed. `rev8`, the `kRev8*` masks, `kDirTypeLsb` and `kDirTypeMid` are removed; `kDirectiveBits` is new. SET V(R), the PLCW and the SPDU header already followed 1.5.3. CONFORMANCE row "Bit numbering of SPDUs and directives (1.5.3)"; ICD wire layout.
- E30 (Table 6-10): `macOnHailReceived` calls `coppStartSession` (FARM-P RE0, 7.3.1; FOP-P SE0 Initialize, 7.2.3.3 note 1, 7.2.3.1.1) for a half-duplex hail heard in S2 (project ruling PA7). `coppOnPlcw` (PA5) uses the same call. Full duplex (E3) is unchanged.
- Tests: `test_book_octets_set_phy`, `_set_control`, `_set_pl_ext`, `_set_vr_plcw_header` (hand-derived octets for every directive sent, SET V(R), the PLCW and the SPDU header), `test_half_hail_octets` now expects the book's 5 octets `04 21 80 21 82` (3.2.4.2.2, 3.2.4.4.2; the 2026-11-28-003 entry left it failing), `test_half_e30_starts_cop_p_session`, `test_half_e85_then_hail_starts_session`.

Wire change: both ends must run it. No version bump. No tag.

### 2026-11-28-003 | Grok Hamilton (Grok Bot) | behavior, API, wire

**Prox-1 SPDUs carry their header on the air, and every receiver reads the Format ID first.** Supported-API additions in `mac.h`: `nextSpdu`, `encodeType1Spdus`, `SpduView`, `SpduKind`, the SPDU header constants and `kMacSpduWireCap`. Rocket Chip root changelog 2026-11-28-002 has the integration (problem report R-38, audit PR-40, Duke 2026-11-28).

- `macCopySpdu` puts the queued directives behind a Type 1 SPDU header (211.0-B-6 3.2.4.2.2, 3.2.4.4.2, B1.1.2): bit 0 Format ID '0', bits 1-3 '000', bits 4-7 the length in octets; seven directives at most per SPDU. A hail, a COMM_CHANGE, the token and SET V(R) are one octet longer on the air. The PLCW (fixed SPDU) is unchanged.
- `coppReceiveV3` and `coppReceiveUslp` walk the P-frame data field with `nextSpdu`, Format ID (bit 0) first: a fixed SPDU with Type Identifier '0' goes to `coppOnPlcw`, SET V(R) is taken from Type 1 SPDUs, other SPDUs are skipped (3.2.4.3.1, 3.2.4.4.1). Before, `decodeSetVr` ran before `decodePlcw` on the first two octets, so a PLCW with Report Value 3 was read as SET V(R) (the far FARM-P took V(R) = 128 or more and FOP-P lost the acknowledgement). A cut-short fixed SPDU is a PLCW that does not match the format (7.2.3.3 note 5 a); an empty P-frame data field no longer reaches FOP-P as an invalid PLCW.
- Tests: `test_set_vr_on_air_round_trip` (`tests/unit/test_mac.cpp`), `test_plcw_on_air_every_report_value` (`tests/unit/test_copp.cpp`). `test_half_hail_octets` still expects the old 4-octet `macCopySpdu` output and fails (5 octets now); left for review, not changed.

Wire change: both ends must run it. No version bump. No tag.

### 2026-11-28-002 | Grok Hamilton (Grok Bot) | behavior, API

**COP-P: a PLCW that shows the far end started a new session starts one here too.** Supported-API addition: `coppOnPlcw(CoppEndpoint&, Plcw16 const&, bool)` in `copp.h`. Rocket Chip root changelog 2026-11-28-001 has the integration (project ruling PA5).

- `coppOnPlcw` (`src/ccsds/copp.cpp`), used by `coppReceiveV3`, `coppReceiveUslp` and `macOnPlcw`: when Synch_Timeout is 0 and no SET V(R) activity is running, a format-valid PLCW with N(R) < NN(R) (211.0-B-6 7.2.3.3 note 5 b) runs FARM-P RE0 (7.3.1) and FOP-P Initialize through SE7 (7.2.3.1.1), then goes to `fopPOnPlcw` as before. With Synch_Timeout 0 SE4 never comes (7.2.3.1.3), so without this the endpoint would never resynchronize after a far-end reboot. `tests/unit/test_mac.cpp`: `test_plcw_too_small_starts_new_session`, `test_plcw_too_small_retransmit_starts_new_session`, `test_plcw_keeps_counters_unless_too_small`.

### 2026-11-28-001 | Grok Hamilton (Grok Bot) | behavior, API

**Prox-1 half-duplex MAC: the hail value stays the boot default, and the token pass limit returns the PHY to it.** Supported-API change: a new `MacNotify` value. Rocket Chip root changelog 2026-11-27-010 has the integration.

- Rocket Chip `a1beaa83`: E68 (`macOnValidCommChange`, `src/ccsds/mac.cpp`) no longer copies the Comm Value Buffer into `MacSession::hail_cv`. The hail value is the one Hailing_Channel / Hailing_Data_Rate setting the consumer loads (`macLoadHailCommValue`). `tests/unit/test_mac.cpp` E68 test asserts `hail_cv` is unchanged.
- Maximum_Failed_Token_Passes reached in S50 (211.0-B-6 Annex C counts the E50 returns to S51): both limit branches (`halfExpiredS50`, `macTick`) go through one `onTokenPassLimit` and post the new `MacNotify::token_pass_limit`. Caller: Table 6-10 E83, to S80 (unchanged), the consumer reconfigures the transceiver to `hail_cv`. Responder: to S2 (unchanged), now named as a consumer's project addition (Rocket Chip PA4), with the same notify. The core still drives no PHY and takes no consumer types. Tests: `test_half_s50_token_fail_caller_full` and `test_half_s50_token_fail_responder_full` now expect the notify; new `test_half_s50_token_limit_unarmed_wait`, `test_half_s50_token_limit_one_below_no_notify`, `test_half_lost_partner_counts_to_limit`. Both roles also set Y := 0, clear `comm_change_sends` and clear the Comm Value Buffer at the limit (consumer ruling N9, as for the Comm_Change_Lifetime abort), so a COMM_CHANGE in flight does not leave a stale Y or buffer; new `test_half_s50_token_limit_resets_y_and_cvb` (caller and responder, Y = 2 and Y = 3).

No version bump. No tag.

Verified: `starcom.unit` PASS (MinGW g++); Rocket Chip host ctest (see the root changelog entry).

### 2026-10-31-001 | Grok Hamilton (Grok Bot) | audit

**Coding-standards audit and fixes, 2026-10-29 to 2026-10-31.**

- The audit found 42 FAIL rows in Section 1: 2 Tier 1 gate rows (clang-tidy config defects turned checks off and hid findings), 39 rule rows in the code, and D.8 (later regraded PASS).
- All fix steps are committed. Each plan step has its own commit. 39 of 39 steps are done.
- 7 rows still fail. All 7 are in the Rocket-Chip adapter `src/starcom_adapt/` and wait for the Rocket-Chip pass (step F4).
- Also open: the "Noted for later" list, and the rework of the JSF 130 and comment density rule text.

What each step did, its commits, and how it was verified: [`docs/audits/STARCOM_AUDIT_FIX_RECORD_2026-10-30_to_2026-10-31.md`](docs/audits/STARCOM_AUDIT_FIX_RECORD_2026-10-30_to_2026-10-31.md). Findings and dispositions: [`docs/audits/STARCOM_AUDIT_2026-10-29.md`](docs/audits/STARCOM_AUDIT_2026-10-29.md). No version bump. No tag.

Verified: final recount R3 (`docs/audits/CLANG_TIDY_R3_2026-10-31.md`); host ctest 1044/1044; Starcom tests 3/3 on MinGW and WSL; all 25 bench gates passed, vehicle 2/2 and station 3/3 (see the fix record).

### 2026-10-13-001 | Grok Hamilton (Grok Bot) | documentation

**SpaceWire work (preliminary placeholder).** New `starcom/spacewire/README.md`. It has ECSS-E-ST-50-12C Rev.1 references, prior-art cores with maturity and conformance rows, and open items. It is self-contained and can be removed. Moved `standards/starcom/` to `starcom/standards/` with `git mv`, and fixed the links. There is no dedicated SpaceWire changelog yet; this file records the SpaceWire work until one exists. No version bump. No tag.

Verified: documentation only, no library source in this change.

### 2026-10-04-002 | Grok 4.7 (Build CLI) | documentation

**Consumer guide in Simplified Technical English.** `docs/USER_GUIDE.md` now helps a reader who does not know CCSDS. The Version-3 / Version-4 choice is one example. That file uses ASD-STE100. The other documents do not. No version bump. No tag. The later standard is root `CHANGELOG.md` 2026-10-04-001 and `AGENT_WHITEBOARD.md` (LATER).

Verified: documentation only, no library source in this change.

### 2026-10-04-001 | Grok 4.7 (Build CLI) | documentation

**Unadopted hardware option.** `docs/DESIGN.md` note 2026-10-04. An AT86RF215 MR-FSK transceiver is one later candidate. It is not a selected radio. No version bump. No tag. No modem work.

Verified: documentation only, no library source in this change.

### 2026-10-03-001 | Grok 4.7 (Build CLI) | documentation

**Which Proximity-1 applies, by year.** `docs/DESIGN.md` note 2026-10-03. Shelf URLs for the 2026 pinks, 235.1-R-1, and LunaNet v5 are root `standards/starcom/README.md`. The 915 MHz regulatory lines are root `docs/hardware/HARDWARE.md`. No version bump. No tag. No modem work. Root `CHANGELOG.md` has no row for this sitting.

Verified: documentation only, no library source in this change.

### 2026-10-01-002 | Grok 4.7 (Build CLI) | feature

**Space Packet service primitives, not wired in yet.** `space_packet_service` is PACKET and OCTET_STRING request and indication, assembly, transfer, extraction, and reception (133.0-B-2). No Data Loss Indicator. `PACKET.request` copies the packet as formatted. Sequence flags `11` are the packet field, not 211.0-B-6 Table 3-4. It is not wired in yet because `byte_pump` (`src/starcom_adapt/byte_pump.cpp`), a self-implemented service already written in Rocket-Chip, still packs nav, command, and ACK and hands those frames to COP-P. No version bump. No tag.

The on-air count is root `CHANGELOG.md` 2026-10-01-003 (`1f23b35`).

Verified: `test_space_packet_service` 9/9 and host ctest 1010/1010.

### 2026-10-01-001 | Grok 4.7 (Build CLI) | documentation

**401, SatNOGS, and range telemetry are not 211.1.** `docs/DESIGN.md` note 2026-10-01. `docs/COVERAGE.md` points at it from the 211.1 header. No version bump. No tag. No modem work.

The umbilical circuit list and RCC 319 note are root `CHANGELOG.md` 2026-10-01-001 (`docs/hardware/HARDWARE.md`).

Verified: documentation only, no library source in this change.

### 2026-09-29-002 | Grok 4.7 (Build CLI) | bugfix

**Table 6-10 data-services rows.** `mac.cpp`: E38 sets persistence and does not reload Send_Duration. A pass token that is the first frame in S62 takes carrier lock, then E49. E42 does not count a failed pass. E50 does. `test_mac.cpp` follows those rows. No version bump. No tag.

RC listen windows, the station pass cadence, and the pad score are root `CHANGELOG.md` 2026-09-29-002 (`40b83fc`, `37acb21`).

Verified: host MAC tests in the `40b83fc` pre-commit suite.

### 2026-09-23-001 | Grok 4.7 (Build CLI) | documentation

**On-hand fabric figure is snickerdoodle one (~17.6k LUT).** `docs/DESIGN.md` and `AGENT_WHITEBOARD.md` had been counting ~53k LUT. Encode stays the small job. LDPC decode stays Pi/GCS software. No version bump. No tag.

RC hardware inventory is root `CHANGELOG.md` 2026-09-23-001.

Verified: docs only, no firmware path in this tree.

### 2026-09-21-001 | Grok 4.6 (Build CLI) | bugfix

**Responder reconnect hail while active.** `macOnHailReceived`: half-duplex responder in data-services goes S2 then E30 (211.0 table 6-12 E82/E85, table 6-10 E30). Test `test_half_rehail_while_active`. No version bump. No tag.

RC adapter (same-catalog hail vs E69) is root `CHANGELOG.md` 2026-09-21-001.

Verified: `starcom.unit`.

### 2026-09-18-002 | Grok 4.6 (Build CLI) | documentation

**Half-duplex MIB is consumer-owned.** USER_GUIDE + GLOSSARY: `Send_Duration` / `Receive_Duration` / E39 token are book; N and wait-vs-RX Hz are not Starcom defaults. Rocket-Chip example table labeled **not universal**. RC product numbers: root `CHANGELOG.md` 2026-09-18-002 / `src/starcom_adapt/README.md`. No version bump. No tag.

Verified: docs only, no firmware path in this tree.

### 2026-09-18-001 | Grok 4.6 (Build CLI) | bugfix

**Half-duplex MAC/COP-P: E38, E83 role, `coppReset`.** Table 6-12 E38 keeps S50 (reload `Send_Duration`) while `NEED_PLCW` is set; PERSISTENCE only after the PLCW. E83 reconnect hail is caller-only; responder failed-token returns S2. `coppReset` is SE0/RE0 (re-init FOP/FARM, keep SCIDs). Tests: `test_half_e83_responder_listens`, E38 keep-send in `test_half_token_octets`. No version bump. No tag.

RC pad ARM/DISARM ACK and PHY/AO wiring are root `CHANGELOG.md` 2026-09-18-001 (`f79f7dc`), not this row.

Verified: `starcom.unit` / host MAC tests; desk ACK is the root entry.

### 2026-09-17-002 | Grok 4.6 (Build CLI) | bugfix

**`macTickPlcw` arms `plcw_left` from the MIB interval.** `applyTable66` left `plcw_left` at 0 so the repeat timer never fired. Host `test_plcw_repeat_arms`. No version bump. No tag.

Verified: `starcom.unit` / host MAC tests; RC consumer classify is the root changelog.

### 2026-09-17-001 | Grok 4.6 (Build CLI) | documentation

**Whiteboard: Starcom-owned leftovers live here.** Moved from RC `AGENT_WHITEBOARD.md`: FSK bitstream bearer, station readiness bit on air, SDLS 355.0. Hail / SET OTA / CFDP / FPGA PHY already on this board. RC air is always COP-P (no dual-build flag). Living consumer docs no longer say default-OFF / STOP-GAP air. No version bump. No tag.

Verified: docs only, no firmware path, no HW reseat required.

### 2026-09-11-001 | Grok 4.6 (Build CLI) | documentation

**Blue Book clause coverage ledger.** New living `docs/COVERAGE.md`: section-grain walk of the eight shelf books (status, CONFORMANCE claim, test pointer, neighbors). 211.2 PICS Idle (item 2, M) is 0 in the core; 211.0 timing / segment reassembly / Type-1 SPDUs other than SET V(R) are M-not-in-core; 232.1 is not “§5 Full” (E30–E34 / E41–E46 still 0); two SET V(R)s (Prox-1 B1.5 vs COP-1 BC) are cross-linked. CONFORMANCE stays the published tick. Agent recipe in COVERAGE + WORKING_HERE Dos/Don’ts (no PDF graphify ingest; no CONFORMANCE retcon). Pointers from README, ICD, SAD, glossary, `src/ccsds/README.md`. No version bump. No tag.

Verified: docs only, no firmware path, no HW reseat required.

### 2026-09-03-001 | Grok 4.6 (Build CLI) | hardware, documentation

**Two-board ON Pass A pre-soak: A1/A2 scored; A3–A5 blocked on station image.** Consumer `ROCKETCHIP_USE_STARCOM=ON`, 45 B nav SDU, desk Class A, 2 dBm. A1: COP-P lock, CRC 0, ~4.6 Hz, ARM leftover FAIL (seq-nav+PLCW TX-busy, paper ~82% of 200 ms). A2 10 Hz FAIL as expected. Live Jam still `flight-2f7096d` SET pwr=20 vs vehicle 2 dBm; SET ±6 dB gate + no leftover → PHY stayed BW125. 2 dBm station UF2 built, not flashed. Dual-board picotool targeting parked (owner: solved months ago; flash with the other board unplugged). Resume: `logs/soak/2026-09-03_HANDOFF.md`. Completed A/B scores are RC `docs/RADIO_SOAK_PASS_AB_2026-09-03.md` (root CHANGELOG `2026-09-03-002`). Verified: COM5 CFG BW=125/5/2 dBm RegVersion 0x12 Hardware 13/13; COM7 banner `flight-2f7096d`; no new Starcom library code in this row.

### 2026-09-02-001 | Grok 4.6 (Build CLI) | documentation, tooling, architecture

**One Starcom tree + PICS catch-up + no library deviation.** Worktree `C:\Users\pow-w\Documents\starcom_dev` (`grok/sc-dev`). PICS levels 0 / Best effort / Full in CONFORMANCE; FSK bitstream is a future Best-effort bearer, not 211.1. House identifiers follow NASA F´ / cFS practice (C++ tokens are house camelBack; Blue Book names stay in comments). No Starcom row in `ACCEPTED_STANDARDS_DEVIATIONS.md`. `Error` enumerators and JSF 151 names remain open on this tree. Starcom-owned clang-tidy + Grey report under `docs/audits/`. FPGA hub already on `main`. No version bump. No tag.

Verified: documentation + tidy tooling, no firmware path, no HW reseat required.

### 2026-08-28-003 | Grok 4.6 (Build CLI) | architecture, bugfix, documentation

**Starcom wrap through IVP 25.** MCU: COP encode scratch in BSS; `fop1Init`/`fopPInit` memset in place; GNU `-Wstack-usage=1024`. IVP 24: WSL ASan+UBSan, book-max fuzz, measured size. IVP 10 remainder: FOP-1 Resume/setup/LLIF, TT=1 suspend (232.1 Table 5-1). Sent copies off 256-FSN tables (`CoppEndpoint` 19544→10136). Consumer `docs/USER_GUIDE.md`. Product **`0.2.25`** (owner: `0.2.N`, N = increment), EXTRA empty, tag `starcom-v0.2.25`. FPGA PHY/decode still held; CFDP wanted, not 0–25. No SC-NNN.

Verified: pure-software change, `starcom.unit` PASS, no HW reseat required.

### 2026-08-28-002 | Grok 4.6 (Build CLI) | bugfix

**`copp_init` / `cop1_init` memset in place.** `e = CoppEndpoint{}` (and the COP-1 twin) compiled to an ~18 KiB stack temporary; Pico Core 0 stack is 4 KiB (`PICO_STACK_SIZE=0x1000`). First ON UF2 reset-looped at `AO_Telemetry_start`. `payload_by_fsn` / `payload_by_ns` stay in BSS. Product still `0.19.0-dev`. No tag. No SC-NNN.

RC Pico+AO (21) and COP-P air path (22) are the consumer sitting — log them in the repo-root `CHANGELOG.md` `2026-08-28-002`, not here. Branch `grok/sc-dev` (`1090959`).

Verified: `StarcomBytePump` + `CmdSdu` host tests PASS; vehicle ON after the fix `Air: starcom-prep`, `bench_sim` 2/2 PASS on COM5. Detail of the RC wiring is the root entry.

### 2026-08-28-001 | Grok Hamilton (Grok Bot) | feature

**IVP 13–19 cut.** Product `0.19.0-dev`. Full 211.0 §6 MAC + SET V(R) (13). V-3 DFC 11 user-defined octets, not bitstream (14). Host file replay + UDP; sockets only on `Starcom::adapters_host` (15). Generic SPI/GPIO `BusOps`, host fake bus, no Pico/RFM in the core (16). PIO bit pipe, not 211.1 (17). PHY adapter tiers; uncoded host path; `PhyTier::compliant` not offered (18). Conv K=7 r=1/2 with G2 inversion + LDPC (2048,1024) encode, CSM `0347 76C7 2728 95B0`, codeword-only randomize; decode later GCS/Pi (19). Next is increment 20 (RC host `add_subdirectory`). FPGA/decode hold is on `AGENT_WHITEBOARD.md` (Forgix first, then Snickerdoodle). No merge to main. No tag. No SC-NNN. Detail: `STATUS.md`, `docs/IVP.md`.

Verified: pure-software change, `starcom.unit` 1/1 PASS, host ctest 862/862 PASS, no HW reseat required.

### 2026-08-27-003 | Grok 4.6 (Build CLI) | feature, architecture

**Sans-I/O data-link core cut (IVP 0–12).** Product `0.12.0-dev`. Codecs: Annex C CRC-32, PLTU, V-3, Space Packet, PLCW, CLCW, USLP (truncated / Insert / FECF), COP-P (incl. `copp_init_uslp`), COP-1 subset (FARM-1 + FOP-1 S4/S5). Host loopback + `RadioPort`. `repeat_pltu`, `hunt_pltu`, caller-owned `PltuRepeatQ`. Versioning SSOT (`STARCOM_VERSION`; same scheme as RC 2026-08-26; humans edit that file only; CMake writes `generated/starcom/version.hpp`; git is the live discriminant; incubating tags `starcom-v*`). Starcom-only graph snapshot in `starcom/graphify-out/` (query `--graph starcom/graphify-out/graph.json`; repo-root graph still excludes this tree). Prefix smoke + `STARCOM_SANITIZE` option (not run — this MinGW has no libasan). Consumer map: `docs/integration/CONSUMERS.md`. CFDP (727.0) is wanted post-mission offload, not 0–25. Next is increment 13 — owner §6 pick; do not stub the unchosen cut. No RC `add_subdirectory`. No tag. No SC-NNN. Detail: `STATUS.md`, `docs/IVP.md`, `VERSIONING.md`.

Verified: pure-software change, `starcom.unit` 1/1 PASS, host ctest 862/862 PASS, no HW reseat required.

### 2026-08-27-002 | Grok 4.6 (Build CLI) | documentation

**Docs cut before first codec.** Glossary with Blue Book section cites; README key-concept table. IVP work sequence is the increment numbers; Purpose / Methods / Closed are plan parts, not steps to run first. T/A/R/I from ECSS-E-ST-10-02; T is default; not all four on every increment. ICD codec handshake locked (`crc32`, `decode_pltu`, `encode_pltu`). Public docs state what the system is; hung-up corrections live on WORKING_HERE / `starcom/AGENT_WHITEBOARD.md`. Repeater walked back from the increment-0+1 lock in 2026-08-27-001 — early RC capability after codecs, grade still open. PIO/FPGA called out as later port seams. Blue Books 232.0-B-4, 232.1-B-2, 732.1-B-3 on the shelf. No library code in this commit.

Verified: documentation only, no firmware path, no HW reseat required.

### 2026-08-27-001 | Grok 4.6 (Build CLI) | documentation, architecture

**PLTU repeater locked into MVP; buffered grade deferred.** Bent-pipe: ASM + CRC-32, bit-exact octets out, V-3 FSN dedup — one unit, dual-use board or pole/aerostat. Not COP-P, not Space Packet parse, not a Prox-1/long-haul gateway. Buffered repeater (caller-owned queue; 133.0 §2.4 storage/forwarding; RC relay profile may use PSRAM instead of IMU RAM) is deferred, not DTN. Half-duplex TX-ready stays with the consumer. Living map: CONFORMANCE, SAD, ICD, IVP, STATUS, WORKING_HERE, DESIGN note. No library code. Verified: docs only, no firmware path, no HW reseat required.

### 2026-08-25-002 | Grok Hamilton (Grok Bot) | documentation, architecture

**Starcom docs cut + living IVP.** SAD, ICD, CONFORMANCE, identity README, folder READMEs, DESIGN pointer (D-4 closed as PLTU wraps V-3 XOR USLP). IVP at `docs/IVP.md` (IEEE 1012 + ECSS methods; Closed log IDs when gates pass, not a projected SC-01 list). Next: first codec, CMake with it. No library code. Detail: `docs/IVP.md`, `STATUS.md`.

### 2026-08-25-001 | Grok Researcher (Grok Bot) | documentation

Collected public CCSDS Blue Books and NASA/ESA/GSFC FPGA handbooks under `../../standards/starcom/` (index README). DESIGN.md gained a 2026-08-25 note on layered Prox-1 compliance, T8/LDPC, and Pluto-as-lab-PHY. Identity README / architecture map still pending. No CMake or core code this sitting.

### 2026-08-21-001 | Grok Researcher (Grok Bot) | documentation, architecture

Named the stack-vs-library distinction in `docs/DESIGN.md` (dated note) and `docs/WORKING_HERE.md`. Starcom = stack; core = sans-I/O library; ports are first-party; RC is integration. Detail lives in the DESIGN note, not here.

### 2026-06-22-001 | Grok | docs, starcom

**Condensation of all CCSDS preliminary documents.** Produced canonical `docs/DESIGN.md` replacing placeholder. Includes: full agreement/conflict/gaps table (sourced from comparison.md Entries 1/2 + design_record), §0 scope (lifted), D-1..D-5 decisions with adjudications, FOP-1/FARM-1 state tables, PLCW 16-bit 7-field layout, USLP/V-3 notes, sans-I/O + conformance + PHY tiers, unique Grok PIO prior-art + <50km data, Claude bit tables + FCC/Part97, generator test idea, "architecturally complete + feature-incremental", MIB, no-heap gates, etc. Zero substantive loss — all load-bearing items attributed back to sources. Finalized with modern naming convention (skip archaic I-prefix), added explicit pointer to detailed Claude council Round 2 verdict in design_record_claude.md for D-2 sans-I/O. Merged feat branch to main. Work only on feat/condense-starcom-ccsds-prelim-20260622. Historical docs untouched. Updated `docs/README.md`, `STATUS.md`, manifests, scripts + this entry. Verified: pure-software change, host ctest 857/857. (starcom/docs/DESIGN.md, starcom/docs/README.md, starcom/STATUS.md, starcom/CHANGELOG.md)

### Added
- `starcom/` incubation folder: scaffold placeholders (`include/`, `src/ccsds/`, `adapters/`, `tests/`, `examples/`, `cmake/`), `docs/WORKING_HERE.md` (dos/don'ts), tracking placeholders (`STATUS.md`, `VERSIONING.md`, `CONTRIBUTING.md`, `LICENSE`, `docs/DESIGN.md`).

### Changed
- Six pre-existing research/design documents relocated from `docs/research/` to `starcom/docs/` **without content edits** (renamed on move; internal cross-references still cite original `docs/research/STARCOM_*` paths). Mapping: `docs/README.md`.

### Documentation
- Added `docs/DATA_PRESERVATION_MANIFEST.md` (new) and `docs/scripts/capture_condensation_evidence.ps1` (new) to produce clean UTF8 no-BOM evidence files and mechanically validate no substantive loss (per strategy to satisfy verif plan and acceptance #3). No historical docs edited. (starcom/docs/DATA_PRESERVATION_MANIFEST.md, starcom/docs/scripts/capture_condensation_evidence.ps1, starcom/CHANGELOG.md)