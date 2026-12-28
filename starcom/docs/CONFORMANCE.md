# Starcom conformance claims

**Status:** Living (commit `2daebbb0`, `2026-12-17`). Master summary roll-up: [`PICS.md`](PICS.md). Each row below is a scope claim mapped to PICS items (or an explicit non-tick). No external third-party conformance statement has been signed. No JPL User Terminal table. Issue numbers were checked against ccsds.org on 2026-10-01 (see [References](#references-and-issue-numbers)).

## Levels

CCSDS conformance is per book and per option (the PICS in Annex A of each Blue Book), not all-or-nothing of every clause. Cross-support is among matching profiles. Tick what you built. That matching-PICS reading is what Starcom means by “universal compatibility” — not every radio, and not every clause.

| Level | Means | PICS |
|-------|--------|------|
| **0** | Not implemented / out of scope. | No tick. |
| **Best effort** | A non-conformant approximation (COTS bearer, PIO bit pipe, LoRa, FSK continuous, serial FHSS). Labeled. Useful. | **Not a tick.** Still non-compliant for that book. |
| **Partial** | Part of the named book/option is implemented and tested (codec or encode side only, or a subset of procedures). The row says which part. | Not a tick for the whole book/option. Individual PICS items may be Y. |
| **Full** | Mandatory items for the scope named in the row are implemented and tested. Optional items ticked only if built. This is a scope claim, not formal compliance. | Maps to PICS items; not a signed PICS. |

**Rule of thumb** (not a hard red line): pursue Best effort only when it advances product performance or features, especially if the work later transfers to Full. Do not add it just to have it. Radio Best-effort on Rocket-Chip often stays RC-specific (pins, AO); keep those out of `starcom::ccsds`.

Honesty: a PIO bit pipe, RFM95 LoRa, bit-bang, or wrapping 211.2 inside LoRa packets is not 211.1 residual-carrier Bi-Phase-L PM. Wrapping 211.2 in LoRa does not buy dB (packet erasures). Code `PhyTier` maps `none` → 0, `best_effort` → Best effort, `compliant` → Full. Full 211.1 (`PhyTier::compliant`) is not offered.

Book cites here are pointers. The Blue Book is the claim; this table is the index. Clause-level walk (implemented vs unread, plus neighbors): [`COVERAGE.md`](COVERAGE.md). That file does not publish a tick.

**What a PICS is.** In each Proximity-1 book, Annex A is the PICS proforma (Protocol Implementation Conformance Statement, normative). Annex A is a requirements list with a blank support column. An implementation's completed list is its PICS (211.0-B-6, 211.1-B-4 and 211.2-B-3, §A1.1). The tables below index Starcom's claims against these lists, with a test pointer for each row. They are not yet a completed PICS.

§A1.1 gives four uses for a PICS:
- The implementer uses it as a checklist, so that no requirement is missed.
- A supplier or buyer uses it to see what the implementation can do.
- A user uses it as a first check that two implementations can work together. The book notes that a PICS cannot guarantee this, but incompatible PICSes can predict a failure.
- A tester uses it to select the tests for a conformance claim.

*Provenance (2026-12-17): the PICS intro above was written 2026-12-03 in commit `cb854deb` on branch `grok/sc-dev`, merged into `CONFORMANCE.md` on 2026-12-11, and superseded at executive summary level by the Master PICS roll-up [`PICS.md`](PICS.md) in Stage 5.*

This table reports what the code on main does now. A push that makes a row untrue updates that row in the same push. Each PICS section has a "Checked against the code at" line with the commit and date of its last full check (211.0-B-6 Annex A, A2.1.1 and A2.1.2). A commit named in a row shows where the behavior came from. A row is not a requirement. The requirement is the book clause the row cites. If the code and the book differ, the book is correct, and the status records how the project handles the difference:

- **Accepted deviation:** the user accepted the difference, and the row gives the reason. For a mandatory item, this is what the book calls an exception (A1.3): on that item the implementation does not conform (note under A2.1.4).
- **Gap:** a difference that is found but not yet fixed or accepted. The row says what is missing and, when a plan step covers it, names that step. For a mandatory item, a gap is also an exception: on that item the implementation does not conform.

A row that describes a difference does not approve it. The intent of Starcom's implementation of the CCSDS books is to have as few deviations as possible. `CODING_STANDARDS.md` also uses "accepted deviation", with different logic. There it means a justified break of a project rule. Here it means a recorded nonconformance to a CCSDS book.

The status column uses the [Starcom column states](#starcom-column-states) list.

Rows that still say `Stated deviation`, `Open (bench)` or `Not an IVP number yet` have not been sorted into these yet.

| Claim | Book | Level | Status | Notes |
|-------|------|-------|--------|--------|
| PLTU: ASM `FAF320` + transfer frame + CRC-32 + Idle `352EF853` | 211.2-B-3 Fig 3-1, §3.3 | Full | Supported (Stage 1A `774666ad`) | Continuous C&S stream (`CsTxStream` / `CsRxSync`, `test_cs_stream.cpp`, `test_pltu.cpp`). Generates `0x352EF853` PN idle during acquisition, inter-frame gaps, and tail (`N5-1` deviation closed). Hunt implements `211.2 §3.6` with rewind-to-`ASM+1` and `255`/`2048` B per-modem frame limits. Live on RF Stages 2–4. |
| PLTU repeater (bent-pipe and/or buffered) | Not a Blue Book product. Related: 211.2-B-3 C&S check; 133.0-B-2 §2.4 (subnetwork storage/forwarding assumed, not an SPP procedure) | — | In scope (IVP 7 bent-pipe; 12 buffered) | `repeatPltu` / `enqueuePltu` / `dequeuePltu` (`tests/unit/test_pltu.cpp`). Caller-owned queue. No COP on this path. |
| Version-3 transfer frame | 211.0-B-6 Fig 3-2 | Full | In scope (MVP) | First insides of PLTU. 5-octet header, 2 KiB cap. Tests: `tests/unit/test_v3.cpp`. |
| User Defined Data (V-3 DFC `11`) | 211.0-B-6 §2.2.2.3, §3.2.3.5, Table 3-1 | Full | In scope (IVP 14) | Opaque octets, no reassembly. `encodeV3UserDefined` / `coppSubmitUserDefined` (`tests/unit/test_user_defined.cpp`). Explicitly not Annex F (Odyssey Unreliable Bitstream is not the library default). No SC-NNN. |
| Version-4 / USLP transfer frame in the same PLTU | 732.1-B-3 Fig 4-1 | Full | In scope (MVP + IVP 9 remainder) | Non-truncated + truncated (annex D) + Insert Zone + FECF Annex B (`tests/unit/test_uslp.cpp`). Not nested in the V-3 data field. No SC-NNN. |
| Space Packet PDU codec + service layer | 133.0-B-2 Fig 4-1 / 4-2, §3, §4.2, §4.3 | Full (implemented, unit-tested, integrated in Rocket Chip) | In scope (MVP; integrated in Step 4.2 `6a670582` / Step 4.4a `72ee022e`) | 6-octet primary header + optional secondary header + user data. Service layer `src/ccsds/space_packet_service.cpp` (`SpacePacketEndpoint<MaxPaths>`, Packet and Octet String services, Assembly / Transfer / Extraction / Reception) is unit-tested in `test/test_space_packet_service.cpp` and integrated in Rocket Chip (`src/starcom_adapt/prox_link_session.cpp`, `SpacePacketEndpoint<4>`, closing `T1-F`; `byte_pump.cpp` deleted in Step 4.2 `6a670582`). Rocket Chip keeps independent per-APID modulo-16384 sequence counts (`0x001` NavTm, `0x003` CmdTc, `0x006` CmdAck; `kLinkSeqLanes = 4`, Step 4.4a `72ee022e`) and resyncs `rx_expect` on peer-reboot backward jumps without wrap loss (`d5366356`, §4.1.3.4.3.4). Idle-packet secondary-header flag is forced to `0` on encode (`space_packet.cpp:66-67`, `StarcomBytePump.IdleApidSecondaryHeaderFlagClear`). Not a Starcom product name. Annex A table below (see the Annex A section). Tests: `tests/unit/test_space_packet.cpp`, `test/test_space_packet_service.cpp`, `test/test_rc_sdu_codecs.cpp`. |
| PLCW 16-bit SPDU field codec | 211.0-B-6 §3.2.4.3.2.1.1 | Full | In scope (MVP codecs) | Pack/unpack only. Not the ARQ. Distinct from CLCW. No generic OCF. Tests: `tests/unit/test_ocf.cpp`. |
| CLCW 32-bit field codec | 232.0-B-4 §4.2.1 | Full | In scope (MVP codecs) | Pack/unpack only. Lives in a USLP OCF later; still a pure codec now. Tests: `tests/unit/test_ocf.cpp`. |
| COP-P procedures (FOP-P / FARM-P) | 211.0-B-6 §7, §8 | Partial (211.0-B-6 `DLL-39, 40, 46, 125, 131, 133, 140, 141, 142` Supported) | In scope (MVP + Track P1/P2 `dfadc678`, `2daebbb0`) | Tables + `CoppEndpoint` / `coppInitUslp` (`tests/unit/test_copp.cpp`). Direct `CoppRxSink` delivery (`DLL-140`), dynamic `Maximum_Frame_Length` (`DLL-167`), separate TX/RX notices and queues (`DLL-39, 40, 46, 141, 142`), and multi-SPDU P-frames (`DLL-114`) are unit-tested and active on `main`. Remaining I/O segmentation gap: `DFC 01` (`DLL-37, 38, 41..44`). |
| COP-1 procedures (FOP-1 / FARM-1) | 232.1-B-2 | Full (implemented options) | In scope (MVP + IVP 10 Table 5-1 remainder) | FARM-1 Table 6-1 + FOP-1 E23/S4/S5/E29 + Resume E30–E34, E35–E39, LLIF E42 (`tests/unit/test_cop1.cpp`). LLIF E41, E43–E46 implemented (`src/ccsds/cop1.cpp` fop1Ad/Bc/BdAccept/Reject), not tested. Not TC 232.0-B-4 frames. No SC-NNN. |
| Prox-1 session / MAC / hailing | 211.0-B-6 §5, §6 | Partial (`182/196` DLL items Supported; Track P1/P2 complete) | In scope (IVP 13 + Stage 1A + Track P1/P2 `2daebbb0`) | Full `§6` MAC state machine + `§5` Timing Services + Type 2 TIME DISTRIBUTION SPDU (`dfadc678`) + source validation (`RECEIVING_SCID_BUFFER`, `RECEIVING_PCID_BUFFER`, `Test_Source`, `INVALID FRAME SOURCE` in `2daebbb0`) + MIB timers (`DLL-131, 156, 160, 176, 177, 179`) + Annex B `§B1.2.6` rate codes (`Stage 3a 44f5b80f`). Remaining MAC core gaps: `DLL-169` (`Persistence_Wait_Time` full-duplex `E15` untested) and `DLL-187` (Annex D `#2` push notify). |
| Host UDP / file replay | — | Best effort (bearer) | In scope (IVP 15) | Port, no Blue Book claim. `replayPltuFile` / `udp_*` in `starcom::adapters`. No sockets in the core (`tests/unit/test_host_io.cpp`). No SC-NNN. |
| Generic SPI/GPIO radio port | — | Best effort (bearer) | In scope (IVP 16) | Port, no Blue Book claim, not 211.1. `BusOps` + `radio_bus_shift_*` (`tests/unit/test_radio_bus.cpp`). No Pico SDK in `include/starcom`. RFM95W/LoRa is a later ISM adapter, not this row. No SC-NNN. |
| PIO PLTU symbol pipe | — | Best effort (bearer) | In scope (IVP 17) | Port, no Blue Book PHY claim. `pioShiftOut` / `pioShiftIn` (`tests/unit/test_pio_port.cpp`). Same 0+1 PLTU octets. Not 211.1 PM. No `hardware/pio.h` in `include/starcom`. No SC-NNN. |
| Convolutional or LDPC coding | 211.2-B-3 §3.4.3–3.4.5 → 131.0-B-6 §4.3 / §8.4, §9.3.4; 231.0-B-4 §6.2 | Full (encode + decode, all three `O.1` modes `3, 4, 5`) | In scope (Stage 1A `774666ad` + Stage 4b `bd023a04`, `0a729a26`) | `211.2-B-3 Annex A A2.2` items 3 (uncoded), 4 (`K=7, r=1/2` conv with `G2` inversion -> max identical-symbol run `14 < 16` + batched SIMD Viterbi decode), and 5 (`LDPC(2048,1024)` + 255-bit randomizer + 64-bit CSM `034776C7272895B0` + zero-heap min-sum decode). Verified in `tests/unit/test_coding.cpp` (`16` tests), `test_cs_stream.cpp`, and live two-board RF `scripts/stage4b_fec_bench.py` (`0` frame/CRC errors, [`2026-12-17_fsk-stage4b-fec-bench.md`](../../docs/reports/2026-12-17_fsk-stage4b-fec-bench.md)). |
| Long-haul TM C&S (131.0 ASM / FECF path) | 131.0-B-6 | 0 | Out of scope for this MVP | Different coding sublayer than PLTU. |
| 211.1-B-4 Physical Layer | 211.1-B-4 | 0 | Out of scope as a blanket claim (IVP 18 tiers) | `PhyDecl` exists (`tests/unit/test_phy.cpp`). Uncoded host path for none / best_effort. `compliant` (Full) not offered. No Electra/UT product claim. No SC-NNN. |
| FSK continuous bitstream bearer (`SX1276` + `PIO1`) | 211.2-B-3 C&S, 211.1-B-4 `6.1/6.2` (`8` rates) | Best effort (`211.1` PHY: `902–928 MHz`, FSK vs Bi-Phase-L PM) | Live on `main` (Stages 1A–4b, `2daebbb0`) | Clean-slate `sx1276_fsk` + `PIO1` DMA (`DIO1 DCLK` / `DIO2 DATA`) + `PIO2 SM3` RF kill (`pio/rf_tx_kill.pio`). Runs all `8` discrete CCSDS coded rates `2..256 ksym/s` (`211.1-B-4 Note 4`), uncoded / Conv `K=7` / LDPC `(2048,1024)` + CSM, and CUC TAI time sync. Verified live two-board on bench (`scripts/stage3_fsk_bench.py`, `stage4a_time_bench.py`, `stage4b_fec_bench.py`). Outdoor `T1`/`T9` RHCP walk remains open for field day. |
| JPL User Terminal / Electra interop as a product claim | — | 0 | Out of scope | Prox-1 V-3 is the interop *frame*, not a UT claim. |
| Mixed V-3 and V-4 on one PLTU stream | 211.2-B-3 §3.2.4 | 0 | Out of scope | Forbidden by the book. |
| F' as a Starcom dependency | — | 0 | Out of scope | Integration target only (Grok §10). |
| CFDP file delivery (post-mission data offload) | 727.0-B-5 | Class 1 + Closure (§4.6.3) & Class 2 Acknowledged (§4.6.4, §4.7, §4.10) | Supported (USB Class 1 + Proximity-1 RF Class 2) | Zero-heap (`--wrap=malloc`), sans-I/O `starcom::cfdp` (`include/starcom/cfdp/{checksum,pdu,entity}.h`, `src/cfdp/{checksum,pdu,entity,class2}.cpp`): Issue 5 Version `001`, Table 5-8 ACK (`0000`/`0001` subtype), Tables 5-10/5-11 NAK + Segment Requests, Table 5-9 `0x40` closure-requested bit, mandatory PDU CRC-16 (`CFDP-1S-06`), Modular + Null checksum (`CFDP-1S-25`), Finished PDU (`Table 5-7`), Filestore Request `DeleteFile` (`Tables 5-15..5-18`), `APID 0x01F` USB (`cfdp_usb_offload.{h,cpp}`) + Proximity-1 RF (`cfdp_rf_offload.{h,cpp}` + Station transparent USB relay). Full Annex A proforma in [`CFDP_PICS.md`](CFDP_PICS.md). Tests: `starcom/tests/unit/test_cfdp.cpp`, `test/test_cfdp_usb_offload.cpp`, `test/test_cfdp_rf_offload.cpp`, `scripts/test_cfdp_offload.py`. |
| Timing services and time tag | 211.0-B-6 §5, §4.2.4, §3.2.4.4.3, Annex B2; 211.2-B-3 §3.5.6, §3.6.8 | Full (`DLL-30..32, 52..64, 98, 189` + `211.2` Item `6`) | Supported (Track P2 `dfadc678` + Stage 4a `da86975a`, `265258ee`) | Core provides `SENT_TIME_BUFFER`, `RECEIVE_TIME_BUFFER`, Type 2 TIME DISTRIBUTION SPDU codec, `SET CONTROL` Time Sample trigger, and `MacNotify::time_distribution_rx` (`test_mac.cpp::test_section5_time_buffers_and_distribution`). Rocket-Chip integrates `PIO1` ASM trailing-bit timestamps + calibrated `fsk_time_cal.h` offsets + GPS/TAI CUC correlation (`ao_telemetry.cpp`), verified `< 1 ms` live (`11/11` PASS in `scripts/stage4a_time_bench.py`, `-154..+163 us`). |
| C&S Idle / Acquisition / Tail sequence | 211.2-B-3 §3.3.2–3.3.5, §3.5.3 | Full (`DLL-150, 183` + `211.2` Item `2`) | Supported (Stage 1A `774666ad`) | `CsTxStream` generates `0x352EF853` PN idle sequence across carrier/acquisition, inter-frame, and tail phases (`tests/unit/test_cs_stream.cpp`). |
| ChannelAccess service primitives | 211.2-B-3 Annex B | 0 | Supported | 211.2 Annex B is normative, but B1: "The way in which a specific implementation makes this information available is not constrained by this specification." I/O-free core API (encode / decode / hunt) per DESIGN.md (F-3). The encode / decode / hunt API is the project's reading of B1: the book does not constrain how that information is made available. |
| I/O sublayer and segment reassembly | 211.0-B-6 §4.4, §8 (`DLL-37–51, 141, 142, 167`) | Partial (`DLL-39, 40, 45..51, 141, 142, 167` Supported; `DLL-37, 38, 41..44` Gap) | Gap on segmentation (`DFC 01` unused) | Stage 1A (`774666ad`) closed dynamic `Maximum_Frame_Length` (`248 B` LoRa / `2048 B` FSK). Track P2 (`dfadc678`) closed `exp_radiated` / `seq_transferred` notices (`DLL-39, 40, 141`) and separate `exp`/`seq` RX queues + port routing (`DLL-46, 142`; `test_copp_send_notices_and_separate_rx_queues`). No segmentation/reassembly code (`DFC 01` unused). |
| Receive-side source validation | 211.0-B-6 `6.2.3.7, 6.2.3.9, 6.2.3.10, 6.2.4.2, 6.3.3.1.7, 6.6.1.2, 6.7.2, Annex D #3` | Full (`DLL-75, 77, 78, 85, 92, 108, 113, 165, 173, 174, 184, 188`) | Supported (Track P1 `2daebbb0`) | Closed `F-4..F-6`: `MacMib::{remote_scid, remote_pcid, test_source}`, `RECEIVING_SCID_BUFFER`, `RECEIVING_PCID_BUFFER`, `SET RECEIVING SCID BUFFER`, `macValidateRxFrame`, and `MacNotify::invalid_frame_source`. Verified in `test_mac.cpp::test_track_p1_source_and_frame_validation`, `test_copp.cpp::test_track_p1_wrong_scid_and_multi_spdu_pframe`, and `prox_link_session.cpp`. |
| COMM_CHANGE timers | 211.0-B-6 `6.2.4.7, 6.2.4.10, 4.2.2.5.4–4.2.2.5.5` | Full (`DLL-153, 156`) | Supported (Track P2 `dfadc678` closed `DLL-156`) | Closed `F-7`: `Comm_Change_Waiting_Period` (`DLL-156`, `6.2.4.7`) implemented and verified in `test_mac.cpp::test_comm_change_waiting_period_dll156`. `Comm_Change_Lifetime` (`DLL-153`) sets `kCommChangeLifetime = 1` repeat (`comm_change_lifetime + 1 < maximum_failed_token_passes`). |
| COMM_CHANGE split RX/TX (half duplex) | 211.0-B-6 Table 6-11 E62–E69 | Best effort | Supported (closed in Step 1b `e7c49ed7` / Step 2b `b8c6eea3`; W7 echo removed; closes X30, R-37, R-71, R-74) | **Book method:** Table 6-11 `E64` applies RX (`pending_rx` at caller `S50` entry), `E69` applies TX and RX on the responder (`S60`/`S61`), and `E68` applies TX on the caller when a valid frame arrives on the new preset in `S60`/`S61`. **Previous workaround removed:** the temporary `COMM_CHANGE echo` (`Y=2` responder echo + caller `hop_wait` filter, `W7` / `X30`) is deleted. Both `AO_Radio` (`src/active_objects/ao_radio.cpp`) and `sx1276_{fsk,lora}` (`rx_set` / `tx_set`) apply split RX/TX presets natively across all `8` FSK rates and LoRa presets (`rfm95w` retired in Stage 2b `99438dab`). Tests: `test_mac.cpp::test_half_comm_change_ok`, `test_half_comm_change_split_rx_tx_no_echo`, `StarcomCommChange.*`, `scripts/stage3_fsk_bench.py`. |
| CARRIER_LOSS_TIMER (half duplex) | 211.0-B-6 §6.2.4.6, §6.3.1.3.2–§6.3.1.3.3, Table 6-10 E85, E48, Annex D #9 (DLL-194) | Best effort | Supported (closed by W5 `747db984` + Step 3b `2b1e8b44`; closes R-58, X35, X68) | `updateCarrierLossTimer` (`mac.cpp`) implements all four §6.3.1.3.2 load conditions (`!carrier_acquired`, `carrier_loss_left == 0`, `mode == active`, and in half duplex `!transmit_on`) and §6.3.1.3.3 reset when `carrier_acquired` is true or outside `active`/RX. Underflow in `S60` runs half-duplex `E85` through the generated chart seam (`macTickCarrierLoss`) and posts Annex D #9 (`MacNotify::carrier_loss_timer`, `DLL-194`, W5 `747db984`). `E48` remains the caller path in `S60` when `Receive_Duration` expires with carrier false (`DLL-171`). Tests: `test_mac.cpp::test_carrier_loss_*`, `test_half_e85_*`, `StarcomProx.*`. |
| Half-duplex MAC rules generated by STARS | 211.0-B-6 Tables 6-10, 6-11, 6-12 (E29 to E85, plus PA1_S80, PA2, PA3, PA4) | Partial | Supported (full half-duplex chart + typed `MacChartEffects` live) | Rocket Chip adapter. The rules of the hand-written STARS chart `tools/stars_prox/ProxHalfDuplex.plantuml` (18 states, generated from `tools/stars_prox/spec/`) are compiled into `src/starcom_adapt/prox_gen/` (`Prox.c` `CG-2` exception within ceilings at `4b3d964c`; NPR 7150.2D SWE-146, approach `docs/tools/STARS_CODEGEN_APPROACH.md`). **Step 1a (`9d8db0f0`)–Step 3b (`2b1e8b44`):** `prox_comm` executes all hook effects via typed `MacChartEffects` (effects are no longer dropped), and `E64`–`E69`, `E47`, `No_Frames_Pending`, `E83`, `PA4`, `E85`, and `PA1_S80` run through the chart first in `mac.cpp`. Project rulings: `docs/plans/prox_half_duplex/project_rulings*.md` (`HC1` hailing default, `PA2`/`PA3`, `PA4`, `PA1_S80`, `J10` updated with Dev 3 removed, `J26` removed). Checks: `prox_check.py`, 79,488-case table test, mutation check, order probe (`stars_prox_*`), `test/test_starcom_prox.cpp`. |
| Local COMM_CHANGE refused while a change is in progress (PA2) | Project addition. Book: Table 6-11 E62 (Y=0) and E63 have no row for Y not 0. | Best effort | Accepted deviation (Rocket Chip); J6; the plan's setting from the Duke book check, 2026-12-05 (the user, 3:48 PM) | Reason (J6): no book row exists: E62 needs Y=0, and E63 has no Y≠0 branch. Annex D #2 does not fit (it covers MODE, DUPLEX, TRANSMIT and SS; Y is an operational variable). Keep the refusal, delivered as Annex D #1. A local COMM_CHANGE with Y not 0 gets a "change in progress" reply, and the Comm Value Buffer and Y stay as they were. Reason: no buffer swap in the middle of a handshake. Before this, a second press overwrote the buffer. Chart row PA2 (also S56 with Y=2, ruling PA3, Duke 2026-11-28; see the next row). Tests: `StarcomProxRows.Pa2RefusesWhenAChangeIsInProgress`, `StarcomCommChange.PressWhileChangeInProgressIsRefused`. |
| Local COMM_CHANGE pressed in S56 (book gap) | 211.0-B-6 Table 6-10 E42, Table 6-11 E62 and E66 | Best effort | Accepted deviation (Rocket Chip); J7; the plan's setting from the Duke book check, 2026-12-05 (the user, 3:48 PM) | Reason (J7): book gap, verified: E62 sets Y=1 in any state other than S50; S56 is left only by E42 at Y=0 or E66 at Y=2; no row leaves S56 at Y=1. No book mechanism found. Keep. Table 6-10 E42 leaves S56 only with Y=0 and Table 6-11 E66 only with Y=2, while E62 sets Y=1 in S56. No row leaves S56 with Y=1. The chart reproduces the book (`StarcomProxRows.BookGapS56WithY1HasNoExit`). The adapter holds a press made in S56 and gives it to the machine (E62) when S56 ends (`BytePump::cc_held`, `byte_pump.cpp`). This replaces the R-37 refusal. Test: `StarcomCommChange.PressInS56IsHeldUntilS56Ends`. **Only Y=0 is held** (S56 reached by E39). In S56 with Y=2 (reached by E65) the press gets the same "change in progress" refusal as in S50 and is not held: project ruling PA3 (Duke, 2026-11-28, extends PA2; a project ruling, not a book row; `docs/plans/prox_half_duplex/project_rulings_2026-11-28_duke_addendum.md`). Test: `StarcomCommChange.PressInS56WithY2IsRefusedNotHeld`. |
| Hailing channel and rate (one setting, the boot default) | 211.0-B-6 DLL-161 6.2.4.15 / DLL-162 6.2.4.16, Annex C Table C-1 Session static; Table 6-10 E83; 211.1-B-4 3.3.2.3.1 (UHF only) | Best effort | Supported | HC1 (Rocket Chip; the user + Duke, 2026-11-28): one setting, the boot default. 211.0-B-6 6.2.4.15 is a Discussion with no shall and no default (the enterprise sets the default config); 6.2.4.16 only says the rate represents the rate assigned during Hail; the 211.1-B-4 3.3.2.3.1 shall default applies only for interoperability at UHF; Table C-1 only needs both to be Session static. The hail value is loaded only at session init, before the session starts: `pump_init` (`byte_pump.cpp:595-596`) writes `hail_cv` from `prox::kHailingCatalogIdx` (the row of `kDefaultRocketRadioConfig`). `boot_starcom_session` (`ao_telemetry.cpp:1409-1415`) calls `pump_init_for_this_job` and does not overwrite the hail value (comment at `:1411`). `power_on_starcom_session` (`ao_telemetry.cpp:1419-1423`, from `AO_Telemetry_start` `:1717`) is the same path. There is no mid-session write that changes the hailing channel or rate: `pump_cancel_comm_change` (`byte_pump.cpp:864-865`) reloads the same session hail value via `pump_hail_catalog_idx`; E68 / `comm_change_ok` does not change `hail_cv` (`mac.cpp:816-818`). AO_Radio boots on `kDefaultRocketRadioConfig` and does not read a persisted radio config (`ao_radio.cpp:625-627`; `main.cpp:228-229`). So the setting stays Session static. Project ruling HC1: `docs/plans/prox_half_duplex/project_rulings_2026-11-28_hailing_default.md`. `prox::kHailingCatalogIdx` (`src/starcom_adapt/prox/prox_config.h`) is the row of `kRadioConfigTable` that `kDefaultRocketRadioConfig` is, found at compile time, and a default that is not a row stops the build (`static_assert`). The hail wait window, the MAC's hail value (`MacSession::hail_cv`, the S80 revert target; the pump keeps no second copy, `pump_hail_catalog_idx`) and the PA1 and E83 return all read it. The earlier fallback index `kHailingCatalogFallbackIdx` is deleted. Test: `StarcomBytePump.HailRowIsTheDefaultConfigRow`. |
| New COP-P session after a far-end new session (PA5) | 211.0-B-6 7.2.3.3 note 5 b, 7.3.1 (RE0), 7.2.3.1.1 (Initialize), 7.2.3.1.3, 4.3.3; Annex C (Synch_Timeout, Resync_Local) | Best effort | Accepted deviation (Rocket Chip); the user's 2026-11-28 23:01 OK. W6b turns it off. | **Book:** a PLCW whose N(R) is behind NN(R) is "Invalid N(R)—too small" (7.2.3.3 note 5 b). Within one session V(R) only moves on (RE4) or is set by this end's SET V(R) (RE2, with NN(R)), so that PLCW means the far FARM-P ran RE0 and the far end started a new session. The book recovers only at SE4 (Resync if Resync_Local; otherwise the local controller decides, 4.3.3 and Annex C). With Synch_Timeout 0 the SYNCH_TIMER never expires (7.2.3.1.3). **Ours:** project ruling PA5 (`docs/plans/prox_half_duplex/project_rulings_2026-11-28_token_pass_limit.md`). `coppOnPlcw` (`src/ccsds/copp.cpp:240`, declaration `copp.h:167`; both receive paths and `macOnPlcw` at `mac.cpp:1499`, `mac.h:431`) starts a new session at this end: FOP-P Initialize through SE7 (7.2.3.1.1: V(S) = 0, the Sent queue cleared) and FARM-P RE0 (7.3.1: V(R) = 0). Then the PLCW goes to FOP-P as before. It runs only while Synch_Timeout is 0 and no SET V(R) activity of this end is running. Both roles; not a chart row. It narrows the "Utilize (do not reset)" of E83, PA4 and E85 (hook tags cite PA5). **Reason / cost:** frames of the old session not acknowledged are dropped (the Seq queue is kept, as at `enterS1`; the audit item 3 of `docs/audits/STARCOM_AUDIT_2026-10-29.md` still applies). Limits: N(R) < NN(R) is modulo 256 with a half range of 128, so a far-end reboot after more than 128 acknowledged frames in one session reads as "too large" and is not caught; a station-only reboot on the hail preset is not caught here. The W6b resync covers it. The end that gets invalid PLCWs runs SE3 and SE4 and sends SET V(R) (211.0-B-6 7.2.3.2, 7.2.3.3; `pump_synch_timeout_ms`, `src/starcom_adapt/byte_pump.cpp:590, 972`). The resync completes on SE2 in FOP-P S2: a valid PLCW with N(R) = NN(R) and R(R) = false, then State = S1 (211.0-B-6 7.2.3.3, 7.2.3.2.1 c). PA7 removed by W6b (`90d227ff`). Tests: `tests/unit/test_mac.cpp` `test_plcw_too_small_starts_new_session` (Resync_Local true and false), `test_plcw_too_small_retransmit_starts_new_session`, `test_plcw_keeps_counters_unless_too_small` (valid, too large, bad format, SET V(R) running, Synch_Timeout 50); host `StarcomCommChange.VehicleRebootOn250CommandDelivered` (fails without PA5). Benched by Buzz 2026-11-28 on tree `1b6ee045` (Rocket Chip `5201b7dd`): vehicle-only reboot on 250, DISARM acknowledged in 611 ms. Benched by Buzz 2026-11-29 on exact tree `a2f9a39c` (the firmware of Rocket Chip `7b1229ee`): 9 sequenced DISARMs on 250 all acknowledged (V(S) 1 to 9); station-only reboot on 250 relocked at 11.0 s, next DISARM acknowledged in 590 ms; vehicle-only reboot on 250 relocked at 9.1 s, acknowledged in 580 ms; hop 250 to 500 to 125 to 250, each COMM_CHANGE ok, acknowledged in 1240 ms. Source text: `1e362eda`. |
| Boot reconnect via S80 (replaces PA6) | 211.0-B-6 Table 6-2 S80, Table 6-10 E83/E84, Annex C DLL-172 (`Drop_Carrier_Duration`), DLL-166 (`Maximum_Failed_Token_Passes`) | Best effort | Supported (`S80` reconnect; replaces PA6 per J12, J13). | **Book:** Table 6-2 `S80` (Reconnect) turns the caller's transmitter off for `Drop_Carrier_Duration` (DLL-172, M, session static) while waiting `Reconnect_Wait_Duration` (E83/E84) to force the responder into `S2`. Maximum_Failed_Token_Passes is Annex C Optional with no book default. **Ours:** PA6 (`boot_wait` / `pump_post_boot_wait_ms`) is removed (rulings J12, J13). At caller power-on (`pump_power_on_session`), `macStartReconnect` runs COP-P session startup (`enterS1`) and enters Table 6-2 `S80` with `Drop_Carrier_Duration = Reconnect_Wait_Duration = (Maximum_Failed_Token_Passes + 1) * token_cycle` (`10456 ms` at default `2614 ms` LoRa cycle), then `E84` enters `S11` to hail. While in `S80`, `handle_air_frame` ignores dying-session peer frames. **Project decisions (not CCSDS 211.0-B-6 mandates):** `MissionProfile::los_timeout_s` (`7.0 s` default) derives `Maximum_Failed_Token_Passes = ceil(los_timeout_ms / token_cycle_ms) = 3`, and `Comm_Change_Lifetime = 1` repeat (`2` sends) satisfies `comm_change_lifetime + 1 < maximum_failed_token_passes`. Tests: `test_mac.cpp::test_reconnect_wait_duration_separate_and_boot_s80`, `StarcomCommChange.FlightMibTimeFirstLosAndReconnectWait`, `StarcomCommChange.StationPowerOnOn250EveryPhaseRelocks`, `StarcomCommChange.LostRequestRevertsToHailAndRecovers`. |
| Token-pass limit (`E83` / `PA4`) and link-loss UX (`W13` / `J23`) | 211.0-B-6 Table 6-10 E83, §6.2.4.18, Annex D (#1, #5, #6, #7, #9, #10); 210.0-G-2 [informative] §2.3.4 | Best effort | Supported (chart-wired `E83`/`PA4`; `J10` updated with Dev 3 removed; `AO_RfManager` MAC-driven UX) | **Token pass limit:** Active `S50` `Send_Duration` expiry increments `token_fail_n`; at `Maximum_Failed_Token_Passes` (`3`, derived from `MissionProfile::los_timeout_s = 7.0 s` — a project decision, not a CCSDS mandate), `dispatchTokenPassLimit` runs the chart (`E83` caller -> `S80`; project addition `PA4` responder -> `S2` with `NEED_PLCW = true`, keeping COP-P and `CVB`). `J10 Dev 3` (`S61 -> E50` incrementing `token_fail_n`) was removed in Step 3b (`2b1e8b44`). **Link-loss UX (`W13` / `J23`, Step 4 `4b3d964c`):** `AO_RfManager` (`ao_rf_manager.cpp`) and `AO_Radio` (`ao_radio.cpp`) drive `vehicle_lost` / `vehicle_found` strictly from Prox-1 MAC state (`mode == active` outside `S80`) and Annex D notices (`token_pass_limit`, `carrier_loss_timer`, `end_session`) via `rf_link_health.h`, removing overlapping RX-age timers (`kRfForcedAcqLosMs`, `5 s`). Display metrics (`lq_pct`, last RSSI/SNR) stay telemetry-only and separate from future FSK `CARRIER_ACQUIRED`. Tests: `RfMacLink.*` (`test_rf_link_health.cpp`), `test_mac.cpp`, `radio_link_bench.py --checks carrier-drop`. |
| Session start on every hail heard in MAC state S2 (Table 6-10) (PA7) | 211.0-B-6 Table 6-10 E30, E85; 7.3.1 (RE0), 7.2.3.3 SE0 and note 1, 7.2.3.1.1 (Initialize); 7.2.3.2 (SET V(R)) | Best effort | Supported (a choice the book allows, 211.0-B-6 7.2.3.3 note 1). | **PA7 removed by W6b (`90d227ff`).** **Book:** E30 (hail heard in MAC state S2, Table 6-10) lists no COP-P action. The project treats that hail as a reconnection under 211.0-B-6 7.2.3.3 note 1, so FOP-P SE0 and FARM-P RE0 (7.3.1) do not run. If one end started a new session (a reboot), the counters re-align through the book's resync. The end that gets invalid PLCWs runs SE3 and SE4 and sends SET V(R) (7.2.3.2, 7.2.3.3). The resync completes on SE2 in FOP-P S2: a valid PLCW with N(R) = NN(R) and R(R) = false, then State = S1 (211.0-B-6 7.2.3.3, 7.2.3.2.1 c). On Resync_Lifetime expiry, the project issues SE7 (Reset Request, 7.2.3.3) as the abort of 4.2.2.5.4. Initialize clears the Seq queue (7.2.3.1.1 d), so `seq_n = 0` is consistent with it, not an extra step. **Before W6b:** project ruling PA7 (`docs/plans/prox_half_duplex/project_rulings_2026-11-28_token_pass_limit.md`, not edited) made every half-duplex hail heard in MAC state S2 (Table 6-10) start a new COP-P session: `macOnHailReceived` called `coppStartSession` (FARM-P RE0, FOP-P SE0 Initialize), and the chart E30 carried the project action "Start a new COP-P session (FARM-P RE0, FOP-P SE0 Initialize)" (hook `E30_START_NEW_COP_P_SESSION`). **Now:** E30 does not reset COP-P (`macOnHailReceived`, `starcom/src/ccsds/mac.cpp:1047-1061`). The E30 piece is gone from the chart `tools/stars_prox/ProxHalfDuplex.plantuml` and from the hook in `src/starcom_adapt/prox/prox_other_rows_impl.cpp`; prox_gen was rebuilt with `regenerate.py`. `tools/stars_prox/book_model.py` `RETIRED_RULINGS = ("PA7",)` drops PA7 and its added piece when the checker loads the rulings. The adapter sets Synch_Timeout to two token cycles (`pump_synch_timeout_ms`, `src/starcom_adapt/byte_pump.cpp:590, 972`) and Resync_Local true (`byte_pump.cpp:591`). On Resync_Lifetime expiry, `pump_tick` issues SE7: it calls `fopPReset` and sets `seq_n = 0` (`src/starcom_adapt/byte_pump.cpp:928-932`). **Tests:** `starcom/tests/unit/test_mac.cpp` `test_half_e30_keeps_cop_p` (renamed in W6b from `test_half_e30_starts_cop_p_session`), `test_half_e85_then_hail_keeps_cop_p` (renamed in W6b from `test_half_e85_then_hail_starts_session`); host `StarcomCommChange.StationPowerOnOn250AfterCommandsRelocks`, `StarcomCommChange.StationDiesWhileVehicleInS60E85ThenCommandDelivered` (this test sets vehicle Carrier_Loss_Timer_Duration to 100, shorter than Receive_Duration 348, so it takes E85; the usual-timer path is E48 then PA4), `StarcomCommChange.StationPowerOnOn250EveryPhaseRelocks` (these three now check the station resync), and `StarcomCommChange.ResyncLifetimeExpiryLeavesS2ThenResyncSucceeds` (SE7). PA7 bench of 2026-11-29 (`a2f9a39c` / `7b1229ee`) and source text `f9ba94a6`: earlier record of PA7. |
| Active half-duplex responder moves to S2 on a hail heard outside S2 (J26) | 211.0-B-6 Table 6-10 E30 | — | Closed / Removed (Step 3b `2b1e8b44`) | Retired `J26` shortcut removed in Step 3b (`2b1e8b44`): an active half-duplex responder stays in its active state until `E85` or `PA4` returns it to `S2`, then `E30` accepts the hail. Tests: `test_mac.cpp` (`test_half_e30_only_in_s2`). |
| Hail_Lifetime abort (PA8) (§4.2.2.5.4, §6.2.4.14) | 211.0-B-6 §4.2.2.5.4 (lines 2278–2279), §4.2.2.5.5 (lines 2281–2282), §6.2.4.14 (lines 3387–3393); Annex D / DLL-186 (lines 5572–5573) | Best effort | Supported (closed by W5 `747db984`; flight finite lifetime wired; destination S1 is project choice) | **Book:** if RESPONSE is not detected within Hail_Lifetime (§6.2.4.14), the activity aborts (§4.2.2.5.4), notifies the controller (Annex D #1, `DLL-186`), and clears PERSISTENCE (§4.2.2.5.5). **Ours:** project row `PA8` chooses destination `S1`. Since W5 (`747db984`), `macTickHail` posts `MacNotify::hail_fail` via the Annex D ring (`enterS1` with `end=false` preserves it) and sets `PERSISTENCE = false`; `hail_life_left` clears on hail success (`c9(i)`, closing `R-48`). Flight MIB sets finite `kHailLifetimeMs` (`byte_pump.h:136`). Tests: `test_mac.cpp::test_hail_lifetime_fail_keeps_hail_fail`, `test_hail_ok_stops_hail_lifetime`. |
| E63 carries the guard Y == 0 (PC2) | 211.0-B-6 Table 6-11 E63 | Best effort | Accepted deviation (Rocket Chip); J9; the plan's setting from the Duke book check, 2026-12-05 (the user, 3:48 PM) | Reason (J9): E63 as printed has no Y guard and no CVB load. The project's E63 hook loads the CVB itself, so a second local COMM_CHANGE at Y=2 would change the target mid-change. That is the reason for the guard. Keep, together with J6. The book row has no Y condition. The guard narrows E63 and aligns it with E62, so PA2 handles Y not 0. Ruling PC2 in `project_rulings.md`; the hook tag cites it and `prox_check.py` checks it. |
| S50 guard order for NO_FRAMES_PENDING (PC1) | 211.0-B-6 Table 6-10 E39, Table 6-11 E65, Table 6-12 E53, E55 | Best effort | Supported (closed by W5 `747db984` + Step 1b `e7c49ed7`) | Both the chart and `macOnNoFramesPending` (`mac.cpp`) check `E53` and `E55` (`X`) first, then `E65` (`Y=2`), then `E39` (`Y=0`), matching ruling `PC1` and closing `R-55` / `R-56` (`X106`). `pump_check_no_frames_pending` evaluates real `No_Frames_Pending` (§6.3.2.3). Tests: `StarcomProxRows.Pc1S50GuardOrder`, `StarcomBytePump.R55NoFramesPendingWaitsForTxBusyAndOwedPlcw`. |
| CARRIER_ACQUIRED stand-in (C2) | 211.1-B-4 §3.2, §3.2.3.3 (PICS: 2.2 Receiver 3.2.3) | Best effort | Accepted deviation (LoRa fallback only; FSK `PreambleDetect` + RSSI latch built in `522e03f7`) | **Book:** `211.1-B-4 §3.2.3.3.2` defines `CARRIER_ACQUIRED` semantics. **FSK primary:** `sx1276_fsk.cpp` reads `RegIrqFlags1` `PreambleDetect` + RSSI threshold latch into `ModemSample::carrier_seen` (`522e03f7`). **LoRa fallback (`X41`, `X88`):** reads `RegModemStat (0x18)` bit 0 `signal detected` via `sx1276_lora.cpp` (weaker than lock, kept under J15). Everything above driver uses `ModemSample`. Tests: `test_radio_top_edge.cpp`, `test_sx1276_oem_and_fsk.cpp`, `test_starcom_top_edge_signals.cpp`. |
| SYMBOL_INLOCK_STATUS stand-in (C3) | 211.1-B-4 §3.2.3.4.1, §3.2.3.4.2 (PICS: 2.2 Receiver 3.2.3) | Best effort | Supported (FSK `DCLK` + ASM lock; LoRa holds `Tail_Idle_Duration` gap in `X89`) | `SYMBOL_INLOCK_STATUS` maps from `ModemSample::lock_seen` (`sx1276_fsk.cpp` `SyncAddressMatch` / `DCLK` stream lock; `sx1276_lora.cpp` `RegModemStat` bit 1 / `ValidHeader` fallback). Half duplex clears both signals on `TRANSMIT` on (`PC3`/`R-45`, `eb6d5b7e`). |
| Carrier-loss hold (C4) | 211.1-B-4 §3.2.3.3.2; 211.0-B-6 §6.2.4.5, §6.3.1.3.2 | Best effort | Accepted deviation (LoRa fallback only under J17; `X35, X90`) | **FSK primary:** continuous carrier + `PreambleDetect`/RSSI detects carrier loss directly. **LoRa fallback (`J17`):** packet mode lacks inter-packet carrier, so `Tail_Idle_Duration` (`10 ms`) timeout stands in for "not in lock" (`X90`). |
| Table 3-2 carrier-only state (C6) | 211.1-B-4 Table 3-2; 211.0-B-6 DLL-152 | Best effort | Supported on FSK; Accepted deviation on LoRa fallback (`J18`, `X72`) | `sx1276_fsk` + `PIO1` radiates unmodulated CW carrier for `Carrier_Only_Duration` in `TxState::carrier_only`. `sx1276_lora` retains `J18` accepted deviation (`X72`) because LoRa has no unmodulated carrier. |
| Tables 3-2 and 3-3 applied across all MODE states (PC3 / R-45) | 211.1-B-4 Tables 3-2 and 3-3 (PICS: 2.1 Transmitter 3.2.2, 2.2 Receiver 3.2.3) | Best effort | Supported (`eb6d5b7e`; closes R-45, X91, X92) | `ao_radio_rx_allowed` and `ao_radio_tx_allowed` enforce Tables 3-2 and 3-3 across every MAC `MODE` (`inactive`, `connecting_t`, `connecting_l`, `active`). |
| Constant-rate C&S output | 211.2-B-3 §3.5.5 | Full (FSK) / Best effort (LoRa) | Supported (FSK `PIO1` hardware clock); Gap on LoRa packet fallback | `PIO1` clocked from RP2350 sysclk (`f = 16 * R_cs` oversampled) + `SX1276 DIO1 DCLK` shifts constant-rate `CsTxStream` bits at `2..256 ksym/s` (`Stage 2a 72c17304`). |
| Standard `§B1.2.6` rate codes + `OD-3` modem bit (replaces interim PL-extension use) | 211.0-B-6 §B1.2.6, §B1.7 | Full (`§B1.2.6`) + Stated `OD-3` bit in `§B1.7` | Supported (Stage 3a `44f5b80f`, closing `D13` / `P37`) | `comm_catalog_map.{h,cpp}` encodes the `8` FSK coded symbol rates (`2..256 ksym/s`) using standard `211.0-B-6 §B1.2.6` `Mode = 001` codes; `SET PL EXTENSIONS` carries `1` bit (`OD-3`) for runtime `FSK <-> LoRa` modem switching instead of the retired LoRa rate-index overload (`X38` closed for FSK). |

When a row is implemented, add a test pointer. Do not retcon a Level to Full without that pointer. Do not retcon Best effort to a PICS tick.

## Annex A PICS: CCSDS 133.0-B-2 (Space Packet Protocol)

Draft and unsigned. Items, references and status flags are from 133.0-B-2 Annex A (A2.2, Tables A-1 to A-6), checked against the PDF on 2026-10-01. "Support" is Y / N / N/A as in A1.2. "Have any exceptions been required?" **No**, for the Starcom library: every mandatory Annex A item is implemented. The service-layer items (SPP-2, 6, 7, 8, 10, 11, 12, 13 and SPP-19 to SPP-22) are in `src/ccsds/space_packet_service.cpp` (`SpacePacketEndpoint<MaxPaths>`), unit-tested in Rocket-Chip's `test/test_space_packet_service.cpp`, and integrated in Rocket Chip (`src/starcom_adapt/prox_link_session.cpp`, Step 4.2 `6a670582`, closing `T1-F`; `byte_pump.cpp` deleted). Source: `starcom/docs/audits/STARCOM_AUDIT_2026-10-29.md`, Section 3; updated Step 4.4b.

**Annex A status of the service-layer items.** Annex A marks the Octet String Service items (SPP-2, 6, 7, 8, 12, 13) and the Packet Assembly and Packet Extraction functions (SPP-19, SPP-21) M, with no condition attached in Tables A-1 to A-6. A2.1.4 NOTE: "A YES answer means that the implementation does not conform to the Recommended Standard. Non-supported mandatory capabilities are to be identified in the PICS". Starcom answers No: the service layer is built, unit-tested, and integrated in Rocket Chip (`prox_link_session.cpp`, `SpacePacketEndpoint<4>`).

**Packet-Service-only claim: what 133.0-B-2 says (checked against the PDF, 2026-10-01; facts only).**

- No clause permits claiming conformance for one service only. Annex A has no `O.n` rows and no condition tied to which service is claimed. The only conditions are C1 and C2 (Packet Secondary Header and User Data Field, Table A-4).
- Annex A marks these Octet String Service items M, unconditionally: SPP-2 Octet String SDU, SPP-6 Octet String, SPP-7 APID, SPP-8 Secondary Header Indicator, SPP-12 Octet_String.request, SPP-13 Octet_String.indication, SPP-19 Packet Assembly Function, SPP-21 Packet Extraction Function. SPP-9 Data Loss Indicator is the only optional (O) Octet String Service item.
- A1.1: "An implementation claiming conformance must satisfy the mandatory requirements referenced in the RL." A1.3: "If a mandatory requirement is not satisfied, exception information must be supplied by entering a reference Xi, where i is a unique identifier, to an accompanying rationale for the noncompliance." A2.1.4 NOTE: "A YES answer means that the implementation does not conform to the Recommended Standard."
- 1.3: "Where mandatory capabilities are clearly indicated in sections of the Recommended Standard, they must be implemented when this document is used as a basis for cross-support."
- Other text that bears on the question: 2.3.2 "Depending on the services provided by a real system, not all of the functions may be present in the protocol entity."; 4.2.1 and 4.3.1 "Depending on the services actually implemented within a real system" / "implemented by a real system", "not all of the functions may be present in the protocol entity"; 2.2.2.1 "Each source or destination SAP of an SPP service provider entity has an associated type of service, either Packet or Octet String. The service type need not be preserved from end to end of the managed data path; that is, asymmetric services may be provided."; Table 5-1 / SPP-26 "Service Type (this parameter is specified for each APID at the sending and receiving ends)", allowed values "Packet Service, Octet String Service".
- No CCSDS interpretation or Q&A on a partial-service claim was found (search not exhaustive).
- Status: closed 2026-10-01 on Nathan's full-compliance rule (project policy, not a standards finding): the Space Packet service layer implements every mandatory Annex A row (SPP-2, 6, 7, 8, 10, 11, 12, 13, 19-22; SPP-9 optional, skipped), so the one-service claim question does not arise. 211.0-B-6 EC1 2.2.2.2 (PDF text checked) says: "The packets have a Packet Version Number (PVN) authorized by CCSDS (see reference [H8]). These include CCSDS Space Packets and Encapsulation Packets." It has no "shall"; [H8] is the SANA registries, not 133.0-B-2; 133.0-B-2 is not cited in 211.0-B-6.

| A2.1 field | Value |
|------------|-------|
| Date of statement | 2026-12-17 (draft) |
| PICS serial number | TBD (none issued) |
| Implementation name | `starcom::ccsds` Space Packet codec + `SpacePacketEndpoint<MaxPaths>` (`space_packet.cpp`, `space_packet_service.cpp`), integrated by Rocket-Chip consumer `src/starcom_adapt/prox_link_session.cpp` |
| Implementation version | Starcom `0.2.25`, Rocket-Chip `0.16.3-dev`, commit `2daebbb0` |
| Special configuration | Sans-I/O; caller supplies every managed parameter. Rocket-Chip values: [Managed parameters](#managed-parameters-1330-b-2-table-5-1-style) |
| Specification | CCSDS 133.0-B-2 (Issue 2, June 2020) |
| Exceptions required | No (every mandatory Annex A item implemented and integrated in Rocket-Chip) |

| Item | Description | Ref | Status | Support | Notes |
|------|-------------|-----|--------|---------|-------|
| SPP-1 | Space Packet SDU | 3.2.2 | M | Y | The packet is built by the caller; codec only. |
| SPP-2 | Octet String SDU | 3.2.3 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated via `SpacePacketEndpoint<4>` (`prox_link_session.cpp`, Step 4.2 `6a670582`). |
| SPP-3 | APID (service parameter) | 3.3.2.2 | M | Y | `SpacePacketFields::apid`, 11 bits. |
| SPP-4 | Packet Loss Indicator | 3.3.2.3 | O | N | No receive-side gap detection (see Known gaps). |
| SPP-5 | QoS Requirement | 3.3.2.4 | O | N | QoS is a 211.0 COP-P choice (Expedited / Sequence Controlled) made by the caller, not an SPP parameter. |
| SPP-6 | Octet String (parameter) | 3.4.2.1 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-7 | APID (Octet String Service) | 3.4.2.2 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-8 | Secondary Header Indicator | 3.4.2.3 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-9 | Data Loss Indicator | 3.4.2.4 | O | N | Optional. Needs per-APID count-discontinuity detection (see Known gaps). |
| SPP-10 | Packet.request | 3.3.3.2 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-11 | Packet.indication | 3.3.3.3 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-12 | Octet_String.request | 3.4.3.2 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-13 | Octet_String.indication | 3.4.3.3 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-14 | Space Packet | 4.1 | M | Y | PVN `000`; 7 to 65542 octets; `test_roundtrip`, `test_reject_sp_pvn`. |
| SPP-15 | Packet Primary Header | 4.1.3 | M | Y | Fields round-trip. Sequence count is maintained per APID (`SpacePacketEndpoint<4>`, `prox_link_session.cpp`). Idle-packet secondary-header flag is forced to `0` on encode (`space_packet.cpp:66-67`). |
| SPP-16 | Packet Data Field | 4.1.4 | M | Y | 1 to 65536 octets. |
| SPP-17 | Packet Secondary Header | 4.1.4.2 | C1 | Y | Flag is carried. Rocket-Chip `NavTm` (`0x001`) sets `sec_hdr = 1` with a 12-octet CCSDS `301.0-B-4 §3.2` CUC Level 2 + Level 1 TAI secondary header (Step 4.4a `72ee022e`); `CmdTc` (`0x003`) and `CmdAck` (`0x006`) set `sec_hdr = 0`. |
| SPP-18 | User Data Field | 4.1.4.3 | C2 | Y | Opaque octets in core; explicit big-endian codecs in `rc_sdu_codecs.{h,cpp}` verified against XTCE `660.0-B-2` (`docs/gcs/yamcs/mdb/rocketchip.xml`). |
| SPP-19 | Packet Assembly Function | 4.2.2 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-20 | Packet Transfer Function | 4.2.3 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-21 | Packet Extraction Function | 4.3.2 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-22 | Packet Reception Function | 4.3.3 | M | Y | `space_packet_service.cpp`; `test/test_space_packet_service.cpp`; integrated (`prox_link_session.cpp`). |
| SPP-23 | Maximum Packet Length (octets) | Table 5-1 | M | Integer | See managed parameters. |
| SPP-24 | Packet Type of Outgoing Packets (sending systems only) | Table 5-1 | M | 0 or 1 | Per APID; see APID table. The standard lists this in the PICS, but Table 5-1 carries it only as a note. |
| SPP-25 | Packet Multiplexing Scheme (sending and intermediate systems only) | Table 5-1 | O | N | No SPP multiplexer. |
| SPP-26 | Service Type (per APID, sending and receiving ends) | Table 5-1 | M | Packet Service | All APIDs. |

Idle packet generation is not mandatory in 133.0-B-2 and has no PICS item. If idle packets are generated: APID all ones (4.1.3.3.4.4), Secondary Header Flag 0 (4.1.3.3.3.4). Sequence count text: 4.1.3.4.3.3 and 4.1.3.4.3.4 (quoted under APID allocation). Section pointers for the service layer: primary header 4.1.2 to 4.1.3; Packet Service 3.3 (PACKET.request 3.3.3.2, PACKET.indication 3.3.3.3); Octet String Service 3.4 (3.4.3.2, 3.4.3.3); Packet Assembly 4.2.2; Packet Transfer 4.2.3; Packet Extraction 4.3.2; Packet Reception 4.3.3; managed parameters Table 5-1.

## Managed parameters (133.0-B-2 Table 5-1 style)

Table 5-1 of 133.0-B-2 lists the protocol configuration parameters. The library does not hold them (the caller supplies them). These are the values Rocket-Chip uses today. TBD means the code or docs do not fix a value.

| Managed parameter | Allowed values (book) | Rocket-Chip value | Source |
|-------------------|-----------------------|-------------------|--------|
| Maximum Packet Length (octets) | Integer | RF packets: `57` (`NavTm`), `43` (`DiagTm`), `30` (`CmdTc`), `12` / `18` / `20` (`CmdAck`). Format 3 flight-log packets: up to `200` (`LogImuBatchTm` `14`-sample batch inside `236 B` `SPG1` v3 page payload); `LogSessionTm` `44`, `LogBaroTm` `20`, `LogMagTm` `18`, `LogStatusTm` `50`, `LogEventTm` `17`, `LogDiagTier2Tm` `64`. Core enforces `CoppMib::max_packet_size` (`DLL-168`) and per-modem `Maximum_Frame_Length` (`DLL-167`): `248 B` V-3 / `255 B` PLTU on LoRa fallback, `2048 B` V-3 / `2055 B` PLTU on FSK primary. | `rc_sdu_codecs.h`, `log_ccsds_codecs_gen.h`, `prox_link_session.h`, `fsk_catalog.h` |
| Packet Type of outgoing packets | 0 or 1 | Per APID: `0x001` `NavTm` 0 (TM), `0x002` `DiagTm` 0 (TM), `0x003` `CmdTc` 1 (TC), `0x006` `CmdAck` 0 (TM), `0x010`–`0x016` Format 3 flight-log packets 0 (TM) | `prox_link_session.cpp`, `rc_sdu_codecs.h`, `log_ccsds_codecs.cpp` |
| Packet Multiplexing Scheme | Mission specific | None defined. `NavTm` (`0x001`) and `DiagTm` (`0x002`) use Expedited QoS; `CmdTc` (`0x003`) and `CmdAck` (`0x006`) use Sequence Controlled (`Tier 2 SC`). | `ao_telemetry.cpp`, `prox_link_session.cpp` |
| Service Type (per APID) | Packet Service, Octet String Service | Packet Service for every APID (via `SpacePacketEndpoint<4>`) | `prox_link_session.cpp` |
| Packet Secondary Header contents (per APID) | Mission specific | `NavTm` (`0x001`): `sec_hdr = 1`, 12 octets — CUC Level 2 `(4,2)` (`P=0x2E`, 7 B) + CUC Level 1 `(4,0)` TAI (`P=0x1C`, 5 B) per `301.0-B-4 §3.2` and `standards/TIME_STANDARD.md` (Step 4.4a `72ee022e`). `DiagTm` (`0x002`): `sec_hdr = 1`, 6-octet CUC L2 `(4,2)` body-prefix (`Stage 4a da86975a`). `CmdTc` (`0x003`) and `CmdAck` (`0x006`): `sec_hdr = 0`. | `rc_sdu_codecs.cpp`, `standards/TIME_STANDARD.md` |
| Packet Version Number | `000` | `000` | `space_packet.cpp` |
| Sequence Flags | `11` unsegmented for Packet Service | `11` | `SpacePacketFields` default |
| Sequence Count | Continuous modulo-16384 (4.1.3.4.3.4); counts "unique and independent per each user application as identified by the APID" (4.1.3.4.3.3) | Per APID, modulo 16384: `0x001` (`NavTm`), `0x003` (`CmdTc`), `0x006` (`CmdAck`) via `SpacePacketEndpoint<4>` (`kLinkSeqLanes = 4`); advances only after a successful encode | `prox_link_session.cpp`, `space_packet_service.cpp` |

Related Prox-1 managed parameters (211.0-B-6 Annex C) as set by the Rocket-Chip consumer in `pump_init` / `flight_mac_mib()`. Tick units are milliseconds.

| Parameter | Value | Note |
|-----------|-------|------|
| Spacecraft ID | vehicle 1, station 2 | RC IDs, not a Starcom MIB or a SANA assignment |
| PCID / Port ID | 0 / 1 | `kSoakPcid`, `kSoakPort` |
| Duplex | half | |
| Carrier_Only / Acquisition_Idle / Tail_Idle durations | 10 / 10 / 10 | |
| Hail_Lifetime | 0 (no abort) | |
| Hail_Wait_Duration | nav interval + 20 (120 at the default 10 Hz) | |
| Drop_Carrier_Duration | 20 | |
| Maximum failed token passes | 4 | |
| COP-P transmission window / SYNCH timeout | 4 / 0 (never expires) | |
| Send_Duration, Receive_Duration, Carrier_Loss_Timer_Duration, PLCW_Repeat_Interval | Derived at init from the radio config and nav interval; not constants. Vehicle send is 1.1 s at N = 11 per `src/starcom_adapt/README.md`. | TBD: exact per-role values are not tabulated here. |
| Radio (default, runtime-changeable) | 250 kHz, SF7, CR 4/5, 10 Hz nav, 2 dBm | `kDefaultRocketRadioConfig` |
| Hailing_Channel / Hailing_Data_Rate | The row of `kRadioConfigTable` that `kDefaultRocketRadioConfig` is (row 2 today) | `prox::kHailingCatalogIdx`, ruling HC1 (Nathan + Duke, 2026-11-28). One setting, no fallback value. |

## APID allocation

APIDs are Rocket-Chip assigned (11-bit, no SANA registration). 133.0-B-2 §4.1.3.3.4 reserves only the idle APID.

| APID | Name in code | Use | Direction | Packet Type | Packet size | Status |
|------|--------------|-----|-----------|-------------|-------------|--------|
| 0x001 | `kNavApid` | Navigation telemetry (`NavTm`). Explicit big-endian: 12-octet CCSDS `301.0-B-4 §3.2` CUC L2+L1 secondary header (`sec_hdr = 1`) + 39-octet user data (`rc_sdu_codecs.{h,cpp}`). | vehicle to station | 0 (TM) | 57 | Live |
| 0x002 | `kApidDiag` | Link & timing diagnostics (`DiagTm`, Stage 4a `da86975a`): `6`-octet CUC L2 + `31`-octet FSK rate, RSSI, FEI, egress/ingress CUC time tags, and `< 1 ms` correlation error (`kDiagSduUserBytes = 37`). | vehicle to station | 0 (TM) | 43 | Live |
| 0x003 | `kCmdApid` | Telecommand (`CmdTc`, 24-octet explicit big-endian user data, `sec_hdr = 0`). Unidirectional per D14 reopen (Step 4.4a `72ee022e`). | station to vehicle | 1 (TC) | 30 | Live |
| 0x004 | `kApidNavWithConfig` | Retired legacy pre-Starcom nav packet (`telemetry_encoder.cpp` deleted in Step 4.3 `326b6d39`). | n/a | n/a | n/a | Retired |
| 0x005 | `kApidStationBeacon` (commented out) | Parked station beacon. | n/a | n/a | n/a | Parked |
| 0x006 | `kCmdAckApid` | Command acknowledgment telemetry (`CmdAck`, explicit big-endian, `sec_hdr = 0`): typed payload `kNone` (6 B) / `kRadioConfig` (12 B) / `kTMinusEcho` (14 B). Split from `0x003` per D14 reopen (Step 4.4a `72ee022e`). | vehicle to station | 0 (TM) | 12 / 18 / 20 | Live |
| 0x010 | `kApidLogSession` | Format 3 flight-log session config & TAI epoch anchor (`LogSessionTm`, SEDS-generated big-endian, `sec_hdr = 1` 6 B CUC L2 + 32 B body). | vehicle log | 0 (TM) | 44 | Live (Phase 1 codecs) |
| 0x011 | `kApidLogImuBatch` | Format 3 batched raw `int16` IMU samples (`LogImuBatchTm`, SEDS-generated big-endian, `sec_hdr = 1` 6 B CUC L2 + 6 B batch header + `1..14` × 13 B samples). | vehicle log | 0 (TM) | 31..200 | Live (Phase 1 codecs) |
| 0x012 | `kApidLogBaro` | Format 3 compensated DPS310 barometer sample (`LogBaroTm`, SEDS-generated big-endian, `sec_hdr = 1` 6 B CUC L2 + 2× float32). | vehicle log | 0 (TM) | 20 | Live (Phase 1 codecs) |
| 0x013 | `kApidLogMag` | Format 3 raw AK09916 magnetometer sample (`LogMagTm`, SEDS-generated big-endian, `sec_hdr = 1` 6 B CUC L2 + 3× int16). | vehicle log | 0 (TM) | 18 | Live (Phase 1 codecs) |
| 0x014 | `kApidLogStatus` | Format 3 1 Hz logger/sensor/flash-stall/WCET status (`LogStatusTm`, SEDS-generated big-endian, `sec_hdr = 1` 6 B CUC L2 + 38 B counters). | vehicle log | 0 (TM) | 50 | Live (Phase 1 codecs) |
| 0x015 | `kApidLogEvent` | Format 3 discrete flight & system event (`LogEventTm`, SEDS-generated big-endian, `sec_hdr = 1` 6 B CUC L2 + `LogEventId` `1..15` + 4 B args). | vehicle log | 0 (TM) | 17 | Live (Phase 1 codecs) |
| 0x016 | `kApidLogDiagTier2` | Format 3 Stage 17 IVP-135a opt-in diagnostic tier (`LogDiagTier2Tm`, SEDS-generated big-endian, `sec_hdr = 1` 6 B CUC L2 + 52 B ESKF/Mahony/RF diagnostics). | vehicle log | 0 (TM) | 64 | Live (Phase 1 codecs) |
| 0x01F | `kApidCfdp` | CCSDS `727.0-B-5` CFDP Class 1 (USB) + Class 2 (Proximity-1 RF) offload PDUs & control. | Vehicle -> Station (TM, type=0) & Station -> Vehicle (TC, type=1) | 0/1 | `SpacePacketEndpoint<5>` (`kCfdpApid`) + `cfdp_rf_offload` | Active |
| 0x7FF | `kIdleApid` | Idle packet (all ones, 133.0-B-2 §4.1.3.3.4.4). Codec and `test_sp_idle` only. No firmware path sends one. Secondary header flag must be 0 (§4.1.3.3.3.4). | n/a | n/a | n/a | Defined, unused |

All other APIDs are unallocated. Every live APID (`0x001`, `0x002`, `0x003`, `0x006`, `0x010`–`0x016`) is strictly unidirectional per `133.0-B-2 §2.2.1 NOTE` and `130.3-G-1 §2.4.2`, and defined from a single CCSDS `876.0-B-1` SEDS XML source (`tools/eds_codegen/rocketchip_packets.eds.xml`) generating both `src/logging/log_ccsds_codecs_gen.{h,cpp}` and `docs/gcs/yamcs/mdb/rocketchip.xml` (`660.0-B-2` XTCE 1.2).

**Packet Sequence Count: what 133.0-B-2 says (checked against the PDF, 2026-10-01; facts only).**

- 4.1.3.4.3.3: "The Packet Sequence Count shall provide the sequential binary count of each Space Packet generated by the user application identified by the APID. Packet Sequence Counts are unique and independent per each user application as identified by the APID and are not shared across multiple APIDs."
- 4.1.3.4.3.4: "The Packet Sequence Count shall be continuous (modulo-16384). A re-setting of the Packet Sequence Count before reaching 16383 shall not take place unless it is unavoidable."
- 2.2.1 NOTE: "This protocol may be used for sending data from user A to user B and from user B to user A, but two separate managed data paths, one for each direction, should be used in such cases."
- 4.1.3.3.4.2: "The APID shall provide the naming mechanism for the managed data path."
- Green Book 130.3-G-1 (April 2023), 2.4.2 (Unidirectional (One-Way)): "Each managed data path only provides one-way transfer from a source user application to one or more destination user applications." and "In such cases, the managed data paths for sending telemetry are separate from the managed data paths for sending commands." Section 2.4.1: "it is a common practice for the destination user application to send back a confirmation to the source user application when it has received important data (such as commands) using another managed data path in the opposite direction." Section 2.5.3: "the instrument may use managed data path 3 to return to the control system an acknowledgment of receipt of each command it has received through managed data path 2".
- **Not addressed by 133.0-B-2:** the text does not say whether the count is scoped per (APID, direction) or per managed data path, and it does not address two distinct senders using one APID. (A statement about absence in the text, checked in 133.0-B-2 EC2 and 130.3-G-1; not a ruling on what the text requires.)
- Terminology: the terms "APID Qualifier", "Path ID" and "Path Identifier" do not appear in 133.0-B-2 or 130.3-G-1. They are in Issue 1 (133.0-B-1, September 2003, Historical): 2.1.3 "Each LDP is uniquely identified by a Path ID. A Path ID consists of an Application Process Identifier (APID) and an optional APID Qualifier." Issue 1 4.1.2.4.3.3 reads "The Packet Sequence Count shall provide the sequential binary count of each Space Packet generated by the user application identified by the APID." and does not contain the "unique and independent" sentence. Do not use these terms as 133.0-B-2 vocabulary. B-2 4.1.3.4.3.3 and 4.1.3.4.3.4 carry no wording of the form "incremented modulo 16384 for each Space Packet generated with the same APID".
- Status: **reopened and resolved (Item 4 Step 4.4a, `72ee022e`, 2026-12-13).** The earlier 2026-10-21 decision (`D14`) to share APID `0x003` across commands and ACKs has been superseded: commands use `0x003` (`CmdTc`, Packet Type `1`, station → vehicle) and command acknowledgments use `0x006` (`CmdAck`, Packet Type `0`, vehicle → station), giving each managed data path a unique unidirectional APID and independent modulo-16384 sequence lane in `SpacePacketEndpoint<4>` (`133.0-B-2 §2.2.1 NOTE`, `§4.1.3.4.3.3`, `130.3-G-1 §2.4.2`).

## Space Packet time codes (CCSDS 301.0-B-4)

- **Current Starcom `NavTm` (`0x001`, Step 4.4a `72ee022e`):** `sec_hdr = 1` carries a 12-octet explicit big-endian secondary header conforming to **CCSDS 301.0-B-4 §3.2 (CUC)** and defined in `standards/TIME_STANDARD.md`:
  1. **CUC Level 2 `(4, 2)` (`P = 0x2E`, 7 octets):** agency-defined mission/boot elapsed time (`coarse_s` + `fine_16` in `1/65536 s` ticks). `kFlagsMetMission` selects mission elapsed time (zero at T0) vs. time since vehicle boot.
  2. **CUC Level 1 `(4, 0)` TAI (`P = 0x1C`, 5 octets):** CCSDS 1958-01-01 TAI epoch seconds (`gps_tai_s = gps_seconds_since_1980 + 694,656,019 s`, `kTaiGpsEpochOffsetS`), valid when `kFlagsTaiValid` is set. Ground displays convert TAI → UTC (`TAI - UTC = 37 s` current) only at the ground/UI boundary.
- **Verification:** `test/test_rc_sdu_codecs.cpp` pins byte-level big-endian encoding/decoding; `docs/gcs/yamcs/mdb/rocketchip.xml` (XTCE `660.0-B-2`) and `yamcs_mdb_parity` / `yamcs_live_xtce_oracle` verify independent ground decoding.
- **Retired pre-Starcom packets (`CcsdsEncoder`, `0x004`):** deleted in Step 4.3 (`326b6d39`).

## Annex A PICS: CCSDS 211.0-B-6 (Proximity-1 Data Link Layer)

Draft and unsigned. Book: CCSDS 211.0-B-6, Issue 6, July 2020, with Editorial Change 1 (September 2024), file `standards/ccsds/CCSDS-211.0-B-6-EC1.pdf`. Annex A is book pages A-1 to A-14. The Item, Description, Reference, Status, Values Allowed and Support columns are the annex text, copied word for word (Duke, 2026-11-25). The book's Support column stays blank. The Starcom column is the claim.

The Implementation Under Test is the Starcom core. A consumer configuration can have more exceptions. See the consumer configuration exceptions subsection after the 211.x PICS sections.

Each row has the key "211.0-B-6 DLL-n". The draft Pink Book 211.0-P-6.2 (April 2026) renumbers the annex to DLL-1 to DLL-59. Do not use "DLL-n" alone. Test pointers are under `starcom/`.

| A2.1 field | Value |
|------------|-------|
| Date of statement (DD/MM/YYYY) | 17/12/2026 (draft) |
| PICS serial number | TBD (none issued) |
| System conformance statement cross-reference | [`PICS.md`](PICS.md) and the claims table at the top of this file |
| Implementation name | `starcom::ccsds`: V-3 codec, COP-P (`CoppEndpoint`), MAC (`MacSession`), PLCW, §5 Timing & Type 2 SPDU, and Annex B codecs |
| Implementation version | Starcom 0.2.25 (`starcom/STARCOM_VERSION`), repository commit `2daebbb0`. |
| Special configuration | Sans-I/O. The caller supplies every MIB value, the clock, and the PHY inputs. No radio objects in the core. |
| Other information | Host ctest suite `starcom/tests/unit`. Tests run on the host only, not over the air. |
| Supplier | Starcom (`starcom/` directory) |
| Contact point for queries | TBD |
| Specification | CCSDS 211.0-B-6 (Issue 6, July 2020, EC 1 September 2024) |
| Have any exceptions been required? | Yes (`DLL-28` / `X108` + 8 Mandatory Gap rows `DLL-37, 38, 41..44, 169, 187`). |

Checked against the code at `2daebbb0`, 2026-12-17.

<a id="starcom-column-states"></a>

Starcom column states: `Supported` (Y; a test proves it, and the cell names the test), `Not supported` (N; optional items only), `Not applicable` (N/A), `Accepted deviation` (with the reason), `Gap` (with what is missing). "Code present, no test" is a Gap, not Supported.


#### Table 1: Version-3 Transfer Frame  (book page A-4, 18 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-1 | DLL-1 | Version-3 Transfer Frame | 3.2.1 | M |  | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-2 | DLL-2 | Transfer Frame Header | 3.2.2 | M |  | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-3 | DLL-3 | Transfer Frame Version Number | 3.2.2.2 | M | 2 | | Supported. `tests/unit/test_v3.cpp::test_encode_matches_golden`; `tests/unit/test_v3.cpp::test_reject_tfvn_unknown` |
| 211.0-B-6 DLL-4 | DLL-4 | Quality of Service Indicator | 3.2.2.3 | M | 0, 1 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-5 | DLL-5 | PDU Type ID | 3.2.2.4 | M | 0, 1 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated`; `tests/unit/test_user_defined.cpp::test_pframe_forces_dfc_packets` |
| 211.0-B-6 DLL-6 | DLL-6 | Data Field Construction ID | 3.2.2.5 | M | 0–3 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated`; `tests/unit/test_user_defined.cpp::test_reserved_dfc_not_a_service` |
| 211.0-B-6 DLL-7 | DLL-7 | SCID | 3.2.2.6 | M | 0–1023 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-8 | DLL-8 | PCID | 3.2.2.7 | M | 0, 1 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-9 | DLL-9 | Port Identifier | 3.2.2.8 | M | 0–7 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-10 | DLL-10 | Source-or-Destination Identifier | 3.2.2.9 | M | 0, 1 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-11 | DLL-11 | Frame Length | 3.2.2.10 | M | 4–2047 | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated`; `tests/unit/test_v3.cpp::test_reject_v3_length_oob` |
| 211.0-B-6 DLL-12 | DLL-12 | Frame Sequence Number (Sequence Controlled or Expedited) | 3.2.2.11 | M | 0–255 | | Supported. Expedited U-frames, PLCWs, and MAC P-frames increment `VE(S)` monotonically modulo 256 per 211.0-B-6 §3.2.2.11.3 (`copp.cpp`, `frame_sublayer.cpp`; Step 4.1c `63d19714`, closing `R-52` and `X101`). Tests: `tests/unit/test_copp.cpp::test_r52_exp_fsn_monotonic_plcw_and_uframe`, `tests/unit/test_frame_sublayer.cpp::test_r52_mac_p_frame_shares_ve_s`. |
| 211.0-B-6 DLL-13 | DLL-13 | Transfer Frame Data Field | 3.2.3 | M | 0–2043 octets | | Supported. `tests/unit/test_user_defined.cpp::test_dfc11_opaque_and_empty`; `tests/unit/test_user_defined.cpp::test_user_defined_length_oob` |
| 211.0-B-6 DLL-14 | DLL-14 | PACKETS in a U-Frame (DFC ID = 0) | 3.2.3.2 | O.1 |  | | Supported. `tests/unit/test_user_defined.cpp::test_copp_default_still_packets` test gap: test does not show Space Packets. |
| 211.0-B-6 DLL-15 | DLL-15 | SEGMENT DATA UNITS in a U-Frame (DFC ID = 1) | 3.2.3.3 | O.1 |  | | Not supported. DFC 01 is not used. The core does no reassembly. |
| 211.0-B-6 DLL-16 | DLL-16 | CCSDS RESERVED FIELD (U-Frame) (DFC ID = 2) | 3.2.3.4 | O.1 |  | | Not supported. Reserved in Table 3-1. The core gives it no service. |
| 211.0-B-6 DLL-17 | DLL-17 | USER-DEFINED DATA in a U-Frame (DFC ID = 3) | 3.2.3.5 | O.1 |  | | Supported. `tests/unit/test_user_defined.cpp::test_dfc11_opaque_and_empty`; `tests/unit/test_user_defined.cpp::test_copp_user_defined_host_loop` |
| 211.0-B-6 DLL-18 | DLL-18 | Transfer Frame Data Field Contents in a P-frame | 3.2.3.6 | M |  | | Supported. `tests/unit/test_user_defined.cpp::test_pframe_forces_dfc_packets`; `tests/unit/test_copp.cpp::test_canned_pltu_to_plcw` |

O.1 For the Transfer Frame Data Field at least one must be chosen.

#### Table 2: SPDU  (book page A-4, 6 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-19 | DLL-19 | SUPERVISORY PDU (SPDU) | 3.2.4 | M |  | | Supported. `tests/unit/test_ocf.cpp::test_plcw_roundtrip`; `tests/unit/test_mac.cpp::test_set_vr_codec` |
| 211.0-B-6 DLL-20 | DLL-20 | Fixed-length SPDU | 3.2.4.2.1 | M |  | | Supported. `tests/unit/test_ocf.cpp::test_plcw_roundtrip`; `tests/unit/test_ocf.cpp::test_plcw_zero_report` |
| 211.0-B-6 DLL-21 | DLL-21 | Variable-length SPDU | 3.2.4.4 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_hail_octets` (`test_mac.cpp:528-565`). |
| 211.0-B-6 DLL-22 | DLL-22 | Variable-Length SPDU Type 1 (Directives/Reports) | 3.2.4.2.2, B1 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_hail_octets` (`test_mac.cpp:528-565`). |
| 211.0-B-6 DLL-23 | DLL-23 | Variable-Length SPDU Type 2: Time Distribution | 3.2.4.4.3, B2 | O |  | | Supported (Track P2 `dfadc678`). `encodeType2TimeDistSpdu` / `decodeType2TimeDistSpdu` (`mac.{h,cpp}`). `tests/unit/test_mac.cpp::test_type2_time_dist_spdu_codec`, `test_section5_time_buffers_and_distribution`; `tests/unit/test_copp.cpp::test_track_p1_wrong_scid_and_multi_spdu_pframe`. |
| 211.0-B-6 DLL-24 | DLL-24 | Variable-Length SPDU Type 3: Status Reports | 3.2.4.4.4 | O |  | | Not supported. O item. No Type 3 status report SPDU. |

#### Table 3: Data Link Layer  (book page A-5, 2 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-25 | DLL-25 | Frame Sub-Layer Functions | 4.1.2 | M |  | | Supported. `tests/unit/test_copp.cpp::test_canned_pltu_to_plcw` |
| 211.0-B-6 DLL-26 | DLL-26 | Sending End Frame Selection for Output | 4.1.3 | M |  | | Supported. `macFifoSource` selects the Frame Sublayer output per §4.1.3.3 with `u_frame_last_sent` alternation and passes the choice to `coppBytesToSend` (`0b75324d`, `8621c4bb`; R-50 closed). PERSISTENCE behavior sits on DLL-28 exception X108 (4.1.3.3 note 4). Tests: `tests/unit/test_mac.cpp::test_fifo_source_sdu_or_idle_after_plcw`, `test_fifo_source_alternation`, `test_persistence_blocks_user_data_and_offers_owed_plcw`; `tests/unit/test_copp.cpp::test_copp_uframe_last_sent_alternation`; `test/test_starcom_byte_pump.cpp::UnackedFrameResentWithNoNewSdu`, `PlcwAlternatesWithResendsInS50`, `AirToSendMacSpduSetsUFrameLastSent`, `PersistenceNeedPlcwUFrameNotLastSendsOnlyPlcw`, `PersistenceNothingOwedSendsNothing`. |

#### Table 4: Medium Access Control Sublayer  (book page A-5, 6 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-27 | DLL-27 | Persistence | 4.2.2.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables`; `tests/unit/test_mac.cpp::test_set_vr_persistent` |
| 211.0-B-6 DLL-28 | DLL-28 | MAC Control Mechanisms | 4.2.2 | M |  | | Supported, exception X108. `tests/unit/test_mac.cpp::test_full_hail_tables`; `tests/unit/test_mac.cpp::test_half_and_simplex`; `tests/unit/test_mac.cpp::test_persistence_blocks_user_data_and_offers_owed_plcw` |
| 211.0-B-6 DLL-29 | DLL-29 | Directive Decoder | 4.2.3 | M |  | | Supported. `tests/unit/test_mac.cpp::test_annex_b_codecs` (`spduDirectiveType`) test gap: type checks compare the code with its own constants. |
| 211.0-B-6 DLL-30 | DLL-30 | MAC buffers | 4.2.4 | M |  | | Supported (Track P2 `dfadc678`). `SENT_TIME_BUFFER` and `RECEIVE_TIME_BUFFER` (`MacTimeBuffer`, `mac.{h,cpp}`). `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-31 | DLL-31 | SENT_TIME_BUFFER | 4.2.4.1 | M |  | | Supported (Track P2 `dfadc678`). `macRecordEgressTimeTag`, `macPollSentTimeTag` (`mac.{h,cpp}`). `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-32 | DLL-32 | RECEIVE_TIME_BUFFER | 4.2.4.2 | M |  | | Supported (Track P2 `dfadc678`). `macRecordIngressTimeTag`, `macPollReceiveTimeTag` (`mac.{h,cpp}`). `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |

#### Table 5: Data Services Sublayer  (book page A-5, 4 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-33 | DLL-33 | Send Side Functionality | 4.3.1.1 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack`; `tests/unit/test_copp.cpp::test_canned_pltu_to_plcw` |
| 211.0-B-6 DLL-34 | DLL-34 | Receive Side Functionality | 4.3.1.2 | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table`; `tests/unit/test_copp.cpp::test_canned_pltu_to_plcw` |
| 211.0-B-6 DLL-35 | DLL-35 | Order in which User Data is transferred | 4.3.2.1 | M |  | | Supported. `tests/unit/test_copp.cpp::test_copp_lossy_loop` test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-36 | DLL-36 | Two Qualities of Service | 4.3.2.2 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |

#### Table 6: I/O Interface Sublayer  (book page A-6, 15 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| | **Send Side** | | | | | | |
| 211.0-B-6 DLL-37 | DLL-37 | Accept user data for transfer | 4.4.2.1 a) | M |  | | Gap. Waiting for the user's OK. No segmentation or packet assembly. SDUs over 64 octets are refused (DFC 01 unused, D-1). Port ID, PCID and SCID are set per endpoint, not per SDU. |
| 211.0-B-6 DLL-38 | DLL-38 | Form the Frame Data Unit and the Transfer Frame Header | 4.4.2.1 b) | M |  | | Gap. Waiting for the user's OK. No segmentation or packet assembly. SDUs over 64 octets are refused (DFC 01 unused, D-1). Port ID, PCID and SCID are set per endpoint, not per SDU. |
| 211.0-B-6 DLL-39 | DLL-39 | Expedited SDU is radiated | 4.4.2.1 c) | M |  | | Supported (Track P2 `dfadc678`). `CoppSendNoticeKind::exp_radiated`, `coppExpRadiatedCount` (`copp.{h,cpp}`). `tests/unit/test_copp.cpp::test_copp_send_notices_and_separate_rx_queues`. |
| 211.0-B-6 DLL-40 | DLL-40 | Transfer of a Sequence Controlled SDU | 4.4.2.1 d) | M |  | | Supported (Track P2 `dfadc678`). `CoppSendNoticeKind::seq_transferred`, `coppSeqTransferredCount` (`copp.{h,cpp}`). `tests/unit/test_copp.cpp::test_copp_send_notices_and_separate_rx_queues`. |
| | **Receive Side** | | | | | | |
| 211.0-B-6 DLL-41 | DLL-41 | Output SDUs | 4.4.2.2 a) | M |  | | Gap. Waiting for the user's OK. No segmentation or packet assembly. SDUs over 64 octets are refused (DFC 01 unused, D-1). Port ID, PCID and SCID are set per endpoint, not per SDU. |
| 211.0-B-6 DLL-42 | DLL-42 | Assemble segments/verify packets | 4.4.2.2 b) | M |  | | Gap. Waiting for the user's OK. No segmentation or packet assembly. SDUs over 64 octets are refused (DFC 01 unused, D-1). Port ID, PCID and SCID are set per endpoint, not per SDU. |
| 211.0-B-6 DLL-43 | DLL-43 | Deliver only complete packets | 4.4.2.2 c) | M |  | | Gap. Waiting for the user's OK. No segmentation or packet assembly. SDUs over 64 octets are refused (DFC 01 unused, D-1). Port ID, PCID and SCID are set per endpoint, not per SDU. |
| 211.0-B-6 DLL-44 | DLL-44 | Deliver the packets/user-defined data | 4.4.2.2 d) | M |  | | Gap. Waiting for the user's OK. No segmentation or packet assembly. SDUs over 64 octets are refused (DFC 01 unused, D-1). Port ID, PCID and SCID are set per endpoint, not per SDU. |
| | **Interface to the Lower Sublayers** | | | | | | |
| 211.0-B-6 DLL-45 | DLL-45 | SDUs to appropriate Queues (Sequence or Expedited) | 4.4.3.1 | M |  | | Supported, not yet tested. `coppSubmitSdu` (`copp.cpp:427-432`) puts each SDU in `exp_q` or `seq_q` by QoS via `coppHoldSubmit` (`copp.cpp:388-423`). |
| 211.0-B-6 DLL-46 | DLL-46 | Existence of Expedited queue and Sequence Controlled queue | 4.4.3.1 | M |  | | Supported (Track P2 `dfadc678`). Separate TX (`exp_q`, `seq_q`) and RX (`rx_exp`, `rx_q`, `coppTakeExpeditedSdu`, `coppTakeSeqSdu`) queues. `tests/unit/test_copp.cpp::test_copp_send_notices_and_separate_rx_queues`. |
| 211.0-B-6 DLL-47 | DLL-47 | Association between SDU and frame sequence number | 4.4.3.3 | M |  | | Supported, not yet tested. One SDU per frame; `sent[]` keeps the FSN next to `sent_payload` (`copp.cpp:190-191`, `687-696`). |
| 211.0-B-6 DLL-48 | DLL-48 | Evaluation of NNR for complete SDU transfer | b) | M |  | | Supported, not yet tested. NN(R) releases acked SDUs (`copp.cpp:52-72`, `220-229`). Reference: 4.4.3.3 b) (printed as "b)"). |
| | **I/O Sublayer Queues and Control Signals** | | | | | | |
| 211.0-B-6 DLL-49 | DLL-49 | Data units stored within the Sequence Controlled Frame queue | 4.4.4.1 | M |  | | Supported, not yet tested. The Sequence Controlled frame-available flag is `seq_n != 0`, passed to `fopPNeedFrame` (`copp.cpp:740`). |
| 211.0-B-6 DLL-50 | DLL-50 | Data units stored within the Expedited Frame queue | 4.4.4.2 | M |  | | Supported, not yet tested. The Expedited frame-available flag is `exp_full`, passed to `fopPNeedFrame` (`copp.cpp:740`). |
| 211.0-B-6 DLL-51 | DLL-51 | Frame extraction from either queue | 4.4.4.3 | M |  | | Supported, not yet tested. `coppTakePayload` removes the frame from the queue for good (`copp.cpp:668-704`). |

#### Table 7: Proximity-1 Timing Services  (book page A-7, 13 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| | **Time Tag Recording** | | | | | | |
| 211.0-B-6 DLL-52 | DLL-52 | Time Tagged Bit | 5.2.1 | M |  | | Supported (Track P2 `dfadc678` + Stage 4a `da86975a`, `265258ee`). Trailing bit of ASM at transceiver capture point (`PIO1` `DCLK` / coded symbol). `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`, `test_cs_stream.cpp`, `scripts/stage4a_time_bench.py`. |
| 211.0-B-6 DLL-53 | DLL-53 | Time Tag Event | 5.2.2 | M |  | | Supported (Track P2 `dfadc678` + Stage 4a `da86975a`). Egress/ingress capture records clock + FSN + QoS (`MacTimeTag`). `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-54 | DLL-54 | Time Tags relationship to time reference point | 5.2.3 | M |  | | Supported (Track P2 `dfadc678` + Stage 4a `265258ee`). Calibrated `fsk_time_cal.h` offsets adjust capture to air reference (`11/11` `< 1 ms` live in `scripts/stage4a_time_bench.py`). `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-55 | DLL-55 | Enterprise defined time reference point | 5.2.4 | M |  | | Supported (Stage 4a `da86975a`, `standards/TIME_STANDARD.md`). Defined at `PIO1` `DCLK` ASM edge + calibrated RF modem latency. `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-56 | DLL-56 | Operational Mode | 5.2.5 | M |  | | Supported (Track P2 `dfadc678`). Inactive `mode` rejects all timing capture and distribution operations. `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-57 | DLL-57 | Initiate Time Tag Collection | 5.2.6 | M |  | | Supported (Track P2 `dfadc678`). `macRequestTimeSample`, `macTimeTaggingActive`, `macSetContinuousTimeTag`, `macOnTimeSampleDirective`. `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-58 | DLL-58 | Capture and Package Time Tags + Meta Data | 5.2.7 | M |  | | Supported (Track P2 `dfadc678`). `macRecordEgressTimeTag`/`macRecordIngressTimeTag` package `MacTimeTag` (`time_tag, fsn, qos_expedited, egress`). `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-59 | DLL-59 | Time Correlation Process | 5.3 | O |  | | Supported (system integration in Stage 4a `da86975a`, `265258ee`; `ao_telemetry.cpp` + `fsk_time_cal.h` correlate `SENT_TIME_BUFFER` / `RECEIVE_TIME_BUFFER` + `TimeDistSpdu`; live `11/11` `< 1 ms` in `scripts/stage4a_time_bench.py`; core provides §5 buffers & Type 2 codec tested in `test_mac.cpp::test_section5_time_buffers_and_distribution`). |
| | **Transferring Time to a Remote Asset** | | | | | | |
| 211.0-B-6 DLL-60 | DLL-60 | Time Distribution | 5.4.1 | M |  | | Supported (Track P2 `dfadc678`). `macQueueTimeDistribution`, `macOnTimeDistributionReceived`. `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-61 | DLL-61 | Compute Enterprise Time | 5.4.2.1 | O |  | | Supported (system integration in Stage 4a `da86975a`: `ao_telemetry.cpp` + `rc_sdu_codecs.cpp` CUC TAI clock + GPS offset + `DiagTm` `0x002`; caller supplies computed `TimeDistSpdu` to `macQueueTimeDistribution`). |
| 211.0-B-6 DLL-62 | DLL-62 | Send Side: Formulate Time Distribution Directive | 5.4.2.2 | M |  | | Supported (Track P2 `dfadc678`). `encodeType2TimeDistSpdu`, `macQueueTimeDistribution`. `tests/unit/test_mac.cpp::test_type2_time_dist_spdu_codec`, `test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-63 | DLL-63 | Send Side: Transmit Time Distribution Directive | 5.4.2.3 | M |  | | Supported (Track P2 `dfadc678`). `macFifoSource`, `macCopySpdu` emit 16-octet Type 2 SPDU. `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-64 | DLL-64 | Receive Side: Time Distribution Directive | 5.4.2.4 | M |  | | Supported (Track P2 `dfadc678`). `macOnTimeDistributionReceived`, `macLastRxTimeDistribution`, `MacNotify::time_distribution_rx`. `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |

#### Table 8: State Control Variables  (book page A-7, 4 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-65 | DLL-65 | Mode | 6.2.2.1 | M | inactive, connecting-T, connecting-L, active | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-66 | DLL-66 | DUPLEX | 6.2.2.2 | M | full, half, simplex transmit, simplex receive | | Supported. `tests/unit/test_mac.cpp::test_half_and_simplex`; `tests/unit/test_mac.cpp::test_set_duplex_s1_only` |
| 211.0-B-6 DLL-67 | DLL-67 | TRANSMIT | 6.2.2.3 | M | on, off | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-68 | DLL-68 | SUB-STATE | 6.2.2.4 | M | 0-7 | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |

#### Table 9: Operational Control Variables  (book page A-8, 10 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-69 | DLL-69 | Session Termination | 6.2.3.1 | M | 0–5 | | Supported. `tests/unit/test_mac.cpp::test_half_s55_e57_enter_s1` |
| 211.0-B-6 DLL-70 | DLL-70 | COMM_CHANGE | 6.2.3.2 | M | 0–5 | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_ok`; `tests/unit/test_mac.cpp::test_half_comm_change_split_rx_tx_no_echo`. Split RX/TX (`E64` caller RX, `E69` responder TX+RX, `E68` caller TX; echo removed in Step 1b `e7c49ed7`). |
| 211.0-B-6 DLL-71 | DLL-71 | SYMBOL_INLOCK_STATUS | 6.2.3.3 | M | 0, 1 | | Supported. `tests/unit/test_mac.cpp::test_valid_frame_s48_e17` (E16). Core input `macSetSymbolInlock`. |
| 211.0-B-6 DLL-72 | DLL-72 | Modulation | 6.2.3.4 | M | on, off | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-73 | DLL-73 | Persistence | 4.2.2.2 | M | true, false | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables`; `tests/unit/test_mac.cpp::test_set_vr_persistent` |
| 211.0-B-6 DLL-74 | DLL-74 | NEED_PLCW and NEED_STATUS_REPORT | 6.2.3.6 | M | true, false | | Supported. `tests/unit/test_copp.cpp::test_copp_lossy_loop`, `test_copp_plcw_clears_both_flags`; `tests/unit/test_mac.cpp::test_half_s55_e57_enter_s1`. NEED_STATUS_REPORT is selected with the PLCW; both flags clear when the PLCW is selected (6.2.3.6.2). There is no Type 3 report (DLL-24). test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-75 | DLL-75 | REMOTE_SCID_BUFFER | 6.2.3.7 | M | 0–1023 | | Supported (Track P1 `2daebbb0`). `MacSession::remote_scid_buffer` seeded from `MacMib::remote_scid`. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-76 | DLL-76 | COMMUNICATION_VALUE_BUFFER | 6.2.3.8 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_ok` (`pending_cv`) |
| 211.0-B-6 DLL-77 | DLL-77 | RECEIVING_SCID_BUFFER | 6.2.3.9 | M | 0–1023 | | Supported (Track P1 `2daebbb0`, closes `F-4`). `MacSession::receiving_scid_buffer` with `macSetReceivingScidBuffer` and `Test_Source` auto-latch. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-78 | DLL-78 | RECEIVING_PCID_BUFFER | 6.2.3.10 | M | 0, 1 | | Supported (Track P1 `2daebbb0`, closes `F-5`). `MacSession::receiving_pcid_buffer` / `receiving_pcid_valid` latched on valid RX frame. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |

#### Table 10: Elements and Events That Affect State Status  (book page A-8, 6 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-79 | DLL-79 | Interval_Clock | 6.3.1.1.1 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables`. The caller supplies `now` in Tick. test gap: nothing checks Interval_Clock. |
| 211.0-B-6 DLL-80 | DLL-80 | WAIT TIMER (WT) and Associated Events | 6.3.1.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-81 | DLL-81 | CARRIER_LOSS_TIMER and Associated Events | 6.3.1.3 | M |  | | Supported. `updateCarrierLossTimer` implements the four §6.3.1.3.2 load conditions and §6.3.1.3.3 reset (Step 3b `2b1e8b44`, `R-58` closed). `tests/unit/test_mac.cpp::test_carrier_loss_caller` (full duplex E80) and `test_half_e85_*` (half duplex E85). |
| 211.0-B-6 DLL-82 | DLL-82 | PLCW TIMER and Associated Events | 6.3.1.4 | M |  | | Supported. The timer sets NEED_PLCW on expiry (6.3.1.4.2) and reloads from PLCW_Repeat_Interval on expiry and when a PLCW is selected (6.3.1.4.3; `coppSendPlcw` sets `CoppSysVars::plcw_timer_reload` at selection, `macApplyPlcwTimerReload` applies it). `tests/unit/test_mac.cpp::test_plcw_repeat_arms`, `test_plcw_timer_reloads_on_plcw`, `test_plcw_timer_reload_beats_expiry`, `test_plcw_timer_reload_interval_zero`; `tests/unit/test_copp.cpp::test_copp_plcw_sets_timer_reload`; `test/test_starcom_byte_pump.cpp::PlcwSendReloadsPlcwTimerInPump`. Fault-path limit (Duke, 2026-12-08): reload is at selection (on the safe side of 6.2.4.19.1), and on a TX timeout, failed held start, failed register write, or uninitialized radio a selected PLCW does not radiate, so after recovery the next PLCW can be up to one extra PLCW_Repeat_Interval late (moving reload to a radiated notice is a future item). |
| 211.0-B-6 DLL-83 | DLL-83 | OUTPUT FIFO | 6.3.2.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` (`macOnFifoEmpty`) |
| 211.0-B-6 DLL-84 | DLL-84 | NO_FRAMES_PENDING | 6.3.2.3 | M |  | | Supported. `macHasSelectableFrame` + `pump_check_no_frames_pending` (`R-55` closed in Step 1b `e7c49ed7`). `tests/unit/test_mac.cpp::test_half_token_octets` (`macOnNoFramesPending`); `test/test_starcom_byte_pump.cpp::R55NoFramesPendingWaitsForTxBusyAndOwedPlcw`. |

#### Table 11: Directives  (book page A-9, 15 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-85 | DLL-85 | Local Directives | 6.3.3.1 | M |  | | Supported (Track P1 `2daebbb0` closed `DLL-92`; `DLL-86` to `DLL-92` all Supported). `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-86 | DLL-86 | SET MODE | 6.3.3.1.1 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-87 | DLL-87 | SET INITIALIZE MODE | 6.3.3.1.1.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_s1_initialize` test gap: no forced entry from another state. |
| 211.0-B-6 DLL-88 | DLL-88 | Local COMM_CHANGE (LCCD) | 6.3.3.1.3 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_ok` |
| 211.0-B-6 DLL-89 | DLL-89 | LOAD COMMUNICATIONS VALUE BUFFER | 6.3.3.1.4 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_ok` (`macLoadPendingCommValue`) |
| 211.0-B-6 DLL-90 | DLL-90 | LOCAL_NO_MORE_DATA (LNMD) | 6.3.3.1.5 | O |  | | Supported. `tests/unit/test_mac.cpp::test_half_s55_e57_enter_s1` (`macLocalNoMoreData`) |
| 211.0-B-6 DLL-91 | DLL-91 | SET DUPLEX | 6.3.3.1.6 | M |  | | Supported. `tests/unit/test_mac.cpp::test_set_duplex_s1_only` |
| 211.0-B-6 DLL-92 | DLL-92 | SET RECEIVING SCID BUFFER | 6.3.3.1.7 | M |  | | Supported (Track P1 `2daebbb0`, closes `F-4`). `macSetReceivingScidBuffer` pre-loads `receiving_scid_buffer` across `enterS1`. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-93 | DLL-93 | READ STATUS | 6.3.3.1.8 | O |  | | Not supported. O item. No READ STATUS directive. The caller reads `MacSession`. |
| 211.0-B-6 DLL-94 | DLL-94 | Remote directives | 6.3.3.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_hail_octets`; `tests/unit/test_mac.cpp::test_half_token_octets`; `tests/unit/test_mac.cpp::test_half_remote_comm_change_echo` |
| 211.0-B-6 DLL-95 | DLL-95 | SET TRANSMITTER PARAMETERS directive | 6.3.3.2.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_hail_octets`. The core does not enact the 211.1 fields. |
| 211.0-B-6 DLL-96 | DLL-96 | SET RECEIVER PARAMETERS directive | 6.3.3.2.3 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_hail_octets`. The core does not enact the 211.1 fields. |
| 211.0-B-6 DLL-97 | DLL-97 | SET PL_EXTENSIONS directive | 6.3.3.2.4 | M |  | | Supported. `tests/unit/test_mac.cpp::test_annex_b_codecs`; `tests/unit/test_mac.cpp::test_hail_queue_pl_extensions`. The core packs the fields as the caller gives them. |
| 211.0-B-6 DLL-98 | DLL-98 | The Set CONTROL PARAMETERS directive (Time Sample Field) | 6.3.3.2.5 | M |  | | Supported (Track P2 `dfadc678`). `macRequestTimeSample`, `macOnTimeSampleDirective`, `encodeSetControl`/`decodeSetControl`. `tests/unit/test_mac.cpp::test_annex_b_codecs`, `test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-99 | DLL-99 | Initialized values of Proximity-1 control variables | Table 6-6 | M |  | | Supported. `tests/unit/test_mac.cpp::test_s1_initialize`; `tests/unit/test_mac.cpp::test_half_s55_e57_enter_s1` (`applyTable66`) |

#### Table 12: Duplex/Simplex Operations  (book page A-9, 3 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-100 | DLL-100 | Full duplex operations | 6.4.2, Tables 6-7, 6-8, 6-9 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables`; `test_valid_frame_s48_e17`; `test_r49_full_duplex_e14_e15_comm_change_queue_and_retry`; `test_r49_full_duplex_e21_e24_rnmd_queue_and_s40_fifo_empty`. `R-49` fixed `E14`/`E15` `COMM_CHANGE` and `E21`/`E24` `RNMD` MAC queue handling (`S40` / `S48` / `E17`). Rocket Chip uses half duplex on SX1276/RFM95. |
| 211.0-B-6 DLL-101 | DLL-101 | Half duplex operations | 6.4.3, Table 6-10, 6-11, 6-12 | O |  | | Supported. Half-duplex `E64`–`E69` split RX/TX, `E47`, `No_Frames_Pending`, `E83`–`E85`, and `CARRIER_LOSS_TIMER` closed in Steps 1–3 (`e7c49ed7`, `2b1e8b44`, `c7bdb8e8`). `tests/unit/test_mac.cpp::test_half_*`, `test_starcom_prox.cpp`, `test_starcom_comm_change.cpp`. |
| 211.0-B-6 DLL-102 | DLL-102 | Simplex operations | 6.4.4, Table 6-13 | O |  | | Supported. `tests/unit/test_mac.cpp::test_half_and_simplex`; `tests/unit/test_user_defined.cpp::test_simplex_no_hail` |

#### Table 13: Interfaces with the Physical Layer  (book page A-10, 12 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-103 | DLL-103 | Output Interfaces | 6.5.1 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` (`macPhy`) |
| 211.0-B-6 DLL-104 | DLL-104 | The TRANSMIT parameter | 6.5.1.1 | M | On, Off | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-105 | DLL-105 | Frame output | 6.5.1.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_hail_octets`; `tests/unit/test_copp.cpp::test_canned_pltu_to_plcw` |
| 211.0-B-6 DLL-106 | DLL-106 | The MODULATION parameter | 6.5.1.3 | M | On, Off | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-107 | DLL-107 | Input interfaces | 6.5.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_e48_e49_carrier`; `tests/unit/test_mac.cpp::test_valid_frame_s48_e17` (`macSetCarrierAcquired`, `macSetSymbolInlock`). The caller supplies the inputs. |
| | **Sending Operations** | | | | | | |
| 211.0-B-6 DLL-108 | DLL-108 | Session Establishment | 6.6.1 | M |  | | Supported (Track P1 `2daebbb0`, closes `F-6`). Hailing + `6.6.1.2` source SCID latch/validation via `Test_Source` and `RECEIVING_SCID_BUFFER`. `tests/unit/test_mac.cpp::test_full_hail_tables`, `test_half_and_simplex`, `test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-109 | DLL-109 | Reset NEED_PLCW or NEED_STATUS_REPORT | 6.2.3.6.2–6.2.3.6.2 | M | True, False | | Supported. `coppSendPlcw` clears both `need_plcw` and `need_status_report` when a PLCW is selected for output (211.0-B-6 §6.2.3.6.2; `0b75324d`); the PLCW is the status report because no Type 3 report exists (DLL-24). `tests/unit/test_copp.cpp::test_copp_plcw_clears_both_flags`, `tests/unit/test_mac.cpp::test_fifo_source_sdu_or_idle_after_plcw`. test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-110 | DLL-110 | Setting No_Frames_Pending | 6.3.2.3 | M | True, False | | Supported. `macHasSelectableFrame` + `pump_check_no_frames_pending` (`R-55` closed). `tests/unit/test_mac.cpp::test_half_token_octets`; `test/test_starcom_byte_pump.cpp::R55NoFramesPendingWaitsForTxBusyAndOwedPlcw`. |
| 211.0-B-6 DLL-111 | DLL-111 | Setting OUTPUT_FIFO=empty | 6.3.2.2 | M | True, False | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| | **Receiving Operations** | | | | | | |
| 211.0-B-6 DLL-112 | DLL-112 | Frame Reception | 6.7.1 | M |  | | Supported. `tests/unit/test_copp.cpp::test_canned_pltu_to_plcw` |
| 211.0-B-6 DLL-113 | DLL-113 | Frame Validation Criteria | 6.7.2 | M |  | | Supported (Track P1 `2daebbb0`, closes `F-6`). a) `test_v3.cpp::test_reject_tfvn_unknown`; b) wrong destination SCID rejected in `test_copp.cpp::test_track_p1_wrong_scid_and_multi_spdu_pframe`; c) `macValidateRxFrame` source check in `test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-114 | DLL-114 | Validated Frame Processing | 6.7.3 | M |  | | Supported (Track P1 `2daebbb0`, closes `R-38`). U-frames (`test_canned_pltu_to_plcw`) and multi-SPDU P-frames delimiting Fixed PLCW + Type 1 + Type 2 SPDUs via Format ID bit (`nextSpdu` / `coppReceiveV3`). `tests/unit/test_copp.cpp::test_track_p1_wrong_scid_and_multi_spdu_pframe`. |

#### Table 14: Communication Operations Procedure for Proximity Links COP-P  (book page A-11, 26 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-115 | DLL-115 | Implement COP-P Protocol | 7, 4.3.3 | M |  | | Supported. `tests/unit/test_copp.cpp` (all tests). The "COP-P procedures" row records 19 of 22 §7 shalls UNVERIFIED (audit 2026-10-29). |
| 211.0-B-6 DLL-116 | DLL-116 | DATA SERVICES OPERATIONS (COP-P): Modulo-256 counters will be used for sequence number in the COP-P protocol | 7 | M |  | | Supported. `tests/unit/test_copp.cpp::test_seq_compare` test gap: no V(S) wrap test. |
| 211.0-B-6 DLL-117 | DLL-117 | SENDING PROCEDURES (FOP-P) | 7.2 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |
| 211.0-B-6 DLL-118 | DLL-118 | The FOP-P Sent Frame Queue | 7.2.1 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |
| | **FOP-P Variables** | | | | | | |
| 211.0-B-6 DLL-119 | DLL-119 | VE(S) | 7.2.2 a) | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |
| 211.0-B-6 DLL-120 | DLL-120 | V(S) | 7.2.2 b) | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |
| 211.0-B-6 DLL-121 | DLL-121 | VV(S) | 7.2.2 c) | M |  | | Supported. `tests/unit/test_copp.cpp::test_copp_lossy_loop` test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-122 | DLL-122 | N(R): | 7.2.2 d) | M |  | | Supported. `tests/unit/test_copp.cpp::test_copp_lossy_loop` test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-123 | DLL-123 | NN(R): | 7.2.2 e) | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |
| 211.0-B-6 DLL-124 | DLL-124 | R(R): | 7.2.2 f) | M |  | | Supported. `tests/unit/test_copp.cpp::test_copp_lossy_loop` test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-125 | DLL-125 | RR(R): | 7.2.2 g) | M |  | | Supported. `FopP::rr_r`, `copp.cpp` `plcwValid`, SE2, SE4; verified by `tests/unit/test_copp.cpp::test_r51_fop_p_s2_se2_no_s1_store_and_resync_response` (closes `X45`). |
| 211.0-B-6 DLL-126 | DLL-126 | NEED_PLCW/NEED_STATUS_REPORT | 7.2.2 h) | M |  | | Supported. `tests/unit/test_copp.cpp::test_copp_lossy_loop` test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-127 | DLL-127 | SYNCH_TIMER | 7.2.2 i) | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_invalid_plcw_and_timer` |
| 211.0-B-6 DLL-128 | DLL-128 | RESYNC | 7.2.2 j) | M |  | | Supported. `tests/unit/test_mac.cpp::test_set_vr_persistent` |
| 211.0-B-6 DLL-129 | DLL-129 | FOP-P General Procedures | 7.2.3.1 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |
| 211.0-B-6 DLL-130 | DLL-130 | Set V(R) persistent activity | 7.2.3.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_set_vr_persistent` |
| 211.0-B-6 DLL-131 | DLL-131 | Configure the SET V(R) persistent activity | 7.2.3.2.1 | M |  | | Supported (Track P2 `dfadc678`). `MacMib::{resync_waiting_period, resync_lifetime}` and `CoppMib::resync_local` tested across repeat & abort path. `tests/unit/test_mac.cpp::test_mib_p2_untested_rows_dll131_160_176_177_179`. |
| 211.0-B-6 DLL-132 | DLL-132 | Execute the SET V(R) persistent activity | 7.2.3.2.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_set_vr_persistent`; `tests/unit/test_mac.cpp::test_inbound_set_vr` |
| 211.0-B-6 DLL-133 | DLL-133 | FOP-P State Table | 7.2.3.3 | M |  | | Supported. `fopPOnPlcw` in `S2` checks only `Resync_Response` (`R(R)=false && N(R)==NN(R)`) without running `S1` Store actions (`R-51`), and `fopPHandleRequest` / `coppHandleRequest` implement `SE5` (`Set Transmission_Window`), `SE6` (`Set Synch_Timeout`), `SE7` (`Reset`), and `SE8` (`Invalid Request`) across `S1`/`S2` (`R-53`). Verified by `tests/unit/test_copp.cpp::test_r51_fop_p_s2_se2_no_s1_store_and_resync_response` and `test_r53_fop_p_se5_se6_se7_se8_requests` (closes `X47`). |
| 211.0-B-6 DLL-134 | DLL-134 | DATA SERVICES RECEIVING OPERATIONS | 7.3 | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table` |
| 211.0-B-6 DLL-135 | DLL-135 | FARM-P STATE TABLE | 7.3.1 | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table`; `tests/unit/test_mac.cpp::test_inbound_set_vr` (RE2) |
| | **INTERNAL FARM-P PARAMETERS** | | | | | | |
| 211.0-B-6 DLL-136 | DLL-136 | V(R): | 7.3.2 a) | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table` |
| 211.0-B-6 DLL-137 | DLL-137 | R(S): | 7.3.2 b) | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table` |
| 211.0-B-6 DLL-138 | DLL-138 | N(S): | 7.3.2 c) | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table` |
| 211.0-B-6 DLL-139 | DLL-139 | EXPEDITED_FRAME_COUNTER | 7.3.2 d) | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table` |
| 211.0-B-6 DLL-140 | DLL-140 | INTERFACE TO THE I/O SUBLAYER | 7.3.3 | M |  | | Supported. `coppReceiveV3` / `coppReceiveUslp` deliver accepted frames directly through the caller-supplied `CoppRxSink` without a fixed 64-octet receive-queue drop ceiling (supporting up to `kV3DataMax`; Step 4.1c `63d19714`, closing `R-47` and `X98`). Test: `tests/unit/test_copp.cpp::test_r47_direct_rx_sink_no_drops_and_full_v3_max`. |

#### Table 15: Input/Output Sublayer Operations  (book page A-11, 2 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-141 | DLL-141 | Sending Operations | 8.2 | M |  | | Supported (Track P2 `dfadc678`). `CoppSendNoticeKind::exp_radiated` / `seq_transferred` notify supplier via `coppSetSendNoticeSink`. `tests/unit/test_copp.cpp::test_copp_send_notices_and_separate_rx_queues`. |
| 211.0-B-6 DLL-142 | DLL-142 | Receiving Operations | 8.3 | M |  | | Supported (Track P2 `dfadc678`). Separate `exp` / `seq` queues and port-aware delivery (`coppSetPortRxSink`, `PortId`). `tests/unit/test_copp.cpp::test_copp_send_notices_and_separate_rx_queues`. |

#### Table 16: Variable-length Supervisory Protocol Data Field Formats  (book page A-12, 7 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-143 | DLL-143 | SET TRANSMITTER PARAMETERS Directive | B1.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_annex_b_codecs` test gap: type checks compare the code with its own constants. |
| 211.0-B-6 DLL-144 | DLL-144 | SET CONTROL PARAMETERS Directive | B1.3 | M |  | | Supported. `tests/unit/test_mac.cpp::test_annex_b_codecs` test gap: type checks compare the code with its own constants. |
| 211.0-B-6 DLL-145 | DLL-145 | SET RECEIVER PARAMETERS Directive | B1.4 | M |  | | Supported. `tests/unit/test_mac.cpp::test_annex_b_codecs` test gap: type checks compare the code with its own constants. |
| 211.0-B-6 DLL-146 | DLL-146 | SET V(R) Directive | B1.5 | M |  | | Supported. `tests/unit/test_mac.cpp::test_set_vr_codec`. See DLL-114 for the decode-order note. test gap: type checks compare the code with its own constants. |
| 211.0-B-6 DLL-147 | DLL-147 | REPORT REQUEST Directive | B1.6 | O |  | | Not supported. O item. No REPORT REQUEST directive. |
| 211.0-B-6 DLL-148 | DLL-148 | SET PL EXTENSIONS Directive | B1.7 | M |  | | Supported. `tests/unit/test_mac.cpp::test_annex_b_codecs`; `tests/unit/test_mac.cpp::test_hail_queue_pl_extensions`. test gap: type checks compare the code with its own constants. |
| 211.0-B-6 DLL-149 | DLL-149 | REPORT SOURCE SPACECRAFT ID Directive | B1.8 | O |  | | Not supported. O item. No REPORT SOURCE SPACECRAFT ID directive. |

#### Table 17: Management Information Base Parameters (alphabetical)  (book page A-13, 36 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-150 | DLL-150 | Acquisition_Idle_Duration | 6.2.4.4 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables`. The MAC uses the duration. The C&S Idle PN pattern is not generated (see the "C&S Idle / Acquisition / Tail sequence" row, audit F-1). |
| 211.0-B-6 DLL-151 | DLL-151 | Carrier_Loss_Timer_Duration | 6.2.4.6 | M |  | | Supported. `tests/unit/test_mac.cpp::test_carrier_loss_caller` and half-duplex `E85` tests (`test_half_e85_*`, `test_carrier_loss_*`). See DLL-81. |
| 211.0-B-6 DLL-152 | DLL-152 | Carrier_Only_Duration | 6.2.4.3 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` |
| 211.0-B-6 DLL-153 | DLL-153 | Comm_Change_Lifetime | 6.2.4.10 | M | | | Supported. Project decision (not a CCSDS 211.0-B-6 mandate): Rocket Chip sets `kCommChangeLifetime = 1` repeat (`2` sends) to stay strictly below `Maximum_Failed_Token_Passes = 3` (`comm_change_lifetime + 1 < maximum_failed_token_passes`). `tests/unit/test_mac.cpp::test_half_comm_change_lifetime_repeats`; `tests/unit/test_mac.cpp::test_half_comm_change_token_aborts_at_lifetime`. Core default 0. |
| 211.0-B-6 DLL-154 | DLL-154 | Comm_Change_Notification | 6.2.4.9 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_ok`; `tests/unit/test_mac.cpp::test_half_comm_change_token_aborts_at_lifetime` |
| 211.0-B-6 DLL-155 | DLL-155 | Comm_Change_Response | 6.2.4.8 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_ok` (E68); `tests/unit/test_mac.cpp::test_valid_frame_s48_e17` (E17) |
| 211.0-B-6 DLL-156 | DLL-156 | Comm_Change_Waiting_Period | 6.2.4.7 | M |  | | Supported (Track P2 `dfadc678`, closes `F-7`). `MacMib::comm_change_waiting_period` drives `E67` `S58 -> S62` wait timer. `tests/unit/test_mac.cpp::test_comm_change_waiting_period_dll156`. |
| 211.0-B-6 DLL-157 | DLL-157 | Hail_Lifetime | 6.2.4.14 | M |  | | Supported. `tests/unit/test_mac.cpp::test_hail_lifetime_fail_keeps_hail_fail`, `test_hail_ok_stops_hail_lifetime` (W5 `747db984`, `R-48` closed). |
| 211.0-B-6 DLL-158 | DLL-158 | Hail_Notification | 6.2.4.13 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables` (`hail_ok`), `test_hail_lifetime_fail_keeps_hail_fail` (`hail_fail`, W5 `747db984`). |
| 211.0-B-6 DLL-159 | DLL-159 | Hail_Response | 6.2.4.12 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables`; `tests/unit/test_mac.cpp::test_half_and_simplex` |
| 211.0-B-6 DLL-160 | DLL-160 | Hail_Wait_Duration | 6.2.4.11 | M |  | | Supported (Track P2 `dfadc678`). `S36 -> S11` / `S35 -> S31` (`hail_repeat`) exact tick boundary verified. `tests/unit/test_mac.cpp::test_mib_p2_untested_rows_dll131_160_176_177_179`. |
| 211.0-B-6 DLL-161 | DLL-161 | Hailing_Channel | 6.2.4.15 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_and_revert`. The core holds the values in `hail_cv` (SET TX/RX fields). The consumer enacts them. test gap: test never touches `hail_cv`. |
| 211.0-B-6 DLL-162 | DLL-162 | Hailing_Data_Rate | 6.2.4.16 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_comm_change_and_revert`. The core holds the values in `hail_cv` (SET TX/RX fields). The consumer enacts them. test gap: test never touches `hail_cv`. |
| 211.0-B-6 DLL-163 | DLL-163 | Interval_Clock | 6.3.1.1.1 | M |  | | Supported. `tests/unit/test_mac.cpp::test_full_hail_tables`. The caller supplies `now` in Tick. test gap: nothing checks Interval_Clock. |
| 211.0-B-6 DLL-164 | DLL-164 | Local_PCID | 3.2.2.7 | M |  | | Supported. `tests/unit/test_copp.cpp::test_farm_p_table` (PCID in the PLCW). Fact: `MacMib::local_pcid` exists, but `mac.cpp` does not read it. |
| 211.0-B-6 DLL-165 | DLL-165 | Local_Spacecraft_ID | 3.2.2.9.3 | M |  | | Supported (Track P1 `2daebbb0`). Rejects mismatched destination SCID in both COP-P and MAC validation. `tests/unit/test_copp.cpp::test_track_p1_wrong_scid_and_multi_spdu_pframe`; `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-166 | DLL-166 | Maximum_Failed_Token_Passes | 6.4.3, Table 6-10 | O | | | Supported. Project decision (not a CCSDS 211.0-B-6 mandate): Rocket Chip derives `3` turns on default LoRa from `MissionProfile::los_timeout_s = 7.0 s` and active token cycle (`2614 ms`). `tests/unit/test_mac.cpp::test_half_e83_rehail`; `tests/unit/test_mac.cpp::test_half_e83_responder_listens`. |
| 211.0-B-6 DLL-167 | DLL-167 | Maximum_Frame_Length | 3.2.3.1 | M |  | | Supported (Stage 1A `774666ad`). Dynamic MIB `CoppMib::maximum_frame_length` and `MacMib::maximum_frame_length` (`248 B` LoRa / `2048 B` FSK). `tests/unit/test_copp.cpp::test_dll167_maximum_frame_length_rx_and_tx`; `tests/unit/test_mac.cpp::test_mac_dynamic_maximum_frame_length`. |
| 211.0-B-6 DLL-168 | DLL-168 | Maximum_Packet_Size | 4.4.2.1 | M |  | | Supported. `CoppMib::max_packet_size` MIB parameter added and enforced independently of `Transmission_Window` (Step 4.1c `63d19714`, closing `X56`). Test: `tests/unit/test_copp.cpp::test_dll168_maximum_packet_size_and_tx_window_decoupling`. |
| 211.0-B-6 DLL-169 | DLL-169 | Persistence_Wait_Time | 6.4.2, Table 6-8 | M |  | | Gap, no plan step. Code present: `MacMib::persistence_wait_time` loads the wait at E15 (`mac.cpp`). No test reaches E15. |
| 211.0-B-6 DLL-170 | DLL-170 | PLCW_Repeat_Interval | 6.2.4.19 | M |  | | Supported. The PLCW TIMER is loaded with PLCW_Repeat_Interval on expiry and on PLCW selection (6.2.4.19.1, 6.3.1.4.3). 0 = infinite (6.2.4.19.2). `flight_mac_mib` sets it to the vehicle Send_Duration. `tests/unit/test_mac.cpp::test_plcw_repeat_arms`, `test_plcw_timer_reloads_on_plcw`, `test_plcw_timer_reload_interval_zero`. Same fault-path limit as DLL-82 (reload is at selection, on the safe side of 6.2.4.19.1, unless a TX timeout, failed held start, failed register write, or uninitialized radio drops the selected PLCW). |
| 211.0-B-6 DLL-171 | DLL-171 | Receive_Duration | 6.2.4.18 | O |  | | Supported. `tests/unit/test_mac.cpp::test_half_s60_full` |
| 211.0-B-6 DLL-172 | DLL-172 | Drop_Carrier_Duration | 6.2.1, Table 6-2 | M | | | Supported. `Drop_Carrier_Duration` and `Reconnect_Wait_Duration` are separate MIB fields (`mac.h`), both sized to `(Maximum_Failed_Token_Passes + 1) * token_cycle` (`10456 ms` at default `2614 ms` cycle) so Table 6-2 `S80` forces responder `S2`. `tests/unit/test_mac.cpp::test_carrier_loss_caller`; `tests/unit/test_mac.cpp::test_half_e83_rehail`; `test_reconnect_wait_duration_separate_and_boot_s80`. |
| 211.0-B-6 DLL-173 | DLL-173 | Remote_PCID | 3.2.2.7 | M |  | | Supported (Track P1 `2daebbb0`, closes `F-5`). `MacMib::remote_pcid` + `macSetRemotePcid`. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-174 | DLL-174 | Remote_Spacecraft_ID | 3.2.2.9.3 | M |  | | Supported (Track P1 `2daebbb0`). `MacMib::remote_scid` / `remote_scid_buffer` + `CoppEndpoint::remote_scid`. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-175 | DLL-175 | Resync_Local | 7.2.3.2.1,7.2.3.3 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_invalid_plcw_and_timer`; `tests/unit/test_mac.cpp::test_set_vr_persistent` |
| 211.0-B-6 DLL-176 | DLL-176 | Resync_Lifetime | 7.2.3.2 | M |  | | Supported (Track P2 `dfadc678`). Expiry aborts `resync_running` and emits `resync_fail`. `tests/unit/test_mac.cpp::test_mib_p2_untested_rows_dll131_160_176_177_179`. |
| 211.0-B-6 DLL-177 | DLL-177 | Resync_Notification | 7.2.3.2 | M |  | | Supported (Track P2 `dfadc678`). Success (`resync_ok` in `test_set_vr_persistent`) and failure (`resync_fail` in `test_mib_p2_untested_rows_dll131_160_176_177_179`). |
| 211.0-B-6 DLL-178 | DLL-178 | Resync_Response | 7.2.3.2 | M |  | | Supported. `tests/unit/test_mac.cpp::test_set_vr_persistent` |
| 211.0-B-6 DLL-179 | DLL-179 | Resync_Waiting_Period | 7.2.3.2 | M |  | | Supported (Track P2 `dfadc678`). Periodic `SET V(R)` re-queue verified. `tests/unit/test_mac.cpp::test_mib_p2_untested_rows_dll131_160_176_177_179`. |
| 211.0-B-6 DLL-180 | DLL-180 | Send_Duration | 6.2.4.17 | O |  | | Supported. `tests/unit/test_mac.cpp::test_half_s51_e40_and_s52_y0_full` |
| 211.0-B-6 DLL-181 | DLL-181 | Source_Destination_ID | 3.2.2.9 | M |  | | Supported. `tests/unit/test_v3.cpp::test_roundtrip_populated` |
| 211.0-B-6 DLL-182 | DLL-182 | Synch_Timeout | 7.2.2 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_invalid_plcw_and_timer` |
| 211.0-B-6 DLL-183 | DLL-183 | Tail_Idle_Duration | 6.2.4.5 | M |  | | Supported. `tests/unit/test_mac.cpp::test_half_s58_full`. The MAC uses the duration. The C&S Idle PN pattern is not generated (see the "C&S Idle / Acquisition / Tail sequence" row, audit F-1). |
| 211.0-B-6 DLL-184 | DLL-184 | Test_Source | 6.2.4.2 | M |  | | Supported (Track P1 `2daebbb0`, closes `F-6`). `MacMib::test_source` / `macSetTestSource` enforces source SCID latch & filter. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-185 | DLL-185 | Transmission_Window | 7.2.3.3 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_send_and_ack` |

#### Table 18: Notifications to Vehicle Controller  (book page A-14, 11 rows)

| Key | Item | Description | Reference | Status | Values Allowed | Support | Starcom |
|---|---|---|---|---|---|---|---|
| 211.0-B-6 DLL-186 | DLL-186 | 1 RESULT OF PERSISTENT ACTIVITY | Annex D #1 | M |  | | Supported. `hail_ok` (`test_full_hail_tables`), `hail_fail` (`test_hail_lifetime_fail_keeps_hail_fail`, W5 `747db984`), `resync_ok` (`test_set_vr_persistent`), `resync_fail` (`ResyncLifetimeExpiryLeavesS2ThenResyncSucceeds`), `comm_change_ok` and `comm_change_failed` (DLL-154). |
| 211.0-B-6 DLL-187 | DLL-187 | 2 STATE CONTROL STATUS | Annex D #2 | M |  | | Gap, no plan step. No notification. The caller reads `MacSession` (mode, duplex, transmit_on, ss). |
| 211.0-B-6 DLL-188 | DLL-188 | 3 INVALID FRAME SOURCE | Annex D #3 | M |  | | Supported (Track P1 `2daebbb0`, closes `F-6`). Emits `MacNotify::invalid_frame_source` + increments `invalid_frame_source_n`. `tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`. |
| 211.0-B-6 DLL-189 | DLL-189 | 4 TIMING SERVICES INSTANCE | Annex D #4 | M |  | | Supported (Track P2 `dfadc678`). Time Distribution RX emits `MacNotify::time_distribution_rx`; egress/ingress time tags are polled via `macPollSentTimeTag` / `macPollReceiveTimeTag`. `tests/unit/test_mac.cpp::test_section5_time_buffers_and_distribution`. |
| 211.0-B-6 DLL-190 | DLL-190 | 5 NO CARRIER RECEIVED - HALF DUPLEX | Annex D #5 | O |  | | Supported. `tests/unit/test_mac.cpp::test_half_s62_e50_y0_full` (`no_carrier_this_contact`) |
| 211.0-B-6 DLL-191 | DLL-191 | 6 NO DATA TRANSFERRED - HALF DUPLEX | Annex D #6 | O |  | | Supported. `tests/unit/test_mac.cpp::test_half_s61_e45_and_e50` (`no_data_this_contact`) |
| 211.0-B-6 DLL-192 | DLL-192 | 7 SENDER EXCEEDED PRESCRIBED TRANSMISSION PERIOD - HALF DUPLEX | Annex D #7 | O |  | | Supported. `tests/unit/test_mac.cpp::test_half_e48_e49_carrier` (`sender_overran`) |
| 211.0-B-6 DLL-193 | DLL-193 | 8 COP-P LOSS OF SYNCHRONIZATION | Annex D #8 | M |  | | Supported. `tests/unit/test_copp.cpp::test_fop_p_invalid_plcw_and_timer`; `tests/unit/test_copp.cpp::test_copp_lossy_loop` (`coppSyncLossCount`) test gap: nothing checks `coppSyncLossCount` goes up. test gap: `test_copp_lossy_loop` runs on USLP framing; the V3 path has only single-exchange tests. |
| 211.0-B-6 DLL-194 | DLL-194 | 9 CARRIER_LOSS_TIMER UNDERFLOWS | Annex D #9 | M |  | | Supported. Maps to Table 6-10 `E85` for half duplex (`E80` and `E82` for full duplex). W5 (`747db984`) and Step 3b (`2b1e8b44`) emit `MacNotify::carrier_loss_timer`, and Step 4 (`4b3d964c`) routes it to `AO_RfManager`. Tests: `test_mac.cpp::test_half_e85_*`, `test_rf_link_health.cpp`. See the cross-reference note on Annex D below. |
| 211.0-B-6 DLL-195 | DLL-195 | 10 END OF SESSION (# octets received) | Annex D #10 | M |  | | Supported (Track P1 `2daebbb0`). `MacNotify::end_session` paired with `MacSession::session_octets_received` preserved across `enterS1` (`tests/unit/test_mac.cpp::test_track_p1_source_and_frame_validation`). |
| 211.0-B-6 DLL-196 | DLL-196 | 11 CARRIER ONLY RECEIVED | Annex D #11 | M |  | | Supported. E36 emits `MacNotify::carrier_only_heard` (`mac.cpp:563`, W5 `747db984`, `R-54` closed). Test: `tests/unit/test_mac.cpp:2827`. |


Starcom column totals: Supported 182, Not supported 6, Gap 8. Mandatory items not Supported: 9.

Exceptions (A1.3), mandatory items with an accepted deviation in the core: 211.0-B-6 DLL-28 (X108). Mandatory Gap items: 211.0-B-6 DLL-37, 211.0-B-6 DLL-38, 211.0-B-6 DLL-41, 211.0-B-6 DLL-42, 211.0-B-6 DLL-43, 211.0-B-6 DLL-44, 211.0-B-6 DLL-169, 211.0-B-6 DLL-187.

Cross-reference notes:
- Printed cross-reference slip, intent clear: Annex D items 9 and 10 cite Table 6-9 Event E27. E27 appears nowhere else in 211.0-B-6 (Table 6-9 lists E26, then E28) or in 211.0-B-5. Starcom maps 211.0-B-6 DLL-194 to Table 6-10 E85 for half duplex (E80 and E82 for full duplex).

## Annex A PICS: CCSDS 211.1-B-4 (Proximity-1 Physical Layer)

Draft and unsigned. Book: CCSDS 211.1-B-4, Issue 4, December 2013, with Editorial Change 1 (January 2018), file `standards/ccsds/CCSDS-211.1-B-4-EC1.pdf`. Table A-1 is book pages A-4 to A-5. The columns before Starcom are the annex text, copied word for word (Duke, 2026-11-25). Each row has the key "211.1-B-4 <item>".

The Implementation Under Test is the Starcom core. The core has no radio, and Starcom does not claim this book (see the "211.1-B-4 Physical Layer" row). This table reads C1 and C2 for category E2n (non-coherent transmit and receive): C1 makes item 1.3.1 O, and C2 makes item 2.2 M.

| A2.1 field | Value |
|------------|-------|
| Date of statement (DD/MM/YYYY) | 17/12/2026 (draft) |
| PICS serial number | TBD (none issued) |
| System conformance statement cross-reference | [`PICS.md`](PICS.md) and the claims table at the top of this file |
| Implementation name | `starcom::ccsds` MAC PHY view (`macPhy`) and `starcom::adapters` PHY declaration (`PhyDecl`); Rocket-Chip `sx1276_fsk` / `sx1276_lora` consumer (`902–928 MHz`). |
| Implementation version | Starcom 0.2.25 (`starcom/STARCOM_VERSION`), repository commit `2daebbb0`. |
| Special configuration | Sans-I/O core; physical-layer rates and timing measured on Rocket-Chip RP2350 + SX1276 hardware (`stages 0–4`). |
| Other information | Host ctest suite `starcom/tests/unit` + live two-board RF bench (`scripts/stage3_fsk_bench.py`, `stage4a_time_bench.py`, `stage4b_fec_bench.py`). |
| Supplier | Starcom (`starcom/` directory) |
| Contact point for queries | TBD |
| Specification | CCSDS 211.1-B-4 (Issue 4, December 2013, EC 1 January 2018) |
| Have any exceptions been required? | Yes (`902–928 MHz` ISM/amateur accepted dev, `4` RHCP field walk open, `5` FSK/LoRa vs PM, `6.3–6.4` Teensy `DCLK` capture deferred, `7` whole-`§3.4` `N5`). |

Checked against the code at `2daebbb0`, 2026-12-17.

Starcom column states: see [Starcom column states](#starcom-column-states).

| Key | Item | Description | Reference | Status | Values Allowed | Support/Values Implemented | Starcom |
|---|---|---|---|---|---|---|---|
| 211.1-B-4 1.1 | 1.1 | Radio equipment category E1 | table 3-1 | O.1 |  | | Not supported. E1 is transmit-only. |
| 211.1-B-4 1.2 | 1.2 | Radio equipment category E2n | table 3-1 | O.1 |  | | Gap. No category in the O.1 group is Supported. |
| 211.1-B-4 1.3 | 1.3 | Radio equipment category E2c | table 3-1 | O.1 |  | | Not supported. No frequency coherency. |
| 211.1-B-4 1.3.1 | 1.3.1 | Transmit/receive frequency coherency capability | 3.1.2 | C1 (note 1) |  | | Not supported. C1 is O for E2n. No coherency, no range or range-rate measurement. |
| 211.1-B-4 1.4 | 1.4 | Radio equipment category E2d | table 3-1 | O.1 |  | | Not supported. E2d transmits PSK. |
| 211.1-B-4 2.1 | 2.1 | Transmitter | 3.2.2 | M |  | | Supported. Control-variable mapping only; no transmitter or receiver in the core. `macPhy` (`mac.cpp:1369-1396`) matches Table 3-3. Tests: `test/test_radio_top_edge.cpp::Table32InactiveIsOff`, `Table32ActiveRows`, `Table33Rows`. |
| 211.1-B-4 2.2 | 2.2 | Receiver | 3.2.3 | C2 |  | | Supported. Control-variable mapping only; no transmitter or receiver in the core. `macPhy` (`mac.cpp:1369-1396`) matches Table 3-3. Tests: `test/test_radio_top_edge.cpp::Table32InactiveIsOff`, `Table32ActiveRows`, `Table33Rows`. C2 is M for E2n. |
| 211.1-B-4 3.1 | 3.1 | Frequency Range (MHz) | 3.3.2.2 | M | Forward: from 435 to 450; Return: from 390 to 405 | | Accepted deviation. The user's 2026-10-06 band policy (`starcom/docs/research/compliance-record-draft.md:77`). Note 3 lets a single-channel radio use Channel N; what deviates is the frequency, not the channel number. Rocket Chip uses 902-928 MHz, outside the book's 435-450 MHz forward and 390-405 MHz return ranges. |
| 211.1-B-4 3.2 | 3.2 | Hailing channel | 3.3.2.3 | M (note 2) | Channel 1, Channel 0, Channel N with N=2, 3, .. 15 | | Accepted deviation. The user's 2026-10-06 band policy (`starcom/docs/research/compliance-record-draft.md:77`). Note 3 lets a single-channel radio use Channel N; what deviates is the frequency, not the channel number. |
| 211.1-B-4 3.3 | 3.3 | Working channel(s) | 3.3.2.4, 3.3.2.5 | M (note 3) | Channel 0 .. 15 | | Accepted deviation. The user's 2026-10-06 band policy (`starcom/docs/research/compliance-record-draft.md:77`). Note 3 lets a single-channel radio use Channel N; what deviates is the frequency, not the channel number. |
| 211.1-B-4 3.3.1 | 3.3.1 | Forward and return link frequencies for channels 4, 5, .. 15 (MHz) | 3.3.2.5 | M | Forward: from 435 to 450 in 20 kHz steps; Return: from 390 to 405 in 20 kHz steps | | Accepted deviation. The user's 2026-10-06 band policy (`starcom/docs/research/compliance-record-draft.md:77`). Note 3 lets a single-channel radio use Channel N; what deviates is the frequency, not the channel number. |
| 211.1-B-4 4 | 4 | Polarization | 3.3.4 | M | Right Hand Circular | | Gap. **Open for field day:** current bench uses linear whips; outdoor `T1` range walk & `T9` RHCP polarization roll check with 915 MHz RHCP antennas remain open. |
| 211.1-B-4 5 | 5 | Modulation | 3.3.5 | M | Bi-Phase-L | | Gap. SX1276 operates FSK/GFSK continuous bitstream (primary) and LoRa CSS (fallback); Bi-Phase-L PM onto residual carrier not supported. |
| 211.1-B-4 6.1 | 6.1 | Forward coded symbol rates (symbols/s) | 3.3.6.1 | M (note 4) | 1000, 2000, 4000, 8000, 16000, 32000, 64000, 128000, 256000, 512000, 1024000, 2048000, 4096000 | | Supported (Note 4 satisfied on FSK). Annex A Note 4 requires at least one of the 13 discrete values. Stage 3a (`44f5b80f`) `tools/fsk_catalog/fsk_catalog.json` + `sx1276_fsk.cpp` implement and live-verified `8` rates (`2000..256000 sym/s`) in `scripts/stage3_fsk_bench.py` (`2026-12-17_fsk-stage3-acceptance.md`). `1000` and `512k..4096k` are omitted by SX1276 hardware bounds (`X80`). |
| 211.1-B-4 6.2 | 6.2 | Return coded symbol rates (symbols/s) | 3.3.6.1 | M (note 4) | 1000, 2000, 4000, 8000, 16000, 32000, 64000, 128000, 256000, 512000, 1024000, 2048000, 4096000 | | Supported (Note 4 satisfied on FSK). Stage 3a (`44f5b80f`) `fsk_catalog.json` + `sx1276_fsk.cpp` implement and live-verified all `8` rates `2000..256000 sym/s` (`scripts/stage3_fsk_bench.py`, `2026-12-17_fsk-stage3-acceptance.md`; `X81` closed on FSK, LoRa presets remain fallback). |
| 211.1-B-4 6.3 | 6.3 | Short Term Channel Symbol Rate Stability | 3.3.6.2 | M | ≤ 1% | | Gap (bench deferred). SX1276 XTAL stability meets `§3.4.1` (`< 13 ppm`, `2026-12-16_fsk-stage0-b3-fei-soak.md`), and live RF links close at `2..256 ksym/s`, but direct Teensy 4 wire `DCLK` rate capture remains deferred (`X82`). |
| 211.1-B-4 6.4 | 6.4 | Channel Symbol Rate Offset | 3.3.6.3 | M | < 0.1% | | Gap (bench deferred). Measured `B3` XTAL offset is `< 13 ppm` (`0.0013%`, `2026-12-16_fsk-stage0-b3-fei-soak.md`); direct Teensy 4 wire `DCLK` offset capture remains deferred (`X83`). |
| 211.1-B-4 7 | 7 | Performance Requirements | 3.4 | M |  | | Gap (`N5` / `X84`: whole-`§3.4` exception retained, never narrowed to `§3.4.1`). `§3.4.1` crystal stability is measured (`B3` thermal soak `< 13 ppm`, `2026-12-16_fsk-stage0-b3-fei-soak.md`), while PM residual AM (`§3.4.2`), `437.1 MHz` mask (`§3.4.3`), and UHF Doppler (`§3.4.5`) do not apply to `915 MHz` FSK/LoRa. |

Predicates and notes: see the book, below Table A-1 (O.1, C1, C2, notes 1 to 4). Note 4 (p. A-5): "Support for at least one of the indicated 13 discrete values for the coded symbol rate is mandatory."

Starcom column totals: Supported 4, Accepted deviation 4, Gap 6, Not supported 4. Mandatory items (C2 read for E2n) not Supported: 9.

Exceptions (A1.3), mandatory items with an accepted deviation in the core: 211.1-B-4 3.1, 211.1-B-4 3.2, 211.1-B-4 3.3, 211.1-B-4 3.3.1. Mandatory Gap items: 211.1-B-4 4 (RHCP field walk deferred), 211.1-B-4 5 (PM vs FSK/LoRa), 211.1-B-4 6.3 (Teensy DCLK deferred), 211.1-B-4 6.4 (Teensy DCLK deferred), 211.1-B-4 7 (`N5` whole-§3.4). Item 1.2 (O.1 group) is also a Gap (no category in the O.1 group is Supported).

Cross-reference notes:
- Reference [3] in 211.1-B-4 is 211.0-B-5.
- Printed cross-reference slip, intent clear: 211.1-B-4 points to "annex A of reference [3]" for SET TRANSMITTER PARAMETERS, SET PL EXTENSIONS and the rate values. It points to "Annex B of reference [3]" for the hail MIB values. In 211.0-B-5, those are Annex B (B1.2 onward) and Annex C. Annex A of 211.0-B-5 is the PICS.
- The draft Pink Book 211.1-P-4.2 (April 2026, https://ccsds.org/review/) changes this annex. This table does not include it.

## Annex A PICS: CCSDS 211.2-B-3 (Proximity-1 Coding and Synchronization Sublayer)

Draft and unsigned. Book: CCSDS 211.2-B-3, Issue 3, October 2019, file `standards/ccsds/CCSDS-211.2-B-3.pdf`. The requirements list is book page A-4. The columns before Starcom are the annex text, copied word for word (Duke, 2026-11-25). The annex has no Values Allowed column. Each row has the key "211.2-B-3 <item>". The Implementation Under Test is the Starcom core. The PLTU and coding rows at the top of this file give the claim levels.

| A2.1 field | Value |
|------------|-------|
| Date of statement (DD/MM/YYYY) | 17/12/2026 (draft) |
| PICS serial number | TBD (none issued) |
| System conformance statement cross-reference | [`PICS.md`](PICS.md) and the claims table at the top of this file |
| Implementation name | `starcom::ccsds` PLTU (`encodePltu`, `decodePltu`, `huntPltu`), `CsTxStream`/`CsRxSync` (`0x352EF853` Idle), `K=7` Conv & `LDPC(2048,1024)` + randomizer + CSM encoders & decoders, and §3.5.6/§3.6.8 Time Tag integration |
| Implementation version | Starcom 0.2.25 (`starcom/STARCOM_VERSION`), repository commit `2daebbb0`. |
| Special configuration | Sans-I/O core; time-tag capture integrated on Rocket-Chip `PIO1` + `fsk_time_cal.h` (`Stage 4a`). |
| Other information | Host ctest suite `starcom/tests/unit` + live two-board RF bench (`scripts/stage4a_time_bench.py`, `scripts/stage4b_fec_bench.py`). |
| Supplier | Starcom (`starcom/` directory) |
| Contact point for queries | TBD |
| Specification | CCSDS 211.2-B-3 (Issue 3, October 2019) |
| Have any exceptions been required? | No (`8/8` Mandatory items + all `3` `O.1` coding modes + `O` Time Tag Supported). |

Checked against the code at `2daebbb0`, 2026-12-17.

Starcom column states: see [Starcom column states](#starcom-column-states).

| Key | Item | Description | Reference | Status | Support | Starcom |
|---|---|---|---|---|---|---|
| 211.2-B-3 1 | 1 | PLTU structure: ASM, Transfer Frame, CRC | 3.2 | M | | Supported. `tests/unit/test_pltu.cpp::test_encode_decode_roundtrip`; `tests/unit/test_pltu.cpp::test_asm_in_crc`; `tests/unit/test_pltu.cpp::test_reject_bad_asm` |
| 211.2-B-3 2 | 2 | Idle data | 3.3 | M | | Supported (Stage 1A `774666ad`, closes `N5-1` and `F-1`). `CsTxStream` generates `0x352EF853` PN idle across acquisition, inter-frame, and tail phases (`tests/unit/test_cs_stream.cpp::test_tx_stream_phases_idle_and_marks`). |
| 211.2-B-3 3 | 3 | Coding option: uncoded data | 3.4 | O.1 | | Supported. `tests/unit/test_pltu.cpp::test_encode_decode_roundtrip`; `tests/unit/test_cs_stream.cpp::test_rx_all_bit_phases_uncoded_and_coded`. Live Stage 3 (`scripts/stage3_fsk_bench.py`). |
| 211.2-B-3 4 | 4 | Coding option: convolutional | 3.4.3 | O.1 | | Supported (Stage 1A `774666ad` + Stage 4b `0a729a26`). `K=7, r=1/2` (`G1=171, G2=133` inverted -> max run `14 < 16`) encode + batched SIMD Viterbi decode. `tests/unit/test_coding.cpp::test_conv_zero`, `test_conv_state_concat`, `test_conv_g2_inversion_max_run_14`, `test_conv_decode_roundtrip_and_errors`, `test_conv_decode_node_sync_phase1`; live RF `scripts/stage4b_fec_bench.py`. |
| 211.2-B-3 5 | 5 | Coding option: LDPC | 3.4.4, 3.4.5 | O.1 | | Supported (Stage 4b `bd023a04`, `0a729a26`). `LDPC(2048,1024)` + 255-bit randomizer + 64-bit CSM `034776C7272895B0` encode & zero-heap min-sum decode. `tests/unit/test_coding.cpp::test_ldpc_systematic_noiseless`, `test_ldpc_zero_is_pn`, `test_ldpc_csm_and_stream`, `test_ldpc_decode_clean_and_noisy`, `test_ldpc_csm_sync_phases_and_pltu`; live RF `scripts/stage4b_fec_bench.py` (`2026-12-17_fsk-stage4b-fec-bench.md`). |
| 211.2-B-3 6 | 6 | Time tag support | 3.5.6, 3.6.8 | O | | Supported (Stage 2a `72c17304` + Track P2 `dfadc678` + Stage 4a `da86975a`, `265258ee`). `PIO1` `DCLK`/ASM trailing-bit capture + `fsk_time_cal.h` offsets + `MacTimeTag` buffers; live `< 1 ms` correlation (`11/11` in `scripts/stage4a_time_bench.py`). |
| 211.2-B-3 7 | 7 | Transfer Frame Version Number | 3.6.4 | M | | Supported. `tests/unit/test_pltu.cpp::test_reject_tfvn_unknown`; `tests/unit/test_pltu.cpp::test_hunt_unknown_tfvn_steps_one` |
| 211.2-B-3 7.1 | 7.1 | Proximity-1 Frame Length Field | Reference [3], subsection 3.2.2.10 | M | | Supported. `tests/unit/test_pltu.cpp::test_reject_v3_length_oob`; `tests/unit/test_pltu.cpp::test_encode_max_frame` |
| 211.2-B-3 7.2 | 7.2 | USLP Frame Length Field | Reference [5], subsection 4.1.2.7 | M | | Supported. `tests/unit/test_uslp.cpp::test_pltu_composition` |
| 211.2-B-3 7.3 | 7.3 | USLP Truncated Transfer Frame Length | Reference [5], table 5-3 | M | | Supported. `tests/unit/test_uslp.cpp::test_truncated_roundtrip_and_pltu` |
| 211.2-B-3 8 | 8 | Handling of invalid received frames | 3.6.6 | M | | Supported. `tests/unit/test_pltu.cpp::test_reject_bad_crc`; `tests/unit/test_pltu.cpp::test_hunt_bad_crc_consumes_unit`; `tests/unit/test_cs_stream.cpp::test_asm_tolerance_and_rewind_on_false_asm`. |

O.1: see the book, below the table.

Starcom column totals: Supported 11, Not supported 0, Gap 0. Mandatory items not Supported: 0.

Exceptions (A1.3), mandatory Gap items: None.

Cross-reference notes:
- Reference [3] in 211.2-B-3 is 211.0-B-5.
- Printed cross-reference slip, intent clear: 211.2-B-3 points to "annex A of reference [3]" for SET TRANSMITTER PARAMETERS, SET PL EXTENSIONS and the rate values. In 211.0-B-5, those are Annex B (B1.2 onward). Annex A of 211.0-B-5 is the PICS.
- The draft Pink Book 211.2-P-3.2 (April 2026, https://ccsds.org/review/) changes this annex. This table does not include it.

## Rocket-Chip configuration exceptions (SX1276, half duplex)

This subsection is the consumer layer. The configuration is Rocket-Chip 0.16.3-dev (`RC_VERSION`) at commit `2daebbb0`, with the Starcom core, one `SX1276` (`RFM95W` module) radio, `902–928 MHz`, half duplex, `sx1276_fsk` continuous bitstream primary (Stages 1A–4b) and `sx1276_lora` fallback (`rfm95w` driver retired in Stage 2b `99438dab`). Adapter: `src/starcom_adapt/prox_link_session.cpp`. Rocket-Chip MIB values: see "Related Prox-1 managed parameters".

A1.3: "If a mandatory requirement is not satisfied, exception information must be supplied by entering a reference Xi". Each mandatory row that this configuration does not meet has a reference Xi below. A row that is not Supported in the core is also not met here. Item 211.1-B-4 1.2 (O.1 group) is listed because the group needs one category.

Terms: carrier is the RF signal from the partner. On FSK, `CARRIER_ACQUIRED` uses `PreambleDetect` + RSSI latch and `SYMBOL_INLOCK_STATUS` uses `DCLK` + ASM lock (`522e03f7`); on LoRa fallback, `CARRIER_ACQUIRED` is `RegModemStat` bit 0 signal detected and symbol lock is `RegModemStat` bit 1 (`211.1-B-4 §3.2.3.4.1`).

| Ref | Row | Reason |
|-----|-----|--------|
| X1 | 211.0-B-6 DLL-30 | Closed (Track P2 `dfadc678` + Stage 4a `da86975a`): Core Supported (`SENT_TIME_BUFFER`, `RECEIVE_TIME_BUFFER`; see `DLL-30`). |
| X2 | 211.0-B-6 DLL-31 | Closed (Track P2 `dfadc678`): Core Supported (`SENT_TIME_BUFFER`; see `DLL-31`). |
| X3 | 211.0-B-6 DLL-32 | Closed (Track P2 `dfadc678`): Core Supported (`RECEIVE_TIME_BUFFER`; see `DLL-32`). |
| X4 | 211.0-B-6 DLL-37 | Core Gap (see the core row: no `DFC 01` segmentation). |
| X5 | 211.0-B-6 DLL-38 | Core Gap (see the core row). |
| X6 | 211.0-B-6 DLL-39 | Closed (Track P2 `dfadc678`): Core Supported (`CoppSendNoticeKind::exp_radiated`; see `DLL-39`). |
| X7 | 211.0-B-6 DLL-40 | Closed (Track P2 `dfadc678`): Core Supported (`CoppSendNoticeKind::seq_transferred`; see `DLL-40`). |
| X8 | 211.0-B-6 DLL-41 | Core Gap (see the core row). |
| X9 | 211.0-B-6 DLL-42 | Core Gap (see the core row). |
| X10 | 211.0-B-6 DLL-43 | Core Gap (see the core row). |
| X11 | 211.0-B-6 DLL-44 | Core Gap (see the core row). |
| X12 | 211.0-B-6 DLL-45 | Core Supported (see `DLL-45`). |
| X13 | 211.0-B-6 DLL-46 | Closed (Track P2 `dfadc678`): Core Supported (separate `rx_exp` and `rx_q`; see `DLL-46`). |
| X14 | 211.0-B-6 DLL-47 | Core Supported (see `DLL-47`). |
| X15 | 211.0-B-6 DLL-48 | Core Supported (see `DLL-48`). |
| X16 | 211.0-B-6 DLL-49 | Core Supported (see `DLL-49`). |
| X17 | 211.0-B-6 DLL-50 | Core Supported (see `DLL-50`). |
| X18 | 211.0-B-6 DLL-51 | Core Supported (see `DLL-51`). |
| X19 | 211.0-B-6 DLL-52 | Closed (Track P2 `dfadc678` + Stage 4a `da86975a`): Core & System Supported (see `DLL-52`). |
| X20 | 211.0-B-6 DLL-53 | Closed (Track P2 `dfadc678` + Stage 4a `da86975a`): Core & System Supported (see `DLL-53`). |
| X21 | 211.0-B-6 DLL-54 | Closed (Track P2 `dfadc678` + Stage 4a `265258ee`): Core & System Supported (`< 1 ms` calibrated in `fsk_time_cal.h`; see `DLL-54`). |
| X22 | 211.0-B-6 DLL-55 | Closed (Stage 4a `da86975a`): Core & System Supported (`PIO1` `DCLK` ASM reference; see `DLL-55`). |
| X23 | 211.0-B-6 DLL-56 | Closed (Track P2 `dfadc678`): Core Supported (`DLL-56`). |
| X24 | 211.0-B-6 DLL-57 | Closed (Track P2 `dfadc678`): Core Supported (`DLL-57`). |
| X25 | 211.0-B-6 DLL-58 | Closed (Track P2 `dfadc678`): Core Supported (`DLL-58`). |
| X26 | 211.0-B-6 DLL-60 | Closed (Track P2 `dfadc678`): Core Supported (`DLL-60`). |
| X27 | 211.0-B-6 DLL-62 | Closed (Track P2 `dfadc678`): Core Supported (`DLL-62`). |
| X28 | 211.0-B-6 DLL-63 | Closed (Track P2 `dfadc678`): Core Supported (`DLL-63`). |
| X29 | 211.0-B-6 DLL-64 | Closed (Track P2 `dfadc678`): Core Supported (`DLL-64`). |
| X30 | 211.0-B-6 DLL-70 | Closed (Step 1b `e7c49ed7`, Step 2a `8006d055`, Step 2b `b8c6eea3`): split RX/TX `E64`/`E69`/`E68` active with no `COMM_CHANGE echo` workaround. |
| X31 | 211.0-B-6 DLL-71 | Closed on FSK (Stages 2b–3 `522e03f7`, `2daebbb0`): FSK `SyncAddressMatch` / `DCLK` stream lock; LoRa fallback retains `Tail_Idle_Duration` hold (`C3`/`C4`, `X89`). |
| X32 | 211.0-B-6 DLL-75 | Closed (Track P1 `2daebbb0`): Core Supported (`remote_scid_buffer`; see `DLL-75`). |
| X33 | 211.0-B-6 DLL-77 | Closed (Track P1 `2daebbb0`): Core Supported (`receiving_scid_buffer`; see `DLL-77`). |
| X34 | 211.0-B-6 DLL-78 | Closed (Track P1 `2daebbb0`): Core Supported (`receiving_pcid_buffer`; see `DLL-78`). |
| X35 | 211.0-B-6 DLL-81 | Closed (W5 `747db984` + Step 3b `2b1e8b44`, `R-58` closed): `updateCarrierLossTimer` implements the four `§6.3.1.3.2` load conditions and `§6.3.1.3.3` reset; half-duplex `E85` runs through the chart and emits `carrier_loss_timer` (`DLL-194`). |
| X36 | 211.0-B-6 DLL-85 | Closed (Track P1 `2daebbb0`): Core Supported (all `DLL-86..92` local directives implemented; see `DLL-85`). |
| X37 | 211.0-B-6 DLL-92 | Closed (Track P1 `2daebbb0`): Core Supported (`macSetReceivingScidBuffer`; see `DLL-92`). |
| X38 | 211.0-B-6 DLL-97 | Closed on FSK (Stage 3a `44f5b80f`, closing `D13`): `comm_catalog_map.{h,cpp}` uses standard `§B1.2.6` rate codes and carries only a 1-bit `OD-3` FSK/LoRa switch in `SET PL EXTENSIONS`. |
| X39 | 211.0-B-6 DLL-98 | Closed (Track P2 `dfadc678` + Stage 4a `da86975a`): Core & System Supported (`SET CONTROL` Time Sample field; see `DLL-98`). |
| X40 | 211.0-B-6 DLL-100 | Closed in core (`R-49` fixed in `mac.cpp`; see `DLL-100`). Hardware configuration (`SX1276`) operates half duplex (`DUPLEX = half`). |
| X41 | 211.0-B-6 DLL-107 | Closed on FSK (`522e03f7` `PreambleDetect` + RSSI latch); LoRa fallback retains `RegModemStat` bit 0 signal-detected stand-in (`X88`). |
| X42 | 211.0-B-6 DLL-108 | Closed (Track P1 `2daebbb0`): Core Supported (6.6.1.2 source validation implemented; see `DLL-108`). |
| X43 | 211.0-B-6 DLL-113 | Closed (Track P1 `2daebbb0`): Core Supported (6.7.2 a/b/c validation tested; see `DLL-113`). |
| X44 | 211.0-B-6 DLL-114 | Closed (Track P1 `2daebbb0`): Core Supported (multi-SPDU P-frame delimiting tested; see `DLL-114`). |
| X45 | 211.0-B-6 DLL-125 | Closed (2026-12-14): Core Supported (see `DLL-125`, `test_r51_fop_p_s2_se2_no_s1_store_and_resync_response`). |
| X46 | 211.0-B-6 DLL-131 | Closed (Track P2 `dfadc678`): Core Supported (`SET V(R)` repeat/abort config tested; see `DLL-131`). |
| X47 | 211.0-B-6 DLL-133 | Closed (2026-12-14): Core Supported (`R-51`, `R-53` fixed in `copp.{h,cpp}`; see `DLL-133`). |
| X48 | 211.0-B-6 DLL-141 | Closed (Track P2 `dfadc678`): Core Supported (`exp_radiated` / `seq_transferred` notices; see `DLL-141`). |
| X49 | 211.0-B-6 DLL-142 | Closed (Track P2 `dfadc678`): Core Supported (port-aware RX delivery & separate queues; see `DLL-142`). |
| X50 | 211.0-B-6 DLL-156 | Closed (Track P2 `dfadc678`, `F-7` closed): Core Supported (`Comm_Change_Waiting_Period`; see `DLL-156`). |
| X51 | 211.0-B-6 DLL-157 | Closed (W5 `747db984`, `R-48` closed): Core Supported (see `DLL-157`). |
| X52 | 211.0-B-6 DLL-158 | Closed (W5 `747db984`): Core Supported (see `DLL-158`). |
| X53 | 211.0-B-6 DLL-160 | Closed (Track P2 `dfadc678`): Core Supported (`Hail_Wait_Duration` expiry tested; see `DLL-160`). |
| X54 | 211.0-B-6 DLL-165 | Closed (Track P1 `2daebbb0`): Core Supported (`Local_Spacecraft_ID` rejection tested; see `DLL-165`). |
| X55 | 211.0-B-6 DLL-167 | Closed (Stage 1A `774666ad`): Core & System Supported (per-modem `Maximum_Frame_Length`; see `DLL-167`). |
| X56 | 211.0-B-6 DLL-168 | Closed (Step 4.1c `63d19714`): Core Supported (`CoppMib::max_packet_size` enforced independently of `Transmission_Window`; see `DLL-168`). |
| X57 | 211.0-B-6 DLL-169 | Core Gap (`Persistence_Wait_Time` full-duplex Table 6-8 `E15` untested). The `SX1276` is half duplex only. |
| X58 | 211.0-B-6 DLL-173 | Closed (Track P1 `2daebbb0`): Core Supported (`Remote_PCID`; see `DLL-173`). |
| X59 | 211.0-B-6 DLL-174 | Closed (Track P1 `2daebbb0`): Core Supported (`Remote_Spacecraft_ID`; see `DLL-174`). |
| X60 | 211.0-B-6 DLL-176 | Closed (Track P2 `dfadc678`): Core Supported (`Resync_Lifetime`; see `DLL-176`). |
| X61 | 211.0-B-6 DLL-177 | Closed (Track P2 `dfadc678`): Core Supported (`Resync_Notification` ok & fail; see `DLL-177`). |
| X62 | 211.0-B-6 DLL-179 | Closed (Track P2 `dfadc678`): Core Supported (`Resync_Waiting_Period`; see `DLL-179`). |
| X63 | 211.0-B-6 DLL-184 | Closed (Track P1 `2daebbb0`): Core Supported (`Test_Source`; see `DLL-184`). |
| X64 | 211.0-B-6 DLL-186 | Closed (W5 `747db984`): Core Supported (see `DLL-186`). |
| X65 | 211.0-B-6 DLL-187 | Core Gap (Annex D `#2` `STATE CONTROL STATUS` push notify not emitted; controller polls `MacSession`). |
| X66 | 211.0-B-6 DLL-188 | Closed (Track P1 `2daebbb0`): Core Supported (`MacNotify::invalid_frame_source`; see `DLL-188`). |
| X67 | 211.0-B-6 DLL-189 | Closed (Track P2 `dfadc678`): Core Supported (`MacNotify::time_distribution_rx` + pull-based `SENT_TIME_BUFFER`/`RECEIVE_TIME_BUFFER`; see `DLL-189`). |
| X68 | 211.0-B-6 DLL-194 | Closed (W5 `747db984` + Step 3b `2b1e8b44` + Step 4 `4b3d964c`): Core Supported (see `DLL-194`). |
| X69 | 211.0-B-6 DLL-195 | Closed (Track P1 `2daebbb0`): Core Supported (`session_octets_received` preserved across `end_session`; see `DLL-195`). |
| X70 | 211.0-B-6 DLL-196 | Closed (W5 `747db984`, `R-54` closed): Core Supported (see `DLL-196`). |
| X71 | 211.1-B-4 1.2 | Gap. The SX1276 transmits and receives non-coherently only; E2n is the closest category, not a full 211.1 UHF PM transceiver. |
| X72 | 211.1-B-4 2.1 | Closed on FSK (`sx1276_fsk` + `PIO1` radiates unmodulated CW carrier for `Carrier_Only_Duration`). LoRa fallback retains `C6`/`J18` accepted deviation (no unmodulated carrier in LoRa). |
| X73 | 211.1-B-4 2.2 | Closed on FSK (`scripts/stage3_fsk_bench.py`, `ao_radio_rx_allowed`); LoRa fallback uses `RegModemStat` detection stand-ins (`X88`/`X89`). |
| X74 | 211.1-B-4 3.1 | Accepted deviation (band). Rocket Chip uses `902–928 MHz`, outside `435–450 MHz` and `390–405 MHz`. |
| X75 | 211.1-B-4 3.2 | Accepted deviation (band). No 211.1 channel numbers on `902–928 MHz`; single-channel use follows Note 3. |
| X76 | 211.1-B-4 3.3 | Accepted deviation (band). Single working/hailing channel per Note 3; frequency band deviates. |
| X77 | 211.1-B-4 3.3.1 | Accepted deviation (band). Rocket Chip uses `902–928 MHz`, outside `435–450 MHz` and `390–405 MHz`. |
| X78 | 211.1-B-4 4 | Gap (Open for field day). Bench uses linear whips; outdoor `T1` range walk & `T9` RHCP antenna roll check remain scheduled for field day. |
| X79 | 211.1-B-4 5 | Gap. The SX1276 uses continuous FSK/GFSK (or LoRa CSS); no Bi-Phase-L PM onto residual carrier. |
| X80 | 211.1-B-4 6.1 | Closed on FSK (Stage 3 `6bd9395e`): `8` discrete CCSDS rates (`2k..256k sym/s`) satisfy Note 4 (`1k` and `512k..4096k` omitted as SX1276 hardware bounds; LoRa presets do not map). |
| X81 | 211.1-B-4 6.2 | Closed on FSK (Stage 3 `6bd9395e`): `8` discrete CCSDS rates (`2k..256k sym/s`) satisfy Note 4 (LoRa presets do not map). |
| X82 | 211.1-B-4 6.3 | Gap (bench deferred). `B3` XTAL stability (`< 13 ppm`) measured, and RF links close at `2..256 ksym/s`; direct Teensy 4 wire `DCLK` rate-stability capture deferred. |
| X83 | 211.1-B-4 6.4 | Gap (bench deferred). `B3` XTAL offset (`< 13 ppm`) measured; direct Teensy 4 wire `DCLK` offset capture deferred. |
| X84 | 211.1-B-4 7 | Gap (`N5` whole-`§3.4` exception — never narrowed to `§3.4.1`). `§3.4.1` XTAL stability measured (`< 13 ppm`, `2026-12-16_fsk-stage0-b3-fei-soak.md`); UHF PM clauses `3.4.2, 3.4.3, 3.4.5` do not apply to `915 MHz` FSK/LoRa. |
| X85 | 211.2-B-3 1 | Closed on FSK (Stage 2a `72c17304` + Stage 3 `6bd9395e`): continuous `CsTxStream`/`CsRxSync` over `PIO1` radiates unencapsulated C&S PLTU + Idle (`2055 B` max on FSK; LoRa packet framing remains fallback only). |
| X86 | 211.2-B-3 2 | Closed (Stage 1A `774666ad`): `CsTxStream` generates `0x352EF853` PN Idle (`N5-1` closed). |
| X87 | 211.0-B-6 DLL-153 | Closed 2026-11-25 (and updated Step 3c `c7bdb8e8`): core Supported; Rocket Chip derives `Maximum_Failed_Token_Passes = 3` from `los_timeout_s = 7.0 s` and sets `kCommChangeLifetime = 1` repeat (`2` sends) so `comm_change_lifetime + 1 < maximum_failed_token_passes`. |
| X88 | 211.1-B-4 2.2 | Closed on FSK (`522e03f7` `PreambleDetect` + RSSI latch); LoRa fallback retains `Accepted deviation (C2)` under `J15`. |
| X89 | 211.1-B-4 2.2 | Closed on FSK (`DCLK` + ASM lock); LoRa fallback retains `Tail_Idle_Duration` hold (`C3`/`C4`) while connecting-mode `PC3` closed in Step 2c (`eb6d5b7e`). |
| X90 | 211.1-B-4 2.2 | Closed on FSK (continuous RF carrier); LoRa fallback retains `Accepted deviation (C4)` under `J17`. |
| X91 | 211.1-B-4 2.1 | Closed (Step 2c `eb6d5b7e`, `R-45`): `ao_radio_tx_allowed` enforces Table 3-2 across every `MODE`. See the scope-claim row. |
| X92 | 211.1-B-4 2.2 | Closed (Step 2c `eb6d5b7e`, `R-45`): `ao_radio_rx_allowed` enforces Table 3-3 across every `MODE`. See the scope-claim row. |
| X93 | 211.0-B-6 §7 | Accepted deviation (PA5). The user's 2026-11-28 23:01 OK. W6b turns it off. See the scope-claim row. |
| X94 | 211.0-B-6 DLL-101 | Closed (Step 3c, rulings J12/J13): PA6 wait replaced by Table 6-2 `S80` Reconnect (`macStartReconnect`, `pump_power_on_session`) sized to `(Maximum_Failed_Token_Passes + 1) * token_cycle`. |
| X95 | 211.0-B-6 DLL-101 | Supported (a choice the book allows, 211.0-B-6 7.2.3.3 note 1). PA7 removed by W6b (`90d227ff`). A hail heard in MAC state S2 (Table 6-10) does not start a new COP-P session. See the scope-claim row. |
| X96 | 211.0-B-6 DLL-186 | Closed (W5 `747db984`): `hail_fail` survives `enterS1` and sets `PERSISTENCE = false` (destination `S1` is project row `PA8`). |
| X97 | 211.0-B-6 DLL-194 | Closed (W5 `747db984` + Step 3b `2b1e8b44`): `E85`/`E80`/`E82` emit `MacNotify::carrier_loss_timer` (Annex D #9). |
| X98 | 211.0-B-6 DLL-140 | Closed (Step 4.1c `63d19714`, `R-47` closed): Core Supported (direct-delivery `CoppRxSink` eliminates fixed 64-octet receive-queue drop; see `DLL-140`). |
| X99 | 211.0-B-6 DLL-26 | Supported (mirrors 211.0-B-6 DLL-26; fixed in `0b75324d` and `8621c4bb`; R-50 closed). |
| X100 | 211.0-B-6 DLL-109 | Supported (mirrors 211.0-B-6 DLL-109; fixed in `0b75324d`; R-50 closed). |
| X101 | 211.0-B-6 DLL-12 | Closed (Step 4.1c `63d19714`, `R-52` closed): Core Supported (monotonic Expedited FSN across U-frames, PLCWs, and MAC P-frames; see `DLL-12`). |
| X102 | 211.0-B-6 DLL-46 | Closed (Track P2 `dfadc678`): Core Supported (separate `rx_exp` and `rx_q`; see `DLL-46`). |
| X103 | 211.0-B-6 DLL-196 | Closed (W5 `747db984`, `R-54` closed): `E36` emits `carrier_only_heard` (`mac.cpp:563`). |
| X104 | 211.0-B-6 Table 6-11 E65 | Closed (Step 1b `e7c49ed7`, `R-55` closed): `pump_check_no_frames_pending` + `macHasSelectableFrame` evaluate real `No_Frames_Pending` (§6.3.2.3). |
| X105 | 211.0-B-6 Table 6-11 E66 | Closed (Step 1b `e7c49ed7`, `R-55` closed): `E66` evaluates `No_Frames_Pending` via `macHasSelectableFrame`. |
| X106 | 211.0-B-6 Table 6-11 E65 | Closed (Step 1a `9d8db0f0` + Step 1b `e7c49ed7`, `R-56` closed): typed `MacChartEffects` applies chart RNMD effects cleanly without duplicate `queueCommChangeSpdus`. |
| X107 | 211.0-B-6 Table 6-11 E69 | Closed (Step 1b `e7c49ed7`, `R-57` closed): received `COMM_CHANGE` in `S60`/`S61` runs `E69` even when a local press was queued. |
| X108 | 211.0-B-6 DLL-28, 4.2.2.5.2 | Project choice for the book's E38/E39 hole. 4.2.2.5.2 says: while PERSISTENCE is true the Frame Sublayer selects frames only from the MAC queue. Table 6-10 E38 sets PERSISTENCE at the end of Send_Duration, and E39 (No Frames Pending, Y=0, NEED_PLCW false) passes the token. The PLCW is made by COP-P and is not in the MAC queue (4.1.3.3 b and e list it apart from case a). If NEED_PLCW is true when E38 sets PERSISTENCE, a literal reading leaves no way to send the PLCW, the book gives no event that clears NEED_PLCW, and S50 has no timer after E38, so E39 never runs. Project behavior: while PERSISTENCE is true, `macFifoSource` still offers a PLCW when NEED_PLCW is true (only NEED_PLCW; not NEED_STATUS_REPORT alone). User data stays blocked. Once that PLCW goes, NEED_PLCW is false and E39 runs. Audit `STARCOM_AUDIT_2026-10-29.md` row 13 records the same project behavior. |

Rocket Chip sends only Version-3 frames. Rows 211.2-B-3 7.2 and 7.3 (USLP frame length) are not used in this configuration. They are not exceptions.

## Known gaps

- **On-air sequence count: implemented (`SpacePacketEndpoint<4>`, Step 4.2 `6a670582` + Step 4.4a `72ee022e`).** `src/starcom_adapt/prox_link_session.cpp` delegates modulo-16384 per-APID sequence tracking to `starcom::ccsds::SpacePacketEndpoint<4>` (`133.0-B-2 §4.1.3.4.3.3` and `§4.1.3.4.3.4`), with independent lanes for `0x001` (`NavTm`), `0x002` (`DiagTm`), `0x003` (`CmdTc`), and `0x006` (`CmdAck`) (`kLinkSeqLanes = 4`). Sequence counts advance only after a successful encode, and receive tracking resyncs `rx_expect` on peer-reboot backward jumps (`>= 8192`) without wrap loss (`d5366356`).
- **Idle packet secondary-header flag: fixed.** `encodeSpacePacket` (`starcom/src/ccsds/space_packet.cpp:66-67`) forces the secondary-header flag to `0` for `kIdleApid` (`0x7FF`, 133.0-B-2 §4.1.3.3.3.4), verified by `StarcomBytePump.IdleApidSecondaryHeaderFlagClear`.
- **Receive-side gap detection:** `prox_link_session.cpp` tracks forward discontinuities `(received - expected) mod 16384` (`< 8192`) per APID in `rx_lost`. No Packet Loss Indicator (SPP-4, optional) is passed up as a service parameter, so SPP-4 stays N.

## References and issue numbers

Checked against the ccsds.org publication listing (`https://ccsds.org/publications/allpubs/`) on 2026-10-01. The stored PDFs are the current issues; the table with sha256, cover check and the issue Starcom was originally written against is `starcom/standards/ccsds/README.md`.

| Book | Issue | Date | Note |
|------|-------|------|------|
| 131.0-B-6 TM Synchronization and Channel Coding | 6 | April 2026 (Editorial Correction 1, May 2026) | Current. Issue history (document-control pages, verified): B-1 September 2003, B-2 August 2011, B-3 September 2017, B-4 April 2022, B-5 September 2023, B-6 April 2026, EC 1 May 2026. (The B-6 document-control table mislabels the Issue 5 row as 131.0-B-6.) Entry: `https://ccsds.org/publications/allpubs/entry/4803/`. Supersedes 131.0-B-5 (Issue 5, September 2023). `ccsds.org/Pubs/131x0b6.pdf` and `ccsds.org/Pubs/131x0b6e1.pdf` return 404 (checked 2026-10-01); the live file is `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2026/06/131x0b6ec1.pdf` (HTTP 200, application/pdf, checked 2026-10-01). Stored as `starcom/standards/ccsds/CCSDS-131.0-B-6-EC1.pdf` (sha256 `1049a52bb74026c0d0e8abbd5bfd40ddc85de5dba1c5a31a9cbe0d408884f957`; cover "CCSDS 131.0-B-6 BLUE BOOK April 2026"; document control "EC 1 Editorial Correction 1 May 2026"). Historical: the Starcom docs were originally written against 131.0-B-5 (Issue 5, September 2023); the B-5 PDF is no longer stored. `https://ccsds.org/Pubs/131x0b5.pdf` returns HTTP 200 and serves the superseded B-5: do not cite it. |
| 133.0-B-2 Space Packet Protocol | 2 | June 2020 (Editorial Change 1 October 2020, Editorial Change 2 September 2024) | Current; no later issue listed and no Issue 3. Issue history (verified in the document-control table): B-1 September 2003, B-2 June 2020; EC 1 October 2020 (corrects figure 2-1), EC 2 September 2024 (duplicated table-of-contents entries, A4 page size). Neither EC touches sections 3, 4 or Annex A (their listed changes are figure 2-1, the table of contents and the page size). Cite the current text with EC1 and EC2: `https://ccsds.org/Pubs/133x0b2e2.pdf` (HTTP 200, 54 pages, checked 2026-10-01). Do not cite `ccsds.org/Pubs/133x0b2e1.pdf` or `ccsds.org/Pubs/133x0b2.pdf` (both HTTP 404). Issue 1 (Historical): `https://ccsds.org/Pubs/133x0b1s.pdf`. There is no 133.0-G Green Book; the Space Packet Protocols Green Book is 130.3-G-1 (April 2023), `https://ccsds.org/Pubs/130x3g1.pdf`. |
| 211.0-B-6 Proximity-1 Data Link Layer | 6 | July 2020 (Editorial Change 1, September 2024) | Document control: "EC 1 Editorial Change 1 September 2024". Stored as `CCSDS-211.0-B-6-EC1.pdf`. |
| 211.1-B-4 Proximity-1 Physical Layer | 4 | December 2013 (Editorial change 1, January 2018) | Stored as `CCSDS-211.1-B-4-EC1.pdf`. |
| 211.2-B-3 Proximity-1 Coding and Synchronization | 3 | October 2019 | Its §1.7 [2] cites 131.0-B-3 (Issue 3, September 2017); B-3 retrieved and the cite verified (see the 131.0-B-3 cite note after the renumbering table). Its 3.4.5.2.8 NOTE cites [E3] = 231.0-B-3, which was read (next row). Annex A A2.2: items 3, 4, 5 (uncoded, convolutional, LDPC 3.4.4 / 3.4.5) are each O.1; no randomizer row. 211.2-B-4 (Jul 2025) appears only in the 211.2-P-3.2 document-control page; not on the ccsds.org Blue Books list at 2026-10-29. |
| 231.0-B-3 TC Synchronization and Channel Coding | 3 | September 2017 | **Historical**: cover "CCSDS 231.0-B-3 ... Issue 3 ... September 2017"; every page of the ccsds.org archive copy is stamped "CCSDS Historical Document". Read directly (51 pages, sections 6.2, 6.3.1, Fig 6-1). Cited by 211.2-B-3 as [E3]. URLs (checked 2026-10-01, HTTP 200 application/pdf): `https://ccsds.org/Pubs/231x0b3s.pdf` and `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/03//231x0b3s.pdf` (keep the double slash); Wayback copy `https://web.archive.org/web/20210210221900/https://public.ccsds.org/Pubs/231x0b3.pdf` (50 pages). Do not cite `ccsds.org/Pubs/231x0b3.pdf` (404) or the `e1s` / `ec1s` variants. ccsds.org listing check (curl, 2026-10-01): 231.0-B-3 is not on the Blue Books, All Active or Space Link Services pages; the Blue Books page lists only 231.0-B-4 (July 2021) as current. 231.0-B-3 appears only as "CCSDS 231.0-B-3-S" (Silver Book, September 2017) on the Silver Books page and on the All Active and Obsolete page (`https://ccsds.org/publications/ccsdsallpubs/`). The Silver Books description says: "This document issue was superseded by CCSDS 231.0-B-4, TC Synchronization and Channel Coding (Blue Book, Issue 4), released July 2021." The PDF (`231x0b3s.pdf` on the `2025/03//` path) returns HTTP 200 and all 51 pages carry "CCSDS HISTORICAL DOCUMENT". |
| 231.0-B-4 TC Synchronization and Channel Coding | 4 | July 2021 (Editorial Change 1, October 2024; Technical Corrigendum 1, July 2026) | The Blue Books page reads: "The current version of this document contains all updates through technical corrigendum 1, dated July 2026." Its own document control lists B-4 as "Current issue"; B-4 "clarifies procedures related to short Low-Density Parity-Check (LDPC) codes" and "adds support for the Unified Space Data Link Protocol (USLP)"; EC 1 "Corrects/adjusts" the figure listing in the table of contents and the page size to A4; Cor. 1 "Made changes to 5.2.4.2" ("revises tail sequence"; "adds note 3"; "adds details about probability to the requirement and note 2"). Section 6.2 has the same polynomial and the same first 40 bits as B-3 (read in the current file). 6.3.2 (LDPC): the BTG is preset to all-ones "at the start of each codeword". Current file: `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2026/07/231x0b4e1c1.pdf` (HTTP 200, 50 pages). The older `https://ccsds.org/Pubs/231x0b4e1.pdf` (HTTP 200, 52 pages) has no Cor. 1 in its document control and is not the current file. |
| 232.0-B-4 TC Space Data Link Protocol | 4 | October 2021 | |
| 232.1-B-2 COP-1 | 2 | September 2010 | |
| 732.1-B-3 USLP | 3 | June 2024 | |
| 727.0-B-5 CFDP | 5 | July 2020 | |
| 355.0-B-2 Space Data Link Security | 2 | August 2022 | |
| 401.0-B-32 RF and Modulation, Part 1 | 32 | October 2021 | |
| 301.0-B-4 Time Code Formats | 4 | November 2010 | Adopted in `NavTm` (`0x001`) secondary header (CUC Level 2 `(4,2)` + Level 1 `(4,0)` TAI; Step 4.4a `72ee022e`); see `standards/TIME_STANDARD.md`. |
| 660.0-B-2 XML Telemetric and Command Exchange (XTCE) | 2 (XTCE 1.2) | February 2020 | `0x001`, `0x002`, `0x003`, `0x006` MDB schema parity in `docs/gcs/yamcs/mdb/rocketchip.xml` (Step 4.4b, Stage 4a `da86975a`). |
| 235.1-R-1 Space Communications Session Control | Red Book draft, Issue 1 | May 2026 | See the footnote below. |

**131.0-B-5 to B-6 renumbering** (checked in the B-6 PDF; the Starcom citations moved accordingly):

| Subject | B-5 | B-6 |
|---------|-----|-----|
| Basic rate-1/2 K=7 convolutional code | §3.3 | §4.3 |
| Punctured convolutional codes | §3.4 | §4.4 |
| LDPC rates 1/2, 2/3, 4/5 | §7.4 | §8.4 |
| LDPC 223/255 | §7.3 | §8.3 |
| LDPC randomization (LDPC applied to a Transfer Frame, the case 211.2 cites) | §7.2.2 | §8.2.2 |
| LDPC for a stream of SMTFs (whole B-5 chapter 8) | §8 | Dissolved: slicing is new §3; CSM §9; randomizer §10 (§10.2.5, §10.3.2); Case 3 §11.5; managed parameters §12. Randomization of the codeblock (B-5 §8.3.1 to §8.3.2) is B-6 §3.3.1 d) |
| Transfer Frame Slicing (all block codes) | none | new §2.2.4 and §3 (3.1 overview, 3.2 slicing, 3.3 sync with slicing, 3.4 sync without slicing, 3.5 frame validation) |
| Turbo channel interleaver | none | new §7.3.12 (Table 7-4, Fig 7-5) |
| Pseudo-randomizer | §10.1 and the per-coding clauses allow omitting it when the system designer verifies the concerns are resolved; Table 12-1 allows "Absent" | §10.1 "mandatory"; per-coding clauses unconditional (§4.2.2, §5.2.1, §7.2.1, §8.2.2, §3.3.1 d)); Table 12-1 no longer lists "None". Legacy 255-bit sequence still allowed (§10.4.2) |
| Chapters 3 to 6 (conv, RS, concatenated, Turbo) | §3 to §6 | §4 to §7 |
| Chapters 7 and 9 | §7 LDPC of a Transfer Frame; §9 Frame Synchronization | §8 LDPC; §9 Codeword Synchronization (same chapter number) |
| Clauses with no B-6 home | §9.6 (embedded-stream sync marker `352EF853`); "m codewords per codeblock" (§8.1, Table 12-6 in §12.8); §12.9 (Table 12-7); §13.4; §1.4 Rationale | none (dropped, or replaced by the generic slicing in B-6 §3) |
| Sync marker clause | §9 "ASM" | §9 "CSM" (same `034776C7272895B0` for LDPC 1/2) |

**Prox-1 randomizer: ANSWERED (quotes checked against the PDFs, 2026-10-01).**

1. Scope of the 131.0-B-6 mandate. 211.2-B-3 1.1: "The purpose of this Recommended Standard is to specify synchronization and channel coding schemes used with the Proximity-1 Data Link Protocol (reference [3]) and Physical Layer (reference [4])." 131.0-B-6 1.1: "...to specify synchronization and channel coding schemes used with the TM Space Data Link Protocol (reference [1]), the Advanced Orbiting Systems (AOS) Space Data Link Protocol (reference [2]), or the Unified Space Data Link Protocol (USLP) (reference [6])." The word "Proximity" does not occur in the 131.0-B-6 text (text search, 0 matches). 131.0-B-6 10.1: "The Pseudo-Randomizer defined in this section is mandatory to ensure sufficient randomness for all combinations of CCSDS-recommended modulation and coding schemes." Answer (Nathan, 2026-10-01): the 10.1 mandate is written for the links 131.0-B-6 1.1 names (TM, AOS, USLP), not for Proximity-1.
2. Coding options in 211.2-B-3. 3.4.2.2: "The C&S Sublayer shall generate the output stream of Proximity-1 coded symbols applying only one of the following coding options: a) no coding; b) convolutional code (see 3.4.3); c) LDPC code (see 3.4.4)." Note 1: "The convolutional and LDPC codes are optional. The use of the convolutional or LDPC code by the transmitter is configured using the Transmitter Data Encoding field of the SET TRANSMITTER PARAMETERS directive. The use by the receiver is configured using the Receiver Data Decoding field of the SET RECEIVER PARAMETERS directive." Annex A A2.2: items 3 (uncoded, 3.4), 4 (convolutional, 3.4.3), 5 (LDPC, 3.4.4, 3.4.5) are each "O.1", and "It is mandatory to support at least one of these items."
3. Randomizer text in 211.2-B-3 exists only for LDPC. 3.4.4.4: "The LDPC Codewords shall be randomized according to 3.4.5." 3.4.5.1: "Since the LDPC code is quasi-cyclic, the LDPC codewords require randomization in order to minimize the probability of false synchronization due to potential symbol slips. When LDPC coding is used, this is achieved using the pseudo-randomizer defined in this section. When LDPC coding is used, a random sequence is exclusively ORed with the LDPC codewords to increase the frequency of bit transitions. On the receiving end, the same random sequence is exclusively ORed with the decoded LDPC codewords, restoring the original data form." 3.4.5.2.2: "On the receiving end, the pseudo-randomizer shall be applied to de-randomize the randomized LDPC Codewords before decoding." 3.4.5.2.3: "The CSM shall be used for synchronizing the pseudo-randomizer." The no-coding text (3.4.2) and the convolutional text (3.4.3) contain no randomizer wording (text search of those clauses). 211.0-B-6 and 211.1-B-4 contain no randomizer text (text search for "random": 0 matches in each). 211.0-B-6 1.2 and 2.1.4.2 say the C&S Sublayer is specified separately (reference [5], 211.2-B-3). 211.2-B-3 [2] and 211.0-B-6 [2] cite 131.0-B-3 (Issue 3, September 2017), not B-6.
4. Sequence in 211.2-B-3. 3.4.5.2.8: "The random sequence shall be generated using the following polynomial: h(x) = x8 + x6 + x4 + x3 + x2 + x + 1", NOTE "This is the same polynomial used in reference [E3]" ([E3] = 231.0-B-3, Issue 3, September 2017, Historical; read, see the sequences note below). 3.4.5.2.9: begins at the first bit of the LDPC Codeword and "shall repeat after 255 bits". 3.4.5.2.10: "The sequence generator shall be initialized to the all-ones state at the start of each Codeword." This is neither of the 131.0-B-6 sequences (10.4.1 x^17 + x^14 + 1, 131071 bits; 10.4.2 x^8 + x^7 + x^5 + x^3 + 1, 255 bits). Both generators were recomputed from the all-ones state and match the first 40 bits in 211.2 3.4.5.2.10 Note 1 and B-6 10.4.3 Note 2. Prox-1 implementers take the randomizer from 211.2-B-3 3.4.5 (h(x) = x^8 + x^6 + x^4 + x^3 + x^2 + x + 1, all-ones seed, reset per codeword), not from 131.0-B-6 Fig 10-2 / 10-3.
5. Green Books (Informational Reports, not binding). 210.0-G-2 (December 2013): 4.1.6.3.1: "For the LDPC coding option, the coded symbol stream is first de-randomized and then decoded." 2.3.5.3: "Therefore it is prudent to randomize the LDPC codewords in order to provide sufficient bit transitions and the necessary spectral characteristics." and "On the receive side, the CSM is used to de-randomize and synchronize the LDPC codewords. Thereafter each codeword is decoded." 4.1.6.3.2 (PLTU delimiting) has no randomizer wording. 130.1-G-3 (June 2020) 9.2.1 lists what randomization aids ("absence of incorrect frame synchronization for RS and LDPC codes", among others) and 9.2.3 describes the recommended pseudo-randomizer; the text contains no occurrence of "Proximity".
6. Draft 211.2-P-3.2 (April 2026, pink sheet, not normative): reference [2] becomes 131.0-B-6 "Forthcoming"; Annex A adds the row "6 Randomizer 3.4.7 O.1"; the randomizer moves to 3.4.7 and 3.4.7.2.8 keeps h(x) = x^8 + x^6 + x^4 + x^3 + x^2 + x + 1 (3.4.7.2.9: 255 bits); adds LDPC k=4096 r=2/3 (3.4.5) and k=7136 r=7/8 (3.4.6).
7. FSK link coding option (no coding, convolutional, LDPC): the question is on the whiteboard under the FSK pivot (`AGENT_WHITEBOARD.md`), to be decided when FSK work starts.

**131.0-B-3 cite (verified, Duke 2026-10-01, against the PDF):** 211.2-B-3 normatively cites 131.0-B-3 (Issue 3). B-3 was retrieved from the CCSDS archive (Silver Book entry 3574): `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/03//131x0b3s.pdf` (keep the double slash before the file name; 98 pages; cover "CCSDS 131.0-B-3, Blue Book, September 2017", stamped "CCSDS Historical Document"). B-4 and B-2 EC1 are at the same path as `131x0b4s.pdf` and `131x0b2ec1s.pdf`. **B-3 to B-5 mapping:** chapters 1 to 12 keep the same numbers in B-5, which adds chapter 13. B-3 chapter 8 is LDPC of a stream of SMTFs (8.3 Randomization), chapter 10 is the Pseudo-Randomizer, and Table 12-1 is in 12.3. Within 10.4, B-3 10.4.1 (polynomial) is B-5 10.4.1 and 10.4.2; B-3 10.4.2 (start, repeat, all-ones initialization) is B-5 10.4.3; B-3 Figure 10-2 is B-5 Figures 10-2 and 10-3. The B-6 text matches the constants in code (G1 171, G2 133 with G2 inversion, LDPC (2048, 1024), CSM `034776C7272895B0`).

**Source URLs (checked 2026-10-01):** 131.0-B-6 EC1 `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2026/06/131x0b6ec1.pdf` (`ccsds.org/Pubs/131x0b6.pdf` and `131x0b6e1.pdf` are 404: do not cite them); 231.0-B-3 `https://ccsds.org/Pubs/231x0b3s.pdf` (`231x0b3.pdf` is 404); 231.0-B-4 with Cor. 1 `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2026/07/231x0b4e1c1.pdf` (the older `https://ccsds.org/Pubs/231x0b4e1.pdf` lacks Cor. 1: stale; `ccsds.org/Pubs/231x0b4e1c1.pdf` is 404); `ccsds.org/Pubs/131x0b5.pdf` serves the superseded 131.0-B-5 (HTTP 200): do not cite; 211.0-B-6 EC1 `https://ccsds.org/Pubs/211x0b6e1.pdf` (`211x0b6.pdf` is 404); 211.2-B-3 `https://ccsds.org/Pubs/211x2b3.pdf`. `131x0b5s.pdf` and `131x0b6s.pdf` on the `2025/03//` archive path return 404: do not cite them (the Silver Books entry for 131.0-B-5-S is `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2026/05/131x0b5s.pdf`, HTTP 200). The B-3 archive URL above (`131x0b3s.pdf`) still works.

**211.2-B-3 vs 131.0-B-6 (compared against the PDF text, 2026-10-01).** 211.2-B-3 points at 131.0-B-3 for the code definitions (3.4.3.1, 3.4.4.3).

- Same: convolutional rate 1/2, constraint length 7 (211.2 3.4.3.1; B-6 4.3.1), connection vectors G1 = 1111001 (171 octal), G2 = 1011011 (133 octal) and G2 output inversion (B-6 4.3.1 (4), (5); 211.2 3.4.3.1 Note 1; identical in B-3 and B-5 3.3.1). LDPC (n=2048, k=1024) r = 1/2 (211.2 3.4.4.3; B-6 8.4). LDPC sync marker, 64-bit `034776C7272895B0` (211.2 3.4.4.6; B-6 9.3.4). Randomizer procedure: XOR from the first bit, sync marker not randomized (211.2 3.4.5.2.4 to 3.4.5.2.7; B-6 10.3.2 to 10.3.4). A rough comparison of the numeric table rows in the B-3, B-5 and B-6 text (agent, 2026-10-01; not a full word-for-word diff) found differing rows only in the sync-marker patterns and the Turbo block-length tables. Neither book has a convolutional termination clause: B-6 uses "trellis termination" for Turbo only (7.3.10), and the 211.2 "Tail sequence" is idle bits (3.3.5.1).
- Different: puncturing (211.2 none, 3.4.3.1 Note 2; B-6 4.4.1 (2) has 2/3, 3/4, 5/6, 7/8, Table 4-1). Randomizer polynomial and seed (above; B-6 10.4.1 x^17 + x^14 + 1, seed 11000111000111000, 10.4.3). Randomizer scope (B-6 10.1: mandatory; 211.2: LDPC only, 3.4.4.4). Frame marker (Prox-1 24-bit PLTU ASM `FAF320`, 3.2.3.2, plus CRC-32, 3.2.5.1; idle data PN `352EF853`, 3.3.2.2). LDPC message blocks (Prox-1 fixed 1024-bit blocks, 3.4.4.1 and 3.4.4.2). B-6 slicing is generic (B-6 3); B-5 chapter 8 (stream of SMTFs) has no chapter of its own in B-6 (chapter 8 is 8.1 to 8.4).

**Randomizer reset rule (resolved, Duke, verified against the PDFs):**

- B-3 and B-4 chapter 10 are identical. Only the 255-bit generator h(x) = x^8 + x^7 + x^5 + x^3 + 1 exists, with an all-ones seed, reset at the start of each codeblock, codeword, or Transfer Frame (10.4.2). The sync marker is not randomized (10.3.4 Note 1). Table 12-1 lists the randomizer as Present or Absent.
- B-5 adds the 131071-bit generator h(x) = x^17 + x^14 + 1 with seed 11000111000111000, and keeps the 255-bit one as legacy (10.4.2). The reset text is the same (10.4.3). Table 12-1 lists Long, Short or Absent.
- B-5 to B-6: the reset rule in 10.4.3 is unchanged. Randomizing becomes mandatory, the CSM replaces the ASM in 10.3, 10.2 is split per coding scheme (10.2.2 to 10.2.5), and the LDPC stream-of-SMTFs mode is gone.
- The CSM is never randomized. Under slicing the 32-bit ASM sits inside the data and IS randomized (B-5 8.3.3; B-6 Fig 3-2).
- B-5 8.3.3 says there is no reset at codeword boundaries within the codeblock, for a multi-codeword LDPC codeblock. B-6 10.4.3 initializes the generator "at the start of each codeblock, codeword, or Transfer Frame", and B-6 1.5.1.3 defines "codeblock" for R-S coding only; B-6 has no text for a multi-codeword LDPC codeblock.

**Randomizer sequences: 131.0-B-6 Fig 10-2 and Fig 10-3, 231.0-B-4 6.2 (Duke read the PDFs; the 40-bit checks were re-run by the agent with Duke's reference script, 2026-10-01).**

- **131.0-B-6 Fig 10-2 (page 10-3), 131071-bit sequence, h(x) = x^17 + x^14 + 1 (10.4.1).** As Duke read the figure: 17 boxes X16 to X0, left to right, shift left to right, output taken from X0, feedback X14 XOR X0 into X16. Seed `11000111000111000` (10.4.3) loaded as written, leftmost character into X16, reproduces the first 40 bits printed in 10.4.3 NOTE 2: `0001 1100 0111 0001 1011 1001 0001 1011 1010 1001`. The reversed seed gives `1100 0111 0001 1100 ...` and fails. Period 131071 (script). The figure does not label which seed character goes to which box, and 10.5 says Figures 10-2 and 10-3 represent "possible generators": the taps, direction and output are fixed by the figure, and the seed-to-box mapping is pinned by the printed 40 bits.
- **Unit-test recipe (131071-bit).** Stages s[0..16] = X16..X0, s = the seed characters in order. Each step: output s[16]; fb = s[2] XOR s[16]; s = [fb] + s[0..15]. The test compares the first 40 output bits with the printed 40 bits and **must fail if they differ**. Handy extra check: the first 17 output bits equal the seed string reversed, `00011100011100011` (script). Negative test: the reversed seed must not reproduce the printed bits.
- **Legacy 255-bit sequence, Fig 10-3 (page 10-4), h(x) = x^8 + x^7 + x^5 + x^3 + 1 (10.4.2).** B-6 labels the stages X8..X1, shift left to right, output from X1, all-ones seed, feedback X8 XOR X6 XOR X4 XOR X1 into X8. First 40 bits `1111 1111 0100 1000 0000 1110 1100 0000 1001 1010` (10.4.3 NOTE 2), period 255 (script). **Implementer warning:** tapping the stages named by the polynomial exponents (X8, X7, X5, X3, X1) locks the register at all ones (recomputed). The taps follow the delay count from the output (the wire for x^k is k delays from the output). Among all non-empty subsets of the 8 stages, only {X8, X6, X4, X1} reproduces the printed bits (script search). Recipe: s[0..7] = X8..X1 all ones; output s[7]; fb = s[0] XOR s[2] XOR s[4] XOR s[7]; s = [fb] + s[0..6]. Fail if the first 40 bits differ.
- **231.0-B-4 6.2 (current; p.6-1, "6.2 RANDOMIZER DESCRIPTION"), h(x) = x^8 + x^6 + x^4 + x^3 + x^2 + x + 1.** B-4 6.2, Fig 6-1 (p.6-2) and 6.3.1 have the same text as the Historical 231.0-B-3 (checked against `231x0b4e1c1.pdf`, 2026-10-08). The Fig 6-1 wiring read below was done on the B-3 figure. "This sequence repeats after 255 bits"; first 40 bits `1111 1111 0011 1001 1001 1110 0101 1010 0110 1000`; Fig 6-1 "Initialize to an 'all ones' state" (stages X8..X1). 6.3.1: the BTG "shall be preset to the 'all-ones' state at the start of Transfer Frame(s)" (231.0-B-4 6.3.2, LDPC: "at the start of each codeword"). Test recipe (taps derived from the polynomial; the printed 40 bits are matched, Fig 6-1 on page 6-2 was viewed rendered (2026-10-01) and shows XOR (modulo-2) adders into stages X6, X4, X3, X2 and X1 plus the X1 output fed directly into X8; that wiring matches the polynomial, and the vector-drawing read of the same page (PyMuPDF: adders on the stage line after X7, X5, X4, X3, X2 plus the X1 output, fed into X8) gives the same taps, so the figure wiring is confirmed against the polynomial): s[0..7] = X8..X1 all ones; output s[7]; fb = s[1] XOR s[3] XOR s[4] XOR s[5] XOR s[6] XOR s[7]; s = [fb] + s[0..6]; period 255 (script). The 211.2-B-3 3.4.5.2.8 to 3.4.5.2.10 sequence has the same polynomial, the same 40 bits (Note 1) and an all-ones state at the start of each Codeword; its NOTE says "This is the same polynomial used in reference [E3]" ([E3] = 231.0-B-3).
- **Prox-1 randomizer item: checked against the 211.2-B-3 NOTE and the 231.0-B-4 text.** The Prox-1 LDPC randomizer (211.2-B-3 3.4.5.2.8 to 3.4.5.2.10) is the TC 231.0-B-4 6.2 sequence. It differs from the TM legacy 255-bit sequence in 131.0 (10.4.2), which starts `1111 1111 0100 ...`: the first 9 bits agree and they first differ at bit 10 (`1111 1111 0100` against `1111 1111 0011`). Do not substitute one for the other. The B-6 10.1 mandate and Prox-1: see the answered paragraph above (item 1).

**B-6 derandomization-order text (quoted from the B-6 EC1 PDF; this note is about 131.0-B-6 and is relevant to a TM, AOS or USLP claim under it).** 3.3.2 b)-c) and 3.4.2 b)-c) list the receive steps as "b) The codewords or codeblocks are de-randomized." then "c) Each codeword (or set of I interleaved codewords, in the case of Reed-Solomon codes) is decoded." Fig 2-4 (p. 2-7), receiving end: Code Synchronization, then Pseudo-Random Sequence Removal, then "Reed-Solomon, Turbo, or LDPC Decoding (optional)"; Convolutional Decoding sits below Code Synchronization. 10.3.4: "After locating the CSM in the received data stream, the data immediately following the CSM shall be derandomized." Table 9-1 defines the CADU as "CSM and randomized ... codeword"; 9.1.1: for Turbo or LDPC the CSM "can only be acquired in the coded symbol domain (i.e., before any decoding in the coded symbol domain of the Turbo or LDPC code)". 10.3.4 Note 2: derandomization can use "inverting the soft bit values corresponding to the 'ones' in the pseudo-random sequence". 10.2.3 (convolutional alone): "On the receiving end, it shall be applied to derandomize the data after decoding." 10.2.4 (concatenated): "...it shall be applied to derandomize the data after convolutional decoding but before R-S decoding." 10.2.5 (Turbo or LDPC): "At the receiving end, it shall be applied to the codeword to derandomize the data after decoding." B-5 10.2.2: "On the receiving end, it shall be applied to derandomize the data after convolutional decoding (if used) and codeblock or codeword synchronization but before Reed-Solomon, Turbo, or LDPC decoding (if any of these are used)." The August 2025 pink sheet 131.0-P-5.1 (`https://ccsds.org/wp-content/uploads/2025/08/131x0p51.pdf`) has the same 10.2 text as B-6 EC1 (whole of 10.2 compared). Green Book 130.1-G-3 (June 2020) 9.2.3: "On the receiving end, it is applied to derandomize the data after convolutional decoding (if used) and codeblock or codeword synchronization, but before RS decoding or Turbo decoding (if either is used)." Search record: no public clarification, corrigendum, EC2, 131.0-P-6.x pink sheet or errata page touching B-6 10.2.5 was found (the ccsds.org Blue Books listing has no corrigendum entry for 131.0-B-6; the Review menu lists 131.0-P-5.1 only for 131.0); the search is not exhaustive; internal CCSDS trackers are not accessible (cwe.ccsds.org returns HTTP 403). For Proximity-1 the receive order is given in 211.2-B-3 3.4.5.2.2 ("before decoding"), quoted in the answered paragraph above.

**Editorial note:** B-6 4.4.2 contains the Word cross-reference error "table Error! Reference source not found."; the table is Table 4-1.

**Footnote, 235.1:** CCSDS 235.1 (Space Communications Session Control) is a **Red Book draft** (235.1-R-1, May 2026, agency review at `https://ccsds.org/review/ccsds-235-1-r-1/`), not a Blue Book. It is not a Recommended Standard yet and Starcom makes no claim against it. Hailing in Starcom follows 211.0-B-6 §6.
