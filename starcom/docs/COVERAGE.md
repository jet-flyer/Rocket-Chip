# Starcom Blue Book coverage

**Status:** Living. Clause walk, not a published PICS.

This file answers two questions `CONFORMANCE.md` does not:

1. **Walk** — which Blue Book sections have we implemented, left 0, or not opened yet.
2. **Neighbors** — when you sit in a clause, what else is load-bearing (the book’s own “see § / as specified in …”, plus cites already in the glossary, SAD, ICD, and CONFORMANCE).

The PDF is the authority. If this file disagrees with the book, the book wins; fix this file.

## SSOT

| File | Owns |
|------|------|
| the Blue Book PDF | the requirement |
| [`CONFORMANCE.md`](CONFORMANCE.md) | the **published tick** (PICS mark or explicit non-tick) |
| **this file** | **status + neighbors + test pointer** for the walk |
| [`SAD.md`](SAD.md) | working bit tables / field maps |
| [`GLOSSARY.md`](GLOSSARY.md) | term → section index |
| [`ICD.md`](ICD.md) | codec / engine handshake |

Do not copy SAD bit layouts or glossary definitions here. Do not retcon a CONFORMANCE Level to Full from a row here — CONFORMANCE’s “Full needs a test pointer” rule still applies.

## Status

| Status | Means |
|--------|--------|
| **unread** | ToC is listed; this sitting has not walked the clause. Not a silent 0. |
| **0** | Walked. Not implemented (or not in `starcom::ccsds`). |
| **partial** | Walked. Some SHALLs coded and tested; leftovers named in Notes. |
| **Full** | Walked. In-scope SHALLs coded **and** a test pointer exists. |
| **out of scope** | Walked. Starcom will not implement (named reason). |
| **forbidden** | The book forbids it. Do not build. |

`Best effort` is a CONFORMANCE PHY/bearer level, not a clause status here.

**Grain:** one row per ToC section by default. Explode to a PICS option or table-event only where CONFORMANCE already talks that way (211.2 O.1 encode vs decode; mixed-stream ban; V-3 DFC O.1; COP-1 Table 5-1 leftovers).

**Maintenance:** update the row in the **same commit** as the TU. An untouched matrix is a failed experiment. Deeper “see §” harvest happens when you sit in that clause, not as a PDF dump.

**How to look up:** find the ID, then walk **Neighbors**. That is the “don’t miss related guidance” mechanism. Graphify/RAG are query UIs over this file and the PDF; they do not write status.

## How agents use this

When the sitting touches a Blue Book clause (new codec, leftover option, CONFORMANCE row, SAD field map):

1. Find the row in this file (book + `§` / table / PICS item).
2. Walk **Neighbors** — those are the coupled constraints. Open the cited PDF for anything you will code or tick.
3. Code against the PDF. SAD/ICD are working copies.
4. In the **same commit** as the TU: set Status, Claim, Code/test, Neighbors. **Full** needs a test pointer. Do not retcon [`CONFORMANCE.md`](CONFORMANCE.md) from a row here.

Do not ingest `starcom/standards/ccsds/*.pdf` into graphify. This file is the map; the PDF is the authority.

All eight shelf books below are filled at section grain.

PDFs: [`../../starcom/standards/ccsds/`](../standards/ccsds/).

---

## 211.2-B-3 — Coding and Synchronization (filled)

Issue 3, October 2019. `CCSDS-211.2-B-3.pdf`. CONFORMANCE claims that live here: PLTU envelope, hunt, coding O.1 (encode Full / decode 0), mixed V-3/V-4 on one stream (forbidden). Repeater is not a 211.2 product (see 133.0 §2.4).

PICS Annex A item 2 (Idle data) is **mandatory** in the book and **0** in the core. CONFORMANCE does not tick “whole C&S sublayer.” Do not read PLTU Full as Idle Full.

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | Fig 1-1 bit numbering (SAD field-map preamble); §1.6 conventions |
| §2 | Overview | unread | — | — | §2.4 C&S send/receive list; 211.1 PHY; 211.0 / 732.1 frame sublayers |
| §3.1 | C&S overview | unread | — | — | §3.2–§3.6 |
| §3.2 | PLTU | Full | PLTU | `pltu.h` / `test_pltu.cpp` | Fig 3-1; §3.2.3–§3.2.5; Annex C; §3.5.2 construct; §3.6 delimit |
| §3.2.3 | ASM `FAF320` | Full | PLTU | `kPltuAsm`; `test_reject_bad_asm`; `test_asm_in_crc` | §3.2.5.4 ASM **not** in CRC; §3.6.3 locate PLTU; hunt is exact (book *allows* bit errors; ICD does not) |
| §3.2.4 | Transfer Frame (V-3 xor V-4 per PLTU) | Full | PLTU; USLP in PLTU | `decode_pltu` / `encode_pltu`; `test_reject_tfvn_unknown` | 211.0 §3.2 V-3; 732.1 §4.1 USLP; §3.6.4 TFVN → length; **forbidden** mixed versions on one stream (CONFORMANCE) |
| Mixed V-3 and V-4 on one PLTU stream | (book: one version per stream) | forbidden | Mixed V-3/V-4 | — | §3.2.4; SAD D-4; `decode_pltu` TFVN branch is per candidate, not a mixer |
| §3.2.5 | CRC-32 field | Full | PLTU | `crc32()`; `test_crc_*`; `test_reject_bad_crc` | **Annex C** (procedure); §3.2.3 ASM excluded; §3.6.4 find CRC from TFVN; §3.6.5/§3.6.6 syndrome; 732.1 Annex B FECF is a **different** CRC-16 (all-ones init) |
| §3.3 | Idle data | Full (core PN generator + skip) | Coding & Synchronization | `csTxStart` / `csTxPull` (`kCsIdlePn = 0x352EF853U`, `cs_stream.h`) + `test_cs_stream.cpp` | PN `352EF853` (§3.3.2.2); Acquisition / Idle / Tail (§3.3.3–§3.3.5); receive lock & skip: `csRxStep`, `test_tx_stream_phases_idle_and_marks`, `test_stage05_capture_replay_and_heap`; 211.0 §6 MAC timers drive TX turn phase durations |
| §3.4 | Channel coding | partial | Coding | `conv.h` / `ldpc.h` / `test_coding.cpp` | PICS O.1 (at least one of uncoded / conv / LDPC); §3.4.2–§3.4.5 exploded below; 211.1 not this book |
| §3.4.2 uncoded (O.1) | Uncoded C&S bitstream | Full | PLTU + `CsTxStream`/`CsRxSync` | `csTxPull` / `csRxStep` (`cs_stream.h`), `phyUncodedEncode` (`adapters/phy.h`); `test_cs_stream.cpp` | §3.2 envelope; `PhyTier::none` / `best_effort`; `compliant` not offered (211.1) |
| §3.4.3 conv (O.1) | Rate 1/2, K=7, non-punctured | Full (hard Viterbi) | Coding (O.1) | `convEncode`, `convEncodeBit`, `convDecodeInit`, `convDecodeSymbol`, `cs_stream.{h,cpp}`; `test_coding.cpp`, `test_cs_stream.cpp` | 131.0-B-6 **§4.3** (B-5 §3.3; not punctured §4.4); G2 inverted (`max_run <= 14 < 16` verified across all 64 states); encodes/decodes ASM+PLTU+Idle as one stream (§3.4.3.2 NOTE 2) with auto node sync (`convDecodeSymbol`) |
| §3.4.4 LDPC (O.1) | (2048,1024) + CSM | partial | Coding: encode Full; decode 0 | `ldpc_encode_*`; `kLdpcCsm`; `test_ldpc_*` | 131.0-B-6 **§8.4** (B-5 §7.4); CSM `034776C7272895B0` not randomized; §3.3 Idle/fill caller/stream job (`ldpc.h`); Fig 3-3 |
| §3.4.5 LDPC randomizer | Codeword PN, not CSM | partial | Coding: encode Full; decode 0 | `ldpc_randomize`; `test_ldpc_zero_is_pn` | §3.4.4.4; 131.0-B-6 §8.2.2 / §10; init all-ones per codeword |
| §3.5 | Send-side C&S procedures | Full (core stream; time-tag HW latch Stage 4a) | PLTU + `CsTxStream` + Coding | `encodePltu`, `csTxStart`/`csTxQueuePltu`/`csTxPull`/`csTxPollAsmMark` (`cs_stream.h`); `convEncode` | §3.5.2 construct PLTU = Full; §3.5.3 insert `0x352EF853` Idle = Full; §3.5.4 selected encoding = Full; §3.5.6 ASM trailing bit/symbol offset capture = Full in core (`CsTxAsmMark`), RP2350 HW latch in Stage 4a |
| §3.5.6 / §3.6.8 | Time tag bit/symbol offset capture | partial (core offsets; §5 correlation Stage 4a) | PICS item 6 O (core bit-23 / symbol offset) | `CsTxAsmMark` (`cs_stream.h`), `CsRxFrame::channel_asm_bit23_idx`; `test_rx_all_bit_phases_uncoded_and_coded` | Core captures exact egress/ingress ASM trailing-edge bit/coded-symbol indices; `211.0 §5` CUC correlation lands in Track P2 / Stage 4a |
| §3.6 | Receive-side C&S procedures | Full (uncoded + K=7 conv) | `CsRxSync` + PLTU + Coding | `csRxInit`/`csRxStep` (`cs_stream.h`), `huntPltu`/`decodePltu`; `test_cs_stream.cpp` | §3.6.2 conv Viterbi decode Full (LDPC decode 0); §3.6.3–§3.6.6 exploded below |
| §3.6.3 | ASM hunt (bit-level) | Full | `CsRxSync` (`0..7` bit phases, `0`-bit unlocked / `1`-bit locked tolerance) | `csRxStep`, `huntPltu`; `test_asm_tolerance_and_rewind_on_false_asm`, `test_bit_slip_and_noise_immunity` | §3.2.3; exact ASM while unlocked, 1-bit tolerance when locked on `0x352EF853`/valid PLTU; rewind to `ASM+1` on header/CRC reject |
| §3.6.4 | TFVN → Frame Length | Full | PLTU + `CsRxSync` | `decodePltu`, `csRxStep`; `test_reject_tfvn_unknown`, `test_reject_v3_length_oob` | PICS 7 / 7.1 / 7.2 / 7.3; 211.0 §3.2.2.10 V-3 11-bit length + dynamic `Maximum_Frame_Length`; 732.1 §4.1.2.7 USLP 16-bit + truncated MIB |
| §3.6.5 | CRC-32 check | Full | PLTU | `decode_pltu` / `crc32`; `test_reject_bad_crc` | Annex C decode; §3.2.5 |
| §3.6.6 | Invalid received frames | Full | PLTU | `test_hunt_bad_crc_consumes_unit` | PICS item 8; mark invalid, search after; `tfvn_unknown` / length OOB: skip one octet (ICD) |
| Annex A | PICS proforma | — | CONFORMANCE | this file + CONFORMANCE | A2.2 items 1–8 below; completing the blank Support column is a published tick, not this walk |
| Annex B | Service primitives (normative) | 0 | — | sans-I/O `encode`/`decode`/`hunt` instead | ChannelAccess.request / .indication; Quality Indicator; not a Starcom type |
| Annex C | CRC-32 procedures (normative) | Full | PLTU | `crc.h` `crc32()`; `test_crc_v3_header_only` golden `BCC004E7` | §3.2.5; G(X)=X³²+X²³+X²¹+X¹¹+X²+1 (`0x00A00805`); init **all-zero**; ASM not covered; **not** ISO-HDLC/Ethernet CRC-32; **not** 732.1 FECF CRC-16 |
| Annex D–F | Security / informative refs / acronyms | unread | — | — | — |

### 211.2 PICS A2.2 (exploded)

O.1 = support at least one of items 3–5.

| Item | Feature | Book | Status here | CONFORMANCE |
|------|---------|------|-------------|-------------|
| 1 | PLTU structure ASM + frame + CRC | §3.2 M | Full | PLTU Full |
| 2 | Idle data | §3.3 M | **Full (`CsTxStream`)** | C&S bitstream (`cs_stream.h`, Stage 1A) |
| 3 | Uncoded | §3.4 O.1 | Full (`CsTxStream`/`CsRxSync` + PLTU) | PLTU / C&S uncoded path |
| 4 | Convolutional | §3.4.3 O.1 | **Full (`convEncode` + hard Viterbi `convDecodeSymbol`)** | Coding / `CsRxSync` |
| 5 | LDPC | §3.4.4–§3.4.5 O.1 | encode Full; decode 0 | Coding |
| 6 | Time tag | §3.5.6, §3.6.8 O | 0 | no tick |
| 7 | TFVN length | §3.6.4 M | Full | PLTU |
| 7.1 | V-3 Frame Length | 211.0 §3.2.2.10 M | Full | Version-3 |
| 7.2 | USLP Frame Length | 732.1 §4.1.2.7 M | Full | USLP in PLTU |
| 7.3 | USLP truncated length | 732.1 Table 5-3 M | Full (MIB supplied) | USLP remainder IVP 9 |
| 8 | Invalid received frames | §3.6.6 M | Full | PLTU hunt |

211.2-B-3 Annex A A2.2 has no separate randomizer row. Item 5 reads "Coding option: LDPC 3.4.4, 3.4.5 O.1" and the Annex says "It is mandatory to support at least one of these items." (items 3, 4, 5 are each O.1). The draft 211.2-P-3.2 (not normative) adds "6 Randomizer 3.4.7 O.1".

---

## 211.0-B-6 — Data Link Layer (filled)

Issue 6, July 2020. `CCSDS-211.0-B-6-EC1.pdf`. CONFORMANCE ticks: V-3 Full; DFC `11` Full; PLCW codec Full; COP-P Full; §6 MAC Full. Annex F Odyssey bitstream is **not** the library default.

Do not read those ticks as a whole-book PICS. Mandatory items still **0** in the core are listed after the walk (timing, segment reassembly, most Type-1 SPDUs).

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | Fig 1-1 bit numbering (same family as 211.2 §1.6) |
| §2 | Overview | unread | — | — | §2.2.2.3 User Defined Data (service); layered model → 211.1 / 211.2 |
| §3.1 | PDU overview | unread | — | — | §3.2 V-3; §3.3 V-4 |
| §3.2 | Version-3 Transfer Frame | Full | Version-3 | `v3.h` / `test_v3.cpp` | Fig 3-2 / 3-3; 211.2 §3.6.4 uses §3.2.2.10 length; SAD field map (working copy) |
| §3.2.2 | V-3 header (10 fields) | Full | Version-3 | `decode_v3` / `encode_v3`; `test_roundtrip_populated`; `coppNextExpFsn` / `encodeMacPFramePltu` (`test_r52_exp_fsn_monotonic_plcw_and_uframe`, `test_r52_mac_p_frame_shares_ve_s`) | TFVN `10`; QoS; PDU Type; DFC; SCID; PCID; Port ID; Src/Dst; Frame Length; FSN (including monotonic `EXP_FSN` via single `VE(S)` across U-frames, PLCWs, and MAC P-frames). PICS DLL-1–DLL-12 |
| §3.2.3.2 DFC `00` | PACKETS in a U-frame | Full | Space Packet PDU codec, Packet Service only | `copp_submit_sdu`; `test_v3_one_sp_n` | 133.0 §4.1; PICS DLL-14 O.1 (at least one DFC) |
| §3.2.3.3 DFC `01` | SEGMENT DATA UNITS | 0 | — (PICS DLL-15 O.1) | — | §8.3 / DLL-42 assemble segments also 0; no reassembly |
| §3.2.3.4 DFC `10` | Reserved | 0 | — (PICS DLL-16 O.1) | `test_reserved_dfc_not_a_service` | Table 3-1 reserved; not a service |
| §3.2.3.5 DFC `11` | USER-DEFINED DATA | Full | User Defined Data | `encode_v3_user_defined` / `copp_submit_user_defined`; `test_user_defined.cpp` | §2.2.2.3 opaque, no reassembly; **not** Annex F bitstream; USLP has no DFC (ICD) |
| §3.2.3.6 | P-frame data field | Full | PLCW + SET V(R) | PLCW on Expedited P-frame; SET V(R) Type-1 SPDU | §3.2.4; Annex B1.5; Port ID / DFC forced `00` on P-frame (`encode_v3`) |
| §3.2.4 | SPDU | partial | PLCW + Type-1 | `spdu.h` / `plcw.h` / `test_mac.cpp` / `test_ocf.cpp` | Fixed-length PLCW Full; Type-1 header/extraction (`nextSpdu`, `encodeType1Spdus`, `extractType1Directives`) and Annex B1.2–B1.5/B1.7 codecs Full (`spdu.{h,cpp}`); Type 2/3 0 |
| §3.2.4.3.2 | PLCW 16-bit | Full | PLCW | `encode_plcw` / `decode_plcw` | Fig 3-5; **not** CLCW; **not** an OCF (Prox-1 has no OCF); Expedited supervisory |
| §3.3 | Version-4 Transfer Frame | Full | USLP in PLTU | `uslp.h` / `test_uslp.cpp` | 732.1 is the V-4 spec; 211.0 §3.3 points there; never nest V-4 in V-3 data (D-4 / 211.2 §3.2.4) |
| §4.1 | Frame sublayer | partial | Version-3 / USLP / COP-P | `frame_sublayer.{h,cpp}` + codecs + `CoppEndpoint` / `test_mac.cpp` | DLL-25/26 Supported; §4.1.3.3 order (`macFifoSource`), MAC P-frame wrapping (`encodeMacPFramePltu`), RX PLTU/V-3/SPDU demux (`decodeFrameSublayerRx`), and §6.3.2.3 `frameSublayerCheckNoFramesPending` live in `frame_sublayer.{h,cpp}`; PERSISTENCE uses DLL-28 exception X108 |
| §4.2 | MAC sublayer (control) | Full | Prox-1 session / MAC | `mac.h` / `test_mac.cpp` | §6 is the state tables; 4.2 is the mechanisms; persistence DLL-27 |
| §4.3 | Data services sublayer | partial | COP-P | `copp_submit_sdu` Seq vs Exp | Two QoS (DLL-36) yes; order/queues are host-loop caps not MIB |
| §4.4 | I/O sublayer | partial | MIB `Maximum_Packet_Size` + `Maximum_Frame_Length` (`DLL-167`) + direct FARM-P delivery sink | `CoppMib::maximum_packet_size` / `maximum_frame_length`, `coppMaxFrameLength` / `coppSetMaxFrameLength`, `macMaxFrameLength` / `macSetMaxFrameLength`; `test_dll167_maximum_frame_length_rx_and_tx`, `test_mac_dynamic_maximum_frame_length`, `test_dll168_maximum_packet_size_and_tx_window_decoupling` | Sans-I/O: caller is the I/O. `DLL-168` (`Maximum_Packet_Size`) and `DLL-167` (`Maximum_Frame_Length`) enforced on TX admission and RX validation with oversized-queue flush on shrink; DLL-42/43 packet reassembly **0**. |
| §4.4.3.3 / §7.2.3.1.2 | I/O-sublayer completion: a Sequence Controlled frame is acknowledged when SE2 removes it on a valid PLCW | partial | Rocket Chip station command latch (the caller is the I/O sublayer); Initialize count | `src/station/cmd_latch.{h,cpp}` (R-61, `5f063d8f`); `FopP::initialize_n` (`copp.h`); tests: 19 cases in `test/test_cmd_latch.cpp`, `test_fop_p_initialize_count` and `test_copp_start_session_clears_seq_queue` (`starcom/tests/unit/test_copp.cpp`); `FopP::last_send_fsn` / `last_send_kind` (7.2.3.1.8 f): the latch arms from the N(S) that FOP-P reports, also when the encode fails after N(S) is assigned (`CmdLatchFop.LatchArmsFromTheNsThatFopPReports`, `CmdLatchFop.EncodeFailureAfterNsAssignedDoesNotStickTheLatch`, `test_copp_encode_failure_still_reports_new_seq`); `coppInitialize` (7.2.3.1.1 d): MAC Initialize clears the Seq queue (`test_hail_fail_initialize_clears_seq_queue`, `test_e58_initialize_clears_seq_queue` in `starcom/tests/unit/test_mac.cpp`; `CmdLatchFop.MacHailFailClearsQueuedSeqFrameAndNextLatchGetsItsOwnNs`; SE7 through `pump_tick`: `StarcomBytePump.Se7ResyncAbortThroughPumpTickClearsSeqQueue`) | Delivered over the link when a valid PLCW has N(R) past the frame N(S), modulo 256 (4.4.3.3 a-c, 7.2.3.1.2, 8.2 e). FOP-P has no give-up (7.2.3.3), so the wall-clock timeout only changes the display ("awaiting confirmation"). An FOP-P Initialize while a command is latched gives "not confirmed", never success; `FopP::initialize_n` counts every Initialize. The resend count is statistics only. Only the vehicle ACK SDU means "executed". Partial: the core has no I/O sublayer object; the station command latch is the caller-side part, for tracked commands only. |
| §5 | Timing services | 0 | — (PICS DLL-52–64 many **M**) | — | 211.2 §3.5.6 / §3.6.8 time tag also 0; Annex B2 Time Distribution SPDU 0; not IVP 0–25 |
| §6 | Data services operations (session / MAC / hailing) | Full | Prox-1 session / MAC | `MacSession`; `test_full_hail_tables`; `test_half_and_simplex` | Tables 6-2–6-13; table 6-14 FIFO; 6.5 PHY *view* (`mac_phy`) is flags, not 211.1; SET V(R) 7.2.3.2 lives here |
| §6.4.2 | Full duplex | Full | Prox-1 session / MAC | `test_full_hail_tables`; `test_valid_frame_s48_e17`; `test_r49_full_duplex_e14_e15_comm_change_queue_and_retry`; `test_r49_full_duplex_e21_e24_rnmd_queue_and_s40_fifo_empty` | PICS DLL-100 **M** (`R-49` closed) |
| §6.4.3 | Half duplex | Full | Prox-1 session / MAC | `test_half_and_simplex`; `test_starcom_prox.cpp`; `test_starcom_comm_change.cpp`; `stars_prox_*` | PICS DLL-101 **O**; CONFORMANCE ticked the full module. Rocket Chip side: the half-duplex rules of Tables 6-10 to 6-12 are generated by STARS (`src/starcom_adapt/prox_gen/`, hooks in `src/starcom_adapt/prox/`, specs in `tools/stars_prox/spec/`; approach `docs/tools/STARS_CODEGEN_APPROACH.md`). Typed `MacChartEffects` (`9d8db0f0`) applies chart effects for split RX/TX `COMM_CHANGE`, `No_Frames_Pending`, `E83`, `PA4`, `E85`, and `PA1_S80` (`e7c49ed7`–`2b1e8b44`). |
| §6.4.4 | Simplex | Full | Prox-1 session / MAC | `test_half_and_simplex`; `test_simplex_no_hail` | PICS DLL-102 **O**; no hailing on simplex (211.2 / glossary) |
| §6.5 | Interface to PHY (via C&S) | 0 as 211.1 | — | `mac_phy()` returns TRANSMIT/MODULATION bits | 211.1 Full not offered; caller drives radio from the bits |
| §6.7 | Receiving operations / frame validation | partial | Prox-1 session / MAC | `mac_on_valid_frame`; COP-P `copp_receive_bytes` | Test_Source / SCID (Annex C); 211.2 §3.6.6 invalid C&S is separate |
| §7 | COP-P | Full | COP-P | `copp.h` / `test_copp.cpp` | FARM-P RE0–RE6 + RE7 report; FOP-P SE0–SE8 (`fopPOnPlcw` S2 `Resync_Response`-only, `fopPHandleRequest` / `coppHandleRequest` + `test_r51_fop_p_s2_se2_no_s1_store_and_resync_response`, `test_r53_fop_p_se5_se6_se7_se8_requests`); modulo-256 `seq_lt`; 232.1 uses the same compare |
| §7.2.3.2 | SET V(R) persistent | Full | Prox-1 session / MAC | `mac_drive_set_vr`; `test_set_vr_persistent` | Annex B1.5 codec; inbound RE2; not a FOP-P table row — MAC activity |
| §7.3.3 | Interface to I/O (`coppSetRxSink` / `take_sdu`) | Full | COP-P | `coppSetRxSink` (`coppDeliverRx`), `coppTakeSdu`; `test_r47_direct_rx_sink_no_drops_and_full_v3_max` | Direct delivery sink passes every FARM-P accepted Expedited and in-sequence U-frame (up to `kV3DataMax`) to the I/O sublayer with zero internal drops; fallback `coppTakeSdu` kept for tests without a sink |
| §8 | I/O sublayer operations | 0 | — | — | §4.4; segment reassembly 0; queues in `CoppEndpoint` are host-loop caps (`kCoppHold`) |
| Annex A | PICS proforma | — | CONFORMANCE | this file | Completing Support is a published tick. M-not-in-core listed below |
| Annex B | Variable-length SPDU formats | partial | SET V(R) + Data Rate tables | `spdu.{h,cpp}` (`encodeSetVr`/`decodeSetVr`, `encodeSetPhy`/`decodeSetPhy`, `encodePhyDataRate`/`decodePhyDataRateBps`/`phyDataRateMatchesModulation`/`phyCodedSymbolRate`/`phyDataRateFromCodedSymbolRate`, `encodeSetControl`/`decodeSetControl`, `encodeSetPlExt`/`decodeSetPlExt`); `test_b126_phy_data_rate_codecs`, `test_set_vr_codec`, `test_annex_b_codecs` | **B1.5 SET V(R) Full.** B1.2–B1.4 / B1.7 SET TRANSMITTER/RECEIVER/CONTROL/PL_EXTENSIONS + §B1.2.6 / §B1.4.6 / §B1.7.10 Data Rate table codecs (`X38`) Full (`spdu.cpp`; `test_b126_phy_data_rate_codecs`). B1.6 / B1.8 O = 0. Type 2 time / Type 3 status = 0 |
| Annex C | MIB (normative) | partial | — | `CoppMib` / `MacMib` / `UslpMib` caller-owned | Names only; **no library default milliseconds**. 211.2 Idle durations are C&S PN, not these timers |
| Annex D | Notifications to vehicle controller | partial | Prox-1 session / MAC | `MacNotify`; `test_rf_link_health.cpp` | Mapped subset (`hail_ok`, `hail_fail`, `comm_change_ok`, `comm_change_failed`, `resync_ok`, `resync_fail`, `token_pass_limit`, `carrier_loss_timer`, `carrier_only_heard`, `end_session`, `#5`–`#7`); `AO_RfManager` consumes #1/#5/#6/#7/#9/#10 (`4b3d964c`). |
| Annex E, H, I, J | informative | unread | — | — | — |
| Annex F | Odyssey 2001 (informative) | out of scope | — (explicit non-default) | `test_user_defined` “not Annex F” | Do not copy Retransmit Flag always 0 / unused Expedited counter |
| Annex G | MRO 2005 (informative) | unread | — | — | Mission profile, not a codec |

### 211.0 PICS M not in the core (gaps vs a whole-book tick)

| Item | Feature | Why 0 |
|------|---------|--------|
| DLL-15 / 42 / 43 | Segment DFC + assemble/verify packets | No reassembly (DFC 11 is opaque) |
| DLL-31 / 32 / 52–64 | Time buffers + §5 timing | Not IVP 0–25; 211.2 time tag also 0 |
| DLL-37–51, 141–142 | I/O sublayer as an object | Sans-I/O; caller owns queues |

---

## 232.1-B-2 — COP-1 (filled)

Issue 2, Sep 2010 (EC 1 Dec 2018, EC 2 Apr 2019, Cor. 1 Apr 2019). `CCSDS-232.1-B-2-EC2-Cor1.pdf`. No PICS annex — the state tables *are* the requirement.

CONFORMANCE: **Full (implemented options)**. FARM-1 Table 6-1 Full. FOP-1 E23 + S4/S5 (E24/E25/E27) + E29 Full. **Do not collapse to “§5 Full.”** Wire is **USLP + CLCW-in-OCF**, not 232.0 TC frames (ICD).

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | — |
| §2 | Overview | unread | — | — | AD / BD / BC service types; 232.0 CLCW; 732.1 OCF |
| §3 | Inter-procedure interfaces | partial | COP-1 | `Cop1Endpoint` verbs | Directives §4; LLIF E41–E46 implemented; E42 tested |
| §4 | Detailed service definition | partial | COP-1 | initiate / terminate APIs | E23–E29 subset; Resume E30–E34 and setup E35–E39 implemented and tested (test_cop1.cpp) |
| §5 | FOP-1 | partial | COP-1 | `fop1.{h,cpp}` (`fop1*`) / `test_cop1.cpp` | Table 5-1 exploded below. States S1–S6 exist in `Fop1State` |
| §5.1 / §5.2 | FOP-1 variables / actions | partial | COP-1 | `Fop1` / `Cop1Mib` (`fop1.h`) | K, T1_Initial, Transmission_Limit, Timeout_Type; sent-queue cap `kFop1SentCap` is host-loop, not MIB |
| §6 | FARM-1 | Full | COP-1 | `farm1.{h,cpp}` (`farm1*`); `test_farm_1_table` | Table 6-1 E1–E11. States Open/Wait/Lockout |
| §6.1 / §6.2 | FARM-1 variables / actions | Full | COP-1 | `Farm1` / `Farm1Mib` (`farm1.h`) | W even, 2–254; PW = NW = W/2 |
| §7 | Managed parameters | partial | COP-1 | `Cop1Mib` / `Farm1Mib` | Table 7-1 Timeout_Type 0/1 present; suspend-related params unused while E30–E34 are 0 |
| Annex A–D | informative | unread | — | — | Annex C is table-format notes |

### 232.1 Table 5-1 / 6-1 (exploded)

| ID | Feature | Status | Code / test | Neighbors |
|----|---------|--------|-------------|-----------|
| Table 6-1 E1–E11 | FARM-1 | Full | `test_farm_1_table` | CLCW flags Lockout/Wait/Retransmit; `farm_1_report` |
| Table 5-1 E1–E22, E101–E104 | FOP-1 CLCW / timeout / wait-queue | partial | `fop_1_on_clcw`; `fop_1_tick`; `test_fop_1_retransmit_flag` | Not listed as a CONFORMANCE leftover; not claimed as a complete main-protocol tick |
| E23 | Initiate AD (no CLCW check) | Full | `cop1_initiate_ad`; `test_fop_1_initiate_and_ack` | → S1 |
| E24 | Initiate AD with CLCW check | Full | `cop1_initiate_ad_with_clcw_check`; `test_fop_1_s4_clcw_check` | → S4 |
| E25 | Initiate AD + Unlock BC | Full | `cop1_initiate_ad_unlock`; `test_fop_1_s5_unlock_and_terminate` | → S5; BC `00` (232.0 §4.1.3.3) |
| E27 | Initiate AD + Set V(R) BC | Full | `cop1_initiate_ad_set_vr`; `test_fop_1_s5_set_vr` | → S5; not the Prox-1 Annex B1.5 SPDU |
| E29 | Terminate AD | Full | `cop1_terminate_ad` | → S6 |
| E26, E28 | other Initiate variants | 0 | — | Table 5-1 still has these rows |
| E30–E34 | Resume AD (by Suspend_State) | 0 | — | CONFORMANCE leftover; SS in the book ≠ MAC `ss` |
| E35–E40 | FOP-1 setup directives | 0 | — | Window/timer knobs exist on `Cop1Mib` as fields, not as E35–E40 |
| E41–E46 | LLIF AD/BC/BD Accept/Reject | 0 | — | CONFORMANCE leftover; Alert [LLIF] |
| Host loop | USLP + OCF CLCW | Full as Starcom wire | `test_host_loop`; `test_host_loop_unlock` | 732.1 OCF; 232.0 §4.2.1 CLCW; **not** 232.0 TC frame |

---

## 232.0-B-4 — TC Space Data Link Protocol (filled)

Issue 4, Oct 2021 (Cor. 1 Oct 2023, EC 1 Oct 2024). `CCSDS-232.0-B-4-EC1-Cor1.pdf`. CONFORMANCE: CLCW codec Full. COP-1 *procedures* are 232.1. Starcom COP-1 **does not** implement the TC Transfer Frame (ICD: USLP in a PLTU).

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | — |
| §2 | Overview | unread | — | — | COP-1 assumed; SDLS optional ch. 6 |
| §3 | Service definition | 0 | — | — | MAP/VC/MC services are TC-frame services; Starcom SDU is Space Packet in USLP/V-3 |
| §4.1 | TC Transfer Frame | 0 | — | no TC-frame codec | 232.1 rides this *or* USLP; we picked USLP. Unlock/Set V(R) *bytes* `00` / `82 00` still from §4.1.3.3 |
| §4.1.3.3 | COP-1 control commands (Unlock / Set V(R)) | Full as bytes | COP-1 | `kCop1Unlock` / `kCop1SetVr*`; `test_fop_1_s5_*` | Distinct from Prox-1 Annex B1.5 SET V(R) SPDU |
| §4.2.1 | CLCW | Full | CLCW | `clcw.h` / `test_clcw_cop1` | Fig 4-6; COP in Effect `01`; lives in USLP OCF later; **not** PLCW |
| §4.3 / §4.4 | TC send/receive procedures | 0 | — | — | Framing procedures for the TC frame we do not codec |
| §5 | Managed parameters (no SDLS) | 0 | — | — | VC/MAP/MC; COP-1 MIB is 232.1 §7 |
| §6 | Protocol with SDLS | out of scope | — | — | 355.0; not CFDP |
| Annex A | PICS | — | CONFORMANCE | CLCW tick only | Do not tick TC frame |
| Annex B–C | informative | unread | — | — | — |

---

## 732.1-B-3 — USLP (filled)

Issue 3, June 2024. `CCSDS-732.1-B-3-EC1.pdf` (EC 1 Oct 2024). CONFORMANCE: Version-4 in the same PLTU Full (non-truncated + truncated annex D + Insert Zone + FECF Annex B). Never nested in the V-3 data field.

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | — |
| §2 | Overview | unread | — | — | 211.0 §3.3; 211.2 PLTU wrapper; COP-1 per VC |
| §3 | Service definition | 0 as named services | — | PDU codec only | MAP/VC/MC/Insert *services* are not Starcom APIs; Insert *Zone field* is §4/§5 |
| §4.1 | USLP Transfer Frame (no SDLS) | Full | USLP in PLTU | `encode_uslp` / `decode_uslp`; `test_uslp.cpp` | Fig 4-1 / 4-2; TFVN `1100`; 211.2 §3.6.4 length |
| §4.1.5 | OCF | Full as field | CLCW (when present) | `ocf_present`; `test_pointer_rule_and_ocf`; COP-1 host loop | 4 octets; carries CLCW for COP-1; Prox-1 V-3 has **no** OCF |
| §4.1.6 / Annex B | FECF CRC-16 | Full | USLP remainder | `crc16_fecf`; `test_fecf_roundtrip_and_bad` | Init **all-ones**; **not** 211.2 Annex C CRC-32; truncated frame forbids FECF |
| §4.2 / §4.3 | Send/receive procedures | 0 | — | codec only | COP-1/COP-P engines are separate books |
| §5 | Managed parameters (no SDLS) | partial | USLP | `UslpMib` | truncated length; insert zone length; FECF present. No invented depths |
| §6 | Protocol with SDLS | out of scope | — | — | 355.0 |
| Annex A | PICS | — | CONFORMANCE | USLP-in-PLTU tick | — |
| Annex B | FECF coding (normative) | Full | USLP remainder | `crc.h` `crc16_fecf` | G(X)=X¹⁶+X¹²+X⁵+1 |
| Annex C | V-3 vs V-4 relationship (normative) | Full as rule | D-4 / mixed-stream forbidden | `test_pltu_composition`; 211.2 §3.2.4 | Same PLTU, never mixed, never nested |
| Annex D | Truncated Transfer Frame | Full | USLP remainder | `test_truncated_roundtrip_and_pltu` | 6–32 octets; MIB length; no insert/FECF (`test_truncated_rejects_insert_or_fecf`) |
| Insert Zone | §4 / §5 / §3.11 | Full as field | USLP remainder | `test_insert_zone` | Length 0 = absent |
| OID VCID 63 | §4.1.2 | 0 as generator | — | `kUslpOidVcid` constant only | Annex H informative |
| Annex E–H | informative | unread | — | — | — |

---

## 133.0-B-2 — Space Packet Protocol (filled)

Issue 2, June 2020 (Editorial Change 1 October 2020, Editorial Change 2 September 2024; neither touches sections 3, 4 or Annex A; no Issue 3), current issue (checked on ccsds.org 2026-10-01). `CCSDS-133.0-B-2-EC2.pdf`; source `https://ccsds.org/Pubs/133x0b2e2.pdf` (do not cite `133x0b2e1.pdf` or `133x0b2.pdf`, both 404). CONFORMANCE: Space Packet PDU codec (partial; Annex A PICS table in CONFORMANCE lists the exceptions). Annex A marks the Octet String items and Packet Assembly / Extraction M (CONFORMANCE, Annex A section); policy is to build the service layer. Not a Starcom product name.

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | — |
| §2 | Overview | unread | — | — | Packet vs Octet String |
| §2.4 | Services assumed from lower layers | — | PLTU repeater (related) | `repeat_pltu` / `PltuRepeatQ` | Store-and-forward **assumed**, not an SPP procedure. Starcom repeater is not a 133.0 product |
| §3.3 | Packet service (PACKET.request §3.3.3.2, PACKET.indication §3.3.3.3: SPP-10 / SPP-11 M) | Full (library; not yet wired into flight) | Space Packet PDU + Service | `space_packet.{h,cpp}`, `space_packet_service.{h,cpp}` (`SpacePacketService`, `SpacePacketEndpoint<MaxPaths>`) | APID; seq; length-minus-one. cFS/PUS/F´ *contents* stay out of `starcom::ccsds` |
| §3.4 | Octet String service (OCTET_STRING.request §3.4.3.2, .indication §3.4.3.3: SPP-2, 6, 7, 8, 12, 13 M; SPP-9 O) | Full (library; not yet wired into flight) | Space Packet Service | `space_packet_service.{h,cpp}` (`SpacePacketService`, `SpacePacketEndpoint<MaxPaths>`); `test_space_packet.cpp`; `test_space_packet_service.cpp` | `SpacePacketEndpoint<MaxPaths>` provides MCU-bounded paths and optional Data Loss Indicator (§3.4.2.4, SPP-9) with peer-reboot resync |
| §4.1 | Space Packet PDU | Full (library) | Space Packet PDU codec + Service | `test_roundtrip`; `test_sp_idle`; `test_reject_sp_pvn`; `StarcomBytePump.IdleApidSecondaryHeaderFlagClear` | Fig 4-1 / 4-2; idle APID `0x7FF`; PVN `000`. `SpacePacketEndpoint<MaxPaths>` keeps per-APID continuous modulo-16384 counters (§4.1.3.4.3.3/.4) with peer-reboot resync. Idle secondary-header flag (§4.1.3.3.3.4) forced to `0` on encode (`space_packet.cpp:66-67`). |
| §4.2 / §4.3 | Send/receive procedures: Packet Assembly §4.2.2, Transfer §4.2.3, Extraction §4.3.2, Reception §4.3.3 (SPP-19 to SPP-22 all M) | Full (library; not yet wired into flight) | Space Packet Service | `space_packet_service.{h,cpp}` (`SpacePacketService`, `SpacePacketEndpoint<MaxPaths>`); `test_space_packet.cpp`; `test_space_packet_service.cpp` | Per-APID SAP demux (`Packet` vs `Octet String`, `Error::sp_sap` on unregistered/wrong service) and Packet Extraction sequence-continuity / Data Loss Indicator check (§4.3.2.2). Counter text: 4.1.3.4.3.3–.4. Flight wiring lands in Step 4.2 (`prox_link_session`). |
| §5 | Managed parameters | 0 as a table | — | `Maximum_Packet_Size` named in SAD MIB working copy; caller supplies | Table 5-1. RC values: CONFORMANCE managed-parameter table |
| Annex A | PICS | — | CONFORMANCE | Draft Annex A table (exceptions: No; service layer not integrated) | Tables A-1 to A-6, SPP-1 to SPP-26 |
| Annex B–D | informative | unread | — | — | — |

---

## 211.1-B-4 — Physical Layer (filled)

Issue 4, Dec 2013 (EC 1 Jan 2018). `CCSDS-211.1-B-4-EC1.pdf`. CONFORMANCE: blanket Full **not offered**. `PhyTier::compliant` is not implemented. Best-effort bearers (LoRa, PIO, FSK continuous) are **not this book**. CCSDS 401.0-B is a different physical layer (Earth station and spacecraft) and is not walked here; URL only in `starcom/standards/README.md`. Range ascent telemetry is RCC 106, also not this book. Note: `DESIGN.md` 2026-10-01.

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | — |
| §2 | Overview | unread | — | — | C&S is 211.2; MAC is 211.0 §6.5 |
| §3.1 | Radio equipment | 0 | 211.1 = 0 | — | — |
| §3.2 | Physical layer functions | 0 | 211.1 = 0 | `mac_phy()` is 211.0 flags | Carrier / symbol-inlock are caller inputs to MAC |
| §3.3 | Controlled channel properties | out of scope as Full | 211.1 = 0 | — | Residual-carrier Bi-Phase-L PM, 60°±5% — not RFM95 FSK/LoRa |
| §3.4 | Performance requirements | 0 | 211.1 = 0 | — | ppm / residual AM |
| Adapter tiers | (Starcom, not a 211.1 clause) | Best effort / 0 | PHY tiers | `PhyDecl`; `test_tiers`; `test_compliant_not_offered` | `none` / `best_effort` uncoded PLTU; `compliant` rejected |
| Annex A | PICS | — | CONFORMANCE | no tick | Do not complete Support as Y |
| Annex B–D | informative | unread | — | — | — |

---

## 131.0-B-6 — TM Synchronization and Channel Coding (filled)

Issue 6, April 2026 (Editorial Correction 1, May 2026), current issue (checked on ccsds.org 2026-10-01). Stored as `CCSDS-131.0-B-6-EC1.pdf`. Historical: the Starcom docs were originally written against 131.0-B-5 (Issue 5, Sep 2023), which is no longer stored. The section numbers below are **B-6**; the B-5 number is in parentheses. 211.2-B-3 itself cites 131.0-B-3. Issue history (document-control pages): B-1 Sep 2003, B-2 Aug 2011, B-3 Sep 2017, B-4 Apr 2022, B-5 Sep 2023, B-6 Apr 2026, EC 1 May 2026. B-6 changes versus B-5 (its own summary): adds a Turbo channel interleaver (§7.3.12), moves slicing into its own §3 for all block codes, and makes the pseudo-randomizer mandatory (§10.1). 131.0-B-3 cite verified (Duke 2026-10-01): B-3 retrieved from `https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/03//131x0b3s.pdf` (98 pp, September 2017, CCSDS Historical Document). Chapters 1 to 12 keep the same numbers in B-5 (B-5 adds chapter 13). Mapping and the randomizer reset rule are in CONFORMANCE. CONFORMANCE: long-haul TM C&S **0** (different sublayer than PLTU). 211.2 **cites** two clauses; those are walked as 211.2 coding, not as a 131.0 product. B-6 makes the pseudo-randomizer mandatory (§10.1, §4.2.2, §5.2.1, §7.2.1, §8.2.2, §3.3.1 d)). **Prox-1:** 211.0-B-6 defers coding to 211.2 (1.2, 2.1.4.2) and has no randomizer text; 211.2-B-3 has its own LDPC-only randomizer (3.4.4.4, 3.4.5), 255 bits, h(x) = x^8 + x^6 + x^4 + x^3 + x^2 + x + 1, which is not B-6 10.4.2 (x^8 + x^7 + x^5 + x^3 + 1) but is the 231.0-B-4 6.2 sequence (checked against the 211.2-B-3 NOTE and the 231.0-B-4 text): do not substitute the 131 randomizer. 211.2 convolutional has no randomizer clause; 211.1-B-4 has none. Same / different list, clause quotes and source URLs are in CONFORMANCE (References).

| ID | Title | Status | Claim | Code / test | Neighbors |
|----|-------|--------|-------|-------------|-----------|
| §1 | Introduction | unread | — | — | B-5 §1.4 Rationale has no B-6 section; B-6 §1.4 is Document Structure (13 sections, 7 annexes). B-5 §1.6 to §1.8 are B-6 §1.5 to §1.7 |
| §2 | Overview | unread | — | — | TM ASM / FECF path ≠ Prox-1 PLTU. New §2.2.4 Transfer Frame Slicing; B-5 §2.2.4 / §2.2.5 (Synchronization, Pseudo-randomizing) are B-6 §2.2.5 / §2.2.6 |
| §3 (new in B-6) | Transfer frame synchronization, slicing, validation | 0 | long-haul TM = 0 | — | B-5 had no chapter 3 of this name (convolutional was §3). §3.1 overview, §3.2 slicing, §3.3 sync with slicing, §3.4 sync without slicing, §3.5 frame validation. Fed by B-5 §8.1, §8.2.3, §8.2.4, §8.2.5 |
| §4.3 (B-5 §3.3) | Basic convolutional code | Full (encode + hard-decision Viterbi decode) | Coding (O.1) | `convEncode`, `convEncodeBit`, `convDecodeInit`, `convDecodeSymbol`, `convDecode`; `test_conv_*`, `test_conv_g2_inversion_max_run_14`, `test_conv_decode_*` | 211.2 §3.4.3 → **this** clause. Punctured §4.4 (B-5 §3.4) = **0** |
| §4.4 (B-5 §3.4) | Punctured convolutional | 0 | — | — | Not 211.2 O.1 |
| §5 (B-5 §4) | Reed-Solomon | 0 | long-haul TM = 0 | — | — |
| §6 (B-5 §5) | Concatenated | 0 | long-haul TM = 0 | — | — |
| §7 (B-5 §6) | Turbo | 0 | long-haul TM = 0 | — | B-6 adds a channel interleaver, §7.3.12 (Table 7-4, Fig 7-5). B-5 §6.2.1 / §6.2.2 are B-6 §7.2.1 / §7.2.2; the B-5 §6.3 items a) to k) are numbered §7.3.1 to §7.3.11 |
| §8.3 (B-5 §7.3) | LDPC rate 223/255 | 0 | — | — | Not the Prox-1 (2048,1024) |
| §8.4 (B-5 §7.4) | LDPC rates 1/2, 2/3, 4/5 | partial: rate 1/2, k=1024 encode only, as 211.2 cite | Coding encode | `ldpc_encode_*`; `test_ldpc_*` | 211.2 §3.4.4 → (n=2048, k=1024). 2/3 and 4/5 = **0**. Decode = **0**. Table 8-5 (B-5 Table 7-5) |
| §8.2 (B-5 §7.2) | LDPC general: sync, randomization (B-6 §8.2.2; B-5 §7.2.2), validation | 0 as TM stream | long-haul TM = 0 | — | 211.2 has its own CSM + randomizer. B-6 restructured the chapters: B-5 §8 (LDPC for a stream of SMTFs) was **dissolved** into B-6 §3 (slicing), §9 (CSM), §10, §11 (Case 3) and §12. Clause pairs: B-5 §8.1 → B-6 §3.1, §3.3.1; §8.2.1 → §2.2.5, §3.3.1, §3.3.2; §8.2.2 (CSM patterns, Table 8-1) → §9.3.3, §9.3.4, Figs 9-1 / 9-2, §3.3.1 a) / Fig 3-2; §8.2.3 (frame validation) → §3.5.2; §8.2.4 (sending) → §3.3.1 a) to e); §8.2.5 (receive) → §3.3.2 a) to e); §8.3.1 to §8.3.2 (randomization) → §3.3.1 d), §10.2.5, §10.3.2. Randomizer reset: resolved (see the coding notes below). B-5 §8.3.3 has no reset at codeword boundaries inside a multi-codeword LDPC codeblock; B-6 10.4.3 initializes the generator "at the start of each codeblock, codeword, or Transfer Frame" and B-6 1.5.1.3 defines "codeblock" for R-S only. B-5 "m codewords per codeblock" (§8.1, Table 12-6) has no B-6 home. B-5 §7.2.1 / §7.2.2 / §7.2.3 → B-6 §8.2.1 / §8.2.2 / §8.2.3 |
| §9 | TM frame synchronization (B-6 "CSM"; B-5 "ASM") | 0 | long-haul TM = 0 | — | **Not** Prox-1 `FAF320` (211.2 §3.2.3). LDPC 1/2 CSM `034776C7272895B0` is the same in B-5 and B-6. B-5 ch. 9 = B-6 ch. 9 (ASM renamed CSM). B-5 §9.6 (ASM for the embedded data stream, `352EF853`) has **no B-6 home** (dropped) |
| §10 | TM pseudo-randomizer | 0 | long-haul TM = 0 | — | **Mandatory in B-6** (§10.1; B-5 allowed omitting it, Table 12-1 "Absent"). Per-coding rules §10.2.2 to §10.2.5. Sequences: §10.4.1 131071-bit, h(x) = x^17 + x^14 + 1; §10.4.2 legacy 255-bit, h(x) = x^8 + x^7 + x^5 + x^3 + 1. 211.2 §3.4.5 is the Prox LDPC randomizer; its 255-bit polynomial differs from §10.4.2 (211.2 3.4.5.2.8, same as 231.0-B-4 6.2; do not substitute the 131 sequence; Fig 10-2 / 10-3 verified, see the coding notes below; the B-6 10.1 mandate versus Prox-1 is answered in CONFORMANCE, Prox-1 randomizer paragraph) |
| §11 | Transfer frame lengths | 0 | long-haul TM = 0 | — | Prox length is 211.0 / 732.1 / 211.2 §3.6.4. New §11.5 Case 3 (slicing; was B-5 §11.9 Case 7); B-5 §11.5 to §11.8 → B-6 §11.6 to §11.9 |
| §12 | Managed parameters (Tables 12-1 to 12-5 in B-6) | 0 | — | — | B-6 adds Slicing and Channel Interleaver rows; Table 12-5 (LDPC of a Transfer Frame) includes Slicing present / absent. B-5 §12.8 (Table 12-6, m = 1 to 8) and §12.9 (Table 12-7) have **no B-6 home** |
| §13 | Ground-to-space / space-to-space | unread | — | — | B-5 §13.4 (coding of a stream of SMTFs) has **no B-6 home**, replaced by generic slicing (§3). §13.2 Turbo, §13.3 LDPC retained |
| Annex A–G | | unread | — | — | Annex A service is TM, not PLTU |

**131.0 coding notes for the implementer (B-6, LDPC or RS; Duke, verified against the PDFs):**

- Reset the generator per LDPC codeword, or per whole RS codeblock after interleaving. The reset is not continuous across the stream; every CADU restarts it.
- XOR bit by bit with the long sequence (x^17 + x^14 + 1, seed 11000111000111000) or the legacy 255-bit one (x^8 + x^7 + x^5 + x^3 + 1, all-ones seed). Then prepend the CSM, unrandomized. B-6 has no "no randomizer" option.
- On receive under 131.0-B-6 (TM, AOS, USLP): the text is quoted in CONFORMANCE ("B-6 derandomization-order text"): 3.3.2 / 3.4.2 b)-c), Fig 2-4 and 10.3.4 put derandomization before decoding; 10.2.5 reads "At the receiving end, it shall be applied to the codeword to derandomize the data after decoding." For Prox-1 LDPC, 211.2-B-3 3.4.5.2.2 reads "...shall be applied to de-randomize the randomized LDPC Codewords before decoding."
- 131071-bit sequence, Fig 10-2 (page 10-3), verified (Duke read the figure; the agent re-ran the reference script, 2026-10-01): 17 boxes X16..X0, output from X0, feedback X14 XOR X0 into X16. Load the seed 11000111000111000 as written (leftmost character into X16); the first 40 output bits then equal the 10.4.3 Note 2 bits `0001 1100 0111 0001 1011 1001 0001 1011 1010 1001`. The reversed seed fails. Period 131071. The figure does not label which seed character goes to which box (10.5: "possible generators"), so the seed mapping is pinned by the printed 40 bits. Unit test: compare the first 40 bits with the printed bits and fail if they differ; also the first 17 output bits equal the seed reversed. Recipe in CONFORMANCE.
- Legacy 255-bit sequence, Fig 10-3 (page 10-4): stages X8..X1, all-ones seed, output from X1, feedback X8 XOR X6 XOR X4 XOR X1; first 40 bits `1111 1111 0100 1000 0000 1110 1100 0000 1001 1010`, period 255. Warning: tapping the stages named by the polynomial exponents (X8, X7, X5, X3, X1) locks at all ones; the taps follow the delay count from the output.
- Prox-1 LDPC randomizer (211.2-B-3 3.4.5.2.8 to 3.4.5.2.10) is the 231.0-B-4 6.2 sequence (x^8 + x^6 + x^4 + x^3 + x^2 + x + 1, first 40 bits `1111 1111 0011 1001 ...`): checked against the 211.2-B-3 NOTE and the 231.0-B-4 text. It differs from the 131.0 legacy 255-bit sequence (first 9 bits agree, first difference at bit 10).
- Interoperating with B-5 LDPC stream of SMTFs: one reset per codeblock of m codewords (B-5 §8.3), not per codeword.

---

## Active Shelf Additions & Remaining Off-Shelf Books

| Book | Why it appears | Status |
|------|----------------|--------|
| `727.0-B-5` CFDP (plus `720.1-G-4` Green) | Post-mission flight-log file delivery (`APID 0x01F`) | **On shelf (`shelf.json`):** Class 1 + Transaction Closure implemented in `starcom::cfdp` (`starcom/docs/CFDP_PICS.md`); Class 2 RF offload in Phase 3 |
| `660.0-B-2` XTCE 1.2 | Mission database schema (`docs/gcs/yamcs/mdb/rocketchip.xml`) | **On shelf (`shelf.json`)** + official `SpaceSystem.xsd` in SANA cache |
| `355.0-B-2` SDLS | Data Link security (distinct from CFDP and `232.0`/`732.1` ch. 6) | **On shelf (`shelf.json`)**; implementation deferred |
| `121.0-B-3` Lossless Data Compression | Future telemetry/log compression | **On shelf (`shelf.json`)**; implementation deferred |
| ECSS-E-ST-50-12C SpaceWire | URL-only; gated | not in this walk |
