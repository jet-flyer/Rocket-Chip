# Briefing for Gemini: Review 1 of the FSK Bitstream & PICS Plan Draft

- **Date:** 2026-12-16 (America/Chicago)
- **Reviewer:** Claude Opus (Antigravity harness), for Nathan
- **Target:** `docs/reports/2026-12-16_fsk-bitstream-pics-plan-draft.md` (baseline `main` at `592852ff`)
- **Scope of review:** Major gaps only. No style or wording nits.
- **Labels:** **[F]** = read from repo code, a repo doc, or the CCSDS shelf (`query_ccsds.py`). **[I]** = inference or calculation. Verify each [I] before you write it into the plan as fact.

## What to do with this briefing

1. Copy the "Findings" section below into the draft as `### Review 1: Claude Opus (Antigravity), 2026-12-16` under `## 8. Cross-Agent Reviews`. Keep it as written. It is the review record.
2. Add one row for each finding (`C1`..`C10`) to `## 9. Review Disposition Table`. Suggested rows are at the end of this file.
3. Change Sections 1–7 of the draft to close each finding. Each finding has a "Required change" line. If you do not agree with a finding, do not change the body for it. Write the reason in the disposition row as `Rejected: <reason>`.
4. Do not decide items marked **(Nathan)**. Write them as open decisions for Nathan.
5. Verify every [I] item against the source named in it. Change the label to [F] only after you read the source. The SX1276 PDF text can be extracted with `pypdf` (132 pages); the page numbers in this briefing are the printed DS Rev. 4 page numbers.
6. Do not edit the two old plans in `docs/plans/active/`. Do not commit. Nathan reviews the result.

---

## Findings

### C1 — No hard limit on TX in continuous mode (highest priority)

- **[F]** Today's LoRa link ends each TX turn in the chip. SX1276 DS Rev. 4 §4.1.3 p.38 (LoRa TX): "Upon completion the TxDone interrupt is issued and the radio returns to Standby mode."
- **[F]** Continuous mode has no packet engine. DS §4.2.12.1 p.70: "The FIFO and packet handler are thus inactive." The FSK end-of-TX flag is `PacketSent` (RegIrqFlags2 bit 3, p.104): "Set in Tx when the complete packet has been sent." The FSK sequencer leaves its Transmit state only "On PacketSent" (DS §4.2.8.4 Fig. 24, p.64).
- **[I]** So in continuous mode, no chip event ends a TX turn. The chip transmits until firmware writes `RegOpMode` or drives `RST`. (The DS has no sentence that says this directly. It follows from the three cites above.)
- **[I]** The draft's TX DMA feeder has an "Idle fallback" (draft L89, L132). If the feeder loops on its own, a hung ARM core leaves DMA and PIO sending `0x352EF853` with no end. This is a stuck transmitter.
- **[I]** A watchdog reset of the RP2350 does not reset the SX1276. The radio stays in TX until boot code drives `RST` or writes `RegOpMode`.
- **[F]** `rfm95w*`, `rfm95w_airtime.cpp` and `ao_radio*` are in `[isolate:safety-critical]` under "Tier 6: radio timeouts and lost-link failsafe" (`scripts/ci/firmware_paths.txt` L425–439). The existing radio HW TX timeout works on a missing TxDone. Continuous mode has no TxDone.
- **[F]** `docs/hardware/PIO_BUDGET.md` L40 lists a candidate "RF last-gasp beacon on PIO1" that sends RF while the ARM cores are hung. This conflicts with a hard TX limit.
- **Required change:** Add a TX-bounding design to Stage 2 (2a/2b), and add its tests to the Stage 2 exit gate:
  1. A hard maximum duration for each TX turn, enforced by a hardware timer alarm or ISR, not by the AO.
  2. A radio reset or Sleep write on a watchdog trip, and as an early step in boot.
  3. A TX DMA feed that stops when software stops refilling it. It must not loop forever.
  4. A new definition of what the gate's "forced TX timeout" check proves in continuous mode (`SESSION_CHECKLIST.md` item 6a.3).
  5. An open decision for Nathan on the PIO1 last-gasp beacon candidate **(Nathan)**.

### C2 — No legal path or link budget for the fast rates

- **[F]** The old plan has a form table with a legal path and range for each PHY form (`docs/plans/active/FSK_PIVOT_PLAN_2026-10-08.md` L110–127). The draft drops it.
- **[F]** The draft parks FHSS (draft §1.5). Single-channel FSK then has three legal paths:
  - §15.249: −1.25 dBm EIRP.
  - Form C, §15.247(a)(2) DTS: needs 6 dB BW ≥ 500 kHz and a PSD pass. This needs test T5, which is blocked (no spectrum analyzer; old plan B8, L435).
  - Part 97: old check G9 is still open (old plan L438).
- **[F]** Old plan L127: "Form D ... covers L3 high (4.46 km) only at ≤ 4.8 kb/s."
- **[F]** Datasheet sensitivity, as quoted in old plan F-S4 (L759): −109 dBm at 38.4 kb/s, −96 dBm at 250 kb/s (split RF path).
- **[I] Calc:** Free-space loss at 4.46 km and 915 MHz is about 104.7 dB. Under §15.249 with a 2 dBi ground antenna, the received level is about −104 dBm. That is about 8 dB short of the 250 kb/s sensitivity. So 256 kb/s cannot close L3 under §15.249. At +17 dBm conducted with 2.9 dBi on the vehicle, the margin at 250 kb/s is about 13 dB, but only Part 97 allows that power for narrow single-channel FSK.
- **[F]** Part 97 on 33 cm (eCFR text, read through a web-search summary on 2026-12-16; re-read the eCFR page before you quote it):
  - §97.305(c): 902–928 MHz allows RTTY and data emissions under standards (f)(7), (f)(8) and (f)(12). §97.307(f)(8) allows F1D-class data emissions. There is no symbol-rate or numeric bandwidth limit on 33 cm. (The 56 kbaud / 19.6 kbaud limits apply to lower bands.) §97.307(a) still applies: do not use more bandwidth than the information rate needs.
  - §97.309(b): an unspecified digital code (for example a CCSDS frame) is allowed if it is not used to obscure the meaning of the message. §97.113(a)(4) prohibits encryption (`starcom/docs/comparison.md` item K).
  - §97.119(a): send the call sign at the end of each communication and at least every 10 minutes during it. §97.119(b)(3): an RTTY/data ID must use a *specified* digital code (§97.309(a)). Other allowed methods are CW and phone.
  - §97.303(g): within 241 km of White Sands Missile Range (the TX/NM box), 33 cm power is limited to 50 W PEP. This is not a ban. At ≤ +17 dBm it is not a limit for us. This answers most of old check G9 (old plan L438).
- **[I]** A call sign inside a CCSDS frame is in an unspecified code, so it probably does not satisfy §97.119(b)(3). A CW ID keyed with the SX1276 in OOK mode, or an ASCII ID burst, would. FSK and OOK both use `LongRangeMode = 0`, so a CW ID does not need the Sleep-only `LongRangeMode` write. **[F]** The `ModulationType` row of `RegOpMode` (DS p.93) states no Sleep-only rule; **[I]** confirm on the bench that an FSK→OOK change in Standby is clean (this is the same question as R2 / S9).
- **Required change:**
  1. Add a table with one row for each catalog rate: legal path, allowed power, and whether L3 closes (with margin).
  2. Name the legal path for the Stage 5 range walk (draft L212) **(Nathan)**.
  3. If the path is Part 97, add a station-ID mechanism to scope (CW over OOK, or a specified-code ID burst, at least every 10 minutes and at session end). Close or update old check G9 with the §97.303(g) text.
  4. Change the §1.4 goal text so it does not imply that all rates close L3.

### C3 — One shaping/deviation test breaks a datasheet limit

- **[F]** Old plan F-S2 (L757), quoting SX1276 DS Table 7 p.15: "FDA + BRF/2 =< 250 kHz", with a maximum modulation index of 0.5 at the maximum bit rate.
- **[F]** Draft Stage 2 gate item 5 (L193) tests `h = 0.5 / 1.0` with no rate limit. At 256 kb/s, `h = 1.0` gives FDA = 128 kHz, and 128 + 128 = 256 kHz > 250 kHz.
- **Required change:** Limit the S12/S17 matrix to legal pairs. Make `tools/fsk_catalog/gen_fsk_catalog.py` reject any rate/FDA/RxBw pair that breaks Table 7, and add a host test that proves it rejects them.

### C4 — The physics risks are tested last, after the rewrite

- **[F]** R1 (zero runs), R2 (OOK→FSK switch) and R3 (lock on PN Idle with no preamble) are found only at Stage 2 S9 and S11 (draft L191–192, L221–223). By then, Stage 1 has frozen `CsRxSync`, and Stage 2 has replaced the driver and added the STARS HSM.
- **[F]** Old plan decision 10 (L409): with convolutional coding, the ASM is also encoded. So if R1 forces coding, the ASM search must run after Viterbi decoding. That changes the design of `CsRxSync` and the CPU budget.
- **[F]** `src/diag/station_dio_bench.cpp` (`j`/`n`) already drives DIO1/DIO2 on both boards (draft §2 item 4).
- **Required change:** Add a short spike stage (for example "Stage 0.5") before Stage 1 freezes `CsRxSync`. Use the existing `rfm95w` driver and extend `station_dio_bench.cpp` to run continuous TX/RX through PIO. Run S9, S11 and S12/S17 there. Mark the spike code as scratch (`standards/CODING_STANDARDS.md` "Scratch Tools and Dead-Code Discipline"). Make the Stage 1 design depend on the spike results.

### C5 — LoRa coexistence is not consistent

- **[F]** Stage 2c raises the payload cap to 2048 B frames and 2055 B PLTUs (draft L187). §1.4 keeps `sx1276_lora` as an A/B and long-range fallback (draft L34).
- **[F]** The LoRa payload limit is 255 B. DS LoRa register table p.113: `RegPayloadLength` (0x22) is bits 7-0, "A 0 value is not permitted". So `Maximum_Frame_Length` must depend on the modem, and the TX queue must not hold a 2048 B frame for a LoRa link.
- **[F]** Stage 3 replaces the `SET PL EXTENSIONS` catalog packing with `SET TX/RX PARAMETERS` `Mode = 001` (draft L198). That directive carries a data rate only. After this change, the plan has no over-the-air way to select LoRa or FSK.
- **[F]** DS register tables p.93 (FSK page) and p.108 (LoRa page), `RegOpMode` bit 7 `LongRangeMode`: "This bit can be modified only in Sleep mode. A write operation on other device modes is ignored." A LoRa↔FSK switch therefore goes through Sleep and drops the carrier. Sleep also clears the FIFO and needs a full re-configure on wake ([I]: check the Sleep row of DS Table 16 / §4.2.8 before you write this as fact).
- **[F]** Old plan §9.5 (L482): a rebooted station comes up on the hailing settings and cannot decode a vehicle on other working settings. With 8 FSK rates and 2 modems, this risk grows.
- **Required change:**
  1. Decide how the modem is selected over the air **(Nathan)**: keep a PL EXTENSIONS field for the modem, or make LoRa a build/boot choice only.
  2. Make `Maximum_Frame_Length` a per-modem MIB value.
  3. Add a rule that the vehicle goes back to the hailing settings after carrier loss (tie to `S80` and `CARRIER_LOSS_TIMER`), and add a test for it.

### C6 — The time-tag method can miss the < 1 ms gate at low rates

- **[F]** The draft takes the egress time tag from the DMA transfer count plus `bit_offset * T_bit` and claims "< 1 bit period" (draft L133). The Stage 4 gate is "< 1 ms" (draft L206).
- **[I]** The DMA count shows when a word moved into the PIO TX FIFO, not when its bits went on air. A joined FIFO holds up to 8 words (256 bits) plus the OSR. At 2 kb/s that is up to about 128 ms. The chip also adds latency: the Gaussian filter on TX, and the demodulator plus bit synchronizer on RX.
- **Required change:** Take the tag in PIO. Count DCLK edges in an SM, or raise a PIO IRQ at ASM bit 23. Measure a fixed latency offset for each rate and BT with the analyzer, and apply it. Put the measurement in Stage 2 or Stage 4a.

### C7 — The receiver can lock on noise and lose real frames

- **[I]** With no signal, the bit synchronizer still outputs DCLK and near-random DATA.
- **[I] Calc:** With a 1-bit error tolerance, 25 of the 2^24 24-bit patterns pass as an ASM (1 exact + 24 one-bit-error). At 256 kb/s, that is about one false ASM every 2.6 s on noise. With 0 errors, it is about one every 65 s.
- **[I]** After a false ASM, a false 11-bit length can make `CsRxSync` read up to 2048 B (about 64 ms at 256 kb/s) and miss a real ASM in that window.
- **[I]** A bit-sync slip makes a bit insertion or deletion, not a bit flip. The Stage 1 gate (draft L181) tests bit offsets and burst errors only.
- **[F]** The draft has no DMA ring overrun detection and no CPU budget for the drain or for Viterbi decoding (draft §3.4 lists PIO, DMA and SRAM only).
- **Required change:**
  1. When the CRC fails, rewind and hunt again from ASM + 1 bit. Or gate the ASM hunt on PN Idle lock or `PreambleDetect`.
  2. Add host tests for bit insertion and deletion, and for random noise between frames.
  3. Add a DMA ring overrun counter.
  4. Add a CPU and latency budget to §3.4: which core drains the 64 ms ring, the worst-case drain latency, and the Viterbi cost if C4/R1 pulls coding in. Check against `docs/MULTICORE_RULES.md`.
  5. Replay real analyzer captures from Stage 2 through `CsRxSync` on the host as golden vectors.

### C8 — The draft replaces both old plans but drops their open items

- **[F]** The draft says it replaces `FSK_PIVOT_PLAN_2026-10-08.md` and `FSK_PIVOT_PLAN_ADDENDUM_2026-11-25.md` (draft L6). It has no map from old IDs to new status. Items that are open in the old plan and missing or changed in the draft:
  - **N5** (old plan L423): §3.4 must be stated as a deviation as a whole, "do not narrow it to §3.4.1". The draft PICS table narrows it: "`7` (`§3.4.1` in `X84`)" (draft L155).
  - **B8 / T5** (spectrum analyzer, blocked), **G9** (Part 97 launch sites), **H6 / B6 / B7** (antenna band, match and pattern), **N4** (certification), **0.3** (antenna match).
  - **C17**: `211.2-B-4` is listed as "forthcoming". Also, `211.2-P-3.2` [draft] is on the shelf (`query_ccsds.py --search` returns it). The draft does not say which issue it designs to, or why.
  - Addendum **A1–A7**: the draft cites only A4.
  - **Decision 9** (old plan L408): "Closed: REV2 D11 (Nathan 2026-10-11/12). gusmanb on the KB2040." The draft makes Teensy 4 the primary analyzer (draft L70–77) with no decision row.
- **[I]** No Teensy 4 capture firmware exists in the repo. Someone must write it, and it needs its own positive control (capture a known pattern before it is trusted to verify the radio).
- **Required change:**
  1. Add a supersession table: each old ID, then `carried (new ref)`, `closed (evidence)` or `dropped (reason)`.
  2. Restore N5 wording for PICS row 7.
  3. Write the analyzer change as a new decision for Nathan **(Nathan)**, with the reason. Add the Teensy capture firmware and its positive control to Stage 0 or Stage 2 scope.

### C9 — Stage 1 holds work that FSK does not need

- **[F]** The Stage 1 exit gate covers the C&S engine (1a) plus about 30 `211.0-B-6` `DLL-*` rows (1b, 1c: SCID/PCID buffers, MIB, notices, §5 timing core) (draft L176–181, §5 table).
- **[I]** Only 1a, and part of 1c (`Maximum_Frame_Length`), are on the FSK critical path. The other rows can block FSK for no reason.
- **Required change:** Split 1b and most of 1c into a parallel "PICS core" track with its own gate. Keep 1a, and the parts that Stage 2/3 need, on the critical path.

### C10 — R1 mitigation: name the book option first (smaller)

- **[F]** `211.2-B-3` PICS 3 / 4 / 5 (uncoded / convolutional / LDPC) are all `O.1`, so uncoded conforms (`query_ccsds.py --book 211.2-B-3 --pics coding`).
- **[F]** `211.2-B-3` defines a randomizer only for LDPC codewords (§3.4.5, p.3-9). It has no randomizer for uncoded or convolutional data. A scrambler on an uncoded stream is therefore a project deviation.
- **Required change:** In R1 (draft L221) and Stage 4b (draft L205), list the book options first: convolutional (§3.4.3) and LDPC with its randomizer (§3.4.4–3.4.5). Keep the scrambler only as a stated deviation if both are too costly, with the cost numbers from C7 item 4.

---

## Suggested §9 Disposition Table rows

| ID | Reviewer | Severity | Summary | Decision / Action | Status |
|---|---|---|---|---|---|
| C1 | Claude Opus R1 | Major (safety) | No hard TX limit in continuous mode; looping Idle DMA can make a stuck transmitter | Add TX-bounding design and tests to Stage 2 | Open |
| C2 | Claude Opus R1 | Major | No legal path or link budget for fast rates; 256 kb/s does not close L3 under §15.249 | Add per-rate legal/range table; Nathan names Stage 5 path | Open |
| C3 | Claude Opus R1 | Major | `h = 1.0` at 256 kb/s breaks DS Table 7 | Limit test matrix; generator rejects illegal pairs | Open |
| C4 | Claude Opus R1 | Major | R1–R3 tested only after the rewrite | Add spike stage before Stage 1 freezes `CsRxSync` | Open |
| C5 | Claude Opus R1 | Major | 2048 B frames vs LoRa 255 B; no OTA modem select; reboot recovery | Per-modem MIB; Nathan decides modem select; fallback-to-hailing rule | Open |
| C6 | Claude Opus R1 | Major | DMA-count time tag ignores FIFO and chip latency | PIO DCLK-count tag + measured offset | Open |
| C7 | Claude Opus R1 | Major | False ASM on noise, slips, overruns, no CPU budget | Rewind/gate hunt; slip tests; overrun counter; CPU budget | Open |
| C8 | Claude Opus R1 | Major (process) | Old open items dropped; N5 narrowed; Decision 9 reversed silently | Supersession table; restore N5; analyzer decision to Nathan | Open |
| C9 | Claude Opus R1 | Medium | Stage 1 blocks FSK on non-critical DLL rows | Split into parallel PICS track | Open |
| C10 | Claude Opus R1 | Minor | R1 names a scrambler before book coding options | List §3.4.3 / §3.4.4–3.4.5 first | Open |
