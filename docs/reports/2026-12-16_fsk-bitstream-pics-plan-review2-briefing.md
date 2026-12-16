# Briefing for Gemini: Review 2 of the FSK Bitstream & PICS Plan Draft

- **Date:** 2026-12-16 (America/Chicago)
- **Reviewer:** Grok 4.7 (Cursor harness), for Nathan
- **Target:** `docs/reports/2026-12-16_fsk-bitstream-pics-plan-draft.md` (baseline `main` at `592852ff`, after Review 1 was folded in)
- **Scope of review:** Major gaps only. No style or wording nits. Review 1 (`C1`..`C10`) stays as written.
- **Labels:** **[F]** = read from repo code, a repo doc, or the CCSDS shelf (`query_ccsds.py`). **[I]** = inference or calculation. Verify each [I] before you write it into the plan as fact.
- **IDs:** `K1`..`K4` are Review 2. They are not old-plan `G*` items. They are not `C1`..`C10`.

## What to do with this briefing

1. Copy the "Findings" section below into the draft as `### Review 2: Grok 4.7 (Cursor harness), 2026-12-16` under `## 8. Cross-Agent Reviews`, after Review 1. Keep it as written. It is the review record.
2. Add one row for each finding (`K1`..`K4`) to `## 9. Review Disposition Table`, after the `C10` row. Suggested rows are at the end of this file.
3. Change Sections 1–7 of the draft to close each finding. Each finding has a "Required change" line. If you do not agree with a finding, do not change the body for it. Write the reason in the disposition row as `Rejected: <reason>`.
4. Do not edit Review 1 or the `C1`..`C10` disposition rows. `K1`, `K2`, and `K3` say those closures are incomplete. The new rows record that.
5. Do not decide items marked **(Nathan)**. Write them as open decisions for Nathan.
6. Verify every [I] item against the source named in it. Change the label to [F] only after you read the source. Book text comes from `python starcom/standards/ccsds/navigator/query_ccsds.py`. The SX1276 PDF text can be extracted with `pypdf` (132 pages); the page numbers in this briefing are the printed DS Rev. 4 page numbers.
7. Do not edit the two old plans in `docs/plans/active/`. Do not commit. Nathan reviews the result.

---

## Findings

### K1 — The stuck-TX kill still needs a live CPU (highest priority)

- **[F]** Draft §3.5 (L125): in FSK Continuous Mode the SX1276 stays on air until firmware writes `RegOpMode` or drives `NRESET` (`kRadioRstPin`). LoRa TX ends itself on `TxDone`. Continuous mode does not.
- **[F]** Layer 1 (L127) is a `hardware/timer.h` alarm ISR. The ISR runs only while the core takes interrupts. The bound is `kMaxTxTurnUs = min(2 * planned_turn_us, kHardCeilingUs)`. The draft never gives `kHardCeilingUs` a value. The only numeric bound is twice a duration that software computed.
- **[F]** Layer 2 (L128) stops the TX DMA and stops `PIO1 SM0` from clocking `DATA`. It does not write `RegOpMode` and it does not drive `NRESET`. By the draft's own L125, the PA stays on. The pin holds the last level.
- **[F]** Layer 3 (L129) pulses `kRadioRstPin` from `main()` after a reboot, and from the fault handler before `watchdog_reboot()`. A hung core does not reach either call.
- **[F]** `docs/PROBLEM_REPORTS.md` R-21 (closed-items table): "No automatic chip-reset on PIO watchdog timeout." Verification text: degrade-in-place (`kFault`), "SDK WDT stays off." `src/safety/pio_watchdog.cpp` L38–39 initializes the PIO2 program with no GPIO pins and uses IRQ flag 0. `pio_watchdog_fault_detected()` only reads that flag.
- **[F]** The only `watchdog_reboot(` under `src/` is `src/cli/cli_actions.cpp` (I2C reboot). `src/main.cpp` has no `watchdog_enable`. There is no hardware watchdog armed to reset a hung core.
- **[F]** The draft's own L125 already says `pio_watchdog` does not reset the radio. OD-1 retires the PIO1 last-gasp beacon. Nothing in §3.5 puts a reset edge on a PIO state machine.
- **[F]** Stage 0.5 (L231–238) is the first continuous-mode TX (`station_dio_bench.cpp`, `2 dBm`, `S51` + idle + PLTUs). The four layers are specified for Stage 2a/2b (L126). The spike has the hazard. The spike does not have the kill.
- **Required change:**
  1. The RF kill must act while the core takes no interrupts. Drive `kRadioRstPin` from a PIO state machine that keeps running when the ARM is hung (PIO2 is the safety PIO). Stopping DMA is a data stop. The carrier stops only on `NRESET` or a `RegOpMode` write.
  2. Give `kHardCeilingUs` a number and name the source (datasheet thermal limit, or a project limit). A ceiling that is only `2 × planned_turn_us` is not a hard ceiling.
  3. Put that kill on the Stage 0.5 spike before the first continuous-mode transmission. The Stage 2 gate alone is too late.
  4. Do not re-enable the SDK watchdog to satisfy this finding. R-21 left it off. Re-enabling it is **(Nathan)**.

### K2 — The C4 closure contradicts 211.2-B-3, and the vehicle CPU number is too small

- **[F]** `211.2-B-3` §3.4.3.2 (p.3-7) shall: when the convolutional code is applied, all data to be transmitted (PLTUs and Idle data) shall be convolutionally encoded. NOTE 2 (p.3-8): "All transmitted bits are convolutionally encoded; therefore the ASM and CRC in the PLTU are also encoded." (`query_ccsds.py --book 211.2-B-3 --clause 3.4.3.2`)
- **[F]** Draft §4.1 (L182) and the `C4` disposition row (L463) say the opposite use of that clause. They say the `0xFAF320` PLTU and the `0x352EF853` idle sit above channel coding, so one `CsRxSync` needs no redesign. NOTE 2 puts the ASM inside the code.
- **[F]** `CsTxStream` is where Stage 1A adds the `K=7` encoder if `S11` sets `R1` (L242, L182). The PIO then shifts those bits onto `DIO2`. The egress time tag (L174) fires when bit 23 of `0xFAF320` shifts onto `DIO2`. After the encoder, that pattern is not on `DIO2`. `§3.5.6 b` still wants the trailing edge of the last ASM bit at the transceiver capture point.
- **[F]** A decoded convolutional stream can still carry `0xFAF320`. `CsRxSync` on decoded bits can stand. The air-side pattern match, the `DIO2` bit-23 tag, and a Teensy wire oracle that hunts raw `0xFAF320` do not survive the encoder.
- **[F]** LDPC sync is a different marker. `211.2-B-3` §3.4.4.5 (p.3-8): LDPC codewords shall be synchronized by a CSM between them. §3.6.2 (p.3-11): when LDPC is used, codeword synchronization shall be achieved using the CSM. §3.4.4.1 builds the `k=1024` message from PLTUs and idle, then encodes it. The ASM is inside the message. The air interface is CSM + codeword. One `CsRxSync` does not acquire that stream.
- **[I] Calc, from the draft's own counts (L121):** `128` stages/ms × `32` butterflies = `4096` butterflies/ms. `70–100 µs/ms` at `150 MHz` is `10,500–15,000` cycles/ms, about `2.6–3.7` cycles per butterfly. A C ACS butterfly costs tens of cycles. At `20` cycles/butterfly the decode is `4096 × 20 / 150000 ≈ 55%` of Core 0, before the `~4.6 ms` ESKF body on the vehicle (L117). The printed `7–10%` does not follow from the printed butterfly count. Station has no ESKF. Vehicle uplink decode is the case that does not fit the printed budget.
- **[I] Calc:** `r = 1/2` doubles the channel-symbol rate. A `256 kb/s` information rate is `512 ksym/s`. The plan's own Table 7 rule (C3, Stage 3) is `FDA + BRF/2 ≤ 250 kHz`, with `h = 0.5` at the top rate (`FDA = h × BRF / 2`). At `512 ksym/s` and `h = 0.5`, `FDA = 128 kHz` and `FDA + BRF/2 = 384 kHz`. That pair fails the generator rule the plan already requires. The §1.4 L3 table is an uncoded table. `R1` (L289) quotes the same `7–10%` and says `G2` inversion "mathematically eliminates `R1` with zero deviations."
- **[I]** `G2` inversion turns an all-zero input into `0101…` on the coded symbols. That covers the all-zero `NavTm` run named in `R1`. It does not by itself prove that every coded sequence stays under the datasheet's `16` identical bits (`DS §4.2.3.3`).
- **Required change:**
  1. Rewrite the C4 claim in §4.1 and in `R1`. Cite NOTE 2. Keep `CsRxSync` on decoded bits. Delete the claim that the air interface and the time tag are invariant.
  2. Place the ASM-edge timestamp where the edge still exists after encoding, or define the coded-symbol edge that §3.5.6 b is capturing. A Teensy oracle that hunts raw `0xFAF320` applies to the uncoded stream only. Say so on the Stage 0.5 and Stage 1A gates.
  3. For LDPC, add CSM sync (§3.4.4.5, §3.6.2) in front of the decoder. Do not claim one `CsRxSync` covers all three coding options.
  4. Replace the `7–10%` vehicle figure. Use a cycle count that matches the butterfly count. State whether coded uplink fits beside the `4.6 ms` ESKF body.
  5. If `S11` enables `r = 1/2`, rebuild the catalog, the Table 7 checks, and the §1.4 L3 table at the channel-symbol rate. Drop "mathematically eliminates `R1`" unless a run-length proof is attached.

### K3 — N10 puts a hail revert on E85

- **[F]** `211.0-B-6` Table 6-10 E85, copied in `tools/stars_prox/spec/book_tables.md` L71 (book p.6-29): from S60 to S2. Actions: set `TRANSMIT = off`; utilize (do not reset) existing FARM-P and FOP-P values. No channel change. No `Y := 0`. No Comm Value Buffer clear.
- **[F]** `211.0-B-6` §6.3.1.3.1 (p.6-15): the `CARRIER_LOSS_TIMER` is the duration the session shall be maintained while the carrier is gone. NOTE: the timer exists to ride out a short carrier loss from multipath or an obstacle. When it counts down to 1, the vehicle controller is notified and decides whether to terminate or to reconnect (§1.5.1.2). (`query_ccsds.py --book 211.0-B-6 --clause 6.3.1.3.1`)
- **[F]** Draft §4.3 (L199–201) makes project ruling `N10`: on responder E85, do `[Y := 0, clear CVB, revert TX/RX to hail_cv]`, so eight FSK rates reacquire if the station reboots mid-session. The same paragraph says Table 6-10 E85 omits the `[HC1]` revert that E83 has. OD-3 (L198) also names `N10` as the hail-revert recovery.
- **[F]** Hail revert for a dead partner is already PA4. `src/active_objects/ao_telemetry.cpp` L308–315: `token_pass_limit` calls `starcom_back_to_hail(true)`. L316–319: `carrier_loss_timer` logs and notifies link loss. It does not change the channel.
- **[F]** `tools/stars_prox/spec/project_rulings_2026-12-09_step3_reconnect.md` (J5): HC1 no longer applies to `PA1_S2`. The responder hail-revert on that row was removed. The reason text says the responder recovers via E85 or PA4. E85 does not change the channel. PA4 does.
- **[I]** A fade that expires the carrier-loss timer is the event §6.3.1.3.1 holds the session for. `N10` moves the vehicle to the hail rate on that event. The station can still be on the working rate. The two ends then have no common channel. The station-reboot case the draft names is the PA4 case, which already returns the vehicle to hail.
- **Required change:**
  1. Remove `Y := 0`, the CVB clear, and the hail revert from E85 in §4.3, in OD-3's `N10` clause, and in the Stage 3 scope (L267). Leave PA4 as the dead-partner return to hail.
  2. A fade must leave both ends on the working channel until the controller acts, as §6.3.1.3.1 says.
  3. Keeping any extra E85 action is a new project ruling against Table 6-10. That choice is **(Nathan)**. Do not close `K3` by restating `N10`.

### K4 — The Part 97 ID breaks the stream it has to share

- **[F]** Draft §1.4 (L55): if Part 97 is selected, firmware emits the callsign at session end and at `<= 10 min` intervals, either as 7-unit ASCII or as `<= 20 WPM` CW keyed in OOK. Disabled for Part 15. OD-2 (L54, L300) gates `+17 dBm` fast FSK L3 on that amateur license and names the same `<= 10 min` ID.
- **[F]** The Stage 3 exit gate is a `300 s` two-board soak (L268). `300 s` is under `10 min`. That gate does not see a 10-minute ID.
- **[I]** An OOK CW burst, or an ASCII burst that leaves the FSK bitstream, in the middle of an open turn drops `DCLK` bit sync at the other end. The COP-P session drops with it. A flight longer than `10` minutes gets that burst inside the continuous stream §1.1 is building. Session-end ID does not have this problem. A mid-session ID does.
- **Required change:**
  1. Place the Part 97 ID in a gap the MAC already opens (session end, or between turns), or specify a planned session restart and test it. Do not key OOK inside an open `S51 → S50 → S58` turn.
  2. Add a gate for a session longer than `10 min` on the Part 97 path, or state that Part 97 operation is limited to sessions shorter than `10 min`.
  3. This finding applies to the Part 97 path only. Unlicensed Stage 5 (`§15.249` and `LoRa BW500`) does not need the ID. Keeping a mid-turn OOK ID that drops the link on purpose is **(Nathan)**.

---

## Suggested §9 Disposition Table rows

| ID | Reviewer | Severity | Summary | Decision / Action | Status |
|---|---|---|---|---|---|
| K1 | Grok 4.7 R2 | Major (safety) | Stuck-TX kill is an ARM ISR; DMA stop leaves the PA on; SDK WDT is off; Stage 0.5 transmits before the kill exists | PIO reset that runs while the core is hung; number `kHardCeilingUs`; kill before the first continuous TX. SDK WDT stays off unless Nathan reverses R-21 | Open |
| K2 | Grok 4.7 R2 | Major | C4 closure contradicts 211.2-B-3 §3.4.3.2 NOTE 2; LDPC sync is the CSM; vehicle Viterbi budget does not match its butterfly count; coded 256 kb/s fails Table 7 | ASM is encoded on the air; CSM in front of LDPC; recompute the CPU figure; rebuild the rate table at the symbol rate | Open |
| K3 | Grok 4.7 R2 | Major | N10 adds hail revert, Y:=0, and a CVB clear to E85; the book row and §6.3.1.3.1 do not; PA4 already covers station reboot | Remove the extra E85 actions. Keeping them is Nathan's decision | Open |
| K4 | Grok 4.7 R2 | Major | Part 97 callsign ID every 10 min via OOK sits inside the continuous stream; the 300 s soak does not see it | ID in a MAC gap, or a planned restart with a >10 min test. Mid-turn OOK that drops the link is Nathan's decision | Open |
