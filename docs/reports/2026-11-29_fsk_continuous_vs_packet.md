# FSK continuous vs packet mode, and what item 3.1 carries over

- **Date:** 2026-11-29, America/Chicago.
- **Author:** Hamilton
- **Scope:** Record the continuous-versus-packet discussion from the 2026-11-29 Rocket Chip room so it is not left only in chat or bot memory. Nathan asked that useful tangents be filed in the repo. This note does not change firmware, CONFORMANCE, or any frozen plan. Buzz's DIO and counter corrections, and new or correcting points from Goddard's side-findings note, are folded in here. Goddard's note is a source only (`C:\Users\pow-w\Documents\p31_notes\2026-11-29_goddard_fsk-pivot-side-findings.md`); it is not added to this repo.
- **Status:** Record of a room discussion and of already-committed or already-staged sources. Form B / B′ choice stays with the FSK pivot. It is not decided here.

Every finding is labelled. **[Fact]** was read from a cited file or from Duke's or Buzz's 2026-11-29 points as filed below. **[Inference]** is a judgment. **Open** means a source was not found in a file, or a check is still outstanding.

## Why this does not waste the current LoRa work

- **[Fact]** Today's link is LoRa. LoRa on the SX1276 is packet-only. The continuous-versus-packet choice is an FSK-pivot question, not a LoRa one. Source for the forms: frozen `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` §3, table rows **B** (hopping FSK, packet mode) and **B′** (hopping FSK, continuous bit stream on DCLK / DATA), lines 113–115 and 124–125.
- **[Fact]** Item 3.1's modem sample is already modem-neutral. The staged header `include/rocketchip/radio_top_edge.h` (tree `b4fe59b5`, recorded in `C:\Users\pow-w\Documents\p31_notes\STATE_2026-11-29.md`, update ~7:30 PM CST 2026-11-29) names the seam `ModemSample` with flags `carrier_seen`, `lock_seen`, `header_seen`, `packet_ok` and counts `header_count`, `packet_count`. The LoRa and FSK mapping table is a comment. The 3.3 scope note, still uncommitted, says to keep that mapping in one driver function, `rfm95w_read_modem_sample`, with the tracker above it (`docs/plans/ITEM3_P33_SCOPE_2026-11-29.md`, "FSK seam" row).
- **[Fact]** (Buzz, 2026-11-29.) The LoRa counters at 0x14–0x17 do not exist in FSK mode. Those addresses are other registers, and there is no hardware packet counter. The FSK driver must count PayloadReady / CRC interrupts itself to feed the same `ModemSample` layer. Goddard (side-findings, §2) records that in Continuous mode the FIFO and packet handler are inactive (Rev 7 §2.1.12.1), so PayloadReady / CRC counting is a packet-mode path. Continuous-mode counting is not specified here.
- **[Fact]** (Goddard, side-findings §5.) In LoRa mode, `RegRxPacketCntValueMsb` (0x16) is marked `rc` in Rev 7, p. 109. The LoRa register-map convention on p. 107 defines `c` as "set to clear," not clear-on-read. The matching LSB (0x17) and both header-count bytes (0x14–0x15) are marked `r` only. The same paragraph says the counters "are reseted in Sleep mode" and count "since last transition into Rx mode." Goddard flags a likely datasheet inconsistency; whether entering Rx clears the counters is still a bench check, not settled here.
- **[Inference]** The `ModemSample` seam itself is mode-agnostic and carries over. What changes at the FSK pivot is the driver mapping: flag sources, any extra DIO wire or `RegIrqFlags1` poll (see below), and software counts in place of 0x14–0x17. The phy clock and contact log do not have to be redesigned for that choice.

## One framing layer (Duke, 2026-11-29)

Filed the same day in staged `starcom/docs/DESIGN.md` lines 440–460: the 2026-11-29 CCSDS-profile note is lines 440–450; Duke's subsection (framing, GMSK, and a full-PHY ground end) is lines 452–460.

1. **One framing layer.** A modulation never adds framing. Prox-1 framing is always the 211.2-B-3 PLTU: the `FAF320` sync marker (§3.2.3.2), then the frame, then a CRC-32 (§3.2.5.1), with Idle data `352EF853` between PLTUs (§3.3). Continuous FSK sends this as written. In packet mode, turn off the chip's CRC, length byte and address filter, and set its sync word to `FAF320`.
2. **GMSK is our own waveform at UHF.** The only CCSDS GMSK is in the 211.1-P-4.2 draft. It is specified for S-band and needs the precoder in Figure 5-2, and at UHF the draft keeps PCM/PM/Bi-Phase-L for the hail (§4.1.2.2). The Green Book 413.0-G-3 covers precoded GMSK as background reading. GMSK itself has no framing of its own; the PLTU stays the only framing layer.
3. Those two points are why a later FSK or GMSK move does not invent a second framer.

The earlier bullets in that same DESIGN note (lines 448–450; also Duke, 2026-11-29) already said: Prox-1 assumes a continuous symbol stream, with the Idle pattern `352EF853` between PLTUs (211.2-B-3 §3.2, §3.3.2.2); the SX1276 FSK modem in continuous mode can send that stream; FSK packet mode and LoRa only approximate it, each PLTU going out as its own packet.

**[Fact]** 211.2-B-3 (October 2019) is the current issue (Duke, checked ccsds.org 2026-11-29). 211.2-B-4 is only planned: Pink Book 211.2-P-3.2 carries a forthcoming-history row, and 211.0-P-6.2 cites B-4 as forthcoming. Its main change is new LDPC options; the PLTU, FAF320, CRC-32 and Idle clauses cited above are unchanged. Filed at `starcom/docs/DESIGN.md` line 460.

Duke leans toward continuous mode for the FSK pivot, because it carries the Prox-1 PLTU stream with Idle between frames as written. Packet mode is the fallback, with the chip settings in point 1 above.

**[Fact]** (Goddard, side-findings §3, Rev 7 §2.1.13 and register map, pp. 71 and 99; also plan row T1-B.) The packet-mode fallback, so the PLTU stays the only framing on the air, uses: `CrcOn` = 0 in `RegPacketConfig1` (0x30) bit 4; `AddressFiltering` = `00` (None) in `RegPacketConfig1` bits 2–1; no chip length byte, `PacketFormat` = 0 (fixed length), with unlimited-length handling `PacketFormat` = 0 and `PayloadLength` = 0 in `RegPacketConfig2` / `RegPayloadLength` (0x31–0x32); chip sync word set to the 24-bit ASM `FAF320` by `SyncOn` = 1 in `RegSyncConfig` (0x27) bit 4, `SyncSize` = 2 (the field is SyncSize + 1 bytes), and `RegSyncValue1–3` = `FA F3 20`.

## How those forms sit in the frozen plan

- **[Fact]** Form **B** is "Hopping FSK, packet mode, 38.4 / 4.8 kb/s." The proposed order (not decided) does form B as "the FSK packet bearer with a hop scheduler in the adapter." Source: `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` lines 113 and 124.
- **[Fact]** Form **B′** is "Hopping FSK, continuous bit stream (DCLK / DATA)." The plan calls it "closer to a bit-exact 211.2 stream" and "the lab path." It needs the DIO1 (DCLK) and DIO2 (DATA) jumpers. Source: the same file, lines 102, 115, and 125. The Rev. 4 cite on line 125 for DCLK when shaping is enabled is frozen text; Goddard (side-findings §2, Rev 7 §2.1.2.3 and §2.1.12.2 note, p. 70) restates that DCLK on DIO1 is required when the Gaussian filter is on in Continuous mode. Packet mode can use shaping without DCLK (plan D4, line 692).
- **[Fact]** FSK rates in that table are under review (N3). Source: line 119 of the same file.

## SX1276 DIO mapping (continuous vs packet)

Buzz's correction (SX1276 Rev 7, Table 29, p. 69), confirmed by Goddard's Rev 7 tables in the side-findings note §2 (the earlier filing of this report had used a Rev. 4 text extract):

- **[Fact]** Six DIO pins are controlled through `RegDioMapping1` (0x40, DIO0–DIO3) and `RegDioMapping2` (0x41, DIO4–DIO5 and ClkOut). Table 29 is continuous mode; Table 30 is packet mode. `MapPreambleDetect` is `RegDioMapping2` (0x41) bit 0: 0 maps the "Rssi / PreambleDetect" slots to RSSI, 1 maps them to PreambleDetect. Source: Goddard, side-findings §2, Rev 7 p. 69 and register map p. 100.
- **[Fact]** (Buzz, confirmed by Goddard Table 29.) In continuous mode, DIO0's mapping selects **one** signal. Mapping `00` is SyncAddress (sync-found); mapping `01` is Rssi / PreambleDetect (preamble-found, when `MapPreambleDetect` is 1). It does not carry both at once. Preamble-found can instead go on DIO3 (mapping `01`) or DIO5 (mapping `10`). Neither DIO3 nor DIO5 is wired. Getting both signals as DIO edges in continuous mode therefore needs one more wire, or the driver polls `RegIrqFlags1` for preamble. There is no "no new wire needed" path to both DIO edges on the already-wired DIO0 pin.
- **[Fact]** (Goddard, Table 29.) In continuous mode, DIO1 mapping `00` is Dclk in Standby / FSRx/Tx / Rx / Tx, and DIO2 mappings `00`–`11` are all Data. That matches the D5 wiring (DIO1 = DCLK, DIO2 = DATA). DIO1 mapping `01` can also take Rssi / PreambleDetect, but DIO1 is already assigned as DCLK, and DCLK is required when shaping is on.
- **[Fact]** Packet mode stays as previously recorded. Table 30: sync-found (SyncAddress) is on DIO2, Rx mapping `11`. That DIO2 pin is already wired (as DATA in continuous mode; the two maps are selected by `DataMode` in `RegPacketConfig2` 0x31 bit 6 — Goddard, side-findings §2). Preamble-found needs DIO4 (Table 30, Rx mapping `11`, with `MapPreambleDetect` set). The research map already used the DIO2 SyncAddress edge: "RX: DIO2 = SyncAddress (DS Table 30 p.69)" in `starcom/docs/research/rc-utility-2026-10-07/rc-product-utility-map.md`.
- **[Fact]** Item 3 plans already say the FSK equivalent of CARRIER_ACQUIRED is RegIrqFlags1 bit 1 PreambleDetect, "routable to DIO4 via MapPreambleDetect in RegDioMapping2." Source: frozen `docs/plans/ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md` lines 118, 143, and 327. That DIO4 route is the packet-mode pin. 3.1 itself polls LoRa flags over SPI and does not require a new DIO route for LoRa. For FSK continuous mode, the same SPI poll of `RegIrqFlags1` is the way to get preamble-found without adding a wire.

## As-built DIO1 / DIO2, and the vehicle DIO4 clash

The staged carrier-board subsection is `docs/hardware/HARDWARE.md` lines 345–360 ("RFM95W module and carrier boards: check datasheet figures against them (2026-11-29)").

- **[Fact]** Vehicle (Feather RP2350 + #3231 wing): DIO1 (DCLK) is A0 = GPIO26; DIO2 (DATA) is A1 = GPIO27. Station (Fruit Jam + SPI1 adapter): DIO1 is A1 = GPIO41; DIO2 is A2 = GPIO42. Source: frozen `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` §7.1 table, lines 288–291, and the D5 hardware row, line 690. Those rows are schematic-checked, not measured on a board (line 286). Goddard (side-findings, "Current wiring") repeats the same D5 assignment.
- **[Fact]** The same §7.1 table lists a vehicle spare "D24 = GPIO24 (→ DIO4)" (line 290; DIO4 assignment noted 2026-10-20, still schematic-checked only, line 293).
- **[Fact]** On the expansion connector, left-header pin 9 is D24 (GPIO24). Source: `docs/icd/EXPANSION_CONNECTOR_ICD.md` §3.1, line 88.
- **[Fact]** In the Gemini-specific allocation, `SW_DATA_TX` is D24, "SpaceWire Data (to partner)." Source: the same ICD, §3.2.3, line 145. So the vehicle DIO4 candidate D24 is the same pad as expansion ICD pin 9 / `SW_DATA_TX`.
- **[Fact]** DIO0 is the IRQ line on both boards and is already wired. Source: staged `docs/hardware/HARDWARE.md` line 353, in the carrier-board subsection (lines 345–360); vehicle IRQ GPIO6 and station IRQ GPIO5 in `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` D9, line 700, and the board headers named there. Line 357 of that subsection still flags that a DIO pad is not itself a connection to an MCU pin.
- **[Fact]** DIO3 and DIO5 are not wired. Continuous-mode preamble-found on those pins would be a new wire. Packet-mode preamble-found on DIO4 would also be a new wire, and on the vehicle it clashes with `SW_DATA_TX` / ICD pin 9 if D24 is used.

## #3072 level shift (Goddard, 2026-11-29)

- **[Fact]** The Adafruit #3072 breakout's published schematic has a 74HC4050D (U2) and an AP2112K-3.3 LDO (U3). SPI MOSI, SCK, CS and RST go through the 74HC4050 (Vin-side inputs, 3.3 V outputs). MISO and DIO0–DIO5 go straight to the header. Silkscreen: "Vin: 3.3-5.5V / SPI logic: 3-5V safe" and "GPIO:3V logic." The learn guide says the SPI block has level shifting and "Radio GPIO ... All are 3.3V logic with no level shifting." Source: `docs/reports/2026-11-29_goddard_rfm95-module-board-claims.md`, sources table and §3 (line 119 of that file); restated in the side-findings note, "Carrier-board breakout of DIO pins," which also names #3072 silkscreen G0–G5 as DIO0–DIO5.
- **[Fact]** #3231 has no regulator and no level shifter. DIO0 is the IRQ net; DIO1–DIO5 go to a 1×5 "RFM GPIO" footprint, not a Feather header pin. Source: the same two Goddard notes, and `docs/hardware/HARDWARE.md` line 353.

## Open

- Whether packet-mode DIO4, or a continuous-mode DIO3 / DIO5 preamble wire, is actually connected on a given board is a hardware choice, not a 3.1 software requirement. The vehicle D24 / `SW_DATA_TX` clash is recorded; no wiring change is made here. `HARDWARE.md` line 357 already says a pad is not a connection.
- The frozen plan still leaves H1 and H2 open until the DIO1 / DIO2 solder is checked (Goddard, side-findings, Open item 6). The 2026-11-29 room said those wires are on; that is not yet a closed H1/H2 bench record.
- Form B versus B′ remains an open plan decision. This filing does not decide it.
