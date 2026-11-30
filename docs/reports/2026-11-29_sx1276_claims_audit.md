# SX1276 / RFM95W datasheet claims audit

Date: 2026-11-29 (America/Chicago)
Tree: `C:\Users\pow-w\Documents\Rocket-Chip-item3-p31`, branch `grok/item3-p31`, HEAD `28f2651f`, plus the already-staged working tree (HARDWARE.md, DESIGN.md, 3.3 scope, and 3.1 firmware). Staged work was read and was not staged, unstaged, edited, committed, or checked out.
Scope: `git grep` (no `rg`) under `docs/`, `starcom/docs/`, `standards/`, `include/`, `src/`, `starcom/src`, `starcom/include`, and `scripts/`. `docs/plans/` claims are listed and marked frozen; they are not treated as files to edit.
Source of record for chip figures: the PDF in the tree, `docs/hardware/datasheets/SX1276-datasheet.pdf`, Semtech SX1276/77/78/79 Rev. 4, March 2015 (132 pages). The HopeRF RFM95W module datasheet is cited in the tree but is not stored under `docs/hardware/datasheets/`.
Hardware under test: HopeRF RFM95W on Adafruit Radio FeatherWing #3231 (vehicle) and Adafruit RFM95W breakout #3072 (station, SPI1 adapter). Standing board facts (Buzz / Goddard, ROOM 2026-11-29): PA_BOOST only (RFO not routed), +20 dBm max, 2 dBm floor; plain 32 MHz crystal, no TCXO; RFM95W brings DIO0-DIO5 straight out; #3231 has DIO1-DIO5 pads plus DIO0 as IRQ; #3072 has G0 plus GPIO pads; 3.3 V, no level shifting; fixed module RF matching. Bench results on these boards beat datasheet values.

Class key:
- (A) chip-internal; the module and boards cannot change it (registers, formulas, mode rules).
- (B) depends on the module or board. Sub-tag: confirmed / contradicted / unverified, against the board facts above or a cited bench.
- (C) already bench-verified on our boards (cite the bench).
- (D) wrong, or contradicted by the board facts or by the Rev. 4 PDF that the tree holds as the chip source.

This is a read-only audit. No repository file was edited.

## Counts (distinct claims)

| Class | Count | Notes |
|-------|------:|-------|
| A | 28 | Grouped; many repeated register cites count once. |
| B confirmed | 6 | Module routing, crystal type, DIO bring-out, 3.3 V, PA floor/ceiling as ratings. |
| B unverified | 14 | Listed in full below. |
| B contradicted | 0 | No board fact directly falsifies a held chip-or-module rating. |
| C | 5 | Listed briefly below. |
| D | 9 | Listed in full below. |
| Frozen `docs/plans/` (listed, not counted in the edit list) | 12 theme groups | Still recorded at the end. |

A single sentence can carry both an A formula and a B RF figure. Each distinct assertion is counted once, in the class of how the tree uses it.

## A — chip-internal (summary)

These match SX1276 Rev. 4 unless noted. They do not need a board check, but several nearby comments use the wrong section number (see D).

1. PA_BOOST continuous range is +2 to +17 dBm; Pout = 17-(15-OutputPower) i.e. OutputPower+2, with RegPaDac 0x84. Table 33 p.83, section 5.4.2. Held in `src/drivers/rfm95w.h:226-228`, `standards/RF_COMPLIANCE.md:83-93`, `docs/RADIO_TELEMETRY_STATUS.md:43-47`.
2. +20 dBm is RegPaDac 0x87 and OutputPower 15 only. Table 34 p.84, p.105. 18 dBm and 19 dBm have no PA code. Same files, plus `include/rocketchip/radio_config_table.h` reject reasons.
3. +20 dBm chip operating limits: duty cycle <= 1%, VSWR <= 3:1, -40 to +85 C, supply 2.4 to 3.7 V. Table 35/36 p.84. The limits themselves are A; whether our antennas and duty meet them is B unverified.
4. RegOcp reset is 0x2B, OcpTrim 0x0B, default Imax 100 mA; formulae on p.85 Table 37 and again p.95 / p.109. Held correctly as a chip reset. The driver does not write RegOcp.
5. Set OcpTrim for the highest power (section 5.4.2 p.83). Correct as a chip instruction; the supply-current bench that would choose the trim has not been done.
6. LoRa FIFO is 256 bytes total, shared, with programmable TX/RX base addresses. FSK/OOK packet FIFO is 64 bytes (p.66). Driver comment in `rfm95w.h:86` is right about 256 total. Init writes TX base 0x80, RX base 0x00 (128/128 split).
7. Airtime formula section 4.1.1.6, explicit header, CRC on, 8-symbol preamble. `rfm95w_airtime.cpp`, `radio_config_table.h`. The helper assumes LDRO off.
8. LowDataRateOptimize is mandated when the symbol length exceeds 16 ms (RegModemConfig3 p.114). Driver leaves it off for SF <= 10 at BW >= 125, which is consistent with that rule for those settings only.
9. Config register writes belong in Sleep, Standby, or FSTX (Rev. 4 p.38). R-35 / `rfm95w_apply_modem_config()`.
10. IRQ flags, including ValidHeader, clear by writing 1 to the bit. `rfm95w_read_modem_sample`.
11. FSK bit rate 1.2 to 300 kbps; frequency deviation 0.6 to 200 kHz, with FDA + BR/2 <= 250 kHz. Table 7 p.15.
12. FXOSC typ 32 MHz; FSTEP = FXOSC/2^19 = 61 Hz. Table 7 p.14-15 and section 4.1.4 p.37 / section 5.3.3 p.82.
13. Manual reset: NRESET (pin 7) low for 100 us, then wait 5 ms (section 7.2.2 p.117).
14. Expected RegVersion 0x12.
15. LoRa preamble default 8 symbols; LoRa sync-word reset 0x12 (0x34 reserved for LoRaWAN). p.114.
16. DIO mapping in continuous and packet mode is Tables 29-30 p.69 (chip). DIO0 is a push-pull IRQ pin in the modes the driver uses.
17. LoRa modem can do SF6-12 and BW from 7.8 kHz to 500 kHz. Table 7 and sensitivity tables p.20. (The project's `radio_config_sx1276_legal` is a subset; see D.)
18. Packet engine up to 256 bytes with CRC (front page and FIFO/packet chapters).
19. Gaussian shaping BT = 1.0, 0.5, and 0.3 in RegPaRamp. Present in Rev. 4 p.94, not only in later revs.
20. LoRa FEI in 0x28-0x2A; offset tolerance about +/- 25% of BW (section 4.1.4 p.37).
21. SF6 needs DetectionOptimize 0x05 and DetectionThreshold 0x0C; SF7-12 use 0x03 / 0x0A (p.114).
22. LoRa RSSI formula on the HF port is RSSI(dBm) = -157 + Rssi (section 5.5.5 p.87). The formula is A; the constant may vary with the front end (see B unverified).
23. LnaBoostHf = 11 means "Boost on, 150% LNA current" (p.95 / p.110). That register meaning is A. A "+3 dB sensitivity" reading is not in that table (see D).
24. AgcAutoOn in RegModemConfig3: LNA gain from LnaGain vs the AGC loop (p.114). That meaning is A; the section 5.4.3 cite is D.
25. Hardware CRC in LoRa explicit-header mode.
26. SPI register map, including RegPaConfig 0x09, RegPaDac 0x4D, RegOcp 0x0B, RegIrqFlags 0x12 (LoRa).
27. Chip operating ambient -40 to +85 C; +20 dBm PA needs 2.4-3.7 V. Our boards are 3.3 V, which is inside that window (also B confirmed).
28. LoRa frequency programming through Frf, change taken when FrfLsb is written (section 5.3.3 / section 4.1.4).

## B confirmed (module / board facts already in the tree)

1. Only PA_BOOST reaches the antenna; RFO is not used. Floor 2 dBm, ceiling +20 dBm as module ratings. `docs/hardware/HARDWARE.md:351` (HopeRF RFM95W datasheet; Goddard / Buzz, ROOM 2026-11-29). Also frozen plan `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md:227`.
2. The module has a plain 32 MHz crystal, not a TCXO. `HARDWARE.md:352`. Same sources. This is the oscillator type, not the measured offset.
3. RFM95W brings DIO0-DIO5 straight out. #3231 has DIO1-DIO5 pads plus DIO0 as IRQ. 3.3 V, no level shifting. `HARDWARE.md:347-353`, Adafruit pinout links cited there.
4. #3072 has G0 plus GPIO pads (Goddard, ROOM 2026-11-29). The staged HARDWARE note says "both boards bring out DIO1 to DIO5 as pads, with DIO0 as the IRQ line," which is close but uses #3231 names for #3072. Wording only; see files to edit. Not a functional contradiction.
5. Board supply is 3.3 V, inside the +20 dBm chip window 2.4-3.7 V (Table 36 p.84).
6. Fixed module RF matching at 915 MHz, and datasheet chip figures must be checked against it. Already stated as a standing rule in `HARDWARE.md:345-358` (staged 2026-11-29 note).

## C — already bench-verified on our boards

1. 2 dBm is the PA_BOOST floor as programmed and read back on both boards (Buzz, register readback, 2026-10-20). Recorded in frozen `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md:227`. Living docs repeat the floor as a board fact (`HARDWARE.md:351`, radio power clamp docs). This verifies the floor as a register setting, not conducted power at the connector.
2. IVP-57 radio driver bench: loopback and through-wall, RSSI/SNR checked (`docs/RADIO_TELEMETRY_STATUS.md:77`). A link works; it does not verify datasheet sensitivity or Pout.
3. `docs/RADIO_TESTING_RESULTS.md:18-26, 108-111`: vehicle Feather RP2350 HSTX + #3231, station Fruit Jam + RFM95W. RSSI about -40 to -50 dBm at 3-4 ft, noise floor -114 dBm at SF7/BW125 (T4). "Link is not sensitivity-limited at bench range." These are bench RSSI numbers, not datasheet sensitivity.
4. R-35 (config writes from RX must go through Standby): two-board bench 2026-11-25, 9/9 script pass, 20/20 hop sweep, at 2 dBm (`docs/PROBLEM_REPORTS.md:108`). Verifies the p.38 mode rule in our driver, not RF figures.
5. T11 register hygiene (LnaBoostHf and AgcAutoOn written) is in the tree and was part of IVP-T11 (`docs/RADIO_TESTING_RESULTS.md:261-265`, `rfm95w.cpp:54-60, 129`). That verifies the bits are programmed, not a +3 dB sensitivity gain.

No filed number for the B3 crystal offset was found in this tree (see B unverified). The staged HARDWARE note only says that B3 measures the offset.

## B unverified — full list

These are currently held as numbers or as "our radio does X," but they depend on the RFM95W matching network, the Adafruit boards, the crystal, or the antenna, and they have not been measured on these boards (or the result is not in this tree). Bench beats datasheet if the two ever differ.

### B-U1. Chip sensitivity figures used as our link sensitivity

- `standards/RF_COMPLIANCE.md:131-133, 163-164`: SF7/BW125 -123 dBm, SF7/BW250 -120 dBm, SF6/BW500 -111 dBm, and the 10 km link budget uses -120 dBm.
- `docs/RADIO_TELEMETRY_STATUS.md:227`: "SX1276 sensitivity @ SF7/BW250 | -120 dBm | Datasheet."
- Also in `starcom/docs/research/rc-utility-2026-10-07/rc-product-utility-map.md` and `rc_utility_calcs.py` (there cited as Rev. 7 Table 10).

Cited source: SX1276 typ values, Table 10 style, p.20, Band 1 HF, split Rx/Tx path, LnaBoost on, 1% PER, 64-byte payload (conditions p.19). The typ numbers in Rev. 4 match those three figures.

Why B: those figures are chip, 50 ohm, split-path, switch loss not included. Our module has a fixed matching network, PA_BOOST only, and whatever switch or shared-path loss HopeRF used. `HARDWARE.md:358` already flags this as unmeasured. Not verified on #3231 / #3072.

### B-U2. Conducted TX power at the connector or antenna equals the programmed dBm

- Link and EIRP tables treat +20 dBm (and +15, +5 bench) as conducted power: `RF_COMPLIANCE.md:110-126, 158`, `RADIO_TELEMETRY_STATUS.md:95, 226` ("TX power (field) | 20 dBm | RFM95W PA_BOOST"), `HARDWARE.md:333`.
- Firmware programs PA_BOOST codes for 2-17 or 20 dBm. That programming is A. Power at the SMA/U.FL after the module matching network is B.

Cited source: SX1276 Table 33/34 and HopeRF "+20 dBm max." No VNA or conducted-power bench on our boards was found (research still lists T5/T6 as blocked).

### B-U3. Table 6 supply currents used as our radio current

- `HARDWARE.md:342`: 120 mA typ at +20 dBm, 87 mA typ at +17 dBm (Table 6 p.14).
- `RF_COMPLIANCE.md:226-230`: SX1276 TX @ 20 dBm ~120 mA, RX ~12 mA, Sleep ~0.2 uA, used in a HAB power budget.
- `docs/HARDWARE_BUDGETS.md:117`: "All sensors + LoRa TX | ~175 | RFM95W DS (+120mA @ +20dBm TX)."

Cited source: SX1276 Table 6, "with impedance matching," typ at 3.3 V, 25 C. Sleep typ 0.2 uA, max 1 uA. Band 1 RX typ 10.8 mA (LnaBoost off) or 11.5 mA (LnaBoost on); ~12 mA is the Band 2&3 typ, so even the chip typ for 915 MHz with LnaBoost on is 11.5 mA, not 12.

Why B: module matching, PA_BOOST path, and the boards change current. Docs already say RegOcp will be written only after a supply-current bench, so this is openly unmeasured.

### B-U4. Crystal frequency offset / ppm

- `HARDWARE.md:352`: the plain 32 MHz crystal's offset limits how narrow RX bandwidth can go; "The B3 crystal-offset test measures that offset on our boards."
- Frozen plan and research treat B3 (LoRa FEI, 10-minute soak) as the measurement. Prox-1 stability asked for is 10 ppm long-term / 1 ppm per minute. Page 9 of the chip book even talks about a "20ppm XTAL" as a typical cheap bill of materials. HopeRF's module book, per earlier research, does not publish a crystal ppm.

Why B unverified: oscillator type is confirmed (no TCXO). No measured offset or ppm for these two boards is filed in this tree. B3 is named, not reported.

### B-U5. LoRa RSSI dBm using the -157 HF constant, uncalibrated

- Driver cites section 5.5.5 and uses the HF offset (`rfm95w.cpp:73, 342`).

Cited source: Rev. 4 section 5.5.5 p.87: RSSI(dBm) = -157 + Rssi on the HF port. Note 2 on the same page: the constants -157 and -164 "may vary with the front-end setup (LnaBoost =1 or 0, presence of an external LNA, mismatch at the LNA input…)." It asks for a single-point calibration.

Why B: our matching network and LnaBoost=on are exactly the variables the note names. Bench RSSI in RADIO_TESTING_RESULTS is useful relatively; absolute dBm is unverified.

### B-U6. 6 dB occupied bandwidth of our LoRa BW500 / BW125 / BW250

- `RF_COMPLIANCE.md:33-36`: BW500 "meets this directly," with a measured 0.63-0.713 MHz 6 dB BW on a different SX1276 module (Morlab SZ24010259W01, FCC ID 2AD66-LORA1276-915). "Our own board is not measured yet (test T5)."

Honestly flagged, but still a held regulatory input. Unverified on #3231 / #3072.

### B-U7. Module frequency range written as 862-1020 MHz

- `RF_COMPLIANCE.md:63`: "Frequency range | 862-1020 MHz (915 MHz variant)."

Cited source: SX1276 Band 1 (HF) 862-1020 MHz (Table 7 / Table 32). The RFM95W 915 MHz part has a fixed matching network for that band. Whether the module is usable across the full chip HF band is unverified and unlikely to matter, but the line as written is a chip range on a 915 MHz module.

### B-U8. Default OCP at 100 mA while typ +20 dBm current is 120 mA

- Same citations as A.4 / B-U3. Reset Imax 100 mA is A. Table 6 typ IDDT at +20 dBm is 120 mA, and note on p.85: Imax limits PA current only; chip current is Imax + IDDFS.

Why B: whether the 100 mA limiter clips or folds our +17/+20 dBm output on these boards is unmeasured. That is why the driver leaves RegOcp untouched pending a current bench.

### B-U9. LnaBoostHf actual sensitivity improvement on our boards

- Even after correcting the "+3 dB" cite (D-6), enabling LnaBoost is the condition used in the Band 1 typ sensitivity tables. How many dB it moves our #3231 / #3072 receivers is unmeasured. `RADIO_TESTING_RESULTS.md:308` already says a PER change "could be T11's +3 dB LnaBoostHf effect or could be" something else.

### B-U10. VSWR at our antenna ports, and duty at +20 dBm

- Docs correctly say the driver does not enforce Table 35. Whether the VAS / TBS (or bench) antennas stay at or under 3:1, and whether field +20 dBm stays at or under 1% duty, is not measured in this tree. Needed before treating +20 dBm as a safe field setting, not only a register code.

### B-U11. EIRP and range estimates that stack unmeasured RF figures

- `RF_COMPLIANCE.md:108-176`: EIRP +22.4 dBm from +20 dBm conducted, +2.9 dBi, -0.5 dB cable; range 5-15 km at -123 dBm, and so on. Antenna gains are product-page figures (already caveated as possibly simulated). Conducted power and sensitivity are B-U1 and B-U2. The arithmetic is fine; the RF inputs are unverified on our hardware.

### B-U12. Which FSK sensitivity path applies to the RFM95W (shared vs split)

- Frozen plan F-S4 / Q30 (`FSK_PIVOT_PLAN_2026-10-08.md:749`) already asks this. Table 8 p.16 gives different typ figures for shared Rx/Tx vs split path with LnaBoost. Until that is answered for this module, FSK sensitivity numbers are B unverified. Living FSK sensitivity cites should stay qualified.

### B-U13. +20 dBm as "field" TX power vs what the boards will actually radiate under the opt-in

- Closely related to B-U2 and B-U10, but held separately in user-facing tables: `RADIO_TELEMETRY_STATUS.md:95, 226`. Firmware default init is +15 dBm, SET default tables use 2 dBm, +20 is opt-in. The field table still states 20 dBm as if it were the delivered level.

### B-U14. Sleep / idle currents and "radio is not the dominant load" budgets

- `RF_COMPLIANCE.md:230-247` uses chip typ sleep 0.2 uA and the Table 6 TX/RX currents to argue GPS+MCU dominate. Module leakage and board regulators can dwarf 0.2 uA. Unmeasured.

## D — wrong, or badly attributed — full list

### D-1. "Max LoRa payload | 128 bytes | SX1276 datasheet"

- Where: `docs/RADIO_TELEMETRY_STATUS.md:222`.
- Held claim: the chip's maximum LoRa payload is 128 bytes, sourced to the SX1276 datasheet.
- Why D: Rev. 4 front page, "Packet engine up to 256 bytes with CRC." The LoRa FIFO is 256 bytes total. The driver is honest in `src/drivers/rfm95w.h:86-87`: "SX1276 FIFO is 256 bytes total, split TX/RX" and `kMaxPayload = 128`, which matches the init split TX base 0x80 / RX base 0x00 (`rfm95w.cpp:120-122`). 128 is a project split, not the datasheet maximum.

### D-2. Living HARDWARE.md still cites "SX1276 DS Rev 7 p.83"

- Where: `docs/hardware/HARDWARE.md:340` (and Table 35 / Table 6 lines 341-342 sit under that heading). `HARDWARE.md:333` also points at "SX1276 datasheet" for +20 dBm.
- Held claim: those PA limits come from Rev. 7.
- Why D: the PDF in this repo is Rev. 4, March 2015. `RADIO_TELEMETRY_STATUS.md:59`, `RF_COMPLIANCE.md:306`, and the `rfm95w` headers already say older Rev. 6 / Rev. 7 / `DS_SX1276-7-8-9_W_APP_V7` names do not match that PDF. The +17 continuous / +20 duty-cycled text, Table 33 p.83, and Table 35 p.84 are in Rev. 4 at those same pages. The figures are fine; the revision name is not.

### D-3. "Datasheet cited as Rev. 4 — stale; current is Rev. 7 (May 2020)"

- Where: `starcom/docs/comparison.md:278`.
- Held claim: holding Rev. 4 is stale; Rev. 7 is the current book.
- Why D relative to this tree: the project's source of record is the Rev. 4 PDF, and the driver and RF_COMPLIANCE already standardized on it. Pointing readers at Rev. 7 without that PDF in the tree is how the HARDWARE.md cite in D-2 happened. If a later book must be adopted, add the PDF and re-cite; do not leave both "use Rev. 4" and "Rev. 4 is stale" as living claims.

### D-4. GMSK / BT discussion cited only to Semtech Rev. 7

- Where: `starcom/docs/DESIGN.md:430` (staged): "Semtech Rev. 7 (May 2020) lists GMSK on the FSK modem. RegPaRamp offers Gaussian BT = 1.0, 0.5, and 0.3…"
- Why D (citation): those BT codes and the (G)FSK/GMSK list are in Rev. 4 (front page; RegPaRamp p.94). The technical content is not the problem; the revision pointer is, same as D-2.

### D-5. Research calculators still keyed to "SX1276 DS Rev 7"

- Where: `starcom/docs/research/rc-utility-2026-10-07/rc-product-utility-map.md:142, 829` and `rc_utility_calcs.py:51, 59` (Rev. 7 Table 8 p.16, Table 10 p.20, LoRa FEI "Rev 7 p.37").
- Why D (citation): the typ sensitivity numbers and the FEI / section 4.1.4 material I checked are in Rev. 4 at those same pages (Table 8 p.16, Table 10 p.20, section 4.1.4 p.37). Using "Rev 7" as the held source conflicts with the repo PDF. The computed FSPL arithmetic is not itself a hardware falsehood.

### D-6. "LnaBoostHf=11 (+3 dB sensitivity)" cited to SX1276 section 5.5.3

- Where: `src/drivers/rfm95w.cpp:54-55, 129`; `src/drivers/rfm95w.h:35`; `docs/RADIO_TESTING_RESULTS.md:265, 308`; also earlier T11 notes.
- Held claim: setting LnaBoostHf to 11 adds +3 dB of sensitivity on the 868/915 MHz HF port, per SX1276 section 5.5.3.
- Why D: in Rev. 4, section 5.5.3 p.85 is "Automatic Gain Control In FSK/OOK Mode," not LnaBoost. The LnaBoostHf field (p.95 / p.110) says "Boost on, 150% LNA current," not "+3 dB." The "+3 dB" phrases on p.21 are interferer test conditions ("Pw = Sensitivity + 3 dB", "Single CW tone = Sens + 3 dB"), not a LnaBoost gain. Enabling LnaBoost on Band 1 is still the right condition for the typ sensitivity tables. The +3 dB magnitude and the section cite are not in this datasheet.

### D-7. AgcAutoOn cited to section 5.4.3

- Where: `src/drivers/rfm95w.cpp:59-60` ("AgcAutoOn[2]=1 … SX1276 datasheet section 5.4.3").
- Why D: Rev. 4 section 5.4.3 p.84 is "High Power +20 dBm Operation." AgcAutoOn is RegModemConfig3 bit 2, p.114. The bit meaning in the comment is right; the section number is not. (LDRO, which shares that register, is also p.114 / section 4.1.1.6 p.31.)

### D-8. Crystal frequency cited to "datasheet Section 3"

- Where: `src/drivers/rfm95w.cpp:42` ("SX1276 crystal oscillator frequency (datasheet Section 3)").
- Held value: 32 MHz, which is correct (Table 7 p.14, FXOSC; also section 5.3.1).
- Why D: Rev. 4 does not specify FXOSC in "Section 3." Frequency synthesis is section 2.5.2 and the crystal oscillator is section 5.3.1. Wrong section, right number.

### D-9. radio_config_sx1276_legal described as the chip-legal set, but it is a project subset

- Where: `include/rocketchip/radio_config_table.h:96, 203-206` ("SX1276 gate: BW 125/250/500, SF 7-12… Chip-legal only.").
- Held claim, as worded: those bounds are what the chip allows.
- Why D: the chip also supports SF6 and LoRa bandwidths down to 7.8 kHz (Table 7, p.20, p.114 DetectionOptimize). `RF_COMPLIANCE.md:133` even lists SF6/BW500 as an "alternative configuration," which this gate would reject (sf < 7). Power 2-17/20 on PA_BOOST is chip-correct given RFO is unused. Nav 1-50 Hz is a project bound, not a chip bound. The gate can stay as a project policy; the "chip-legal only" wording should not.

Related, not counted as a tenth D: `RF_COMPLIANCE.md` airtime section is headed "BW250 (Default)" while the firmware default is SF7/BW125 (`radio_config.h`, `rfm95w` init, and the table at `RF_COMPLIANCE.md:80, 131`). That is an internal docs contradiction, not a datasheet-vs-hardware error. `docs/hardware/HARDWARE.md:324` still says radio parameters live in `src/hal/Radio_RFM95W.cpp`, a stale path, also not a datasheet claim.

## Frozen docs/plans/ claims (list only, do not edit those files)

Once committed, plan files stay as they are. Themes found, still present:

1. PA_BOOST only, 2 dBm floor, not measured; both boards read back 2 dBm (2026-10-20). `FSK_PIVOT_PLAN_2026-10-08.md:227`.
2. F-B4 PA tables, RegPaDac, 1% / 3:1, Table 6 currents, default Imax 100 mA, adjust OcpTrim. Same file around line 834.
3. F-S3 / F-S4 FSK shaping, DIO1 DCLK, Table 8 FSK sensitivity, Q30 shared vs split path. Around lines 692, 748-749.
4. B3 crystal-offset desk test, 10 ppm / 1 ppm pass limits, "no crystal ppm in the two DS." Around lines 214, 432, 847, 986, 1040.
5. DIO mapping, PreambleDetect, SyncAddress, continuous vs packet mode (some lines later corrected in the 2026-11-29 room discussion). Plan text still exists and is frozen.
6. `STAGE12A_RADIO_MODULE.md:92`: if TxDone never sets, check PA_BOOST vs RFO.
7. Item 3 plans: driver work still to do includes LDRO, airtime for CR other than 4/5, RegOcp (`ITEMS_3_4_STATUS_2026-11-28.md:42`).
8. Staged but not yet committed: `docs/plans/ITEM3_P33_SCOPE_2026-11-29.md`. Treat as a plans file (will be frozen once committed). No extra SX1276 electrical claims beyond the 3.3 scope already discussed in the room.

Page numbers in the FSK plan often match Rev. 4 even when a later revision is named. Leave them in place.

## Non-frozen files that would need edits

Do not edit these until Nathan says go. Suggested targets, if a follow-up docs pass is approved:

- `docs/hardware/HARDWARE.md` — change "Rev 7" to Rev. 4 (D-2); tighten the #3072 DIO wording (B confirmed item 4); mark Table 6 currents as chip typ, unmatched to our boards (B-U3).
- `docs/RADIO_TELEMETRY_STATUS.md` — fix the 128-byte "datasheet" max (D-1); qualify field +20 dBm and SF7/BW250 sensitivity as chip typ, not board measurements (B-U1, B-U13).
- `standards/RF_COMPLIANCE.md` — qualify sensitivity, currents, sleep, EIRP, and 862-1020 MHz as chip or other-module figures (B-U1, B-U2, B-U3, B-U7, B-U11, B-U14); fix the "BW250 (Default)" airtime heading; keep the honest T5 / RFM95C-grant caveats.
- `docs/HARDWARE_BUDGETS.md` — the 120 mA / 175 mA peak line (B-U3).
- `docs/RADIO_TESTING_RESULTS.md` — drop or requalify T11's "+3 dB" LnaBoost claim (D-6).
- `src/drivers/rfm95w.cpp`, `src/drivers/rfm95w.h` — LnaBoost "+3 dB" and section 5.5.3 (D-6); AgcAutoOn section 5.4.3 (D-7); crystal "Section 3" (D-8). Optionally note section 5.5.5 RSSI constants may need a single-point cal (B-U5).
- `include/rocketchip/radio_config_table.h` — "chip-legal only" wording (D-9).
- `starcom/docs/DESIGN.md` — Rev. 7 cite for BT / GMSK (D-4).
- `starcom/docs/comparison.md` — "Rev. 4 is stale" (D-3).
- `starcom/docs/research/rc-utility-2026-10-07/rc-product-utility-map.md`, `rc_utility_calcs.py` — Rev. 7 source tags (D-5); sensitivity used as range inputs (B-U1).
- Optional cleanup, not a datasheet defect: `docs/hardware/HARDWARE.md:324` stale `src/hal/Radio_RFM95W.cpp` path (also `docs/SAD.md:213`).

`src/drivers/` firmware behavior was not changed, and should not be, on the back of this audit. Comment/cite fixes are docs-in-code. Any change to LnaBoost, OCP, RSSI calibration, or the legal gate is firmware and needs the usual bench path.

## Method notes

- Grep hits were thousands when terms such as dBm, DIO, or bandwidth were taken alone (IMU, GPS, flash FIFO, and so on). The distinct-claim list was built from radio-relevant hits and then checked against the Rev. 4 PDF and the standing board facts.
- Historical audits under `docs/audits/` and `docs/baselines/` repeat many of the same figures. They are not listed as edit targets.
- The HopeRF RFM95W datasheet was not in the tree to re-read; module facts were taken from the already-recorded Goddard / Buzz ROOM 2026-11-29 notes and from living HARDWARE.md.

## Addendum — 2026-11-29: datasheet revision (filed with this report)

This addendum is added when the audit was copied into `docs/reports/`. It does not rewrite the D-rows above.

- **[Fact]** Goddard's module-and-board report of the same day lists the Semtech SX1276/77/78/79 datasheet, Rev 7, May 2020, as the current chip datasheet. It is listed on the Semtech SX1276 product page as released 2020-05-26. Technical content matches Rev 6; Rev 7 adds the wafer-delivery pointer. Source: `docs/reports/2026-11-29_goddard_rfm95-module-board-claims.md`, sources table, and the errata section of that report.
- **[Fact]** The same report lists the official errata as the Semtech SX1276-7-8 Errata Note, dated 2019-07-02, linked from that product page. The errata PDF was not fetched in that pass (the Salesforce URL returned a login page), so no erratum text is quoted here.
- **[Fact]** This audit (D-2, D-3) records that the PDF in this repo is Rev. 4, March 2015, and that some living docs already cite Rev. 7 while the tree's source of record is still that Rev. 4 file.
- **Open:** replace the in-tree Rev. 4 PDF with the current Rev. 7 book, and place the official errata PDF beside it (Goddard's errata section already asks for the errata file under `docs/hardware/datasheets/`). Until that is done, both "use the in-tree Rev. 4" and "Rev. 4 is stale" remain in tension, as audit D-3 already warns. This filing does not replace the PDF.
