# RFM95W module and board claims (SX1276 typ figures vs our hardware)

- **Date:** 2026-11-29
- **Author:** Goddard
- **Scope:** Check repo claims that depend on the HopeRF RFM95W module or our boards, not on the bare Semtech SX1276 chip. First pass (sections 1–8): the eight items Hamilton listed first. This extension adds the remaining six board-dependent rows from his 14-row unconfirmed list (Hamilton rows 4, 6, 9, 10, 12, 14), posted in the Rocket Chip room on 2026-11-29. Sources are the current SX1276 datasheet (Rev 7, May 2020), the HopeRF RFM95W V2.0 datasheet, the Adafruit #3231 and #3072 schematics, FCC filings, and the driver and plan files in the `/tmp/rcq` checkout of Rocket Chip (last commit on that tree: 2026-11-28). Research only; no repo files were changed. Written for Hamilton to commit at `docs/reports/` and to use as the citation when fixing wording.
- **Repo docs and code read:** `standards/RF_COMPLIANCE.md`, `docs/RADIO_TELEMETRY_STATUS.md`, `docs/hardware/HARDWARE.md`, `docs/HARDWARE_BUDGETS.md`, `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md`, `src/drivers/rfm95w.cpp`, and `src/drivers/rfm95w.h` from `/tmp/rcq`. Line numbers below are from that checkout. Hamilton's line-by-line audit file on Nathan's PC was not reachable from this machine.
- **Numbering:** Sections 1–8 keep the first-pass numbers. The extension uses Hamilton's 14-row numbers so the two lists are not mixed. Mapping of sections 1–8 to that list: 1→H1, 2→H2, 3→H3, 4→H5, 5→H7, 6→H8, 7→H11, 8→H13.
- **Status:** Frozen once committed. A later report replaces this one.

Every finding is labeled. **[Fact]** means it was read from a cited source. Points the documents cannot settle are in **Open / needs bench**, not in the findings.

Acronyms used below are spelled out on first use: power amplifier (PA), over-current protection (OCP), received-signal-strength indicator (RSSI), equivalent isotropically radiated power (EIRP), low-noise amplifier (LNA), low-dropout regulator (LDO), voltage standing-wave ratio (VSWR), frequency error indication (FEI).

## Verdicts at a glance

| # | Claim | Verdict |
|---|---|---|
| 1 | Chip typical sensitivity used as our boards' sensitivity | **Needs bench.** HopeRF publishes its own LoRa typ table; for the 915 MHz (high-frequency) rows the repo uses, the typ numbers match Semtech Rev 7 exactly. They are typ figures under "split Rx/Tx path" and LnaBoost conditions, not a measurement of our modules or boards. Neither HopeRF nor Adafruit documents board matching or connector loss. |
| 2 | Programmed dBm treated as power at the antenna connector | **Needs bench.** HopeRF specifies typ output in 50 ohms on PA_BOOST (the module's ANT pin after its internal matching network). Both Adafruit boards wire module ANT straight to a u.FL/SMA footprint (and #3072 also to a wire pad) with no documented matching parts and no published insertion loss. |
| 3 | Datasheet supply-current figures used in power budgets | **Needs bench** for the assembled boards. HopeRF typ currents at 915-relevant settings match Semtech's closely (including 120 mA typ at +20 dBm). #3231 adds no regulator. #3072 adds an LDO (AP2112K-3.3 in the published schematic; Adafruit later allowed substitutes rated at least 500 mA) and a 74HC4050 buffer; those quiescent currents are tens of microamps and do not change a milliamp-level radio budget. Total current at the board supply pin is still unmeasured. |
| 4 | The -157 RSSI constant (LoRa, HF port) is uncalibrated; the datasheet asks for a one-point calibration | **Holds.** Rev 7 and HopeRF V2.0 both use -157 dBm on the high-frequency port and both recommend a single-point calibration because the constant can change with the front end. HopeRF gives no module-specific calibrated constant. |
| 5 | `RF_COMPLIANCE.md` gives the module range as 862–1020 MHz | **Wrong** as a module/matching range. 862–1020 MHz is the SX1276 Band 1 synthesizer range. HopeRF specifies RFM95W as an 868/915 MHz module and sells `RFM95W-915S2` for the 915 MHz band. RFM96W/98W are the 433/470/169 MHz parts. |
| 6 | Default OCP (RegOcp, 100 mA) may clip +17/+20 dBm output | **Needs bench** to know whether our boards actually clip. The documents make clipping at +20 dBm plausible: typ supply current is 120 mA, default Imax is 100 mA on the PA only, and Semtech says to raise OcpTrim for the highest power. Typ +17 dBm is 87 mA, which sits under the default cap. RadioHead and Semtech LoRaMac-node board files do not write RegOcp. RadioLib's `begin()` sets 60 mA. Our driver also leaves the reset value, as `RF_COMPLIANCE.md` already notes. |
| 7 | Range and EIRP figures in `RF_COMPLIANCE.md` built on items 1 and 2 | **Holds** as a documentation finding: the conducted-power and sensitivity inputs are datasheet typ/max figures, not board measurements. The 5–15 km range column and the +22.4 dBm field EIRP therefore inherit items 1 and 2. The field budget also uses +20 dBm and SF7/BW250 typ sensitivity, which is not the firmware default (+15 dBm, SF7/BW125). |
| 8 | Status doc says field TX power is 20 dBm, while init sets +15 and +20 is opt-in | **Holds** as a repo-internal mismatch. +20 dBm needs RegPaDac 0x87, duty cycle at or below 1%, VSWR at or below 3:1, and 2.4–3.7 V (Rev 7 §3.4.3, p. 84). On paper both board supplies can deliver the typ 120 mA: the Feather 3.3 V regulator is rated 500 mA peak, and the #3072 guide tells the Vin pin to supply 150 mA. That does not prove +20 dBm at the connector (see items 2 and 6). |


Hamilton's remaining six rows (this extension):

| Hamilton # | Claim | Verdict |
|---|---|---|
| 4 | Crystal ppm: no measured value filed; `HARDWARE.md:352` was said to name the test | **Needs bench.** Neither HopeRF nor Adafruit states the installed 32 MHz crystal's tolerance, and the module has no TCXO (XTA/XTB are not module pins). Semtech Table 10 (`FERR_L`, p. 21) and §4.1.5 give the LoRa offset the link must stay inside; FSK has no ppm table, only the §2.1.3.4 filter condition. In the `/tmp/rcq` checkout, `HARDWARE.md:352` is a market-benchmarks row, not a crystal test. The named desk test is B3 in the FSK pivot plan (LoRa FEI, 10-minute soak). |
| 6 | 6 dB occupied bandwidth taken from FCC ID 2AD66-LORA1276-915 | **Wrong** as a measurement of our module or boards. 2AD66-LORA1276-915 is NiceRF's LoRa1276-915, a different SX1276 module. The quoted 0.63–0.713 MHz figures are real for that filing (Morlab SZ24010259W01, Annex A.4, p. 33). HopeRF's grantee code 2ASEO has no FCC ID named RFM95W; the closest HopeRF grant is 2ASEORFM95C (RFM95C, not RFM95W). No FCC ID was found for Adafruit #3231 or #3072. `RF_COMPLIANCE.md` already notes that our board is unmeasured (test T5). |
| 9 | Actual LnaBoost sensitivity gain on #3231 and #3072; prior '+3 dB' figure | **Wrong** as a sourced dB figure. Semtech and HopeRF say only that `LnaBoostHf=11` is "Boost on, 150% LNA current" (Rev 7 p. 95). No table gives an on-vs-off dB gain. The typ sensitivity rows assume LnaBoost on (and a split path). The driver does set the bit (`rfm95w.cpp:129`, `kLnaDefault = 0x23`). The '+3 dB' wording in `rfm95w.cpp:54-56` and `:129` and `rfm95w.h:33` is unsourced in these datasheets (the comment points at §5.5.3, which is not the RegLna page in Rev 7). Actual gain on our boards needs bench. |
| 10 | +20 dBm conditions (RegPaDac 0x87, duty ≤1%, VSWR ≤3:1); does the driver set, gate, or enforce them? | **Holds** as a code-and-datasheet finding. The driver writes RegPaDac (`rfm95w.cpp:394`) and gates +20 dBm behind `tx_power_allow_20` / `rfm95w_set_tx_high_power` / `RC_RFM95_ALLOW_20DBM`. It does not enforce duty or VSWR; comments at `rfm95w.h:300-301` and `rfm95w.cpp:66` leave that to the caller. RegOcp is not written (already item 6). Antenna VSWR is unmeasured. |
| 12 | Whether the RFM95W uses the shared or split RF path for FSK (plan Q30) | **Needs bench** (unsettled on paper). HopeRF Figure 1 is the chip block diagram (separate RFI_HF, RFO_HF, PA_BOOST; no ANT, no switch). The module has a single ANT pin. Default electrical conditions say "shared Rx and Tx path matching, unless otherwise specified." The LoRa typ rows and the FSK split-path rows are chip conditions; the split FSK row says the RF-switch insertion loss is not included. Adafruit boards only see module ANT. Q30 is still open. If the module is shared-path, Band 1 FSK typ is 4 dB worse than the split + LnaBoost row. |
| 14 | Sleep and HAB budgets use the chip typ 0.2 µA | **Needs bench** for board-level sleep current. The 0.2 µA figure **holds** only as HopeRF/Semtech typ `IDDSL` (max 1 µA). `RF_COMPLIANCE.md` uses "~0.2 µA" as "SX1276 Sleep" in the HAB table and calls it negligible. #3231 adds no regulator and no LED. #3072 adds an AP2112K-3.3 typ 55 µA quiescent current (max 80 µA) and a 74HC4050 (Icc max 2.0 µA at 25 °C; no typ given). Those board paths already dwarf 0.2 µA, but they are still small next to the table's ~54 mA "sleep, no TX" total (MCU + GPS). |

## Sources

| Source | What it is | URL or path |
|---|---|---|
| Semtech SX1276/77/78/79 datasheet, Rev 7, May 2020 | Current chip datasheet. Technical content matches Rev 6; Rev 7 adds the wafer-delivery pointer. | [Semtech SX1276 product page](https://www.semtech.com/products/wireless-rf/lora-connect/sx1276) (datasheet listed as released 2020-05-26). Text used in this report: `/workspace/fsk/v7.txt`. |
| Semtech SX1276-7-8 Errata Note, 2019-07-02 | Official errata listed on the same product page. | Linked from that page as "SX1276-7-8 Errata Note", 2019-07-02. The Salesforce file could not be downloaded here (the URL returned a login HTML page, not a PDF). See § Errata below. |
| HopeRF RFM95W/96W/98W datasheet, Version 2.0, 123 pages, marked PRELIMINARY | Module datasheet for RFM95W, RFM96W and RFM98W. | [https://www.hoperf.com/uploads/RFM95W-V2.0_1695351437.pdf](https://www.hoperf.com/uploads/RFM95W-V2.0_1695351437.pdf) (fetched 2026-11-29). |
| Adafruit Radio FeatherWing PCB (#3231 is the 900 MHz LoRa variant) | Eagle schematic and board. No regulator, no level shifter. | [https://github.com/adafruit/Adafruit-Radio-FeatherWing-PCB](https://github.com/adafruit/Adafruit-Radio-FeatherWing-PCB), files `Adafruit Radio FeatherWing.sch` / `.brd`. Default branch fetched 2026-11-29 at `926b551`. Also [learn.adafruit.com/radio-featherwing/downloads](https://learn.adafruit.com/radio-featherwing/downloads) and [product #3231](https://www.adafruit.com/product/3231). |
| Adafruit RFM/LoRa Radio Breakout PCB (#3072 is the 900 MHz LoRa variant) | Eagle schematic and board. AP2112K-3.3 LDO and 74HC4050 on SPI/RST. | [https://github.com/adafruit/Adafruit-RFM-LoRa-Radio-Breakout-PCB](https://github.com/adafruit/Adafruit-RFM-LoRa-Radio-Breakout-PCB), files `Adafruit RFM+LoRa Breakout.sch` / `.brd`. Default branch fetched 2026-11-29 at `3ad6bed`. Also the [learn guide](https://learn.adafruit.com/adafruit-rfm69hcw-and-rfm96-rfm95-rfm98-lora-packet-padio-breakouts?view=all) (official slug uses "padio") and [product #3072](https://www.adafruit.com/product/3072). |
| Adafruit Feather RP2350 PCB (#6000) | Vehicle host. 3.3 V regulator is RT9080-3.3. | [https://github.com/adafruit/Adafruit-Feather-RP2350-PCB](https://github.com/adafruit/Adafruit-Feather-RP2350-PCB), file `Adafruit Feather RP2350.sch`. Default branch fetched 2026-11-29 at `d7bc5cb`. Product page: [https://www.adafruit.com/product/6000](https://www.adafruit.com/product/6000). |
| Diodes AP2112 datasheet, DS39724 Rev. 2-2, June 2017 | LDO used on the published #3072 schematic. | [https://www.diodes.com/assets/Datasheets/AP2112.pdf](https://www.diodes.com/assets/Datasheets/AP2112.pdf) (fetched 2026-11-29). |
| RadioHead, RadioLib, LoRaMac-node | How common drivers treat RegOcp. | See item 6. Fetched 2026-11-29. |
| Rocket Chip `/tmp/rcq` checkout | Driver, compliance doc, FSK pivot plan, hardware notes. Last commit on this tree is dated 2026-11-28. | `/tmp/rcq/src/drivers/rfm95w.cpp`, `rfm95w.h`, `standards/RF_COMPLIANCE.md`, `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md`, `docs/hardware/HARDWARE.md`. |
| FCC ID 2AD66-LORA1276-915 | NiceRF LoRa1276-915, DTS, 902.5–927.5 MHz, single modular approval, grant 2024-03-28. Morlab report SZ24010259W01. | [https://fccid.io/2AD66-LORA1276-915](https://fccid.io/2AD66-LORA1276-915). Test report fetched 2026-11-29. |
| FCC grantee 2ASEO | Shenzhen HOPE Microelectronics Co., Ltd. 13 FCC IDs listed; none named RFM95W. Closest LoRa 915 MHz grant is 2ASEORFM95C (model RFM95C, DTS, 915.0 MHz, 0.0145 W, grant 2019-02-28). | [https://fccid.io/2ASEO](https://fccid.io/2ASEO), [https://fccid.io/2ASEORFM95C](https://fccid.io/2ASEORFM95C) (mirrors, not fcc.gov). NTEK report for 2ASEORFM95C also fetched 2026-11-29. |
| Nexperia 74HC4050 product data sheet, Rev. 6, 12 March 2023 | Level shifter on the published #3072 schematic (`74HC4050D`). Icc (quiescent supply current). | [https://assets.nexperia.com/documents/data-sheet/74HC4050.pdf](https://assets.nexperia.com/documents/data-sheet/74HC4050.pdf) (fetched 2026-11-29). |

Hardware under test, for context: vehicle is a HopeRF RFM95W (915 MHz) on Adafruit LoRa Radio FeatherWing #3231 on a Feather RP2350; station is a HopeRF RFM95W (915 MHz) on Adafruit RFM9x breakout #3072, via an SPI1 adapter to a Fruit Jam.

## 1. Typical sensitivity used as our boards' sensitivity

**Repo claim.** `RF_COMPLIANCE.md` "Alternative Configurations" and the 10 km link budget use typ sensitivity of -123 dBm (SF7/BW125), -120 dBm (SF7/BW250) and -111 dBm (SF6/BW500). `RADIO_TELEMETRY_STATUS.md` "Link Budget Reference" cites "SX1276 sensitivity @ SF7/BW250 | -120 dBm | Datasheet".

**What the documents say.**

**[Fact]** HopeRF V2.0 Table 1 (p. 10) gives RFM95W as an 868/915 MHz module with estimated sensitivity -111 to -136 dBm, for bandwidths 125–500 kHz. Semtech Rev 7's product table (p. 1) gives SX1276 as 137–1020 MHz with -111 to -148 dBm, because that range includes the low-frequency 7.8 kHz / SF12 typ of -148 dBm (Table 10, p. 20, `RFS_L7.8_LF`). The cover marketing also differs: HopeRF "down to -144 dBm" and "over -140 dBm" (p. 1); Semtech "over -148 dBm" / "down to -148 dBm" (p. 1).

**[Fact]** For the high-frequency LoRa typ rows the repo actually uses, HopeRF Table 9 (pp. 17–18) and Semtech Table 10 (pp. 19–20) are the same numbers, under the same stated conditions (3.3 V, 25 °C, 32 MHz crystal, highest LNA gain, LnaBoost, "using split Rx/Tx path", 1% packet-error rate):

| Setting | HopeRF typ (Band 1, HF) | Semtech typ (Band 1, HF) |
|---|---|---|
| SF7, 125 kHz (`RFS_L125_HF`) | -123 dBm | -123 dBm |
| SF7, 250 kHz (`RFS_L250_HF`) | -120 dBm | -120 dBm |
| SF6, 500 kHz (`RFS_L500_HF`) | -111 dBm | -111 dBm |

**[Fact]** Those typ figures are not "at the module ANT pin under shared-path matching." Both books describe the LoRa typ rows as "split Rx/Tx path." HopeRF's FSK table (Table 7, p. 14) is the place that does compare shared vs split path: at 915-class (higher-band) 4.8 kb/s, shared-path typ is -115 dBm and split-path typ with LnaBoost is -119 dBm. The module itself has a single ANT pin (HopeRF Table 2, p. 11: pin 9, "RF signal output/input") and routes the high-power PA to that pin through an internal matching network (HopeRF p. 21). So the typ LoRa table is a chip/front-end condition, not a statement that an RFM95W-915 on #3231 or #3072 meets -120 dBm at the connector.

**[Fact]** Neither Adafruit schematic places any matching parts, specified attenuator, or published loss figure between module ANT and the board connector (see item 2).

**Verdict:** the numbers in the docs are real typ figures, and HopeRF does not give a different typ table for those HF LoRa rows. Treating them as *our boards'* sensitivity is not supported by the module or board documents.

## 2. Programmed dBm treated as power at the antenna connector

**Repo claim.** `RF_COMPLIANCE.md` field EIRP table uses "TX conducted power | +20 dBm | PA_BOOST max". The 10 km budget uses "TX power | +20 dBm". Programmed / accepted dBm is described as the stored power (`RF_COMPLIANCE.md`, firmware default / `SET_RADIO_CONFIG` rules).

**What the documents say.**

**[Fact]** HopeRF Table 8 (pp. 15–16) specifies typ RF output "in 50 ohms, on PA_BOOST pin (Regulated PA)" as +2 to +17 dBm, and `RF_OPH_MAX` typ +20 dBm "on PA_BOOST pin" in high-power mode. Stability vs supply on PA_BOOST is typ ±1 dB from 2.4 V to 3.7 V; vs temperature typ ±1 dB from -40 °C to +85 °C. Semtech Rev 7 Table 9 (p. 17) is the same typ set. The module electrical conditions (HopeRF §2.4, p. 13) are "terminated in a matched 50 Ohm impedance, shared Rx and Tx path matching."

**[Fact]** The RFM95W does not bring PA_BOOST and RFO out separately. HopeRF p. 21: the third PA is "connected to the PA_BOOST pin and can deliver up to +20 dBm via a dedicated matching network." The only RF pin on the module is ANT (Table 2, p. 11). So HopeRF's "on PA_BOOST" typ figures, once applied to this module, are typ at the module ANT pin in 50 ohms, not typ at a host-board connector.

**[Fact]** Adafruit #3231 schematic net `ANT` is only `U4.ANT` — `X1.ANT`. `X1` is the edge-launch u.FL/SMA footprint (`SMACONNECTOR`, device `_EDGE_UFL`). There is no series component on that net. Silkscreen labels the connector `ANT`. Product #3231 and the FeatherWing README tell the user to solder a wire antenna, or optionally an edge-mount u.FL or SMA and an external antenna.

**[Fact]** Adafruit #3072 schematic net `N$1` is `X1.ANT`, `U1.ANT`, and `JP2.1` (a through-hole wire pad). Again no series matching parts. The same u.FL/SMA edge-launch footprint is used. The learn guide "Antenna Connection" section describes a wire or an optional u.FL/SMA duck.

**[Fact]** No insertion-loss, trace-loss, or connector-loss figure appears in either Adafruit schematic, README, product page, or the HopeRF module datasheet for the path from module ANT to the board connector.

**Verdict:** programmed dBm is a register setting. HopeRF typ output is at the module ANT pin in 50 ohms. Power at the #3231 / #3072 u.FL, SMA, or wire pad is not documented and has to be measured.

## 3. Datasheet supply-current figures used in power budgets

**Repo claim.** `RF_COMPLIANCE.md` "Power Budget (HAB / Long-Duration Use)" uses "~120 mA" for "SX1276 TX @ 20 dBm" and "~12 mA" for "SX1276 RX".

**What the documents say.**

**[Fact]** Typ currents, 3.3 V, 25 °C:

| Condition | HopeRF V2.0 | Semtech Rev 7 |
|---|---|---|
| TX +20 dBm on PA_BOOST | 120 mA typ (Table 5, p. 13) | 120 mA typ (Table 6, p. 14) |
| TX +17 dBm on PA_BOOST | 87 mA typ (Table 5); 90 mA typ in the LoRa table `IDDT_H_L` (Table 9, p. 17) | 87 mA typ (Table 6); 90 mA typ `IDDT_H_L` (Table 10, p. 19) |
| LoRa RX, higher bands / Band 1, LnaBoost off, 125 kHz | 10.3 mA typ (Table 9, p. 17) | 10.3 mA typ (Table 10, p. 19) |
| LoRa RX, Band 1, 250 / 500 kHz, LnaBoost off | 11.1 / 12.6 mA typ (Table 9) | 11.1 / 12.6 mA typ (Table 10) |
| FSK RX, LnaBoost off, higher bands / Band 1 | 10.8 mA typ (Table 5) | 10.8 mA typ (Table 6) |
| Sleep / standby | 0.2 µA typ / 1.6 mA typ (Table 5) | same (Table 6) |

The only typ discrepancy found in these tables is FSK RX on the lower bands: HopeRF 12.1 mA typ vs Semtech 12.0 mA typ. That band is not our 915 MHz path.

**[Fact]** #3231 has no regulator and no level shifter. Module `VDD` is tied directly to the Feather 3.3 V net (`U4.VDD` on `3.3V`, with a 10 µF cap). All radio current comes from the Feather 3.3 V rail.

**[Fact]** #3072 published schematic has U3 = AP2112K-3.3 (SOT23-5) and U2 = 74HC4050D. Vin (header `JP3.1`) feeds the LDO input; the LDO output is the module 3.3 V rail (`U3.OUT` to `U1.VDD` and `U2.VCC`). SPI MOSI, SCK, CS and RST go through the 74HC4050 (Vin-side inputs, 3.3 V outputs). MISO and DIO0–DIO5 go straight to the header. Silkscreen: "Vin: 3.3-5.5V / SPI logic: 3-5V safe" and "GPIO:3V logic". The learn guide pinouts page says Vin "is regulated down to 3.3V" and "All pins going into the breakout have level shifting circuitry" for the SPI block, while "Radio GPIO ... All are 3.3V logic with no level shifting." Product #3072 says the same ("a 3.3V voltage regulator and levelshifter") and, as of 24 June 2022, "This board may come with a different regulator than AP2112K due to parts shortages. The regulator can provide at least 500mA."

**[Fact]** AP2112-3.3 (DS39724 Rev. 2-2, June 2017): guaranteed output current 600 mA min; typ quiescent current 55 µA (max 80 µA) at no load; typ dropout 125 mV at 300 mA and 250 mV at 600 mA (table "AP2112-3.3 Electrical Characteristics"). That quiescent current is negligible next to a 10–120 mA radio. Dropout at 300 mA typ still leaves the radio inside the 2.4–3.7 V +20 dBm window if Vin is a 5 V USB rail. If Vin is itself 3.3 V, the LDO is in dropout; Vout then tracks Vin minus dropout, which the AP2112 table does not give at 120 mA.

**Verdict:** using HopeRF/Semtech typ mA in a budget is fair as a chip+module typ, and the #3072 extras do not add a documented milliamp-level standing load. Current at the Feather 3.3 V pin or the #3072 Vin pin, with our firmware settings, is not a datasheet number.

## 4. The -157 RSSI constant, uncalibrated

**Repo claim.** The LoRa high-frequency RSSI conversion uses the constant -157, without a one-point calibration (Hamilton's list).

**What the documents say.**

**[Fact]** Semtech Rev 7 §3.5.5, p. 87, "RSSI and SNR in LoRa Mode":

> RSSI (dBm) = -157 + Rssi, (when using the High Frequency (HF) port)
>
> or
>
> RSSI (dBm) = -164 + Rssi, (when using the Low Frequency (LF) port)

The same constants are used for packet strength when SNR ≥ 0, with an added `PacketSnr * 0.25` term when SNR < 0. Note 2 on that page:

> The constants, -157 and -164, may vary with the front-end setup of the SX1276/77/78/79 (LnaBoost =1 or 0, presence of an external LNA, mismatch at the LNA input…). It is recommended to adjust these values with a single-point calibration procedure to increase RSSI accuracy.

Register comments on p. 109 area of the LoRa register map repeat `RSSI[dBm] = -157 + Rssi (using HF output port, SNR >= 0)` for `RegPktRssiValue` / `RegRssiValue`.

**[Fact]** HopeRF V2.0 §5.5.5, p. 83, copies the same formulae and the same Note 2, with "RFM95W/96W/98W" in place of the chip name. HopeRF does not publish a calibrated substitute for -157.

**[Fact]** FSK/OOK RSSI is a different path: both books provide `RssiOffset` (1 dB steps, -16 to +15 dB) to compensate matching-network loss (HopeRF §5.5.4, p. 82; Semtech §3.5.4, p. 86). That offset is not the LoRa -157 constant.

**Verdict:** the wording Hamilton flagged is in both the current chip book and the module book. Using -157 uncalibrated is exactly what those books say will reduce RSSI accuracy. A one-point calibration against a known conducted level is the check they ask for. Nothing in HopeRF or the Adafruit schematics supplies that calibration.

## 5. Module frequency range 862–1020 MHz

**Repo claim.** `RF_COMPLIANCE.md` "RFM95W (SX1276)" table: "Frequency range | 862–1020 MHz (915 MHz variant)".

**What the documents say.**

**[Fact]** 862–1020 MHz is the SX1276 Band 1 *synthesizer* range. Semtech Rev 7 Table 7, p. 14: Band 3 = 137–175 MHz, Band 2 = 410–525 MHz, Band 1 = 862–1020 MHz (SX1279 notes in parentheses are 160 / 480 / 779–960). The product title and Table 1 on p. 1 also say SX1276 is 137–1020 MHz. HopeRF Table 6, p. 13, copies the same 137–175 / 410–525 / 862–1020 MHz synthesizer rows into the *module* book. That is the chip PLL range, not the module's matching.

**[Fact]** HopeRF Table 1, p. 10, "Device Variants and Key Parameters":

| Part | Frequency band |
|---|---|
| RFM95W | 868 / 915 MHz |
| RFM96W / RFM98W | 433 / 470 MHz |
| RFM98W | 169 MHz |

HopeRF §1, p. 9: "The RFM95W covers the higher UHF bands. The RFM96W/98W cover the lower UHF bands." Ordering, p. 122: `RFM95W-915S2` is "RFM95W module at 915MHz band, SMD Package"; `RFM95W-868S2` is the 868 MHz band part. The 433/470/169 MHz parts are RFM96W/98W.

**[Fact]** Adafruit #3231 and #3072 are sold as the 900 MHz LoRa variants, tunable in software around 868 or 915 MHz (product pages and the FeatherWing README). That is not a claim that the matching works across 862–1020 MHz.

**Verdict:** the 862–1020 MHz figure is the chip Band 1 synthesizer range, wrongly labeled as the module range. The part we use is an RFM95W-915, specified by HopeRF as a 915 MHz-band module (with a sibling 868 MHz SKU). How wide the 915 matching actually is, in MHz, is not given as a table in HopeRF V2.0 and would need a bench sweep if someone needs a number.

## 6. Default OCP (100 mA) possibly clipping +17 / +20 dBm

**Repo claim.** `RF_COMPLIANCE.md` already notes that `RegOcp` is not written, that the reset value is 0x2B (100 mA), and that Rev 4 said to set OcpTrim for the highest power. The open question is whether that default clips +17 or +20 dBm on our modules.

**What the documents say.**

**[Fact]** Semtech Rev 7 §3.4.2, p. 83, note under the PA truth table:

> To ensure correct operation at the highest power levels ensure that the current limiter OcpTrim is adjusted to permit delivery of the requisite supply current.

§3.4.3, p. 84, after the RegPaDac 0x87 high-power setting: "The Over Current Protection limit should be adapted to the actual power level, in RegOcp." HopeRF §5.4.3, p. 80, copies that note.

**[Fact]** OCP formula, Semtech Rev 7 Table 37, p. 85 (HopeRF Table 35, p. 81 — same numbers):

| OcpTrim | Imax | Formula |
|---|---|---|
| 0 to 15 | 45 to 120 mA | Imax = 45 + 5×OcpTrim mA |
| 16 to 27 | 130 to 240 mA | Imax = -30 + 10×OcpTrim mA |
| above 27 | 240 mA | 240 mA |

Note on that page (Semtech): "Imax sets a limit on the current drain of the Power Amplifier only, hence the maximum current drain of the SX1276/77/78/79 is equal to Imax + IDDFS." IDDFS typ is 5.8 mA (Table 6, p. 14). HopeRF p. 81 says the same with "IFS" in place of IDDFS.

**[Fact]** Reset value: RegOcp address 0x0B, reset 0x2B. OcpOn (bit 5) defaults to 1 (enabled). OcpTrim (bits 4–0) defaults to 0x0B = 11. Imax = 45 + 5×11 = 100 mA. Semtech Rev 7 register map, p. 109, says "Default Imax = 100mA." HopeRF p. 90 says the same.

**[Fact]** Typ total supply current at +20 dBm on PA_BOOST is 120 mA (item 3). With default Imax = 100 mA, the books' own cap on total current is about 100 + 5.8 = 105.8 mA typ, which is below the 120 mA typ. Typ total current at +17 dBm is 87 mA (Table 6) or 90 mA (LoRa `IDDT_H_L`), which is under that default cap.

**[Fact]** Common drivers, fetched 2026-11-29:

- **RadioHead** `RH_RF95::setTxPower()` (Adafruit/PaulStoffregen `RH_RF95.cpp`, `$Id: RH_RF95.cpp,v 1.27 2020/07/05`) writes `RegPaConfig` (0x09) and `RegPaDac` (0x4D) only. It does not write RegOcp, so the chip reset of 100 mA remains.
- **RadioLib** `SX127x::begin()` / `beginFSK()` call `setCurrentLimit(60)` ([jgromes/RadioLib](https://github.com/jgromes/RadioLib) `src/modules/SX127x/SX127x.cpp`). `setCurrentLimit()` programs RegOcp using the same trim formulae. 60 mA is below both typ +17 and typ +20 dBm currents. The library exposes `setCurrentLimit()` for a later raise; `begin()` itself does not raise it with output power.
- **Semtech LoRaMac-node** board hook `SX1276SetRfTxPower()` in `src/boards/NucleoL073/sx1276mb1mas-board.c` and `sx1276mb1las-board.c` writes `REG_PACONFIG` and `REG_PADAC` only. It does not write RegOcp.

Our own driver, per `RF_COMPLIANCE.md`, also leaves RegOcp at reset pending a bench current check.

**Verdict:** the datasheet arithmetic makes clipping at +20 dBm with the 100 mA default a real possibility, and does not by itself make clipping at +17 dBm likely. Whether *our* modules, at *our* load and supply, are actually limited is a current-and-conducted-power measurement (see Open / needs bench). No document consulted here records that measurement.

## 7. Range and EIRP figures built on items 1 and 2

**Repo claim.** `RF_COMPLIANCE.md` field EIRP of +22.4 dBm, the configuration range column (5–15 km / 3–10 km / 1–5 km), and the 10 km link budget with +28.2 dB margin. `RADIO_TELEMETRY_STATUS.md` "Link Budget Reference" uses field TX power 20 dBm, SX1276 typ sensitivity -120 dBm, and estimated practical ranges of ~2 km LOS on the ground and ~5–8 km to apogee.

**What is datasheet-only, and what is not.**

**[Fact]** These inputs are datasheet typ or max, or are carried from items 1 and 2, not from a conducted measurement of our boards:

- Conducted TX power +20 dBm in the field EIRP table and the 10 km budget — HopeRF/Semtech typ/max on PA_BOOST, not power at the #3231/#3072 connector (item 2). Firmware default is +15 dBm, and +20 dBm is opt-in (`RF_COMPLIANCE.md` "Default (firmware)" and the SET rule in the same file).
- RX sensitivity -123 / -120 / -111 dBm — typ table values under split-path + LnaBoost conditions (item 1). The 10 km budget uses -120 dBm (SF7/BW250 typ) even though the firmware default row is SF7/BW125 (typ -123 dBm).
- The -0.5 dB "Cable/connector loss" line is labeled "Conservative estimate, short pigtail" in `RF_COMPLIANCE.md` itself. No module or board document gives that number.

**[Fact]** Inputs that are *not* SX1276/RFM95 typ figures: VAS XFire Pro +2.9 dBi and TBS Immortal T V2 +2 dBi, taken from those product pages as already noted in `RF_COMPLIANCE.md`; free-space path loss, which is arithmetic at 915 MHz; the 5 dB fade-margin allowance, which that file states as an engineering allowance, not a measurement.

**[Fact]** The range column (5–15 km and neighbors) is labeled "Range (est.)" and is built from the typ sensitivity and the assumed conducted power above. `RADIO_TELEMETRY_STATUS.md` gives different estimated ranges (~2 km ground LOS, ~5–8 km to apogee) from the same typ sensitivity and +20 dBm field-power line.

**Verdict:** the EIRP and range *arithmetic* in those sections is only as good as items 1 and 2 plus the antenna figures. The conducted-power and sensitivity inputs should be labeled datasheet typ/max, not board values, until they are measured. The field budget's use of +20 dBm also disagrees with the firmware default (item 8).

## 8. "Field TX power 20 dBm" vs init +15, with +20 opt-in

**Repo claim.** `RADIO_TELEMETRY_STATUS.md` "Link Budget Reference": "TX power (field) | 20 dBm | RFM95W PA_BOOST". The same file, and `RF_COMPLIANCE.md`, say init / `kDefaultRadioConfig` is +15 dBm, the driver clamps a direct request to +17 dBm, and +20 dBm needs `rfm95w_set_tx_high_power(dev, true)` or `RC_RFM95_ALLOW_20DBM`.

**What the documents say about +20 dBm itself.**

**[Fact]** Enabling +20 dBm, Semtech Rev 7 Table 34, p. 84 (HopeRF Table 32, p. 80): set RegPaDac (0x4D) to 0x87 (default / +17 dBm is 0x84). "High Power settings must be turned off when using PA_LF or PA_HF." PA_HP "permits continuous operation at up to +17 dBm and duty cycled operation at up to +20dBm" (Rev 7 §3.4.2, p. 83; HopeRF p. 79-equivalent in §5.4.2).

**[Fact]** Operating limits at +20 dBm, Semtech Rev 7 Table 35 and Table 36, p. 84 (HopeRF Tables 33–34, p. 80). After the tables:

> The duty cycle of transmission at +20 dBm is limited to 1%, with a maximum VSWR of 3:1 at antenna port, over the standard operating range [-40;+85°C].

Supply at +20 dBm must be 2.4 V to 3.7 V (`VDDop_20dBm`). `RF_COMPLIANCE.md` already cites this limit from Rev 4 §5.4.3 p. 84 Table 35; in Rev 7 the section number is 3.4.3 and the page is still 84. The driver does not enforce the duty or VSWR limit, as that file says.

**[Fact]** Can the boards' supplies deliver it, on paper:

- #3072 learn-guide pinouts, "Power Pins" / Vin: "Make sure it can supply 150mA since the peak radio currents can be kinda high." That 150 mA sentence is a general Vin warning for the RFM69 and RFM9x breakouts on the same page. The RFM9x-specific current bullet on the same guide, and product page #3072, say "~100mA peak during +20dBm transmit." The 150 mA figure in the RFM69 bullet ("50mA (+13 dBm) to 150mA (+20dBm)") is for the RFM69HCW, not the RFM95. The published AP2112K-3.3 (or a substitute "at least 500mA") is rated well above either number.
- #3231 has no onboard LDO. Product #3231 says "~120mA peak during +20dBm transmit." That current comes from the Feather 3.3 V rail. Adafruit Feather RP2350 product page (#6000): "3.3V regulator with 500mA peak current output." The schematic part is `RT9080-3.3` (`U2`). A Richtek RT9080 datasheet was not retrieved in this pass (vendor PDF links redirected or 404); the 500 mA peak figure used here is Adafruit's published rating for this board, not a line from Richtek.

**Verdict:** the status-doc "field TX power 20 dBm" line disagrees with the init default documented in the same tree. The +20 dBm register, duty, VSWR and supply-voltage requirements are in Rev 7 p. 84 and HopeRF p. 80. Both host supplies are documented well above the typ 120 mA radio draw, with the caveat that the Feather 500 mA rail is shared with the RP2350 and the rest of the vehicle. Delivered power at +20 dBm still depends on items 2 and 6.

## Hamilton row 4. Crystal ppm (no measured value filed)

**Repo claim.** No measured crystal offset is filed. Hamilton cited `docs/hardware/HARDWARE.md:352` as naming the test that would measure it.

**What the documents say.**

**[Fact]** In the `/tmp/rcq` checkout (commit dated 2026-11-28), `docs/hardware/HARDWARE.md` line 352 is the STARLIGHT MINI row in the "Market Benchmarks" table. That file does not name a crystal-ppm test. The RFM95W PA section just above (`HARDWARE.md`, "RFM95W / SX1276 PA limits (datasheet, not measured)") is about PA duty, VSWR and current, not the crystal.

**[Fact]** The named desk test is B3 in `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md`: "B3 desk crystal offset (LoRa FEI on both boards, 10-minute soak, firmware hook, no wiring)" (group "1. Runs now," around line 214) and the open-check row "Crystal offset (desk test). Review (Part 1 item 6): pass limits 10 ppm long-term, 1 ppm per minute (211.1-B-4 §3.4.1)" (around line 432). Those pass limits are from the Proximity-1 physical-layer book, not from the SX1276 electrical table. Plan note F-S12 (around line 757): Semtech Table 45 "has no ppm tolerance." Q20 / F-B6 (around line 845–847) repeat that HopeRF Table 43 also has no ppm, and that B3 measures the offset.

**[Fact]** The RFM95W is a 32 MHz crystal part, not a TCXO. HopeRF V2.0 p. 21: the devices "include two timing references, an RC oscillator and a 32 MHz crystal oscillator." The module pinout (Table 2, p. 11) has no XTA/XTB pins; pin 9 is ANT. A host board cannot substitute a TCXO without leaving the module. HopeRF §5.3.1 (p. 77) describes the on-module Pierce oscillator on XTA and XTB, and optionally a TCXO, in chip-level language copied from Semtech §3.3.1 (Rev 7 p. 81).

**[Fact]** Neither crystal table states a ppm for the installed part. Semtech Table 45 "Crystal Specification" (Rev 7 §5.1, p. 116): FXOSC typ 32 MHz, plus RS, C0, CFOOT and CLOAD. Note: "the initial frequency tolerance, temperature stability and aging performance should be chosen in accordance with the target operating temperature range and the receiver bandwidth selected." HopeRF Table 43 (V2.0 §7.1, p. 110) is the same kind of table (FXOSC typ 32 MHz; no ppm row) with the same "should be chosen" note. HopeRF's general description (p. 9) only says sensitivities "can be achieved with a low-cost, low-tolerance, crystal reference." Semtech's general description (Rev 7 p. 8) mentions "a low cost bill of materials with a 20ppm XTAL" as a LoRa-vs-FSK illustration, not as the RFM95W's specified tolerance.

**[Fact]** Adafruit's #3231 and #3072 product pages and the published schematics do not state a crystal tolerance or a TCXO. The boards connect to the module's digital and ANT pins only.

**[Fact]** LoRa tolerated offset, Semtech Table 10 `FERR_L` (Rev 7 p. 21), "between transmitter and receiver, no sensitivity degradation": for SF6 through 12, all bandwidths, "Maximum tolerated frequency offset" is "All BW, +/-25% of BW," and "The tighter limit applies (see below)." The tighter rows are only for SF10 through 12: ±50 ppm (SF12), ±100 ppm (SF11), ±200 ppm (SF10). §4.1.5 (p. 37) repeats that the modem "is intolerant of frequency offsets in the region of +/- 25% of the bandwidth" and that LoRa frequency error indication (FEI) reports the error over that same range. Table 12 notes (p. 25): "for all bandwidths lower than 62.5 kHz, it is advised to use a TCXO as a frequency reference. This is required to meet the frequency error tolerance specifications given in the Electrical Specification."

**[Calc]** At 915 MHz, ±25% of 125 kHz is ±31.25 kHz, which is ±34 ppm of TX-to-RX offset. For 250 kHz it is ±68 ppm; for 62.5 kHz, ±17 ppm; for 10.4 kHz, ±2.8 ppm. The SF10–12 ppm rows are additional caps, and the tighter of the two limits applies.

**[Fact]** FSK has no equivalent ppm table. Semtech §2.1.3.4 (Rev 7 p. 52): for a correct FEI, "The sum of the frequency offset and the 20 dB signal bandwidth must be lower than the base band filter bandwidth," with `BW20dB = 2 × (FDEV + BR/2)`. AFC, if enabled, uses the same condition (`RegAfcBw` may be wider during the AFC phase). Bit-rate accuracy `BRA` is a separate 250 ppm programming bound (Table 7, p. 15), not a crystal spec.

**Verdict:** the paper does not give the RFM95W's installed-crystal ppm, and Adafruit does not either. Semtech does give the LoRa (and FSK filter) offset the *link* must stay inside; whether our two boards do is a measurement, which the plan already named as B3. In this checkout, that test is not at `HARDWARE.md:352`. Until B3 is filed, any claim of a measured ppm is unsupported.

## Hamilton row 6. 6 dB occupied bandwidth borrowed from FCC ID 2AD66-LORA1276-915

**Repo claim.** `standards/RF_COMPLIANCE.md` (around line 33): "LoRa BW500 mode meets this directly. Measured 6 dB BW on an SX1276 module: 0.63–0.713 MHz (Morlab report SZ24010259W01, FCC ID 2AD66-LORA1276-915, Annex A.4 p.33). Our own board is not measured yet (test T5)." The same file (around lines 37 and 60) discusses HopeRF FCC ID 2ASEORFM95C (RFM95C, not RFM95W) and says no FCC ID named RFM95W was found under grantee 2ASEO.

**What the documents say.**

**[Fact]** FCC ID 2AD66-LORA1276-915 is not a HopeRF RFM95W and is not an Adafruit board. The grant, dated 2024-03-28, is to NiceRF Wireless Technology LTD., model LoRa1276-915 (also written LoRa1276-c1-915 in the modular-approval letter), equipment class DTS, 902.5–927.5 MHz, single modular approval ([fccid.io/2AD66-LORA1276-915](https://fccid.io/2AD66-LORA1276-915); NiceRF product page for the same module). The test firm is Shenzhen Morlab Communications Technology Co. Ltd., report SZ24010259W01.

**[Fact]** Annex A.4 of that report (p. 33 of 52) lists 6 dB bandwidth, mode "LoRa," antenna Ant1, NVNT: 0.713 MHz at 902.5 MHz, 0.696 MHz at 914.5 MHz, and 0.63 MHz at 927.5 MHz, limit 0.5 MHz, all Pass. The repo's "0.63–0.713 MHz" range matches those three rows (the middle value, 0.696 MHz, sits inside the range). Section 3.5 (p. 18) is the 15.247(a)(2) procedure (RBW 100 kHz, VBW 300 kHz, peak, max hold), with results deferred to Annex A.4.

**[Fact]** HopeRF's FCC grantee code is 2ASEO (Shenzhen HOPE Microelectronics Co., Ltd). The fccid.io list for 2ASEO, retrieved 2026-11-29, shows 13 FCC IDs. The LoRa-module IDs in that list are 2ASEORFM95C (2019-02-28), 2ASEORFM97C (2019-10-14), 2ASEORFM90C (2019-10-16), plus later LoRa IDs 2ASEO-HPNI01 and 2ASEO-RFM6601. None is named RFM95W.

**[Fact]** FCC ID 2ASEORFM95C is model RFM95C, DTS, a single 915.0 MHz channel, 0.0145 W conducted, single modular approval, grant 2019-02-28 ([fccid.io/2ASEORFM95C](https://fccid.io/2ASEORFM95C)). The NTEK report for that ID (section 7.3) gives a 6 dB bandwidth of 770.9 kHz at 915 MHz, limit ≥500 kHz. That is a different HopeRF model name, a single-channel grant, and still not the RFM95W used on #3231 and #3072.

**[Fact]** No FCC ID was found for Adafruit #3231 (LoRa Radio FeatherWing) or Adafruit #3072 (RFM9x breakout) as an intentional radiator or as a modular grant under an Adafruit grantee code. The published Adafruit schematics are host boards around an RFM95W module; they do not add a second radio IC.

**Verdict:** the citation correctly quotes a real measurement on NiceRF's LoRa1276-915, and the doc already flags T5 as unmeasured. Borrowing that filing as the RFM95W's, or as #3231/#3072's, 6 dB occupied bandwidth is not valid. A HopeRF RFM95C grant exists under 2ASEO, but it is a different model and is not a substitute either. Our 6 dB / 20 dB bandwidth remains T5 (still blocked in the FSK plan, also B8).

## Hamilton row 9. LnaBoost sensitivity gain on #3231 / #3072

**Repo claim.** The driver comments treat `LnaBoostHf=11` as "+3 dB on 868/915 MHz HF port" / "+3 dB sensitivity on 915 MHz HF port," citing "SX1276 datasheet §5.5.3" (`src/drivers/rfm95w.cpp:54-56`, `:129`; `src/drivers/rfm95w.h:33`, "LnaBoostHf +3 dB"). Hamilton asked what Semtech actually says, whether any datasheet quantifies a dB gain, and noted that the '+3 dB' figure is unsourced.

**What the documents say.**

**[Fact]** The driver does set the boost bit at init. `kLnaDefault = 0x23` (`rfm95w.cpp:57`) is LnaGain G1 (`001`) plus `LnaBoostHf=11`. `rfm95w.cpp:129-130` writes that value to RegLna (0x0C) during `rfm95w_init`. The comment at lines 54–56 also says this "Matches ArduPilot AP_Radio default since 2018."

**[Fact]** Semtech Rev 7, RegLna (0x0C), p. 95: `LnaBoostHf` bits 1–0, default 0x00, "00 → Default LNA current," "11 → Boost on, 150% LNA current." `LnaBoostLf` is "00 → Default LNA current" / "Other → Reserved." The same wording appears in the second register map (p. 110) and in HopeRF V2.0 at the matching register tables. None of those entries states a dB figure for LnaBoost.

**[Fact]** The typ sensitivity conditions use LnaBoost, but they are not an on-vs-off delta. LoRa Table 10 HF rows (Rev 7 p. 20) are specified as "highest LNA gain, LnaBoost for Band 1, using split Rx/Tx path." FSK Table 8 Band 1 split-path rows (p. 16) are "Split RF paths, LnaBoost is turned on, the RF switch insertion loss is not accounted for." Receive current is given with LnaBoost off and on (Table 6, p. 14: typ 10.8 mA off / 11.5 mA on, band 1) — a current delta, not a sensitivity delta. RSSI note 2 (p. 87) says the −157 / −164 constants "may vary with the front-end setup … (LnaBoost =1 or 0, …)" and recommends a one-point calibration (already item 4 / Hamilton row 5).

**[Fact]** A search of Rev 7 and HopeRF V2.0 for a "+3 dB" (or other dB) LnaBoost sensitivity gain found none. The "3 dB" figures that do appear are test conditions (wanted signal 3 dB over sensitivity, and so on), or LnaGain steps (G2 is "highest gain – 6 dB"), not LnaBoost. Rev 7 §5.5.3, the section the comment cites, is not the RegLna description in this revision (RegLna is in the register map at p. 95; §5 in Rev 7 is application information). Adafruit's #3231 and #3072 schematics and product pages do not quantify an LnaBoost dB gain; they have no extra LNA of their own.

**Verdict:** LnaBoostHf is a real bit, it does raise LNA current to 150%, and our init turns it on. Calling that "+3 dB sensitivity" is not supported by Semtech Rev 7 or HopeRF V2.0. How many dB, if any, it adds at the #3231/#3072 connector is a bench item (and it sits on top of the shared-vs-split question in Hamilton row 12).

## Hamilton row 10. +20 dBm conditions (RegPaDac, duty, VSWR) in the driver

**Repo claim.** +20 dBm needs RegPaDac 0x87, duty cycle at or below 1%, and VSWR at or below 3:1 (Rev 7 §3.4.3, p. 84). The antenna VSWR and the 1% duty limit are not obviously enforced by the driver. This extends first-pass items 6 and 8 with a file:line read of the driver.

**What the documents say.**

**[Fact]** Rev 7 §3.4.3, p. 84, Table 34: RegPaDac (0x4D) = 0x87 for high power ("Set Pmax to +20dBm for PA_HP"); default / +17 dBm value is 0x84. Table 35: `DC_20dBm` max 1%; `VSWR_20dBm` max 3:1. Table 36: supply 2.4–3.7 V at +20 dBm. The paragraph under the tables: "The duty cycle of transmission at +20 dBm is limited to 1%, with a maximum VSWR of 3:1 at antenna port, over the standard operating range [−40;+85°C]." HopeRF V2.0 §5.4.3 (p. 80) copies the same limits (its Tables 32–34). A note on the same page says the over-current protection limit "should be adapted to the actual power level, in RegOcp."

**[Fact]** The driver writes RegPaDac, then RegPaConfig, in `rfm95w_set_tx_power` at `rfm95w.cpp:394-395`. The bytes come from `rfm95w_plan_tx_power` in `rfm95w.h:249-283`: only an applied value of +20 dBm (`kRfm95TxPowerPeakMaxDbm`) sets `prog.pa_dac = kRfm95PaDacHigh` (0x87) and OutputPower = 15; every other allowed level uses `kRfm95PaDacNormal` (0x84). Constants are at `rfm95w.h:220-221`.

**[Fact]** +20 dBm is gated, not selected by a raw request above +17 dBm. `rfm95w.h:286-289` and `rfm95w.cpp:387-388`: the cap is +17 dBm unless `dev->tx_power_allow_20` is true; 18 and 19 dBm step to +17 dBm; "A request above +17 dBm does not by itself select +20 dBm." The flag is set in `rfm95w_init` from `kRfm95Allow20DbmDefault` (`rfm95w.cpp:173`), which is true only if `RC_RFM95_ALLOW_20DBM` is defined (`rfm95w.h:227-230`). `rfm95w_set_tx_high_power` (`rfm95w.cpp:404-405`, declared `rfm95w.h:297-302`) only writes the flag; the next `rfm95w_set_tx_power` call applies it.

**[Fact]** The driver does not enforce the 1% duty cycle or the 3:1 VSWR. `rfm95w.h:300-301`: "+20 dBm requires the caller to keep duty cycle <= 1% and VSWR <= 3:1 (SX1276 Rev. 4 §5.4.3 p.84 Table 35). This driver does not enforce that." `rfm95w.cpp:66` says the same of the caller. No duty-cycle or VSWR check appears in `rfm95w.cpp` or `rfm95w.h` beyond those comments. (The Rev 4 section numbers in the comments are the Rev 7 §3.4.3 / Table 35 material; the limits match.)

**[Fact]** RegOcp (0x0B) is not written. `rfm95w.cpp:389-391` and `rfm95w.h:293-294`: "TODO: RegOcp (0x0B) is not written. A bench supply-current check comes first." That is first-pass item 6 / Hamilton row 8.

**Verdict:** on paper the driver sets RegPaDac correctly and gates +20 dBm behind an opt-in. It does not enforce duty or VSWR, and it says so. Whether a given contact stays under 1% and whether the antenna is inside 3:1 are not coded and are not measured. VSWR belongs with the conducted-power and match checks already in Open / needs bench.

## Hamilton row 12. Shared vs split RF path for FSK on the RFM95W (Q30)

**Repo claim / open question.** `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` F-S4 (around line 749) quotes Semtech Table 8 `RFS_F_HF` Band 1 typ points for both the split-path + LnaBoost row and the shared-path row, then asks "Which row applies to the RFM95W: Q30." The Q30 row (around line 1020) is still "**open** (Buzz 2026-10-08)."

**What the documents say.**

**[Fact]** The SX1276 chip has separate RF pins. Rev 7 pin list (p. 11): pin 21 RFI_HF (RF input, band 1), pin 22 RFO_HF (RF output, band 1, high-efficiency PA), pin 27 PA_BOOST (optional high-power PA output, all bands). §2.1 / p. 23 and HopeRF p. 21 (same wording): the high-efficiency PAs on RFO_LF / RFO_HF "can be connected directly to their respective RF receiver inputs via a pair of passive components to form a single antenna port high efficiency transceiver. The third PA, connected to the PA_BOOST pin and can deliver up to +20 dBm via a dedicated matching network."

**[Fact]** HopeRF Figure 1 (V2.0 p. 9, "Simplified Block Diagram") and Figure 3 (p. 21) are that chip diagram. They show RFI_HF, RFO_HF, PA_BOOST, RFI_LF and RFO_LF as separate nodes. They do not show a module ANT pin or an RF switch.

**[Fact]** The module itself has one RF pin. HopeRF Table 2 (p. 11): pin 9 ANT, "RF signal output/input." First-pass item 2 already recorded that typ PA_BOOST power, applied to this module, is typ at ANT after the internal matching network, and that #3231 and #3072 wire module ANT straight to the u.FL/SMA footprint (#3072 also to wire pad JP2.1) with no extra matching parts.

**[Fact]** HopeRF §2.4 electrical conditions (p. 13) and Semtech's matching preamble: typ figures are "terminated in a matched 50 Ohm impedance, shared Rx and Tx path matching, unless otherwise specified." Semtech Table 8 (Rev 7 p. 16) then specifies two Band 1 FSK typ sets, both at highest LNA gain, 0.1% BER:

- Shared path ("Direct tie of RFI and RFO pins"): typ −119 / −115 / −105 / −105 / −92 dBm at the 1.2 / 4.8 / 38.4 (FDA 40 kHz) / 38.4 (FDA 20 kHz) / 250 kb/s points.
- Split path, "LnaBoost is turned on, the RF switch insertion loss is not accounted for": typ −123 / −119 / −109 / −109 / −96 dBm at the same points.

HopeRF Table 7 (p. 14) copies those two rows. The split-path numbers are 4 dB better than the shared-path numbers at each of those Band 1 points. LoRa typ rows in both books are given only under "using split Rx/Tx path" (first-pass item 1).

**[Fact]** A published RFM95W module schematic showing either a discrete RF switch or a direct RFI/PA_BOOST tie was not found in HopeRF V2.0, the Adafruit #3231/#3072 Eagle files, or a public FCC internal-photo set for this exact model (there is no RFM95W FCC ID under 2ASEO from which to take photos). Adafruit's boards cannot settle the on-module path: they only connect ANT.

**Verdict:** Q30 stays open on paper. The default typ-table header says shared-path matching; the more optimistic FSK (and all LoRa typ) rows are a split-path chip condition that also ignore switch loss. If the RFM95W is a shared ANT path, the shared Table 8 Band 1 typ row is the one to quote, 4 dB worse than the split + LnaBoost row. Settling it needs a module teardown (whether RFI_HF and PA_BOOST are tied or switched) or a conducted FSK sensitivity comparison against both typ rows.

## Hamilton row 14. Sleep / balloon budgets using chip typ 0.2 µA

**Repo claim.** `standards/RF_COMPLIANCE.md` "Power Budget (HAB / Long-Duration Use)" (around lines 223–236) lists "SX1276 Sleep | ~0.2 µA | idle periods | negligible." The same table's "Total system (sleep, no TX): ~54 mA" is the sum with the RP2350, GPS, IMU, baro and NeoPixel still counted. `docs/HARDWARE_BUDGETS.md` (around line 110) says power figures are "datasheet estimates for planning. Actual measurement is a Stage 16C field test item" and does not itself use the 0.2 µA radio-sleep figure.

**What the documents say.**

**[Fact]** HopeRF Table 5 (V2.0 p. 13) `IDDSL` "Supply current in Sleep mode": typ 0.2 µA, max 1 µA. Semtech Table 6 (Rev 7 p. 14) is the same typ and max. Those are chip/module typ figures at the stated conditions (3.3 V, 25 °C), not a measurement of #3231 or #3072, and they do not include host-board parts.

**[Fact]** #3231 has no regulator and no LED. The published schematic's added parts on the radio supply are C1 (10 µF) and two 100 kΩ pull-ups: R1 on CS and R2 on RST, both to 3.3 V (module VDD is the Feather 3.3 V net). Those pull-ups draw current only if CS or RST is held low. First-pass item 3 already noted that #3231 adds no regulator.

**[Fact]** #3072 board-level paths that remain powered in radio sleep, from the published schematic: U3 = AP2112K-3.3, with EN pulled up to Vin by R1 (100 kΩ), so the LDO is on whenever Vin is present unless EN is driven low at header JP3.3; U2 = 74HC4050D, VCC on the 3.3 V rail; R2 and R3 are 100 kΩ pull-ups from CS and RST (Vin-side) to Vin. There is no LED. First-pass item 3 already recorded AP2112 typ quiescent current 55 µA, max 80 µA, at no load (Diodes DS39724 Rev. 2-2, "AP2112-3.3 Electrical Characteristics").

**[Fact]** Nexperia 74HC4050, Rev. 6 (12 March 2023), Table 6, `ICC` supply current, conditions `VI = VCC or GND`, `IO = 0 A`, `VCC = 6.0 V`: max 2.0 µA at 25 °C, max 20 µA over −40 to +85 °C, max 40 µA over −40 to +125 °C. No typical value is given. (TI CD74HC4050 is the same max 2 / 20 / 40 µA set, also with no typ.)

**Verdict:** "~0.2 µA" is the chip/module typ sleep current, not a board measurement, and it omits #3072's LDO (typ 55 µA) and level shifter (max 2 µA at 25 °C). On #3231, board adders are essentially the two 100 kΩ pull-ups, which are zero when CS and RST are high. The error is large compared with 0.2 µA and small compared with the HAB table's ~54 mA "sleep, no TX" total, which is dominated by the MCU and GPS. A board-level sleep-current measurement at the Feather 3.3 V rail (#3231) and at #3072 Vin is the same check already listed as Open item 2; it should be recorded separately from typ `IDDSL`.

## Errata note (2019-07-02)

**[Fact]** The Semtech SX1276 product page lists "SX1276-7-8 Errata Note" with release date 2019-07-02, next to the Rev 7 datasheet (2020-05-26).

**[Fact]** The errata PDF itself could not be opened from this environment. The Salesforce document URL returned an HTML login page, not a PDF, so no erratum text is quoted here.

**[Fact]** What Rev 7 itself points at: the LoRa register map marks `RegIfFreq2` / `RegIfFreq1` (0x2F / 0x30) and `HighBWOptimize1` / `HighBWOptimize2` with "See errata note" / "Optimization for 500 kHz bandwidth. See errata note" (Rev 7, high-frequency additional registers, around p. 107 in the book). Those pointers matter for 500 kHz LoRa operation (the SF6/BW500 typ-sensitivity row in item 1 and 7) and for IF-frequency programming. They do not change the typ current, typ HF sensitivity at 125/250 kHz, OCP formula, -157 constant, +20 dBm duty limit, or module band listing in items 2–6 and 8.

Until the errata PDF is in the tree beside Rev 7, I cannot list any other erratum as relevant or not. The next pass should drop the official PDF into `docs/hardware/datasheets/` and check it against the 500 kHz typ row.

## Open / needs bench

Each item below is something the module and board documents do not settle. The check is the measurement that would.

1. **Conducted power at the connector vs programmed dBm** (items 2, 6, 7, 8). Cable the #3231 and #3072 antenna port through calibrated attenuators into a power meter or a spectrum analyzer that can take the level (the tinySA path already noted in the room: about 30–40 dB in line). Sweep 2, 15, 17 dBm, and +20 dBm with PaDac 0x87. Repeat with RegOcp at reset (100 mA) and with OcpTrim raised to at least the typ 120 mA + IDDFS (Semtech's "adapt OcpTrim" note). If +20 dBm rises only after the OCP raise, the default 100 mA was clipping.
2. **Supply current at the board pin vs typ tables** (items 3, 6, 8). Measure at the Feather 3.3 V rail (#3231) and at #3072 Vin, in sleep, standby, RX, and TX at 15/17/20 dBm. Compare to HopeRF Table 5 / Table 9 typ. On #3072, also record Vin (3.3 V vs 5 V) and the LDO output, to see whether a 3.3 V Vin holds 2.4–3.7 V at the module during +20 dBm TX.
3. **Sensitivity at the connector** (items 1, 7). Conducted PER (packet-error rate) vs level at SF7/BW125 and SF7/BW250 (and SF6/BW500 if that profile is still in the doc), into the module ANT path at the board connector. Compare to HopeRF/Semtech typ. This is also the natural one-point RSSI calibration: a known conducted level vs the reported `-157 + Rssi` value (item 4).
4. **915 MHz matching width** (item 5). If a frequency range is going to be stated for *our* module, sweep conducted power and RX sensitivity across 902–928 MHz (and only beyond that if someone wants to defend a number wider than the ISM band). Do not keep 862–1020 MHz as the module range.
5. **Shared-rail headroom on the vehicle** (item 8). +20 dBm typ 120 mA plus the RP2350 and the rest of the Feather rail, against Adafruit's 500 mA peak 3.3 V rating. A peak-current capture during a +20 dBm packet with the flight load running would settle it.
6. **Crystal offset, B3** (Hamilton row 4). LoRa FEI on both boards, 10-minute soak, as already named in the FSK pivot plan. File the measured ppm (and the 1-minute stability if the Prox-1 211.1-B-4 §3.4.1 limits are still the pass criteria). This also bounds whether BW125 LoRa and narrow FSK stay inside Semtech's offset limits without a TCXO.
7. **6 dB / 20 dB bandwidth on our boards, T5 / B8** (Hamilton row 6). Do not keep the NiceRF 2AD66-LORA1276-915 figures as ours. A conducted measurement on #3231 and #3072 at the bandwidths we actually use is the substitute.
8. **LnaBoost on vs off at the connector** (Hamilton row 9). Conducted sensitivity with `LnaBoostHf=11` and with the default `00`, at SF7/BW125 (and one FSK Table 8 point if the FSK path is in play). That gives the missing dB figure, if any, on our hardware.
9. **Shared vs split path, Q30** (Hamilton row 12). Either inspect the module RF path (whether RFI_HF and PA_BOOST are tied or switched) or compare conducted FSK sensitivity at a Table 8 Band 1 point to the shared typ row vs the split + LnaBoost typ row. The 4 dB gap between those typ rows is large enough that a careful conducted test can tell them apart.
10. **Board-level radio sleep current** (Hamilton row 14). Same current-meter setup as Open item 2, but record sleep at the board pin with the radio in Sleep, separately from typ `IDDSL` 0.2 µA. On #3072, expect the AP2112 typ 55 µA to dominate the radio-side remainder; on #3231, expect little above the module.

None of those checks is a wording fix. Hamilton's plan to correct citations and labels in a docs pass, and to leave behavior (OCP, RSSI calibration, legal-settings gate, duty/VSWR at +20 dBm) to a later bench path, matches what the documents support.
