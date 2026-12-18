# RF Compliance Reference

**Status:** Active — check on every radio code change
**Last Updated:** 2026-12-17 (Stage 2b–5 update: `sx1276_*` driver enforces `RegOcp = 0x31`, `+20 dBm` `100 ms`/`1%` cooldown, `PIO2 SM3` RF kill, and Part 15 FSK `<= 2 dBm` guard; not legal advice)
**Applies to:** `src/drivers/sx1276_{regs.h,core.cpp,lora.cpp,fsk.cpp,pio_dma.cpp}`, `pio/rf_tx_kill.pio`, `src/active_objects/ao_radio*.cpp`, telemetry service, any code touching radio TX/RX parameters (`rfm95w` retired)

---

## Regulatory Framework

### FCC Part 15.247 (US — Primary)

RocketChip operates in the **902–928 MHz ISM band** under FCC Part 15.247, which governs spread spectrum and digital modulation systems. Key provisions:

| Parameter | Limit | Source |
|-----------|-------|--------|
| Max peak conducted output power | **+30 dBm (1 W)** | 47 CFR 15.247(b)(3) |
| Max antenna gain before power backoff | **6 dBi** | 47 CFR 15.247(b)(4) |
| Max EIRP (at 6 dBi antenna) | **+36 dBm (4 W)** | Derived: 30 + 6 |
| Antenna gain > 6 dBi | Reduce TX power 1 dB per 1 dB excess | 47 CFR 15.247(b)(4) |
| Min 6 dB bandwidth (digital modulation) | **500 kHz** | 47 CFR 15.247(a)(2) |
| Max PSD in any 3 kHz band | **+8 dBm** | 47 CFR 15.247(e) |
| Spurious emissions | **30 dB below fundamental peak** | 47 CFR 15.247(d) |
| Duty cycle | **No FCC limit** | Not specified in 15.247 |
| Frequency range | **902.0–928.0 MHz** | 47 CFR 15.247(a) |

### LoRa CSS Classification Under FCC

LoRa uses Chirp Spread Spectrum (CSS), which is neither classical DSSS nor FHSS. The FCC classifies LoRa under **digital modulation techniques** per 47 CFR 15.247(a)(2), not as DSSS or FHSS.

**Bandwidth implications for digital modulation mode:**
- The regulation requires a minimum **6 dB bandwidth of 500 kHz**
- LoRa BW500 mode meets this directly. Measured 6 dB BW on an SX1276 module: 0.63–0.713 MHz (Morlab report SZ24010259W01, FCC ID 2AD66-LORA1276-915, Annex A.4 p.33). Our own board is not measured yet (test T5).
- LoRa BW125 and BW250 modes have 6 dB bandwidth **below** 500 kHz
- BW125/BW250 qualify under the **FHSS provisions** of 15.247(a)(1) when using frequency hopping, OR can be certified under alternate provisions depending on module FCC grant

**In practice:** no grant was found that covers LoRa operation at all standard bandwidths. The only HopeRF RFM95-family grant found is FCC ID 2ASEORFM95C (RFM95C, not RFM95W): DTS, 915.0 MHz, 0.0145 W (11.6 dBm) conducted, single modular approval, grant date 2019-02-28 (fccid.io mirror, not fcc.gov). No FCC ID named RFM95W was found under grantee 2ASEO (`starcom/docs/research/rc-utility-2026-10-07/goddard-g1-g4-g6.md` G1-5). The host product inherits the module's certification when operating within the module's rated parameters. See Module Certification section below.

### Duty Cycle

FCC Part 15.247 imposes **no duty cycle limit** for the 902–928 MHz band. This is a US-specific advantage — ETSI (Europe) limits duty cycle to 1% or 10% depending on sub-band.

Our self-imposed duty cycle limits are engineering constraints, not regulatory:
- **70% soft cap** — above this, thermal and battery concerns dominate
- **51% at 10 Hz CCSDS** — comfortable margin
- **~90% at 10 Hz MAVLink** — exceeds soft cap, auto-drops to 5 Hz (45%)

---

## Module Certification

### RFM95W (SX1276)

The RFM95W is manufactured by HopeRF (Shenzhen HOPE Microelectronics Co., Ltd) and contains the Semtech SX1276 LoRa transceiver IC.

| Parameter | Value |
|-----------|-------|
| Manufacturer | HopeRF (HOPE Microelectronics) |
| FCC Grantee Code | 2ASEO |
| FCC ID | 2ASEORFM95C (RFM95C variant) |
| Chipset | Semtech SX1276 |
| Frequency range | 862–1020 MHz (915 MHz variant) |
| Max TX power (PA_BOOST) | +20 dBm |
| Modulation | LoRa CSS, FSK, OOK |
| Integration | Adafruit LoRa Radio FeatherWing #3231 / Breakout #3072 |

**Module certification benefit:** When the RFM95W is used as a pre-certified module and operated within its rated parameters (frequency, power, modulation), the host product (RocketChip) does **not** require separate FCC intentional radiator certification. The host product must:
1. Not modify the module's antenna interface
2. Operate within the module's certified power and frequency limits
3. Include the module's FCC ID in user-facing documentation
4. Meet unintentional radiator limits for the host board (Part 15 Subpart B)

Reference: FCC KDB 996369 — Module Certification requirements under 47 CFR 15.212.

---

## RocketChip Radio Configurations

### Default (firmware): FSK `2..256 ksym/s` Continuous Primary (`<= +2 dBm` Part 15 Guard) + LoRa Fallback (`SF7 / BW250 / BW125`)

- **Primary (FSK Continuous Bitstream, Stages 1–4):** `sx1276_fsk` + `PIO1` DMA operates `8` CCSDS rates (`2..256 ksym/s`, `2048 B` V-3 / `2055 B` PLTU max). **Hard Part 15 regulatory lock (`§15.249` / `kErrRegulatoryLocked`):** `sx1276_core` / config validation caps narrowband FSK at **`+2 dBm` conducted** until post-FSK Part 97 amateur license unlock is added (`OD-2`). Even `+2 dBm` + `+2.9 dBi` antenna slightly exceeds `-1.25 dBm` EIRP unless paired with short attenuator/whip loss — bench/desk only for unlicensed FSK unless attenuated (`OD-2`: unlicensed field `L3` uses `LoRa BW500` DTS at `+17 dBm`, while `+17 dBm` FSK awaits Part 97).
- **LoRa Fallback (`sx1276_lora`, `248 B` V-3 / `255 B` PLTU max):** Default fallback `radio_config_table` row uses `BW125 / SF7 / CR 4/5 / 915 MHz` (`BW250` and `BW500` DTS are runtime profiles). Boot TX power is `+2 dBm`.
- **TX Power Rules (`sx1276_core.cpp`, `PA_BOOST`):**
  - Requests `< +2 dBm` clamp up to `+2 dBm` (chip `PA_BOOST` minimum); continuous cap is `+17 dBm` (`RegPaDac = 0x84`).
  - `+20 dBm` (`RegPaDac = 0x87`, `OutputPower = 15`) requires `sx1276_set_tx_high_power(dev, true)` or `RC_RFM95_ALLOW_20DBM`, and `18`/`19 dBm` are rejected (`CmdAckResult::kDenied`, reason `1/2/3`).
  - **`RegOcp = 0x31` (`140 mA`) IS written** in `sx1276_core.cpp` (replacing the `0x2B` `100 mA` reset default; Rev. 4 §5.4.2 p.83, p.109).
  - **+20 dBm Burst & Cooldown Enforced in Driver:** `sx1276_core.cpp` caps any `+20 dBm` TX burst at `100 ms` (`PIO2 SM3` hard kill + timer) and enforces a `99x` off-time (`<= 1%` duty cycle, returning `kErrDutyCycleLimit`; Rev. 4 §5.4.3 p.84 Table 35). **Unmeasured:** actual antenna VSWR (`<= 3:1` spec), conducted RF power, and module thermal margin on `#3231`/`#3072` remain unmeasured on bench RF test equipment.

| Parameter (LoRa Fallback Defaults) | Value | Notes |
|-----------|-------|-------|
| Spreading Factor | SF7 | Fallback LoRa profile |
| Bandwidth | 125 kHz (default) / 250 kHz / 500 kHz | `BW125` and `BW250` have `< 500 kHz` 6 dB BW (`D-8` reconciled: not standalone `§15.247(a)(2)` DTS without FHSS; `BW500` meets `>= 500 kHz`) |
| Coding Rate | 4/5 | Minimum redundancy |
| Frequency | 915.0 MHz | US 902–928 MHz band |
| TX Power | `2 dBm` boot (`2–17 dBm`, `+20 dBm` opt-in; FSK locked `<= 2 dBm`) | `18`/`19 dBm` rejected; FSK `> 2 dBm` rejected (`kErrRegulatoryLocked`) |
| Preamble / Sync / CRC | 8 symbols / `0x12` / CRC-16 | LoRa fallback framing only (FSK uses `0xFAF320` ASM + CRC-32) |

### EIRP Calculation (Field Configuration)

| Component | Value | Notes |
|-----------|-------|-------|
| TX conducted power | +20 dBm | PA_BOOST max |
| TX antenna gain | +2.9 dBi | VAS XFire Pro (omnidirectional) |
| Cable/connector loss | -0.5 dB | Conservative estimate, short pigtail |
| **EIRP** | **+22.4 dBm** | Well under +36 dBm limit |

**Compliance:** EIRP of +22.4 dBm is **13.6 dB below** the FCC limit of +36 dBm. No power backoff required.

### EIRP Calculation (Bench Configuration)

| Component | Value | Notes |
|-----------|-------|-------|
| TX conducted power | +5 dBm | IVP-57 bench testing |
| TX antenna gain | +2.9 dBi | VAS XFire Pro |
| Cable/connector loss | -0.5 dB | |
| **EIRP** | **+7.4 dBm** | |

### Alternative Configurations (Available via Mission Profile)

| Config | Use Case | Airtime (54B) | Max Rate | Sensitivity | Range (est.) |
|--------|----------|---------------|----------|-------------|-------------|
| SF7/BW125/CR4-5 | **Firmware default** | ~103 ms | 5 Hz max | -123 dBm | 5–15 km |
| SF7/BW250/CR4-5 | Higher rate profile | ~51 ms | 10 Hz | -120 dBm | 3–10 km |
| SF6/BW500/CR4-5 | High rate / short range | ~14 ms | 50 Hz theoretical | -111 dBm | 1–5 km |

BW125 does not meet the 500 kHz digital modulation bandwidth requirement on its own. No grant was found that covers it (see "In practice" above). BW250 is borderline. BW500 clearly meets the 500 kHz threshold.

---

## Link Budget (Field, Default Config)

### Free Space Path Loss (FSPL) at 915 MHz

FSPL(dB) = 20·log10(d_m) + 20·log10(f_Hz) - 147.55

| Distance | FSPL | Notes |
|----------|------|-------|
| 100 m | 71.7 dB | Bench/close range |
| 500 m | 85.7 dB | Typical field test |
| 1 km | 91.7 dB | Model rocket apogee (low-mid power) |
| 5 km | 105.7 dB | High-power rocket |
| 10 km | 111.7 dB | HAB / extreme range |

### Full Link Budget at 10 km

| Parameter | Value |
|-----------|-------|
| TX power | +20 dBm |
| TX antenna gain (VAS XFire Pro) | +2.9 dBi |
| RX antenna gain (TBS Immortal T V2) | +2 dBi |
| FSPL at 10 km / 915 MHz | -111.7 dB |
| Fade margin (tumble + polarization) | -5 dB |
| **Received power** | **-91.8 dBm** |
| RX sensitivity (SF7/BW250) | -120 dBm |
| **Link margin** | **+28.2 dB** |

### Link Margin vs Distance

| Distance | Received Power | Margin | Status |
|----------|---------------|--------|--------|
| 100 m | -51.8 dBm | +68.2 dB | Excellent |
| 500 m | -65.8 dBm | +54.2 dB | Excellent |
| 1 km | -71.8 dBm | +48.2 dB | Excellent |
| 5 km | -85.8 dBm | +34.2 dB | Good |
| 10 km | -91.8 dBm | +28.2 dB | Adequate |
| 20 km | -97.8 dBm | +22.2 dB | Marginal |

**Antenna assumptions:**
- TX: VAS XFire Pro (2.9 dBi on the product page, vertical omni, U.FL per https://www.team-blacksheep.com/products/prod:vas_915mhz_xfp_u)
- RX: TBS Immortal T V2 (2 dBi on the TBS product page, omni, SMA) — using 2 dBi for calculations
- VAS XFire Pro pattern: the VAS product page (https://videoaerialsystems.com/products/xfire-pro-antenna) shows one 915 MHz pattern plot. It looks like a simulation, and it is not labeled as a measurement. It shows 2.4 to 2.9 dBic in the horizontal plane and −6.6 to 2.9 dBic in the vertical plane. No measured pattern was found.
- TBS Immortal T V2 pattern: no published pattern was found.

**Fade margin:** 5 dB accounts for rocket tumble (random polarization alignment), multipath from ground reflection, and atmospheric absorption (negligible at 915 MHz for <20 km).

---

## Airtime Reference

LoRa airtime for explicit header mode, CR 4/5, CRC enabled, 8-symbol preamble:

### BW250 (Default)

| Payload | SF6 | SF7 | SF8 | SF9 |
|---------|-----|-----|-----|-----|
| 16 B | 5.6 ms | 12.5 ms | 25.1 ms | 46.1 ms |
| 32 B | 7.7 ms | 17.7 ms | 30.2 ms | 56.3 ms |
| 54 B | 10.5 ms | 25.1 ms | 40.4 ms | 76.8 ms |
| 64 B | 11.3 ms | 27.6 ms | 45.6 ms | 87.0 ms |
| 105 B | 16.1 ms | 40.4 ms | 66.0 ms | 128.0 ms |
| 128 B | 18.2 ms | 45.6 ms | 76.8 ms | 148.5 ms |

### BW125 (Long Range Alternative)

| Payload | SF7 | SF8 | SF9 |
|---------|-----|-----|-----|
| 54 B | 51.5 ms | 82.4 ms | 154.6 ms |
| 105 B | 82.4 ms | 133.1 ms | 256.0 ms |

### Duty Cycle at Various Rates (BW250, SF7, 54B CCSDS)

| TX Rate | Airtime/s | Duty Cycle | Status |
|---------|-----------|------------|--------|
| 2 Hz | 50.2 ms | 5.0% | Idle/ground |
| 5 Hz | 125.5 ms | 12.6% | Reduced rate |
| 10 Hz | 251.0 ms | 25.1% | Default flight |

*Note: Plan estimates used ~51ms per packet. Refined calculation using Semtech LoRa modem calculator shows ~25ms at BW250/SF7 for 54B. Field measurement at IVP-59 Budget Checkpoint #2 will provide ground truth.*

---

## Power Budget (HAB / Long-Duration Use)

For high-altitude balloon and extended missions where battery life matters:

| Component | Active Current | Duty | Avg Current |
|-----------|---------------|------|-------------|
| SX1276 TX @ 20 dBm | ~120 mA | 25% (10 Hz) | 30 mA |
| SX1276 TX @ 20 dBm | ~120 mA | 5% (2 Hz) | 6 mA |
| SX1276 RX | ~12 mA | varies | ~2 mA (at 2 Hz with RX window) |
| SX1276 Sleep (chip only; `#3072` LDO/buffer ~57 µA) | ~0.2 µA (datasheet) | idle periods | negligible for chip; board quiescent dominated by `#3072` AP2112K-3.3 (~55 µA) + 74HC4050 (~2 µA) |
| RP2350 active | ~15–25 mA | 100% | 20 mA |
| ICM-20948 | ~3 mA | 100% | 3 mA |
| PA1010D GPS | ~25 mA | 100% | 25 mA |
| DPS310 baro | ~0.5 mA | 100% | 0.5 mA |
| NeoPixel | ~5–8 mA | varies | 5 mA |

**Total system (flight, 10 Hz TX):** ~84 mA
**Total system (ground, 2 Hz TX):** ~62 mA
**Total system (sleep, no TX):** ~54 mA

With a 2000 mAh LiPo:
- Flight mode: ~24 hours (dominated by GPS + MCU, not radio)
- Ground/idle: ~32 hours
- HAB endurance at 2 Hz: ~32 hours

Radio TX is NOT the dominant power consumer. GPS and MCU together draw ~45 mA continuously. For HAB endurance optimization, GPS duty cycling (1 Hz fixes with sleep between) would save more than reducing TX rate.

---

### Link Budget Caveats (2026-11-29 Audit)
- All link-budget, range (`3–10 km`, `5–15 km`, `+28.2 dB` margin), and LoRa airtime numbers above are **calculated estimates from datasheet specs** (unmeasured in the field). Stage 3 FSK bench soak (`64k/32k` at `2 dBm`, `300 s`, `2026-12-17_fsk-stage3-acceptance.md`) measured `514.7 us/B` TX throughput (`25.14%` duty) vs LoRa `1257.4 us/B` (`59.05%` duty). Outdoor `T1` range walk & `T9` RHCP antenna roll remain open for field day.
- `ModemConfig` LoRa `BW125` and `BW250` do not meet `47 CFR §15.247(a)(2)` `>= 500 kHz` on their own without FHSS (`D-8`); `LoRa BW500` covers `§15.247(a)(2)` (`T5` spectrum-analyzer 6 dB OBW parked at `B8`).

---

## Compliance Checklist

**Run this checklist on every PR that modifies radio-related code:**

### Frequency
- [x] Operating frequency within 902.0–928.0 MHz (`sx1276_core` / config validator)
- [ ] Unlicensed Part 15 outdoor field tests limited to `LoRa BW500` DTS (or Part 97 once licensed)

### Power & Safety
- [x] TX power is `2–17 dBm`, or `+20 dBm` opt-in (`sx1276_set_tx_high_power` / `RC_RFM95_ALLOW_20DBM`), `18/19 dBm` rejected; FSK locked `<= 2 dBm` until Part 97
- [x] `+20 dBm` `100 ms` burst & `1%` (`99x`) duty-cycle cooldown enforced in `sx1276_core.cpp` + `PIO2 SM3` CPU-independent `NRESET` kill (`pio/rf_tx_kill.pio`)
- [x] `RegOcp = 0x31` (`140 mA`) configured in `sx1276_core.cpp` (bench ammeter current & VSWR `<= 3:1` check still open)
- [x] EIRP = TX power + antenna gain - losses <= `+36 dBm` (at `+20 dBm` PA + `+2.9 dBi` antenna)
- [x] If antenna gain > 6 dBi: TX power reduced by (gain - 6) dB

### Bandwidth & Modulation
- [x] LoRa fallback BW setting is one of `125, 250, 500 kHz`; FSK catalog validated against `DS Table 7` (`tools/fsk_catalog/gen_fsk_catalog.py`)
- [ ] `T5` 6 dB OBW spectrum analyzer measurement (parked `B8`; no analyzer available)

### Spurious Emissions & Module Integration
- [ ] Conducted power, spurious emissions, and module RF trace/antenna VSWR not bench-measured yet
- [x] Operating unmodified Adafruit `#3231` / `#3072` hardware within Rev. 4 register envelope
- [ ] FCC ID (`2ASEORFM95C`) referenced in product documentation (note `#3231` carries HopeRF RFM95W variant vs RFM95C grant)

---

## Regulatory Notes for Non-US Operation

| Region | Regulation | Band | Key Differences |
|--------|-----------|------|-----------------|
| US | FCC Part 15.247 | 902–928 MHz | No duty cycle limit, 1 W max |
| EU | ETSI EN 300 220 | 863–870 MHz | **1% or 10% duty cycle**, 25 mW (14 dBm) default |
| AU | ACMA | 915–928 MHz | Similar to FCC, 1 W max |
| JP | ARIB STD-T108 | 920–928 MHz | 20 mW max, listen-before-talk |

**RocketChip ships US-only initially.** EU/JP compliance requires Mission Profile changes (frequency, power, duty cycle enforcement). The telemetry service rate management provides the infrastructure for duty cycle enforcement when needed.

---

## References

- [47 CFR 15.247 — eCFR](https://www.ecfr.gov/current/title-47/chapter-I/subchapter-A/part-15/subpart-C/subject-group-ECFR2f2e5828339709e/section-15.247) — Primary regulation text
- [FCC KDB 996369 — Module Certification](https://apps.fcc.gov/oetcf/kdb/forms/FTSSearchResultPage.cfm?switch=P&id=44637) — Module integration requirements
- [Sunfire LoRa FCC Certification Guide](https://www.sunfiretesting.com/LoRa-FCC-Certification-Guide/) — Practical LoRa certification walkthrough
- [Semtech AN1200.22 — LoRa Modulation Basics](https://www.frugalprototype.com/wp-content/uploads/2016/08/an1200.22.pdf) — CSS modulation theory
- [Mouser AN120062 — FCC Pre-Compliance for LoRaWAN](https://www.mouser.com/pdfDocs/AN120062_BestPracticesforFCC_Rev_1_0_FINAL.pdf) — Test methodology
- [DigiKey — Unlicensed 915 MHz Band](https://www.digikey.com/en/articles/unlicensed-915-mhz-band-fits-many-applications-and-allows-higher-transmit-power) — Overview of ISM band regulations
- [Raveon AN203 — FCC Part 15 ISM Regulations](https://raveon.com/wp-content/uploads/2019/05/AN203FCC-ISM.pdf) — Practical regulatory guide
- SX1276 datasheet Rev. 4, March 2015 (`docs/hardware/datasheets/SX1276-datasheet.pdf`). An older cite named Semtech DS_SX1276-7-8-9_W_APP_V7. That name does not match the PDF in this repo.
- RFM95W Datasheet (HopeRF) — Module specifications
