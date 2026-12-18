# FSK Continuous Bitstream & Proximity-1 PICS Overhaul Plan

- **Date:** 2026-12-16
- **Author:** Gemini (Antigravity)
- **Baseline commit:** `main` at `592852ff` (promoted to `docs/plans/active/` on `main` after `7e6aedd7`)
- **Scope:** Approved active overhaul plan superseding `docs/plans/historical/FSK_PIVOT_PLAN_2026-10-08.md` and `docs/plans/historical/FSK_PIVOT_PLAN_ADDENDUM_2026-11-25.md`.
- **File status:** **Completed & Archived (`2026-12-17`).** Stages 0–5 and Track P complete on `main` (`774666ad..47011a8a`); outdoor `T1`/`T9` RHCP range walk and Teensy 4 wire `DCLK` capture were bumped off the plan to [`AGENT_WHITEBOARD.md`](../../../AGENT_WHITEBOARD.md) by owner decision (`2026-12-17`). Cross-agent reviews (`Review 1: Claude Opus` and `Review 2: Grok 4.7`) are preserved verbatim in `## 8. Cross-Agent Reviews` (source briefings in `docs/reports/2026-12-16_fsk-bitstream-pics-plan-review1-briefing.md` and `docs/reports/2026-12-16_fsk-bitstream-pics-plan-review2-briefing.md`) and closed in `## 9. Review Disposition Table`.
- **Standing rule (`docs/plans/README.md`):** Code, CMake, and scripts must never read from `docs/plans/` or `docs/reports/`. Live codegen inputs, lookup tables, and specs live beside their owning tool under `tools/` (for example `tools/stars_radio/spec/` and `tools/fsk_catalog/spec/`) or in `starcom/standards/`.

Labels: **[F]** fact (read from repository code, CCSDS Blue Book, datasheet, or bench record). **[I]** inference (engineering reasoning, unmeasured or unverified).

---

## 1. Purpose and End Goals

### 1.1 Continuous CCSDS `211.2-B-3` Bitstream Bearer (`PIO1` + DMA)
- **[F]** `CCSDS 211.2-B-3` (`§3.1`, `§3.3.2–3.3.5`, `§3.5.3`, `§3.5.5`) specifies one continuous, constant-rate (`R_cs`) channel-symbol stream per half-duplex transmission turn (`S51 -> S50 -> S58`, while `TRANSMIT = on`):
  1. `S51` (`MODULATION = off`, `Carrier_Only_Duration`): unmodulated carrier (`211.0-B-6 §6.2.4.3`, `211.1-B-4 Table 3-2`).
  2. `S51` (`MODULATION = on`, `Acquisition_Idle_Duration`): repeated `32-bit` PN Idle sequence `0x352EF853` (`211.2-B-3 §3.3.2.2`, `§3.3.3.2.2`).
  3. `S50` (`Send_Duration`): back-to-back `211.2-B-3` PLTUs (`0xFAF320` ASM + Version-3 Transfer Frame up to `2048 B` + `CRC-32`; `2055 B` max PLTU) with `0x352EF853` Idle bits filling every gap when no PLTU is available (`§3.3.4.1`, `§3.5.3`).
  4. `S58` (`Tail_Idle_Duration`): `0x352EF853` Idle bits flushing the receiver before `TRANSMIT` turns `off` (`§3.3.5`).
- **[F]** Switching to SX1276 FSK Continuous Mode (`RegPacketConfig2` `0x31` bit `6` `DataMode = 0`) clocked over the already-wired `DIO1 (DCLK)` and `DIO2 (DATA)` pins via `PIO1` + RP2350 DMA removes discrete per-frame RF packets, removes chip packet headers/CRCs, enables real `0x352EF853` Idle radiation, exposes the ASM trailing-edge bit clock for book time tags (`§3.5.6 b`, `§3.6.8 b`), and supports full `2048 B` V-3 frames (`2055 B` PLTUs).

### 1.2 Maximum Feasible CCSDS Compliance (Blue, Supporting, and Green Books)
- **[F]** Consulting Blue Books first closes ~35 open Mandatory (`M`) and high-value Optional (`O`) PICS gaps across `211.2-B-3`, `211.1-B-4`, and `211.0-B-6` recorded in `starcom/docs/CONFORMANCE.md`. We also draw on non-Proximity-1 Blue Books (`133.0-B-2`, `301.0-B-4`, `131.0-B-6`, `231.0-B-4`, `660.0-B-2`) and CCSDS Green Books (`210.0-G-2` Proximity-1 Rationale, Architecture, and Scenarios; `130.0-G-4`; `870.0-G-1`) for worked solutions and cross-stack compliance beyond Proximity-1 mandatory PICS alone.
- **[F]** **`211.1-B-4 §3.3.4` (`PICS 4 (M): RHCP Polarization`) is independent of Bi-Phase-L PM and can be closed cleanly:** On-hand `915 MHz` RHCP antennas (`0.3` / `B6` / `B7`) close `PICS 4 (M)` for outdoor/flight operation (and eliminate linear cross-polarization roll nulls during `T9`); linear whips stay desk-only. Only **`PD1`** (`902–928 MHz` ISM vs `435–450 / 390–405 MHz`) and **`PD3`** (NRZ FSK/GFSK vs residual-carrier Bi-Phase-L PM, including `N5` whole `§3.4`) remain irreducible RF hardware exceptions.

### 1.3 Clean-Slate `sx1276` Driver & `JPL STARS` / Offline Codegen
- **[F]** `src/drivers/rfm95w.{h,cpp}` (`1,001` LOC) and `src/active_objects/ao_radio.{h,cpp}` (`1,082` LOC) retain Stage-7 RadioHead patterns: `kMaxPayload = 128 B` (`uint8_t`), blocking `sleep_ms(10)` calls, `100 Hz` polling assumptions, and no `915 MHz` `RegImageCal` (`SX1276-datasheet.pdf` Rev. 4 `§4.2.3.8 p.53`).
- Zero RadioHead code or Arduino-library concessions are retained: `rfm95w.*` and `rfm95w_airtime.cpp` are deleted in Stage 2b in favor of a clean-slate dual-modem `sx1276` driver written directly from `SX1276-datasheet.pdf` Rev. 4 and CCSDS books (`sx1276_regs.h`, `sx1276_core`, `sx1276_fsk_stream`, `sx1276_lora`), plus a slim `ao_radio` backed by `JPL STARS` (`fprime-community/STARS`) and offline Python codegen under `docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md` and `docs/tools/STARS_CODEGEN_APPROACH.md`.

### 1.4 Higher Speed, L3 Range (`5.0 km`) Legal Boundaries, Zero Regression, and LoRa Coexistence
- Cut `69 B` `NavTm` PLTU airtime (`~17 ms` at `32 kb/s`, `~2.2 ms` at `256 kb/s` vs `32–128 ms` on LoRa `SF7`), shrink half-duplex turnarounds, and verify zero regression on delivery, TX faults, `COP-P` sync, command RTT, and `S80` recovery against a fresh post-Item-4 LoRa baseline.
- **Range and legal honesty (`C2`):** L3 range is standardized at **`5.0 km`** (`+1.0 dB` extra free-space margin over old `4.46 km`, with no change in which rates close). Not all `8` FSK rates close `5.0 km` under unlicensed `47 CFR §15.249` (`-1.25 dBm` EIRP): slow FSK (`2` and `4 kb/s`) closes `5.0 km` under `§15.249`; `LoRa BW500` (`6 dB BW >= 500 kHz`) closes `5.0 km` up to `+17 dBm` under `§15.247(a)(2)` DTS; fast single-channel FSK (`16..256 kb/s`) achieves short-airtime turnaround on the bench (`2 dBm`) and closes `5.0 km` at `+17 dBm` only under licensed `47 CFR Part 97` (`33 cm`, outside restricted boxes), wide `§15.247(a)(2)` DTS (`6 dB BW >= 500 kHz`, currently blocked on `B8/T5` spectrum analyzer), or parked `§15.247(a)(1)` FHSS.
- Keep `sx1276_lora` (`BW125/250/500`) behind the same `ModemSample` top edge (`include/rocketchip/radio_top_edge.h`) for baseline A/B testing and long-range DTS fallback.

#### Per-Rate Legal Path & `5.0 km` (`L3`) Link Budget (`915 MHz`, `FSPL = 105.7 dB`)
Assumptions: **[I]** `915 MHz` free-space path loss at `5.0 km` is `105.7 dB` (`+1.0 dB` vs `4.46 km` `104.6 dB`; `-1.25 dBm` EIRP `§15.249` + `+2.0 dBi` station RX antenna -> `-104.9 dBm` at station; `+17 dBm` conducted + `+2.9 dBi` vehicle + `+2.0 dBi` station -> `-83.7 dBm` at station). **[F]** `SX1276-datasheet.pdf` Rev. 4 Table 7 (`p.15–16`) states FSK split-path sensitivity (`-123 dBm` @ `1.2 kb/s`, `-117 dBm` @ `4.8 kb/s`, `-109 dBm` @ `38.4 kb/s`, `-96 dBm` @ `250 kb/s`), noting single-pin `RFIO` (`#3231`/`#3072`) is typically `3–4 dB` worse (`DS Table 7`); intermediate catalog rates use **[I]** `10*log10(BR)` scaling until Stage 2/5 measurement.

| Catalog Rate / Modem | `h` / BW (`kHz`) | Split-Path RX Sens (`dBm`) | `§15.249` (`-1.25 dBm` EIRP) `5.0 km` Margin | `+17 dBm` Conducted `5.0 km` Margin | Allowed Legal Paths |
|---|---|---|---|---|---|
| `FSK 2 kb/s` | `h = 2.0` (`FDA = 2.0`) | `~-120` `[I]` (DS `-123` @ `1.2`) | **`~+15 dB`** (`~+11 dB` w/ RFIO loss) — **Closes L3** | `~+36 dB` — **Closes L3** | `§15.249` (unlicensed), Part 97 (`33 cm`) |
| `FSK 4 kb/s` | `h = 1.25–2.0` (`FDA <= 4.0`) | `~-117` `[I]` (DS `-117` @ `4.8`) | **`~+12 dB`** (`~+8 dB` w/ RFIO loss) — **Closes L3** | `~+33 dB` — **Closes L3** | `§15.249` (unlicensed), Part 97 (`33 cm`) |
| `FSK 8 kb/s` | `h = 1.0–2.0` | `~-114` `[I]` | **`~+9 dB`** (`~+5 dB` w/ RFIO loss) — **Marginal L3** | `~+30 dB` — **Closes L3** | `§15.249` (short/marginal), Part 97 (`33 cm`) |
| `FSK 16 kb/s` | `h = 1.0` (`FDA = 8.0`) | `~-111` `[I]` | `~+6 dB` (`~+2 dB` w/ RFIO loss) — **Short range under `§15.249`** | `~+27 dB` — **Closes L3** | Part 97 (`33 cm`), `§15.249` low-range |
| `FSK 32 kb/s` | `h = 1.0` (`FDA = 16.0`) | `~-109` `[F/I]` (DS `-109` @ `38.4`) | `~+4 dB` (`~0 dB` w/ RFIO loss) — **Insufficient fade margin** | `~+25 dB` — **Closes L3** | Part 97 (`33 cm`), `§15.249` bench/short |
| `FSK 64 kb/s` | `h = 1.0` (`FDA = 32.0`) | `~-106` `[I]` | `~+1 dB` (`~-3 dB` w/ RFIO loss) — **No L3 under `§15.249`** | `~+22 dB` — **Closes L3** | Part 97 (`33 cm`), `§15.249` bench/short |
| `FSK 128 kb/s` | `h = 0.5–1.0` (`FDA <= 64`) | `~-101` `[I]` | `~-4 dB` (`~-8 dB` w/ RFIO loss) — **Does NOT close L3** | `~+17 dB` — **Closes L3** | Part 97 (`33 cm`), `§15.249` desk/short |
| `FSK 256 kb/s` | `h = 0.5` max (`FDA = 64`, `DS Table 7`) | `~-96` `[F/I]` (DS `-96` @ `250`) | **`~-9 dB` (`~-13 dB` w/ RFIO loss) — Does NOT close L3** | `~+12 dB` (`~+8 dB` w/ RFIO loss) — **Closes L3** | Part 97 (`33 cm`), `§15.249` desk only |
| `LoRa BW500 SF7..9` | `500 kHz` (`6 dB BW >= 500`) | `-117..-124` `[F]` | N/A (can run `+17 dBm` DTS) | **`+33..+40 dB` — Closes L3** | `§15.247(a)(2)` DTS (`<= +30 dBm`), Part 97 |

- **[F] Coded Channel-Symbol Rate Note (`K2.5`):** The table above shows **uncoded** rates (`R_d = R_cs`). Per `211.1-B-4 §3.3.6.1`, the book rates (`2..256 kb/s` / `ksym/s`) specify the **coded channel-symbol rate `R_cs`**. On SX1276 (`BRF <= 300 kb/s`, `DS Table 7` `FDA + BRF/2 <= 250 kHz`), `r = 1/2` coding at `256 kb/s` information rate (`512 ksym/s`, `h = 0.5` -> `FDA + BRF/2 = 384 kHz > 250 kHz`) is illegal; the highest legal `r = 1/2` coded rate is **`R_cs = 256 ksym/s` (`R_d = 128 kb/s` info, `h = 0.5`, `FDA = 64 kHz`)**. If Stage 0.5 `S11` triggers `r = 1/2` coding, the catalog, Table 7 bounds, and this L3 link-budget table rebuild around channel-symbol rate `R_cs <= 256 ksym/s` (`R_d <= 128 kb/s`).

- **[F] `47 CFR Part 97` (`33 cm`, `902–928 MHz`) Rules & Geographic Ban (`G9` kept OPEN):**
  - `§97.305(c)` and `§97.307(f)(8)` permit `F1D` data emissions across `902–928 MHz` with no symbol-rate cap (`§97.307(a)` good-engineering bandwidth rule applies). `§97.309(b)` permits unspecified digital codes (CCSDS frames) provided meaning is not obscured (`§97.113(a)(4)` prohibits encryption; `§97.113(a)(3)` prohibits pecuniary/commercial interest).
  - **Geographic restrictions (`G9` open only for West TX/NM; Central TX clear):** `47 CFR §97.313(g)` limits `33 cm` transmitter power to `50 W PEP` within `241 km` of White Sands Missile Range (not `§97.303(g)`). Independently, **`47 CFR §97.303(n)(2)` imposes an outright transmission ban**: *"No amateur station shall transmit from those portions of Texas and New Mexico bounded on the south by latitude 31°41′ N, east by 104°11′ W, north by 34°30′ N, west by 107°30′ W"* — a box enclosing **Spaceport America (`~32°59′ N, 106°58′ W`)**. `§97.303(n)(1)` also restricts `33 cm` outside US Region 2 with specific Colorado/Wyoming exclusions. **Central TX** sits well east of both `104°11′ W` and the `241 km` WSMR radius. Per **Decision `OD-2` (User, 2026-12-16)**, Stage 5 range testing begins **unlicensed** (`§15.249` `-1.25 dBm` EIRP for `2–4 kb/s` + `§15.247(a)(2)` `LoRa BW500` `+17 dBm`), while `+17 dBm` fast single-channel FSK (`16..256 kb/s` L3) is noted as gated on the user's upcoming amateur license (`Part 97` Technician class or higher); `G9` stays open only for operations inside the West TX/NM box.
  - **Station identification (`§97.119(a), (b)(1), (b)(3)`, `§97.309(a)`, `K4`):** Controlled by the persistent regulatory boundary (`§3.6`): disabled under `kPart15Unlicensed` (`Stage 5` unlicensed tests need no ID). Once consciously unlocked in a post-FSK HAM pass (`kPart97Amateur` with a persisted operator callsign), firmware emits that callsign ID at session end and at `<= 10 min` intervals via either `7-unit ASCII` (`§97.309(a)(3)`) or `<= 20 WPM` CW (`§97.119(b)(1)`) keyed in OOK mode (**[F]** `DS p.93` `RegOpMode.ModulationType` has no Sleep-only lock; Standby FSK->OOK cleanliness verified in Stage 0.5 `S9`). **Stream-protection rule (`K4`):** Callsign ID is **never** keyed inside an open `S51 -> S50 -> S58` continuous turn (which would drop `DCLK` bit sync and the `COP-P` session); it transmits only in an existing MAC inter-turn gap (after `S58` `TRANSMIT = off` while `CARRIER_LOSS_TIMER` bridges the `~2–3 s` gap), at session end, or across a planned session boundary. Part 97 flights exceeding `10 min` require a dedicated `> 10 min` (`660 s`) Part 97 soak gate (otherwise Part 97 sessions are capped `< 10 min` with session-end ID only). Any mid-turn OOK ID that intentionally drops the link would require explicit **(User)** sign-off (`P-K4`).

### 1.5 Non-CCSDS FHSS Parked
- **[F]** Queried across all 18 CCSDS books in `starcom/standards/ccsds/` via `query_ccsds.py`: FHSS does not appear in any normative clause of `211.0-B-6`, `211.1-B-4`, `211.2-B-3`, `211.x-P`, or `235.1-R-1`. The only mention is an informative security note (`211.1-B-4 Annex B §B1.4`, `p. B-1`), which places spread spectrum and frequency hopping **"out of scope with respect to this document."** `211.1-B-4 Annex A` Notes 2–3 (`p. A-4`) explicitly allow a single channel (`Channel N`) for both hailing and working.
- Non-CCSDS `>= 50`-channel US `47 CFR §15.247(a)(1)(i)` hopping stays parked outside this core CCSDS FSK plan (retained only as an optional post-core fallback if unlicensed `> -1.25 dBm` narrowband FSK is needed commercially or inside the `§97.303(n)(2)` TX/NM box without `B8/T5` DTS testing). Single-channel `LoRa BW500` covers `§15.247(a)(2)` DTS up to `+17 dBm`.

### 1.6 CCSDS Book Shelf Scope — Normative Blue, Informative Green, and Drafts (`C17`)
- **[F]** All 18 local CCSDS PDFs (`starcom/standards/ccsds/shelf.json`) are consulted:
  - **Normative Proximity-1 & Packet core:** **`CCSDS 211.2-B-3` (Oct 2019)** for C&S, **`211.1-B-4` (Dec 2013 / EC1 Jan 2018)** for RF/Modulation, **`211.0-B-6` (Jul 2020 / EC1 Sep 2024)** for Data Link Layer, and **`133.0-B-2` (Jun 2020 / EC2 Sep 2024)** for Space Packets. (`211.2-B-4` is not yet published upstream / `404`.)
  - **Supporting Blue Books (cross-referenced & closed where used):** **`301.0-B-4`** (CUC Time), **`131.0-B-6 §4.3 / §8.4`** & **`231.0-B-4 §6.2`** (coding / randomizer generators), **`660.0-B-2`** (XTCE telemetry oracle), plus **`732.1-B-3`** / **`876.0-B-1`** (future USLP / EDS).
  - **Informative Green Books (worked design solutions):** **`210.0-G-2` `[informative]`** (Proximity-1 Rationale, Architecture, and Scenarios), **`130.0-G-4`**, and **`870.0-G-1`** — consulted for worked protocol patterns alongside Blue Book clauses.
  - **Pink / Red Drafts (`211.0-P-6.2`, `211.1-P-4.2`, `211.2-P-3.2`, `235.1-R-1`):** Tracked as informational context only per `Decision 5` (no unratified draft mechanics built into normative flight/station paths).

---

## 2. Baseline Audit: What `main` (`592852ff`) Already Completed Since `2026-10-08`

**[F]** Roughly 45% of the `2026-10-08` plan is already complete and hardware-verified on `main` (`592852ff`):

1. **Driver safety & power guards:** `N1` (`2–17 dBm` default clamp, `+20 dBm` opt-in), `R-35` Standby-before-write, `rwx`/`rwt` masked register read-back, `RegOcp = 0x31` (`140 mA`), `LDRO` from `SF`/`BW`, and Errata `2.1`/`2.3` (`src/drivers/rfm95w.{h,cpp}`, `include/rocketchip/radio_config_table.h`).
2. **Pre-FSK Item 3 (`88aec133..d5366356`):** `JPL STARS` half-duplex MAC statechart (`tools/stars_prox/`, `src/starcom_adapt/prox_gen/Prox.c`), split RX/TX `COMM_CHANGE` (`E64`/`E68`/`E69`, echo removed), 4-state `AO_Radio` QEP HSM enforcing `211.1-B-4` Tables `3-2`/`3-3` across all `MODE`s, `ModemSample` / `SignalTracker`, `CARRIER_LOSS_TIMER` (`E85`), `S80` boot reconnect, and MAC-driven `AO_RfManager` link-loss UX.
3. **Pre-FSK Item 4 (`a7eaeb20..bcbd3476`, `53fff8be`, `c8d60583`):** `byte_pump.{h,cpp}` retired into `bearer_timing`, `phy_signal_bridge`, `comm_catalog_map` (`X38` isolated), `starcom_diag_events`, and `prox_link_session` (`SpacePacketEndpoint<4>` closing `T1-F`); `telemetry_encoder` retired; big-endian SDUs (`0x001` `NavTm` with `301.0-B-4` CUC TAI, `0x003` `CmdTc` with `cmd_seq` duplicate guard, `0x006` `CmdAck`); Yamcs `660.0-B-2` XTCE parity oracle; `[debug]` (`q`) field gating.
4. **Hardware DIO wiring & SPI1 fix:** `DIO1`/`DIO2` wired on both boards and verified via `src/diag/station_dio_bench.cpp` (`j`/`n`, `FifoFull = 64 B`, `overrun = 65 B`). `R-78` (`0cef2b33`) drives Fruit Jam `ESP_CS` (`GPIO 46`) HIGH before releasing `GPIO 22` reset, eliminating `SPI1 MISO` contention (`rx_crc_fail = 0`).
5. **`R-75` I2C/PA1010D fix (`e393be2f`):** DW_apb_i2c single-owner ISR async engine and unified PA1010D state machine landed and in Rule-of-Three probation.

---

## 3. Hardware Pinout, MCU Budgets, and Bench Logic-Analyzer Setup

### 3.1 As-Built Board Pinout

| Role / Board | Stepping & E9 Rule | SPI & Control (`CS`, `RST`, `DIO0`) | `DIO1` (`DCLK`) | `DIO2` (`DATA`) | `PIO1` `GPIOBASE` |
|---|---|---|---|---|---|
| **Vehicle:** Feather RP2350 + `#3231` | `RP2350A` `A2` (`E9` active: pad pull-up on inputs; ignore DIO edges during reset + `10 ms` settle; switch `DIO2` between `PIO1` `GPIO_OUT` in TX and `SIO`/`PIO1` `GPIO_IN` + pull-up in RX) | `spi0` (`20/22/23`), `CS=10`, `RST=11`, `DIO0=6` | `A0` = `GPIO 26` | `A1` = `GPIO 27` | `0` (`GPIO 0–31`) |
| **Station:** Fruit Jam + `#3072` (`ESP_CS=46` HIGH per `R-78`) | `RP2350B` `A4` (no `E9`; internal pull-up harmless) | `spi1` (`28/30/31`), `CS=10`, `RST=6`, `DIO0=5` | `A1` = `GPIO 41` | `A2` = `GPIO 42` | `16` (`GPIO 16–47`) |

- **[F]** Both SPI controllers (`spi0` on Vehicle, `spi1` on Station with `ESP_CS` locked HIGH) have the SX1276 as their sole active runtime peripheral.
- **Desk power rule:** Default `2 dBm` (`PA_BOOST` floor). Continuous cap remains `+17 dBm` (`RegOcp = 0x31`, `140 mA`); `+20 dBm` (`1%` duty, `3:1` VSWR) stays opt-in only and is not a plan target.

### 3.2 Bench Logic & Bitstream Analyzer (Zero-Solder Breadboard Path)
Because `KB2040` headers are not soldered (old `Decision 9 / D11` assumed soldered `KB2040`) and **Teensy 4** and **Forgix** boards already have headers installed:

- **[I] Signal integrity on breadboard jumpers:** Maximum FSK `DCLK` rate is `256 kHz` (`3.90625 µs` period). Short breadboard jumper wires with a dedicated `GND`-to-`GND` wire alongside `DIO1`, `DIO2`, and `DIO0` keep edge fidelity clean at `<= 256 kHz` with no soldering required.
- **Primary Analyzer — Teensy 4.x (`i.MX RT1062` Cortex-M7 @ `600 MHz`, headers installed; Closed `OD-4`, User 2026-12-16):**
  - `3.3 V` CMOS IO matching the RP2350 and `#3231`/`#3072` `3.3 V` DIO pads (never connect `5 V`).
  - `1 MB` RAM + `600 MHz` `ARM_DWT_CYCCNT` (`1.67 ns` edge timestamp resolution) measures `DCLK` period stability to `< 0.001%` over `10,000+` symbols (`211.1-B-4 §3.3.6.2–3.3.6.3`).
  - `480 Mbit/s` High-Speed USB 2.0 CDC (`40x` faster than `KB2040` `12 Mbit/s` Full-Speed USB) streams continuous `DCLK`/`DATA`/`DIO0` captures and independent wire-level `0x352EF853`/`0xFAF320` PLTU verification straight to Python CLI tools on the PC.
  - **Bring-up prerequisite (`C8`):** Because no Teensy 4 capture sketch exists in-repo yet, Stage 0.5 writes `tools/teensy_fsk_capture/` and verifies it against a **positive control** (known RP2350 PWM / bit-pattern pin toggle) before trusting it to verify SX1276 RF pins.
- **Zero-Solder Backup — Forgix in `RP2354`-Only Mode (`RP2354` rev `A4`, headers installed; `T8` FPGA optional/deferred):**
  - **[F]** `RP2354` is stepping `A4` (no `E9`) and programs directly via `pico-sdk` BOOTSEL UF2 / SWD (`TC2030`) with no Efinity FPGA build needed. Per `docs/hardware/FPGA/README.md`, Forgix uses a Teensy 4.0 mechanical footprint with **non-Teensy** electrical pinout: `6` header pins (`0/1`=`GPIO8/9`, `2/3`=`GPIO22/23`, `7/8`=`GPIO12/13`) connect directly to `RP2354` — more than enough for the `3` analyzer inputs (`DIO1`/`DIO2`/`DIO0` + `GND`) without soldering.
  - The on-board `Efinix Trion T8F49` provides no FSK analyzer utility (PIO1 + Teensy 4 cover bit-clock capture and `CsRxSync` directly, and `T8` lacks BRAM for Viterbi/LDPC) and stays deferred for separate dissimilar-monitor/correlator work (`docs/hardware/FPGA/README.md`).
- **On-Hand Portable Field-Bench Option — `ESP32-S3 Reverse TFT Feather (#5691)` (`docs/hardware/HARDWARE.md:158`):**
  - **[F]** On-hand (`240 MHz` Xtensa LX7, `4 MB` flash, `2 MB` PSRAM, `3.3 V` IO, built-in TFT display + 3 buttons, LiPo battery support, Wi-Fi/BLE). Lower raw timing/RAM capture ceiling than Teensy 4 (`600 MHz`), but offers an untethered battery-powered field status/capture probe without needing a host laptop.
- **Retired — `KB2040` (`gusmanb` / old `Decision 9 / D11`):** Retired in favor of headered Teensy 4 (primary) + headered Forgix `RP2354`-only (zero-solder backup); no `KB2040` soldering is needed.

### 3.3 Crystal Offset (`B3`) Measurement Requirements
1. **Relative TX–RX offset & drift per minute (`211.1-B-4 §3.4.1.2` `<= 1 ppm/min`) — zero extra hardware:**
   - **[F]** `SX1276-datasheet.pdf` `§4.1.5 (p.37)`: in LoRa RX, `RegFeiMsb/Mid/Lsb` (`0x28–0x2A`) holds a 20-bit signed `FreqError` over `±25%` of `BW`:
     `F_Error = (FreqError * 2^24 / 32,000,000) * (BW_kHz / 500)`, `ppm_rel = F_Error / 915.0`.
   - Log `RegFei` on both boards over a `10 min` two-board `2 dBm` run (`B3`) to bound FSK `RxBw` / `AfcBw` (`BW20dB + |F_err| < 2 * RxBw`, `DS §4.2.3.4 p.52`) for `2 kb/s` and `4 kb/s` rows.
2. **Absolute per-board crystal offset (`211.1-B-4 §3.4.1.1` `<= 10 ppm` long-term):**
   - **[I]** Relative `FEI` reads `(ppm_veh - ppm_stn)`. Once FSK Continuous Mode outputs `DCLK = FXOSC / BitRateReg` on `DIO1`, counting `DIO1` edges over a `10 s` GPS-locked window (on the GPS-equipped board or Teensy 4 + GPS PPS) measures each board's absolute `32 MHz` crystal error to `< 0.1 ppm` without an RF lab frequency counter.

### 3.4 RP2350 MCU, Multicore & CPU Latency Budget (`C7`, `K1`, `K2`, `docs/HARDWARE_BUDGETS.md`, `docs/hardware/PIO_BUDGET.md`)
- **`PIO1` (FSK Stream):** `2` of `4` state machines (`SM0` TX shifter, `SM1` RX sampler), `<= 16` of `32` instructions (`PIO0` WS2812 untouched; `PIO_BUDGET.md` updated before code lands).
- **`PIO2` `SM3` (Hardware RF Kill, `K1`):** **[F]** `PIO2` currently uses `3` of `4` SMs and `24` of `32` instructions (`heartbeat_watchdog.pio` `11` + `backup_timer.pio` `13`), leaving `1` free SM (`SM3`) and `8` free instruction slots (`32 - 24 = 8`). `pio/rf_tx_kill.pio` claims `PIO2 SM3` (`<= 8` instructions, `GPIOBASE = 0`, matching both `kRadioRstPin = GPIO 11` Vehicle and `GPIO 6` Station) as an autonomous hardware TX kill timer (`§3.5`).
- **`DMA`:** `2` RP2350 DMA channels (`1` finite TX transfer feeder — **never** an infinite self-chained idle loop; `1` RX `2 KiB` power-of-two circular ring with atomic overrun detection comparing DMA write count vs consumer read count; `delta > 2048 B` increments `rx_dma_overrun_count` and resets `CsRxSync` hunt).
- **`SRAM`:** `4 KiB` DMA bit rings (`2 x 2 KiB` = `64.0 ms` RX ring at `256 kb/s`, `32 B/ms`) + `~4.1 KiB` (`2 x 2056 B`) max-PLTU assembly buffers (`< 6%` of free Vehicle SRAM; verified by `scripts/audit/check_elf_budget.py` in Gate 4).
- **Multicore Ownership & Worst-Case Drain Latency (`C7`, `K2.4`, RP2350 @ `150 MHz`):**
  - **[F]** Contrary to the older `2026-02-03` line in `docs/MULTICORE_RULES.md` ("Core 1 unused"), on live `main` (`592852ff`) **Core 1** owns the dedicated `1 kHz` sensor sampling loop (`src/core1/sensor_core1.cpp`), while **Core 0** runs all QP/QV active objects (`AO_Radio`, `AO_Telemetry`, `AO_FlightDirector`, `AO_Logger`, `AO_RCOS`) plus `qv_idle_bridge` (`eskf_runner_tick()`, `~4.6 ms` worst-case run-to-completion body on Vehicle; Station runs no ESKF).
  - **Ring headroom:** `64.0 ms` (`2 KiB`) RX DMA buffer gives **`> 13x` margin** over Core 0's `~4.6 ms` worst-case ESKF tick (`~148 B` buffered during one ESKF step at `256 kb/s`).
  - **Core 0 CPU budget (`[I]`, measured in Stage 2):**
    - *Uncoded `CsRxSync` (`256 kb/s` = `32 B/ms`):* bit-sliding/LUT drain (`~15–40` cycles/bit or LUT-accelerated byte step) costs **`~10–35 µs/ms` (`1.0–3.5%` Core 0)**, or `~50–160 µs` catch-up burst after an ESKF step.
    - *If `R1` or `Stage 4b` enables `211.2-B-3 §3.4.3` `K=7, r=1/2` Convolutional coding (`K2.4` corrected math):* Vehicle TX encode is a 7-bit shift register + parity LUT (`< 3 µs/ms`, `< 0.3%` Core 0). Software `64-state` Viterbi RX decode at `256 ksym/s` (`128 kb/s` info = `128` stages/ms × `32` ACS butterflies = **`4,096` butterflies/ms**) at realistic Cortex-M33 C loop cost (`~15–25` cycles/butterfly at `150 MHz`) costs **`~61,440–102,400` cycles/ms (`~41–68%` Core 0)**, exceeding Core 0 margin alongside the `~4.6 ms` ESKF body. Therefore, if `K=7` coding is used: **Station RX** (no ESKF) decodes coded downlink up to `256 ksym/s` (`128 kb/s` info), while **Vehicle RX** stays uncoded on uplink (asymmetric coding per `Addendum A4`) or caps coded uplink to `<= 32 ksym/s` (`16 kb/s` info = `512` butterflies/ms × `~20` cycles ≈ **`~6.8%` Core 0**).
    - *`211.2-B-3 §3.4.4` `LDPC(2048,1024)`:* TX encode is tiny (`1 KiB` circulant table), while iterative soft decode requires tens of ms + `~23.5 KiB` RAM (`starcom/docs/CONFORMANCE.md`: asymmetric Station-RX / Vehicle-TX only).

### 3.5 Continuous-Mode TX Safety & Hard-Timeout Architecture (`C1`, `K1` — `[isolate:safety-critical]` Tier 6)
- **[F]** Verified against `SX1276-datasheet.pdf` Rev. 4: LoRa TX returns automatically to Standby upon `TxDone` (`DS p.38`), whereas FSK Continuous Mode disables the FIFO and packet handler (`§4.2.12.1 p.70`), generates no `PacketSent` interrupt (`RegIrqFlags2` bit `3`, `p.104`), and the Top-Level Sequencer `FromTransmit` state exits **only** `"on a PacketSent interrupt"` (`§4.2.8.2 Table 26 p.62`, `§4.2.8.4 Fig. 24 p.64`). Stopping TX DMA alone stops `DIO2` bit edges while leaving the SX1276 PA transmitting indefinitely until firmware writes `RegOpMode` or asserts hardware `NRESET` (`kRadioRstPin`).
- **[F]** Per `docs/PROBLEM_REPORTS.md` `R-21`, the RP2350 SDK hardware watchdog is intentionally OFF (`src/main.cpp` has no `watchdog_enable`), `pio_watchdog` (`pio/heartbeat_watchdog.pio`) uses IRQ flag `0` with no GPIO pin, and `hardware/timer.h` ISRs stop running if an ARM core hangs with interrupts masked. Therefore, primary continuous-mode RF safety **must** run in PIO hardware without CPU involvement, starting on **Stage 0.5** before the very first continuous-mode transmission (`K1`).
- **Mandatory 4-layer OEM hardware TX safety (`Stage 0.5` kill SM first; unconditionally enforced inside `sx1276_core` / `sx1276_fsk` / `sx1276_lora` in `Stage 2a/2b` — cannot be bypassed by `AO_Radio`, profiles, or regulatory mode):**
  1. **Primary — CPU-Independent `PIO2 SM3` Hardware RF Kill (`pio/rf_tx_kill.pio`, `K1.1–K1.3`):** Claims `PIO2`'s remaining `SM3` and `<= 8` instructions (`GPIOBASE = 0`, driving `kRadioRstPin` = `GPIO 11` Vehicle / `GPIO 6` Station; `clkdiv = 1500.0f` = `10 µs/tick`). Idle keeps `kRadioRstPin` high-Z (`set pindirs, 0`). The `sx1276` driver (not the caller) unconditionally arms `SM3` before every TX entry with `tx_kill_ticks = min(2 * planned_turn_us, kHardCeilingUs) / 10`. Normal `S58` turn-end resets/re-arms `SM3` after writing `Standby`. If Core 0 hangs or masks interrupts, `SM3` expires autonomously, pulls `kRadioRstPin` LOW for **`320 µs`** (`> 3x` the `100 µs` reset pulse in `SX1276 DS §7.2 p.123`), releases high-Z (unconditionally forcing SX1276 into hardware reset -> `Standby`, **PA OFF**), and sets `PIO2` IRQ flag `2` (`rx/tx` fault diagnostic).
     - **Driver-enforced OEM PA & duty-cycle bounds (`K1.2`):**
       - `<= +17 dBm` (`2 dBm` desk / `§15.249` / `+17 dBm` continuous PA rating): driver clamps `kHardCeilingUs = 10,000,000 µs` (`10.0 s` max single-turn TX, accommodating one `2 kb/s` `2055 B` PLTU while bounding any hang to `10.0 s`).
       - `+20 dBm` (`RegPaDac = 0x87` opt-in): driver enforces **both** `kHardCeilingUs = 100,000 µs` (`100 ms` max burst) **and** a mandatory **`1%` duty-cycle cooldown** (`next_tx_allowed_us = tx_end_us + 99 * actual_tx_us`), rejecting premature TX requests with `kErrDutyCycleLimit`.
       - `RegOcp = 0x31` (`140 mA`), `R-35` Standby-before-write, `rwx` read-back verification, and `SX1276 DS Table 7` (`FDA + BRF/2 <= 250 kHz`) stay driver-enforced invariants.
  2. **Secondary — Finite, Non-Self-Looping TX DMA:** TX DMA feeds finite word counts bounded to the current slice/turn (`<= kMaxTxTurnWords`) and **never** uses a self-chained endless ring (`DATA` stops on CPU stall while Layer 1 `PIO2 SM3` cuts RF carrier/PA).
  3. **Boot Reset & `R-21` Boundary (`K1.4`):** `main()` pulses `kRadioRstPin` LOW unconditionally early in boot before `QF::run()` (clearing any TX surviving a manual or SWD reset). Per `R-21`, the RP2350 SDK watchdog remains **OFF** (`P-K1 (User)` if re-enabling is ever requested).
  4. **Continuous-Mode `SESSION_CHECKLIST.md` `6a.3` Gate:** A `[debug]` fault-injection hook suppresses normal `S58` `RegOpMode = Standby` AND skips ARM `SM3` disarm; the bench gate verifies **`PIO2 SM3` autonomously drives `kRadioRstPin` LOW**, kills RF carrier, latches `PIO2` IRQ flag `2`, increments `tx_hard_timeout_faults`, and `AO_Radio` re-initializes cleanly to `RxListening`.
  5. **Conflict Resolution (`OD-1` — Closed, User 2026-12-16):** Retire the candidate `"RF last-gasp beacon on PIO1"` in `docs/hardware/PIO_BUDGET.md` L40 so hung ARM cores can never transmit indefinitely or violate the hard TX timeout.

### 3.6 Regulatory Boundary: Strict Part 15 Guard Now, Dedicated HAM / License Pass Later
- **Clean Split (`OEM Hardware` vs. `Regulatory Authority`):** OEM physical hardware limits (`§3.5`: `PIO2 SM3` kill, `kHardCeilingUs`, `+20 dBm` `99x` `1%` duty-cycle cooldown, `RegOcp = 0x31`, `DS Table 7`) are unconditional inside `sx1276_*` and never change. Legal authority sits above the hardware bounds:
  1. **FSK Plan Scope (`Stages 2b–5` — Unlicensed Part 15 Guard Only, `[isolate:safety-critical]`):**
     - **No Part 97 unlock or high-power narrowband FSK path is enabled or compiled in during this FSK plan.** That guarantees neither firmware bugs nor accidental CLI/profile/OTA input can transmit illegally.
     - Narrowband single-channel FSK TX power is clamped inside safety-critical config/driver validation to unlicensed Part 15 limits (`<= 2 dBm` desk / `<= -1.25 dBm` EIRP `§15.249`), while `LoRa BW500` DTS (`6 dB BW >= 500 kHz`) remains allowed up to `+17 dBm` under `§15.247(a)(2)`. Any attempt via `.cfg` profile, CLI, or OTA directive to command `> 2 dBm` narrowband single-channel FSK returns `kErrRegulatoryLocked`.
  2. **Dedicated Post-FSK HAM / License Settings Pass (Deferred Follow-Up Project):**
     - Adds a persistent CRC-32-protected per-node regulatory record in dual-sector **`kFlashRadioCfgSectorA/B`** (`include/rocketchip/flash_layout.h`, written only while disarmed via `cal_persist_gate`), defaulting blank flash to `RegulatoryMode::kPart15Unlicensed`.
     - **TBS-Style Conscious Unlock (`RegulatoryMode::kPart97Amateur`):** Cannot be triggered by shared `.cfg` mission profiles or OTA directives. Requires explicit interactive CLI confirmation (noting non-encryption `§97.113(a)(4)`, non-commercial rule `§97.113(a)(3)`, and `§97.303(n)(2)` geographic bans) plus a valid **amateur callsign handle** (`char callsign[12]`, legal requirement under `47 CFR §97.119(a)`).
     - **Per-Node Isolation Rule (Multi-Vehicle / NAR Meet & Future Network Manager Safety):** Regulatory unlock state and operator callsigns are strictly **node-local flash properties** and are **never propagated over the air** (`COMM_CHANGE`, `SET PL EXTENSIONS`, or future Network Manager broadcasts). A station or ground peer may negotiate data rate/modulation *within each node's own locally unlocked envelope*, and rejects higher-power profiles if a peer vehicle is still locked to `kPart15Unlicensed` — preventing one licensed operator or ground station from pushing illegal settings onto other flyers' vehicles at a NAR meet, and allowing each vehicle to carry its own responsible operator's callsign.

---

## 4. Architecture, Bitstream Mechanics, and Codegen Design

```
+-------------------------------------------------------------------------+
| Application / Telemetry (AO_Telemetry, rc_sdu_codecs, XTCE 660.0-B-2)   |
|   APIDs: 0x001 NavTm (CUC TAI), 0x002 LinkDiag/Time, 0x003 Cmd, 0x006   |
+-------------------------------------------------------------------------+
                                    |
+-------------------------------------------------------------------------+
| starcom::ccsds (Portable, Sans-I/O, Zero-Heap, Zero-QP)                 |
|  - Data Link (211.0-B-6): MacSession, CoppEndpoint, Spdu, V3, Timing §5 |
|  - C&S Stream (211.2-B-3): CsTxStream (0x352EF853 Acq/Idle/Tail + PLTU) |
|                            CsRxSync (bit-level 0xFAF320 hunt + CRC-32)  |
|    [Evaluate STARS C++ backend + exhaustive table-test oracle]          |
+-------------------------------------------------------------------------+
                                    |
+-------------------------------------------------------------------------+
| Rocket-Chip Adaptation & AO_Radio (src/starcom_adapt/, ao_radio.*)      |
|  - STARS Half-Duplex MAC Chart (tools/stars_prox/ -> Prox.c)            |
|  - STARS Transceiver HSM (tools/stars_radio/ -> RadioTransceiver.c):    |
|      Enforces 211.1-B-4 Tables 3-2 & 3-3 (Off / CarrierOnly / Mod / Rx) |
|  - Generated FSK Rate Table (tools/fsk_catalog/ -> 2..256 kb/s & B1.2)  |
+-------------------------------------------------------------------------+
                                    |
+-------------------------------------------------------------------------+
| Clean-Slate SX1276 Driver (src/drivers/sx1276_*, pio/sx1276_fsk.pio)    |
|  - sx1276_core: SPI checked writes, 915 MHz ImageCal, Frf, PA/OCP       |
|  - sx1276_fsk_stream: DataMode=0 Continuous, PIO1 DCLK/DATA + DMA,      |
|                       OOK Carrier-Only (S51), Preamble/RSSI/FEI,        |
|                       DCLK ASM-trailing-bit timestamp latch             |
|  - sx1276_lora: Packet LoRa (BW125/250/500) behind same ModemSample     |
+-------------------------------------------------------------------------+
```

### 4.1 `PIO1` + DMA Bitstream & Time-Tag Mechanics
1. **TX Turn (`S51 -> S50 -> S58`):**
   - `S51` (`TRANSMIT = on`, `MODULATION = off`): `STARS` transceiver HSM commands unmodulated carrier (`OOK` continuous with `DATA = 1` at `Frf`, measured in Stage 2 bench `S9`; if `OOK -> FSK` transition splatters or stalls, fallback switches `Carrier_Only` directly into `0x352EF853` FSK acquisition).
   - `S51` (`MODULATION = on`): `PIO1` `SM0` drives `DIO2 (DATA)` on `DIO1 (DCLK)` falling edges (`SX1276 DS §4.2.12.2 Fig. 30 p.70` samples on `DCLK` rising edge, supporting Gaussian shaping `BT = 1.0 / 0.5 / 0.3`).
   - `CsTxStream` feeds `0x352EF853` during `Acquisition_Idle_Duration`, streams queued PLTUs back-to-back in `S50` with automatic `0x352EF853` Idle insertion whenever no PLTU is queued (`211.2-B-3 §3.3.4.1`, `§3.5.3`), and sends `0x352EF853` for `Tail_Idle_Duration` in `S58`.
   - **Egress ASM Time Tag (`211.2-B-3 §3.5.6 b`, `C6`):** Because the 8-word (`256-bit`) `PIO1` TX FIFO + OSR buffers `128 ms` at `2 kb/s`, reading timestamps at DMA enqueue misses the `< 1 ms` timing gate. Instead, `PIO1` latches `time_us_64()` via a `PIO1` IRQ / `DCLK`-edge counter triggered directly as bit `23` (trailing bit) of each `0xFAF320` ASM shifts out onto `DIO2`, then adds the Teensy-measured per-(rate, `BT`) SX1276 Gaussian modulator propagation delay offset.
2. **RX Turn (`S2 / S61 / S60`):**
   - `sx1276_fsk` runs Continuous RX (`DataMode = 0`, Bit Synchronizer ON, `PreambleDetectorOn = 1`, `AfcAutoOn` sized by `B3`).
   - `PIO1` `SM1` samples `DIO2 (DATA)` on every `DIO1 (DCLK)` rising edge (`DS §4.2.12.3 Fig. 31 p.71`) and autopushes `32-bit` words into the `2 KiB` circular DMA ring (`1`-word push eliminates multi-word RX FIFO buffering latency!).
   - **Ingress ASM Time Tag (`211.2-B-3 §3.6.8 b`, `C6`):** `CsRxSync` anchors each `32-bit` word block to `PIO1` word-push IRQ / DMA write-count `time_us_64()` (`<= 32` bits), interpolates `(words_since_asm * 32 + bit_offset) * T_bit` down to `< 1` bit period, and subtracts the Teensy-measured per-(rate, `RxBw`) SX1276 demodulator + bit-sync delay.
   - **Noise Immunity, Rewind & Coding Boundary (`C4`, `C7`, `K2`):**
     - `CsRxSync` shifts across all `0..7` bit phases on decoded bits, extracts `TFVN` + `11-bit` V-3 `Frame Length` (`5..Maximum_Frame_Length`), and checks `CRC-32` (`§3.6.5`).
     - **[I]** Because noise drives random `DATA` on `DCLK`, `1-bit` ASM tolerance gives `25 / 2^24` false hits (`~1` per `2.6 s` at `256 kb/s` vs `~65 s` for `0-bit` exact match), and reading `2048 B` after a false ASM would blind a sequential parser for `64 ms`. To prevent lost frames, `CsRxSync` (a) requires **exact `0-bit` ASM match** while unlocked (enabling `1-bit` tolerance per `211.2-B-3 §3.6.3 NOTE` only while `stream_locked` on `0x352EF853`/prior PLTU + `PreambleDetect`/`RSSI`), and (b) retains the sliding bit buffer so any `TFVN`, bounds, or `CRC-32` failure **rewinds the cursor to `ASM_start + 1 bit`** immediately with zero blind window.
     - **[F]** **Air Interface & Time-Tag Difference Under Coding (`211.2-B-3 §3.4.3.2 NOTE 2`, `§3.4.4.5`, `§3.6.2` — `K2`):** Per `§3.4.3.2 NOTE 2 (p.3-8)`: *"All transmitted bits are convolutionally encoded; therefore the ASM and CRC in the PLTU are also encoded."* Only decoded-bit `CsRxSync` (`0xFAF320` + `CRC-32`) stays common between uncoded and convolutional modes; the **air stream on `DIO2`, egress time tag, and Teensy wire oracle differ across coding modes**:
       - *Uncoded (default):* Raw `0xFAF320` appears directly on `DIO2`; `PIO1` timestamps ASM bit `23` at `DIO2` directly, and the Teensy raw-`0xFAF320` hunter works directly on captured wire bits.
       - *Convolutional (`§3.4.3`, `K=7, r=1/2`, `G2` inverted):* `DIO2` carries the `48`-symbol coded image of the ASM. `§3.5.6 b` egress capture latches the exact **coded channel-symbol trailing edge (`2 * asm_bit23_idx + 1`)** at `DIO2` (and RX subtracts fixed Viterbi traceback delay `L_tb * T_bit`); Teensy wire verification must run Viterbi decode (or coded-ASM correlation) rather than raw-`0xFAF320` hunt. **[F] Run-length proof (`K2.5`):** Exhaustive 64-state trellis graph verification over `G1 = 1111001, G2 = 1011011` with `G2` inverted (checked in both MSB-oldest and LSB-oldest bit orders) proves the worst-case consecutive identical channel-symbol run across ALL arbitrary binary inputs is strictly **`14` symbols** (`max_0 = 14`, `max_1 = 14` vs `∞` without inversion), keeping `14 < 16` under `SX1276 DS §4.2.3.3`.
       - *LDPC (`§3.4.4–3.4.5`, `§3.6.2`):* Requires a **`64-bit CSM` (`0x034776C7272895B0`) codeword synchronizer + `255-bit` derandomizer + `LDPC(2048,1024)` decoder** placed *in front of* `CsRxSync`; `CsRxSync` alone does not acquire LDPC on air.
   - `ModemSample`: `carrier_seen` maps from `RegIrqFlags1.PreambleDetect` / `Rssi` (`0x3E`), and `lock_seen` maps from `CsRxSync` PN/ASM lock with **no** synthetic `10 ms` drop timeout while `DCLK` + valid stream holds.
3. **`915 MHz` `RegImageCal` (`DS §4.2.3.8 p.53`):**
   - **[F]** POR IQ/RSSI calibration executes at `434 MHz` only. `sx1276_core` runs `ImageCalStart` (`~10 ms` bounded poll) in FSK Standby at `915 MHz` during init, with `TempMonitorOff = 1` and `AutoImageCalOn = 0` so mid-flight self-calibration never drops frames.

### 4.2 `JPL STARS` and Offline Codegen Boundaries
1. **`tools/stars_radio/` (`JPL STARS` QF/QP-C backend):** Generates `AO_Radio` transceiver HSM (`src/active_objects/radio_gen/RadioTransceiver.{c,h}`) enforcing `211.1-B-4` Tables `3-2` and `3-3` (`Off`, `RxListening`, `TxCarrierOnly`, `TxModulated`, `Retune`), verified by an exhaustive table-test oracle modeled on `tools/stars_prox/` (SWE-146).
2. **`JPL STARS` `-backend c++` Evaluation for `starcom::ccsds`:** Test `STARS` C++ output against the 4-question MCU filter (`docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md`: offline-only, zero heap/vtables/`clang-tidy`/`lizard` clean, open format, oracle-verified). Adopt for `CsTxStream` / `CsRxSync` if clean; otherwise use table-driven C++ verified against a Python book-clause oracle (`starcom/CONTRIBUTING.md` prohibits QP in `starcom/`).
3. **`tools/fsk_catalog/gen_fsk_catalog.py`:** Offline Python generator emitting verified `const` tables for the `8` `211.1-B-4 §3.3.6.1` FSK rates (`2, 4, 8, 16, 32, 64, 128, 256 kb/s`), exact `32 MHz / BitRateReg` dividers, `Fdev`, `RxBw` / `AfcBw` sized from `B3` ppm, and `211.0-B-6 §B1.2.6` rate codes (`0x001` Mode).
4. **`pioasm` & `yamcs-pymdb`:** Standard `pico_generate_pio_header` for `pio/sx1276_fsk_bitstream.pio` and `docs/gcs/yamcs/mdb/generate_mdb.py` for APID `0x002` Link/Time telemetry (`660.0-B-2` XTCE).

### 4.3 LoRa Coexistence, Per-Modem MTU, and Carrier-Loss Hailing Revert (`C5`)
1. **Dynamic Per-Modem `Maximum_Frame_Length` (`DLL-167`):**
   - **[F]** SX1276 LoRa `RegPayloadLength` (`0x22`, `DS p.113`) is an `8-bit` register (`1..255 B` PLTU; `1` forbidden `0` value), capping LoRa to `248 B` V-3 Transfer Frames (`243 B` SDU data after `5 B` V-3 header + `7 B` PLTU overhead). FSK Continuous Mode has no chip FIFO/length register and supports the full `2048 B` V-3 frame (`2055 B` PLTU). `MacSession` enforces `Maximum_Frame_Length(active_modem)` at SDU admission and flushes/rejects oversized frames before switching from FSK to LoRa.
2. **Modem Switch Semantics & Selection Policy (`OD-3` — Closed, User 2026-12-16):**
   - **[F]** `RegOpMode` bit `7` (`LongRangeMode`) can only be modified in `Sleep` mode (`DS p.93, p.108`), which drops the RF carrier; LoRa FIFO clears in `Sleep` (`DS p.108`), while static register configuration persists (`Table 28 p.67`), and `sx1276_core` runs full checked register re-initialization + read-back verification after any modem switch.
   - **Decision `OD-3` (User, 2026-12-16):** Keep boot / mission-profile default during Stage 2 bring-up (isolating LoRa parity and FSK bring-up), and keep OTA `LoRa <-> FSK` selection doable in Stage 3 via `1` modem bit in `SET PL EXTENSIONS` (`MacCommValue` already carries both `MacPhyParams` `Mode = 001` and `MacPlExt`), paired with `Sleep`-mode `LongRangeMode` switching, `> 248 B` queue flush before FSK->LoRa, and `PA4` (`token_pass_limit`) hail-revert recovery. (If OTA switching proves fragile in Stage 3 testing, revert to boot/compile-only selection.)
3. **Carrier-Loss Fade Hold (`E85`) vs. Dead-Partner Hail Revert (`PA4` — `K3`):**
   - **[F]** `211.0-B-6 Table 6-10 E85 (p. 6-29)` and `§6.3.1.3.1 (p. 6-15)` intentionally hold the working channel on `CARRIER_LOSS_TIMER` expiry (action: `TRANSMIT = off`, preserve existing `FARM-P` / `FOP-P`, no channel change, no `Y := 0`, no CVB clear) so a brief multipath/obstacle fade lets the controller ride it out without stranding the vehicle on hailing while the station stays on the working rate.
   - **[F]** Dead-partner / mid-session station-reboot recovery is **already implemented via `PA4` (`token_pass_limit`)** in `src/active_objects/ao_telemetry.cpp:308–315` (`starcom_back_to_hail(true)`), matching `tools/stars_prox/spec/project_rulings_2026-12-09_step3_reconnect.md` (`J5`). Therefore **no `N10` extra action is added to `E85`**: `E85` remains book-pure, `PA4` handles dead-partner / station-reboot hail revert across all `8` FSK rates (Stage 3 gate), and adding any extra `E85` channel-change ruling requires **(User)** approval (`P-K3`).

---

## 5. Target CCSDS PICS & Cross-Book Compliance Closure Table

| Book | PICS / Clause IDs Targeted | Mechanism |
|---|---|---|
| **`211.2-B-3` (C&S)** | **`1` (`X85`)**, **`2` (`M`, `X86`)**, **`§3.5.5` (`R_cs`)**, **`6` (`O`, Time Tag)** | Continuous `PIO1` `DCLK`/`DATA` turn stream, `0x352EF853` Acq/Idle/Tail, bit-level `0xFAF320` sync, `§3.5.6`/`§3.6.8` ASM bit-23 clock capture (`8/8` Mandatory Supported). |
| **`211.1-B-4` (PHY)** | **`2.1–2.2` (`X72–X73`)**, **`4` (`M`, `§3.3.4` RHCP)**, **`6.1–6.4` (`M`, `X80–X83`)**, **`7` (`§3.4` as a whole in `X84`, per `N5`)** | `8` catalog rates (`2..256 kb/s`), **`915 MHz` RHCP outdoor/flight antennas (closing `PD2`; linear whips desk-only)**, Teensy 4 `DCLK` `< 0.1%` accuracy proof, `B3` ppm stability (`§3.4.1`), OTA Table `3-2`/`3-3` verification. Remaining exceptions: `PD1` (`915 MHz`), `PD3` (FSK vs PM), and whole `§3.4` (recording `§3.4.2–3.4.5` UHF PM N/A while proving `§3.4.1` crystal stability). |
| **`211.0-B-6` (Directives & SPDU)** | **`DLL-95/96/97` (`X38`)**, **`DLL-114` (`R-38`)**, **`DLL-23` (`O`)** | `SET TX/RX PARAMETERS` Data Rate (`§B1.2.6`, `Mode = 001`), multi-SPDU P-frame delimiting (`§6.7.3`), `Type 2 SPDU` CUC `TIME DISTRIBUTION` (`§3.2.4.4.3`). |
| **`211.0-B-6` (Source & Frame Validation)** | **`DLL-75, 77, 78, 85, 92, 108, 113, 165, 173, 174, 184`** (`11` `M` rows) | `RECEIVING_SCID_BUFFER`, `SET RECEIVING SCID BUFFER` (`§6.3.3.1.7`), `RECEIVING_PCID_BUFFER`, `Remote_PCID`, `Test_Source` (`§6.2.4.2`, `§6.6.1.2`), and full `§6.7.2` frame validation + negative tests. |
| **`211.0-B-6` (I/O, MIB & Notices)** | **`DLL-37..44` (size/scope), `DLL-39, 40, 46, 141, 142, 156, 167`** + test gaps **`DLL-131, 160, 176, 177, 179`** | `Maximum_Frame_Length` MIB (`DLL-167`), `Comm_Change_Waiting_Period` (`DLL-156`), separate Expedited/Seq RX queues & Port ID routing (`DLL-46`, `DLL-142`), radiated/transferred notices (`DLL-39/40/141`, fixing `DLL-82` PLCW reload), and tests for the 5 untested MIB rows. |
| **`211.0-B-6` (`§5` Timing Services)** | **`DLL-30..32`, `DLL-52..58`, `DLL-60`, `DLL-62..64`, `DLL-98`** (`13` `M` rows; `DLL-59`/`61` `O`) | `SENT_TIME_BUFFER`, `RECEIVE_TIME_BUFFER`, `Time Sample` (`DLL-98`), `§5.2` time-tag collection, and `§5.4` CUC TAI `TIME DISTRIBUTION` (`standards/TIME_STANDARD.md`). |
| **`133.0-B-2` (Space Packet)** | **`§4.1` Primary Header & APID Segmentation** | Unsegmented Space Packets (`APIDs 0x001/0x002/0x003/0x006`), per-APID sequence counters, exact Packet Data Length parity (`SpacePacketEndpoint<4>`). |
| **`301.0-B-4` (Time Codes)** | **`§3.2` CUC Unsegmented TAI (`P-field` + `T-field`)** | Unambiguous epoch correlation in `NavTm` and `Type 2 SPDU` CUC `TIME DISTRIBUTION` (`standards/TIME_STANDARD.md`, Stage 4a). |
| **`131.0-B-6` / `231.0-B-4` (Referenced FEC)** | **`131.0-B-6 §4.3, §8.4` (`K=7`, `LDPC`); `231.0-B-4 §6.2` (`255-bit` Randomizer)** | Used by `211.2-B-3 §3.4` (`conv.cpp`, `ldpc`, randomizer) when `S11`/`S6` channel coding is evaluated (Stage 0.5 / Stage 4b). |
| **`660.0-B-2` (XTCE Metadata)** | **Ground-Link Telemetry & Command Schema** | `rocketchip.xml` + `generate_mdb.py` parity oracle extended cleanly for APID `0x002` Link/Time telemetry (Stage 4a). |
| **`210.0-G-2` `[informative]` (Green Book)** | **Prox-1 Rationale, Scenarios & Worked Turn Models** | Consulted alongside `211.0-B-6`/`211.2-B-3` for `§5` timing correlation examples, half-duplex turn budgets, and reconnect edge scenarios. |

---

## 6. Ordered Stages, Push Rules, and Verification Gates

> **Safety-Critical Push Isolation Rule (`SESSION_CHECKLIST.md` `6b`, `SAFETY_CRITICAL_FILES.md`):** Radio driver and `AO_Radio` files belong to `[isolate:safety-critical]` and `[radio]` in `scripts/ci/firmware_paths.txt`. Every new `src/drivers/sx1276*`, `pio/sx1276_fsk_bitstream.pio`, and `src/active_objects/radio_gen/*` file must be registered in `[elf]`, `[radio]`, and `[isolate:safety-critical]` (with `SAFETY_CRITICAL_FILES.md` updated in step). Pure structural/move commits never mix with behavioral changes in the same push (`C-M3`). Safety-critical commits push isolated (`1` firmware commit per push), cross-agent reviewed, and pass two-board `pre_push_gate.py --bench` at `2 dBm`.

### Stage 0 — Bench Tooling Audit, `B3` Crystal Offset & Post-Item-4 LoRa Baseline
- **Scope:**
  - Complete the pre-FSK cross-agent review of `scripts/radio_link_bench/*`, `scripts/warm_reboot_audit.py`, and `scripts/ci/bench_record.py` (`AGENT_WHITEBOARD.md`), proving every check can fail on known-bad input.
  - Add read-only `RegFei` (`0x28–0x2A`) logging, ASM-miss / sync-loss / turnaround counters (`link_baseline.{h,cpp}`), and `LoRa BW500 SF7/8/9` rows (`radio_config_table.h`).
- **Exit Gate:**
  - Audit report filed in `docs/reports/`; `radio_link_bench.py --self-check` PASS.
  - `10 min` two-board `B3` LoRa `FEI` soak (`2 dBm`): measured TX–RX `ppm` offset and `ppm/min` drift recorded.
  - Three `300 s` two-board LoRa baseline runs at `2 dBm` (saved desk layout) establishing mean + run-to-run spread for all `§5.1` metrics.

### Stage 0.5 — Early Continuous-Mode Hardware Physics Spike, `PIO2 SM3` RF Kill & Teensy 4 Bring-Up (`DEV_MODE` / Scratch) (`C4`, `C8`, `K1`, `K2`)
- **Scope:**
  - **Mandatory Safety Prerequisite BEFORE first continuous-mode RF TX (`K1.3`):** Land and bench-verify `pio/rf_tx_kill.pio` (`PIO2 SM3`, `320 µs` LOW `kRadioRstPin` pulse, `kHardCeilingUs = 10.0 s` at `<= +17 dBm`) so the continuous-mode spike is protected by the CPU-independent hardware RF kill from the first test.
  - Implement minimal Teensy 4 `DCLK`/`DATA`/`DIO0` capture firmware (`tools/teensy_fsk_capture/`) and pass a **positive-control self-check** (known RP2350 PWM / bit-pattern pin output) before probing radio pins (`C8`). Note: Teensy's raw-`0xFAF320` wire oracle verifies **uncoded** captures only (`K2.2`).
  - Extend `src/diag/station_dio_bench.cpp` (`[not-safety-critical]` line `521` of `scripts/ci/firmware_paths.txt`, excluded from field ELFs; marked temporary scratch per `standards/CODING_STANDARDS.md`) using existing `rfm95w` SPI register writes + scratch `PIO1` `SM0`/`SM1` + `PIO2 SM3` safety kill to run `2 dBm` continuous-mode TX/RX (`S51` + `0x352EF853` + PLTUs):
    - **`S9` Carrier-Only & Acq check:** Measure `OOK -> FSK` transition cleanliness (`R2`) and direct `0x352EF853` bit-sync lock (`0` vs `2–3 B` `0x55` `D8` preamble, `R3`; also informs future Part 97 inter-turn OOK-CW feasibility).
    - **`S11` Zero-Run Edge check:** `200` `NavTm` + all-zero `243 B` / `2048 B` frames at `32` and `256 kb/s` verifying `0` `DCLK` bit slips under `DS §4.2.3.3` (`16-bit` rule -> resolves `R1` before Stage 2 driver/HSM work).
    - **`S12` / `S17` Shaping & Deviation check:** `BT = off / 1.0 / 0.5 / 0.3`; test `h = 0.5 / 1.0` at `<= 128 kb/s` and `h = 0.5` only at `256 kb/s` (`FDA = 64 kHz`, respecting `DS Table 7 p.15` `FDA + BRF/2 <= 250 kHz`, `C3`).
- **Exit Gate:** `PIO2 SM3` forced-hang RF kill test PASS before radio spike; dated Stage 0.5 physics spike report in `docs/reports/` settling `R1` (uncoded vs `211.2-B-3 §3.4.3` `K=7` in MVP), `R2`, `R3`, optimal `BT`/`h`, plus raw Teensy 4 uncoded wire captures exported for Stage 1A host replay (`C7.5`, `K2.2`).

### Stage 1A — `211.2-B-3` C&S Bitstream Engine & FSK-Critical Directives (Host-Only, Critical Path) (`C7`, `C9`, `C10`, `K2`)
- **Scope:**
  - Evaluate `STARS -backend c++` against the 4-question MCU filter; implement `CsTxStream` (`0x352EF853` Acq/Idle/Tail + PLTU + ASM-bit-23 / coded-symbol-edge index) and `CsRxSync` (`0..7` bit-phase hunt on decoded bits, `0-bit` unlocked / `1-bit` locked ASM tolerance, rewind-to-`ASM+1` on bad `TFVN`/`Length`/`CRC-32`, ASM-bit-23 offset) in `starcom/include/starcom/ccsds/cs_stream.h` and `starcom/src/ccsds/cs_stream.cpp`.
  - If Stage 0.5 `S11` triggers `R1` (`K=7, r=1/2`): wire `conv` upstream of `CsRxSync` (`§3.4.3.2 NOTE 2`), assert the exhaustive `G2`-inversion `max_run == 14 < 16` bound in `starcom/tests/unit/test_coding.cpp`, and latch egress `§3.5.6 b` on coded symbol `2 * asm_bit23_idx + 1` (Station RX up to `256 ksym/s`; Vehicle RX capped `<= 32 ksym/s`). If LDPC (`§3.4.4–3.4.5`) is used, add the `64-bit CSM` (`§3.6.2`) synchronizer ahead of `CsRxSync`.
  - Add FSK-critical `211.0-B-6` items only: `§B1.2.6` Data Rate codecs (`X38`) and dynamic per-modem `Maximum_Frame_Length` (`DLL-167`, `248 B` LoRa vs `2048 B` FSK).
- **Exit Gate:** Starcom MinGW (`--wrap=malloc` zero-heap trap) PASS, `clang-tidy` + `lizard` (`<= 60` NLOC, `CCN <= 20`) clean, host `ctest` PASS including `0..7` bit phases, burst bit-flips, **bit-insertion and bit-deletion slip recovery**, **inter-frame random noise (false-ASM immunity)**, and **replay of Stage 0.5 Teensy 4 uncoded wire captures** (plus Viterbi-decoded captures if `R1` enables `K=7`).

### Track P — Parallel Sans-I/O `211.0-B-6` PICS Core Closure — **COMPLETE (`dfadc678`, `2daebbb0`)** (`C9`)
- **Scope (`P2` landed `dfadc678`, `P1` landed `2daebbb0`):**
  - **P1 (Source & Multi-SPDU Validation — COMPLETE `2daebbb0`):** `RECEIVING_SCID_BUFFER`, `SET RECEIVING SCID BUFFER`, `RECEIVING_PCID_BUFFER`, `Remote_PCID`, `Test_Source`, `§6.7.2` frame validation + negative tests (`DLL-75, 77, 78, 85, 92, 108, 113, 165, 173, 174, 184, 188, 195`), and multi-SPDU P-frame delimiting (`R-38` / `DLL-114`).
  - **P2 (MIB, Notices & `§5` Timing Core — COMPLETE `dfadc678`):** `Comm_Change_Waiting_Period` (`DLL-156`), separate Expedited/Seq RX queues & Port ID routing (`DLL-46`, `DLL-142`), radiated/transferred notices (`DLL-39/40/141`), `SENT_TIME_BUFFER` / `RECEIVE_TIME_BUFFER`, `Type 2 SPDU` CUC `TIME DISTRIBUTION`, `MacNotify::time_distribution_rx` (`DLL-23, 30..32, 52..64, 98, 189`), and unit tests for `DLL-131/160/176/177/179`.
- **Exit Gate:** Starcom MinGW (`--wrap=malloc` zero-heap trap), `clang-tidy`, `lizard`, and `ctest` PASS across all Track P PICS requirements (`3/3` Starcom ctests; `1584/1584` `build_host` ctests).

### Stage 2 — Clean-Slate `sx1276` Driver, `PIO1`+DMA + `PIO2 SM3` Safety & `STARS` `AO_Radio` HSM (`C1`, `C3`, `C6`, `C7`, `K1`)
- **Sub-steps (separate isolated pushes: LoRa parity first, then FSK bring-up):**
  - **2a (`PIO` Budget, `PIO2 SM3` Kill & Bitstream Engine):** Update `docs/hardware/PIO_BUDGET.md` (retiring `"RF last-gasp beacon on PIO1"` per `OD-1` and assigning `PIO2 SM3` to `rf_tx_kill.pio`); implement `pio/sx1276_fsk_bitstream.pio` + `src/drivers/sx1276_pio_dma.{h,cpp}` (`GPIOBASE = 0` Vehicle / `16` Station, `A2 E9` safe `DIO2` switching, finite non-looping TX slices, `2 KiB` RX DMA ring + `rx_dma_overrun_count`, `PIO1` `DCLK`/IRQ ASM-trailing-edge timestamping, and `PIO2 SM3` integration with `kHardCeilingUs = 10.0 s` / `100 ms`).
  - **2b (Clean-Slate `sx1276` Driver):** Implement `sx1276_regs.h`, `sx1276_core.{h,cpp}` (`915 MHz` `ImageCal`, checked writes, `R-35`, `RegOcp = 0x31`, unconditional OEM `kHardCeilingUs` clamp `10.0 s`/`100 ms` + `+20 dBm` `99x` `1%` duty-cycle cooldown returning `kErrDutyCycleLimit`, early-boot `kRadioRstPin` reset; SDK WDT stays OFF per `R-21`), `sx1276_lora.{h,cpp}`, and `sx1276_fsk.{h,cpp}`; add host unit tests proving driver OEM limits (`kHardCeilingUs`, `+20 dBm` cooldown) cannot be bypassed; retire `rfm95w.{h,cpp}` and `rfm95w_airtime.cpp` with `SESSION_CHECKLIST.md` `5a` callee + doc walk.
  - **2c (`STARS` `AO_Radio` HSM):** Model `211.1-B-4` Tables `3-2`/`3-3` transceiver lifecycle in `tools/stars_radio/RadioTransceiver.plantuml`, generate `src/active_objects/radio_gen/*`, slim `ao_radio.{h,cpp}`, enforce per-modem `Maximum_Frame_Length` (`248 B` LoRa / `2048 B` FSK), and delete Stage 0.5 temporary spike hooks from `station_dio_bench.cpp` (keeping `rf_tx_kill.pio`).
- **Exit Gate (`2 dBm`, single channel `915 MHz`):**
  1. `sx1276_lora` passes `pre_push_gate.py --bench` (`12/12`) with zero regression before FSK default switch.
  2. Teensy 4 breadboard capture (`H1` / `6.3–6.4`): `DIO1` `DCLK` rate accuracy `< 0.1%` over `10,000` bits, clean `DIO2` turnaround, glitch-free `E9` reset, independent wire PLTU decode, and per-(rate, `BT`/`RxBw`) modem propagation delay calibration table (`C6`).
  3. **Continuous-mode CPU-independent safety gates (`C1`, `K1`):** `6a.3` forced-TX-timeout bench test (suppressing `S58` `Standby` AND skipping ARM disarm; proving **`PIO2 SM3` autonomously pulls `kRadioRstPin` LOW**, kills RF carrier, sets `PIO2` IRQ flag `2`, increments `tx_hard_timeout_faults`, and `AO_Radio` recovers) plus mid-TX reset test proving `main()` early `kRadioRstPin` silences TX immediately.
  4. **Driver confirmation of Stage 0.5 physics:** Confirm `S9`, `S11` (`0` slips, `rx_dma_overrun_count = 0`), and `S12/S17` (`h <= 1.0` at `<= 128 kb/s`, `h = 0.5` max at `256 kb/s`, `200` frames each).

### Stage 3 — Generated `8`-Rate FSK Catalog, MAC Timing Remap & `300 s` Acceptance Soak (`C3`, `C5`, `K2`, `K3`)
- **Scope:**
  - Land `tools/fsk_catalog/gen_fsk_catalog.py` (`2, 4, 8, 16, 32, 64, 128, 256 kb/s` + `4.8`/`38.4 kb/s` `DEV_MODE` bench points — or channel-symbol rates `R_cs <= 256 ksym/s` / `R_d <= 128 kb/s` info if `S11` enables `r = 1/2` coding), enforcing `FDA + BRF/2 <= 250 kHz` (`DS Table 7 p.15`), `0.5 <= 2*FDA/BRF <= 10`, and `BRF < 2 * RxBw`, plus a negative host `pytest` proving illegal tuples (such as `256 kb/s` with `h = 1.0`, or coded `256 kb/s` info = `512 ksym/s`) fail generation (`C3`, `K2.5`).
  - Replace interim `SET PL EXTENSIONS` catalog packing in `comm_catalog_map.{h,cpp}` with `211.0-B-6 §B1.2.6` `SET TX/RX PARAMETERS` (`Mode = 001`, closing `X38`; asymmetric rates per `Addendum A4`), keeping `1` modem-select bit in `SET PL EXTENSIONS` for OTA `LoRa <-> FSK` switching per `OD-3`.
  - Update `bearer_timing.{h,cpp}` (`Carrier_Only`, `Acquisition_Idle`, `Send_Duration`, `Tail_Idle`) and wire `§9.5` station listen-before-hail in `prox_link_session.{h,cpp}`; keep `E85` book-pure per `211.0-B-6 Table 6-10` / `§6.3.1.3.1` (`K3`, fades hold working channel) and rely on `PA4` (`token_pass_limit`) for dead-partner hail revert.
  - Enforce `§3.6(1)` **hard Part 15 unlicensed guard** inside safety-critical config/driver validation (`<= 2 dBm` desk / `§15.249` narrowband FSK; `<= +17 dBm` `LoRa BW500` DTS; no Part 97 unlock compiled in during FSK plan; host unit tests proving any `> 2 dBm` narrowband FSK request via profile, CLI, or OTA fails with `kErrRegulatoryLocked`). Dedicated per-node HAM unlock / callsign persistence in `kFlashRadioCfgSectorA/B` (`§3.6(2)`) is deferred to the post-FSK HAM/license pass.
- **Exit Gate — COMPLETE (2026-12-17, `bdc7bc32` / `fwtree 6745fdc5e931`):** `pre_push_gate.py --bench` (`vehicle 4/4`, `station 4/4`, `radio-link 14/14`) PASS; `scripts/stage3_fsk_bench.py` `36/36` PASS (`20-hop` sweep across all `8` rates `2..256 ksym/s`, asymmetric `256k/16k` + `DISARM`, forced TX timeout, `1.2 s` fade ride-out, `PA4` station-reboot hail revert from `256k`, `OD-3` FSK<->LoRa roundtrips, and `300 s` `64k/32k` FSK soak with `0` CRC errors, `514.7 us/B` vs LoRa `1257.4 us/B`, and `25.14%` vs `59.05%` vehicle duty cycle). See [2026-12-17_fsk-stage3-acceptance.md](../../reports/2026-12-17_fsk-stage3-acceptance.md).

### Stage 4 — `211.0-B-6 §5` Live Time Correlation & Continuous-Stream FEC Bench (`C6`, `C10`)
- **Scope:**
  - **4a (Timing Services — requires `Track P P2`):** Wire `PIO1` `DCLK`/IRQ ASM-bit-23 timestamps (or coded-symbol trailing edge per `K2.2`) + Teensy-calibrated per-(rate, `BT`/`RxBw`) modem delay offsets (correlated to TAI per `standards/TIME_STANDARD.md`) into `SENT_TIME_BUFFER` / `RECEIVE_TIME_BUFFER` and live `Type 2 SPDU` CUC `TIME DISTRIBUTION`; expose link/time correlation telemetry on APID `0x002` in `rocketchip.xml` (`660.0-B-2` XTCE).
  - **4b (`S6` Book FEC Bench — `C10`, `K2`):** Benchmark `211.2-B-3 §3.4.3` rate-1/2 `K=7` convolutional coding (downlink up to `256 ksym/s` = `128 kb/s` info on Station RX; uplink `<= 32 ksym/s` = `16 kb/s` info if enabled on Vehicle RX) and `§3.4.4–3.4.5` `LDPC(2048,1024)` + randomizer (`CSM` + Station RX decode) against uncoded FSK at equal information rate (`64 ksym/s` coded vs `32 kb/s` uncoded) using `LNA` lowest gain (`~36 dB` cut) + spacing. Set default `Transmitter Data Encoding` from measured FER.
- **Exit Gate — COMPLETE (2026-12-17, `da86975a`, `265258ee`, `bd023a04` + Stage 4b report):** `< 1 ms` end-to-end CUC time-tag correlation error across `2..256 ksym/s` (`-154..+163 us`, `scripts/stage4a_time_bench.py` `11/11` PASS); Yamcs XTCE parity PASS (`APID 0x002` `DiagTm`); `scripts/stage4b_fec_bench.py` `18/18` live RF points PASS (`ovr=0`, `100/100` for `K=7` and `LDPC` across all `6` LNA steps down to `G6 -48 dB`, `post-lora-restore` `DISARM ACK=True`); confirmed default `Transmitter Data Encoding = K=7, r=1/2` (`phy_encoding = 0x01U`). See [2026-12-17_fsk-stage4b-fec-bench.md](../../reports/2026-12-17_fsk-stage4b-fec-bench.md).

### Stage 5 — Master PICS, Datasheet/Doc Hygiene & Archival — **COMPLETE (`2026-12-17`, `47011a8a`)** (`C2`, `C9`, `K4`)
- **Scope Completed (`2026-12-17`):**
  - Full `Track P` (`dfadc678`, `2daebbb0`) closed; published Master PICS (`starcom/docs/PICS.md`) covering `133.0-B-2`, `211.0-B-6`, `211.1-B-4`, `211.2-B-3`, `301.0-B-4`, `131.0-B-6`, `231.0-B-4`, `660.0-B-2`, `210.0-G-2`; synced `starcom/docs/CONFORMANCE.md` (`182/196` `211.0-B-6`, `11/11` `211.2-B-3`, `4` Supported + `4` Accepted dev `211.1-B-4`) and rebuilt Navigator (`evidence.json`, `SHALL_MATRIX.md`, `index.html`).
  - Closed `2026-11-29` SX1276 claims audit (`D-1..D-9`, `B-U1..B-U14`) and Stage 2b `sx1276_*` doc hygiene across `HARDWARE.md`, `RF_COMPLIANCE.md`, `RADIO_TELEMETRY_STATUS.md`, `SAD.md`, `SCAFFOLDING.md`, `AO_ARCHITECTURE.md`, `RADIO_TESTING_RESULTS.md`, `starcom/docs/comparison.md`, and `starcom/docs/DESIGN.md`.
- **Bumped Off-Plan to `AGENT_WHITEBOARD.md` (Owner Decision, `2026-12-17` — Still Tracked To-Do):**
  - Outdoor **`T1` range walk** + **`T9` polarization roll check** (`915 MHz` RHCP antennas -> closes `211.1-B-4 §3.3.4` `PICS 4`; unlicensed `§15.249` `2–4 ksym/s` + `§15.247(a)(2)` `LoRa BW500` `+17 dBm` per `OD-2`; `+17 dBm` single-channel FSK awaits amateur license & `660 s` inter-turn ID soak per `K4`).
  - Optional **Teensy 4 wire `DCLK` rate capture** (`211.1-B-4 6.3–6.4`, `tools/teensy_fsk_capture/`, pending jumper wires; `§3.4.1` crystal `< 13 ppm` already measured in Stage 0 `B3`).
- **Exit Gate — PASS (`47011a8a`):** `full_tree_clang_tidy.sh` clean, `check_function_size_lizard.py` (`fail=0 review=0`), `verify_shelf.py` (`18/18`), `SPIN_OK_31`, `build_host` (`1584/1584`, incl. `scripts_verify_citations` & `ccsds_navigator_tests`), standalone `starcom` (`3/3`), and all 4 RP2350 builds (`check_elf_paths`, `check_field_elf_symbols`, `check_elf_budget`) PASS. (`pre_push_gate.py --bench` covers all firmware changes on `main`.)

---

## 7. Risk Register, Open Decisions, and Supersession Map

| ID | Risk | Detection Step | Re-Plan / Mitigation Trigger |
|---|---|---|---|
| `R1` | Uncoded `NavTm` zero runs (`>= 16` identical bits) slip SX1276 Bit Synchronizer (`DS §4.2.3.3`) | **Stage 0.5 `S11`** | Pull book-first `211.2-B-3` `O.1` channel coding into Stage 1A/2 (`C10`, `K2`): **(1) `211.2-B-3 §3.4.3` Convolutional `K=7, r=1/2`** (`G2` inversion proven by exhaustive 64-state trellis check to bound worst-case identical-symbol runs to **`14 < 16`** across ALL inputs, `0` book deviations; note `§3.4.3.2 NOTE 2` encodes ASM on air so Stage 3 catalog/Table 7 caps at `R_cs <= 256 ksym/s` = `R_d <= 128 kb/s`, egress tag uses coded symbol `2*bit23+1`, and RX Viterbi at `256 ksym/s` takes **`~41–68%` Core 0** [`4,096` butterflies/ms] -> Station RX only, or Vehicle RX capped `<= 32 ksym/s` `~6.8%`); **(2) `211.2-B-3 §3.4.4–3.4.5` `LDPC(2048,1024)` + `255-bit` book randomizer** (requires `64-bit CSM` sync ahead of decoder per `§3.6.2`; asymmetric Vehicle-TX / Station-RX only, `~23.5 KiB` RAM + tens of ms); **(3) Uncoded stream scrambler ONLY as a stated deviation** if both book options fail airtime/CPU gates (`211.2-B-3 §3.4.5` defines a randomizer solely for LDPC). |
| `R2` | `S51` `OOK -> FSK` mode switch glitches PLL or loses `> 1 ms` | **Stage 0.5 `S9`** | Drop `OOK` toggle and start `S51` directly in FSK `0x352EF853` Acquisition (recording `211.1-B-4 Table 3-2` carrier-only exception as before). |
| `R3` | `SX1276` Bit Synchronizer fails to lock directly on `0x352EF853` with `0` `0x55` bytes | **Stage 0.5 `S9`** | Prepend minimal `2–3 B` `0x55` (`16–24 bits >= 12 bits` DS min) at `S51` start and retain `D8` stated deviation. |
| `R4` | `B3` crystal offset + drift exceeds `2` / `4 kb/s` `RxBw` | Stage 0 `B3` / Stage 3 | Enable `AfcAutoOn` with wider `RegAfcBw` per `DS §4.2.3.5`, or gate `2`/`4 kb/s` out of catalog if crystal ppm exceeds filter bounds. |
| `R5` | `STARS -backend c++` emits heap, virtuals, or `lizard` violations | Stage 1A | Keep `STARS` QF/C for `AO_Radio` only (`Stage 2c`), and write `starcom::ccsds` `CsTxStream` / `CsRxSync` as flat table-driven C++ verified against a Python book oracle. |

### 7.1 Owner Decisions (`OD-1`..`OD-4`)

| ID | Trigger / Source | Decision Needed From User | Decision / Recommendation | Status |
|---|---|---|---|---|
| `OD-1` | `C1.5` (`PIO_BUDGET.md` L40) | Retire or strictly bound the candidate `"RF last-gasp beacon on PIO1"` so hung ARM cores cannot violate the hard TX timeout? | **Decision (User, 2026-12-16):** Retire `"RF last-gasp beacon on PIO1"` (most PIO ideas here are exploratory) so hard TX bounding has no conflicting autonomous TX. | **Closed (User, 2026-12-16)** |
| `OD-2` | `C2.2` (`§1.4`, Stage 5 `T1`) | Which legal authorization governs Stage 5 outdoor range walk toward `5.0 km` (`L3`)? | **Decision (User, 2026-12-16):** Run **unlicensed** (`§15.249` `-1.25 dBm` EIRP `2–4 kb/s` + `§15.247(a)(2)` `LoRa BW500` `+17 dBm`) now. Mark `+17 dBm` `16..256 kb/s` FSK L3 tests as gated on upcoming amateur license (Central TX is clear of `§97.303(n)(2)` & WSMR `241 km`; enables `<= 10 min` OOK-CW/ASCII callsign ID). | **Closed (User, 2026-12-16)** |
| `OD-3` | `C5.1` (`§4.3`, Stage 3) | How should LoRa vs FSK modem switching work? | **Decision (User, 2026-12-16):** Use boot / mission-profile default in Stage 2 bring-up, and keep OTA `LoRa <-> FSK` selection doable in Stage 3 via `1` modem bit in `SET PL EXTENSIONS` alongside `§B1.2.6` (`Mode = 001`); fall back to boot/compile-only if OTA adds fragility. | **Closed (User, 2026-12-16)** |
| `OD-4` | `C8.3` (`§3.2`, `Decision 9`) | Confirm replacing old `Decision 9 / D11` (`gusmanb` on unsoldered `KB2040`) with headered **Teensy 4** breadboard capture (`tools/teensy_fsk_capture/`)? | **Decision (User, 2026-12-16):** Adopt **Teensy 4** as primary analyzer (with Stage 0.5 positive-control check), keep headered **Forgix (`RP2354`-only mode)** as zero-solder backup (`T8` FPGA out of FSK scope), note on-hand **ESP32-S3 Feather** as portable field option, and retire unsoldered `KB2040` (`Decision 9 / D11`). | **Closed (User, 2026-12-16)** |

### 7.1A Review 2 Policy Guardrails (Awaiting User Only If Overridden)

| ID | Trigger / Source | Default In-Plan Behavior | Explicit `(User)` Override Boundary | Status |
|---|---|---|---|---|
| `P-K1` | `K1.4` (`PROBLEM_REPORTS.md` `R-21`) | Keep RP2350 SDK WDT **OFF** (`R-21`); `PIO2 SM3` (`pio/rf_tx_kill.pio`) enforces CPU-independent RF shutoff (`10.0 s` max). | Re-enabling the RP2350 SDK WDT requires explicit owner approval. | **Policy locked unless user overrides** |
| `P-K3` | `K3.3` (`§4.3`, `211.0-B-6 Table 6-10`) | Keep `E85` (`CARRIER_LOSS_TIMER`) book-pure (hold working channel for fades); `PA4` (`token_pass_limit`) handles station-reboot hail revert. | Adding any extra `Y := 0`, CVB clear, or hail revert to `E85` requires explicit owner approval. | **Policy locked unless user overrides** |
| `P-K4` | `K4.3` (`§1.4`, Part 97 future path) | Emit future Part 97 callsign ID only in MAC inter-turn gaps or session end (never inside an open continuous turn). | Keying OOK mid-turn in a way that drops `DCLK` and breaks the link requires explicit owner approval. | **Policy locked unless user overrides** |

### 7.2 Old-Plan & Addendum Supersession Map (`C8.1`)
Maps all tracked IDs from `docs/plans/historical/FSK_PIVOT_PLAN_2026-10-08.md` and `docs/plans/historical/FSK_PIVOT_PLAN_ADDENDUM_2026-11-25.md`:

| Old ID / Group | Disposition | New Target / Evidence |
|---|---|---|
| `0.1`, `0.2`, `0.4`, `0.5`, `0.9`, `0.12` (Pre-steps) | **Closed on `main` / Stage 0** | `R-78` `SPI1`, `DIO1`/`DIO2` (`station_dio_bench.cpp`), `B3` tooling (`Stage 0`), Item 3/4 baselines. |
| `0.3`, `B6`, `B7`, `H6` (Antenna match / pattern / **RHCP `PD2`**) | **Carried — RHCP closes `PICS 4`** | Hardware VNA/roll check + `915 MHz` **RHCP** antennas before `+17 dBm` / Stage 5 `T1` & `T9` outdoor range walk (`§1.2`, `§5`). |
| `0.6–0.8`, `0.10`, `0.11`, `0.13–0.15` (Old packet pre-steps) | **Superseded / Carried** | Packet FIFO pre-steps superseded by `§1.1`/`§4.1` continuous mode; safety/reset checks carried into `§3.5` Stage 2. |
| `N1` (`2–17/+20 dBm` clamp), `R-35`, `RegOcp` | **Closed on `main`** | Verified on `main` (`§2.1`). |
| `N2`, `N3` (SX1276 packet FIFO / `C-style` helper caps) | **Superseded** | Replaced by clean-slate `sx1276_*` + `PIO1` DMA (`Stage 2`). |
| `N4` (Part 15 / Part 97 compliance boundary) | **Carried** | `§1.4` legal table, `§3.6` compliance boundary, `OD-2 (User)`, and Stage 5 `RF_COMPLIANCE.md`. |
| `N5` (PICS `7` whole-`§3.4` exception wording) | **Carried verbatim** | `§5` (`211.1-B-4` row `7`, `X84`: exception against `§3.4` as a whole, proving `§3.4.1`). |
| `B2` (`DIO1/2`), `B4/B5` (`SPI1` contention) | **Closed on `main`** | `station_dio_bench.cpp` + `R-78` (`0cef2b33`). |
| `B3` (Crystal offset / `1 ppm/min`) | **Carried** | `§3.3`, Stage 0 (`FEI` soak), Stage 2 (`DIO1` GPS-window edge count). |
| `B8` / `T5` (Spectrum analyzer for Form C `>= 500 kHz` DTS) | **Carried — Blocked (parked)** | No spectrum analyzer available; Form C narrow/wide FSK DTS stays blocked, `LoRa BW500` covers `§15.247(a)(2)`. |
| `B9–B12` (Packet-mode airtime / FIFO / sync bench) | **Superseded / Carried** | Packet FIFO steps retired; continuous bitstream physics (`S9/S11/S12/S17`) carried in Stage 0.5 & Stage 2. |
| `G7–G8`, `G10–G13` (MAC/Session/Telemetry pre-FSK items) | **Closed on `main` / Carried** | Closed in Pre-FSK Items 3–4 (`Prox.c`, `ao_radio`, `prox_link_session`) or carried in `Track P` / Stage 3 (`PA4` hail revert). |
| `G9` (Part 97 launch-site legality, TX/NM box) | **Carried — OPEN** | `§1.4` (`47 CFR §97.303(n)(2)` WSMR/Spaceport America ban + `§97.313(g)` `50 W` cap + `§97.113(a)(3)`) & `OD-2 (User)`. |
| `P30–P36` (`AO_Radio` HSM, split COMM_CHANGE, SDUs) | **Closed on `main`** | Pre-FSK Item 3 (`88aec133..d5366356`) and Item 4 (`a7eaeb20..c8d60583`). |
| `P37` / `X38` (`§B1.2.6` rate codes) | **Carried** | `Stage 1A` (`starcom`) + `Stage 3` (`comm_catalog_map`). |
| `C14`, `C17` (`211.2-B-3` vs `211.2-B-4`/`P-3.2`) | **Carried** | `§1.6`: `211.2-B-3` (Oct 2019) normative; `211.2-P-3.2` `[draft]` info-only; Green + non-Prox-1 Blue books explicitly leveraged. |
| `D1, D3, D5, D8, D10, D13` (Decisions) | **Carried / Updated** | `D8` -> Stage 0.5 `S9`; `D10` -> Stage 0.5 `S11` / Stage 4b; `D13` (`§B1.2.6`) -> Stage 1A/3. |
| `D2, D4, D6, D7, D12, D14` (Packet-engine decisions) | **Superseded** | Packet FIFO (`RegPacketConfig2.DataMode=1`), `RegFifoThresh`, `CRC-16` workarounds replaced by `DataMode=0` `211.2-B-3` stream. |
| `D9 / D11` (`gusmanb` on `KB2040`) | **Superseded (Closed `OD-4`, User 2026-12-16)** | Teensy 4 primary breadboard analyzer + Forgix `RP2354`-only zero-solder backup + ESP32-S3 field option (`§3.2`); `KB2040` retired. |
| `H1–H10`, `Q1–Q40`, `S0–S17`, `T1–T9` | **Mapped across Stages 0..5** | `H1` -> Stage 0.5/2 Teensy 4; `S9/S11/S12/S17` -> Stage 0.5 & 2; `S6` -> Stage 4b; `T1/T9` -> Stage 5; `T5` -> Parked (`B8`); packet-FIFO `S*` & `Q*` superseded/closed via Item 3–4. |
| **Addendum `A1`** (`SpacePacketEndpoint` / `T1-F`, big-endian SDUs) | **Closed on `main`** | Pre-FSK Item 4 (`prox_link_session`, `rc_sdu_codecs`). |
| **Addendum `A2`** (`JPL STARS` MAC HSM & Transceiver HSM) | **Closed (`MAC`) + Carried (`Radio`)** | `tools/stars_prox/` closed on `main`; `tools/stars_radio/` carried in Stage 2c (`§4.2.1`). |
| **Addendum `A3`** (Continuous `DataMode=0` vs Packet evaluation) | **Closed / Promoted to Primary** | Adopted as primary architecture (`§1.1`, `§4.1`); packet-per-frame FSK retired. |
| **Addendum `A4`** (Asymmetric TX/RX rates via split `E64`/`E68`/`E69`) | **Closed (`MAC`) + Carried (`Catalog`)** | MAC split closed in Item 3; FSK catalog wiring carried in Stage 3. |
| **Addendum `A5`** (`915 MHz` `RegImageCal` & `2026-11-29` claims audit) | **Carried** | `§4.1.3` Stage 2b (`ImageCal`) + Stage 5 (`D-1..D-9`, `B-U1..B-U14` doc closure). |
| **Addendum `A6`** (Yamcs `660.0-B-2` XTCE MDB codegen) | **Closed (`0x001/003/006`) + Extended (`0x002`)** | Closed in Item 4; extended for APID `0x002` Link/Time in Stage 4a (`§4.2.4`). |
| **Addendum `A7`** (`211.0-B-6 §5` + `211.2-B-3 §3.5.6/§3.6.8` Timing) | **Carried** | `Track P P2` + Stage 2 `PIO1` `DCLK` capture + Stage 4a CUC TAI correlation. |

---

## 8. Cross-Agent Reviews

*(Reviewers: append `### Review N: <Agent/Model (Harness)>, <YYYY-MM-DD>` below without modifying Sections 1–7 or other reviews.)*

### Review 1: Claude Opus (Antigravity), 2026-12-16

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

### Review 2: Grok 4.7 (Cursor harness), 2026-12-16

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

## 9. Review Disposition Table

| ID | Reviewer | Severity | Summary | Decision / Action | Status |
|---|---|---|---|---|---|
| `C1` | Claude Opus R1 | Major (safety) | No hard TX limit in continuous mode; looping Idle DMA can make a stuck transmitter | **Accepted.** Added `§3.5` 4-layer stuck-TX design (independent `hardware/timer.h` alarm ISR asserting `kRadioRstPin`, finite non-looping TX DMA, early-boot + pre-watchdog `kRadioRstPin` pulse, continuous-mode `6a.3` gate) and verified `DS Table 26 p.62` `FromTransmit` nuance; **closed `OD-1` (User 2026-12-16: retire `PIO_BUDGET.md` last-gasp beacon)**. | Closed in plan (`OD-1` closed) |
| `C2` | Claude Opus R1 | Major | No legal path or link budget for fast rates; 256 kb/s does not close L3 under §15.249 | **Partially accepted; pushed back on `§97.303` / `G9`.** Added per-rate legal/L3 table (`§1.4`), qualified `§1.4`, gated `<= 10 min` OOK-CW/ASCII callsign ID on Part 97 opt-in, and **closed `OD-2` (User 2026-12-16: unlicensed `§15.249` + `LoRa BW500` now, `+17 dBm` fast FSK gated on upcoming amateur license; Central TX clear of `§97.303(n)(2)` & WSMR)**. **Rejected closing `G9`:** `50 W PEP` near WSMR is `47 CFR §97.313(g)`, whereas **`47 CFR §97.303(n)(2)` IS an outright amateur `902–928 MHz` ban** across TX/NM `31°41′–34°30′ N, 104°11′–107°30′ W` (covering Spaceport America) and `§97.113(a)(3)` bars commercial use; `G9` stays open for West TX/NM sites. | Closed in plan (`OD-2` closed; `G9` West TX/NM open) |
| `C3` | Claude Opus R1 | Major | `h = 1.0` at 256 kb/s breaks DS Table 7 (`FDA + BRF/2 <= 250 kHz`) | **Accepted.** Capped `h = 1.0` checks at `<= 128 kb/s` (`h = 0.5` max at `256 kb/s`) in Stage 0.5/Stage 2 and added Table 7 validation + negative host test in `tools/fsk_catalog/gen_fsk_catalog.py` (Stage 3). | Closed in plan |
| `C4` | Claude Opus R1 | Major | R1–R3 tested only after driver rewrite | **Partially accepted; pushed back on `CsRxSync` redesign claim.** Added `Stage 0.5` scratch `PIO1` continuous-mode spike (`station_dio_bench.cpp` + Teensy 4) to test `S9`, `S11`, and `S12/S17` before Stage 2 driver rewrite. **Clarified `CsRxSync` invariance:** per `211.2-B-3 §3.4.3.2`, `§3.4.4.1`, and `§3.6`, the `0xFAF320` PLTU + `0x352EF853` stream lives *above* channel coding, so Viterbi/LDPC feeds the exact same `CsRxSync` without redesigning Stage 1A. | Closed in plan |
| `C5` | Claude Opus R1 | Major | 2048 B frames vs LoRa 255 B; no OTA modem select; reboot carrier-loss recovery | **Accepted with code-verified sharpening on item 3.** Added `§4.3` per-modem `Maximum_Frame_Length` (`248 B` V-3 / `255 B` PLTU LoRa vs `2048 B` / `2055 B` FSK), documented `Sleep`-only `LongRangeMode` transition (`DS p.93, p.108, Table 28 p.67`), **closed `OD-3` (User 2026-12-16: keep OTA `LoRa <-> FSK` doable via `1` bit in `SET PL EXTENSIONS`, boot-only fallback if fragile)**, and targeted project ruling `N10` specifically to `E85` (`CARRIER_LOSS_TIMER` `S60 -> S2`), noting `PA4` (`token_pass_limit`) **already** reverts to `hail_cv` on `main` (`ao_telemetry.cpp:308–315`). | Closed in plan (`OD-3` closed) |
| `C6` | Claude Opus R1 | Major | DMA-count time tag ignores PIO FIFO + chip latency (`128 ms` at `2 kb/s`) | **Accepted.** Switched `§4.1` time tags to `PIO1` `DCLK`/IRQ ASM-bit-23 capture plus Teensy-measured per-(rate, `BT`/`RxBw`) chip latency offsets across Stage 2 and Stage 4a (`< 1 ms` at `2..256 kb/s`). | Closed in plan |
| `C7` | Claude Opus R1 | Major | False ASM on noise, bit slips, DMA overruns, no CPU budget | **Accepted.** Added rewind-to-`ASM+1` on bad `TFVN`/`Length`/`CRC-32`, `0-bit` unlocked / `1-bit` locked ASM tolerance, bit-slip (`ins/del`) + noise + Stage 0.5 capture-replay host tests, `rx_dma_overrun_count`, and verified RP2350 Core 0 (`150 MHz`) CPU/latency budget in `§3.4` (noting Core 1 owns `1 kHz` sensors on `main`). | Closed in plan |
| `C8` | Claude Opus R1 | Major (process) | Old open items dropped; N5 narrowed; `C17` unclear; Decision 9 reversed silently | **Accepted.** Added `§7.2` full old-plan + Addendum `A1..A7` supersession map, restored `N5` whole-`§3.4` wording for PICS row `7`, added `§1.6` stating `211.2-B-3` (Oct 2019) normative target (`C17`), and **closed `OD-4` (User 2026-12-16: Teensy 4 primary + Forgix `RP2354`-only zero-solder backup, Stage 0.5 positive-control check, `KB2040` retired)**. | Closed in plan (`OD-4` closed) |
| `C9` | Claude Opus R1 | Medium | Stage 1 blocks FSK on non-critical `211.0-B-6` DLL rows | **Accepted.** Split non-blocking `1b`/`1c` PICS work into parallel `Track P`, keeping `Stage 1A` lean on the FSK critical path (`CsTxStream`/`CsRxSync`, `§B1.2.6`, `Maximum_Frame_Length`). | Closed in plan |
| `C10` | Claude Opus R1 | Minor | R1 names uncoded scrambler before book coding options | **Accepted.** Listed `211.2-B-3 §3.4.3` `K=7` (`G2` inversion -> `0101...` edges on zero runs) and `§3.4.4–3.4.5` `LDPC` + randomizer first in Stage 4b and `§7 R1`, leaving uncoded scrambler strictly as a last-resort stated deviation. | Closed in plan |
| `K1` | Grok 4.7 R2 | Major (safety) | Stuck-TX kill is an ARM ISR; DMA stop leaves PA on; `kHardCeilingUs` unsourced; SDK WDT is off (`R-21`); Stage 0.5 transmits before kill exists | **Accepted in full.** Replaced ARM-ISR kill with CPU-independent **`PIO2 SM3` (`pio/rf_tx_kill.pio`, `<= 8` instructions fitting `PIO2`'s remaining `8/32` slots & `1` free SM, `GPIOBASE = 0` driving `kRadioRstPin`)** asserting `320 µs` LOW `NRESET`; set sourced `kHardCeilingUs = 10.0 s` (`<= +17 dBm`) / `100 ms` (`+20 dBm` opt-in); mandated kill before Stage 0.5 first RF TX (`§3.5`, `Stage 0.5`, `Stage 2`); kept SDK WDT OFF per `R-21` (`P-K1` **(User)** if overridden). | Closed in plan (`P-K1` boundary noted) |
| `K2` | Grok 4.7 R2 | Major | C4 closure contradicts `211.2-B-3 §3.4.3.2 NOTE 2`; LDPC needs CSM (`§3.4.4.5`); Viterbi CPU `7–10%` mismatches `4,096` butterflies/ms; coded `256 kb/s` fails Table 7 | **Accepted in full (`K2.1–K2.5`) + attached exact `G2` run-length proof.** Rewrote `§4.1` and `§7 R1` citing `NOTE 2` (ASM is encoded on air; `CsRxSync` runs only on decoded bits; egress tag uses coded symbol `2*bit23+1`; Teensy raw-`0xFAF320` hunt applies to uncoded only); added `64-bit CSM` (`§3.4.4.5`, `§3.6.2`) in front of LDPC; corrected `256 ksym/s` Viterbi Core 0 cost to **`~41–68%` (`4,096` butterflies/ms -> Station RX only; Vehicle coded uplink `<= 32 ksym/s` `~6.8%`)**; indexed coded catalog/Table 7 at channel-symbol rate `R_cs <= 256 ksym/s` (`R_d <= 128 kb/s` info); verified via exhaustive 64-state trellis check that `G2` inversion strictly bounds identical-symbol runs to **`14 < 16`** across all inputs (`§4.1`, `test_coding.cpp`). | Closed in plan |
| `K3` | Grok 4.7 R2 | Major | `N10` adds hail revert, `Y := 0`, and CVB clear to `E85`; `211.0-B-6 Table 6-10` & `§6.3.1.3.1` hold channel on fades; `PA4` already handles station reboot | **Accepted in full.** Removed `N10` (`Y := 0`, CVB clear, hail revert) from `E85` across `§4.3`, `OD-3`, `Stage 3`, `§7.2`, and `starcom/docs/CCSDS_FLOWCHART.md`; restored book-pure `E85` (`§6.3.1.3.1` fade hold) and used existing `PA4` (`ao_telemetry.cpp:308–315`, `J5`) for mid-session station-reboot hail revert (`P-K3` **(User)** if extra `E85` actions ever requested). | Closed in plan (`P-K3` boundary noted) |
| `K4` | Grok 4.7 R2 | Major | Future Part 97 `<= 10 min` OOK ID inside open continuous turns drops `DCLK`/`COP-P`; `300 s` soak misses `10 min` | **Accepted in full.** Confined future post-license Part 97 callsign ID strictly to MAC inter-turn / session-end gaps (`§1.4`, never inside open `S51->S50->S58` turns) and added a `> 10 min` (`660 s`) Part 97 soak gate if flights exceed `10 min` (`Stage 5`; otherwise Part 97 sessions `< 10 min` with session-end ID); unlicensed Stage 5 needs no ID (`P-K4` **(User)** if link-dropping mid-turn OOK ever wanted). | Closed in plan (`P-K4` boundary noted) |
