# Stage 0.5C FSK Continuous-Mode Physics Spike Report

**Date:** 2026-12-16  
**Branch / Baseline:** `main` (`cc16bac1`) + Stage 0.5C implementation  
**Plan Reference:** `docs/plans/active/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md` (`S9`, `S11`, `S12/S17`, `R1`, `R2`, `R3`)  
**Result JSON / Script:** `scripts/stage05_fsk_spike.py`  

---

## 1. Hardware Setup & Safety Guards

- **Vehicle TX (`02FBDDB8E1CA1281`, `COM5`):** Adafruit Feather RP2350 + RFM95W (`SX1276`), Continuous Mode (`RegPacketConfig2 = 0x00`), `DIO1 = GPIO26` (`DCLK`), `DIO2 = GPIO27` (`DATA`, driven on `PIO1`).
- **Station RX (`BEC71B8EDC6AEBD1`, `COM7`):** Adafruit Fruit Jam RP2350 + RFM95W (`SX1276`), Continuous Mode (`RegPacketConfig2 = 0x00`), `DIO1 = GPIO41` (`DCLK`), `DIO2 = GPIO42` (`DATA`) sampled on `PIO1` with `pio_set_gpio_base(pio1, 16)`.
- **RF Power & Watchdog:** Every TX run clamped output power to `+2 dBm` (`RegPaConfig = 0x80`, `RegPaDac = 0x84`) and armed the hardware `PIO2 SM3` RF TX kill timer (`rf_tx_kill_arm(planned_ms + 100, 2)`). **Zero kill trips (`kill = 0`)** occurred across the entire sweep.
- **Radio & OS Health:** Zero resets or QP assertions across both boards; non-blocking DMA transfers + `100 Hz` `dio_bench_pending_tick()` kept all Active Objects responsive. Both radios exited `[debug]` cleanly back into LoRa RX (`Audit: IQ=0x27(OK) CFG2=0x74 CRC=on LNA=0x23(OK)`).
- **Teensy 4.0 Logic Analyzer Note:** Teensy 4.0 (`COM9`, flashed with `TeensyLogicAnalyzer` SUMP) setup and cable check (`30/30` stress pass) are ready, while `DCLK`/`DATA` logic analyzer waveform captures are deferred until extra jumper wires arrive.

---

## 2. Crystal Offset, RSSI Trigger, and AFC Physics Finding

During initial `32000 bps, h = 0.5` (`fdev = ±8.0 kHz`) testing with AFC disabled (`RegRxConfig = 0x09`, `AfcAutoOn = 0`), the Station RX measured `fei = +6165 Hz` (~6.7 ppm inter-board crystal offset at `915 MHz`, within the `±10 ppm` crystal spec). Because `+6.165 kHz` consumes **77% of `±8.0 kHz`**, symbol `0` shifted near `-1.835 kHz` while symbol `1` shifted to `+14.165 kHz`, producing asymmetric `0 -> 1` slicing bias (`ok = 0/10, err = 6`; raw capture showed **25 `0->1` errors vs 0 `1->0` errors** across 16 ASM/idle windows).

Testing the three SX1276 startup modes revealed why:

1. **No AFC (`afc = 0`, `RegRxConfig = 0x09`):** Fails at `32 kbps, h = 0.5` (`0/10`), though passes at `256 kbps, h = 0.5` (`10/10`) where `+6.165 kHz` is only `9.6%` of `±64 kHz` deviation.
2. **RSSI-triggered AFC (`afc = 1`, `RegRxConfig = 0x19`):** Triggers AGC + AFC immediately upon `RssiThreshold` (`-90 dBm`) before real signal transitions or during noise/ramp, mis-tuning the AFC register (`0/10` at `32 kbps` and `0/10`–`9/10` at `256 kbps`).
3. **`PreambleDetect`-gated AGC+AFC (`afc = 2`, `RegRxConfig = 0x1E`, `RegPreambleDetect = 0xAA`, `RegAfcFei = 0x01`):** Holds off AFC/AGC until `2 B` of `0x55`/`0xAA` preamble is recognized (`irq1 = 0xDA`/`0xDB`), then centers the demodulator reliably (**`10/10, err = 0, slp = 0`** at both `32 kbps` and `256 kbps`).

---

## 3. Smoke & `S9` Acquisition Matrix (`R2` OOK->FSK, `R3` Preamble)

Payload: `pat = 0` (balanced PRBS-like bytes, `64 B`), `cnt = 10` frames per run, `BT = 0.5` (`bt = 2`), `h = 0.5`.

| Label | Rate (bps) | `pre` (B) | `ook` (ms) | `afc` Mode | `ok / cnt` | `err` | `slp` | `acq` | `asm` | `max_z` | `max_o` | RSSI (dBm) | `irq1` | `kill` |
|---|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|
| `smoke_32k_direct` | 32000 | 0 | 0 | 1 (RSSI+AFC) | 0/10 | 0 | 0 | 0 | 0 | 8 | 6648 | -44.0 | `0xd8` | 0 |
| `smoke_32k_pre8` | 32000 | 8 | 0 | 2 (Pre+AFC) | **10/10** | 0 | 0 | 18 | 10 | 38 | 121 | -44.0 | `0xdb` | 0 |
| `s9_32k_direct_noafc` | 32000 | 0 | 0 | 0 (No AFC) | 0/10 | 6 | 0 | 7 | 6 | 37 | 15 | -44.0 | `0xd8` | 0 |
| `s9_32k_direct_rssiafc` | 32000 | 0 | 0 | 1 (RSSI+AFC) | 0/10 | 0 | 0 | 0 | 0 | 6994 | 8 | -44.0 | `0xd8` | 0 |
| `s9_32k_pre3_rssiafc` | 32000 | 3 | 0 | 1 (RSSI+AFC) | 0/10 | 10 | 0 | 17 | 10 | 38 | 168 | -43.5 | `0xd8` | 0 |
| `s9_32k_pre3_preafc` | 32000 | 3 | 0 | 2 (Pre+AFC) | **10/10** | 0 | 0 | 18 | 10 | 38 | 324 | -41.5 | `0xda` | 0 |
| `s9_32k_pre8_preafc` | 32000 | 8 | 0 | 2 (Pre+AFC) | **10/10** | 0 | 0 | 18 | 10 | 38 | 194 | -40.0 | `0xdb` | 0 |
| `s9_32k_ook5ms_rssiafc` | 32000 | 0 | 5 | 1 (RSSI+AFC) | 0/10 | 0 | 0 | 0 | 0 | 36 | 161 | -38.5 | `0xd8` | 0 |
| `s9_32k_ook5ms_pre8afc` | 32000 | 8 | 5 | 2 (Pre+AFC) | **10/10** | 0 | 0 | 18 | 10 | 38 | 310 | -40.0 | `0xdb` | 0 |
| `s9_256k_direct_noafc` | 256000 | 0 | 0 | 0 (No AFC) | **10/10** | 0 | 0 | 17 | 10 | 38 | 1761 | -38.5 | `0xd8` | 0 |
| `s9_256k_direct_rssiafc` | 256000 | 0 | 0 | 1 (RSSI+AFC) | 4/10 | 5 | 1 | 17 | 9 | 38 | 2012 | -39.5 | `0xd8` | 0 |
| `s9_256k_pre3_rssiafc` | 256000 | 3 | 0 | 1 (RSSI+AFC) | 0/10 | 0 | 0 | 0 | 0 | 16 | 3527 | -39.0 | `0xd8` | 0 |
| `s9_256k_pre3_preafc` | 256000 | 3 | 0 | 2 (Pre+AFC) | **10/10** | 0 | 0 | 17 | 10 | 38 | 1819 | -40.0 | `0xda` | 0 |
| `s9_256k_pre8_preafc` | 256000 | 8 | 0 | 2 (Pre+AFC) | **10/10** | 0 | 0 | 18 | 10 | 38 | 3083 | -40.0 | `0xda` | 0 |
| `s9_256k_ook5ms_rssiafc` | 256000 | 0 | 5 | 1 (RSSI+AFC) | 9/10 | 1 | 0 | 18 | 10 | 1251 | 337 | -38.5 | `0xd8` | 0 |
| `s9_256k_ook5ms_pre8afc` | 256000 | 8 | 5 | 2 (Pre+AFC) | **10/10** | 0 | 0 | 18 | 10 | 38 | 1674 | -40.0 | `0xda` | 0 |

---

## 4. `S11` Zero-Run Stress & `R1` Evidence (`Uncoded` vs `K=7` / Randomizer)

Configured with `pre = 8, afc = 2, bt = 2 (BT = 0.5), h = 0.5`.

| Label | Pattern | Sent Frames | `ok` | `err` | `slp` | `acq` | `asm` | `max_z` (bits) | `max_o` (bits) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `s11_32k_nav` | `pat = 1` (nav zeros, 48-zero runs) | 200 | **6** | 194 | 2 | 240 | 200 | 55 | 287 |
| `s11_256k_nav` | `pat = 1` (nav zeros, 48-zero runs) | 200 | **2** | 198 | 0 | 240 | 200 | 56 | 4871 |
| `s11_32k_z243` | `pat = 2` (243 x `0x00`) | 20 | **0** | 20 | 0 | 60 | 20 | 1970 | 312 |
| `s11_256k_z243` | `pat = 2` (243 x `0x00`) | 20 | **0** | 20 | 0 | 60 | 20 | 1962 | 2532 |
| `s11_32k_z2048` | `pat = 3` (2048 x `0x00`) | 12 | **0** | 12 | 0 | 44 | 12 | 16647 | 309 |
| `s11_256k_z2048` | `pat = 3` (2048 x `0x00`) | 12 | **0** | 12 | 0 | 44 | 12 | 16581 | 2895 |

**Root Cause (Bit-Level Proof):** Inspecting `test/data/fsk_stage05_256k_nav.bin` at bit offsets past the `0x352EF853` ASM showed clean byte alignment up through `idx = 33` (`0xFA 0x1F`), followed by a **+2-bit clock slip inside the 48 consecutive `0` bits (`idx 34..39`)**:
- Expected bytes `40..41`: `0x22 0x47` -> Received: `0x08 0x91` (`0x2247 >> 2` with `0b11` trailing into byte 42 `0xC0`).
- Expected bytes `48..49`: `0x4A 0x6F` -> Received: `0x12 0x9B` (`0x4A6F >> 2` with `0xC0` in byte 50).

Because SX1276 Continuous Mode runs `BitSyncOn = 1` over raw NRZ bits without transitions, runs as short as **48 zero bits** cause bit-synchronizer drift (`0..3%` pass rate), whereas transition-rich PRBS frames (`pat = 0`) achieved **`100%` (`err = 0, slp = 0`)**. Uncoded non-randomized telemetry is therefore physically unsafe on this radio.

---

## 5. `S12 / S17` Gaussian Shaping (`BT`) & Modulation Index (`h`) Sweep

Configured with `pre = 8, afc = 2, pat = 0 (PRBS), cnt = 20` per point.

| Rate (bps) | `h` | `bt = 0` (None) | `bt = 1` (`BT = 1.0`) | `bt = 2` (`BT = 0.5`) | `bt = 3` (`BT = 0.3`) |
|---:|---:|---:|---:|---:|---:|
| 32000 | 0.5 | 20/20 (`err=0`) | 20/20 (`err=0`) | **20/20 (`err=0`)** | 17/20 (`err=3, slp=3`) |
| 32000 | 1.0 | 20/20 (`err=0`) | 20/20 (`err=0`) | 20/20 (`err=0`) | 20/20 (`err=0`) |
| 128000 | 0.5 | 20/20 (`err=0`) | 20/20 (`err=0`) | **20/20 (`err=0`)** | 19/20 (`err=1`) |
| 128000 | 1.0 | 20/20 (`err=0`) | 20/20 (`err=0`) | 20/20 (`err=0`) | 20/20 (`err=0`) |
| 256000 | 0.5 | 20/20 (`err=0`) | 20/20 (`err=0`) | **20/20 (`err=0`)** | **4/20 (`err=16, slp=3`)** |

**Observation:** `BT = 0.3` (`bt = 3`) with `h = 0.5` degrades across every bit rate and collapses at `256 kbps` (`4/20`, `slp = 3`) due to severe inter-symbol interference. **`BT = 0.5` (`bt = 2`) with `h = 0.5`** achieves `20/20, err = 0, slp = 0` at all three rates while preserving tighter spectral shaping than `BT = 1.0` or unshaped FSK.

---

## 6. Stage 0.5C Engineering Decisions (`R1`–`R3`, `BT`/`h`)

| Item | Verdict | Evidence & Design Consequence |
|---|---|---|
| **`R1` Coding** | **Enable transition-guaranteeing coding (CCSDS `K=7, r=1/2` w/ `G2` inversion)** | `S11` proved uncoded nav-zeros fail at `32k` (`6/200`) and `256k` (`2/200`) due to SX1276 `BitSyncOn` drift in 48-zero-bit runs. CCSDS `211.2-B-3` `K=7, r=1/2` with `G2` inversion bounds zero-runs to `<= 14` symbols and adds ~5 dB coding gain. *(Alternative if `OD-1` selects 2x raw bitrate over coding gain: mandatory CCSDS `131.0-B` TM pseudo-randomizer on uncoded frames.)* |
| **`R2` OOK->FSK** | **PASS (`10/10` at `32k` & `256k`)** | Live switching from `OOK` (`kOpTxOok`, `5 ms` mark) to `FSK` (`kOpTxFsk`) with `0x55` preamble yielded `10/10, err = 0, slp = 0`. Wait duration of PA ramp + `0x55` settle is absorbed cleanly before `0x352EF853`. |
| **`R3` Preamble & AFC** | **Prepend `0x55` preamble (`4–8 B`) + `PreambleDetect` AFC** | `RegRxConfig = 0x1E`, `RegPreambleDetect = 0xAA` passed `10/10` at both `32k` (`pre3` & `pre8`) and `256k` (`pre3`: `acq=17`, `pre8`: `acq=18`). Direct `0x352EF853` (`pre=0`) fails at `32k` (`0/10` without AFC, `0/10` with RSSI AFC). Recommend **`4–8 B` `0x55`** before the `0x352EF853` ASM block. |
| **`S12/S17` `BT` & `h`** | **`BT = 0.5` (`RegPaRamp[6:5] = 10`, GFSK) + `h = 0.5`** | Clean `20/20, err = 0, slp = 0` at `32k`, `128k`, and `256k`; avoids `BT = 0.3` ISI collapse (`4/20` at `256k`). |

---

## 7. Saved Raw Captures

- `test/data/fsk_stage05_32k_prbs.bin` (`1840 B`) — `32 kbps`, `BT = 0.5`, `h = 0.5`, `pre = 8`, `pat = 0` (`10/10` valid PLTUs).
- `test/data/fsk_stage05_256k_nav.bin` (`4096 B`) — `256 kbps`, `BT = 0.5`, `h = 0.5`, `pre = 8`, `pat = 1` (captures the `+2`-bit `BitSyncOn` slip inside 48-zero-bit nav runs).
