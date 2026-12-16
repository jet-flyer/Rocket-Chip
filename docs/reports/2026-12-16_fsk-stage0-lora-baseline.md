# Stage 0 Two-Board LoRa Baseline Report (3 x 300 s)

**Date:** 2026-12-16
**Plan:** [FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md](../plans/active/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md) (Stage 0)
**Firmware Commit:** `b9fc6fa2` (`flight-d0f3e350` during capture; reordered cleanly after I2C refinement `7c8ef76e`)
**Push-Gate Reference:** `pre_push_gate.py --bench` **PASS** (`vehicle 4/4`, `station 4/4`, `radio-link 14/14 PASS`, key `47c521166b3d`, Vehicle `13/13` clean on 1st warm reset after `bitbang_stop()` fix; `7c8ef76e` additionally passed `10/10` consecutive staggered unquiesced `picotool reboot -f` active Vehicle boots with `Hardware: 13/13 OK` and rising `I=`/`B=` counts)
**Runner:** [stage0_baseline.py](../../scripts/stage0_baseline.py) (`--mode baseline --duration 300 --runs 3`)
**Raw Artifacts:** `logs/soak/stage0_lora_baseline/` (`veh_raw.log`, `stn_raw.log`, `summary.json`, `summary.md`)

---

## 1. Test Setup & Hardware State

- **Boards:**
  - Vehicle: Adafruit Feather RP2350 + RFM95W FeatherWing (`02FBDDB8E1CA1281`, `COM5`)
  - Station: Adafruit Fruit Jam + RFM95W (`BEC71B8EDC6AEBD1`, `COM7`)
- **Desk Layout & Power:** Saved standard desk layout, `915 MHz`, **`2 dBm` PA_BOOST verified on both ends** (`PA: 2 dBm (reg)`). DIO1/DIO2 FSK jumpers are not yet active in firmware.
- **LoRa Configuration (`CFG`):** `BW=250 kHz`, `SF=7`, `CR=5` (`4/5`), `nav=10 Hz`, `pwr=2 dBm`, `8-symbol` preamble. Useful nav SDU: `51 B` (`69 B` on-air PLTU); station PLCW report PLTU: `14 B`.
- **Execution:** Three consecutive `300.0 s` live windows (`RATE` spans `~301.9–302.1 s` across `t` + `q/d/z` boundary queries), with no reboot between runs and live Station ANSI pad logging `RSSI`, `SNR`, `Pkts`, `Seq`, and `COP-P lock` continuously.

---

## 2. Three-Run Baseline Metrics & Spread (`§5.1` + `LINK_EXT` + `FEI`)

| Metric | Run 1 | Run 2 | Run 3 | Mean | Spread (min–max, stdev) |
|---|---:|---:|---:|---:|---|
| **Frame delivery (Downlink)** | | | | | |
| Vehicle `TX sent` delta | `2987` | `2988` | `2995` | `2990.0` | `2987–2995` (`4.36`) |
| Station `RX pkts` delta (`rx_crc_ok`) | `2938` | `2942` | `2959` | `2946.3` | `2938–2959` (`11.15`) |
| Missing radio frames (`veh_tx - stn_rx`) | `49` | `46` | `36` | `43.7` | `36–49` (`6.81`) |
| Downlink frame loss (%) | `1.64%` | `1.54%` | `1.20%` | **`1.46%`** | `1.20–1.64%` (`0.23%`) |
| Station `CRC err` delta | `39` | `44` | `32` | `38.3` | `32–44` (`6.03`) |
| Station `LINK missing` (seq gap) | `40` | `45` | `34` | `39.7` | `34–45` (`5.51`) |
| Pad `Seq` missed / longest drop run | `39` / `2` | `45` / `2` | `34` / `1` | `39.3` / `1.67` | missed `34–45`, run `1–2` |
| **Frame delivery (Uplink)** | | | | | |
| Station `station_tx` delta | `304` | `302` | `306` | `304.0` | `302–306` (`2.00`) |
| Vehicle `RX pkts` delta (`CRC err = 0`) | `303` | `304` | `304` | `303.7` | `303–304` (`0.58`) |
| Uplink loss (%)* | `0.33%` | `-0.66%` | `0.65%` | `0.11%` | `-0.66% to +0.65%` (`0.69%`) |
| Vehicle `LINK missing` / `crc_fail` | `0` / `0` | `0` / `0` | `0` / `0` | `0` / `0` | Exact `0` across all 3 runs |
| **TX faults** | | | | | |
| `tx_busy_drop` / `tx_hold_replace` | `0` / `0` | `0` / `0` | `0` / `0` | `0` / `0` | Exact `0` across all 3 runs |
| `tx_consec_fail` (end) / `tx_start - tx_done` | `0` / `0` | `0` / `0` | `0` / `0` | `0` / `0` | Exact `0` across all 3 runs |
| **Signal (Station Pad fresh paints)** | | | | | |
| `RSSI` mean (`n = 2818 / 2792 / 2827`) | `-67.08 dBm` | `-69.30 dBm` | `-69.81 dBm` | **`-68.73 dBm`** | `-69.81 to -67.08 dBm` (`1.45 dB`; per-pkt min `-91`, max `-59`) |
| `SNR` mean | `+6.12 dB` | `+6.40 dB` | `+6.66 dB` | **`+6.39 dB`** | `+6.12 to +6.66 dB` (`0.27 dB`; per-pkt min `-5`, max `+8`) |
| **Air time & Throughput** | | | | | |
| LoRa `ToA` nav (`69 B`) / report (`14 B`) | `64.128 ms` / `23.168 ms` | `64.128 ms` / `23.168 ms` | `64.128 ms` / `23.168 ms` | `64.128 ms` / `23.168 ms` | Fixed (`rfm95w_airtime_us` BW250 SF7 CR4/5) |
| Air time per useful payload byte (`51 B`) | `1257.4 us/B` | `1257.4 us/B` | `1257.4 us/B` | **`1257.4 us/B`** | Exact constant (`64128 / 51`) |
| Vehicle / Station `LINK air_ms` delta | `178116` / `7043 ms` | `178221` / `6997 ms` | `178670` / `7089 ms` | `178336` / `7043 ms` | Veh `294 ms`, Stn `46 ms` stdev |
| Delivered payload throughput (`stn_rx * 51 / span_s`) | `499.46 B/s` | `500.14 B/s` | `503.03 B/s` | **`500.88 B/s`** | `499.46–503.03 B/s` (`1.90 B/s`) |
| Offered `nav_submit` rate | `8.81 Hz` (`2659`) | `8.81 Hz` (`2661`) | `8.83 Hz` (`2668`) | `8.82 Hz` | `8.81–8.83 Hz` (`0.01 Hz`) |
| Delivered RX rate / Vehicle TX rate / Station TX rate | `9.79` / `9.90` / `1.01 Hz` | `9.81` / `9.89` / `1.00 Hz` | `9.86` / `9.92` / `1.01 Hz` | `9.82` / `9.90` / `1.01 Hz` | `<= 0.04 Hz` stdev |
| Vehicle / Station RF duty cycle | `59.01%` / `2.33%` | `59.00%` / `2.32%` | `59.15%` / `2.35%` | **`59.05%` / `2.33%`** | Veh `0.09%`, Stn `0.02%` stdev |
| **Turnaround, RX window & ASM (`LINK_EXT`)** | | | | | |
| Station `rx_win_miss` delta / `turn_n` delta | `0` / `152` | `0` / `151` | `0` / `152` | **`0.0` / `151.7`** | `0` miss (`turn_n 151–152`) |
| Station run-avg / boot-max turnaround | `144.8 ms` / `639.4 ms` | `143.8 ms` / `639.4 ms` | `145.1 ms` / `639.4 ms` | **`144.6 ms`** / `639.4 ms` | `143.8–145.1 ms` (`0.66 ms` stdev) |
| Vehicle `rx_win_miss` delta / `turn_n` delta | `1` / `152` | `1` / `152` | `0` / `152` | **`0.67` / `152.0`** | `0–1` miss (`turn_n = 152`) |
| Vehicle run-avg / boot-max turnaround | `78.3 ms` / `1930.1 ms` | `75.7 ms` / `1930.1 ms` | `77.1 ms` / `1930.1 ms` | **`77.0 ms`** / `1930.1 ms` | `75.7–78.3 ms` (`1.33 ms` stdev) |
| Vehicle / Station `asm_miss` delta | `0` / `0` | `0` / `0` | `0` / `0` | `0` / `0` | N/A for LoRa (confirmed `0`) |
| **Command path & COP-P sync** | | | | | |
| `COP-P lock` end (Veh / Stn) | `True` / `True` | `True` / `True` | `True` / `True` | `3/3 PASS` | Uninterrupted lock (`copp_rtx = 0`, `copp_sync_loss = 0`) |
| **Board cost (`diag`) & FEI** | | | | | |
| `AO_Radio` queue high-water (Veh / Stn, depth=16) | `4` / `3` | `4` / `3` | `4` / `3` | `4` / `3` | Constant `0` spread |
| `MSP` depth / `RcLog` dropped (Veh & Stn) | `0 B` / `0 B` | `0 B` / `0 B` | `0 B` / `0 B` | `0 B` / `0 B` | `0` dropped bytes across all 3 runs |
| Vehicle `FEI` (start -> end ppm) | `+4.2 -> +4.2` | `+4.2 -> +4.2` | `+4.2 -> +4.2` | `+4.20 ppm` | Flat across all 3 runs (`~+3.84 kHz`) |
| Station `FEI` (start -> end ppm) | `-4.1 -> -5.4` | `-4.2 -> -4.2` | `-4.2 -> -4.2` | `-4.38 ppm` | Matches `B3` `10 min` soak (`-3.78 to -4.92 kHz`) |

*\*Uplink loss Run 2 (`-0.66%`, `304` Vehicle RX vs `302` Station TX) comes from the ~0.4 s polling skew between Vehicle CLI `t` and Station CLI `t`; Vehicle `LINK missing = 0` and `LINK crc_fail = 0` on all 3 runs.*

---

## 3. Baseline Takeaways for FSK Acceptance Comparison (`§5.1`)

1. **Tight run-to-run repeatability:** Downlink delivery rate (`98.36%–98.80%`, `1.46% ± 0.23%` loss), vehicle RF duty (`59.05% ± 0.09%`), and turnaround latency (`144.6 ± 0.7 ms` station, `77.0 ± 1.3 ms` vehicle) are tightly bounded across all three `300 s` runs.
2. **Primary FSK comparison targets:**
   - **Air time & duty cycle:** Cut air time per useful byte (`1257.4 us/B` at LoRa `BW250 SF7`) and vehicle `59.05%` duty cycle sharply while eliminating `1.46%` half-duplex collision/CRC loss.
   - **Zero regression gates:** Maintain `<= 1.46%` (± spread) frame loss, `0` `tx_busy_drop`/`tx_consec_fail`, `<= 1` `rx_win_miss` per `300 s`, `<= 4` `AO_Radio` queue high-water, and `0` `copp_sync_loss`.
3. **Stage 0 Exit Gate Status:** **PASS** (tool audit filed, `pre_push_gate.py --bench` `14/14 PASS`, `10 min` `B3` `FEI` soak filed, and `3 x 300 s` LoRa baselines recorded).
