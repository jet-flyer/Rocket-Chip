# Stage 3 Two-Board FSK Continuous-Bitstream Acceptance Report

**Date:** 2026-12-17
**Plan:** [FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md](../plans/active/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md) (Stage 3 / Stage 3b)
**Firmware Commit:** `bdc7bc32` (`flight-bdc7bc32`, firmware tree `6745fdc5e931`)
**Push-Gate Reference:** `pre_push_gate.py --bench` **PASS** (`vehicle 4/4 PASS`, `station 4/4 PASS`, `radio-link 14/14 PASS`, key `fb912000b1b9`, `elapsed: 98.5s`, `0` unplanned reboots)
**Runner:** [stage3_fsk_bench.py](../../scripts/stage3_fsk_bench.py) (**`36/36 PASS`**, `all_ok: true`, `8m57s`)
**Raw Artifacts:** `logs/soak/stage3_fsk_acceptance/` (`summary.json`, `veh_raw.log`, `stn_raw.log`, `stn_raw.log.reboot1.txt`)

---

## 1. Test Setup & Hardware Configuration

- **Boards & Serials:**
  - Vehicle: Adafruit Feather RP2350 (`02FBDDB8E1CA1281`, `COM5`) — SX1276 `#3231` (`2 dBm` verified on both ends)
  - Station: Adafruit Fruit Jam (`BEC71B8EDC6AEBD1`, `COM7`) — SX1276 `#3072` (`2 dBm` verified on both ends)
- **Modulation & Coding:** Continuous-mode FSK/GFSK (`RegPacketConfig2` `DataMode=0`, `BT=0.5`, `K=7, r=1/2` `conv_k7_r12` coded channel stream over `PIO1` + `DMA` on `DIO1/DIO2`), Part 15 desk cap `<= 2 dBm`, `OD-3` OTA modem switch (`LoRa <-> FSK`), and `§B1.2.6` (`Mode=001`) asymmetric/symmetric rate switching across all `8` catalog rates (`2..256 ksym/s`).
- **SPI Health:** `0` `register read-back mismatch` log lines across `veh_raw.log`, `stn_raw.log`, and `stn_raw.log.reboot1.txt`.

---

## 2. Stage 3 Functional & Recovery Gate Results (`36/36 PASS`)

| Suite Phase | Steps | Result | Observed Evidence (`summary.json`) |
|---|---|---|---|
| **Baseline & `OD-3` LoRa -> FSK** | `init-lora-2dBm`, `od3-lora-to-fsk-32k`, `od3-fsk-32k-disarm` | **PASS (3/3)** | Initial LoRa `2 dBm` + `DISARM ACK` (`seq=1`); `OD-3` switch to `FSK 4(32k)/4(32k)` (`ovr=0`, `tx 902->931`, `rx 900->926`, `2 dBm`); `DISARM ACK` (`seq=2`) at `-57 dBm / 0 dB`. |
| **`20-Hop` `8`-Rate Sweep (`2..256k`)** | `fsk-hop-01-64k` .. `fsk-hop-20-2k`, `fsk-20hop-disarm` | **PASS (21/21)** | All `20` hops across `2, 4, 8, 16, 32, 64, 128, 256 ksym/s` passed with `ovr=0` on both boards, `2 dBm OK`, advancing TX/RX packet counters, followed by `DISARM ACK` (`seq=3`) at `2k`. |
| **Asymmetric `256k/16k` + `DISARM`** | `fsk-asymmetric-256k-16k`, `fsk-asymmetric-disarm-ack` | **PASS (2/2)** | Vehicle `7(256k)/3(16k)` `ovr=0`, Station `3(16k)/7(256k)` `ovr=0`, `tx 1812->1837`, `rx 1804->1832`; `DISARM ACK` (`seq=4`) at `-58 dBm / 0 dB`. |
| **Forced TX Timeout (`6a.3` / `PIO2 SM3`)** | `forced-tx-timeout`, `fsk-forced-timeout-disarm` | **PASS (2/2)** | Fired after `0.35s` (window `2.0s`); `tx 1871->1934`, `fail 0->0`, `stn Pkts 1881->1920`, `COP-P lock` preserved both ends; post-timeout `DISARM ACK` (`seq=5`). |
| **`1.2 s` Brief Fade Ride-Out (`E85`)** | `fsk-brief-fade-rideout` | **PASS (1/1)** | `0` hail reverts during `1.2 s` fade; held `FSK 7/3` (`256k/16k`) with `ovr=0`; post-fade `DISARM ACK` (`seq=6`) at `-58 dBm / 0 dB`. |
| **`PA4` Station-Reboot Hail Revert (`K3`)** | `fsk-pa4-station-reboot-from-256k` | **PASS (1/1)** | Station rebooted via `picotool -f` (`Uptime 266s -> 5s`); Vehicle logged `[SC] token pass limit, back to hail` from `256k/16k`, relinked on LoRa hail, and completed `DISARM ACK` (`seq=0`) at `-62 dBm / 6 dB`. |
| **`OD-3` FSK -> LoRa Roundtrip** | `od3-fsk-32k-before-lora`, `od3-fsk-to-lora-roundtrip` (x2) | **PASS (3/3)** | Verified `FSK 32k -> LoRa idx=2` both before and after the `300 s` soak (`2 dBm=True`, `DISARM ACK` `seq=1` and `seq=2`). |
| **`300 s` Continuous FSK Soak (`64k/32k`)** | `soak-setup-32k`, `soak-setup-64k-32k`, `fsk-300s-soak-2dBm` | **PASS (3/3)** | `300.0 s` soak at `FSK 5(64k) Vehicle TX / 4(32k) Station TX` @ `2 dBm` passed all `§5.1` acceptance criteria (Section 3). |

---

## 3. `300 s` FSK Soak (`64k/32k`) vs. Stage 0 LoRa Baseline (`BW250 SF7`)

Comparison against [2026-12-16_fsk-stage0-lora-baseline.md](2026-12-16_fsk-stage0-lora-baseline.md) (`3 x 300 s` mean at `2 dBm`, same desk setup):

| Metric | Stage 0 LoRa Mean (`3 x 300 s`) | Stage 3 FSK Soak (`64k/32k`, `300.0 s`) | Comparison / Status |
|---|---|---|---|
| **Vehicle `TX sent` delta** | `2990.0` | `3031` | **Higher cadence (`10.06 Hz` vs `9.90 Hz`)** |
| **Station `RX pkts` delta (`rx_crc_ok`)** | `2946.3` | `3034` | **Zero lost downlink frames** |
| **Downlink loss (%)** | `1.46%` (`38.3` CRC err, `39.7` missing) | **`-0.10%` (`0` CRC err, `0` LINK missing, `0` pad seq missed)** | **Beats baseline (`0` loss / `0` CRC err)** |
| **Longest pad drop run** | `1.67` pkts (`1–2`) | **`0` pkts** | **Zero consecutive drops** |
| **Uplink (`stn_tx` / `veh_rx` / CRC err)** | `304.0` / `303.7` / `0` (`0.11%`) | `310` / `308` / `0` (`0.65%`, `veh_link_missing=0`, `copp_rtx=0`) | **Clean (`0` LINK missing, `0` RTX)** |
| **`tx_busy_drop` / `tx_hold_replace` / `tx_consec_fail`** | `0` / `0` / `0` | **`0` / `0` / `0`** | **Exact `0`** |
| **Time on air (`nav` / `report`)** | `64.128 ms` / `23.168 ms` | **`26.250 ms` / `25.000 ms`** | **`2.44x` shorter nav ToA** |
| **Air time per useful byte (`51 B`)** | `1257.4 us/B` | **`514.7 us/B`** | **`2.44x` shorter** |
| **Vehicle / Station RF duty cycle** | `59.05%` / `2.33%` | **`25.14%` / `2.62%`** | **`2.35x` lower vehicle duty cycle** |
| **Delivered throughput (`stn_rx * 51 / span_s`)** | `500.88 B/s` (`9.82 Hz`) | **`515.78 B/s` (`10.11 Hz`)** | **Higher (`10.11 Hz`)** |
| **`rx_win_miss` (Veh / Stn) & `asm_miss`** | `0.67` / `0.0` (`0` / `0` asm) | **`0` / `0` (`0` / `0` asm)** | **Exact `0`** |
| **Turnaround avg (Veh / Stn)** | `77.0 ms` / `144.6 ms` | **`76.6 ms` / `102.1 ms`** | **Station `29.4%` faster** |
| **PIO RX overruns (`ovr` Veh / Stn)** | N/A (LoRa FIFO) | **`0` / `0` (`lock=1` both)** | **Exact `0`** |
| **`COP-P lock` end & `copp_sync_loss`** | `True` / `True` (`0` sync loss) | **`True` / `True` (`0` sync loss, `0` RTX)** | **Uninterrupted lock** |
| **Mean RSSI (Station pad, `n = 2910`)** | `-68.73 dBm` | `-63.35 dBm` (min `-106.0`, max `-50.0`) | Comparable link budget @ `2 dBm` |
| **`AO_Radio` queue high-water (Veh / Stn)** | `4` / `3` (depth `16`) | `7` / `5` (depth `16`, `0` drops) | Clean (`tx_busy_drop=0`) |
| **`MSP` depth / `RcLog` dropped** | `0 B` / `0 B` | **`0 B` / `0 B`** | **Zero dropped logs** |

---

## 4. Stage 3b Live-Hardware Bring-Up Fixes Landed on `main`

During live two-board acceptance testing above Stage 3a (`44f5b80f`), six targeted commits on `main` resolved real-silicon continuous-mode edge cases discovered on the boards:

1. `bbf7ce98` — Wired `PIO1` + `DMA` continuous FSK bitstream (`ao_radio_fsk`) and `OD-3` runtime modem switching into `AO_Radio` and `AO_Telemetry`.
2. `24232250` — Paced `sx1276_core_write_opmode()` (`50 us` poll step, `3000 us` window), accepted `FsRx` (`0x04`) pre-carrier readback under `RxTrigger=PreambleDetect`, enabled `-O3` on `conv.cpp`/`cs_stream.cpp`, and added a 32-bit sliding ASM window (`scan_win`).
3. `e98fc367` — Replaced `uint64_t path[64]` register-exchange Viterbi with 64-entry survivor traceback + ARMv8-M DSP 4-way SIMD (`uadd8`/`usub8`/`sel`) in `.time_critical` SRAM, resolving Core 0 starvation through `128 ksym/s`.
4. `6b39fcbb` — Added 16-pair batched `convDecodeQuadOctet()` in `.time_critical` SRAM and placed `kDistPacked0/1` LUTs in SRAM (`0x200074b8`/`0x20007538`), eliminating Core 0 starvation at `256 ksym/s` (`0` overruns).
5. `522e03f7` — Replaced raw wideband RSSI `carrier_seen` acceptance with a 2-state preamble-qualified RSSI latch and rejected `raw_rssi == 0x00` `FsRx` readbacks so out-of-mode LoRa hail and receiver noise do not keep `S61` open during `PA4` recovery.
6. `20e7627e` & `bdc7bc32` — Trimmed per-frame acq/tail idle padding (`128 -> 64` info bits at `<= 4 ksym/s`), added `S50` `Send_Duration` nav-fit + imminent-PLCW guards, widened `RegPreambleDetect` 3-byte tolerance to `15` chips (`0xCF`) for `-2.1 kHz` bench FEI pull-in at `2k`, and reset `rx_sync` on fresh symmetric RX entry.

---

## 5. Exit Gate Summary

- **`pre_push_gate.py --bench`:** **PASS** (`vehicle 4/4`, `station 4/4`, `radio-link 14/14` on `flight-bdc7bc32`, `fwtree 6745fdc5e931`).
- **`stage3_fsk_bench.py`:** **PASS** (`36/36` steps, `all_ok: true`, `ovr=0/0`, `0` SPI mismatches).
- **Stage 3 Status:** **COMPLETE** (ready for user checkpoint review prior to push / Stage 4).
