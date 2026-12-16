# Stage 0 B3 Two-Board LoRa Crystal Offset (FEI) Soak Report

**Date:** 2026-12-16
**Plan:** [FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md](../plans/active/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md) (Stage 0 `B3`)
**Firmware Commit:** `b9fc6fa2` (`flight-d0f3e350` during capture; reordered cleanly after I2C refinement `7c8ef76e`, `clock_sda_stuck` + `probe_sensor_on_boot`)
**Runner:** [stage0_baseline.py](../../scripts/stage0_baseline.py) (`--mode fei --duration 600 --interval 30`)
**Raw Artifacts:** `logs/soak/stage0_b3_fei/` (`veh_raw.log`, `stn_raw.log`, `fei_samples.csv`, `summary.json`)

---

## 1. Test Configuration

- **Boards:**
  - Vehicle: Adafruit Feather RP2350 + RFM95W FeatherWing (`02FBDDB8E1CA1281`, `COM5`)
  - Station: Adafruit Fruit Jam + RFM95W (`BEC71B8EDC6AEBD1`, `COM7`)
- **Desk Layout & Power:** Saved standard desk layout, `915 MHz`, **`2 dBm` PA_BOOST verified on both ends** (`PA: 2 dBm (reg)`, `CFG: BW=250 SF=7 CR=5 nav=10Hz pwr=2dBm`). DIO1/DIO2 FSK jumpers not yet active in firmware.
- **Sampling:** CLI `t` (`RegFei` `0x28–0x2A` read on each valid RX frame in `rfm95w_recv()`) polled every `30 s` for `600 s` (`21` paired samples per board).

---

## 2. Measured `RegFei` Offset and Drift

| Metric | Vehicle (`02FBDDB8E1CA1281`) | Station (`BEC71B8EDC6AEBD1`) | Combined Check |
|---|---:|---:|---|
| Valid `FEI` samples | `21` (`t = 0.0..600.0 s`) | `21` (`t = 0.0..600.0 s`) | Continuous bidirectional lock (`COP-P lock`, `copp_sync_loss = 0`) |
| Mean freq error (`Hz`) | `+3830.7 Hz` | `-3997.0 Hz` | `\|veh - stn\| / 2 = 3913.8 Hz` |
| Mean offset (`ppm`) | `+4.20 ppm` | `-4.37 ppm` | Sign-symmetry sum (`veh + stn`) = **`-0.18 ppm`** |
| Min / Max (`ppm`) | `+4.1` / `+4.3 ppm` | `-5.4` / `-4.2 ppm` | Peak differential magnitude `5.4 ppm` |
| Sample stdev (`Hz` / `ppm`) | `40.3 Hz` / `0.05 ppm` | `372.9 Hz` / `0.40 ppm` | 3 brief `-5.3`/`-5.4 ppm` station readings at `t = 390, 420, 510 s` |
| Linear drift (`ppm/min`) | **`-0.009 ppm/min`** | **`-0.038 ppm/min`** | Essentially flat thermal equilibrium across `10 min` |

### 600 s Link Activity During Soak
- **Vehicle:** `TX sent 1543 -> 7461 (+5918)`, `RX pkts 176 -> 771 (+595)`, `tx_fail = 0`, `tx_busy_drop = 0`, `copp_rtx = 0`, `copp_sync_loss = 0`, `rx_win_miss 1 -> 5 (+4)`.
- **Station:** `RX pkts 1533 -> 7358 (+5825)`, `CRC err 10 -> 89 (+79)`, `station_tx 172 -> 774 (+602)`, `copp_rtx = 0`, `copp_sync_loss = 0`, `rx_win_miss 1 -> 1 (+0)`.

---

## 3. Crystal Budget & FSK `RxBw` / `AfcBw` Sizing Implication (`211.1-B-4 §3.4.1`)

1. **Ambient crystal pair accuracy (`4.28 ppm` / `~3.9 kHz` at `915 MHz`):** Both SX1276 32 MHz crystals agree to within `0.18 ppm` in opposite-sign FEI measurements (`+4.20 ppm` TX->RX vs `-4.37 ppm` RX->TX).
2. **`211.1-B-4 §3.4.1` compatibility:** Observed ambient offset (`~4.3 ppm`) and warm-desk drift (`< 0.04 ppm/min`) sit well inside typical `±10 ppm` per-crystal (`±20 ppm` pair = `±18.3 kHz`) allocation, leaving thermal margin across flight temperature swings.
3. **Stage 0.5 & Stage 3 FSK filter sizing:**
   - Low data rates (`2`, `4`, `8`, `16 kb/s`) have narrow Carson signal bandwidth (`4..32 kHz` for `h = 1.0`), so `RegRxBw` (`>= 25–50 kHz` single-sideband) and `RegAfcBw` (`AfcAutoOn = 1` on packet/continuous RX bring-up, covering `±20..25 ppm` thermal worst-case `~23 kHz` pair offset) must carry the crystal uncertainty without violating `FDA + BRF/2 <= 250 kHz` or clipping high rates (`256 kb/s`).
   - Direct Stage 0 exit gate (`B3` soak at `2 dBm`): **PASS**.
