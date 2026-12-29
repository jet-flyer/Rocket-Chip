# Bench Setup and RF Verification Reference

Living reference for the physical Rocket-Chip desk bench, SX1276/RFM95W RF desk limits, active vs. controlled bench tests, and planned bench equipment upgrades.

For board pinouts and full component inventory, see [`docs/hardware/HARDWARE.md`](HARDWARE.md). For flashing procedures, see [`docs/FLASHING.md`](../FLASHING.md).

---

## Active Bench Rig

| Role | Board & Stepping | USB Serial (Typical Port) | Radio | Sensors / Peripherals | Flash / Debug Path |
|---|---|---|---|---|---|
| **Vehicle** (`feather_rp2350`) | Adafruit Feather RP2350 HSTX (`#6130`), RP2350A rev A2 | `02FBDDB8E1CA1281` (`COM5`) | RFM95W FeatherWing 915 MHz (`#3231`) | Qwiic chain: `Board -> PA1010D GPS (0x10) -> DPS310 baro (0x77) -> ICM-20948 IMU (0x69)` | USB `picotool` |
| **Station** (`fruit_jam`) | Adafruit Fruit Jam, RP2350B rev A4 | `BEC71B8EDC6AEBD1` (`COM7`) | RFM95W Breakout 915 MHz (`#3072`, `G0/IRQ = GPIO 7`) | Qwiic PA1010D GPS (`0x10`) | USB `picotool`; Adafruit SWD Debug Probe (`#5699`) wired here (`R-66`) |
| **Core Stand-In** (`pimoroni_tiny2350`, standby) | Pimoroni Tiny 2350 (`PIM721`), RP2350A rev A2, 4 MB flash, no PSRAM | `4747C69945B9AFB3` (`COM6`) | None | Shares Qwiic IMU/baro when plugged in for Core/logging checks | USB `picotool` |

### Physical Layout

- **Station:** sits on top of the metal PC case with its antenna positioned over the edge.
- **Vehicle:** sits approximately `1 m` away on the ground.
- **Expected-hardware gate profiles:** tracked in `scripts/ci/board_profiles.json` and `scripts/ci/boards.local.json` (gitignored).

---

## SX1276 / RFM95W Desk RF Rules

Limits from the Semtech SX1276/77/78/79 datasheet (Tables 3–4, §5.4.3) and `standards/RF_COMPLIANCE.md`:

- **Desk standard TX power (`+2 dBm`):**
  - Keeps RX in the linear `-57` to `-75 dBm` window, well below `-11 dBm` `IIP3` and the `+10 dBm` absolute maximum RF input (`P_mr`, Table 3).
  - Stays within the FCC Part 15 unlicensed FSK guard (`<= +2 dBm`, `kErrRegulatoryLocked`).
  - Leaves thin enough link margin to catch real regressions (antenna blockage, pin contention, or SPI noise) rather than masking them at high power.
- **Clear-desk check:** verify no metal objects, PCB tubs, or conductive Mylar anti-static bags sit near either antenna before treating a weak RSSI run as a firmware regression (a blocked vehicle antenna on `e835d47a` dropped `-57 dBm` to `-82 dBm`, ~25 dB).
- **`PA_BOOST` operating limits:**
  - `+2` to `+17 dBm`: continuous operation supported.
  - `+20 dBm` (`RegPaDac = 0x87`): limited to `<= 1%` duty cycle, `VDD 2.4–3.7 V`, `VSWR <= 3:1` (`-40 °C` to `+85 °C`), and `RegOcp = 0x31` (`140 mA`, enforced in `src/drivers/sx1276_core.cpp`).
- **No intentional mismatch / Mylar shielding on live TX:** Semtech does not rate `PA_BOOST` for open/short or severe mismatch (`VSWR > 3:1`). Do not detune or shield live transmitting antennas to simulate weak links. Use fixed `50 Ω` in-line SMA attenuators once on hand so both radios see a clean `50 Ω` load while both ends transmit.

---

## Bench vs. Field Verification Matrix

| Tier | Scope | Status / Prerequisite |
|---|---|---|
| **Active desk (`+2 dBm`, live RF)** | `radio_link_bench.py` (`14/14`), FSK `2..256 ksym/s`, `K=7` Viterbi, `LDPC(2048,1024)`, `COMM_CHANGE`, `RegFei` crystal drift, `211.0-B-6 §5` TAI/CUC time tags, `PIO2 SM3` TX-kill, RF CFDP Class 2 (`APID 0x01F`) | Active on current desk rig |
| **Controlled bench (instruments / gear)** | Calibrated weak-link tests (`link_notify.h` `35%`/`45%` thresholds, FEC gain, `CARRIER_LOSS_TIMER` / COP-P `SE4` drop and recovery); conducted `+20 dBm` power and 6 dB OBW (`T5`/`S17`); SX1276 Errata `§2.3` LoRa evaluation; automated cold-boot power cycles (`R-64`/`R-75`) | Awaits SMA attenuators, spectrum analyzer/SDR, or switchable USB hub |
| **Field-only** | Outdoor `T1` range walk (`5.0 km` L3 margin), `T9` RHCP polarization roll check, and airframe detuning (`H6` / NanoVNA) | Requires outdoor test site and airframe |

---

## Bench Equipment Upgrade Tracker (Not On Hand Yet)

- **Fixed `50 Ω` in-line SMA attenuator pads (`10 dB` / `20 dB`, rated `>= 0.5–1 W`):** gives known, repeatable attenuation for indoor weak-link testing without antenna mismatch on either transmitting board.
- **Switchable per-port USB hub (`>= 2` ports, Windows CLI/Python, ~500 mA/port):** `picotool reboot` resets only the RP2350 while radio and sensors keep state, and `uhubctl` cannot switch port power on Windows. Pick (Goddard, 2026-11-30): [Capable Robot Programmable USB Hub](https://capablerobot.com/products/programmable-usb-hub/) ($225, `usbhub` CLI). Alternatives: Acroname USBHub2x4 ($425), Yepkit YKUSH, American Embedded Isolated Hub (preorder). Check price and stock before ordering; once on the bench, change the `pre_push_gate.py` reset step to a true `3V3` power cycle.
- **RF spectrum / VNA instruments (parked):** `tinySA Ultra` (requires ULTRA mode above 800 MHz and `~45 dB` external attenuation to keep `+20 dBm` below `-25 dBm`), NanoVNA (for airframe `H6` VSWR), or companion SDR — see [`docs/reports/2026-11-29_bench_rf_test_instruments.md`](../reports/2026-11-29_bench_rf_test_instruments.md).
