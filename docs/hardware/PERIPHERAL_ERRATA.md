# Peripheral silicon errata and hardware quirks

> **Governance note:** `Hard-Protected` in [`docs/agents/PROTECTED_FILES.md`](../agents/PROTECTED_FILES.md) alongside [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md). Always check this file before changing peripheral drivers or I2C/SPI initialization.

This document tracks verified OEM silicon errata and documented hardware quirks for Rocket Chip active peripherals. For MCU silicon errata, see [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md).

---

## Summary matrix

| Part | Role | Issue / section | Status in codebase | Driver reference |
|---|---|---|---|---|
| **SX1276 / RFM95W** | LoRa transceiver | Rev 1 `§2.1`: 500 kHz sensitivity optimization (`0x36`, `0x3A`) | **Mitigated** (`23756ad0`) | `src/drivers/rfm95w.cpp:759-829`, `src/drivers/rfm95w.h:195-207` |
| **SX1276 / RFM95W** | LoRa transceiver | Rev 1 `§2.2`: High-BW LoRa RX limits and register constraints | **Documented** | `src/drivers/rfm95w.cpp`, `docs/hardware/HARDWARE.md` |
| **SX1276 / RFM95W** | LoRa transceiver | Rev 1 `§2.3`: Receiver spurious reception (`0x31` bit 7 `AutomaticIFOn`, `0x2F`/`0x30`) | **Open** (evaluate in Step 2a) | `src/drivers/rfm95w.cpp` |
| **ICM-20948 + AK09916** | 9-DoF IMU | Warm software reset clears I2C bypass / aux master (`INT_PIN_CFG`), `R-64` context | **Mitigated** (re-init path avoids reset when ACKed) | `src/drivers/icm20948.cpp:238-275` |
| **ICM-20948 + AK09916** | 9-DoF IMU | Aux I2C master bank-switch lockup vs. direct I2C bypass | **Mitigated** (direct I2C bypass used) | `src/drivers/icm20948.cpp` |
| **ICM-20948 + AK09916** | 9-DoF IMU | Write transaction must not insert repeated START between reg and data | **Mitigated** (`i2c_master_write_reg`) | `src/drivers/i2c_master.cpp` |
| **DPS310** | Barometer | Infineon temperature sensor errata (~60 °C batch bias; `0x0E=0xA5`, `0x0F=0x96`, `0x62=0x02`) | **Open** (post-Item-3 / pre-flight action item) | `src/drivers/baro_dps310.cpp:121-175` |
| **DPS310** | Barometer | `SENSOR_RDY` + `COEF_RDY` startup wait and `CFG_REG` `P_SHIFT` (`OS > 8`) | **Mitigated** | `src/drivers/baro_dps310.cpp:136-172` |
| **MT3333 / PA1010D** | I2C GPS (`0x10`) | 255-byte I2C slave packet limit and 2 ms buffer refill delay | **Mitigated** (`kPostReadUs = 2000`) | `src/drivers/gps_pa1010d.cpp:23` |
| **MT3333 / PA1010D** | I2C GPS (`0x10`) | Qwiic pull-up sensitivity, DW_apb_i2c controller hang, and warm-reset I2C bus recovery | **Partially Mitigated (`R-75` open)** (`bitbang_stop()`, `STOP_DET`, wake gap in `320b75dd`; `i2c_master_reset`) | `src/drivers/i2c_master.cpp`, `src/drivers/gps_pa1010d.cpp`, `docs/PROBLEM_REPORTS.md` (`R-75`) |

---

## 1. Semtech SX1276 / RFM95W (SX1276/77/78/79 Errata Note Rev 1)

### `§2.1` Sensitivity optimization with 500 kHz bandwidth (`RegHighBwOptimize1` / `RegIfFreq2`)
- **Problem:** At 500 kHz LoRa bandwidth in the 862–1020 MHz band, default receiver registers degrade sensitivity.
- **OEM mitigation:** Write `0x36 = 0x02` and `0x3A = 0x64` for 500 kHz HF operation, and `0x36 = 0x03` for other bandwidths.
- **Firmware status:** Mitigated in `fill_errata()` and `write_held_set()` (`src/drivers/rfm95w.cpp:759-829`). Values are stored per `rfm95w_modem_set` (`src/drivers/rfm95w.h:205-206`) and written on every TX/RX switch.

### `§2.2` Receiver spurious reception / LoRa high-BW hardware boundary
- **Problem:** Hardware sensitivity and spurious limits depend on operating band and LoRa bandwidth configuration.
- **Firmware status:** Documented constraint. Keep TX/RX mode switches via Standby (`R-35`, `rfm95w.cpp:794-812`) so packet counters are not cleared by Sleep.

### `§2.3` Receiver spurious reception of a LoRa signal (`RegDetectOptimize` `0x31`, `0x2F`, `0x30`)
- **Problem:** Bit 7 (`AutomaticIFOn`) of register `0x31` resets to `1`, which can cause false frequency offset compensation and spurious reception. Semtech Errata `§2.3` directs clearing `AutomaticIFOn` (`0x31[7] = 0`) and programming `0x2F`/`0x30` IF frequency registers per bandwidth (500 kHz vs. narrower bandwidths).
- **Firmware status:** **Open.** Evaluate on LoRa during **Step 2a** (`ao_radio.cpp` rework) and record the measured result here and in `rfm95w.cpp`.

---

## 2. TDK InvenSense ICM-20948 and AK09916 magnetometer

- **Warm reset clears I2C configuration:** `PWR_MGMT_1` `DEVICE_RESET` resets all banks, disabling `INT_PIN_CFG` I2C bypass and auxiliary I2C master routing. On STEMMA/Qwiic breakouts without a wired `nRESET` pin, issuing `DEVICE_RESET` on an I2C-addressed chip can also latch `I2C_IF_DIS` until cold USB power-on reset (`src/drivers/icm20948.cpp:249-250`, related to bench finding `R-64`).
- **Mitigation:** `reset_and_wake()` (`src/drivers/icm20948.cpp:238-257`) probes `WHO_AM_I` first and wakes via `CLKSEL=auto` (`kResetSettleMs = 100`) instead of unconditionally sending `DEVICE_RESET` over I2C, and uses direct I2C bypass for the AK09916 rather than the internal auxiliary I2C master.
- **I2C transaction framing:** Register writes must use a single START with contiguous `[addr, reg, data]` bytes, while register reads require a repeated START (`src/drivers/i2c_master.cpp`).

---

## 3. Infineon DPS310 barometer

- **Temperature sensor bias errata (`0x0E` / `0x0F` / `0x62`):** Early/affected DPS310 batches report skewed temperature readings (near 60 °C at ambient temperature) due to internal fuse settings, which corrupts temperature-compensated altitude output. Infineon's documented fix unlocks test registers (`0x0E=0xA5`, `0x0F=0x96`), writes `0x62=0x02`, re-locks (`0x0E=0x00`, `0x0F=0x00`), and flushes one temperature reading.
  - **Firmware status:** **Open — tracked as a post-Item-3 / pre-flight driver action item.** `baro_dps310_init()` (`src/drivers/baro_dps310.cpp:121-175`) does not yet apply the `0x0E`/`0x0F`/`0x62` workaround sequence. Verify silicon behavior on the bench and add the workaround before flight if unaffected readings are not guaranteed.
- **Startup readiness and pressure shift:** `baro_dps310_init()` polls `MEAS_CFG` for `SENSOR_RDY | COEF_RDY` (`src/drivers/baro_dps310.cpp:136-150`) and sets `P_SHIFT` in `CFG_REG` when pressure oversampling exceeds 8 (`src/drivers/baro_dps310.cpp:166-172`).

---

## 4. MediaTek MT3333 / Adafruit PA1010D GPS (I2C)

- **I2C slave buffer limit and refill timing:** The MT3333 I2C interface caps packets at 255 bytes and requires approximately 2 ms to refill the slave TX buffer between reads. Reading faster yields empty buffers or NACK errors.
  - **Firmware status:** Mitigated with `kPostReadUs = 2000` (`src/drivers/gps_pa1010d.cpp:23`).
- **Qwiic bus pull-ups, DW_apb_i2c recovery, and PA1010D warm-reset dropout (`R-75`):** Combined Qwiic pull-up resistors and mid-transaction MCU resets can hold the MT3333 I2C slave off-bus until clock recovery pulses or cold power cycle (`i2c_master_reset()` at `src/drivers/gps_pa1010d.cpp`; see [`HARDWARE.md`](HARDWARE.md)). Commit `320b75dd` added `bitbang_stop()` to clear stuck slave states, explicit `STOP_DET` waiting in `xfer_read()`, `wait_controller_off()` in `arm_target()`, `i2c_abrt` diagnostic logging, and a post-probe GPS wake gap in `src/drivers/i2c_master.cpp` and `src/drivers/gps_pa1010d.cpp`. **`R-75` remains `open`** in [`docs/PROBLEM_REPORTS.md`](../PROBLEM_REPORTS.md): two 2026-12-14 recurrences were observed on Fruit Jam (mid-session NMEA stall with `$PMTK011`/`$PMTK010` reboot banner and post-`picotool reboot -f` `[N/A]`), still under observation.
