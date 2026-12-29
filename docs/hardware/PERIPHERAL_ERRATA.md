# Peripheral silicon errata and hardware quirks

> **Governance note:** `Hard-Protected` in [`docs/agents/PROTECTED_FILES.md`](../agents/PROTECTED_FILES.md) alongside [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md). Always check this file before changing peripheral drivers or I2C/SPI initialization.

Short pointer index for active Rocket Chip peripheral silicon errata and hardware quirks. Check the linked OEM datasheet or errata section directly rather than relying on paraphrased register specs. For MCU silicon errata, see [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md).

---

## Summary matrix

| Part | Role | OEM source / section | Applicable? | Status in codebase | Driver reference |
|---|---|---|---|---|---|
| **SX1276 / RFM95W** | Radio transceiver | SX1276 Errata Note Rev 1 `§2.1` (500 kHz sensitivity, `0x36`/`0x3A`) | Yes (LoRa BW500 HF) | **Mitigated** | `src/drivers/sx1276_lora.cpp:120-137` |
| **SX1276 / RFM95W** | Radio transceiver | SX1276 Errata Note Rev 1 `§2.2` / `SX1276-datasheet.pdf` (LoRa high-BW / Standby mode switch) | Yes | **Documented** | `src/drivers/sx1276_lora.cpp:69-76`, `docs/hardware/HARDWARE.md` |
| **SX1276 / RFM95W** | Radio transceiver | SX1276 Errata Note Rev 1 `§2.3` (spurious reception, `0x31[7]`/`0x2F`/`0x30`) | Yes (LoRa fallback) | **Mitigated in code** (controlled RF bench pending) | `src/drivers/sx1276_lora.cpp:133-155`, `docs/hardware/BENCH_SETUP.md` |
| **ICM-20948 + AK09916** | 9-DoF IMU | `ICM-20948-datasheet-v1.3.pdf` `PWR_MGMT_1` / `INT_PIN_CFG` (warm reset clears bypass / `I2C_IF_DIS`) | Yes | **Mitigated** (avoids blind reset when ACKed) | `src/drivers/icm20948.cpp:238-275` |
| **ICM-20948 + AK09916** | 9-DoF IMU | `ICM-20948-datasheet-v1.3.pdf` §6.4 (I2C bypass vs aux master) | Yes | **Mitigated** (direct I2C bypass) | `src/drivers/icm20948.cpp` |
| **ICM-20948 + AK09916** | 9-DoF IMU | `ICM-20948-datasheet-v1.3.pdf` §6.4 (I2C write framing: no repeated START) | Yes | **Mitigated** (`i2c_master_write_reg`) | `src/drivers/i2c_master.cpp` |
| **DPS310** | Barometer | Infineon DPS310 temperature sensor errata (`0x0E`/`0x0F`/`0x62`; `DPS310-datasheet.pdf`) | Possible (batch-dependent) | **Open** (pre-flight action item) | `src/drivers/baro_dps310.cpp:121-175` |
| **DPS310** | Barometer | `DPS310-datasheet.pdf` §8.6–8.8 (`SENSOR_RDY` / `COEF_RDY` / `CFG_REG` `P_SHIFT`) | Yes | **Mitigated** | `src/drivers/baro_dps310.cpp:136-172` |
| **MT3333 / PA1010D** | I2C GPS (`0x10`) | `PA1010D-NMEA-over-I2C-appnote.pdf` (255 B packet cap, 2 ms refill delay) | Yes | **Mitigated** (`kPostReadUs = 2000`) | `src/drivers/gps_pa1010d.cpp:23` |
| **MT3333 / PA1010D** | I2C GPS (`0x10`) | `PA1010D-datasheet-v03.pdf` / Qwiic bus pull-ups + warm-reset I2C recovery | Yes | **Partially mitigated (`R-75` open)** | `src/drivers/i2c_master.cpp`, `src/drivers/gps_pa1010d.cpp`, `docs/PROBLEM_REPORTS.md` |

---

## 1. Semtech SX1276 / RFM95W

OEM sources: [`docs/hardware/datasheets/SX1276-datasheet.pdf`](datasheets/SX1276-datasheet.pdf) and Semtech *SX1276/77/78/79 Errata Note Rev 1*.

- **`§2.1` (500 kHz sensitivity optimization):** `assign_modem_set_at()` and `apply_lora_errata()` (`src/drivers/sx1276_lora.cpp:120-137`) program `0x36` and `0x3A` for Band 1 HF 500 kHz LoRa vs narrower bandwidths.
- **`§2.2` (high-BW LoRa RX limits / mode transitions):** `set_lora_mode()` (`src/drivers/sx1276_lora.cpp:69-76`) transitions TX/RX via Standby (`R-35`) so Sleep does not clear packet counters.
- **`§2.3` (LoRa receiver spurious reception):** `apply_lora_errata()` (`src/drivers/sx1276_lora.cpp:138-155`) sets `0x31[7]` (`AutomaticIFOn`) for BW500 and clears `0x31[7]` with `0x2F = 0x40` / `0x30 = 0x00` for narrower LoRa bandwidths. Controlled weak-link/spurious RF bench check remains tracked in [`BENCH_SETUP.md`](BENCH_SETUP.md).

---

## 2. TDK InvenSense ICM-20948 and AK09916 magnetometer

OEM source: [`docs/hardware/datasheets/ICM-20948-datasheet-v1.3.pdf`](datasheets/ICM-20948-datasheet-v1.3.pdf) (§6.4, `PWR_MGMT_1`, `INT_PIN_CFG`).

- **Warm reset clears I2C bypass (`R-64` context):** `reset_and_wake()` (`src/drivers/icm20948.cpp:238-257`) probes `WHO_AM_I` first and wakes via `CLKSEL=auto` instead of unconditionally issuing `DEVICE_RESET` over I2C, and uses direct I2C bypass for the AK09916 instead of the internal aux I2C master.
- **I2C transaction framing:** `i2c_master_write_reg()` (`src/drivers/i2c_master.cpp`) uses a single START with contiguous `[addr, reg, data]`; register reads use repeated START.

---

## 3. Infineon DPS310 barometer

OEM source: [`docs/hardware/datasheets/DPS310-datasheet.pdf`](datasheets/DPS310-datasheet.pdf) (§8.6–8.8) and Infineon DPS310 temperature-sensor errata note (`0x0E`/`0x0F`/`0x62`).

- **Temperature sensor bias errata (`Open`):** `baro_dps310_init()` (`src/drivers/baro_dps310.cpp:121-175`) does not yet run the Infineon `0x0E`/`0x0F`/`0x62` unlock/fix sequence. Verify silicon behavior on the bench or apply the sequence before flight.
- **Startup readiness and `P_SHIFT` (`Mitigated`):** `baro_dps310_init()` polls `SENSOR_RDY | COEF_RDY` (`src/drivers/baro_dps310.cpp:136-150`) and sets `P_SHIFT` for oversampling > 8 (`166-172`).

---

## 4. MediaTek MT3333 / Adafruit PA1010D GPS (I2C)

OEM sources: [`docs/hardware/datasheets/PA1010D-datasheet-v03.pdf`](datasheets/PA1010D-datasheet-v03.pdf) and [`docs/hardware/datasheets/PA1010D-NMEA-over-I2C-appnote.pdf`](datasheets/PA1010D-NMEA-over-I2C-appnote.pdf).

- **255 B buffer cap and 2 ms refill delay (`Mitigated`):** Enforced via `kPostReadUs = 2000` (`src/drivers/gps_pa1010d.cpp:23`).
- **Warm-reset / mid-session I2C dropout (`R-75` open):** Commit `e393be2f` (`2026-12-15`) replaced the async engine with a single-owner `DW_apb_i2c` ISR state machine, removed the unframed 9-clock regression, and unified `gps_pa1010d.cpp` with cross-read `$PMTK010` self-heal (`rst:N`). `R-75` recurred on `2026-12-16` and remains `open` in [`docs/PROBLEM_REPORTS.md`](../PROBLEM_REPORTS.md).
