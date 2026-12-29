# RocketChip Hardware Documentation

## Product Naming

### Tiers
| Tier | Name | Description |
|------|------|-------------|
| Base | **Core** | Bare-bones, lightweight, local logging only |
| Main | *TBD* | Full sensors, optional telemetry via Booster Packs |
| Advanced | **Titan** | High-performance sensors, pyro, RTOS, TVC |

*Note: Nova reserved for future product (potentially space-rated hardware).*

### Booster Packs
Expansion modules following rocketry-themed naming (specific names TBD when boards are designed):
- **Telemetry** - RFM69HCW radio, antenna
- **Pyro/Servo** - Pyro channels, servo PWM for TVC
- **Navigation** - GPS, backup baro
- **Power** - Solar charging, extended battery
- **RC Link + Video (Telstar)** - ELRS receiver (CRSF/MAVLink), 5.8 GHz FPV VTx, RID module support. Designed for standalone use as well as RocketChip integration.

### Timekeeping

The RP2350 always-on timer runs from its internal low-power RC oscillator
(about 26–39 kHz untrimmed, and it moves with temperature and supply
voltage). A tighter clock is an external 32.768 kHz **clock signal** on
GPIO 12, 14, 20, or 22 — the pin the board leaves free. A bare watch
crystal does not drive that pin; the board needs an oscillator. That
timer still dies when the chip's always-on supply drops, so the coin
cell on this option has to hold that supply.

A separate I2C RTC (PCF8523 class, or a compensated DS3231 when the
tighter spec is wanted) has its own coin-cell pin and keeps calendar
time while the RP2350 is off. The Adalogger FeatherWing on the bench is
the PCF8523 version of that part.

| Option | Core | Main | Titan |
|--------|:----:|:----:|:-----:|
| Internal RC only | included | included | — |
| 32.768 kHz oscillator into the always-on timer, coin cell holds that rail | — | optional | included |
| I2C RTC with its own coin cell | — | optional | included |

The Feather and Fruit Jam prototypes have neither option. The GPS
modules on both of those boards do have coin cells; those cells keep
the GPS clock only.

---

## Current Prototype Hardware

### Core Components
| Function | Part | Adafruit P/N | Specs | Notes |
|----------|------|--------------|-------|-------|
| MCU | Feather RP2350 HSTX | #6130 | Dual M33 @ 150MHz, 520KB SRAM, 8MB PSRAM | Primary dev board |
| IMU | ICM-20948 9-DoF | #4554 | 9-axis (accel/gyro/mag) | STEMMA QT/I2C, 0x69 (default) |
| Barometer | DPS310 | #4494 | ±1Pa precision | STEMMA QT/I2C |
| Battery | Li-Ion 400mAh | #3898 | 3.7V, fits between Feather headers | |
| Debug | SWD Debug Probe | #5699 | RP2040/RP2350 compatible | For crash debugging, timing analysis |

### Typical Bench Setup

What each gate role normally has fitted (Nathan, 2026-11-23). Parts get moved between boards; the gate's board profiles (`scripts/ci/board_profiles.json`) follow this table, and per-branch not-fitted entries (`scripts/ci/gate_inhibits.json`) cover temporary changes. Required = a part of this class (any supported IMU or baro driver) must be detected, and a missing one fails. Typical = normally fitted, and a missing one fails unless a not-fitted entry covers it. Optional = checked when present, N/A when absent, never a fail for being missing; a push that changes radio code requires the radio. Not expected = fitting one is only a warning.

| Board | Part | Level | Notes |
|---|---|---|---|
| Feather RP2350 HSTX (vehicle) | IMU (any supported, today the ICM-20948 #4554 on STEMMA QT, 0x69) | Required | Off-board for now; will become integral |
| Feather RP2350 HSTX (vehicle) | Baro (any supported, today the DPS310 #4494 on STEMMA QT) | Required | Off-board for now; will become integral |
| Feather RP2350 HSTX (vehicle) | LoRa Radio FeatherWing RFM95W 915 MHz (#3231) | Typical | Normally fitted; missing fails gate unless inhibited; required when push changes radio code |
| Feather RP2350 HSTX (vehicle) | PA1010D GPS (#4415, I2C 0x10) | Typical | Normally fitted; first on the QT chain: board, GPS, baro, IMU |
| Fruit Jam (station) | RFM95W 915 MHz radio | Typical | Normally fitted; missing fails gate unless inhibited; required when push changes radio code |
| Fruit Jam (station) | PA1010D GPS (I2C) | Typical | Normally fitted; used for station time/position and sensor testing |
| Fruit Jam (station) | IMU / baro | Not expected | Fitting one is only a warning |
| Tiny 2350 | (not a gate role yet) | | Shares the Qwiic IMU and baro with the Feather |

### Onboard Features Used
- PSRAM (8MB) - High-speed data buffering
- Flash - Persistent storage
- NeoPixel - Status indication

---

## Sensor Specifications for Fusion

Verified datasheet values used by ESKF and calibration code. All ICM-20948 values from
**DS-000189 v1.3** (TDK InvenSense), Tables 1-2. Conditions: VDD=1.8V, VDDIO=1.8V, TA=25°C.

### ICM-20948 Gyroscope (Table 1)

| Parameter | Value | Units | Condition | DS Note |
|-----------|-------|-------|-----------|---------|
| Noise Spectral Density | **0.015** | dps/√Hz | BW=10Hz, FS_SEL=0 | Note 2 (characterization) |
| → SI conversion | **2.618e-4** | rad/s/√Hz | × π/180 | Used as `kSigmaGyro` |
| Initial ZRO Tolerance | ±5 | dps | 25°C, component-level | Note 2 |
| ZRO Temp Variation | ±0.05 | dps/°C | -40 to +85°C | Note 2 |
| Cross-Axis Sensitivity | ±2 | % | | Note 2 |
| Sensitivity Scale Factor | 131 | LSB/dps | FS_SEL=0 (±250dps) | Note 1 (guaranteed) |
| Bias Instability | — | — | **Not specified** in datasheet | Empirical tuning required |

### ICM-20948 Accelerometer (Table 2)

| Parameter | Value | Units | Condition | DS Note |
|-----------|-------|-------|-----------|---------|
| Noise Spectral Density | **230** | µg/√Hz | BW=10Hz | Note 2 (characterization) |
| → SI conversion | **2.256e-3** | m/s²/√Hz | × 9.80665e-6 | Used as `kSigmaAccel` |
| Initial ZRO Tolerance | ±50 | mg | 25°C, board-level | Note 2 |
| ZRO Temp Variation | ±0.80 | mg/°C | 0 to +85°C | Note 2 |
| Cross-Axis Sensitivity | ±2 | % | | Note 2 |
| Sensitivity Scale Factor | 16,384 | LSB/g | FS=0 (±2g) | Note 1 (guaranteed) |
| Bias Instability | — | — | **Not specified** in datasheet | Empirical tuning required |

### AK09916 Magnetometer (ICM-20948 Table 3, bypass mode at 0x0C)

| Parameter | Value | Units |
|-----------|-------|-------|
| Full-Scale Range | ±4900 | µT |
| Output Resolution | 16 | bits |
| Sensitivity | 0.15 | µT/LSB |
| Max ODR | 100 | Hz |

### DPS310 Barometer

| Parameter | Value | Units | Condition |
|-----------|-------|-------|-----------|
| Pressure Noise | 0.4 | Pa RMS | 8× oversampling (DPS310 datasheet Table 16) |
| → Altitude Noise | 0.033 | m | Via 0.083 m/Pa conversion |
| Pressure Rate | 32 | Hz | kBaroDps310PresMeasRate (8× OS, 14.8ms meas, 48% duty) |
| Temperature Rate | 2 | Hz | kBaroDps310TempMeasRate (1× OS, compensation only) |

Cross-reference: `src/drivers/baro_dps310.h`, `src/fusion/eskf.h` (ESKF baro update).

### ESKF Empirical Parameters

The ICM-20948 datasheet does **not** publish bias instability (Allan deviation). These
values are empirical starting points, tuned via NEES. ArduPilot cross-reference included
for context — their values are intentionally inflated for multirotor vibration.

| Parameter | Our Value | Units | ArduPilot EKF3 | Source |
|-----------|-----------|-------|----------------|--------|
| Gyro bias walk | 1.0e-5 | rad/s²/√Hz | GBIAS_P_NSE = 1e-3 | Empirical |
| Accel bias walk | 1.0e-4 | m/s³/√Hz | ABIAS_P_NSE = 2e-2 | Empirical |
| Gyro process noise | 2.618e-4 | rad/s/√Hz | GYRO_P_NSE = 1.5e-2 | DS Table 1 |
| Accel process noise | 2.256e-3 | m/s²/√Hz | ACC_P_NSE = 3.5e-1 | DS Table 2 |

Cross-reference: `src/fusion/eskf.h` (all constants with full source citations).

---

## Auxiliary Hardware (On Hand)

Available for testing but not in active prototype:

### MCUs / Dev Boards
| Part | Adafruit P/N | Notes |
|------|--------------|-------|
| Pico 2W | #6087 | RP2350 + WiFi/BT, wireless dev option |
| KB2040 | #5302 | RP2040 Pro Micro form factor |
| Tiny 2350 | #6248 / Pimoroni PIM721 | RP2350A, 4 MB QSPI flash, tiny footprint with castellations - current stand-in / hardware analogue for RocketChip Core (internal logging and radio-free operation). Detail: "Tiny 2350 (PIM721)" below |
| ESP32-S3 Reverse TFT Feather | #5691 | Built-in display + WiFi/BT, 4MB flash, 2MB PSRAM |
| Feather M0 RFM69HCW | #3176 | Older M0 with integrated radio - potential for dedicated GCS/relay tasks |
| Feather M0 Adalogger | #2796 | Older M0 with SD card - potential for dedicated logging tasks |

#### Tiny 2350 (PIM721)

Source: product page https://shop.pimoroni.com/products/tiny-2350, and SDK 2.2.0 `pimoroni_tiny2350.h`.

- Product number PIM721 (package label).
- RP2350A, 4 MB QSPI flash. The product page lists no PSRAM.
- RGB LED: GP18 red, GP19 green, GP20 blue, active low (product page). The SDK sets `PICO_DEFAULT_LED_PIN` to 19.
- BOOT button: user switch on GP23, active low (product page).
- Qw/St (Qwiic) I2C: GP12 SDA, GP13 SCL (SDK: "routed to Qw/St connector").
- Stepping is per unit. The product page says current stock is A4. Measured unit: "Important Notes" item 2 below.
- Pimoroni has no Tiny 2350 Plus variant (Buzz, 2026-10-08). The Pimoroni PIM721 wholesale page lists only "4MB" and "4MB Headered". The `pimoroni-pico-rp2350` README lists PSRAM only for the Pico Plus 2. The Pimoroni board with PSRAM is the Pico Plus 2.
- Role: current stand-in / hardware analogue for the RocketChip Core board (smaller, lighter, no-PSRAM target for internal Format 3 logging and radio-free flight operation; `vehicle-tiny` preset).
- Board pack: `include/rocketchip/board_tiny_2350.h` (`kBoardName` "Pimoroni Tiny 2350", `kPsramAvailable` false). Selected by `-DPICO_BOARD=pimoroni_tiny2350`. Qw/ST I2C is GP12/13 (i2c0); RGB LED is GP18-20 active low; no WS2812 (`kNeoPixelCount` 0); BOOT is GP23; pyro defaults are GP26/27 (off the Qwiic pins, unverified, no pyro fitted). Radio SPI is an expansion default and is unverified. There is no onboard radio, GPS, or PSRAM.

### Sensors
| Part | Adafruit P/N | Notes |
|------|--------------|-------|
| ADXL375 High-G Accelerometer | #5374 | ±200g, I2C/SPI, STEMMA QT — for high-power rocket flights |
| ISM330DHCX + LIS3MDL FeatherWing | #4569 | 9-DoF combo, higher precision option |
| LSM6DSOX + LIS3MDL FeatherWing | #4517 | 9-DoF combo, alternative IMU option |
| BNO055 | #2472 | Onboard sensor fusion, 100Hz output |
| MPU-6050 | #3886 | 6-DoF accel/gyro, STEMMA QT |
| BMP280 | #2651 | Barometer, lower precision than DPS310 |
| VL53L4CD ToF Sensor | #5396 | Time of flight distance sensor, STEMMA QT |

### Radio Modules
| Part | Adafruit P/N | Qty | Notes |
|------|--------------|-----|-------|
| LoRa Radio FeatherWing (RFM95W 915MHz) | #3231 | 2 | US ISM band, pairs with GCS receiver |

### Accessories
| Part | Adafruit P/N | Notes |
|------|--------------|-------|
| Teensy 3.x Feather Adapter | #3200 | Allows Teensy boards in Feather ecosystem |
| Pico to Pi HAT X Converter | #6249 | Bridges Pico to Pi HAT form factor |
| FeatherWing OLED 128x64 | #4650 | Status display option |
| Proto PiCowBell | #5905 | Prototyping plate for Pico |
| Li-Ion 150mAh | #1317 | Smaller battery option |

---

## Planned / Future Hardware

### Navigation (Booster Pack)
| Part | P/N | Interface | Notes |
|------|-----|-----------|-------|
| PA1010D Mini GPS | Adafruit #4415 | I2C (0x10) / UART | 10Hz, -165dBm, STEMMA QT — on hand, active IVP-31 target |
| Ultimate GPS FeatherWing | Adafruit #3133 | UART | FeatherWing form factor — on hand |
| **Matek M8Q-5883** | Matek (EOL) | UART GPS + I2C compass (0x0D) | SAM-M8Q u-blox + QMC5883L compass — **on hand**. UBX binary protocol. EOL; see alternatives below |

#### u-blox GPS Migration Path

The Matek M8Q-5883 combines a u-blox SAM-M8Q GPS (UART) with a QMC5883L magnetometer (I2C at 0x0D). The u-blox UBX binary protocol eliminates NMEA text formatting (`snprintf`), improving JSF AV Rule 22 compliance for flight code.

| Module | u-blox Chip | Status | UBX Config | Notes |
|--------|-------------|--------|------------|-------|
| Matek M8Q-5883 | SAM-M8Q | **On hand**, EOL | Legacy CFG-MSG | QMC5883L compass at 0x0D |
| Matek M9N-5883 | NEO-M9N | Current production | CFG-VALSET | Same compass, recommended replacement |
| Matek M10Q-5883 | SAM-M10Q | EOL | CFG-VALSET | Same compass |

UBX output parsing is identical across M8/M9/M10 — only configuration commands differ (M8 uses legacy `CFG-MSG`, M9/M10 use `CFG-VALSET`).

**UART GPS on GPIO0/GPIO1:** No conflict with I2C1 (GPIO2/3) or SPI0 (GPIO20/22/23).

#### GPS Interface Note

**Current approach (IVP-31):** PA1010D via I2C — intentional stress slave on the IMU/baro QT chain (UART GPS is flight GPS). See LL 20 / 24 / **47**.

**Qwiic / STEMMA QT harness — do not twist the 4-core.** NXP UM10204: if you twist I2C, each bus line is twisted with a VSS return (or SDA with VDD plus decoupling at both ends). **Never twist SDA with SCL.** QT pin order is GND, VIN, SDA, SCL — SDA and SCL are already adjacent. An FPV-style whole-bundle twist is extra SDA↔SCL coupling on an open-drain Fast-mode bus. Measured 2026-09-02 (LL 47), shortest Adafruit QT: GPS last + twisted → IMU `I=` froze (~18% errors); same chain untwisted → `I=` climbing, `e=1` in ~50k reads; GPS-first untwisted matched. Live-path freeze was the twist, not GPS-last. For LoRa EMI, twist SCL+GND and SDA+VIN or ferrite the QT — not a 4-core rope.

**Qwiic chain order:** PA1010D GPS **first** (closest to board/power) is still preferred (power-up / probe). Recommended: Board → GPS → Baro → IMU. A whole-chain flip (DCBA) is a valid first-vs-last A/B but also swaps IMU/baro adjacency.

**Production approach:** Migrate to u-blox UART GPS (Matek M8Q/M9N). Benefits:
- UBX binary protocol — no `snprintf`, no NMEA text formatting
- UART eliminates I2C bus contention entirely
- QMC5883L compass on separate I2C address (0x0D) — no conflict with IMU/baro
- ArduPilot's standard approach for flight-certified GPS

### Telemetry (Booster Pack)
| Part | Adafruit P/N | Notes |
|------|--------------|-------|
| LoRa Radio FeatherWing (RFM95W 915MHz) | #3231 | **On hand** (×2), US ISM band |
| RFM69HCW Radio FeatherWing (915MHz) | #3229 | Alternative, shorter range but cheaper |

### Pro Tier Upgrades
| Part | Adafruit P/N | Notes |
|------|--------------|-------|
| ADXL375 High-G Accelerometer | #5374 | ±200g for high-power rockets — **on hand** |
| BMP580 | #6407 | 2cm noise @ 85Hz, upgrade from DPS310 |
| Pyro channels | TBD | MOSFET drivers or dedicated board; **post-MVP** (Nathan 2026-10-22: no pyro for MVP) |

### Storage Options
| Part | Notes |
|------|-------|
| Onboard PSRAM | 8MB, high-speed buffering (current) |
| Onboard Flash | Persistent storage (current) |
| SD Card FeatherWing | External logging option |

---

## Alternatives Considered

| Current | Alternative | Trade-off |
|---------|-------------|-----------|
| RP2350 HSTX Feather | ESP32-S3 Reverse TFT (#5691) | Built-in display + WiFi/BT, but less PSRAM (2MB vs 8MB) |
| DPS310 | BMP280 | Cheaper, lower precision |
| ICM-20948 | ISM330DHCX + LIS3MDL (#4569) | Different precision/range characteristics |

---

## Reference Designs

Studied for hardware/software architecture:

| Board | Relevance |
|-------|-----------|
| madflight FC3v2 | RP2350B flight controller with ICM-45686, BMP580, FreeRTOS - close to RocketChip Pro target |
| OpenFC Lite Mini | OpenDrone-hw RP2354A Betaflight FC (20x20), analog+digital OSD, bidirectional DShot - relevant to Pegasus |
| RPI_UAVFC | Raspberry Pi RP2350B FC in open ArduPilot PR #32995 (also Betaflight); flown, no known for-sale page |

### OpenFC Lite Mini (pointer, 2026-11-23)

Nathan, 2026-11-23: add OpenFC Lite Mini to the reference designs, especially regarding Pegasus.

**Facts.** [OpenFC Lite Mini](https://github.com/OpenDrone-hw/OpenFC-Lite-Mini) is an open-source 20x20 mm FPV flight controller in the OpenDrone / Incutec line. MCU: RP2354A (QFN-60). IMU: BMI270 on SPI1, with a separate 1.8 V analog supply. No onboard barometer; I2C0 is brought out. Blackbox: microSD on SPI0. Four motor outputs on an 8-pin Betaflight-standard ESC connector (GPIO22-25); the board's Betaflight target runs bidirectional DShot on them. Betaflight's RP2350A platform assigns PIO0 to DShot for motors 1-4 (`PIO_DSHOT_INDEX 0` in `src/platform/PICO/target/RP2350A/target.h`). Analog OSD is generated by the MCU through PIO and mixed by a discrete front end (TLV7031 comparator, SN74LVC1G3157 SPDT switch, op-amp) on GPIO14-16; digital OSD is also supported. Power: 3-6S input (also runs on 2S, with the 10 V rail then following the battery), switchable 10 V plus always-on 5 V BECs at 3 A, current sense, USB-C. Size: 26.9x26.9 mm board, 20x20 mm mounting with 3.0 mm holes, 6-layer 1.6 mm PCB. Three UARTs (two hardware, one PIO). Firmware target `OPENFC_LITE_MINI_RP2350A`, manufacturer `OPDR`. Hardware license [CERN-OHL-S-2.0](https://github.com/OpenDrone-hw/OpenFC-Lite-Mini/blob/main/LICENSE). Shipped firmware is Betaflight (GPLv3); a prebuilt-uf2 commit in that repo states the binary stays under GPL-3.0. OSHWA [BE000027](https://certification.oshwa.org/be000027.html). Shop: https://opendrone.be/products/openfc-lite. Maturity: the repo revision table says Rev2 was flown; Rev3.3 is listed as the first Incutec production run. Sources: the repo [README](https://github.com/OpenDrone-hw/OpenFC-Lite-Mini/blob/main/README.md) and [AGENTS.md](https://github.com/OpenDrone-hw/OpenFC-Lite-Mini/blob/main/AGENTS.md). The official Betaflight config PR for this target ([betaflight/config#1242](https://github.com/betaflight/config/pull/1242), opened 2026-10-25) had not landed when this row was written; until it does, the OpenFC repo points at its own uf2 images.

**Sibling.** [OpenFC Lite 30x30](https://github.com/OpenDrone-hw/OpenFC-Lite) is the RP2354B board (30.5x30.5 mm mount, 37.9x37.9 mm, 3-8S, four UARTs, target `OPENFC_LITE_RP2350B`). Also a BMI270, no onboard barometer, analog+digital OSD, CERN-OHL-S-2.0 hardware, OSHWA [BE000026](https://certification.oshwa.org/be000026.html). Same shop page.

**Relevance to Pegasus (inference).** In this repo, Pegasus appears only as a future, separate product line: a full flight controller for drones and glide-back boosters, not part of the rocketry-focused Rocket Chip board family, and free to choose its own architecture (`docs/PROJECT_STATUS.md`, Side Projects & Future Product Lines). OpenFC is a real, openly documented RP235x drone FC already running Betaflight with DShot motors and analog+digital OSD, so it is a closer hardware/firmware reference for that drone/glide-back line than the Rocket Chip avionics stack. Nothing is decided; this is a pointer, not a design choice.

### RPI_UAVFC (pointer, 2026-11-23)

Nathan, 2026-11-23: add RPI_UAVFC to the reference designs as well. There is no known for-sale page.

**Facts.** The board README in ArduPilot PR [#32995](https://github.com/ArduPilot/ardupilot/pull/32995) (open, not merged, checked 2026-11-23; head `5e97be25`; PR author [davidbuzz](https://github.com/davidbuzz)) describes the Raspberry Pi UAV Flight Controller (`RPI_UAVFC`) as an RP2350B (QFN-80) flight controller from Raspberry Pi, a pinout revision of the Laurel bring-up carrier. The PR reports it has flown: three flights on 2026-11-07, including RTL by switch and a first Auto mission, at 200 MHz (above the 150 MHz datasheet limit) with a 100 MHz flash clock. Hardware as documented in that PR's [hwdef.dat](https://github.com/ArduPilot/ardupilot/blob/5e97be2505d4f6f03df98b369dfb7b338d10a747/libraries/AP_HAL_ChibiOS/hwdef/RPI_UAVFC/hwdef.dat), [HARDWARE.md](https://github.com/ArduPilot/ardupilot/blob/5e97be2505d4f6f03df98b369dfb7b338d10a747/libraries/AP_HAL_ChibiOS/hwdef/RPI_UAVFC/HARDWARE.md), and [README.md](https://github.com/ArduPilot/ardupilot/blob/5e97be2505d4f6f03df98b369dfb7b338d10a747/libraries/AP_HAL_ChibiOS/hwdef/RPI_UAVFC/README.md): 4 MB QSPI flash; IMU is an ICM-56686 on SPI0 (earlier samples an ICM-42688-P; the driver accepts either); onboard DPS368 barometer on I2C0 (driven as DPS310) at 0x76; no builtin compass (external on I2C1 / the GPS connector); microSD logging on SPI1; four motor outputs on GPIO9-6 (descending ESC order) with PIO-generated DShot150/300/600 and bidirectional DShot at 300 or 600; analog OSD via PIO1 on GPIO21-23 (`OSD_W` / `OSD_EN` / `OSD_SYNC`), plus MSP DisplayPort on hardware UART0; two hardware UARTs and two PIO UARTs; switched 5 V and 9 V rails; battery voltage and current ADCs; WS2812 LED-strip connector. The analog OSD and the LED strip share a PIO block. Pin assignments follow an "R2 Rev C schematic" named as the authority in the hwdef; that schematic file is not in the PR, which does include top and bottom board photos. A matching Betaflight target `RASPBERRY_PI_UAVFC` (MCU RP2350B, manufacturer `RASP`, ICM56686, DPS310, FB OSD on the same three GPIOs) is on [betaflight/config master](https://github.com/betaflight/config/blob/master/configs/RASP/RASPBERRY_PI_UAVFC/config.h). No public KiCad or PDF hardware tree and no shop or for-sale page were found (2026-11-23); it is a development board documented in an open ArduPilot PR. Do not confuse it with other RP2350 FCs sold separately (for example KORAX Bare FC).

**Relevance to Pegasus (inference).** Like OpenFC, this is a real RP235x drone-style FC (IMU, baro, PIO DShot, analog and digital OSD) rather than a Rocket Chip avionics board, so it is a useful architecture pointer for the Pegasus drone/glide-back line (`docs/PROJECT_STATUS.md`). The lack of published manufacturing files and a store page limits how far it can be copied. Nothing is decided; this is a pointer, not a design choice.

### Twiggs Space Lab (pointer, 2026-10-25)

Nathan, 2026-10-25: add Twiggs Space Lab as a hardware reference goal; STEM-focused small-sat hardware (supplier for the Aldrin Family Foundation S-Cubed program, per Goddard). Links (Goddard): [FlatSat kit](https://twiggs-space-lab.myshopify.com/products/tsl-flatsat-kit) (add-on connector for LoRa/GPS/SD), [TSLPB payload board](https://github.com/VCSFA-MARS/TSLPB/wiki) (Arduino Pro Mini); Mini Ground Station takes RF98 LoRa modules (SX127x family, but RFM98 is usually the 433 MHz part vs our 902-928 MHz RFM95; band unconfirmed, not plug-in compatible until their spec says so). Current FlatSat MCU and design-file openness not found. Pointer only, nothing decided; no outreach.

## Ground Station Hardware

| Part | Adafruit P/N | Notes |
|------|--------------|-------|
| Adafruit Fruit Jam (Mini RP2350 Computer) | #6200 | **On hand** — RP2350B, 16MB flash, 8MB PSRAM, ESP32-C6 WiFi, DVI out, MicroSD, I2S audio, 2x USB-A host, 5 NeoPixels, 3 buttons. Primary GCS platform. See `BOARD_COMPARISON.md` |
| Pimoroni HyperPixel 4.0" Display | #3578 | **On hand** — Hi-res display for Fruit Jam GCS |
| CYBERDECK HAT for Raspberry Pi 400 & 500 | #4863 | **On hand** — Keyboard integration for portable GCS. The Pi 400 itself is the LAN git remote `rp400` (`npow@192.168.1.233:~/Rocket-Chip.git`) — an early clone, not a radio part. Stale-branch cleanup deferred to next use (Yamcs/OpenMCT GCS); see `AGENT_WHITEBOARD.md`. |
| CYBERDECK Bonnet for Raspberry Pi 400 & 500 | #4862 | **On hand** — Compact keyboard integration option |
| LoRa Radio Bonnet with OLED (RFM95W 915MHz) | #4074 | **On hand** — GCS radio with built-in OLED status display |
| Raspberry Pi Zero 2W with Header | #6008 | **On hand** — Lightweight GCS option or relay node |
| RFM95W LoRa Breakout (915MHz) | #3072 | Current GCS receiver, pairs with #3231 FeatherWing |
| Feather M0 Basic Proto | #2772 | RX bridge MCU - hosts RFM95W breakout |

### Ground Station

**Status**: Adafruit Fruit Jam (#6200) on hand for RC GCS development. HyperPixel display and LoRa Bonnet provide integrated radio + display. Cyberdeck HAT/Bonnet available for portable keyboard-integrated builds. Pi Zero 2W available as lightweight alternative or relay node.

**Previous approach (deprecated)**: Feather M0 + RFM95W breakout as RX bridge - code in `ground_station/` for reference only (and `rfm95w` driver retired in Stage 2b `99438dab`).

### Radio Configuration

Current firmware drives the SX1276 (`#3231` / `#3072` HopeRF RFM95W carrier boards) via `src/drivers/sx1276_{regs.h,core.cpp,lora.cpp,fsk.cpp,pio_dma.cpp}` + `pio/sx1276_fsk_bitstream.pio` + `pio/rf_tx_kill.pio`, orchestrated by the STARS HSM in `src/active_objects/radio_gen/` and `src/active_objects/ao_radio_fsk.cpp`:

| Parameter | Primary Mode (FSK Bitstream) | Fallback Mode (LoRa CSS) | Notes |
|-----------|------------------------------|--------------------------|-------|
| Frequency | 915.0 MHz | 915.0 MHz | US 902–928 MHz ISM / upcoming Part 97 |
| Modulation / Rate | 2-FSK Continuous (`DataMode=0`), `2..256 ksym/s` (`8` CCSDS rates) | SF7, BW250/125/500, CR 4/5, Sync `0x12` | `tools/fsk_catalog/fsk_catalog.json` / `radio_config_table.h` |
| Max Frame / PLTU | `2048 B` V-3 / `2055 B` PLTU | `248 B` V-3 / `255 B` PLTU | Per-modem MIB (`DLL-167`, Stage 1A/2c) |
| TX Power (driver cap) | `2 dBm` fixed Part 15 guard (`kErrRegulatoryLocked` above `2 dBm`) | `2–17 dBm`, `+20 dBm` opt-in (`100 ms` burst / `1%` cooldown) | Boot `2 dBm`; `RegOcp = 0x31` (`140 mA`) actively set; `PIO2 SM3` HW RF kill (`10.0 s` / `100 ms`) |

**Note**: Ground station (`build_station_*`) uses the same `sx1276_*` driver stack.

### SX1276 PA limits (datasheet Rev. 4; unmeasured at RF port)

- SX1276 DS Rev. 4 (March 2015, `docs/hardware/datasheets/SX1276-datasheet.pdf`) §5.4.2 p.83 / Table 35 p.84: continuous PA_BOOST up to `+17 dBm`; duty-cycled operation up to `+20 dBm` at `<= 1%` duty cycle and `<= 3:1` VSWR over `-40` to `+85 °C`. (Rev. 4 p.83/84 values match Rev. 7 citations.)
- Table 6: `120 mA` typical at `+20 dBm`, `87 mA` typical at `+17 dBm` (chip-level typicals; actual board supply current on `#3231`/`#3072` unmeasured on bench ammeter).
- `sx1276_core.cpp` now writes `RegOcp = 0x31` (`140 mA` OcpTrim, overriding the `0x2B` `100 mA` reset default) and enforces the `+20 dBm` `100 ms` / `1%` cooldown (`kErrDutyCycleLimit`) plus `PIO2 SM3` CPU-independent `NRESET` kill (`pio/rf_tx_kill.pio`). Actual conducted RF power and VSWR remain unmeasured (`standards/RF_COMPLIANCE.md`).

### RFM95W module and carrier boards: board reality vs datasheet (`2026-11-29` audit closure)

SX1276 datasheet figures describe the bare chip. Rocket Chip uses the HopeRF RFM95W module on two carrier boards: the Adafruit Radio FeatherWing `#3231` on the vehicle, and the Adafruit RFM95W breakout `#3072` on the station's SPI1 adapter. Check each chip figure against module matching, board LDO/buffers (`#3072` AP2112K-3.3 ~55 µA + 74HC4050 ~2 µA dwarf bare chip `0.2 µA` sleep), crystal, and wired pins:

- **PA output & floor:** Only `PA_BOOST` reaches the antenna; `RFO` is not used (`+2 dBm` minimum, `+20 dBm` max datasheet; conducted power unmeasured on board).
- **Crystal (`B3`):** Plain `32 MHz` crystal, not a TCXO. Thermal `B3` FEI soak measured TX–RX frequency offset `< 13 ppm` (`docs/reports/2026-12-16_fsk-stage0-b3-fei-soak.md`), compatible with all `8` FSK rates down to `2 ksym/s` (using `AfcClear` `265258ee`).
- **DIO routing (verified on hardware):** Both `#3231` and `#3072` wire `DIO0` (LoRa IRQ), `DIO1` (FSK `DCLK`), and `DIO2` (FSK `DATA`) to RP2350 GPIO (`PIO1` continuous FSK DMA verified end-to-end across `2..256 ksym/s` in `2026-12-17_fsk-stage3-acceptance.md`). `DIO4` (`PreambleDetect`) is **only a pad** on `#3231`/`#3072` and is **not** wired to an RP2350 GPIO; firmware polls `RegIrqFlags1` `PreambleDetect` + RSSI latch over SPI (`522e03f7`).
- **Parked / Open measurements:** Board-level TX spectrum mask / 6 dB OBW (`T5` / `B8`) stays parked (no spectrum analyzer); VNA antenna VSWR (`<= 3:1`), conducted RF power, and outdoor `T1` / `T9` RHCP range walk stay open for field day.

## Market Benchmarks

Comparable rocket flight computers for feature/positioning reference:

| Product | Vendor | Notes |
|---------|--------|-------|
| **Fluctus** | Silicdyne | All-in-one: logging, telemetry, GPS, pyro, staging, remote control. Bundled ground station. Benchmark for Pro tier. |
| **STARLIGHT MINI** | Circuit Wizardry | Affordable ($20-50), basic logging + single pyro. Comparable to Core tier. |
| **TeleMetrum / TeleMega / EasyMega** | Altus Metrum | Premium standard: telemetry, GPS, multiple pyro. High-end benchmark. |
| **Eggtimer Quasar / Proton** | Eggtimer Rocketry | Popular hobbyist dual-deploy, optional telemetry. Affordable. |
| **AVA (All Vehicle Avionics)** | BPS.space | Active stability, TVC, landing capability. Inspiration for advanced control features. |

---

## Peripheral Interfaces

### Interface Summary by Tier

| Interface | Core | Mid | Pro/Titan | Primary Use Cases |
|-----------|:----:|:---:|:---------:|-------------------|
| **SPI** | ✓ | ✓ | ✓ | Sensors (high-rate), radio, flash, SD card |
| **I2C** | ✓ | ✓ | ✓ | GPS, Qwiic expansion, low-rate sensors |
| **UART** | ✓ | ✓ | ✓ | Debug console, GPS (alt), some radios |
| **PIO** | ✓ | ✓ | ✓ | PWM output, WS2812 LEDs, custom protocols |
| **GPIO** | ✓ | ✓ | ✓ | Arm switch, LEDs, pyro fire, continuity sense (pyro: post-MVP, Nathan 2026-10-22: no pyro for MVP) |
| **ADC** | ✓ | ✓ | ✓ | Battery voltage, pyro continuity (pyro: post-MVP, Nathan 2026-10-22: no pyro for MVP) |
| **CAN** | - | - | ✓ | Multi-board communication, Titan tier |
| **HSTX** | - | - | ✓ | High-speed video/data output, Titan tier |

### Interface Details

#### SPI
Primary high-speed bus for performance-critical peripherals.
- **Clock**: Up to 50MHz for sensors, 10MHz typical
- **Use**: IMU (ISM330DHCX), high-G accel (ADXL375), baro, radio (RFM9x/SX126x), flash, SD card
- **Note**: Preferred over I2C for sensors at >200Hz sample rates

#### I2C
Secondary bus for expansion and lower-rate peripherals.
- **Clock**: 400kHz (Fast Mode), 1MHz (Fast Mode Plus) where supported
- **Use**: GPS modules, Qwiic/STEMMA QT expansion, displays, bench testing
- **Note**: Qwiic connector retained for expandability even as primary sensors move to SPI

#### UART
Serial communication for debug and select peripherals.
- **Baud**: 115200 typical (debug), up to 921600 for GPS
- **Use**: Debug console, GPS (alternative to I2C), some radio modules
- **Note**: USB CDC available for development, hardware UART for flight

#### PIO (Programmable I/O)
RP2350's programmable state machines for timing-critical I/O.
- **Use Cases**:
  - **PWM Output**: TVC servos, deployment servos, ESCs - offloads timing from CPU
  - **WS2812/NeoPixel**: Status LEDs without CPU overhead
  - **Custom Protocols**: Bit-banged interfaces, signal capture
- **Note**: Preferred over hardware PWM for servo control due to flexibility and core offloading

#### GPIO
General-purpose digital I/O for discrete signals.
- **Outputs**: Pyro fire channels (via MOSFET), status LEDs, enable signals
- **Inputs**: Arm switch (debounced), continuity sense (with pull-ups), limit switches
- **Note**: Pyro channels require hardware interlocks - see Safety section
- **Post-MVP**: the pyro outputs and interlocks above are post-MVP (Nathan 2026-10-22: no pyro for MVP)

#### ADC
Analog input for voltage monitoring.
- **Resolution**: 12-bit
- **Use**: Battery voltage (via divider), pyro continuity check, analog sensors
- **Note**: RP2350 ADC is adequate for monitoring; not intended for high-precision analog sensing

#### CAN (Titan Tier)
Controller Area Network for robust multi-board communication.
- **Use**: Distributed avionics, sensor pods, redundant systems
- **Status**: Future - requires CAN transceiver hardware
- **Note**: Overkill for single-board designs; reserved for complex Titan configurations

#### HSTX (Titan Tier)
High-Speed Transmit interface on RP2350.
- **Use**: DVI/HDMI video output, high-bandwidth data streaming
- **Status**: Future - exploring use cases (ground station display, debug visualization)
- **Note**: Available on HSTX Feather; potential for real-time telemetry visualization

### Bus Performance Comparison

| Bus | Speed | Overhead @ 1kHz | Best For |
|-----|-------|-----------------|----------|
| SPI @ 10MHz | 10 Mbps | ~1.2% | High-rate sensors, radio |
| I2C @ 400kHz | 400 Kbps | ~30% | Expansion, low-rate sensors |
| I2C @ 1MHz | 1 Mbps | ~12% | GPS, displays |
| UART @ 921600 | ~1 Mbps | N/A | GPS, debug |

> **Design Principle**: SPI for flight-critical, high-rate data. I2C for expansion and bench convenience. PIO for timing-critical outputs.

---

## GPIO Assignments

### Feather Ecosystem Compatibility (Design Constraint)

**For Core and Main tier boards, Feather ecosystem compatibility is a design goal:**

- Standard Feather pinout must be maintained for 3rd-party FeatherWing compatibility
- Pin functions (SPI, I2C, UART, ADC) must match Adafruit Feather RP2350 assignments
- Booster Packs should use pins that don't conflict with common FeatherWings
- Only break compatibility if a critical technical requirement demands it

This ensures users can stack standard FeatherWings (displays, sensors, storage) with RocketChip boards.

**Exception:** Gemini is a separate carrier board with its own PCB - it repurposes some GPIO for inter-MCU communication and is not expected to be FeatherWing-compatible.

### Adafruit Pin Naming Convention

**Important:** Adafruit guides and tutorials use Arduino-style pin naming, not raw GPIO numbers.

| Arduino Name | Feather RP2350 GPIO | Notes |
|--------------|---------------------|-------|
| D5 | GPIO5 | Most digital pins map directly (not D12 / D13) |
| D6 | GPIO6 | |
| D9 | GPIO9 | |
| D10 | GPIO10 | Common SPI CS for FeatherWings |
| D11 | GPIO11 | Common RST for FeatherWings |
| D12 | GPIO4 | The D12 pad is GPIO4, not GPIO12 |
| D13 | GPIO7 | The D13 pad is GPIO7 (red LED), not GPIO13 |
| A0 | GPIO26 | Analog pins start at GPIO26 |
| A1 | GPIO27 | |
| A2 | GPIO28 | |
| A3 | GPIO29 | |

When Adafruit documentation says "CS on pin 10", they mean GPIO10 (silkscreen label "D10" on Feather).

**Example - LoRa Radio FeatherWing (#3231):**
- "Feather M0" jumper position: CS=D10 (GPIO10), RST=D11 (GPIO11), IRQ=D6 (GPIO6)
- These are the Arduino pin names that map to GPIO numbers on RP2350

### Feather RP2350 HSTX Built-in Hardware

| GPIO | Function | Notes |
|------|----------|-------|
| 0 | UART0 TX | Serial1 default TX |
| 1 | UART0 RX | Serial1 default RX |
| 2 | I2C1 SDA | STEMMA QT connector, Wire default |
| 3 | I2C1 SCL | STEMMA QT connector, Wire default |
| 7 | Red LED | Built-in general purpose LED |
| 8 | PSRAM CS | **DO NOT USE** if PSRAM onboard |
| 12-19 | HSTX | HSTX peripheral pins (also on back connector) |
| 20 | SPI0 MISO | Default SPI MISO |
| 21 | NeoPixel | Built-in RGB status LED (PIO-driven) |
| 22 | SPI0 SCK | Default SPI SCK |
| 23 | SPI0 MOSI | Default SPI MOSI |

### Standard Feather RP2350 Pinout (Reference)

| Function | GPIO | Feather Pin | Notes |
|----------|------|-------------|-------|
| UART TX | GPIO0 | TX | Standard UART |
| UART RX | GPIO1 | RX | Standard UART |
| I2C SDA | GPIO2 | SDA | Qwiic/STEMMA QT |
| I2C SCL | GPIO3 | SCL | Qwiic/STEMMA QT |
| SPI RX | GPIO20 | MISO | Standard SPI (SPI0) |
| SPI SCK | GPIO22 | SCK | Standard SPI (SPI0) |
| SPI TX | GPIO23 | MOSI | Standard SPI (SPI0) |
| ADC0 | GPIO26 | A0 | Analog input |
| ADC1 | GPIO27 | A1 | Analog input |
| ADC2 | GPIO28 | A2 | Analog input |
| ADC3 | GPIO29 | A3 | Analog input |

### RocketChip Pin Assignments

| GPIO | Function | Notes |
|------|----------|-------|
| 2 | I2C1 SDA | IMU/Mag FeatherWing, DPS310 baro, GPS |
| 3 | I2C1 SCL | IMU/Mag FeatherWing, DPS310 baro, GPS |
| 7 | Red LED | Heartbeat/debug indicator |
| 21 | NeoPixel | Status LED (states defined per application) |
| 20 | SPI0 MISO | (Reserved for SPI sensors) |
| 22 | SPI0 SCK | (Reserved for SPI sensors) |
| 23 | SPI0 MOSI | (Reserved for SPI sensors) |
| - | SPI CS (multiple) | Per-device chip selects TBD |
| - | PIO PWM | TVC/deployment servos TBD |
| - | Arm Switch | Input with debounce TBD |
| - | Pyro Fire | Output via MOSFET TBD; **post-MVP** (Nathan 2026-10-22: no pyro for MVP) |
| - | Battery ADC | Voltage monitoring TBD |

### HSTX Connector (Back of Board)

The 22-pin HSTX connector on the back provides:
- GPIO 12-19 (8 consecutive pins for HSTX peripheral or general GPIO)
- Additional GPIO
- 3.3V power
- GND

**Note**: HSTX peripheral enables DVI output without overclocking or PIO. Future use for debug visualization or ground station display.

### Important Notes

1. **PSRAM (GPIO 8)**: If board has 8MB PSRAM installed, GPIO 8 is reserved for PSRAM CS. Do not use as general GPIO.
2. **E9 Erratum (A2 silicon)**: Affects high-impedance inputs and internal pull-downs. RP2350 datasheet Appendix D.5.1 gives two fixes: an external pull-down of 8.2 kΩ or less, or the pad pull-up (it still works). **Chosen for the vehicle Feather (Nathan, 2026-10-08): the internal pad pull-up** (no extra parts). Firmware rule: ignore the radio DIO lines until the radio is configured, because an undriven DIO reads high. Detail: `docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` section 7.2.
   - **Measured RP2350 stepping (2026-10-08):**
     - Vehicle Feather RP2350: CHIP_ID `0x20004927`. REVISION (bits 31:28) is `0x2`, which is stepping A2 (RP2350 datasheet, Appendix C.1). Source: Buzz, SWD read, 2026-10-08. E9 applies to this board.
     - Forgix board: `picotool info -a` gives RP2350A, QFN60, revision A4, chip ID `0x0ea4b6bf2e39063a`, flash 2048K. The program on it is `forge_fpga_loader`. Source: Buzz, 2026-10-08. E9 does not apply to A4 (PCN 28: E9 fixed in A3).
     - Fruit Jam (station): `picotool info -a` gives RP2350B, QFN80 (B is the QFN80 package, RP2350 datasheet), revision A4, chip ID `0xbec71b8edc6aebd1`. Source: Buzz, 2026-10-08. E9 does not apply to A4 (the erratum lists A2 only).
     - Tiny 2350 (Pimoroni PIM721, per the package label): `picotool info -a -f` gives RP2350, QFN60 (RP2350A), revision A2, chip ID `0x4747c69945b9afb3`, flash 4 MB, `pico_board: pimoroni_tiny2350`. Source: Buzz, 2026-10-08. E9 applies to this unit. Stepping is per unit: the product page says current stock is A4.
     - The other Feathers and the Pico 2 Ws are not measured. They are A2 by ship date (`docs/plans/FSK_PIVOT_PLAN_2026-10-08.md` section 7.2).
3. **LED Pin**: Always use `PICO_DEFAULT_LED_PIN` instead of hardcoding GPIO 7. The Pico SDK defines the correct pin for each board variant. Hardcoding GPIO 7 may work on some boards but fail on others.

---

## Battery Voltage Monitoring

### Status: Backlogged (requires external hardware)

The Feather RP2350 HSTX **does not include a built-in battery voltage divider**. Adafruit omitted it because the RP2350 only has 4 ADC channels (A0-A3) and they chose not to dedicate one internally.

Other Feather boards (ESP32, nRF52840) have built-in dividers on hidden ADC pins — the RP2350 Feather does not.

### What's Needed

An external voltage divider from the BAT pin to an ADC input:

```
BAT pin ---[10K]---+---[10K]--- GND
                   |
                   +--- A3 (GPIO29 / ADC3)
```

**Recommended pin:** A3/GPIO29 (ADC3) — same pin the Pico 2 uses for VSYS, no conflicts with current I2C/SPI assignments.

### Specifications

| Parameter | Value | Source |
|-----------|-------|--------|
| ADC resolution | 12-bit (0-4095) | RP2350 datasheet |
| ADC reference | 3.3V | Pico SDK `hardware/adc.h` |
| Divider ratio | 1:2 (two 10K resistors) | Adafruit recommendation |
| Quiescent draw | ~185uA @ 3.7V | 3.7V / 20K ohm |
| LiPo full | 4.2V (ADC sees 2.1V) | |
| LiPo nominal | 3.7V (ADC sees 1.85V) | |
| LiPo cutoff | 3.2V (ADC sees 1.6V) | |

### Conversion Formula

```c
#include "hardware/adc.h"

// 3.3V reference, 12-bit ADC, divide-by-2 compensation
float battery_voltage = adc_read() * (3.3f / 4096.0f) * 2.0f;
```

### Current Sensing

Not available on this board. Would require an external INA219 or INA260 breakout on I2C.

### When to Implement

This becomes relevant when adding telemetry (IVP Stage 4+). The voltage divider is a simple solder job on a proto board or Booster Pack. No firmware work until the hardware is wired.

---

## I2C Address Map

| Address | Device | Notes |
|---------|--------|-------|
| 0x68 or 0x69 | ICM-20948 | Primary 9-axis IMU (accel/gyro/AK09916 mag) |
| 0x77 or 0x76 | DPS310 | Barometer |
| 0x10 | PA1010D | GPS module (I2C) |
| 0x0D | QMC5883L | External magnetometer (Matek M8Q/M9N-5883) |
| 0x6A or 0x6B | ISM330DHCX | Auxiliary IMU (if used) |
| 0x1C or 0x1E | LIS3MDL | Auxiliary magnetometer (if used) |
| 0x28 or 0x29 | BNO055 | Auxiliary IMU (if used) |

### Known Conflicts
- DPS310 and BMP280/BMP580 share 0x77/0x76 - cannot use simultaneously without multiplexer

### Sensor Bus Performance

> **Performance Note:** At 1kHz control loops, I2C @ 400kHz creates ~30% overhead per sensor read. SPI @ 10MHz reduces this to ~1.2%. For Pro tier or any application requiring 1kHz+ IMU sampling, prefer SPI-based sensors.

---

## Sourcing Guidelines

| Vendor | Role | Notes |
|--------|------|-------|
| **Adafruit** | Default | Feather ecosystem, excellent docs and libraries |
| **SparkFun** | Secondary | Unique breakouts, Qwiic/STEMMA QT compatible |
| **Pololu** | Niche | Compact designs, voltage regulators, motor controllers |
| **Tindie** | Niche | Indie marketplace for specialty boards (e.g., FPGA breakouts) |
| **DigiKey/Mouser** | Components | Discrete parts and production quantities |

---

## Regulatory Notes

### Telemetry (US)
- **915 MHz ISM** — current air bearer. IREC 2026 Frequency Student Band Plan Rev D (14 April 2026) places student-built 33 cm telemetry in 902.0–909.0 MHz as Part 15 wideband, Part 15 hopping, or narrowband amateur. Narrowband amateur needs a license, a callsign, and no encryption. 70 cm student telemetry is amateur in 420.6–438.0 MHz. Part 15 power and bandwidth limits still apply on the ISM path.
- Mars Proximity-1 hails (404.4 MHz, 435.6 MHz, and the Channel 0 pair) and lunar S-band (2025–2110 MHz and 2200–2290 MHz) are not this radio’s frequencies. Which book applies in which year: `starcom/docs/DESIGN.md` note 2026-10-03.
- Check local regulations for non-US deployments.

### Range hardline and flight termination

NASA and the US ranges do not put ascent telemetry on the proximity books. The radio book is RCC 106 (IRIG 106). Chapter 2 of 106-22 standardizes PCM/FM, SOQPSK-TG, and ARTM CPM. Launch vehicles and sounding rockets use 2200–2290 MHz, one-way, to a range antenna. The pad path until disconnect is the umbilical. Book context and the SatNOGS / CCSDS 401 split: `starcom/docs/DESIGN.md` note 2026-10-01. Shelf URLs: `starcom/standards/README.md`.

The sounding-rocket umbilical reference is NASA/TP–20230006855, *NASA Sounding Rockets User Handbook*, May 2023, document 810-HB-SRP:

<https://www.nasa.gov/wp-content/uploads/2015/03/sounding-rocket-user-handbook.pdf>

That handbook does not publish one pin number list. The experimenter defines the connector. The circuits it names are:

- 28 V and power return.
- Ground-support discretes that exist only while the connector is mated: +28 V or ground, momentary or latched. Events that must not fire on the ground are inhibited separately.
- A breakwire. Opening it is T-0. The flight timer starts on that opening or on a lift-off switch. Housekeeping reports the umbilical breakwire and the eject breakwire.
- The baseband PCM pair the blockhouse displays and the S-band exciter modulates after release: bit clock, data, and major-frame sync. Shielded pair or coax, with the shield ground end named on the interface drawing. Wallops encoders (WFF93, Axon, and the others in that handbook) emit an IRIG 106 Chapter 4 frame as Bi-phase-L, NRZ, or randomized NRZ.
- A calibration tone switched in from the ground station, into a 75 ohm load, up to 1 V RMS, so the receiver and recorder are set before release.
- On a pointed payload, attitude-control target angles from the control station while the vehicle is still on the rail.

Agency release is a lanyard or a latch, with vehicle motion as the backup. A magnetic shell is a local mechanical choice. The avionics event at release is still the breakwire opening.

Flight termination is a second radio. RCC 319-25 (June 2025) requires the termination uplink to operate independently of the telemetry transmitter and of the flight-control command link. Telemetry, or this hardline while it is mated, reports receiver signal strength, power, command-output state, and safe-and-arm. Once that receiver’s fail-safe is enabled, loss of its uplink is a termination condition. Command tones and the ordnance path stay in 319. They are not part of the proximity modem.

### Pyro Channels
> **Post-MVP (Nathan 2026-10-22: no pyro for MVP).** Kept for later tiers; not part of the MVP.

- Safety interlocks required in firmware
- Physical arm switch recommended for Pro tier
- Follow NAR/TRA safety codes for high-power rocketry

---

## Gemini Carrier Board Hardware

The Gemini carrier board mounts two Core modules for redundant flight computer operation. See `docs/hardware/GEMINI_CARRIER_BOARD.md` for full design documentation.

### Gemini-Specific Components

| Component | Part Number | Qty | Function |
|-----------|-------------|-----|----------|
| LVDS Transceiver | SN65LVDS049 | 2 | SpaceWire-Lite electrical interface |
| AND Gate | 74LVC1G08 | 1 | ARM voting logic (both MCUs must agree) |
| OR Gate | 74LVC1G32 | 1 | FIRE voting logic (either MCU can fire) |
| Digital Isolator | Si8620 | 2 | Inter-module isolation |
| LDO Regulator | AP2112K-3.3 | 2 | Independent 3.3V per module |
| Ideal Diode Controller | LTC4357 | 2 | Battery OR-ing |
| MOSFET (Pyro Driver) | Si2302 | 4 | Pyro channel switches |

### Hardware Voting Logic

Pyro safety is implemented in discrete logic, not firmware:

```
ARM_OUT  = ARM_A AND ARM_B        (74LVC1G08)
FIRE_OUT = ARM_OUT AND (FIRE_A OR FIRE_B)  (74LVC1G32 + gate)
```

| Safety Feature | Implementation |
|----------------|----------------|
| Both agree to ARM | AND gate requires both MCU ARM signals |
| Either can FIRE | OR gate allows single MCU to fire once armed |
| Fail-safe on hang | If MCU hangs with ARM low, pyros stay safe |
| Works without firmware | Discrete logic operates even if both CPUs crash |

### Inter-MCU Communication

| Parameter | GPIO Prototype | LVDS Production |
|-----------|----------------|-----------------|
| Data Rate | 1 Mbps | 10 Mbps |
| Max Distance | 10 cm | 1 m |
| Noise Immunity | Low | High |
| Transceiver | None (direct GPIO) | SN65LVDS049 |

Protocol: SpaceWire-Lite (see `standards/protocols/SPACEWIRE_LITE.md`)

### Power Architecture

Each Core module has independent power regulation:

| Feature | Specification |
|---------|---------------|
| Input | Shared VBAT with ideal diode OR-ing |
| Regulation | Dedicated LDO per module |
| Isolation | Digital isolators on control signals |
| Failure Mode | Either module operates if other fails |

### Related Documents

- `docs/hardware/GEMINI_CARRIER_BOARD.md` - Design overview
- `docs/icd/EXPANSION_CONNECTOR_ICD.md` - Connector pinout
- `docs/icd/GEMINI_PROTOCOL_ICD.md` - Inter-MCU protocol
- `standards/protocols/SPACEWIRE_LITE.md` - Communication protocol

---

## FPGA and PIO

RP2350 PIO is the first stop for pin-timed work. A small FPGA is optional fabric for parallel MACs and a dissimilar monitor - not a fusion brain, and not on the base RC board for comms.

See `docs/hardware/FPGA/` (hub). `docs/hardware/FPGA.md` is a stub for old links.

## PIO

RP2350 state-machine budget and claim map: [`PIO_BUDGET.md`](PIO_BUDGET.md).
