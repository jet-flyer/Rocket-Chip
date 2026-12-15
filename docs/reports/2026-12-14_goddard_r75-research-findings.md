# R-75 research findings (Goddard), 2026-12-14

- **Date:** 2026-12-14
- **Author:** Goddard (Grok Bot)
- **Labels:** Items marked "inference" are not verified. All other items are read from cited sources or from the bench logs.
- **Related:** `docs/reports/2026-12-15_hamilton_r75-diag-bench-findings.md` (bench result).

**Scope:** research, datasheet, and driver findings on R-75 (station Fruit Jam PA1010D GPS on I2C 0x10 goes quiet mid-session). Bench results are in `docs/reports/2026-12-15_hamilton_r75-diag-bench-findings.md`. Raw logs are on the bench PC in `Documents\rc-wrap-2026-12-05\r75_diag_2026-12-14\`. Items marked "inference" are not verified.

## 1. Review of the Carbon handoff brief (`r75_carbon_handoff.md`, written against 92edbd35; the brief is not in the repo)

- The `$PMTK011` banners in the R-75 history show that the GPS module restarts by itself mid-session.
- Nothing reconfigures the GPS after a module restart (`station_idle_tick.cpp:100-110`). After a restart back to factory settings, the module sends its default sentence set again, not our filter.
- `Stn GPS: no I2C` is also in earlier history: the 2026-10-19 `73b32451` log and the 2026-12-09 log. No image from before the `0f53a02c` driver rewrite has been benched with the GPS fitted, so "the rewrite caused it" is not proven.
- The `i2c_abrt=0x00000001` evidence is not reliable as a cause signal.
- The async-driver fixes are not R-75 closure.
- SDA hold time is a lower-priority check.
- Ruled out: RP2350-E9, SX1276 behaviour, a dual-core race, USB CDC.
- Side note: `fix_mode` is read from GSA, but PMTK314 turns GSA off.

## 2. Abort register decode

RP2350 IC_TX_ABRT_SOURCE: bits 31:23 = TX_FLUSH_CNT, bit 0 = ABRT_7B_ADDR_NOACK. So 0x07800001 = 15 commands flushed plus an address NACK. That comes from the async 255-byte read of 0x10.

## 3. ESP32-C6 chip select / shared MISO (real defect, separate problem report owned by Hamilton)

Source: Adafruit-Fruit-Jam-PCB schematic at `252dc09`.
- ESP_CS (GPIO46) has no pull-up. It drives the !OE of a 74AHC1G125 buffer, which puts the C6's MISO onto GPIO28.
- GPIO28 is also the radio MISO (`board_fruit_jam.h:33`, spi1). Radio CS is GPIO10.
- GPIO46 reset state (RP2350 datasheet Table 931, section 9.3): ISO=1, IE=0, PDE=1, PUE=0. The pin is pulled low (36-113 kOhm), so the buffer is enabled and the C6 can drive the shared MISO line.
- PERIPH_RST (GPIO22) feeds the DAC reset, C6 EN, and header pin 24, with two 10 kOhm pull-ups (R7, R13). So the C6 runs by default.
- This cannot be the only cause of R-75: the radio-off build still failed.
- C6 current (ESP32-C6-MINI-1 datasheet 6.4): about 14-28 mA idle, 78 mA Wi-Fi RX, 251-382 mA peaks in Wi-Fi TX. The user does not expect a supply (VBUS) problem with this Adafruit pairing, so supply is not the lead.

## 4. PA1010D facts

- Default output: 1 Hz at 9600 baud, about 385 B/s average (about 690 B/s peak). RMC+GGA only is about 150 B/s.
- I2C TX buffer is 255 bytes. An empty buffer reads back as 0x0A padding (GlobalTop "NMEA over I2C" guide v1.2).
- Settings survive a power cycle only with VBACKUP; the breakout has a coin cell. The manual does not say whether PMTK101/102/103 restarts keep them.
- Adafruit forum t=107920 reports a related MT3339 module restarting by itself and coming back at factory settings.
- MediaTek PMTK command manual: PMTK101 = hot restart (keeps settings). PMTK104 = full cold restart, which also clears system and user settings back to factory.

## 5. Reading of the 2026-12-14 diag bench (image 3ea74b85 on 89f7e2b6)

- The end-of-arm `r` dump after the PMTK101 (`y`) arm held about 145 bytes of GNGGA + GNRMC and 110 bytes of 0x0A padding. That matches the RMC+GGA rate, not the factory rate, which would fill all 255 bytes. Inference (one dump): the PMTK314 filter survived the hot restart. The PMTK414 re-query in the next image should confirm it.
- If that holds, the `y` arm did not copy the suspected restart-to-factory event, so a clean `y` arm does not rule out the module-restart theory. PMTK104 is the closer trigger. Cost: it also clears the fix, so the cold start takes longer.
- The 0x77, 0x69, and 0x0C NACKs at 285 ms and 55 s look like probes for sensors not fitted on the station. The 0x1C and 0x6A NACKs line up with the `v` probe presses. None of the aborts were on the GPS address 0x10.

## 6. Open items

- Confirm with the PMTK414/400 query (new shared debug key) whether settings survive PMTK101.
- Consider a PMTK104 arm to copy a restart-to-factory event.
- Witness for arm h: the IMU at 0x1C/0x6A never answered; the user to confirm whether it is on the STEMMA QT chain.
