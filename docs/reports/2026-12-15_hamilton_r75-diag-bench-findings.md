3732
4232
# R-75 diag bench findings (2026-12-14/15)

## Setup
- Station (Fruit Jam, COM7): diag image flight-3ea74b85 (diag commit 3ea74b85 on 89f7e2b6). Built with `--preset station-flight -DROCKETCHIP_DEV_MODE=ON -DROCKETCHIP_R75_DIAG=ON`. Host tests 1548/1548. Bench only. Not pushed.
- Vehicle (Feather RP2350 HSTX, COM5): stock 89f7e2b6.
- Board as wired. No extra wires.
- Station flashed 23:08 CST. Run ended 00:10 CST on 12/15.
- At the end of the run the station still ran the diag image. It must be flashed back to stock before other work.
- Logs: `C:\Users\pow-w\Documents\rc-wrap-2026-12-05\r75_diag_2026-12-14\` (summary_part2.json, events.log, polls.csv, captures.log, diag.log, raw.bin).
- Worktree `Rocket-Chip-r75-diag`, branch `grok/r75-diag`.
- Research detail (abort decode, ESP_CS/MISO sources, PMTK101 vs PMTK104): see `docs/reports/2026-12-14_goddard_r75-research-findings.md`.

## Results per arm
A latch means one of these: abort text 0x07800001, UTC frozen for 60 s or more, or 4 or more E increases in 60 s.

| Arm | Time (CST) | Minutes | Latch | E | UTC | Fix / sats |
|---|---|---|---|---|---|---|
| Baseline part 1 | 23:09-23:19 | about 10 | No | 0 to 0 | Advanced | 3 / 14 |
| Baseline part 2 | 23:19-23:39 | 20 | No | 0 to 1 (23:29) | Advanced | 3 / 14 |
| y: PMTK101 hot restart at 23:40 | 23:40-00:10 | 30 | No | 1 to 5 (23:56, 23:59, 00:04, 00:08) | Advanced | 3 / 14 |

Result: no latch in about 60 minutes. This is not a fix.

## Findings
1. E increased 5 times with no latch. A GPS read fails sometimes and recovers. Four of the 5 increases came after the hot restart.
2. The hot restart did not copy the suspected reboot. PMTK101 keeps the user settings. The end `r` dump held 255 bytes: about 145 bytes of GNGGA + GNRMC, then 110 bytes of 0x0A padding. This agrees with our RMC+GGA filter (about 150 B/s), not the factory output (about 385 B/s). So the module most likely kept the PMTK314 filter. This is an inference (Goddard) from one dump. Confirm it with a PMTK414 query. PMTK104 (full cold restart) sets the settings back to factory, and it is the closer test of the reboot theory. It also clears the fix.
3. After the restart the module replied with PMTK011 and PMTK010 two times. It printed no other banners. The PMTK write counter stayed at [51,18,51] for the full run.
4. I2C abort ring: 9 aborts. All are block-read NACKs, src 0x1. Addresses: 0x77 and 0x69 at 285 ms; 0x77, 0x69 and 0x0C at 55 s (probes for sensors that are not fitted); 0x1C and 0x6A at 670 s and 1903 s (these align with the `v` probe presses). None are at the GPS address 0x10.
5. `v` witness probe: 0x18 ACK, 0x1C NACK, 0x6A NACK in all captures. The IMU board (0x1C/0x6A) is not visible on the STEMMA QT chain.
6. `w`: no poll gap over 100 ms, no skipped ticks. rx_crc_errors = 1 at the end.
7. No NO_RESPONSE polls.
8. Not captured: the `[R75DIAG] a=1` boot line and the PMTK514/500 boot replies were not captured. They most likely printed before the script opened COM7. There is still no boot record of the module settings.

## Open items
- IMU board: the user must confirm if it is on the STEMMA QT chain (reseat?). Arm h holds GPIO22 low, so 0x18 is in reset. Without the IMU, arm h has no bus witness. If the IMU is not used, select a different witness that needs no extra wiring.
- Plan change, reviewed before code: move the PMTK414/400 query to a Station Debug menu key in the shared R75_DIAG code (Buzz). The bench script presses it after COM opens and at each arm end. Arm g then only replays the setup after a banner.
- Add a PMTK104 cold-restart arm option to the plan (Goddard).
- Write a problem report for the ESP_CS (GPIO46) MISO contention on GPIO28. Its fix goes through the normal plan.
- Code commits 2-4 (g, f, h) after the plan review.
