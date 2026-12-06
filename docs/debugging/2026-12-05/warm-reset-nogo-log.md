# Warm-reset vehicle NO-GO data log

This is a data log of events where a warm reset left a board NO-GO and a later warm reset cleared it, with no replug. It is a different fault from the replug cases in replug-log.md. It is not a problem report yet. If it happens again, it gets a problem report.

Times are America/Chicago (CST, UTC-6).

---

## 2026-12-05 23:23 CST

| Column | Entry |
| --- | --- |
| time CST | Warm reset 2026-12-05 about 23:23 CST (start of W3 default run C1). NO-GO seen at 23:26 CST pre-check. Recovered by the next warm reset about 23:26 CST (start of run C2). |
| board | Vehicle: Feather RP2350A on COM5, serial 02FBDDB8E1CA1281. Station not affected. |
| trigger | Bench-script warm reset (`picotool reboot -f`) at the start of run C1. Vehicle was GO just before it (`w3-C1-pre.log`, uptime 84 s, VERDICT GO). In C1, vehicle `nav_submit` stayed 0 for the whole run (nav telemetry never started), so the forced-tx-timeout step failed (`w3-C1.log`). |
| warm-reset attempts that failed first | One: the C1 warm reset. Read-only check after C1 (`w3-C2-pre.log`, uptime 148 s): T1 IMU, Baro and ESKF NO-GO UNHEALTHY, VERDICT NO-GO. Sensor status was not captured during C1 itself, and the boot I2C line for that boot was not captured. |
| action | No replug. The bench script's next warm reset (`picotool reboot -f`, start of run C2, uptime 164 s to 6 s). |
| result | Recovered without a replug. C2 passed 12/12 (`w3-C2.log`). Read-only check before C3 (`w3-C3-pre.log`, uptime 101 s): VERDICT GO. |
| image hash | Both boards `flight-9b63eff9` (tree ad34a3fe89e1639af8f115ed54f9649d31bed966). |

Raw captures named in this log (for example `*.log`, `*.out`) are in the off-repo wrap folder `Documents\rc-wrap-2026-12-05` on the bench PC.
