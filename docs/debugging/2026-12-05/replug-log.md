# USB replug data log

This is a data log of events where only a USB replug brought a board back. It is not a problem report.

Times are America/Chicago (CST, UTC-6).

Columns: time CST, board, trigger, warm-reset attempts that failed first, action, result after the replug, image hash.

---

## 2026-12-05 22:20 CST

| Column | Entry |
| --- | --- |
| time CST | 2026-12-05 22:20 (Nathan USB-replugged both boards at about 10:20 PM CST. Vehicle banner uptime was 136 s at the 22:22:13 CST check, which puts vehicle boot at about 22:19:57 CST. Station banner uptime was 149 s at 22:22:20 CST local on the pad display, which puts station boot at about 22:19:51 CST.) |
| board | Vehicle: Feather RP2350A on COM5, serial 02FBDDB8E1CA1281. (Station Fruit Jam on COM7, serial BEC71B8EDC6AEBD1, was also USB-replugged at the same time; it had not been stuck after failed warm resets. Station result is noted below, not as a recovery case.) |
| trigger | Vehicle stayed at VERDICT NO-GO with T1 IMU, Baro, and ESKF UNHEALTHY after warm resets on flight-121ba5b2. A USB power cycle was requested at 22:16 CST. No LiPo is fitted. |
| warm-reset attempts that failed first | Five `picotool reboot -f --ser` warm resets on the vehicle, all still NO-GO (T1 IMU / Baro / ESKF UNHEALTHY, VERDICT NO-GO): (1) 21:55:12, still NO-GO at 21:59:22; (2) 21:59:22, still NO-GO at 22:03:33; (3) 22:03:33, still NO-GO at 22:07:12; (4) 22:07:12, still NO-GO at 22:11:11; (5) 22:11:32, still NO-GO at 22:13:10 (polled about 98 s, then stopped). Sources: `vehicle-warmreset-nogo-rollback.log`, `restore_poll.out`, `restore_poll2.out`. Boot I2C on resets 1 and 2 (the captured boots): `[I2C] POR=1 nonPOR=0 reset=0x00010000` and `[I2C] last_quiesce via=0 count=0`. |
| action | USB replug of both boards, no LiPo (none fitted). No warm reset or picotool reboot was issued after the replug. |
| result after the replug | Read-only check at 22:22:13 CST (commands drain, z, p, t only; no flash, no reboot). Vehicle: `RocketChip 0.16.3-dev flight-121ba5b2`, Hardware 13/13 OK, Uptime 136 s, **VERDICT: GO**. T1 IMU GO, T1 Baro GO, T1 ESKF GO, plus T1 Flash / Safety / Watchdog / PriorHF / PriorBOR GO, T2 GPS GO, T2 Radio HW GO. Non-blocking T2: Mag Cal NO-GO NOT CALIBRATED; RF Link NO-GO TENTATIVE 0% (radio status at the same check showed COP-P lock, `LINK delivered=138 missing=0`, and live MAC traffic). I2C lines in the post-replug buffer: `[I2C] POR=1 nonPOR=0 reset=0x00010000` and `[I2C] last_quiesce via=0 count=0` — the same wording as the warm-reset boots. After this USB power cycle that line is an expected POR; the same printed line on the earlier warm resets did not, by itself, distinguish them from a power cycle. What changed after the replug was sensor health (UNHEALTHY / NO-GO after the five warm resets, GO after the USB replug). Station (same replug, not previously stuck): `RocketChip 0.16.3-dev flight-121ba5b2`, Board Adafruit Fruit Jam, Hardware 11/11 OK, Uptime 149 s, same I2C POR line, Stn GPS 3D (10–12 sat at the check; 13 sat a minute later), vehicle GPS 3D (6–7 sat), ESKF OK, RF Link COP-P LQ 100% RX about 10 Hz [OK], State IDLE. Station preflight `p` / radio `t` text was overwritten by the pad HUD, so station GO/NO-GO lines were not captured; health is from the banner and dashboard. Raw capture: `post_replug_check.out`. |
| image hash | Both boards: `flight-121ba5b2`. Vehicle tree from radio status: `d959cac5b6d7040096785d7ea071001257c2dd26`. |

Raw captures named in this log (for example `*.log`, `*.out`) are in the off-repo wrap folder `Documents\rc-wrap-2026-12-05` on the bench PC.
