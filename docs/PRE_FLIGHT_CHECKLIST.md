# RocketChip Pre-Flight Checklist (Launch-Day Pad Procedure)

**Purpose:** Repeatable walkthrough for preparing the vehicle and ground station on flight day. Formalizes the `p` Go/No-Go check, kit packing, arming, recovery, and Format 3 CFDP log offload.

**Companion document:** One-time engineering gates before the first flight live in [`docs/FLIGHT_READINESS_CHECKLIST.md`](FLIGHT_READINESS_CHECKLIST.md).

**Scope:** Low-power passive-recovery flights (`profiles/passive.cfg`, F/G motor, stock parachute, no live pyro). Not certified for live pyrotechnic charges or mission-class flights.

---

## Before Leaving for the Launch Site

### 1. Firmware Verification

Confirm the exact tagged flight release (`flight-YYYY-MM-DD`, `-DROCKETCHIP_DEV_MODE=OFF`, `usb_arm_inhibit=ON`) is flashed on both boards over USB via `picotool` (see [`docs/FLASHING.md`](FLASHING.md)):

- [ ] Vehicle field binary flashed (`build_flight_field/rocketchip.uf2`) to Feather (`02FBDDB8E1CA1281`)
- [ ] Station field binary flashed (`build_station_flight_field/rocketchip.uf2`) to Fruit Jam (`BEC71B8EDC6AEBD1`)
- [ ] Cold USB power-cycle completed on both boards after flash (clears any warm-reset I2C slave latch; `docs/FLASHING.md`)
- [ ] Serial boot banners match the exact release tag and git commit hash on both boards
- [ ] Vehicle banner confirms `USB_ARM_INH ON` and expected hardware count (no `[FAIL]` sensors)

### 2. Calibration and Storage Check

Connect to the vehicle serial CLI (`COM5`):

- [ ] Press `p` -> confirm `VERDICT: GO` (verify calibrated accel magnitude ~`9.8 m/s²`, low rest gyro bias, valid baro, ESKF healthy)
- [ ] Confirm Format 3 NOR log storage has sufficient free space for the flight (list sessions via `l` or `python scripts/cfdp_offload.py --usb --list`)
- [ ] If storage is near full (`>= 75%`), offload existing logs first, verify SHA-256 checksums, then run the explicit two-step erase (`x` -> `YES` over USB or `--erase-all` over RF; Class B action per `docs/agents/IRREVERSIBLE_ACTIONS.md`)

### 3. Mission Profile Verification

- [ ] Active profile matches the flight (`profiles/passive.cfg` for passive Estes / F-G flights, `HAS_PYRO 0`, `usb_arm_inhibit=ON`)
- [ ] WMM2025 site coordinates match the launch field (GPS fix, stored calibration site, or profile `DEFAULT_LAT`/`DEFAULT_LON`)

### 4. Indoors Two-Board Radio Link Check

- [ ] Power both boards indoors at desk range (`>= 1 m` apart, clear of metal or anti-static bags; [`docs/hardware/BENCH_SETUP.md`](hardware/BENCH_SETUP.md))
- [ ] Confirm station pad dashboard locks onto the vehicle (`AO_RfManager` active synced, live `NavTm` frames arriving, `0` CRC errors)
- [ ] Test a safe round-trip command (for example beacon toggle or clock check) and verify `[CMD] ACK'd`

### 5. Field Kit Packing

- [ ] Vehicle Feather + RFM95W + antenna + sensor chain, and Fruit Jam station + RFM95W + antenna + GPS
- [ ] Laptop with USB cables, terminal client, and `scripts/cfdp_offload.py` (plus golden known-good UF2 pair on disk)
- [ ] Debug probe + SWD cable (emergency bench recovery only)
- [ ] Fully charged LiPo battery (confirm voltage with multimeter before flight) + spare LiPo
- [ ] Motors, igniters, recovery wadding, stock parachute, launch rail / pad (1010 rail if required)
- [ ] Multimeter / continuity tester
- [ ] Printed copy of this checklist

---

## At the Launch Site

### 6. Power-Up Sequence

1. **Vehicle:** Connect LiPo (no USB tether). Confirm boot LED pattern settles into `IDLE`.
2. **Station:** Connect USB to laptop and open the ANSI pad dashboard (`COM7`).
3. **Verify RF link:** Confirm station transitions `hailing -> active_synced` and receives live `NavTm` packets within `30 s`.
   - If no frames arrive: confirm vehicle power/LED, confirm antennas are secure, and check `AO_Radio` status on station.
4. **GPS fix:** Wait outdoors with clear sky view for GPS 3D lock (`>= 6` sats, `HDOP <= 5`, up to `60–180 s` cold start).

### 7. Pre-Arm Preflight (`p` Command / Status Check)

Confirm every mandatory (`T1`) check is `GO` before loading the vehicle:

| Subsystem | Action if not `GO` |
|---|---|
| **IMU (`T1`)** | Cold power-cycle vehicle. If still `FAULT` or `DEGRADED`, **abort flight** and debug on bench. |
| **Baro (`T1`)** | Cold power-cycle vehicle; verify static vent port is unobstructed. If still `FAULT`, **abort flight**. |
| **ESKF (`T1`)** | Wait `10–20 s` for startup convergence. If `FAULT` or diverging, **abort flight**. |
| **Flash / Logger (`T1`)** | Check storage free space (`l` or `--list`). If `FAULT` or full, offload/clear or **abort flight**. |
| **Radio (`T1`)** | Verify antenna and power. If `ABSENT`/`FAULT`, **abort flight**. |
| **Core 1 / Heartbeat (`T1`)** | If `FAULT`, **abort flight**. |
| **GPS (`T2` advisory)** | Wait up to `3 min` for outdoor lock. Short line-of-sight hops may fly without GPS only if explicitly logged as a no-GPS flight (see Fallback below). |

**Hard rule: Any mandatory (`T1`) `NO-GO` = no ARM.**

### 8. Arm Sequence

1. Load vehicle into avionics bay, secure battery and wires, close bay, and verify static vents are clear.
2. Mount rocket on launch rail.
3. Range safety officer clears the launch area.
4. **On station pad:** Press `a` to send `ARM` over Starcom Sequence Controlled COP-P.
   - Wait for `[CMD] ACK'd` and station dashboard `state: ARMED`.
   - If `DENIED`: re-check vehicle preflight status — a `T1` check changed since Step 7.
   - If no ACK: confirm station link state (`active_synced`). Do not launch until `ARMED` is confirmed on both station dashboard and vehicle LED (red).

### 9. Launch and Flight Monitoring

- Follow NAR / TRA range safety code at all times.
- On the station pad dashboard, monitor:
  - Phase progression: `IDLE -> ARMED -> BOOST -> COAST -> APOGEE -> DROGUE -> MAIN -> LANDED`
  - Link grade / RSSI / SNR and packet age (`AO_RfManager` status)

### 10. Recovery

- [ ] Wait until the vehicle reaches `LANDED` and the parachute is on the ground (NAR safety code)
- [ ] Physically recover the rocket
- [ ] Keep vehicle powered if planning an immediate RF CFDP log offload on the field, or disconnect LiPo before transport and offload over USB at base

### 11. Post-Flight Log Offload and Wrap-Up

All CFDP downloads are strictly read-only (`scripts/cfdp_offload.py`):

- [ ] Offload Format 3 flight log over USB (`python scripts/cfdp_offload.py --usb --latest`) or Proximity-1 RF (`python scripts/cfdp_offload.py --rf --latest`)
- [ ] Verify clean `.bin`, `.ccsds`, and `.csv` outputs and SHA-256 checksum
- [ ] Archive the offloaded flight log and any station capture logs
- [ ] Only after logs are archived, erase onboard flash if clearing for the next flight (separate explicit two-step confirmation; Class B)
- [ ] Record flight notes and any anomalies

---

## Abort Procedure (Range-Safety Driven)

- **On pad (before ignition):** Press `D` on the station pad to send `DISARM`. Confirm `[CMD] ACK'd` and `state: IDLE`. Safe the motor.
- **In flight:** No flight termination system (FTS) exists on current passive hardware. Allow the flight to complete per range safety procedure.

---

## Fallback: No-GPS Flight

If GPS fails to acquire lock while all mandatory (`T1`) subsystems are `GO`, short line-of-sight hops (`< 500 m` apogee) may proceed with GPS absent acknowledged:
- Landing detection uses baro + accel conjunction (`IVP-119`/`120`/`121`).
- Station distance display shows unavailable.
- Post-flight logs contain local barometer/IMU/ESKF trajectories without global geofix.
- Record the no-GPS decision in the flight report.

---

## Related Documents

- [`docs/FLIGHT_READINESS_CHECKLIST.md`](FLIGHT_READINESS_CHECKLIST.md) — one-time engineering gates before first flight
- [`docs/FLASHING.md`](FLASHING.md) — USB `picotool` flashing and cold-boot verification rules
- [`docs/hardware/BENCH_SETUP.md`](hardware/BENCH_SETUP.md) — desk RF limits and bench rig
- [`src/logging/README.md`](../src/logging/README.md) — Format 3 logging and CFDP Class 1/2 offload guide
- [`docs/agents/IRREVERSIBLE_ACTIONS.md`](agents/IRREVERSIBLE_ACTIONS.md) — Class A/B/C safety and flash-erase rules
