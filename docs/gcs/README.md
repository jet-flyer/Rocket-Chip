# Ground-Station Configs (Host)

Host ground-control software configurations and mission databases only. This folder does not hold Fruit Jam station MCU firmware or deprecated Arduino sketches (`ground_station/`).

Keep one subfolder per ground tool. Do not mix Open MCT, Yamcs, AIT, and QGroundControl configs in one directory.

| Folder | Tool |
|---|---|
| `openmct/` | NASA Open MCT web dashboard (`oMCT`) |
| `yamcs/` | Yamcs mission-control server and `660.0-B-2` XTCE Mission Database (`mdb/`) |
| `ait/` | JPL AIT-Core / AIT-GUI |
| `qgcs/` | QGroundControl (MAVLink USB bridge) |

Add a sibling folder (`plotjuggler/`, etc.) when a tool enters active evaluation. PlotJuggler desk CSV export uses CLI `d` (list flights with `g`) until then.

---

## Mission-Control Server Selection: Yamcs vs. OpenC3 COSMOS

Rocket-Chip pairs **Yamcs** (`yamcs/`) as the mission-control back end with **Open MCT** (`openmct/`, via `akhenry/openmct-yamcs`) as the operator glass:

- **Yamcs (adopted target):** Natively ingests CCSDS Space Packets (`133.0-B-2`) and Transfer Frames, and loads standard **CCSDS / OMG XTCE (`660.0-B-2`)** XML mission databases generated offline via official `yamcs-pymdb` (`docs/gcs/yamcs/mdb/generate_mdb.py` → `rocketchip.xml`, verified against a real Yamcs Docker instance in `ctest`). Big-endian CCSDS network-order SDU fields map directly into XTCE containers without custom byte-swap plugins.
- **Time scales:** All Rocket-Chip telemetry, logging, and ground tools follow [`standards/TIME_STANDARD.md`](../../standards/TIME_STANDARD.md) (CUC Level 2 monotonic/MET + CUC Level 1 TAI on the wire, UTC at the ground boundary, local time display-only).
- **OpenC3 COSMOS (reference only, not adopted):** Popular open-source command-and-control suite (`openc3.com` / Ball Aerospace heritage), evaluated during Pre-FSK Item 4 planning (`2026-12-10`). COSMOS uses its own proprietary plain-text `TELEMETRY` / `COMMAND` config syntax rather than native CCSDS `660.0-B-2` XTCE or `876.0-B-1` SEDS, deploys a heavy multi-container Ruby/microservice stack, and gates several enterprise plugins. Keep OpenC3 COSMOS documented here as an industry reference only.

---

## Upcoming GCS Refresh Pass

A dedicated **GCS refresh pass** (scheduled 2026-12-13) covers all host ground-control stacks together:

- **Yamcs TM/TC live bridge (`yamcs/`):** Live station CCSDS Space Packet bridge into Yamcs TM/TC (moved out of Pre-FSK Item 4 optional Step `4.4c`). The Step `4.4b` XTCE `660.0-B-2` MDB and Docker decode oracle remain active in `ctest`.
- **Open MCT (`openmct/`):** Connect `akhenry/openmct-yamcs` alongside the existing CSV fallback, verify live station ingest, and complete deferred layout/gauge polish.
- **ArduPilot-based GCS (`qgcs/`):** Refresh MAVLink-over-USB integration for **Mission Planner** and **QGroundControl** (`src/station/gcs_mavlink.{h,cpp}`), including toggle-only MAVLink CDC locking.

---

## Ground Computers

These applications run on a laptop or single-board computer (SBC), not on the station RP2350 MCU:

- **RP400 (`4 GB` Raspberry Pi 4):** Target field host for Yamcs + Open MCT (`Stage 12B`).
- **Raspberry Pi Zero 2 W (`512 MB` RAM):** Cannot host a full JVM/Yamcs + browser stack. Can serve pre-built static `openmct/dist/` files over `nginx` to a remote browser.
- **Fruit Jam `ESP32-C6`:** AirLift Wi-Fi coprocessor on the station board, not a GCS host. Its role ceiling is forwarding raw CCSDS Space Packets or frames over TCP/UDP to Yamcs on a laptop or Pi.

`F´` (`fprime` branch) is a separate experimental flight tree, not this branch.
