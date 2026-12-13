# Rocket-Chip Time Standard

**Status:** Active (approved 2026-12-12, Item 4 Step 4.4b)
**Scope:** On-board firmware, Starcom CCSDS telemetry/telecommand SDUs, flight logging (including the upcoming logging refactor), and ground-control software (Yamcs / Open MCT / station CLI).
**Normative Basis:** CCSDS `301.0-B-4` *Time Code Formats* (`§3.2` CCSDS Unsegmented Time Code — CUC).

---

## 1. Core Rule

Internal flight, telemetry, and logging time follows the aerospace time standard — **never local time and never leap-second-discontinuous civil UTC on the monotonic clock**:

- **Local time is display-only** at the operator UI boundary (the same rule as SI units internally, imperial only on display).
- **GPS is optional:** every time path must operate cleanly without a GPS fix or calendar date by degrading to monotonic on-board count with an explicit `correlated = false` indicator.
- **Advanced visibility:** Individual time scales (TAI, UTC, GPS, MET / on-board count, local) may be surfaced in advanced settings/diagnostics (`docs/ADVANCED_SETTINGS.md`), not mixed in normal operations.

---

## 2. The Four Rocket-Chip Time Scales

| # | Scale | Standard / Format | Epoch & Properties | Where Used |
|---|---|---|---|---|
| 1 | **On-board monotonic / MET** | CCSDS `301.0-B-4 §3.2` **CUC Level 2** (`P-field = 0x2E` implicit: 4 coarse s + 2 fine `1/65536 s` octets, big-endian, 6 B) | Agency-defined epoch (boot `t = 0` on pad, or mission `T0` when `kFlagsMetMission` is set). Strictly monotonic without reversion (`§3.2.1`). Exact 1 ms round-trip (`0..999 ms`). | Primary timestamp in `NavTm` (`0x001` secondary header), flight logs, ESKF/AO scheduling, RTT and interval calculations. |
| 2 | **Correlated absolute time (TAI)** | CCSDS `301.0-B-4 §3.2` **CUC Level 1** (`P-field = 0x1C` implicit: 4 coarse s + 0 fine octets, big-endian, 4 B) | `1958-01-01T00:00:00 TAI`. Continuous atomic scale — **no leap seconds**. Requires explicit `correlated` flag (`kFlagsUtcValid` in `flags`); `0` when uncorrelated or calendar date is absent. | Downlink correlation in `NavTm` (`0x001` bytes `47..50`), future flight-log epoch anchors, and Yamcs/ground correlation. |
| 3 | **UTC (ground boundary)** | ISO 8601 / civil UTC (`YYYY-MM-DD HH:MM:SSZ`) | Derived at the ground/display boundary from CUC Level 1 TAI (or GPS UTC). Current offset (2017–2026+): `TAI - UTC = 37 s`. | Station CLI / dashboard UTC clock, flight metadata human summaries, `T-minus` Zulu appointments, and log exports. |
| 4 | **Local time** | Host OS / operator timezone | Display-only conversion from UTC at the UI edge. Never stored in telemetry packets, flash logs, or state-machine logic. | Operator browser (Open MCT), host CLI summaries, user reports. |

---

## 3. Epoch Offsets & Constants (Normative Implementation Values)

Canonical C++20 constants live in `src/starcom_adapt/rc_sdu_codecs.h`:

| Constant | Value (seconds) | Derivation |
|---|---|---|
| `kTaiUnixEpochOffsetS` | `378,691,200` | `1958-01-01` to `1970-01-01` (`4,383` days × `86,400 s`) |
| `kTaiGpsEpochOffsetS` | `694,656,019` | `1958-01-01T00:00:00 TAI` to `1980-01-06T00:00:00 GPS` (`8,040` days × `86,400 s` + `19 s` fixed `TAI - GPS` offset) |
| `kTaiMinusUtcS` | `37` | `19 s (TAI - GPS) + 18 s (GPS - UTC)` as of 2017-01-01 through 2026+ |
| `kCucL2PField` | `0x2E` (`0b0_010_11_10`) | No ext, Level 2 agency epoch (`010`), `4` coarse octets (`11`), `2` fine octets (`10`) |
| `kCucL1PField` | `0x1C` (`0b0_001_11_00`) | No ext, Level 1 1958 TAI epoch (`001`), `4` coarse octets (`11`), `0` fine octets (`00`) |

### Correlation Rule
- A packet or log anchor may set `correlated = true` (`kFlagsUtcValid`) **only** when a valid calendar date (`year >= 1970`, `1 <= month <= 12`, `1 <= day <= 31`) and time of day are known from GPS or ground time correlation.
- Time-of-day without a calendar date (e.g., NMEA GGA before RMC date arrives) is **not** a correlated TAI timestamp; the encoder clears `kFlagsUtcValid` and emits `cuc_l1_tai_s = 0`.

---

## 4. Guidance for the Upcoming Logging Refactor

- Preserve the existing 51-byte `TelemetryState` flash-log schema (`include/rocketchip/telemetry_state.h`, `src/logging/pcm_frame.cpp`) until the logging refactor explicitly bumps the log format version.
- New log format versions should store **CUC Level 2 `(4,2)`** (or monotonic microsecond/millisecond ticks paired with an explicit `FlightMetadata` CUC Level 1 TAI epoch anchor) rather than raw civil UTC tuples, and convert to UTC/local only in host decoders (`scripts/decode_flight_log.py` / Yamcs / PlotJuggler).

---

## 5. Cross-References

- Wire codec & CUC math: `src/starcom_adapt/rc_sdu_codecs.{h,cpp}` (`test/test_rc_sdu_codecs.cpp`)
- Yamcs XTCE Mission Database: `docs/gcs/yamcs/mdb/generate_mdb.py`, `docs/gcs/yamcs/mdb/rocketchip.xml`
- Starcom user guide & glossary: `starcom/docs/USER_GUIDE.md`, `starcom/docs/GLOSSARY.md`
- Ground-station architecture: `docs/gcs/README.md`, `docs/gcs/yamcs/README.md`
- CCSDS Blue Book: `starcom/standards/ccsds/` (`301.0-B-4 §3.2`)
