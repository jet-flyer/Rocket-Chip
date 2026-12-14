# Yamcs Mission Server & XTCE Mission Database

Yamcs 5.x mission-control configuration, CCSDS `660.0-B-2` XTCE Mission Database (`rocketchip.xml`), and `ctest` XTCE decode parity oracle for Rocket-Chip.

**Status:** Active MDB + Docker XTCE verification oracle (Item 4 Step 4.4b). Live station packet bridge + `openmct-yamcs` hookup (formerly optional Step 4.4c) moved to the upcoming **GCS refresh pass** (see `docs/gcs/README.md`).

## Files in This Folder

| Path | Role |
|---|---|
| `requirements.txt` | Pinned offline Python packages (`yamcs-pymdb==1.4.0`, `yamcs-client==2.2.0`) |
| `mdb/generate_mdb.py` | Offline `yamcs-pymdb` generator mirroring `src/starcom_adapt/rc_sdu_codecs.{h,cpp}` |
| `mdb/rocketchip.xml` | Generated CCSDS `660.0-B-2` XTCE 1.2 Mission Database (`0x001` `NavTm`, `0x003` `CmdTc`, `0x006` `CmdAckTm`) |
| `etc/yamcs.yaml`, `etc/yamcs.rocketchip.yaml` | Yamcs 5.x server & `rocketchip` instance config (`UdpTmDataLink` on UDP `10015`, HTTP API on `127.0.0.1:8090`) |
| `docker-compose.yml` | Pinned `yamcs/example-simulation:5.14.0` Docker container mounting `etc/` and `mdb/` read-only |
| `tests/verify_xtce_parity.py` | `ctest` parity suite (`yamcs_mdb_parity` offline XML check + `yamcs_live_xtce_oracle` live Yamcs Docker check) |

## Quickstart

```powershell
# 1. Install pinned Python packages
pip install -r docs/gcs/yamcs/requirements.txt

# 2. Regenerate or verify rocketchip.xml
python docs/gcs/yamcs/mdb/generate_mdb.py
python docs/gcs/yamcs/mdb/generate_mdb.py --check

# 3. Run offline XTCE parity + live Yamcs Docker oracle via ctest
ctest --test-dir build_host -R yamcs_ -V

# 4. Run live Yamcs oracle explicitly (requires Docker Desktop running)
python docs/gcs/yamcs/tests/verify_xtce_parity.py --emitter build_host/test/emit_sdu_vectors.exe --live-yamcs --require-live
```

## Architecture Boundaries

- **Starcom** (`starcom/`) stays the sans-I/O on-air CCSDS stack. Yamcs never lives in `starcom/`.
- **Time codes:** `NavTm` (`0x001`) carries CCSDS `301.0-B-4 §3.2` CUC Level 2 `(4,2)` monotonic/MET in its secondary header (`SecHdrFlag = 1`) and CUC Level 1 `(4,0)` TAI seconds when correlated. See [`standards/TIME_STANDARD.md`](../../../standards/TIME_STANDARD.md).
- **CSV fallback kept:** The settled `live.csv` → Open MCT path in `docs/gcs/openmct/` remains intact alongside Yamcs.

## See Also

- `docs/gcs/README.md` — host computer roles & Yamcs vs. COSMOS rationale
- `standards/TIME_STANDARD.md` — Rocket-Chip CUC/TAI/UTC/local time standard
- `docs/gcs/openmct/` — Open MCT operator glass
- Upstream: https://yamcs.org/ · https://github.com/yamcs/yamcs · https://github.com/akhenry/openmct-yamcs
