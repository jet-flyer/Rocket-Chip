# CCSDS Layer Flowchart (Standard vs. Starcom & Rocket-Chip Implementation)

**Primary sources win.** Always open and verify the cited CCSDS Blue Books under `starcom/standards/ccsds/` before trusting any summary diagram or table.

> [!IMPORTANT]
> **Strict Two-Mode Separation Rule (matches [`starcom/standards/ccsds/navigator/README.md`](../standards/ccsds/navigator/README.md)):**
> - **Section 1 (STANDARD VIEW)** shows **only** CCSDS Blue Book specifications and normative book-to-book references. Zero Starcom, Rocket-Chip, SX1276, LoRa, or RP2350 specifics appear in Section 1.
> - **Section 2 & Section 3 (IMPLEMENTATION VIEW)** map Starcom (`starcom::ccsds`) and Rocket-Chip (`src/starcom_adapt/`, `src/active_objects/`, `src/drivers/`) code onto those layers, explicitly labeling **Landed (`main`)**, **Planned (FSK Overhaul)**, and **Project Deviations**. Our code is **not** CCSDS doctrine.

---

## 1. STANDARD VIEW — CCSDS Blue Book Reference & Data Flow

Pure Blue Book functional layering and inter-book normative references across the four layers used in this workspace (`133.0-B-2`, `211.0-B-6`, `211.2-B-3`, `211.1-B-4`, plus referenced `301.0-B-4`, `660.0-B-2`, and `732.1-B-3`):

```mermaid
flowchart TB
  subgraph BOOK_DATA["Data Definition & Network / Application Books (Non-Prox-1 Specs)"]
    B660["CCSDS 660.0-B-2\nXTCE Telemetry & Command Metadata"]
    B301["CCSDS 301.0-B-4\nTime Code Formats (CUC)"]
    B133["CCSDS 133.0-B-2 §4.1\nSpace Packet Protocol (6 B Header + User Data)"]
    B660 -.->|"describes packet layout"| B133
    B301 -.->|"defines time format inside"| B133
  end

  subgraph BOOK_DLL["CCSDS 211.0-B-6 — Proximity-1 Data Link Layer"]
    B211_FRAME["§3.2.2 Version-3 Transfer Frame (5–2048 B)\n[or 732.1-B-3 §4.1 USLP V-4; never mixed per 211.2 §3.2.4]"]
    B211_SPDU["§3.2.4 & Annex B1 SPDUs / Directives\nPLCW (16-bit), Type 1 (§B1.2.6 / §B1.7 / SCID), Type 2 Time (§3.2.4.4.3)"]
    B211_COPP["§4 & §7 COP-P\nFOP-P (TX seq/retx) & FARM-P (RX accept)"]
    B211_MAC["§6 MAC & I/O Services\nHailing, S51/S50/S58 TX, S2/S61/S60 RX"]
    B211_TIME["§5 Timing Services\nSENT_TIME_BUFFER & RECEIVE_TIME_BUFFER (§5.2, §5.4)"]
    B211_MIB["Annex C Managed Parameters (MIB)\nSCID, PCID, Maximum_Frame_Length, Durations"]
    B133 -->|"SDU Octets / Packets"| B211_FRAME
    B211_FRAME -->|"Seq / Exp Frames"| B211_COPP
    B211_COPP -->|"U-frames"| B211_MAC
    B211_SPDU -->|"P-frames (Expedited)"| B211_MAC
    B211_MIB -.->|"parameterizes"| B211_FRAME
    B211_MIB -.->|"parameterizes"| B211_COPP
    B211_MIB -.->|"parameterizes"| B211_MAC
    B211_MAC -.->|"Time Sample (§5.2)"| B211_TIME
    B301 -.->|"CUC payload in Type 2 SPDU"| B211_SPDU
  end

  subgraph BOOK_CS["CCSDS 211.2-B-3 — Coding & Synchronization Sublayer"]
    B211_2_PLTU["§3.2 & Annex C PLTU\n3 B ASM (0xFAF320) + Transfer Frame + CRC-32"]
    B211_2_STREAM["§3.3 & §3.5.3 Channel-Symbol Stream\nS51 Acq (0x352EF853) -> S50 PLTUs/Idle -> S58 Tail"]
    B211_2_CODE["§3.4 Channel Coding (O.1 Options)\nUncoded | §3.4.3 Conv K=7 r=1/2 | §3.4.4-5 LDPC + 255-bit Rand"]
    B211_2_TAG["§3.5.6 & §3.6.8 Time Tags\nEgress & Ingress ASM Trailing-Edge Clock Latch"]
    B211_MAC -->|"Frames & TX/RX Control"| B211_2_PLTU
    B211_2_PLTU -->|"Back-to-back PLTUs"| B211_2_STREAM
    B211_2_STREAM -->|"Uncoded or Coded Bits"| B211_2_CODE
    B211_2_STREAM -->|"ASM Bit-23 Event"| B211_2_TAG
    B211_2_TAG -.->|"feeds §5 buffers"| B211_TIME
  end

  subgraph BOOK_PHY["CCSDS 211.1-B-4 — Physical Layer"]
    B211_1_CTRL["Tables 3-2 & 3-3 Control Signals\nTRANSMIT, MODULATION, CARRIER_ACQUIRED, SYMBOL_LOCK"]
    B211_1_RATE["§3.3.6 Data Rates (2..256 kb/s, powers of 2)\nReferenced by 211.0-B-6 §B1.2.6"]
    B211_1_RF["§3.3.2 & §3.4 RF & Modulation\nUHF / S-Band Bi-Phase-L PM, RHCP, §3.4.1 Stability"]
    B211_2_CODE -->|"Channel Symbol Clock & Data"| B211_1_RF
    B211_MAC -.->|"Commands RF Mode"| B211_1_CTRL
    B211_1_CTRL -.->|"Carrier / Lock Signals"| B211_MAC
    B211_1_RATE -.->|"Selects Symbol Rate R_cs"| B211_1_RF
  end
```

---

## 2. IMPLEMENTATION VIEW — Starcom & Rocket-Chip Functional Flow (NOT THE STANDARD)

> [!WARNING]
> **IMPLEMENTATION VIEW (This is our code, not CCSDS doctrine):** Dashed red/amber notes indicate project deviations, hardware constraints, or components implemented under [`FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md`](../../docs/plans/historical/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md). Starcom (`starcom::ccsds`) stays strictly sans-I/O, zero-heap, and zero-QP per [`CONTRIBUTING.md`](../CONTRIBUTING.md).

```mermaid
flowchart TB
  subgraph RC_APP["Rocket-Chip Application Layer (src/active_objects/, docs/gcs/yamcs/)"]
    XTCE_RC["rocketchip.xml (XTCE 660.0-B-2)\n& generate_mdb.py (Landed)"]
    SDU_CODEC["rc_sdu_codecs & AO_Telemetry (Landed)\nAPIDs 0x001 NavTm (CUC TAI), 0x003 CmdTc, 0x006 CmdAck"]
    APID_TIME["APID 0x002 Link/Time Telemetry\n(Planned Stage 4a)"]
    XTCE_RC -.->|"parity oracle"| SDU_CODEC
    XTCE_RC -.->|"parity oracle"| APID_TIME
  end

  subgraph STARCOM_CORE["starcom::ccsds — Portable, Sans-I/O, Zero-Heap, Zero-QP (starcom/)"]
    SC_SPP["SpacePacketEndpoint & 133.0-B-2 Codec\n(Landed main)"]
    SC_COPP["CoppEndpoint & V-3 Codec\nFOP-P / FARM-P (Landed main)"]
    SC_MAC["MacSession & spdu.h (Landed main)\nEnforce Maximum_Frame_Length & Validation (Stage 1A / Track P)"]
    SC_TIME["Timing Core: SENT/RECEIVE_TIME_BUFFER\n& Type 2 Time SPDU (Planned Track P2)"]
    SC_CS["CsTxStream & CsRxSync (Planned Stage 1A)\n0x352EF853 Idle + 0xFAF320 Hunt on Decoded Bits + CRC-32\n[K=7 Stage 0.5/4b enc. on air | LDPC CSM §3.6.2]"]
    SDU_CODEC -->|"Space Packets"| SC_SPP
    SC_SPP -->|"User SDUs"| SC_COPP
    SC_COPP -->|"U-frames"| SC_MAC
    SC_MAC -->|"PLTU payloads"| SC_CS
    SC_MAC -.->|"Time samples"| SC_TIME
    SC_CS -->|"ASM bit-23 index"| SC_TIME
    SC_TIME -->|"correlated TAI"| APID_TIME
  end

  subgraph RC_ADAPT["Rocket-Chip Adaptation & Statecharts (src/starcom_adapt/, src/active_objects/)"]
    AD_PROX["Prox.c (JPL STARS MAC HSM)\n& prox_link_session (Landed main)"]
    AD_CAT["comm_catalog_map & bearer_timing (Landed LoRa;\nFSK §B1.2.6 X38 + 1-bit Modem Select in Stage 3)"]
    AD_PA4["Existing PA4 Hail Revert (Landed main)\nToken pass limit -> HAIL | E85 fade stays book-pure (§6.3.1.3.1)"]
    AD_RADIO["AO_Radio + RadioTransceiver.c (Planned Stage 2c STARS)\nEnforces 211.1-B-4 Tables 3-2 / 3-3"]
    SC_MAC <-->|"tick / events / directives"| AD_PROX
    AD_CAT -->|"catalog & durations"| AD_PROX
    AD_PROX -.->|"dead-partner recovery"| AD_PA4
    AD_PROX -->|"TX/RX turn & mode"| AD_RADIO
  end

  subgraph RC_HW["Rocket-Chip Drivers & Physical Deviations (src/drivers/, pio/)"]
    HW_FSK["Clean-Slate sx1276_fsk + PIO1 SM0/SM1 + DMA\nDIO1 (DCLK) & DIO2 (DATA), DataMode=0, ImageCal 915 MHz\n+ PIO2 SM3 CPU-Independent RF Kill (NRESET) (Stage 0.5 / Stage 2)"]
    HW_LORA["sx1276_lora (BW125/250/500 DTS Fallback)\nMax 248 B V-3 Frame / 255 B RegPayloadLength (Stage 2)"]
    HW_LEGACY["Legacy rfm95w.* (Current main; Retired in Stage 2b)"]
    DEV_BOX["STATED HARDWARE DEVIATIONS (NOT CCSDS 211.1-B-4)\n- PD1: 902–928 MHz ISM (not 435–450 / 390–405 MHz)\n- PD2: Closed for outdoor/flight via 915 MHz RHCP antennas (desk whips bench-only)\n- PD3: NRZ FSK/GFSK (not Bi-Phase-L PM)\n- N5: Whole §3.4 stated exception (proving §3.4.1 crystal ppm)"]
    AD_RADIO -->|"Continuous bitstream"| HW_FSK
    AD_RADIO -->|"DTS / A/B fallback"| HW_LORA
    AD_RADIO -.->|"current baseline only"| HW_LEGACY
    HW_FSK -.->|"subject to"| DEV_BOX
    HW_FSK -->|"PIO1 ASM-bit-23 IRQ tag"| SC_TIME
  end
```

---

## 3. Clause-to-Implementation Traceability Table

| CCSDS Book & Clause (Standard) | Starcom Core (`starcom::ccsds`) | Rocket-Chip Code / Hardware | Implementation Status & Deviations |
|---|---|---|---|
| `660.0-B-2` XTCE | Out of scope (payload-agnostic) | `docs/gcs/yamcs/mdb/rocketchip.xml`, `generate_mdb.py` | **Landed (`main`)** for `0x001/003/006`; `0x002` **Planned (Stage 4a)** |
| `301.0-B-4` CUC Time | Time-code agnostic core | `standards/TIME_STANDARD.md`, `rc_sdu_codecs` | **Landed (`main`)** in `NavTm`; `Type 2 SPDU` **Planned (Stage 4a)** |
| `133.0-B-2 §4.1` Space Packet | `packet.h`, `SpacePacketEndpoint<4>` | `prox_link_session.{h,cpp}` | **Landed (`main`)** |
| `211.0-B-6 §3.2` V-3 Frame | `v3_frame` codec | `prox_link_session` | **Landed (`main`)**; per-modem `Maximum_Frame_Length` (`248 B` LoRa / `2048 B` FSK) **Planned (Stage 1A/2)** |
| `211.0-B-6 §3.2.4 / Annex B1` SPDUs & Directives | `spdu.h`, `MacCommValue` | `comm_catalog_map.{h,cpp}` | `SET PL EXTENSIONS` **Landed (`main`)**; `§B1.2.6` (`X38`) + `1`-bit modem select **Planned (Stage 1A/3)** |
| `211.0-B-6 §4 / §7` `COP-P` | `CoppEndpoint` (`copp.{h,cpp}`) | Driven via `MacSession` | **Landed (`main`)** |
| `211.0-B-6 §6` MAC & Hailing | `MacSession` (`mac.cpp`) | `tools/stars_prox/` -> `Prox.c`, `ao_telemetry.cpp` | **Landed (`main`)** (`PA4` reverts on dead partner; `E85` holds working channel on fade per `§6.3.1.3.1`) |
| `211.0-B-6 §5` Timing Services | `SENT/RECEIVE_TIME_BUFFER`, `Type 2` | `PIO1` `DCLK` IRQ tag -> `APID 0x002` | **Planned (`Track P2` + Stage 2 + Stage 4a)** |
| `211.2-B-3 §3.2–3.6` Continuous PLTU & `0x352EF853` | `CsTxStream`, `CsRxSync` | `sx1276_fsk` + `PIO1 SM0/SM1` + DMA | **Planned (`Stage 0.5` spike, `Stage 1A`, `Stage 2`)** |
| `211.2-B-3 §3.4` Coding (`O.1`) | Optional `conv.cpp` / `ldpc` | Station RX Viterbi / LDPC benchmark | Host codecs exist in `starcom/`; live continuous-stream integration **Planned (Stage 0.5 / Stage 4b)** |
| `211.1-B-4 Tables 3-2 / 3-3` Control | `PhyControl` signals | `tools/stars_radio/` -> `RadioTransceiver.c`, `ao_radio` | Current 4-state HSM **Landed (`main`)**; STARS generation **Planned (Stage 2c)** |
| `211.1-B-4 §3.3.6` Rates, `§3.3.4` RHCP & `§3.4` | Rate table codes (`§B1.2.6`), RHCP antennas | `tools/fsk_catalog/gen_fsk_catalog.py`, `sx1276_core` | **`PD2` closed on outdoor/flight (RHCP); Exceptions `PD1` (`915 MHz`), `PD3` (FSK vs PM), `N5` (whole `§3.4` while proving `§3.4.1`)** |
