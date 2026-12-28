# CCSDS 727.0-B-5 (CFDP Issue 5) PICS Proforma — Class 1 + Class 2 (RF)

**Status:** Draft (engineering conformance statement; no external third-party test house run claimed).  
**Book:** CCSDS 727.0-B-5, *CCSDS File Delivery Protocol (CFDP)*, Blue Book Issue 5, July 2020 (EC 1 September 2024).  
**Implementation:**
- **Starcom core (`starcom::cfdp`):** `starcom/include/starcom/cfdp/{checksum,pdu,entity}.h`, `starcom/src/cfdp/{checksum,pdu,entity,class2}.cpp` (zero-heap `STARCOM_HEAP_WRAP` verified, `-Wstack-usage=1024`, sans-I/O, no Pico SDK dependencies).
- **Rocket-Chip UT adapters:** `src/logging/cfdp_usb_offload.{h,cpp}` (USB Class 1 + Closure) and `src/logging/cfdp_rf_offload.{h,cpp}` + `AO_Telemetry` (Proximity-1 RF Class 2 over `APID 0x01F` + Station transparent USB relay).
- **Host offload / interop verifier:** `scripts/cfdp_offload.py` (USB + `--rf` Class 2 Receiver), `scripts/test_cfdp_offload.py`, `test/test_cfdp_rf_offload.cpp`.

---

## 1. Profile Scope

| Capability | Class 1 (Unacknowledged) | Class 2 (Acknowledged) | Notes |
|---|---|---|---|
| **Implemented (Phase 3)** | **Supported (Sender + Receiver + Transaction Closure §4.6.3)** | **Supported (Sender + Receiver + ACK/NAK + Timers §4.6.4, §4.7, §4.10)** | Two-input RF safety gate (`kIdle` / `kLanded` / quiescent ground `kAbort` AND logger not recording); auto-delete strictly `kIdle + LOGGER_HSM_IDLE`. |

---

## 2. Annex A Requirements Trace (Class 1 Unacknowledged + Transaction Closure)

| ICS Item | Clause / Table | Requirement | Status | Support | Verification / Evidence |
|---|---|---|---|---|---|
| `CFDP-1S-01` | §5.1, Table 5-1 | Fixed PDU header (Version `001` = Issue 5, PDU type, direction, transmission mode, CRC flag, large file flag, data field length) | M | **Yes** | `starcom/tests/unit/test_cfdp.cpp::test_metadata_table59_closure_bit_and_crc16` (rejects v0 `0x00`, verifies byte 0 = `0x26`) |
| `CFDP-1S-02` | §5.1, Table 5-1 | Variable entity ID (`1..8 B`) and transaction sequence number (`1..8 B`) | M | **Yes** | `pdu.cpp::encode*`/`decodePdu`; tested in `test_cfdp.cpp` |
| `CFDP-1S-06` | §4.1.2, Table 5-1 | Mandatory PDU 16-bit CRC-CCITT (`0x1021`, init `0xFFFF`, no final XOR) when `crc_flag = 1` | O (M in RC profile) | **Yes** | `checksum.cpp::crc16Ccitt` (`"123456789" -> 0x29B1`); bit-flip rejection in `test_cfdp.cpp` |
| `CFDP-1S-10` | §5.2.5, Table 5-9 | Metadata PDU encoding/decoding (`0x07`, file size, LV source & destination names) | M | **Yes** | `pdu.cpp::encodeMetadataPdu`/`decodeMetadataData`; `test_cfdp.cpp` |
| `CFDP-1S-11` | §5.2.5, Table 5-9 | **Closure Requested flag at bit 6 (`0x40`)** (NOT legacy cFS bit 7 `0x80` bug) | O (M for Closure) | **Yes** | `pdu.h::kMetadataClosureMask = 0x40U`; explicitly asserted `buf[11] == 0x40` in `test_cfdp.cpp` and `scripts/test_cfdp_offload.py` |
| `CFDP-1S-14` | §5.3, Table 5-14 | File Data PDU (`pdu_type = 1`, 32-bit file offset + data octets) | M | **Yes** | `pdu.cpp::encodeFileDataPdu`/`decodeFileData`; `test_cfdp.cpp`, `test_cfdp_usb_offload.cpp` |
| `CFDP-1S-16` | §5.2.2, Table 5-6 | EOF PDU (`0x04`, condition code Table 5-5, 32-bit checksum, 32-bit file size) | M | **Yes** | `pdu.cpp::encodeEofPdu`/`decodeEofData`; `test_cfdp.cpp` |
| `CFDP-1S-18` | §5.2.3, Table 5-7 | Finished PDU (`0x05`, condition code, Data Complete bit `0=complete / 1=incomplete`, File Status `[1:0]`, direction `= 1`) | C (Closure) | **Yes** | `pdu.cpp::encodeFinishedPdu`/`decodeFinishedData`; `test_cfdp.cpp`, `test_cfdp_usb_offload.cpp` |
| `CFDP-1S-22` | §4.2.2 | 32-bit Modular Checksum (Type `0`, 4-octet big-endian aligned word sum mod `2^32`) | M | **Yes** | `checksum.cpp::ModularChecksum` (arbitrary chunks + out-of-order); verified against `0x06080304` in `test_cfdp.cpp` and `test_cfdp_offload.py` |
| `CFDP-1S-25` | §4.2.2, Table 5-9 | Null Checksum (Type `15`, always `0x00000000`) | M | **Yes** | `entity.cpp` (`ChecksumType::kNull`); tested in `test_cfdp.cpp` |
| `CFDP-1S-30` | §4.6.3 | Unacknowledged Class 1 Transaction Closure & Check timer (`kCheckLimitReached` on missing data) | O (M in RC profile) | **Yes** | `Class1Sender` (`kAwaitFinished` + timeout) & `Class1Receiver` (`kCheckWait` + `check_timeout_ms`); tested in `test_cfdp.cpp` |
| `CFDP-1S-35` | §3.2.15, §5.4.1–§5.4.2, Tables 5-15..5-18 | Filestore Request (`0x00`, `DeleteFile = 0x01`) & Filestore Response (`0x01`) TLV | O | **Yes** | `pdu.cpp`, `entity.cpp`, `cfdp_usb_offload.cpp::auto_erase_permitted()` (strictly gated on Table 5-7 `Finished OK` + `IDLE` + ground state) |
| `CFDP-1S-40` | §5.1, Table 5-1 | 64-bit Large File Flag (`large_file = 1`, files `> 4 GiB`) | O | **No** | Explicitly rejected with `CfdpError::kUnsupportedLargeFile` (on-board flash `<= 16 MiB`) |
| `CFDP-2S-01` | §5.2.4, Table 5-8 | ACK PDU codec (`0x06`, acked directive EOF/Finished, subtype `0000` for EOF / `0001` for Finished, condition code, 2-bit transaction status) | M (Class 2) | **Yes** | `pdu.cpp::encodeAckPdu`/`decodeAckData`; `test_cfdp.cpp::test_ack_and_nak_table58_table510_codecs`, `scripts/test_cfdp_offload.py` |
| `CFDP-2S-02` | §5.2.6, Tables 5-10, 5-11 | NAK PDU codec (`0x08`, start/end scope, up to `16` fixed-capacity `(start, end)` segment requests with `(0,0)` = Metadata) | M (Class 2) | **Yes** | `pdu.cpp::encodeNakPdu`/`decodeNakData`; `test_cfdp.cpp`, `scripts/test_cfdp_offload.py` |
| `CFDP-2S-03` | §4.6.4.2 | Class 2 Sender NAK retransmission queue (Metadata + coalesced FileData byte extents, segmentation-independent per `§4.6.4.2.2`) | M (Class 2) | **Yes** | `class2.cpp::Class2Sender`; `test_cfdp.cpp::test_class2_forced_drops_reordering_and_zero_heap`, `test_cfdp_rf_offload.cpp` |
| `CFDP-2S-04` | §4.6.4.3 | Class 2 Receiver merged-extents gap tracker (idempotent duplicate-safe Modular Checksum, missing-Metadata detection `§4.6.4.3.2`, NAK timer & limit) | M (Class 2) | **Yes** | `class2.cpp::Class2Receiver`, `scripts/cfdp_offload.py::CfdpClass2Receiver`; `test_cfdp.cpp`, `scripts/test_cfdp_offload.py` |
| `CFDP-2S-05` | §4.7.1, §4.7.2 | Positive Acknowledgment timer & limit for EOF and Finished PDUs, including immediate ACK on duplicate Finished (`§4.7.2 NOTE 2`) | M (Class 2) | **Yes** | `class2.cpp::Class2Sender`/`Class2Receiver`; `test_cfdp.cpp::test_class2_timer_limits` |
| `CFDP-2S-06` | §4.10.1 | Transaction Inactivity monitor timer & `kInactivityDetected` fault declaration | M (Class 2) | **Yes** | `class2.cpp::Class2Sender::tick()`/`Class2Receiver::tick()`; `test_cfdp.cpp` |
| `CFDP-2S-07` | §4.6.4 + RC Safety Gate | Proximity-1 RF `APID 0x01F` binding (LoRa `88 B` / FSK `200 B` MTU, two-input state gate with quiescent-`kAbort`, Station transparent USB relay) | O (RC RF) | **Yes** | `src/logging/cfdp_rf_offload.{h,cpp}`, `ao_telemetry.cpp`, `test/test_cfdp_rf_offload.cpp`, live 2-board forced-drop bench |
