// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Host unit tests for rc::logging::CfdpRfOffload (Phase 3 Proximity-1 RF
// CFDP Class 2 adapter, two-input state gate, MTU reconciliation, control
// codecs, and Station USB frame parser).

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

#include "logging/cfdp_rf_offload.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/cfdp/entity.h"

namespace {

using namespace rc::logging;

TEST(CfdpRfOffloadTest, TwoInputStateGateAndQuiescentAbortPolicy) {
    // Allowed read-only states: kIdle, kLanded, quiescent kAbort when logger not recording
    EXPECT_TRUE(cfdp_rf_read_permitted({rc::FlightPhase::kIdle, false, LOGGER_HSM_IDLE}));
    EXPECT_TRUE(cfdp_rf_read_permitted({rc::FlightPhase::kIdle, false, LOGGER_HSM_STOPPED}));
    EXPECT_TRUE(cfdp_rf_read_permitted({rc::FlightPhase::kIdle, false, LOGGER_HSM_FULL}));
    EXPECT_TRUE(cfdp_rf_read_permitted({rc::FlightPhase::kLanded, false, LOGGER_HSM_STOPPED}));
    EXPECT_TRUE(cfdp_rf_read_permitted({rc::FlightPhase::kAbort, true, LOGGER_HSM_STOPPED}));

    // Refused: airborne kAbort (abort_quiescent == false), kFault, active flight phases
    EXPECT_FALSE(cfdp_rf_read_permitted({rc::FlightPhase::kAbort, false, LOGGER_HSM_STOPPED}));
    EXPECT_FALSE(cfdp_rf_read_permitted({rc::FlightPhase::kFault, false, LOGGER_HSM_IDLE}));
    EXPECT_FALSE(cfdp_rf_read_permitted({rc::FlightPhase::kArmed, false, LOGGER_HSM_IDLE}));
    EXPECT_FALSE(cfdp_rf_read_permitted({rc::FlightPhase::kBoost, false, LOGGER_HSM_STOPPED}));

    // Refused: logger actively armed/recording regardless of flight phase
    EXPECT_FALSE(cfdp_rf_read_permitted({rc::FlightPhase::kIdle, false, LOGGER_HSM_ARMED}));
    EXPECT_FALSE(cfdp_rf_read_permitted({rc::FlightPhase::kLanded, false, LOGGER_HSM_LOGGING}));
    EXPECT_FALSE(cfdp_rf_read_permitted({rc::FlightPhase::kAbort, true, LOGGER_HSM_LOGGING}));

    // Explicit two-step erase strictly requires kIdle + LOGGER_HSM_IDLE + magic + not busy
    EXPECT_TRUE(cfdp_rf_explicit_erase_permitted(
        {rc::FlightPhase::kIdle, false, LOGGER_HSM_IDLE}, true, false));
    EXPECT_FALSE(cfdp_rf_explicit_erase_permitted(
        {rc::FlightPhase::kLanded, false, LOGGER_HSM_STOPPED}, true, false));
    EXPECT_FALSE(cfdp_rf_explicit_erase_permitted(
        {rc::FlightPhase::kAbort, true, LOGGER_HSM_STOPPED}, true, false));
    EXPECT_FALSE(cfdp_rf_explicit_erase_permitted(
        {rc::FlightPhase::kIdle, false, LOGGER_HSM_IDLE}, false, false));
    EXPECT_FALSE(cfdp_rf_explicit_erase_permitted(
        {rc::FlightPhase::kIdle, false, LOGGER_HSM_IDLE}, true, true));

    // Session list includes used_pages / total_pages storage readout and fits LoRa MTU
    rc::log_store::SessionSpan span{};
    span.session_id = 3U;
    span.total_bytes = 8192U;
    std::array<uint8_t, 128> list_sp{};
    const size_t list_len = cfdp_rf_encode_session_list_sp(
        list_sp.data(), list_sp.size(), 1U, &span, 1U, {24000U, 30608U});
    ASSERT_GT(list_len, 18U);
    EXPECT_LE(12U + list_len, 128U);

    // Explicit erase request requires exact "ERAS" magic
    const std::array<std::byte, 8> good_erase = {
        std::byte{'R'}, std::byte{'C'}, std::byte{0x04}, std::byte{0x00},
        std::byte{'E'}, std::byte{'R'}, std::byte{'A'}, std::byte{'S'},
    };
    CfdpRfCtrlRequest req{};
    ASSERT_TRUE(cfdp_rf_decode_ctrl_request(good_erase, &req));
    EXPECT_EQ(req.op, CfdpRfCtrlOp::kEraseAll);
    EXPECT_TRUE(req.erase_magic_ok);

    const std::array<std::byte, 8> bad_erase = {
        std::byte{'R'}, std::byte{'C'}, std::byte{0x04}, std::byte{0x00},
        std::byte{'N'}, std::byte{'O'}, std::byte{'P'}, std::byte{'E'},
    };
    ASSERT_TRUE(cfdp_rf_decode_ctrl_request(bad_erase, &req));
    EXPECT_EQ(req.op, CfdpRfCtrlOp::kEraseAll);
    EXPECT_FALSE(req.erase_magic_ok);
}

TEST(CfdpRfOffloadTest, ModemMtuReconciliationAndUsbParser) {
    // LoRa: 88 B chunk + 34 B overhead = 122 B <= 128 B sx1276::kLoRaMaxPayload
    EXPECT_EQ(cfdp_rf_max_chunk_bytes(false), 88U);
    // FSK: 200 B chunk + 34 B overhead = 234 B <= 255 B RadioTxEvt::buf
    EXPECT_EQ(cfdp_rf_max_chunk_bytes(true), 200U);

    // Station USB parser ignores normal ASCII keys and MAVLink STX
    CfdpUsbFrameParser parser{};
    bool ready = false;
    EXPECT_FALSE(parser.feed(static_cast<uint8_t>('x'), &ready));
    EXPECT_FALSE(ready);
    EXPECT_FALSE(parser.feed(0xFDU, &ready));
    EXPECT_FALSE(ready);

    // Valid [0xCF, 0xDF, len_hi, len_lo][SpacePacket]
    std::array<uint8_t, 64> sp{};
    const size_t sp_len = cfdp_rf_encode_refusal_sp(
        sp.data(), sp.size(), 7U, CfdpRfRefusalReason::kStateGateRefused, 3U);
    ASSERT_GT(sp_len, 6U);

    EXPECT_TRUE(parser.feed(kCfdpUsbSync0, &ready));
    EXPECT_FALSE(ready);
    EXPECT_TRUE(parser.feed(kCfdpUsbSync1, &ready));
    EXPECT_FALSE(ready);
    EXPECT_TRUE(parser.feed(static_cast<uint8_t>((sp_len >> 8U) & 0xFFU), &ready));
    EXPECT_FALSE(ready);
    EXPECT_TRUE(parser.feed(static_cast<uint8_t>(sp_len & 0xFFU), &ready));
    EXPECT_FALSE(ready);
    for (size_t i = 0U; i < sp_len; ++i) {
        EXPECT_TRUE(parser.feed(sp[i], &ready));
        EXPECT_EQ(ready, (i + 1U) == sp_len);
    }
    EXPECT_EQ(parser.frame().size(), sp_len);
    EXPECT_EQ(std::memcmp(parser.frame().data(), sp.data(), sp_len), 0);
}

TEST(CfdpRfOffloadTest, ForcedDropClass2RoundTripAndAbortOnArm) {
    std::array<uint8_t, 512> src_file{};
    for (size_t i = 0U; i < src_file.size(); ++i) {
        src_file[i] = static_cast<uint8_t>((i * 29U + 7U) & 0xFFU);
    }
    rc::log_store::SessionSpan span{};
    span.session_id = 4U;
    span.total_bytes = static_cast<uint32_t>(src_file.size());

    const CfdpRfGateInput idle_gate{rc::FlightPhase::kIdle, false, LOGGER_HSM_IDLE};
    CfdpRfOffload tx{};
    ASSERT_EQ(tx.begin(idle_gate, span, 11U, 0U), CfdpRfRefusalReason::kNone);

    starcom::cfdp::Class2Receiver rx{};
    starcom::cfdp::Class2ReceiverConfig rcfg{};
    rcfg.local_entity_id = kCfdpGroundEntityId;
    rcfg.nak_timeout_ms = 300U;
    rcfg.ack_timeout_ms = 400U;
    rx.reset(rcfg);

    std::array<uint8_t, 512> rx_file{};
    std::array<uint8_t, kCfdpRfMaxSpacePacketBytes> sp_buf{};
    std::array<std::byte, kCfdpRfMaxSpacePacketBytes> rx_pdu{};
    bool dropped_one_chunk = false;
    uint32_t now_ms = 0U;

    for (int step = 0; (step < 100) &&
         ((tx.state() != starcom::cfdp::Class2SenderState::kComplete) ||
          (rx.state() != starcom::cfdp::Class2ReceiverState::kComplete)); ++step) {
        now_ms += 100U;
        tx.tick(idle_gate, now_ms);
        rx.tick(now_ms);

        const uint8_t* chunk_ptr = nullptr;
        size_t chunk_len = 0U;
        if (tx.needs_file_chunk()) {
            const uint32_t off = tx.next_file_offset();
            const uint32_t max_b = tx.next_chunk_max_bytes();
            const size_t cap = cfdp_rf_max_chunk_bytes(false);  // LoRa 88 B MTU
            chunk_len = (max_b < cap) ? static_cast<size_t>(max_b) : cap;
            chunk_ptr = src_file.data() + off;
        }
        const size_t n = tx.poll_tx_space_packet(
            idle_gate, sp_buf.data(), sp_buf.size(), chunk_ptr, chunk_len, now_ms);
        if (n > 0U) {
            // Verify LoRa PLTU ceiling: 7 B PLTU + 5 B V3 + SP <= 128 B
            EXPECT_LE(12U + n, 128U);
            const auto sp = starcom::ccsds::decodeSpacePacket(
                std::as_bytes(std::span<const uint8_t>(sp_buf.data(), n)));
            ASSERT_TRUE(sp.has_value());
            EXPECT_EQ(static_cast<uint16_t>(sp->fields.apid), rc::log_ccsds::kApidCfdp);
            const auto dec = starcom::cfdp::decodePdu(sp->data);
            ASSERT_TRUE(dec.has_value());
            if ((dec->header.pdu_type == starcom::cfdp::PduType::kFileData) &&
                !dropped_one_chunk && (step > 2)) {
                dropped_one_chunk = true;
            } else {
                const auto rres = rx.onRxPdu(sp->data, now_ms);
                ASSERT_TRUE(rres.has_value());
                if (rres->has_data) {
                    std::memcpy(rx_file.data() + rres->offset,
                                rres->data.data(), rres->data.size());
                }
            }
        }
        const auto rn = rx.pollEmit(rx_pdu, now_ms);
        ASSERT_TRUE(rn.has_value());
        if (*rn > 0U) {
            EXPECT_TRUE(tx.on_rx_pdu(
                std::span<const std::byte>(rx_pdu.data(), *rn), now_ms));
        }
    }

    EXPECT_TRUE(dropped_one_chunk);
    EXPECT_EQ(tx.state(), starcom::cfdp::Class2SenderState::kComplete);
    EXPECT_EQ(rx.state(), starcom::cfdp::Class2ReceiverState::kComplete);
    EXPECT_EQ(std::memcmp(src_file.data(), rx_file.data(), src_file.size()), 0);
    EXPECT_TRUE(tx.closure_verified_ok());

    // Mid-transfer abort immediately if vehicle arms!
    ASSERT_EQ(tx.begin(idle_gate, span, 12U, 1000U), CfdpRfRefusalReason::kNone);
    EXPECT_TRUE(tx.active());
    const CfdpRfGateInput armed_gate{rc::FlightPhase::kArmed, false, LOGGER_HSM_ARMED};
    tx.tick(armed_gate, 1050U);
    EXPECT_FALSE(tx.active());
}

}  // namespace
