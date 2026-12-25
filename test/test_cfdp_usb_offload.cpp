// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Host tests for CfdpUsbOffload backed by NorFlashLogStore::read_session().

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "logging/cfdp_usb_offload.h"
#include "logging/log_store.h"
#include "logging/sensor_page_log.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/cfdp/entity.h"

using namespace rc::logging;
using namespace rc::log_store;
using namespace starcom::cfdp;

TEST(CfdpUsbOffloadTest, RoundTripFromNorLogStoreGatesAutoEraseOnFinishedOk) {
    MemoryFlashBackend<32U, 16U> flash;
    NorFlashLogStore<MemoryFlashBackend<32U, 16U>> store(flash);
    store.scan();

    // Populate a 3-page Format 3 session in NOR flash.
    rc::spl::PageBuilder pb;
    for (uint32_t seq = 0U; seq < 3U; ++seq) {
        pb.begin(5U, seq);
        const uint8_t rec[10] = {0x08U, 0x15U, 0xC0U, static_cast<uint8_t>(seq),
                                 0x00U, 0x03U, 0x11U, 0x22U, 0x33U, 0x44U};
        ASSERT_TRUE(pb.add(rec, sizeof(rec)));
        ASSERT_TRUE(store.append_page(pb.finalize()));
    }

    SessionSpan span{};
    ASSERT_TRUE(store.find_session(5U, &span));
    EXPECT_EQ(span.page_count, 3U);
    EXPECT_EQ(span.total_bytes, 768U);

    CfdpUsbOffload offload{};
    ASSERT_TRUE(offload.begin(span, 101U, true, 1000U));
    EXPECT_FALSE(offload.auto_erase_permitted(true, true));

    Class1Receiver rx{};
    rx.reset(ReceiverConfig{kCfdpGroundEntityId, 2000U});

    std::vector<uint8_t> rx_bytes(span.total_bytes, 0U);
    std::array<uint8_t, kCfdpUsbMaxFrameBytes> frame{};
    std::array<uint8_t, kCfdpUsbMaxChunkBytes> chunk{};

    for (int guard = 0; (guard < 16) && (offload.state() != SenderState::kAwaitFinished); ++guard) {
        size_t got = 0U;
        if (offload.needs_file_chunk()) {
            got = store.read_session(span.session_id, offload.next_file_offset(),
                                     chunk.data(), chunk.size());
            ASSERT_GT(got, 0U);
        }
        const size_t flen = offload.poll_tx_frame(
            frame.data(), frame.size(), chunk.data(), got, 1000U);
        ASSERT_GT(flen, kCfdpUsbFrameHeaderBytes);
        EXPECT_EQ(frame[0], kCfdpUsbSync0);
        EXPECT_EQ(frame[1], kCfdpUsbSync1);

        const auto sp_dec = starcom::ccsds::decodeSpacePacket(
            std::as_bytes(std::span<const uint8_t>(
                frame.data() + kCfdpUsbFrameHeaderBytes,
                flen - kCfdpUsbFrameHeaderBytes)));
        ASSERT_TRUE(sp_dec.has_value());
        EXPECT_EQ(static_cast<uint16_t>(sp_dec->fields.apid), rc::log_ccsds::kApidCfdp);

        const auto r = rx.onRxPdu(sp_dec->data, 1000U);
        ASSERT_TRUE(r.has_value());
        if (r->has_data) {
            std::memcpy(rx_bytes.data() + r->offset, r->data.data(), r->data.size());
        }
    }

    EXPECT_EQ(offload.state(), SenderState::kAwaitFinished);
    EXPECT_FALSE(offload.auto_erase_permitted(true, true));
    ASSERT_TRUE(rx.finishedPending());
    EXPECT_EQ(rx.condition(), ConditionCode::kNoError);
    EXPECT_EQ(rx.metadata().src_name.view(), "FLT_0005.RCLOG");

    // Verify exact byte-for-byte match against NOR flash session.
    std::vector<uint8_t> expected(span.total_bytes, 0U);
    ASSERT_EQ(store.read_session(5U, 0U, expected.data(), expected.size()), expected.size());
    EXPECT_EQ(rx_bytes, expected);

    // Send Finished PDU back wrapped in APID 0x01F Space Packet.
    std::array<std::byte, 64> fin_pdu{};
    const auto fin_len = rx.pollEmitFinished(fin_pdu);
    ASSERT_TRUE(fin_len.has_value());

    starcom::ccsds::SpacePacketFields spf{};
    spf.telecommand = true;
    spf.apid = static_cast<starcom::ccsds::Apid>(rc::log_ccsds::kApidCfdp);
    spf.seq_flags = 0b11U;
    std::array<uint8_t, 96> fin_frame{};
    const auto sp_len = starcom::ccsds::encodeSpacePacket(
        std::span<std::byte>(
            reinterpret_cast<std::byte*>(fin_frame.data() + kCfdpUsbFrameHeaderBytes),
            fin_frame.size() - kCfdpUsbFrameHeaderBytes),
        spf, std::span<const std::byte>(fin_pdu.data(), *fin_len));
    ASSERT_TRUE(sp_len.has_value());
    fin_frame[0] = kCfdpUsbSync0;
    fin_frame[1] = kCfdpUsbSync1;
    fin_frame[2] = static_cast<uint8_t>((*sp_len >> 8U) & 0xFFU);
    fin_frame[3] = static_cast<uint8_t>(*sp_len & 0xFFU);

    EXPECT_TRUE(offload.on_rx_frame(fin_frame.data(), kCfdpUsbFrameHeaderBytes + *sp_len));
    EXPECT_TRUE(offload.closure_verified_ok());
    // Auto-erase allowed ONLY when logger is IDLE and vehicle is on the ground.
    EXPECT_TRUE(offload.auto_erase_permitted(true, true));
    EXPECT_FALSE(offload.auto_erase_permitted(false, true));
    EXPECT_FALSE(offload.auto_erase_permitted(true, false));
}
