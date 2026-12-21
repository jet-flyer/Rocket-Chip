// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 2a Host GTest: PIO1 + DMA continuous FSK bitstream engine,
// 2 KiB circular RX overrun handling, ASM bit-23 timestamp interpolation,
// and mandatory PIO2 SM3 autonomous RF TX kill arming.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include "drivers/sx1276_pio_dma.h"
#include "safety/rf_tx_kill.h"
#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/v3.h"

namespace {

using starcom::ccsds::CsCoding;
using starcom::ccsds::CsRxConfig;
using starcom::ccsds::CsRxStepResult;
using starcom::ccsds::CsRxSync;
using starcom::ccsds::CsTxConfig;
using starcom::ccsds::CsTxPhase;
using starcom::ccsds::CsTxStream;
using starcom::ccsds::Pcid;
using starcom::ccsds::PortId;
using starcom::ccsds::Scid;
using starcom::ccsds::V3Fields;

std::vector<uint8_t> buildSamplePltu(uint8_t fsn, size_t payload_len) {
    std::vector<std::byte> payload(payload_len);
    for (size_t i = 0U; i < payload_len; ++i) {
        payload[i] = std::byte{
            static_cast<uint8_t>((fsn * 19U + i * 37U) & 0xFFU)};
    }
    V3Fields f{};
    f.qos_expedited = true;
    f.scid = Scid{0x155U};
    f.pcid = Pcid{0U};
    f.port_id = PortId{1U};
    f.destination = true;
    f.fsn = fsn;
    std::array<std::byte, starcom::ccsds::kTransferFrameMax> v3{};
    const auto vn = starcom::ccsds::encodeV3(v3, f, payload);
    std::vector<std::byte> pltu(*vn + 7U);
    const auto pn = starcom::ccsds::encodePltu(
        pltu, std::span<const std::byte>(v3.data(), *vn));
    pltu.resize(*pn);
    std::vector<uint8_t> out(pltu.size());
    for (size_t i = 0U; i < pltu.size(); ++i) {
        out[i] = std::to_integer<uint8_t>(pltu[i]);
    }
    return out;
}

class Sx1276PioDmaTest : public ::testing::Test {
protected:
    void SetUp() override {
        rc::sx1276_pio_test_reset();
    }
};

TEST_F(Sx1276PioDmaTest, GpioBaseSelectionForVehicleAndStation) {
    // Vehicle (Feather RP2350): DIO1=26, DIO2=27 -> GPIOBASE=0
    EXPECT_EQ(rc::sx1276_pio_gpio_base_for_pins(26U, 27U), 0U);
    // Station (Fruit Jam): DIO1=41, DIO2=42 -> GPIOBASE=16
    EXPECT_EQ(rc::sx1276_pio_gpio_base_for_pins(41U, 42U), 16U);
    EXPECT_EQ(rc::sx1276_pio_gpio_base_for_pins(31U, 32U), 16U);
    EXPECT_EQ(rc::sx1276_pio_gpio_base_for_pins(31U, 31U), 0U);
}

TEST_F(Sx1276PioDmaTest, PackUnpackRoundtripWithCsStream) {
    const auto p0 = buildSamplePltu(14U, 40U);
    const auto p1 = buildSamplePltu(15U, 96U);

    for (CsCoding coding : {CsCoding::uncoded, CsCoding::conv_k7_r12}) {
        rc::sx1276_pio_test_reset();
        ASSERT_TRUE(rc::sx1276_pio_init(rc::sx1276_pio_default_pins()));
        ASSERT_TRUE(rc::sx1276_pio_rx_start(256000U));

        CsTxStream tx{};
        CsTxConfig tcfg{coding, 128U, 160U, 8U};
        starcom::ccsds::csTxStart(tx, tcfg);

        std::vector<uint8_t> wire;
        std::array<std::byte, 64U> chunk{};
        bool q0 = false;
        bool q1 = false;
        while (tx.phase != CsTxPhase::done) {
            if (tx.phase == CsTxPhase::data &&
                !starcom::ccsds::csTxPltuInProgress(tx)) {
                if (!q0) {
                    const auto s0 = std::span<const std::byte>(
                        reinterpret_cast<const std::byte*>(p0.data()),
                        p0.size());
                    ASSERT_TRUE(starcom::ccsds::csTxQueuePltu(tx, s0).has_value());
                    q0 = true;
                } else if (!q1) {
                    const auto s1 = std::span<const std::byte>(
                        reinterpret_cast<const std::byte*>(p1.data()),
                        p1.size());
                    ASSERT_TRUE(starcom::ccsds::csTxQueuePltu(tx, s1).has_value());
                    q1 = true;
                } else {
                    starcom::ccsds::csTxEndData(tx);
                }
            }
            const size_t n = starcom::ccsds::csTxPull(tx, chunk);
            if (n == 0U) {
                break;
            }
            for (size_t i = 0U; i < n; ++i) {
                wire.push_back(std::to_integer<uint8_t>(chunk[i]));
            }
        }

        std::array<uint32_t, 512U> words{};
        const uint32_t nwords = rc::sx1276_pack_bytes_to_pio_words(
            wire.data(), static_cast<uint32_t>(wire.size()), words.data(),
            static_cast<uint32_t>(words.size()), 0x35U);
        ASSERT_GT(nwords, 0U);
        ASSERT_LE(nwords, rc::kSx1276RxRingWords);

        rc::sx1276_pio_test_push_rx_words(words.data(), nwords, 50000ULL);
        std::array<uint8_t, 2048U> drained{};
        const auto d = rc::sx1276_pio_rx_drain(
            drained.data(), static_cast<uint32_t>(drained.size()));
        EXPECT_FALSE(d.overrun);
        EXPECT_EQ(d.bytes_read, nwords * 4U);

        static CsRxSync rx{};
        CsRxConfig rcfg{};
        rcfg.coding = coding;
        starcom::ccsds::csRxInit(rx, rcfg);

        std::vector<uint8_t> fsns;
        std::array<std::byte, starcom::ccsds::kTransferFrameMax> out{};
        const auto rx_span = std::span<const std::byte>(
            reinterpret_cast<const std::byte*>(drained.data()), d.bytes_read);
        size_t pos = 0U;
        while (pos < rx_span.size()) {
            const CsRxStepResult r =
                starcom::ccsds::csRxStep(rx, rx_span.subspan(pos), out);
            pos += r.bytes_consumed;
            if (r.has_frame) {
                const auto v = starcom::ccsds::decodeV3(r.frame.frame);
                ASSERT_TRUE(v.has_value());
                fsns.push_back(v->fields.fsn);
            } else if (r.bytes_consumed == 0U) {
                break;
            }
        }
        for (;;) {
            const CsRxStepResult r = starcom::ccsds::csRxStep(rx, {}, out);
            if (!r.has_frame) {
                break;
            }
            const auto v = starcom::ccsds::decodeV3(r.frame.frame);
            ASSERT_TRUE(v.has_value());
            fsns.push_back(v->fields.fsn);
        }
        ASSERT_EQ(fsns.size(), 2U);
        EXPECT_EQ(fsns[0], 14U);
        EXPECT_EQ(fsns[1], 15U);
    }
}

TEST_F(Sx1276PioDmaTest, RxCircularRingWraparoundAndOverrun) {
    ASSERT_TRUE(rc::sx1276_pio_init(rc::sx1276_pio_default_pins()));
    ASSERT_TRUE(rc::sx1276_pio_rx_start(256000U));

    std::array<uint32_t, 256U> batch{};
    for (uint32_t i = 0U; i < batch.size(); ++i) {
        batch[i] = 0xA0000000U | i;
    }
    std::array<uint8_t, 1024U> out{};
    // Pump 3 batches (768 words > 512 ring size), draining after each.
    for (int round = 0; round < 3; ++round) {
        rc::sx1276_pio_test_push_rx_words(
            batch.data(), static_cast<uint32_t>(batch.size()),
            static_cast<uint64_t>((round + 1) * 10000));
        const auto d = rc::sx1276_pio_rx_drain(
            out.data(), static_cast<uint32_t>(out.size()));
        EXPECT_FALSE(d.overrun);
        EXPECT_EQ(d.bytes_read, 1024U);
    }
    EXPECT_EQ(rc::sx1276_pio_stats().rx_dma_overrun_count, 0U);

    // Push 513 unread words (> 512 ring capacity) -> atomic overrun detection.
    rc::sx1276_pio_test_push_rx_words(batch.data(), 256U, 40000ULL);
    rc::sx1276_pio_test_push_rx_words(batch.data(), 257U, 50000ULL);
    const auto ov = rc::sx1276_pio_rx_drain(
        out.data(), static_cast<uint32_t>(out.size()));
    EXPECT_TRUE(ov.overrun);
    EXPECT_EQ(ov.bytes_read, 0U);
    EXPECT_EQ(rc::sx1276_pio_stats().rx_dma_overrun_count, 1U);

    // Next fresh word after overrun drains cleanly without stuck state.
    const uint32_t single = 0xFAF32080U;
    rc::sx1276_pio_test_push_rx_words(&single, 1U, 51000ULL);
    const auto ok = rc::sx1276_pio_rx_drain(
        out.data(), static_cast<uint32_t>(out.size()));
    EXPECT_FALSE(ok.overrun);
    EXPECT_EQ(ok.bytes_read, 4U);
    EXPECT_EQ(out[0], 0xFAU);
    EXPECT_EQ(out[1], 0xF3U);
    EXPECT_EQ(out[2], 0x20U);
    EXPECT_EQ(out[3], 0x80U);
}

TEST_F(Sx1276PioDmaTest, AsmTimestampInterpolationAt2kAnd256k) {
    // Anchor at word 10 (ends at symbol 10 * 32 - 1 = 319) at t = 200,000 us.
    const rc::Sx1276WordAnchor a2k{10U, 200000ULL};
    uint64_t ts = 0ULL;
    // Symbol 151 (uncoded bit23 after 128 acq bits): 319 - 151 = 168 bits @ 2000 bps = 84,000 us.
    ASSERT_TRUE(rc::sx1276_interpolate_bit_timestamp_us(a2k, 151ULL, 2000U, &ts));
    EXPECT_EQ(ts, 116000ULL);

    // Coded K=7 bit23 at symbol 303 (319 - 303 = 16 symbols @ 256,000 sym/s = 62.5 us -> delta 63 us).
    const rc::Sx1276WordAnchor a256k{10U, 200000ULL};
    ASSERT_TRUE(
        rc::sx1276_interpolate_bit_timestamp_us(a256k, 303ULL, 256000U, &ts));
    EXPECT_EQ(ts, 199937ULL);

    // Target after anchor also interpolates cleanly.
    ASSERT_TRUE(
        rc::sx1276_interpolate_bit_timestamp_us(a2k, 323ULL, 2000U, &ts));
    EXPECT_EQ(ts, 202000ULL);

    EXPECT_FALSE(rc::sx1276_interpolate_bit_timestamp_us(
        rc::Sx1276WordAnchor{0U, 1000ULL}, 10ULL, 2000U, &ts));
    EXPECT_FALSE(
        rc::sx1276_interpolate_bit_timestamp_us(a2k, 10ULL, 0U, &ts));
}

TEST_F(Sx1276PioDmaTest, FiniteTxBoundsAndPio2Sm3KillIntegration) {
    ASSERT_TRUE(rc::sx1276_pio_init(rc::sx1276_pio_default_pins()));
    std::array<uint32_t, 8U> tx_words{};
    tx_words.fill(0x352EF853U);

    // Reject 0 words and > kSx1276MaxTxTurnWords.
    EXPECT_FALSE(rc::sx1276_pio_tx_start(tx_words.data(), 0U, 50U, 2, 32000U));
    EXPECT_FALSE(rc::sx1276_pio_tx_start(
        tx_words.data(), rc::kSx1276MaxTxTurnWords + 1U, 50U, 2, 32000U));
    EXPECT_FALSE(rc::rf_tx_kill_is_armed());

    // Valid start unconditionally arms PIO2 SM3 and switches DIO2 to output.
    ASSERT_TRUE(rc::sx1276_pio_tx_start(tx_words.data(), 8U, 50U, 2, 32000U));
    EXPECT_EQ(rc::sx1276_pio_mode(), rc::Sx1276PioMode::kTx);
    EXPECT_TRUE(rc::rf_tx_kill_is_armed());
    EXPECT_EQ(rc::rf_tx_kill_test_last_ticks(), 10000U);  // 2x 50 ms = 100 ms @ 100 kHz
    EXPECT_TRUE(rc::sx1276_pio_test_dio2_is_output());
    EXPECT_TRUE(rc::sx1276_pio_tx_is_busy());

    // Cannot feed next slice while active TX DMA is busy.
    EXPECT_FALSE(rc::sx1276_pio_tx_feed_slice(tx_words.data(), 4U));
    rc::sx1276_pio_test_tx_dma_complete();
    EXPECT_FALSE(rc::sx1276_pio_tx_is_busy());
    EXPECT_TRUE(rc::sx1276_pio_tx_feed_slice(tx_words.data(), 4U));
    rc::sx1276_pio_test_tx_dma_complete();

    // Normal stop disarms PIO2 SM3 and restores DIO2 to pull-up input.
    rc::sx1276_pio_tx_stop(true);
    EXPECT_EQ(rc::sx1276_pio_mode(), rc::Sx1276PioMode::kIdle);
    EXPECT_FALSE(rc::rf_tx_kill_is_armed());
    EXPECT_FALSE(rc::sx1276_pio_test_dio2_is_output());

    // 6a.3 Fault-injection mode: disarm_kill=false leaves SM3 armed to fire on hang.
    ASSERT_TRUE(rc::sx1276_pio_tx_start(tx_words.data(), 8U, 250U, 20, 256000U));
    EXPECT_EQ(rc::rf_tx_kill_test_last_ticks(), 10000U);  // +20 dBm clamped to 100 ms
    rc::sx1276_pio_tx_stop(false);
    EXPECT_TRUE(rc::rf_tx_kill_is_armed());
    rc::rf_tx_kill_test_simulate_expiry();
    EXPECT_TRUE(rc::rf_tx_kill_fired());
    rc::rf_tx_kill_clear_fault();
    EXPECT_FALSE(rc::rf_tx_kill_fired());
}

TEST_F(Sx1276PioDmaTest, DmaMpuRegionAlignmentAndFlags) {
    // Zero-length and 32-bit overflow rejected.
    EXPECT_FALSE(rc::sx1276_dma_mpu_region_regs(0x20001000U, 0U).valid);
    EXPECT_FALSE(rc::sx1276_dma_mpu_region_regs(0xFFFFFFF0U, 32U).valid);

    // Aligned 2 KiB RX ring -> BAR exact, LAR end block | S=1, P=0, EN=1 (0x05).
    const rc::DmaMpuRegionRegs rx =
        rc::sx1276_dma_mpu_region_regs(0x20010800U, rc::kSx1276RxRingBytes);
    ASSERT_TRUE(rx.valid);
    EXPECT_EQ(rx.bar, 0x20010800U);
    EXPECT_EQ(rx.lar, 0x20010FE0U | 0x05U);

    // Unaligned TX buffer expands outward to 32-byte boundaries covering every byte.
    const rc::DmaMpuRegionRegs tx =
        rc::sx1276_dma_mpu_region_regs(0x20012014U, 24U);
    ASSERT_TRUE(tx.valid);
    EXPECT_EQ(tx.bar, 0x20012000U);
    EXPECT_EQ(tx.lar, 0x20012020U | 0x05U);
}

}  // namespace
