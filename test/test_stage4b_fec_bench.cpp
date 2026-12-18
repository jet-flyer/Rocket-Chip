// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 4b (S6 Book FEC Bench — Host BSC & Equal-Eb/N0 Simulation):
// Compares 211.2-B-3 uncoded FSK, §3.4.3 K=7 r=1/2 conv, and §3.4.4-3.4.5
// LDPC(2048,1024) + 255-bit randomizer + 64-bit CSM at equal 32 kb/s info rate.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <vector>

#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/ldpc.h"
#include "starcom/ccsds/pltu.h"

namespace {

constexpr std::size_t kNavFrameBytes = 62U;  // 62 + 3 ASM + 4 CRC32 = 69 B PLTU
constexpr std::size_t kTrialsPerPoint = 200U;

struct Xorshift64 {
    std::uint64_t state = 0x9E3779B97F4A7C15ULL;

    std::uint64_t next_u64() {
        std::uint64_t x = state;
        x ^= x << 13U;
        x ^= x >> 7U;
        x ^= x << 17U;
        state = x;
        return x;
    }

    double next_unit() {
        return static_cast<double>(next_u64() >> 11U) * (1.0 / 9007199254740992.0);
    }
};

std::vector<std::byte> make_nav_pltu(std::uint8_t seq) {
    std::array<std::byte, kNavFrameBytes> frame{};
    frame[0] = std::byte{0x80U};  // TFVN = 2
    frame[1] = std::byte{0x01U};
    frame[2] = std::byte{0x00U};
    frame[3] = std::byte{static_cast<std::uint8_t>(kNavFrameBytes - 1U)};
    frame[4] = std::byte{seq};
    for (std::size_t i = 5U; i < frame.size(); ++i) {
        frame[i] = std::byte{static_cast<std::uint8_t>((i * 13U) ^ seq)};
    }
    std::array<std::byte, 80U> pltu_buf{};
    const auto pn = starcom::ccsds::encodePltu(pltu_buf, frame);
    if (!pn.has_value()) {
        return {};
    }
    return std::vector<std::byte>(pltu_buf.begin(), pltu_buf.begin() + static_cast<std::ptrdiff_t>(*pn));
}

void apply_bsc(std::vector<std::byte>& bytes, double ber, Xorshift64& rng) {
    if (ber <= 0.0) {
        return;
    }
    for (std::byte& b : bytes) {
        std::uint8_t val = std::to_integer<std::uint8_t>(b);
        for (std::size_t bit = 0U; bit < 8U; ++bit) {
            if (rng.next_unit() < ber) {
                val ^= static_cast<std::uint8_t>(1U << bit);
            }
        }
        b = std::byte{val};
    }
}

struct ModeStats {
    double fer = 0.0;
    double avg_iters = 0.0;
};

ModeStats sim_cs_mode(starcom::ccsds::CsCoding coding, double ber, Xorshift64& rng) {
    static starcom::ccsds::CsTxStream tx{};
    static starcom::ccsds::CsRxSync rx{};
    std::size_t ok_frames = 0U;
    std::array<std::byte, 512U> tx_octets{};
    std::array<std::byte, 128U> rx_frame{};

    for (std::size_t t = 0U; t < kTrialsPerPoint; ++t) {
        const auto pltu = make_nav_pltu(static_cast<std::uint8_t>(t));
        starcom::ccsds::CsTxConfig tcfg{};
        tcfg.coding = coding;
        tcfg.preamble_octets = 8U;
        tcfg.acq_bits = (coding == starcom::ccsds::CsCoding::conv_k7_r12) ? 96U : 64U;
        tcfg.tail_bits = 128U;
        starcom::ccsds::csTxStart(tx, tcfg);
        if (!starcom::ccsds::csTxQueuePltu(tx, pltu).has_value()) {
            continue;
        }
        starcom::ccsds::csTxEndData(tx);
        const std::size_t n = starcom::ccsds::csTxPull(tx, tx_octets);
        std::vector<std::byte> air(tx_octets.begin(), tx_octets.begin() + static_cast<std::ptrdiff_t>(n));
        apply_bsc(air, ber, rng);

        starcom::ccsds::CsRxConfig rcfg{};
        rcfg.coding = coding;
        rcfg.allow_1bit_asm_when_locked = true;
        rcfg.lock_timeout_bits = starcom::ccsds::kCsDefaultLockTimeoutBits;
        starcom::ccsds::csRxInit(rx, rcfg);

        bool got = false;
        std::span<const std::byte> rem(air);
        while (!rem.empty()) {
            const auto step = starcom::ccsds::csRxStep(rx, rem, rx_frame);
            rem = rem.subspan(step.bytes_consumed);
            if (step.has_frame && (step.frame.frame.size() == kNavFrameBytes)) {
                got = true;
                break;
            }
        }
        if (got) {
            ++ok_frames;
        }
    }
    return ModeStats{
        static_cast<double>(kTrialsPerPoint - ok_frames) / static_cast<double>(kTrialsPerPoint),
        0.0};
}

ModeStats sim_ldpc_mode(double ber, Xorshift64& rng) {
    static starcom::ccsds::CsTxStream tx{};
    static starcom::ccsds::CsRxSync rx{};
    static starcom::ccsds::LdpcCsmSync csm{};
    static starcom::ccsds::LdpcDecodeWork work{};
    std::size_t ok_frames = 0U;
    std::uint64_t iter_sum = 0U;
    std::array<std::byte, starcom::ccsds::kLdpcMessageOctets> block_in{};
    std::array<std::byte, starcom::ccsds::kLdpcCodedOctets> coded{};
    std::array<std::byte, starcom::ccsds::kLdpcMessageOctets> msg_out{};
    std::array<std::byte, 128U> rx_frame{};

    for (std::size_t t = 0U; t < kTrialsPerPoint; ++t) {
        const auto pltu = make_nav_pltu(static_cast<std::uint8_t>(t));
        starcom::ccsds::CsTxConfig tcfg{};
        tcfg.coding = starcom::ccsds::CsCoding::uncoded;
        tcfg.preamble_octets = 8U;
        tcfg.acq_bits = 64U;
        tcfg.tail_bits = 64U;
        starcom::ccsds::csTxStart(tx, tcfg);
        if (!starcom::ccsds::csTxQueuePltu(tx, pltu).has_value()) {
            continue;
        }
        starcom::ccsds::csTxEndData(tx);
        block_in.fill(std::byte{0x55U});
        (void)starcom::ccsds::csTxPull(tx, block_in);
        if (!starcom::ccsds::ldpcEncodeStream(coded, block_in).has_value()) {
            continue;
        }

        // Prepend 4 idle octets + CSM + randomized codeword on wire.
        std::vector<std::byte> air(4U + coded.size(), std::byte{0x55U});
        std::copy(coded.begin(), coded.end(), air.begin() + 4);
        apply_bsc(air, ber, rng);

        starcom::ccsds::ldpcCsmSyncInit(csm);
        starcom::ccsds::CsRxConfig rcfg{};
        rcfg.coding = starcom::ccsds::CsCoding::uncoded;
        starcom::ccsds::csRxInit(rx, rcfg);

        bool got = false;
        std::span<const std::byte> rem(air);
        while (!rem.empty()) {
            const auto cstep = starcom::ccsds::ldpcCsmSyncStep(csm, rem, msg_out, work);
            rem = rem.subspan(cstep.bytes_consumed);
            if (cstep.has_block) {
                iter_sum += cstep.iterations;
                if (cstep.converged) {
                    std::span<const std::byte> mrem(msg_out);
                    while (!mrem.empty()) {
                        const auto rstep = starcom::ccsds::csRxStep(rx, mrem, rx_frame);
                        mrem = mrem.subspan(rstep.bytes_consumed);
                        if (rstep.has_frame && (rstep.frame.frame.size() == kNavFrameBytes)) {
                            got = true;
                            break;
                        }
                    }
                }
            }
        }
        if (got) {
            ++ok_frames;
        }
    }
    return ModeStats{
        static_cast<double>(kTrialsPerPoint - ok_frames) / static_cast<double>(kTrialsPerPoint),
        static_cast<double>(iter_sum) / static_cast<double>(kTrialsPerPoint)};
}

TEST(Stage4bFecBench, EqualInfoRateBscFerComparison) {
    Xorshift64 rng{};
    constexpr double kBers[] = {0.0, 0.005, 0.010, 0.020, 0.030, 0.040, 0.050};
    std::printf("\n[Stage4b BSC Raw-BER FER Sweep (N=%zu, 69B PLTU)]\n", kTrialsPerPoint);
    std::printf("  raw_ber   Uncoded_FER   ConvK7_FER   LDPC_FER   LDPC_avg_iters\n");
    for (double ber : kBers) {
        const ModeStats u = sim_cs_mode(starcom::ccsds::CsCoding::uncoded, ber, rng);
        const ModeStats c = sim_cs_mode(starcom::ccsds::CsCoding::conv_k7_r12, ber, rng);
        const ModeStats l = sim_ldpc_mode(ber, rng);
        std::printf("  %7.3f      %7.3f      %7.3f    %7.3f       %6.2f\n",
                    ber, u.fer, c.fer, l.fer, l.avg_iters);
        if (ber <= 0.0) {
            EXPECT_LE(u.fer, 0.0);
            EXPECT_LE(c.fer, 0.0);
            EXPECT_LE(l.fer, 0.0);
        }
        if (std::abs(ber - 0.020) < 1e-6) {
            EXPECT_GT(u.fer, 0.90);
            EXPECT_LT(c.fer, 0.05);
            EXPECT_LT(l.fer, 0.05);
        }
    }

    // Equal info rate (32 kb/s) on noncoherent 2-FSK: P_b = 0.5 * exp(-Es / (2 * N0)).
    // Rate-1/2 coding has Es = Eb / 2 (-3.01 dB per channel symbol vs uncoded Es = Eb).
    constexpr double kEbN0Dbs[] = {10.0, 11.0, 12.0, 13.0, 14.0, 15.0};
    std::printf("\n[Stage4b Equal Info-Rate Noncoherent-FSK Eb/N0 Sweep (Es_coded = Eb/2)]\n");
    std::printf("  Eb/N0_dB   Uncoded_FER   ConvK7_FER   LDPC_FER   LDPC_avg_iters\n");
    for (double eb_db : kEbN0Dbs) {
        const double eb_lin = std::pow(10.0, eb_db / 10.0);
        const double p_unc = 0.5 * std::exp(-eb_lin / 2.0);
        const double p_cod = 0.5 * std::exp(-eb_lin / 4.0);
        const ModeStats u = sim_cs_mode(starcom::ccsds::CsCoding::uncoded, p_unc, rng);
        const ModeStats c = sim_cs_mode(starcom::ccsds::CsCoding::conv_k7_r12, p_cod, rng);
        const ModeStats l = sim_ldpc_mode(p_cod, rng);
        std::printf("  %6.1f       %7.3f      %7.3f    %7.3f       %6.2f\n",
                    eb_db, u.fer, c.fer, l.fer, l.avg_iters);
        if (eb_db >= 14.9) {
            EXPECT_LT(u.fer, 0.10);
            EXPECT_LT(c.fer, 0.05);
            EXPECT_LT(l.fer, 0.05);
        }
    }
}

}  // namespace
