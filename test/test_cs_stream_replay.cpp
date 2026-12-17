// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 1A Host GTest: 211.2-B-3 CsTxStream/CsRxSync bitstream engine,
// K=7 G2-inverted Viterbi decoder, Stage 0.5 capture replay, §B1.2.6 rate codecs,
// and dynamic per-modem Maximum_Frame_Length (DLL-167).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include "starcom/ccsds/conv.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/spdu.h"
#include "starcom/ccsds/v3.h"

namespace {

using starcom::ccsds::ConvDec;
using starcom::ccsds::ConvEnc;
using starcom::ccsds::CoppEndpoint;
using starcom::ccsds::CoppMib;
using starcom::ccsds::CsCoding;
using starcom::ccsds::CsRxConfig;
using starcom::ccsds::CsRxStepResult;
using starcom::ccsds::CsRxSync;
using starcom::ccsds::CsTxAsmMark;
using starcom::ccsds::CsTxConfig;
using starcom::ccsds::CsTxPhase;
using starcom::ccsds::CsTxStream;
using starcom::ccsds::MacDuplex;
using starcom::ccsds::MacMib;
using starcom::ccsds::MacSession;
using starcom::ccsds::Pcid;
using starcom::ccsds::PortId;
using starcom::ccsds::Scid;
using starcom::ccsds::V3Fields;

std::vector<std::byte> loadBinary(const char* rel_path) {
  std::ifstream in(rel_path, std::ios::binary | std::ios::ate);
  if (!in) {
    return {};
  }
  const auto sz = in.tellg();
  if (sz <= 0) {
    return {};
  }
  in.seekg(0, std::ios::beg);
  std::vector<std::byte> out(static_cast<std::size_t>(sz));
  in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(out.size()));
  return out;
}

std::vector<std::byte> makePltu(std::uint8_t fsn, std::size_t payload_len) {
  std::vector<std::byte> payload(payload_len);
  for (std::size_t i = 0U; i < payload_len; ++i) {
    payload[i] = std::byte{static_cast<std::uint8_t>((fsn * 23U + i * 19U) & 0xFFU)};
  }
  V3Fields f{};
  f.qos_expedited = (fsn & 1U) != 0U;
  f.scid = Scid{0x042U};
  f.pcid = Pcid{0U};
  f.port_id = PortId{1U};
  f.destination = true;
  f.fsn = fsn;
  std::array<std::byte, starcom::ccsds::kTransferFrameMax> v3{};
  const auto vn = starcom::ccsds::encodeV3(v3, f, payload);
  std::vector<std::byte> pltu(*vn + 7U);
  const auto pn =
      starcom::ccsds::encodePltu(pltu, std::span<const std::byte>(v3.data(), *vn));
  pltu.resize(*pn);
  return pltu;
}

std::vector<std::vector<std::byte>> drainRx(CsRxSync& rx,
                                            std::span<const std::byte> stream,
                                            std::vector<std::uint64_t>* marks = nullptr) {
  std::vector<std::vector<std::byte>> frames;
  std::array<std::byte, starcom::ccsds::kTransferFrameMax> out{};
  std::size_t pos = 0U;
  while (pos < stream.size()) {
    const CsRxStepResult r =
        starcom::ccsds::csRxStep(rx, stream.subspan(pos), out);
    pos += r.bytes_consumed;
    EXPECT_FALSE(r.buffer_too_small);
    if (r.has_frame) {
      frames.emplace_back(r.frame.frame.begin(), r.frame.frame.end());
      if (marks != nullptr) {
        marks->push_back(r.frame.channel_asm_bit23_idx);
      }
      continue;
    }
    if (r.bytes_consumed == 0U) {
      break;
    }
  }
  for (;;) {
    const CsRxStepResult r = starcom::ccsds::csRxStep(rx, {}, out);
    if (!r.has_frame) {
      break;
    }
    frames.emplace_back(r.frame.frame.begin(), r.frame.frame.end());
    if (marks != nullptr) {
      marks->push_back(r.frame.channel_asm_bit23_idx);
    }
  }
  return frames;
}

TEST(CsStreamStage1A, ReplayStage05HardwareCaptures) {
  const auto cap32 = loadBinary("test/data/fsk_stage05_32k_prbs.bin");
  ASSERT_FALSE(cap32.empty());
  const auto cap256 = loadBinary("test/data/fsk_stage05_256k_nav.bin");
  ASSERT_FALSE(cap256.empty());

  static CsRxSync rx{};
  CsRxConfig rcfg{};
  starcom::ccsds::csRxInit(rx, rcfg);
  const auto f32 = drainRx(rx, cap32);
  EXPECT_TRUE(f32.empty());
  EXPECT_EQ(rx.stats.idle_pn_hits, 18U);
  EXPECT_GE(rx.stats.asm_hits, 10U);
  EXPECT_GE(rx.stats.bad_tfvn_count, 10U);
  EXPECT_TRUE(starcom::ccsds::csRxStreamLocked(rx));

  starcom::ccsds::csRxInit(rx, rcfg);
  const auto f256 = drainRx(rx, cap256);
  EXPECT_TRUE(f256.empty());
  EXPECT_GE(rx.stats.idle_pn_hits, 48U);
  EXPECT_GE(rx.stats.asm_hits, 40U);
}

TEST(CsStreamStage1A, ConvG2MaxRunBoundAndNodeSync) {
  // Exhaustive 64-state proof matching Stage 0.5C R1 (max_run_0 = max_run_1 = 14 < 16).
  std::array<std::uint8_t, starcom::ccsds::kConvStates> cur0{};
  std::array<std::uint8_t, starcom::ccsds::kConvStates> cur1{};
  std::uint8_t max0 = 0U;
  std::uint8_t max1 = 0U;
  for (std::size_t step = 0U; step < starcom::ccsds::kConvStates + 2U; ++step) {
    std::array<std::uint8_t, starcom::ccsds::kConvStates> nxt0{};
    std::array<std::uint8_t, starcom::ccsds::kConvStates> nxt1{};
    for (std::size_t s = 0U; s < starcom::ccsds::kConvStates; ++s) {
      for (std::uint8_t b = 0U; b < 2U; ++b) {
        ConvEnc enc{static_cast<std::uint8_t>(s)};
        const std::uint8_t pair = starcom::ccsds::convEncodeBit(enc, b);
        const std::uint8_t c1 = static_cast<std::uint8_t>((pair >> 1U) & 1U);
        const std::uint8_t c2 = static_cast<std::uint8_t>(pair & 1U);
        if (c1 == 0U && c2 == 0U) {
          const auto cand = static_cast<std::uint8_t>(cur0[s] + 2U);
          if (cand > nxt0[enc.mem]) {
            nxt0[enc.mem] = cand;
          }
          max0 = std::max(max0, cand);
        } else if (c1 == 0U) {
          max0 = std::max(max0, static_cast<std::uint8_t>(cur0[s] + 1U));
        } else if (c2 == 0U && 1U > nxt0[enc.mem]) {
          nxt0[enc.mem] = 1U;
          max0 = std::max(max0, std::uint8_t{1U});
        }
        if (c1 == 1U && c2 == 1U) {
          const auto cand = static_cast<std::uint8_t>(cur1[s] + 2U);
          if (cand > nxt1[enc.mem]) {
            nxt1[enc.mem] = cand;
          }
          max1 = std::max(max1, cand);
        } else if (c1 == 1U) {
          max1 = std::max(max1, static_cast<std::uint8_t>(cur1[s] + 1U));
        } else if (c2 == 1U && 1U > nxt1[enc.mem]) {
          nxt1[enc.mem] = 1U;
          max1 = std::max(max1, std::uint8_t{1U});
        }
      }
    }
    const bool chg = (nxt0 != cur0) || (nxt1 != cur1);
    cur0 = nxt0;
    cur1 = nxt1;
    if (step >= starcom::ccsds::kConvStates) {
      EXPECT_FALSE(chg);
    }
  }
  EXPECT_EQ(max0, 14U);
  EXPECT_EQ(max1, 14U);
}

TEST(CsStreamStage1A, CodedAndUncodedTxRxMarksAndRateCodecs) {
  const auto p0 = makePltu(3U, 64U);
  const auto p1 = makePltu(4U, 128U);
  CsTxStream tx{};
  CsTxConfig tcfg{CsCoding::conv_k7_r12, 128U, 160U, 8U};
  starcom::ccsds::csTxStart(tx, tcfg);

  std::vector<std::byte> wire;
  std::array<std::byte, 64U> buf{};
  bool q0 = false;
  bool q1 = false;
  while (tx.phase != CsTxPhase::done) {
    if (tx.phase == CsTxPhase::data && !starcom::ccsds::csTxPltuInProgress(tx)) {
      if (!q0) {
        ASSERT_TRUE(starcom::ccsds::csTxQueuePltu(tx, p0).has_value());
        q0 = true;
      } else if (!q1) {
        ASSERT_TRUE(starcom::ccsds::csTxQueuePltu(tx, p1).has_value());
        q1 = true;
      } else {
        starcom::ccsds::csTxEndData(tx);
      }
    }
    const std::size_t n = starcom::ccsds::csTxPull(tx, buf);
    if (n == 0U) {
      break;
    }
    wire.insert(wire.end(), buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(n));
  }

  CsTxAsmMark m0{};
  CsTxAsmMark m1{};
  ASSERT_TRUE(starcom::ccsds::csTxPollAsmMark(tx, m0));
  ASSERT_TRUE(starcom::ccsds::csTxPollAsmMark(tx, m1));

  static CsRxSync rx{};
  CsRxConfig rcfg{};
  rcfg.coding = CsCoding::conv_k7_r12;
  starcom::ccsds::csRxInit(rx, rcfg);
  std::vector<std::uint64_t> rx_marks;
  const auto frames = drainRx(rx, wire, &rx_marks);
  ASSERT_EQ(frames.size(), 2U);
  ASSERT_EQ(rx_marks.size(), 2U);
  EXPECT_EQ(rx_marks[0], m0.channel_symbol_idx);
  EXPECT_EQ(rx_marks[1], m1.channel_symbol_idx);

  // §B1.2.6 rate codec parity & dynamic Maximum_Frame_Length check.
  EXPECT_EQ(starcom::ccsds::encodePhyDataRate(256000U, false), 0x06U);
  EXPECT_EQ(starcom::ccsds::decodePhyDataRateBps(0x02U, false), 32000U);
  EXPECT_EQ(starcom::ccsds::phyCodedSymbolRate(128000U, starcom::ccsds::kPhyEncodingConv),
            256000U);
  EXPECT_EQ(starcom::ccsds::phyDataRateFromCodedSymbolRate(
                256000U, starcom::ccsds::kPhyEncodingConv),
            128000U);

  static CoppEndpoint copp{};
  static MacSession mac{};
  CoppMib cmib{};
  cmib.maximum_frame_length = 248U;
  starcom::ccsds::coppInit(copp, cmib, Pcid{0U}, Scid{1U}, Scid{2U}, PortId{1U});
  MacMib mmib{};
  mmib.maximum_frame_length = 248U;
  starcom::ccsds::macInit(mac, mmib, MacDuplex::half, &copp);
  EXPECT_EQ(starcom::ccsds::macMaxFrameLength(mac), 248U);
  EXPECT_EQ(starcom::ccsds::coppMaxPacketSize(copp), 243U);
}

}  // namespace
