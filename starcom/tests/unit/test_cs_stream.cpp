// Host checks for continuous C&S bitstream engine (CsTxStream + CsRxSync),
// K=7 coded & uncoded phase/slip recovery, noise immunity, and Stage 0.5 replay.
// This file owns the check-fail count.
// Book: CCSDS 211.2-B-3 sections 3.3, 3.4, 3.5, and 3.6.

#include "heap_trap.h"
#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/v3.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <vector>

using starcom::ccsds::CsCoding;
using starcom::ccsds::CsRxConfig;
using starcom::ccsds::CsRxStepResult;
using starcom::ccsds::CsRxSync;
using starcom::ccsds::CsTxAsmMark;
using starcom::ccsds::CsTxConfig;
using starcom::ccsds::CsTxPhase;
using starcom::ccsds::CsTxStream;
using starcom::ccsds::Error;
using starcom::ccsds::Pcid;
using starcom::ccsds::PortId;
using starcom::ccsds::Scid;
using starcom::ccsds::V3Fields;
using starcom::ccsds::csRxInit;
using starcom::ccsds::csRxSetCarrierPresent;
using starcom::ccsds::csRxStep;
using starcom::ccsds::csRxStreamLocked;
using starcom::ccsds::csTxEndData;
using starcom::ccsds::csTxPltuInProgress;
using starcom::ccsds::csTxPollAsmMark;
using starcom::ccsds::csTxPull;
using starcom::ccsds::csTxQueuePltu;
using starcom::ccsds::csTxStart;
using starcom::ccsds::decodeV3;
using starcom::ccsds::encodePltu;
using starcom::ccsds::encodeV3;
using starcom::ccsds::kCsIdlePn;
using starcom::ccsds::kTransferFrameMax;

namespace
{

int g_fails = 0;

#define CHECK(cond)                                                            \
  do                                                                           \
  {                                                                            \
    if (!(cond))                                                               \
    {                                                                          \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      ++g_fails;                                                               \
    }                                                                          \
  }                                                                            \
  while (0)

std::vector<std::byte> buildSamplePltu(std::uint8_t fsn, std::size_t payload_len)
{
  std::vector<std::byte> payload(payload_len);
  for (std::size_t i = 0U; i < payload_len; ++i)
  {
    payload[i] = std::byte{static_cast<std::uint8_t>((fsn * 17U + i * 31U) & 0xFFU)};
  }
  V3Fields f{};
  f.qos_expedited = (fsn & 1U) != 0U;
  f.scid = Scid{0x123U};
  f.pcid = Pcid{1U};
  f.port_id = PortId{2U};
  f.destination = true;
  f.fsn = fsn;
  std::array<std::byte, kTransferFrameMax> v3{};
  const auto vn = encodeV3(v3, f, payload);
  std::vector<std::byte> pltu(*vn + 7U);
  const auto pn = encodePltu(pltu, std::span<const std::byte>(v3.data(), *vn));
  pltu.resize(*pn);
  return pltu;
}

std::vector<std::byte> shiftBitstreamRight(std::span<const std::byte> in,
                                           std::size_t lead_bits,
                                           std::uint8_t fill_bit = 0U)
{
  const std::size_t total_bits = lead_bits + (in.size() * 8U);
  const std::size_t out_bytes = (total_bits + 7U) / 8U;
  std::vector<std::byte> out(out_bytes, std::byte{0U});
  for (std::size_t i = 0U; i < lead_bits; ++i)
  {
    if (fill_bit != 0U)
    {
      out[i >> 3U] |= std::byte{static_cast<std::uint8_t>(1U << (7U - (i & 7U)))};
    }
  }
  for (std::size_t b = 0U; b < in.size() * 8U; ++b)
  {
    const std::uint8_t oct = std::to_integer<std::uint8_t>(in[b >> 3U]);
    const std::uint8_t bit = static_cast<std::uint8_t>((oct >> (7U - (b & 7U))) & 1U);
    if (bit != 0U)
    {
      const std::size_t pos = lead_bits + b;
      out[pos >> 3U] |= std::byte{static_cast<std::uint8_t>(1U << (7U - (pos & 7U)))};
    }
  }
  return out;
}

std::vector<std::byte> mutateStreamBit(std::span<const std::byte> in, std::size_t op_bit,
                                       int mode)  // 0=drop, 1=insert 0
{
  std::vector<std::uint8_t> bits;
  bits.reserve(in.size() * 8U + 2U);
  for (std::size_t b = 0U; b < in.size() * 8U; ++b)
  {
    if (b == op_bit && mode == 0)
    {
      continue;
    }
    if (b == op_bit && mode == 1)
    {
      bits.push_back(0U);
    }
    const std::uint8_t oct = std::to_integer<std::uint8_t>(in[b >> 3U]);
    bits.push_back(static_cast<std::uint8_t>((oct >> (7U - (b & 7U))) & 1U));
  }
  const std::size_t nbytes = (bits.size() + 7U) / 8U;
  std::vector<std::byte> out(nbytes, std::byte{0U});
  for (std::size_t i = 0U; i < bits.size(); ++i)
  {
    if (bits[i] != 0U)
    {
      out[i >> 3U] |= std::byte{static_cast<std::uint8_t>(1U << (7U - (i & 7U)))};
    }
  }
  return out;
}

void flipBit(std::span<std::byte> data, std::size_t bit_idx)
{
  data[bit_idx >> 3U] ^= std::byte{static_cast<std::uint8_t>(1U << (7U - (bit_idx & 7U)))};
}

std::vector<std::vector<std::byte>> runRxAll(CsRxSync& rx,
                                             std::span<const std::byte> stream,
                                             std::vector<std::uint64_t>* chan_marks = nullptr)
{
  std::vector<std::vector<std::byte>> frames;
  std::array<std::byte, kTransferFrameMax> out{};
  std::size_t pos = 0U;
  while (pos < stream.size())
  {
    const CsRxStepResult r = csRxStep(rx, stream.subspan(pos), out);
    pos += r.bytes_consumed;
    CHECK(!r.buffer_too_small);
    if (r.has_frame)
    {
      frames.emplace_back(r.frame.frame.begin(), r.frame.frame.end());
      if (chan_marks != nullptr)
      {
        chan_marks->push_back(r.frame.channel_asm_bit23_idx);
      }
      continue;
    }
    if (r.bytes_consumed == 0U)
    {
      break;
    }
  }
  for (;;)
  {
    const CsRxStepResult r = csRxStep(rx, {}, out);
    if (!r.has_frame)
    {
      break;
    }
    frames.emplace_back(r.frame.frame.begin(), r.frame.frame.end());
    if (chan_marks != nullptr)
    {
      chan_marks->push_back(r.frame.channel_asm_bit23_idx);
    }
  }
  return frames;
}

void test_tx_stream_phases_idle_and_marks()
{
  CsTxStream tx{};
  CsTxConfig cfg{};
  cfg.coding = CsCoding::uncoded;
  cfg.acq_bits = 64U;
  cfg.tail_bits = 64U;
  cfg.preamble_octets = 4U;
  csTxStart(tx, cfg);
  CHECK(tx.phase == CsTxPhase::preamble);

  std::array<std::byte, 4U> pre{};
  CHECK(csTxPull(tx, pre) == 4U);
  for (std::byte b : pre)
  {
    CHECK(b == std::byte{0x55U});
  }
  CHECK(tx.phase == CsTxPhase::acquisition);

  std::array<std::byte, 8U> acq{};
  CHECK(csTxPull(tx, acq) == 8U);
  CHECK(acq[0] == std::byte{0x35U});
  CHECK(acq[1] == std::byte{0x2EU});
  CHECK(acq[2] == std::byte{0xF8U});
  CHECK(acq[3] == std::byte{0x53U});
  CHECK(tx.phase == CsTxPhase::data);

  // Pull 4 idle bytes while no PLTU queued.
  std::array<std::byte, 4U> idle{};
  CHECK(csTxPull(tx, idle) == 4U);
  CHECK(idle[0] == std::byte{0x35U});

  const auto p1 = buildSamplePltu(11U, 32U);
  CHECK(csTxQueuePltu(tx, p1).has_value());
  CHECK(csTxPltuInProgress(tx));
  // Cannot stage second while p1 is still transmitting.
  CHECK(csTxQueuePltu(tx, p1).error() == Error::buffer_too_small);

  std::array<std::byte, 64U> pbuf{};
  std::size_t pulled = 0U;
  while (csTxPltuInProgress(tx))
  {
    pulled += csTxPull(tx, std::span<std::byte>(pbuf.data() + pulled, 1U));
  }
  CHECK(pulled == p1.size());
  CHECK(std::equal(p1.begin(), p1.end(), pbuf.begin()));

  CsTxAsmMark mark{};
  CHECK(csTxPollAsmMark(tx, mark));
  CHECK(mark.fsn == 11U);
  CHECK(mark.qos_expedited == true);
  // 4 B preamble (32 ch) + 64 b acq + 32 b idle + 23 ASM bit = info 119, ch 151
  CHECK(mark.info_bit_idx == 119ULL);
  CHECK(mark.channel_symbol_idx == 151ULL);
  CHECK(!csTxPollAsmMark(tx, mark));

  csTxEndData(tx);
  CHECK(tx.phase == CsTxPhase::tail);
  std::array<std::byte, 16U> tail{};
  CHECK(csTxPull(tx, tail) == 8U);
  CHECK(tx.phase == CsTxPhase::done);
  CHECK(csTxPull(tx, tail) == 0U);
}

void test_rx_all_bit_phases_uncoded_and_coded()
{
  const auto p0 = buildSamplePltu(1U, 24U);
  const auto p1 = buildSamplePltu(2U, 190U);

  for (CsCoding coding : {CsCoding::uncoded, CsCoding::conv_k7_r12})
  {
    CsTxStream tx{};
    CsTxConfig tcfg{};
    tcfg.coding = coding;
    tcfg.acq_bits = 128U;
    tcfg.tail_bits = 128U;
    tcfg.preamble_octets = 8U;
    csTxStart(tx, tcfg);

    std::vector<std::byte> wire;
    std::array<std::byte, 32U> chunk{};
    bool q0 = false;
    bool q1 = false;
    while (tx.phase != CsTxPhase::done)
    {
      if (tx.phase == CsTxPhase::data && !csTxPltuInProgress(tx))
      {
        if (!q0)
        {
          CHECK(csTxQueuePltu(tx, p0).has_value());
          q0 = true;
        }
        else if (!q1)
        {
          CHECK(csTxQueuePltu(tx, p1).has_value());
          q1 = true;
        }
        else
        {
          csTxEndData(tx);
        }
      }
      const std::size_t n = csTxPull(tx, chunk);
      if (n == 0U)
      {
        break;
      }
      wire.insert(wire.end(), chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(n));
    }

    CsTxAsmMark m0{};
    CsTxAsmMark m1{};
    CHECK(csTxPollAsmMark(tx, m0));
    CHECK(csTxPollAsmMark(tx, m1));

    const std::size_t max_shift = (coding == CsCoding::uncoded) ? 8U : 16U;
    for (std::size_t shift = 0U; shift < max_shift; ++shift)
    {
      const auto shifted = shiftBitstreamRight(wire, shift, 0U);
      static CsRxSync rx{};
      CsRxConfig rcfg{};
      rcfg.coding = coding;
      csRxInit(rx, rcfg);

      std::vector<std::uint64_t> rx_marks;
      const auto frames = runRxAll(rx, shifted, &rx_marks);
      CHECK(frames.size() == 2U);
      if (frames.size() == 2U)
      {
        const auto d0 = decodeV3(frames[0]);
        const auto d1 = decodeV3(frames[1]);
        CHECK(d0.has_value() && d0->fields.fsn == 1U);
        CHECK(d1.has_value() && d1->fields.fsn == 2U);
        CHECK(rx_marks[0] == m0.channel_symbol_idx + shift);
        CHECK(rx_marks[1] == m1.channel_symbol_idx + shift);
      }
    }
  }
}

void test_asm_tolerance_and_rewind_on_false_asm()
{
  // 1) Unlocked rejects 1-bit ASM error; locked (via 0x352EF853) accepts 1-bit ASM error.
  auto pltu = buildSamplePltu(7U, 20U);
  flipBit(pltu, 5U);  // 1-bit error in ASM

  {
    static CsRxSync rx{};
    CsRxConfig rcfg{};
    csRxInit(rx, rcfg);
    CHECK(runRxAll(rx, pltu).empty());
  }
  {
    std::vector<std::byte> with_pn{
        std::byte{0x35U}, std::byte{0x2EU}, std::byte{0xF8U}, std::byte{0x53U}};
    with_pn.insert(with_pn.end(), pltu.begin(), pltu.end());
    static CsRxSync rx{};
    CsRxConfig rcfg{};
    csRxInit(rx, rcfg);
    const auto frames = runRxAll(rx, with_pn);
    CHECK(frames.size() == 1U);
    CHECK(csRxStreamLocked(rx));
    csRxSetCarrierPresent(rx, false);
    CHECK(!csRxStreamLocked(rx));
    CHECK(runRxAll(rx, pltu).empty());
    csRxSetCarrierPresent(rx, true);
  }

  // 2) Rewind-to-ASM+1 immunity: false 0xFAF320 + V-3 header claiming 2048 B only 5 bytes
  // before a real PLTU MUST NOT blind the real PLTU.
  const auto real_pltu = buildSamplePltu(42U, 16U);
  std::vector<std::byte> stream{
      std::byte{0xFAU}, std::byte{0xF3U}, std::byte{0x20U},  // False ASM
      std::byte{0x80U}, std::byte{0x00U}, std::byte{0x07U}, std::byte{0xFFU},
      std::byte{0x00U},  // V-3 header len = 2048 B!
  };
  stream.insert(stream.end(), real_pltu.begin(), real_pltu.end());
  // Add trailing padding so the false 2048-B candidate finishes and CRC-fails if waited out.
  stream.resize(stream.size() + 2100U, std::byte{0xAAU});

  static CsRxSync rx{};
  CsRxConfig rcfg{};
  csRxInit(rx, rcfg);
  const auto frames = runRxAll(rx, stream);
  CHECK(frames.size() == 1U);
  CHECK(rx.stats.bad_crc_count >= 1U);
  if (frames.size() == 1U)
  {
    const auto d = decodeV3(frames[0]);
    CHECK(d.has_value() && d->fields.fsn == 42U);
  }
}

void test_bit_slip_and_noise_immunity()
{
  const auto p1 = buildSamplePltu(10U, 30U);
  const auto p2 = buildSamplePltu(20U, 40U);

  for (CsCoding coding : {CsCoding::uncoded, CsCoding::conv_k7_r12})
  {
    CsTxStream tx{};
    CsTxConfig tcfg{};
    tcfg.coding = coding;
    tcfg.acq_bits = 128U;
    tcfg.tail_bits = 160U;
    csTxStart(tx, tcfg);

    std::vector<std::byte> wire;
    std::array<std::byte, 8U> chunk{};
    bool q1 = false;
    bool q2 = false;
    std::size_t gap_pulls = 0U;
    std::size_t slip_bit_pos = 0U;
    while (tx.phase != CsTxPhase::done)
    {
      if (tx.phase == CsTxPhase::data && !csTxPltuInProgress(tx))
      {
        if (!q1)
        {
          CHECK(csTxQueuePltu(tx, p1).has_value());
          q1 = true;
        }
        else if (gap_pulls < 8U)
        {
          if (slip_bit_pos == 0U)
          {
            slip_bit_pos = wire.size() * 8U + 16U;
          }
          ++gap_pulls;
        }
        else if (!q2)
        {
          CHECK(csTxQueuePltu(tx, p2).has_value());
          q2 = true;
        }
        else
        {
          csTxEndData(tx);
        }
      }
      const std::size_t n = csTxPull(tx, chunk);
      if (n == 0U)
      {
        break;
      }
      wire.insert(wire.end(), chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(n));
    }

    for (int mode : {0, 1})  // 0 = 1-bit deletion, 1 = 1-bit insertion
    {
      const auto slipped = mutateStreamBit(wire, slip_bit_pos, mode);
      static CsRxSync rx{};
      CsRxConfig rcfg{};
      rcfg.coding = coding;
      csRxInit(rx, rcfg);
      const auto frames = runRxAll(rx, slipped);
      CHECK(frames.size() == 2U);
      if (frames.size() == 2U)
      {
        CHECK(decodeV3(frames[1]).value().fields.fsn == 20U);
      }
    }
  }

  // Inter-frame random noise + false ASMs immunity.
  std::vector<std::byte> noisy(16384U);
  std::uint32_t rng = 0x12345678U;
  for (std::byte& b : noisy)
  {
    rng = rng * 1664525U + 1013904223U;
    b = std::byte{static_cast<std::uint8_t>(rng >> 24U)};
  }
  // Inject false ASM patterns and copy real PLTUs at offsets 500 and 9000.
  noisy[200] = std::byte{0xFAU};
  noisy[201] = std::byte{0xF3U};
  noisy[202] = std::byte{0x20U};
  std::copy(p1.begin(), p1.end(), noisy.begin() + 500);
  std::copy(p2.begin(), p2.end(), noisy.begin() + 9000);

  static CsRxSync rx{};
  CsRxConfig rcfg{};
  csRxInit(rx, rcfg);
  const auto frames = runRxAll(rx, noisy);
  CHECK(frames.size() == 2U);
}

void test_stage05_capture_replay_and_heap()
{
  const std::string base = STARCOM_ROOT;
  const std::string path_32k = base + "/../test/data/fsk_stage05_32k_prbs.bin";
  const std::string path_256k = base + "/../test/data/fsk_stage05_256k_nav.bin";

  std::FILE* fp32 = std::fopen(path_32k.c_str(), "rb");
  CHECK(fp32 != nullptr);
  std::vector<std::byte> cap32;
  if (fp32 != nullptr)
  {
    std::array<std::byte, 512U> tmp{};
    std::size_t n = 0U;
    while ((n = std::fread(tmp.data(), 1U, tmp.size(), fp32)) > 0U)
    {
      cap32.insert(cap32.end(), tmp.begin(), tmp.begin() + static_cast<std::ptrdiff_t>(n));
    }
    std::fclose(fp32);
  }

  static CsRxSync rx{};
  CsRxConfig rcfg{};
  csRxInit(rx, rcfg);
  const auto raw_frames = runRxAll(rx, cap32);
  CHECK(raw_frames.empty());
  CHECK(rx.stats.idle_pn_hits == 18U);
  CHECK(rx.stats.asm_hits >= 10U);
  CHECK(rx.stats.bad_tfvn_count >= 10U);
  CHECK(csRxStreamLocked(rx));

  // Replay 256k nav capture (contains real SX1276 +2-bit slips across non-zero phases).
  std::FILE* fp256 = std::fopen(path_256k.c_str(), "rb");
  CHECK(fp256 != nullptr);
  std::vector<std::byte> cap256;
  if (fp256 != nullptr)
  {
    std::array<std::byte, 512U> tmp{};
    std::size_t n = 0U;
    while ((n = std::fread(tmp.data(), 1U, tmp.size(), fp256)) > 0U)
    {
      cap256.insert(cap256.end(), tmp.begin(), tmp.begin() + static_cast<std::ptrdiff_t>(n));
    }
    std::fclose(fp256);
  }
  csRxInit(rx, rcfg);
  CHECK(runRxAll(rx, cap256).empty());
  CHECK(rx.stats.idle_pn_hits >= 48U);
  CHECK(rx.stats.asm_hits >= 40U);

  // Splice real V-3 PLTUs into the captured hardware 0x55+0x352EF853 preamble and post-turn noise.
  if (cap32.size() > 800U)
  {
    std::vector<std::byte> env(cap32.begin(), cap32.begin() + 21);  // hardware preamble + PN
    const auto real_p = buildSamplePltu(99U, 50U);
    env.insert(env.end(), real_p.begin(), real_p.end());
    env.insert(env.end(), cap32.end() - 200, cap32.end());  // real SX1276 post-turn noise
    csRxInit(rx, rcfg);
    const auto spliced = runRxAll(rx, env);
    CHECK(spliced.size() == 1U);
    if (spliced.size() == 1U)
    {
      CHECK(decodeV3(spliced[0]).value().fields.fsn == 99U);
    }
  }

  // Zero-heap verification across TX + RX (uncoded & coded).
  std::array<std::byte, 128U> tx_buf{};
  std::array<std::byte, kTransferFrameMax> rx_out{};
  CsTxStream tx{};
  const auto p_heap = buildSamplePltu(5U, 16U);

  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();
  csTxStart(tx, CsTxConfig{CsCoding::conv_k7_r12, 64U, 128U, 4U});
  (void)csTxQueuePltu(tx, p_heap);
  const std::size_t n_tx = csTxPull(tx, tx_buf);
  CsRxConfig hcfg{};
  hcfg.coding = CsCoding::conv_k7_r12;
  csRxInit(rx, hcfg);
  (void)csRxStep(rx, std::span<const std::byte>(tx_buf.data(), n_tx), rx_out);
  starcom::test::heapTrapDisarm();
  CHECK(starcom::test::heapTrapCount() == 0);
}

}  // namespace

int run_cs_stream_tests()
{
  test_tx_stream_phases_idle_and_marks();
  test_rx_all_bit_phases_uncoded_and_coded();
  test_asm_tolerance_and_rewind_on_false_asm();
  test_bit_slip_and_noise_immunity();
  test_stage05_capture_replay_and_heap();
  return g_fails;
}
