// Encodes and Viterbi-decodes the rate 1/2, constraint-length 7 convolutional code.
// No library global state.
// The caller owns ConvEnc and ConvDec.
// Book: CCSDS 131.0-B-6 section 4.3. CCSDS 211.2-B-3 sections 3.4.3 and 3.6.2.

#include "starcom/ccsds/conv.h"

#include "starcom/ccsds/types.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstring>

#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
#define STARCOM_TIME_CRITICAL __attribute__((section(".time_critical.starcom_conv")))
#define STARCOM_DATA_SRAM __attribute__((section(".time_critical.starcom_conv_lut")))
#else
#define STARCOM_TIME_CRITICAL
#define STARCOM_DATA_SRAM
#endif

namespace starcom::ccsds
{
namespace
{

// 131.0-B-6 §4.3.1: G1 = 171 octal = 0b1111001, G2 = 133 octal = 0b1011011.
constexpr std::uint32_t kG1 = 0b1111001U;
constexpr std::uint32_t kG2 = 0b1011011U;
constexpr std::uint32_t kConvRegMask = 0x3FU;
constexpr std::size_t kConvBranchTableSize = 128U;
constexpr std::uint8_t kConvPairMask = 0x03U;
constexpr std::uint8_t kConvRenormThresh = 128U;
constexpr std::size_t kConvHalfStates = kConvStates / 2U;
constexpr std::size_t kConvTbMask = kConvTbRing - 1U;
constexpr std::size_t kConvStateMask = kConvStates - 1U;

consteval std::array<std::uint8_t, kConvBranchTableSize> makeBranchTable() noexcept
{
  std::array<std::uint8_t, kConvBranchTableSize> table{};
  for (std::size_t v = 0U; v < kConvBranchTableSize; ++v)
  {
    const std::uint32_t reg = static_cast<std::uint32_t>(v);
    const std::uint32_t c1 = static_cast<std::uint32_t>(std::popcount(reg & kG1)) & 1U;
    const std::uint32_t c2 = (static_cast<std::uint32_t>(std::popcount(reg & kG2)) & 1U) ^ 1U;
    table[v] = static_cast<std::uint8_t>((c1 << 1U) | c2);
  }
  return table;
}

constexpr std::array<std::uint8_t, kConvBranchTableSize> kBranchOut = makeBranchTable();

consteval bool verifyButterflyTable() noexcept
{
  for (std::size_t s = 0U; s < kConvHalfStates; ++s)
  {
    const std::uint8_t b = kBranchOut[s << 1U];
    if (kBranchOut[(s << 1U) | 1U] != static_cast<std::uint8_t>(b ^ 3U))
    {
      return false;
    }
    if (kBranchOut[(s + kConvHalfStates) << 1U] != static_cast<std::uint8_t>(b ^ 3U))
    {
      return false;
    }
    if (kBranchOut[((s + kConvHalfStates) << 1U) | 1U] != b)
    {
      return false;
    }
  }
  return true;
}

static_assert(verifyButterflyTable(), "K=7 G1/G2 butterfly symmetry invariant broken");

// 131.0-B-6 §4.3.1: 2-bit hard-decision Hamming distance.
constexpr std::uint8_t kHamming2[4U][4U] = {
    {0U, 1U, 1U, 2U},
    {1U, 0U, 2U, 1U},
    {1U, 2U, 0U, 1U},
    {2U, 1U, 1U, 0U},
};

consteval std::array<std::array<std::uint8_t, kConvHalfStates>, 4U> makeDistTable() noexcept
{
  std::array<std::array<std::uint8_t, kConvHalfStates>, 4U> tbl{};
  for (std::size_t sym = 0U; sym < 4U; ++sym)
  {
    for (std::size_t s = 0U; s < kConvHalfStates; ++s)
    {
      tbl[sym][s] = kHamming2[sym][kBranchOut[s << 1U]];
    }
  }
  return tbl;
}

constexpr std::array<std::array<std::uint8_t, kConvHalfStates>, 4U> kDistTable =
    makeDistTable();

#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
constexpr std::size_t kConvGroups = kConvHalfStates / 4U;

consteval std::array<std::array<std::uint32_t, kConvGroups>, 4U> makeDistPacked0() noexcept
{
  std::array<std::array<std::uint32_t, kConvGroups>, 4U> tbl{};
  for (std::size_t sym = 0U; sym < 4U; ++sym)
  {
    for (std::size_t g = 0U; g < kConvGroups; ++g)
    {
      std::uint32_t w = 0U;
      for (std::size_t lane = 0U; lane < 4U; ++lane)
      {
        const std::uint32_t d0 = kDistTable[sym][(g * 4U) + lane];
        w |= (d0 << (lane * 8U));
      }
      tbl[sym][g] = w;
    }
  }
  return tbl;
}

consteval std::array<std::array<std::uint32_t, kConvGroups>, 4U> makeDistPacked1(
    std::array<std::array<std::uint32_t, kConvGroups>, 4U> const& p0) noexcept
{
  std::array<std::array<std::uint32_t, kConvGroups>, 4U> tbl{};
  for (std::size_t sym = 0U; sym < 4U; ++sym)
  {
    for (std::size_t g = 0U; g < kConvGroups; ++g)
    {
      tbl[sym][g] = 0x02020202U - p0[sym][g];
    }
  }
  return tbl;
}

constexpr std::array<std::array<std::uint32_t, kConvGroups>, 4U> kDistPacked0Init =
    makeDistPacked0();
alignas(4) STARCOM_DATA_SRAM std::array<std::array<std::uint32_t, kConvGroups>, 4U>
    kDistPacked0 = kDistPacked0Init;
alignas(4) STARCOM_DATA_SRAM std::array<std::array<std::uint32_t, kConvGroups>, 4U>
    kDistPacked1 = makeDistPacked1(kDistPacked0Init);
#endif

void resetDecoderTrellis(ConvDec& dec) noexcept
{
  dec.metric.fill(0U);
  dec.next_metric.fill(0U);
  dec.tb_lo.fill(0U);
  dec.tb_hi.fill(0U);
  dec.err_ring.fill(0U);
  dec.pairs_fed = 0U;
  dec.err_sum = 0U;
  dec.prev_min_m = 0U;
  dec.err_pos = 0U;
  dec.err_fill = 0U;
  dec.tb_pos = 0U;
  dec.buf_idx = 0U;
}

STARCOM_TIME_CRITICAL
void renormalizeMetrics(std::array<std::uint8_t, kConvStates>& m, std::uint8_t min_m) noexcept
{
  for (std::size_t s = 0U; s < kConvStates; ++s)
  {
    m[s] = static_cast<std::uint8_t>(m[s] - min_m);
  }
}

#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
STARCOM_TIME_CRITICAL
std::uint32_t simdMinU8(std::uint32_t acc, std::uint32_t v) noexcept
{
  std::uint32_t diff = 0U;
  std::uint32_t out = 0U;
  asm(
      "usub8 %[diff], %[acc], %[v]\n\t"
      "sel %[out], %[v], %[acc]"
      : [diff] "=&r"(diff), [out] "=r"(out)
      : [acc] "r"(acc), [v] "r"(v)
      : "cc");
  return out;
}

STARCOM_TIME_CRITICAL
void stepButterflies(std::uint8_t sym,
                     std::array<std::uint8_t, kConvStates> const& cur_m,
                     std::array<std::uint8_t, kConvStates>& nxt_m,
                     std::uint32_t& dec_lo_out,
                     std::uint32_t& dec_hi_out) noexcept
{
  std::uint32_t dec_lo = 0U;
  std::uint32_t dec_hi = 0U;
  for (std::size_t g = 0U; g < kConvGroups; ++g)
  {
    std::uint32_t w0 = 0U;
    std::uint32_t w1 = 0U;
    std::memcpy(&w0, &cur_m[g * 8U], 4U);
    std::memcpy(&w1, &cur_m[(g * 8U) + 4U], 4U);
    const std::uint32_t p0_4 = (w0 & 0x000000FFU) | ((w0 >> 8U) & 0x0000FF00U) |
                               ((w1 & 0x000000FFU) << 16U) | ((w1 & 0x00FF0000U) << 8U);
    const std::uint32_t p1_4 = ((w0 >> 8U) & 0x000000FFU) | ((w0 >> 16U) & 0x0000FF00U) |
                               ((w1 << 8U) & 0x00FF0000U) | (w1 & 0xFF000000U);
    const std::uint32_t d0_4 = kDistPacked0[sym][g];
    const std::uint32_t d1_4 = kDistPacked1[sym][g];

    std::uint32_t a0 = 0U;
    std::uint32_t a1 = 0U;
    std::uint32_t diff_lo = 0U;
    std::uint32_t min_lo4 = 0U;
    std::uint32_t apsr_lo = 0U;
    asm(
        "uadd8 %[a0], %[p0], %[d0]\n\t"
        "uadd8 %[a1], %[p1], %[d1]\n\t"
        "usub8 %[diff], %[a1], %[a0]\n\t"
        "sel %[min4], %[a0], %[a1]\n\t"
        "mrs %[apsr], apsr"
        : [a0] "=&r"(a0), [a1] "=&r"(a1), [diff] "=&r"(diff_lo),
          [min4] "=&r"(min_lo4), [apsr] "=r"(apsr_lo)
        : [p0] "r"(p0_4), [p1] "r"(p1_4), [d0] "r"(d0_4), [d1] "r"(d1_4)
        : "cc");

    std::uint32_t b0 = 0U;
    std::uint32_t b1 = 0U;
    std::uint32_t diff_hi = 0U;
    std::uint32_t min_hi4 = 0U;
    std::uint32_t apsr_hi = 0U;
    asm(
        "uadd8 %[b0], %[p0], %[d1]\n\t"
        "uadd8 %[b1], %[p1], %[d0]\n\t"
        "usub8 %[diff], %[b1], %[b0]\n\t"
        "sel %[min4], %[b0], %[b1]\n\t"
        "mrs %[apsr], apsr"
        : [b0] "=&r"(b0), [b1] "=&r"(b1), [diff] "=&r"(diff_hi),
          [min4] "=&r"(min_hi4), [apsr] "=r"(apsr_hi)
        : [p0] "r"(p0_4), [p1] "r"(p1_4), [d0] "r"(d0_4), [d1] "r"(d1_4)
        : "cc");

    std::memcpy(&nxt_m[g * 4U], &min_lo4, 4U);
    std::memcpy(&nxt_m[kConvHalfStates + (g * 4U)], &min_hi4, 4U);
    dec_lo |= (((apsr_lo >> 16U) & 0xFU) ^ 0xFU) << (g * 4U);
    dec_hi |= (((apsr_hi >> 16U) & 0xFU) ^ 0xFU) << (g * 4U);
  }
  dec_lo_out = dec_lo;
  dec_hi_out = dec_hi;
}

STARCOM_TIME_CRITICAL
std::size_t findMinState(std::array<std::uint8_t, kConvStates> const& m,
                         std::uint8_t& min_m_out) noexcept
{
  std::uint32_t acc = 0U;
  std::memcpy(&acc, m.data(), 4U);
  for (std::size_t i = 1U; i < 16U; ++i)
  {
    std::uint32_t w = 0U;
    std::memcpy(&w, &m[i * 4U], 4U);
    acc = simdMinU8(acc, w);
  }
  acc = simdMinU8(acc, (acc >> 16U) | (acc << 16U));
  acc = simdMinU8(acc, acc >> 8U);
  const std::uint8_t min_val = static_cast<std::uint8_t>(acc & 0xFFU);
  min_m_out = min_val;

  const std::uint32_t min4 = static_cast<std::uint32_t>(min_val) * 0x01010101U;
  for (std::size_t i = 0U; i < 16U; ++i)
  {
    std::uint32_t w = 0U;
    std::memcpy(&w, &m[i * 4U], 4U);
    const std::uint32_t x = w ^ min4;
    const std::uint32_t z = (x - 0x01010101U) & (~x) & 0x80808080U;
    if (z != 0U)
    {
      return (i * 4U) + static_cast<std::size_t>(std::countr_zero(z) >> 3U);
    }
  }
  return 0U;
}
#else
STARCOM_TIME_CRITICAL
void stepButterflies(std::uint8_t sym,
                     std::array<std::uint8_t, kConvStates> const& cur_m,
                     std::array<std::uint8_t, kConvStates>& nxt_m,
                     std::uint32_t& dec_lo_out,
                     std::uint32_t& dec_hi_out) noexcept
{
  std::uint32_t dec_lo = 0U;
  std::uint32_t dec_hi = 0U;
  for (std::size_t s = 0U; s < kConvHalfStates; ++s)
  {
    const std::size_t p0 = s << 1U;
    const std::size_t p1 = p0 | 1U;
    const std::uint8_t d0 = kDistTable[sym][s];
    const std::uint8_t d1 = static_cast<std::uint8_t>(2U - d0);

    const std::uint8_t a0 = static_cast<std::uint8_t>(cur_m[p0] + d0);
    const std::uint8_t a1 = static_cast<std::uint8_t>(cur_m[p1] + d1);
    const bool lo_p1 = (a1 < a0);
    nxt_m[s] = lo_p1 ? a1 : a0;
    if (lo_p1)
    {
      dec_lo |= (1U << s);
    }

    const std::uint8_t b0 = static_cast<std::uint8_t>(cur_m[p0] + d1);
    const std::uint8_t b1 = static_cast<std::uint8_t>(cur_m[p1] + d0);
    const bool hi_p1 = (b1 < b0);
    nxt_m[s + kConvHalfStates] = hi_p1 ? b1 : b0;
    if (hi_p1)
    {
      dec_hi |= (1U << s);
    }
  }
  dec_lo_out = dec_lo;
  dec_hi_out = dec_hi;
}

STARCOM_TIME_CRITICAL
std::size_t findMinState(std::array<std::uint8_t, kConvStates> const& m,
                         std::uint8_t& min_m_out) noexcept
{
  std::uint8_t min_m = 0xFFU;
  std::size_t best_state = 0U;
  for (std::size_t s = 0U; s < kConvStates; ++s)
  {
    if (m[s] < min_m)
    {
      min_m = m[s];
      best_state = s;
    }
  }
  min_m_out = min_m;
  return best_state;
}
#endif

STARCOM_TIME_CRITICAL
std::uint8_t tracebackBit(std::array<std::uint32_t, kConvTbRing> const& tb_lo,
                          std::array<std::uint32_t, kConvTbRing> const& tb_hi,
                          std::size_t start_pos,
                          std::size_t state) noexcept
{
  std::size_t idx = start_pos;
  for (std::size_t k = 0U; k < kConvTraceback; ++k)
  {
    const std::uint32_t word = (state < kConvHalfStates) ? tb_lo[idx] : tb_hi[idx];
    const std::size_t dec_bit = (word >> (state & 31U)) & 1U;
    state = ((state << 1U) & 0x3EU) | dec_bit;
    idx = (idx - 1U) & kConvTbMask;
  }
  return static_cast<std::uint8_t>((state >> 5U) & 1U);
}

STARCOM_TIME_CRITICAL
std::uint16_t tracebackBatch(std::array<std::uint32_t, kConvTbRing> const& tb_lo,
                             std::array<std::uint32_t, kConvTbRing> const& tb_hi,
                             std::size_t start_pos,
                             std::size_t state,
                             std::uint8_t count) noexcept
{
  std::size_t idx = start_pos;
  for (std::size_t k = 0U; k < kConvTraceback; ++k)
  {
    const std::uint32_t word = (state < kConvHalfStates) ? tb_lo[idx] : tb_hi[idx];
    const std::size_t dec_bit = (word >> (state & 31U)) & 1U;
    state = ((state << 1U) & 0x3EU) | dec_bit;
    idx = (idx - 1U) & kConvTbMask;
  }
  std::uint16_t out = 0U;
  for (std::uint8_t b = 0U; b < count; ++b)
  {
    const std::uint16_t bit = static_cast<std::uint16_t>((state >> 5U) & 1U);
    out = static_cast<std::uint16_t>(out | (bit << b));
    if ((b + 1U) < count)
    {
      const std::uint32_t word = (state < kConvHalfStates) ? tb_lo[idx] : tb_hi[idx];
      const std::size_t dec_bit = (word >> (state & 31U)) & 1U;
      state = ((state << 1U) & 0x3EU) | dec_bit;
      idx = (idx - 1U) & kConvTbMask;
    }
  }
  return out;
}

void recordNodeSyncError(ConvDec& dec, std::uint16_t min_metric) noexcept
{
  if (dec.err_fill < kConvNodeWindow)
  {
    ++dec.err_fill;
  }
  else
  {
    dec.err_sum = static_cast<std::uint16_t>(dec.err_sum - dec.err_ring[dec.err_pos]);
  }
  const std::uint8_t sample = static_cast<std::uint8_t>(min_metric & 0xFFU);
  dec.err_ring[dec.err_pos] = sample;
  dec.err_sum = static_cast<std::uint16_t>(dec.err_sum + sample);
  dec.err_pos = static_cast<std::uint8_t>((dec.err_pos + 1U) % kConvNodeWindow);
}

STARCOM_TIME_CRITICAL
std::size_t runQuadPairSteps(ConvDec& dec, std::uint32_t chan_word_be) noexcept
{
  std::uint32_t w = dec.has_pending_sym
      ? ((static_cast<std::uint32_t>(dec.pending_sym) << 31U) | (chan_word_be >> 1U))
      : chan_word_be;
  if (dec.has_pending_sym)
  {
    dec.pending_sym = static_cast<std::uint8_t>(chan_word_be & 1U);
  }
  std::size_t last_write_pos = 0U;
  for (std::size_t i = 0U; i < 16U; ++i)
  {
    const std::uint8_t sym = static_cast<std::uint8_t>(w >> 30U);
    w <<= 2U;
    const bool flip = ((dec.buf_idx & 1U) != 0U);
    auto& cur_m = flip ? dec.next_metric : dec.metric;
    auto& nxt_m = flip ? dec.metric : dec.next_metric;
    std::uint32_t dec_lo = 0U;
    std::uint32_t dec_hi = 0U;
    stepButterflies(sym, cur_m, nxt_m, dec_lo, dec_hi);
    last_write_pos = static_cast<std::size_t>(dec.tb_pos) & kConvTbMask;
    dec.tb_lo[last_write_pos] = dec_lo;
    dec.tb_hi[last_write_pos] = dec_hi;
    dec.tb_pos = static_cast<std::uint8_t>((last_write_pos + 1U) & kConvTbMask);
    dec.buf_idx = static_cast<std::uint8_t>(dec.buf_idx ^ 1U);
  }
  return last_write_pos;
}

STARCOM_TIME_CRITICAL
bool finishQuadNodeSync(ConvDec& dec, std::uint32_t chan_word_be,
                        std::uint8_t batch_err) noexcept
{
  for (std::size_t k = 0U; k < 16U; ++k)
  {
    const std::uint16_t val = (k == 0U) ? static_cast<std::uint16_t>(batch_err) : 0U;
    recordNodeSyncError(dec, val);
  }
  if (dec.auto_node_sync && (dec.err_fill >= kConvNodeWindow) &&
      (dec.err_sum >= kConvPhaseFlipThresh))
  {
    if (dec.has_pending_sym)
    {
      dec.has_pending_sym = false;
    }
    else
    {
      dec.pending_sym = static_cast<std::uint8_t>(chan_word_be & 1U);
      dec.has_pending_sym = true;
    }
    dec.symbol_phase = static_cast<std::uint8_t>(dec.symbol_phase ^ 1U);
    ++dec.phase_flips;
    resetDecoderTrellis(dec);
    return true;
  }
  return false;
}

}  // namespace

// CCSDS 211.2-B-3 §3.4.3 / CCSDS 131.0-B-6 §4.3.1: encode 1 info bit with G2 inverted.
std::uint8_t convEncodeBit(ConvEnc& enc, std::uint8_t in_bit) noexcept
{
  const std::uint32_t v =
      ((static_cast<std::uint32_t>(in_bit) & 1U) << 6U) | (enc.mem & kConvRegMask);
  enc.mem = static_cast<std::uint8_t>(v >> 1U);
  return kBranchOut[v];
}

// CCSDS 211.2-B-3 §3.4.3 / CCSDS 131.0-B-6 §4.3: continuous rate 1/2 K=7 stream encode.
[[nodiscard]] Result<std::size_t> convEncode(std::span<std::byte> out,
                                std::span<const std::byte> in,
                                ConvEnc& enc) noexcept
{
  const std::size_t need = in.size() * 2U;
  if (out.size() < need)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  std::size_t o = 0U;
  for (const std::byte octet : in)
  {
    std::uint32_t acc = 0U;
    std::uint32_t nbits = 0U;
    const std::uint32_t value = std::to_integer<std::uint32_t>(octet);
    for (std::int32_t i = static_cast<std::int32_t>(kOctetMsb); i >= 0; --i)
    {
      const std::uint8_t in_bit =
          static_cast<std::uint8_t>((value >> static_cast<std::uint32_t>(i)) & 1U);
      const std::uint32_t pair = convEncodeBit(enc, in_bit);
      acc = (acc << 2U) | pair;
      nbits += 2U;
      if (nbits == 8U)
      {
        out[o++] = std::byte{static_cast<std::uint8_t>(acc)};
        acc = 0U;
        nbits = 0U;
      }
    }
  }
  return need;
}

// CCSDS 131.0-B-6 §4.3: one-shot convolutional encode from zero state.
[[nodiscard]] Result<std::size_t> convEncode(std::span<std::byte> out,
                                std::span<const std::byte> in) noexcept
{
  ConvEnc enc{};
  return convEncode(out, in, enc);
}

// CCSDS 131.0-B-6 §4.3: single-octet stateful convolutional encode step.
[[nodiscard]] Result<std::size_t> convEncodeStep(std::span<std::byte> out, std::byte in,
                                     ConvEnc& enc) noexcept
{
  const std::array<std::byte, 1U> one{in};
  return convEncode(out, one, enc);
}

// CCSDS 211.2-B-3 §3.6.2 / §3.4.3: initialize hard-decision K=7 Viterbi decoder in place.
void convDecodeInit(ConvDec& dec, bool auto_node_sync) noexcept
{
  std::memset(static_cast<void*>(&dec), 0, sizeof(dec));
  dec.auto_node_sync = auto_node_sync;
}

// CCSDS 211.2-B-3 §3.6.2 / §3.4.3: 64-state SIMD survivor-bit Viterbi step on one symbol pair.
STARCOM_TIME_CRITICAL
bool convDecodePair(ConvDec& dec, std::uint8_t rx_pair, std::uint8_t& bit_out) noexcept
{
  const std::uint8_t sym = static_cast<std::uint8_t>(rx_pair & kConvPairMask);
  const bool flip = ((dec.buf_idx & 1U) != 0U);
  auto& cur_m = flip ? dec.next_metric : dec.metric;
  auto& nxt_m = flip ? dec.metric : dec.next_metric;

  std::uint32_t dec_lo = 0U;
  std::uint32_t dec_hi = 0U;
  stepButterflies(sym, cur_m, nxt_m, dec_lo, dec_hi);

  const std::size_t write_pos = static_cast<std::size_t>(dec.tb_pos) & kConvTbMask;
  dec.tb_lo[write_pos] = dec_lo;
  dec.tb_hi[write_pos] = dec_hi;
  dec.tb_pos = static_cast<std::uint8_t>((write_pos + 1U) & kConvTbMask);

  std::uint8_t min_m = 0U;
  const std::size_t best_state = findMinState(nxt_m, min_m);
  const std::uint16_t step_err =
      static_cast<std::uint16_t>(static_cast<std::uint8_t>(min_m - dec.prev_min_m));
  if (min_m >= kConvRenormThresh)
  {
    renormalizeMetrics(nxt_m, min_m);
    dec.prev_min_m = 0U;
  }
  else
  {
    dec.prev_min_m = min_m;
  }
  dec.buf_idx = static_cast<std::uint8_t>(dec.buf_idx ^ 1U);

  recordNodeSyncError(dec, step_err);
  ++dec.pairs_fed;
  if (dec.pairs_fed <= kConvTraceback)
  {
    return false;
  }
  bit_out = tracebackBit(dec.tb_lo, dec.tb_hi, write_pos, best_state & kConvStateMask);
  return true;
}

// CCSDS 211.2-B-3 §3.6.2 / §3.3.3.1: pair channel symbols and auto-track node sync phase.
STARCOM_TIME_CRITICAL
bool convDecodeSymbol(ConvDec& dec, std::uint8_t sym_bit, std::uint8_t& bit_out) noexcept
{
  const std::uint8_t sbit = static_cast<std::uint8_t>(sym_bit & 1U);
  if (!dec.has_pending_sym)
  {
    dec.pending_sym = sbit;
    dec.has_pending_sym = true;
    return false;
  }
  const std::uint8_t pair = static_cast<std::uint8_t>(
      (static_cast<std::uint32_t>(dec.pending_sym) << 1U) | static_cast<std::uint32_t>(sbit));
  dec.has_pending_sym = false;

  const bool valid = convDecodePair(dec, pair, bit_out);
  if (dec.auto_node_sync && dec.err_fill >= kConvNodeWindow &&
      dec.err_sum >= kConvPhaseFlipThresh)
  {
    // Slip pair boundary by 1 symbol: re-pair sbit as C1 of next pair.
    dec.pending_sym = sbit;
    dec.has_pending_sym = true;
    dec.symbol_phase = static_cast<std::uint8_t>(dec.symbol_phase ^ 1U);
    ++dec.phase_flips;
    resetDecoderTrellis(dec);
    return false;
  }
  return valid;
}

// Batch-decode 4 MSB-first channel octets (32 symbols = 16 pairs) in either symbol phase.
STARCOM_TIME_CRITICAL
std::uint8_t convDecodeQuadOctet(ConvDec& dec, std::uint32_t chan_word_be,
                                 std::uint16_t& bits_out) noexcept
{
  const std::size_t last_write_pos = runQuadPairSteps(dec, chan_word_be);
  auto& final_m = ((dec.buf_idx & 1U) != 0U) ? dec.next_metric : dec.metric;
  std::uint8_t min_m = 0U;
  const std::size_t best_state = findMinState(final_m, min_m);
  const std::uint8_t batch_err = static_cast<std::uint8_t>(min_m - dec.prev_min_m);
  if (min_m >= kConvRenormThresh)
  {
    renormalizeMetrics(final_m, min_m);
    dec.prev_min_m = 0U;
  }
  else
  {
    dec.prev_min_m = min_m;
  }
  if (finishQuadNodeSync(dec, chan_word_be, batch_err))
  {
    return 0U;
  }
  dec.pairs_fed += 16U;
  if (dec.pairs_fed <= kConvTraceback)
  {
    return 0U;
  }
  const std::uint8_t count =
      static_cast<std::uint8_t>(std::min<std::uint32_t>(16U, dec.pairs_fed - kConvTraceback));
  bits_out = tracebackBatch(dec.tb_lo, dec.tb_hi, last_write_pos,
                            best_state & kConvStateMask, count);
  return count;
}

// CCSDS 211.2-B-3 §3.6.2: octet-oriented streaming Viterbi decode helper.
Result<std::size_t> convDecode(std::span<std::byte> out, std::span<const std::byte> in,
                               ConvDec& dec) noexcept
{
  if (in.size() < 2U)
  {
    return tl::unexpected(Error::truncated);
  }
  std::size_t out_octets = 0U;
  std::uint8_t cur_byte = 0U;
  std::uint8_t cur_bits = 0U;
  for (const std::byte octet : in)
  {
    const std::uint32_t value = std::to_integer<std::uint32_t>(octet);
    for (std::int32_t b = static_cast<std::int32_t>(kOctetMsb); b >= 0; --b)
    {
      std::uint8_t decoded_bit = 0U;
      const std::uint8_t sbit =
          static_cast<std::uint8_t>((value >> static_cast<std::uint32_t>(b)) & 1U);
      if (!convDecodeSymbol(dec, sbit, decoded_bit))
      {
        continue;
      }
      cur_byte = static_cast<std::uint8_t>(
          (static_cast<std::uint32_t>(cur_byte) << 1U) |
          (static_cast<std::uint32_t>(decoded_bit) & 1U));
      ++cur_bits;
      if (cur_bits == 8U)
      {
        if (out_octets >= out.size())
        {
          return tl::unexpected(Error::buffer_too_small);
        }
        out[out_octets++] = std::byte{cur_byte};
        cur_byte = 0U;
        cur_bits = 0U;
      }
    }
  }
  return out_octets;
}

}  // namespace starcom::ccsds
