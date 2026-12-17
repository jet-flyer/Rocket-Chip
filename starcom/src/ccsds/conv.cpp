// Encodes and Viterbi-decodes the rate 1/2, constraint-length 7 convolutional code.
// No library global state.
// The caller owns ConvEnc and ConvDec.
// Book: CCSDS 131.0-B-6 section 4.3. CCSDS 211.2-B-3 sections 3.4.3 and 3.6.2.

#include "starcom/ccsds/conv.h"

#include "starcom/ccsds/types.h"

#include <array>
#include <bit>
#include <cstring>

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
constexpr std::size_t kConvStatePreMask = 0x3EU;
constexpr std::uint32_t kConvInBitShift = 5U;
constexpr std::uint16_t kConvMaxMetric = 0xFFFFU;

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

// 131.0-B-6 §4.3.1: 2-bit hard-decision Hamming distance.
constexpr std::uint16_t kHamming2[4U][4U] = {
    {0U, 1U, 1U, 2U},
    {1U, 0U, 2U, 1U},
    {1U, 2U, 0U, 1U},
    {2U, 1U, 1U, 0U},
};

void resetDecoderTrellis(ConvDec& dec) noexcept
{
  dec.metric.fill(0U);
  dec.next_metric.fill(0U);
  dec.path.fill(0ULL);
  dec.next_path.fill(0ULL);
  dec.err_ring.fill(0U);
  dec.pairs_fed = 0U;
  dec.err_sum = 0U;
  dec.err_pos = 0U;
  dec.err_fill = 0U;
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

// CCSDS 211.2-B-3 §3.6.2 / §3.4.3: 64-state register-exchange Viterbi step on one symbol pair.
bool convDecodePair(ConvDec& dec, std::uint8_t rx_pair, std::uint8_t& bit_out) noexcept
{
  const std::uint8_t sym = static_cast<std::uint8_t>(rx_pair & kConvPairMask);
  std::uint16_t min_m = kConvMaxMetric;
  std::size_t best_state = 0U;

  for (std::size_t s = 0U; s < kConvStates; ++s)
  {
    const std::size_t p0 = (s << 1U) & kConvStatePreMask;
    const std::size_t p1 = p0 | 1U;
    const std::uint64_t in_bit = (static_cast<std::uint64_t>(s) >> kConvInBitShift) & 1ULL;
    const std::uint8_t out0 = kBranchOut[s << 1U];
    const std::uint8_t out1 = kBranchOut[(s << 1U) | 1U];
    const std::uint16_t m0 = static_cast<std::uint16_t>(dec.metric[p0] + kHamming2[sym][out0]);
    const std::uint16_t m1 = static_cast<std::uint16_t>(dec.metric[p1] + kHamming2[sym][out1]);
    const bool take_p0 = m0 <= m1;
    const std::uint16_t chosen_m = take_p0 ? m0 : m1;
    const std::size_t win = take_p0 ? p0 : p1;
    dec.next_metric[s] = chosen_m;
    dec.next_path[s] = (dec.path[win] << 1ULL) | in_bit;
    if (chosen_m < min_m)
    {
      min_m = chosen_m;
      best_state = s;
    }
  }

  for (std::size_t s = 0U; s < kConvStates; ++s)
  {
    dec.metric[s] = static_cast<std::uint16_t>(dec.next_metric[s] - min_m);
    dec.path[s] = dec.next_path[s];
  }

  recordNodeSyncError(dec, min_m);
  ++dec.pairs_fed;
  if (dec.pairs_fed <= kConvTraceback)
  {
    return false;
  }
  bit_out = static_cast<std::uint8_t>((dec.path[best_state] >> kConvTraceback) & 1ULL);
  return true;
}

// CCSDS 211.2-B-3 §3.6.2 / §3.3.3.1: pair channel symbols and auto-track node sync phase.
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
