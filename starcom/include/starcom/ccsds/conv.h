// Rate 1/2, constraint-length 7 convolutional encoder and Viterbi decoder.
// No library global state.
// The caller owns ConvEnc and ConvDec.
// Book: CCSDS 131.0-B-6 section 4.3. CCSDS 211.2-B-3 sections 3.4.3 and 3.6.2.

#ifndef STARCOM_CCSDS_CONV_H_
#define STARCOM_CCSDS_CONV_H_

#include "starcom/result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// 211.2 section 3.4.3 -> 131.0-B-6 section 4.3. Rate 1/2, K=7, non-punctured.
// G1 = 171 octal, G2 = 133 octal, G2 inverted. C1 then C2. MSB-first.
// Encodes/decodes the whole C&S stream (ASM and Idle included, 211.2 section 3.4.3.2 NOTE 2).

inline constexpr std::size_t kConvStates = 64U;
inline constexpr std::size_t kConvTbRing = 64U;
inline constexpr std::size_t kConvTraceback = 35U;
inline constexpr std::size_t kConvNodeWindow = 64U;
inline constexpr std::uint8_t kConvPhaseFlipThresh = 12U;

struct ConvEnc
{
  std::uint8_t mem = 0U;  // 6 delay elements; bit5 = newest, bit0 = oldest
};

struct ConvDec
{
  alignas(4) std::array<std::uint8_t, kConvStates> metric{};
  alignas(4) std::array<std::uint8_t, kConvStates> next_metric{};
  std::array<std::uint32_t, kConvTbRing> tb_lo{};
  std::array<std::uint32_t, kConvTbRing> tb_hi{};
  std::array<std::uint8_t, kConvNodeWindow> err_ring{};
  std::uint32_t pairs_fed = 0U;
  std::uint16_t err_sum = 0U;
  std::uint8_t prev_min_m = 0U;
  std::uint8_t err_pos = 0U;
  std::uint8_t err_fill = 0U;
  std::uint8_t pending_sym = 0U;
  std::uint8_t tb_pos = 0U;
  std::uint8_t buf_idx = 0U;
  bool has_pending_sym = false;
  std::uint8_t symbol_phase = 0U;  // 0 or 1 mod 2 (1-symbol boundary slips)
  std::uint32_t phase_flips = 0U;
  bool auto_node_sync = true;
};

// Encodes one info bit (LSB of in_bit); returns 2-bit symbol pair (C1 << 1) | C2.
[[nodiscard]] std::uint8_t convEncodeBit(ConvEnc& enc, std::uint8_t in_bit) noexcept;

// One-shot. Encoder memory starts at 0. out size = 2 * in size.
[[nodiscard]] Result<std::size_t> convEncode(std::span<std::byte> out,
                                std::span<const std::byte> in) noexcept;

// Continues memory across calls (ASM+PLTU+Idle as one stream).
[[nodiscard]] Result<std::size_t> convEncode(std::span<std::byte> out,
                                std::span<const std::byte> in,
                                ConvEnc& enc) noexcept;

// One input octet -> two output octets; updates enc.
[[nodiscard]] Result<std::size_t> convEncodeStep(std::span<std::byte> out, std::byte in,
                                     ConvEnc& enc) noexcept;

// Initializes ConvDec in-place (stack-safe; do not value-assign ConvDec{} on 4 KiB stacks).
void convDecodeInit(ConvDec& dec, bool auto_node_sync = true) noexcept;

// Feeds one 2-bit hard symbol pair (C1 << 1) | C2. Returns true when bit_out is valid
// (after kConvTraceback warmup pairs).
[[nodiscard]] bool convDecodePair(ConvDec& dec, std::uint8_t rx_pair,
                                  std::uint8_t& bit_out) noexcept;

// Feeds one 1-bit channel symbol (MSB-first stream), pairing symbols and performing
// automatic node synchronization when auto_node_sync is true.
[[nodiscard]] bool convDecodeSymbol(ConvDec& dec, std::uint8_t sym_bit,
                                    std::uint8_t& bit_out) noexcept;

// Batch-decode 4 MSB-first channel octets (32 symbols = 16 pairs) in either
// symbol phase (handles dec.has_pending_sym cleanly). Writes up to 16 decoded
// bits MSB-first into bits_out (oldest bit at bit (n - 1), newest at bit 0)
// and returns the number of valid decoded bits emitted (0..16).
[[nodiscard]] std::uint8_t convDecodeQuadOctet(ConvDec& dec,
                                               std::uint32_t chan_word_be,
                                               std::uint16_t& bits_out) noexcept;

// Octet-level decode helper. Reads 2 * k octets after traceback warmup.
// Returns Error::truncated when fewer than 2 channel octets are supplied; Error::buffer_too_small
// if out cannot hold decoded octets.
[[nodiscard]] Result<std::size_t> convDecode(std::span<std::byte> out,
                                             std::span<const std::byte> in,
                                             ConvDec& dec) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_CONV_H_
