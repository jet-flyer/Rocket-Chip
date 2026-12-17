// Continuous C&S bitstream engine: Idle PN generation, PLTU serialization,
// bit-level ASM hunting, and ASM time-tag offset capture.
// No library global state; caller owns CsTxStream and CsRxSync.
// Book: CCSDS 211.2-B-3 sections 3.3, 3.4, 3.5, and 3.6.

#include "starcom/ccsds/cs_stream.h"

#include "starcom/ccsds/crc.h"
#include "starcom/ccsds/uslp.h"
#include "starcom/ccsds/v3.h"

#include <algorithm>
#include <bit>
#include <cstring>

namespace starcom::ccsds
{
namespace
{

constexpr std::uint8_t kPrePreambleOctet = 0x55U;
constexpr std::uint8_t kOctetBitMask = 0x07U;
constexpr std::uint8_t kTxQosMask = 0x20U;
constexpr std::uint32_t kMask24 = 0x00FFFFFFU;
constexpr std::size_t kMinV3ProbeBytes = 4U;
constexpr std::size_t kMinUslpProbeBytes = kUslpLengthHeaderOctets;
constexpr std::size_t kUslpLenOctetsThreshold = 4U;
constexpr std::size_t kConvPairWidth = 2U;
constexpr std::uint32_t kPnBitMask = 31U;

std::uint8_t nextIdleBit(CsTxStream& s) noexcept
{
  const std::uint8_t bit = static_cast<std::uint8_t>(
      (kCsIdlePn >> (kPnBitMask - static_cast<std::uint32_t>(s.pn_bit_pos))) & 1U);
  s.pn_bit_pos = static_cast<std::uint8_t>((static_cast<std::uint32_t>(s.pn_bit_pos) + 1U) &
                                           kPnBitMask);
  return bit;
}

std::uint8_t readSpanBit(std::span<const std::byte> data, std::size_t bit_idx) noexcept
{
  const std::uint32_t oct = std::to_integer<std::uint32_t>(data[bit_idx >> 3U]);
  const std::uint32_t shift = kOctetMsb - static_cast<std::uint32_t>(bit_idx & kOctetBitMask);
  return static_cast<std::uint8_t>((oct >> shift) & 1U);
}

void pushTxAsmMark(CsTxStream& s, CsTxAsmMark const& mark) noexcept
{
  const std::size_t idx =
      (static_cast<std::size_t>(s.mark_head) + s.mark_count) % kCsTxMarkCap;
  s.marks[idx] = mark;
  if (s.mark_count < kCsTxMarkCap)
  {
    ++s.mark_count;
  }
  else
  {
    s.mark_head = static_cast<std::uint8_t>((s.mark_head + 1U) % kCsTxMarkCap);
  }
}

void enterTailOrDone(CsTxStream& s) noexcept
{
  if (s.cfg.tail_bits > 0U)
  {
    s.phase = CsTxPhase::tail;
    s.phase_bits_left = s.cfg.tail_bits;
    return;
  }
  s.phase = CsTxPhase::done;
  s.phase_bits_left = 0U;
}

bool pullDataBit(CsTxStream& s, std::uint8_t& bit_out, bool& is_asm_bit23,
                 std::uint8_t& fsn, bool& qos) noexcept
{
  if (!s.active_pltu.empty())
  {
    bit_out = readSpanBit(s.active_pltu, s.pltu_bit_pos);
    if (s.pltu_bit_pos == (kCsAsmBits - 1U))
    {
      is_asm_bit23 = true;
      const std::uint8_t h0 = std::to_integer<std::uint8_t>(s.active_pltu[kPltuAsmSize]);
      if ((static_cast<std::uint32_t>(h0) >> kV3TfvnShift) == kTfvnV3)
      {
        qos = (h0 & kTxQosMask) != 0U;
        fsn = std::to_integer<std::uint8_t>(s.active_pltu[kPltuAsmSize + 4U]);
      }
    }
    ++s.pltu_bit_pos;
    if (s.pltu_bit_pos >= s.active_pltu.size() * 8U)
    {
      s.active_pltu = {};
      s.pltu_bit_pos = 0U;
      if (s.end_requested)
      {
        enterTailOrDone(s);
      }
    }
    return true;
  }
  if (s.end_requested)
  {
    enterTailOrDone(s);
    if (s.phase == CsTxPhase::tail)
    {
      --s.phase_bits_left;
      if (s.phase_bits_left == 0U)
      {
        s.phase = CsTxPhase::done;
      }
      bit_out = nextIdleBit(s);
      return true;
    }
    return false;
  }
  bit_out = nextIdleBit(s);
  return true;
}

bool pullNextInfoBit(CsTxStream& s, std::uint8_t& bit_out, bool& is_asm_bit23,
                     std::uint8_t& fsn, bool& qos) noexcept
{
  is_asm_bit23 = false;
  fsn = 0U;
  qos = false;
  if (s.phase == CsTxPhase::acquisition)
  {
    bit_out = nextIdleBit(s);
    --s.phase_bits_left;
    if (s.phase_bits_left == 0U)
    {
      if (s.end_requested && s.active_pltu.empty())
      {
        enterTailOrDone(s);
      }
      else
      {
        s.phase = CsTxPhase::data;
      }
    }
    return true;
  }
  if (s.phase == CsTxPhase::data)
  {
    return pullDataBit(s, bit_out, is_asm_bit23, fsn, qos);
  }
  if (s.phase == CsTxPhase::tail)
  {
    bit_out = nextIdleBit(s);
    --s.phase_bits_left;
    if (s.phase_bits_left == 0U)
    {
      s.phase = CsTxPhase::done;
    }
    return true;
  }
  return false;
}

bool pullNextChannelBit(CsTxStream& s, std::uint8_t& sym_out) noexcept
{
  if (s.has_pending_sym)
  {
    sym_out = s.pending_sym;
    s.has_pending_sym = false;
    ++s.channel_symbols_emitted;
    return true;
  }
  std::uint8_t info_bit = 0U;
  bool is_asm23 = false;
  std::uint8_t fsn = 0U;
  bool qos = false;
  if (!pullNextInfoBit(s, info_bit, is_asm23, fsn, qos))
  {
    return false;
  }
  if (s.cfg.coding == CsCoding::conv_k7_r12)
  {
    const std::uint32_t pair = convEncodeBit(s.conv, info_bit);
    if (is_asm23)
    {
      pushTxAsmMark(s, CsTxAsmMark{s.info_bits_emitted,
                                   s.channel_symbols_emitted + 1ULL, fsn, qos});
    }
    ++s.info_bits_emitted;
    sym_out = static_cast<std::uint8_t>((pair >> 1U) & 1U);
    s.pending_sym = static_cast<std::uint8_t>(pair & 1U);
    s.has_pending_sym = true;
    ++s.channel_symbols_emitted;
    return true;
  }
  if (is_asm23)
  {
    pushTxAsmMark(s, CsTxAsmMark{s.info_bits_emitted, s.channel_symbols_emitted,
                                 fsn, qos});
  }
  ++s.info_bits_emitted;
  sym_out = info_bit;
  ++s.channel_symbols_emitted;
  return true;
}

std::size_t normalizeMaxFrameLen(std::uint16_t raw) noexcept
{
  if (raw == 0U || raw > kTransferFrameMax)
  {
    return kTransferFrameMax;
  }
  if (raw < kTransferFrameMin)
  {
    return kTransferFrameMin;
  }
  return raw;
}

void writeRingBit(CsRxSync& r, std::uint8_t bit) noexcept
{
  const std::uint64_t pos = r.write_bit % kCsRxRingBits;
  const std::size_t oct = static_cast<std::size_t>(pos >> 3U);
  const std::uint8_t mask =
      static_cast<std::uint8_t>(1U << (kOctetMsb - static_cast<std::uint32_t>(pos & kOctetBitMask)));
  std::uint8_t cur = std::to_integer<std::uint8_t>(r.ring[oct]);
  if ((bit & 1U) != 0U)
  {
    cur = static_cast<std::uint8_t>(cur | mask);
  }
  else
  {
    cur = static_cast<std::uint8_t>(cur & static_cast<std::uint8_t>(~mask));
  }
  r.ring[oct] = std::byte{cur};
  ++r.write_bit;
  if (r.write_bit - r.scan_bit > kCsRxRingBits)
  {
    r.scan_bit = r.write_bit - kCsRxRingBits;
    r.scan_win_valid = false;
  }
}

std::uint8_t readRingBit(CsRxSync const& r, std::uint64_t bit_idx) noexcept
{
  const std::uint64_t pos = bit_idx % kCsRxRingBits;
  const std::uint32_t oct = std::to_integer<std::uint32_t>(r.ring[static_cast<std::size_t>(pos >> 3U)]);
  const std::uint32_t shift = kOctetMsb - static_cast<std::uint32_t>(pos & kOctetBitMask);
  return static_cast<std::uint8_t>((oct >> shift) & 1U);
}

std::uint8_t readRingOctet(CsRxSync const& r, std::uint64_t bit_idx) noexcept
{
  std::uint32_t acc = 0U;
  for (std::uint32_t i = 0U; i < 8U; ++i)
  {
    acc = (acc << 1U) | readRingBit(r, bit_idx + i);
  }
  return static_cast<std::uint8_t>(acc);
}

std::uint32_t readRingBits(CsRxSync const& r, std::uint64_t bit_idx,
                           std::size_t nbits) noexcept
{
  std::uint32_t acc = 0U;
  for (std::size_t i = 0U; i < nbits; ++i)
  {
    acc = (acc << 1U) | readRingBit(r, bit_idx + i);
  }
  return acc;
}

std::uint32_t readRingBe32(CsRxSync const& r, std::uint64_t bit_idx) noexcept
{
  std::uint32_t acc = 0U;
  for (std::size_t i = 0U; i < 4U; ++i)
  {
    acc = (acc << 8U) | readRingOctet(r, bit_idx + (i * 8U));
  }
  return acc;
}

enum class HeaderStatus : std::uint8_t
{
  ok = 0U,
  need_more_bits = 1U,
  bad_tfvn = 2U,
  bad_length = 3U,
};

HeaderStatus probeCandidateLength(CsRxSync const& r, std::uint64_t frame_bit,
                                  std::size_t max_len, std::size_t& frame_len_out) noexcept
{
  const std::uint64_t avail_bits = r.write_bit - frame_bit;
  if (avail_bits < 8U)
  {
    return HeaderStatus::need_more_bits;
  }
  const std::uint8_t b0 = readRingOctet(r, frame_bit);
  const std::uint32_t tfvn2 = static_cast<std::uint32_t>(b0) >> kV3TfvnShift;
  if (tfvn2 == kTfvnV3)
  {
    if (avail_bits < (kMinV3ProbeBytes * 8U))
    {
      return HeaderStatus::need_more_bits;
    }
    const std::uint32_t b2 = readRingOctet(r, frame_bit + 16U);
    const std::uint32_t b3 = readRingOctet(r, frame_bit + 24U);
    const std::size_t len = (((b2 & kV3LengthHighMask) << 8U) | b3) + 1U;
    if (len < kTransferFrameMin || len > max_len)
    {
      return HeaderStatus::bad_length;
    }
    frame_len_out = len;
    return HeaderStatus::ok;
  }
  if (!r.cfg.allow_uslp || (static_cast<std::uint32_t>(b0) >> 4U) != kTfvnUslp)
  {
    return HeaderStatus::bad_tfvn;
  }
  if (avail_bits < (kUslpLenOctetsThreshold * 8U))
  {
    return HeaderStatus::need_more_bits;
  }
  const std::uint8_t b3 = readRingOctet(r, frame_bit + 24U);
  if ((b3 & 0x01U) != 0U)
  {
    if (r.cfg.uslp_truncated_len < kUslpTruncatedMin ||
        r.cfg.uslp_truncated_len > kUslpTruncatedMax ||
        r.cfg.uslp_truncated_len > max_len)
    {
      return HeaderStatus::bad_length;
    }
    frame_len_out = r.cfg.uslp_truncated_len;
    return HeaderStatus::ok;
  }
  if (avail_bits < (kMinUslpProbeBytes * 8U))
  {
    return HeaderStatus::need_more_bits;
  }
  const std::uint32_t b4 = readRingOctet(r, frame_bit + 32U);
  const std::uint32_t b5 = readRingOctet(r, frame_bit + 40U);
  const std::size_t len = ((b4 << 8U) | b5) + 1U;
  if (len < kTransferFrameMin || len > max_len)
  {
    return HeaderStatus::bad_length;
  }
  frame_len_out = len;
  return HeaderStatus::ok;
}

void pushChannelSymbol(CsRxSync& r, std::uint8_t sbit) noexcept
{
  const std::uint64_t sym_idx = r.channel_symbols_in;
  ++r.channel_symbols_in;
  if (r.cfg.coding == CsCoding::uncoded)
  {
    writeRingBit(r, sbit);
    return;
  }
  std::uint8_t dec_bit = 0U;
  if (!convDecodeSymbol(r.conv, sbit, dec_bit))
  {
    return;
  }
  const std::uint64_t trace_syms = kConvPairWidth * kConvTraceback;
  r.last_decoded_write_bit = r.write_bit;
  r.last_decoded_chan_sym = (sym_idx >= trace_syms) ? (sym_idx - trace_syms) : 0ULL;
  r.has_decoded_sym = true;
  writeRingBit(r, dec_bit);
}

void ingestDecodedQuad(CsRxSync& r, std::uint32_t chan_word_be) noexcept
{
  std::uint16_t bits16 = 0U;
  const std::uint8_t n_bits = convDecodeQuadOctet(r.conv, chan_word_be, bits16);
  r.channel_symbols_in += 32ULL;
  if (n_bits == 0U)
  {
    return;
  }
  for (std::int32_t b = static_cast<std::int32_t>(n_bits) - 1; b >= 0; --b)
  {
    writeRingBit(r, static_cast<std::uint8_t>((bits16 >> static_cast<std::uint32_t>(b)) & 1U));
  }
  const std::uint64_t trace_syms = kConvPairWidth * kConvTraceback;
  const std::uint64_t end_sym =
      r.channel_symbols_in - 1ULL - (r.conv.has_pending_sym ? 1ULL : 0ULL);
  r.last_decoded_write_bit = r.write_bit - 1ULL;
  r.last_decoded_chan_sym = (end_sym >= trace_syms) ? (end_sym - trace_syms) : 0ULL;
  r.has_decoded_sym = true;
}

std::uint64_t computeChannelAsmBit23(CsRxSync const& r, std::uint64_t decoded_bit23) noexcept
{
  if (r.cfg.coding == CsCoding::uncoded)
  {
    return decoded_bit23;
  }
  if (!r.has_decoded_sym || decoded_bit23 > r.last_decoded_write_bit)
  {
    return 0ULL;
  }
  const std::uint64_t delta_bits = r.last_decoded_write_bit - decoded_bit23;
  const std::uint64_t delta_syms = kConvPairWidth * delta_bits;
  return (r.last_decoded_chan_sym >= delta_syms) ? (r.last_decoded_chan_sym - delta_syms) : 0ULL;
}

void updateIdleLock(CsRxSync& r) noexcept
{
  if (r.scan_win == kCsIdlePn)
  {
    ++r.stats.idle_pn_hits;
    if (r.carrier_present)
    {
      r.stream_locked = true;
      r.bits_since_lock = 0U;
    }
  }
}

void advanceScanNoMatch(CsRxSync& r) noexcept
{
  ++r.scan_bit;
  if (r.stream_locked)
  {
    ++r.bits_since_lock;
    if (r.bits_since_lock >= r.cfg.lock_timeout_bits)
    {
      r.stream_locked = false;
    }
  }
  if ((r.write_bit - r.scan_bit) >= kCsIdlePnBits)
  {
    r.scan_win = (r.scan_win << 1U) | readRingBit(r, r.scan_bit + (kCsIdlePnBits - 1U));
  }
  else
  {
    r.scan_win_valid = false;
  }
}

bool tryValidateCandidate(CsRxSync& r, std::uint64_t asm_bit, std::uint8_t hd,
                          std::size_t frame_len, std::span<std::byte> frame_out,
                          CsRxStepResult& step) noexcept
{
  const std::uint64_t frame_bit = asm_bit + kCsAsmBits;
  ++r.stats.asm_hits;
  if (frame_out.size() < frame_len)
  {
    step.buffer_too_small = true;
    return true;
  }
  for (std::size_t i = 0U; i < frame_len; ++i)
  {
    frame_out[i] = std::byte{readRingOctet(r, frame_bit + (i * 8U))};
  }
  const auto frame_span = frame_out.first(frame_len);
  const std::uint32_t rx_crc = readRingBe32(r, frame_bit + (frame_len * 8U));
  if (crc32(frame_span) != rx_crc)
  {
    ++r.stats.bad_crc_count;
    r.scan_bit = asm_bit + 1ULL;  // Rewind to ASM+1 on CRC error
    r.scan_win_valid = false;
    return false;
  }
  ++r.stats.frames_ok;
  r.stream_locked = r.carrier_present;
  r.bits_since_lock = 0U;
  const std::uint64_t bit23 = asm_bit + (kCsAsmBits - 1U);
  step.has_frame = true;
  step.frame.frame = frame_span;
  step.frame.decoded_asm_bit23_idx = bit23;
  step.frame.channel_asm_bit23_idx = computeChannelAsmBit23(r, bit23);
  step.frame.asm_bit_errors = hd;
  step.frame.bit_phase = static_cast<std::uint8_t>(asm_bit & kOctetBitMask);
  r.scan_bit = frame_bit + ((frame_len + kPltuCrcSize) * 8U);
  r.scan_win_valid = false;
  return true;
}

bool tryScanRing(CsRxSync& r, std::span<std::byte> frame_out,
                 CsRxStepResult& step) noexcept
{
  const std::size_t max_len = normalizeMaxFrameLen(r.cfg.max_frame_length);
  while ((r.write_bit - r.scan_bit) >= kCsIdlePnBits)
  {
    if (!r.scan_win_valid)
    {
      r.scan_win = readRingBits(r, r.scan_bit, kCsIdlePnBits);
      r.scan_win_valid = true;
    }
    updateIdleLock(r);
    const std::uint32_t w24 = r.scan_win >> 8U;
    const std::uint8_t hd =
        static_cast<std::uint8_t>(std::popcount((w24 ^ kCsAsm24) & kMask24));
    const std::uint8_t max_err =
        (r.stream_locked && r.carrier_present && r.cfg.allow_1bit_asm_when_locked) ? 1U : 0U;
    if (hd > max_err)
    {
      advanceScanNoMatch(r);
      continue;
    }
    const std::uint64_t asm_bit = r.scan_bit;
    const std::uint64_t frame_bit = asm_bit + kCsAsmBits;
    std::size_t frame_len = 0U;
    const HeaderStatus hstat = probeCandidateLength(r, frame_bit, max_len, frame_len);
    if (hstat == HeaderStatus::need_more_bits)
    {
      return false;
    }
    if (hstat == HeaderStatus::bad_tfvn || hstat == HeaderStatus::bad_length)
    {
      ++r.stats.asm_hits;
      if (hstat == HeaderStatus::bad_tfvn)
      {
        ++r.stats.bad_tfvn_count;
      }
      else
      {
        ++r.stats.bad_length_count;
      }
      r.scan_bit = asm_bit + 1ULL;  // Rewind to ASM+1 on invalid header
      r.scan_win_valid = false;
      continue;
    }
    if ((r.write_bit - frame_bit) < ((frame_len + kPltuCrcSize) * 8U))
    {
      return false;
    }
    if (tryValidateCandidate(r, asm_bit, hd, frame_len, frame_out, step))
    {
      return true;
    }
  }
  return false;
}

std::byte pullChannelOctet(CsTxStream& s, bool& ok) noexcept
{
  if (s.phase == CsTxPhase::preamble)
  {
    ok = true;
    s.channel_symbols_emitted += 8ULL;
    --s.phase_bits_left;
    if (s.phase_bits_left == 0U)
    {
      if (s.cfg.acq_bits > 0U)
      {
        s.phase = CsTxPhase::acquisition;
        s.phase_bits_left = s.cfg.acq_bits;
      }
      else if (s.end_requested && s.active_pltu.empty())
      {
        enterTailOrDone(s);
      }
      else
      {
        s.phase = CsTxPhase::data;
      }
    }
    return std::byte{kPrePreambleOctet};
  }
  std::uint32_t oct = 0U;
  std::uint8_t bits_in_oct = 0U;
  for (std::uint8_t i = 0U; i < 8U; ++i)
  {
    std::uint8_t sym = 0U;
    if (!pullNextChannelBit(s, sym))
    {
      break;
    }
    oct = (oct << 1U) | (static_cast<std::uint32_t>(sym) & 1U);
    ++bits_in_oct;
  }
  if (bits_in_oct == 0U)
  {
    ok = false;
    return std::byte{0U};
  }
  for (std::uint8_t i = bits_in_oct; i < 8U; ++i)
  {
    oct = (oct << 1U) | (static_cast<std::uint32_t>(nextIdleBit(s)) & 1U);
  }
  ok = true;
  return std::byte{static_cast<std::uint8_t>(oct)};
}

}  // namespace

// CCSDS 211.2-B-3 §3.3.2 / §3.5: start continuous C&S transmit stream turn.
void csTxStart(CsTxStream& s, CsTxConfig const& cfg) noexcept
{
  std::memset(static_cast<void*>(&s), 0, sizeof(s));
  s.cfg = cfg;
  if (cfg.preamble_octets > 0U)
  {
    s.phase = CsTxPhase::preamble;
    s.phase_bits_left = cfg.preamble_octets;
  }
  else if (cfg.acq_bits > 0U)
  {
    s.phase = CsTxPhase::acquisition;
    s.phase_bits_left = cfg.acq_bits;
  }
  else
  {
    s.phase = CsTxPhase::data;
  }
}

// CCSDS 211.2-B-3 §3.5.2 / §3.5.3: stage one caller-owned PLTU onto the C&S stream.
Result<std::size_t> csTxQueuePltu(CsTxStream& s, std::span<const std::byte> pltu) noexcept
{
  if (s.phase == CsTxPhase::idle_off || s.phase == CsTxPhase::tail ||
      s.phase == CsTxPhase::done || s.end_requested || !s.active_pltu.empty())
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  const std::size_t min_pltu = kPltuAsmSize + kTransferFrameMin + kPltuCrcSize;
  if (pltu.size() < min_pltu || pltu.size() > kCsMaxPltuBytes)
  {
    return tl::unexpected(Error::v3_length_oob);
  }
  if (!std::equal(kPltuAsm.begin(), kPltuAsm.end(), pltu.begin()))
  {
    return tl::unexpected(Error::bad_asm);
  }
  s.active_pltu = pltu;
  s.pltu_bit_pos = 0U;
  return pltu.size();
}

// CCSDS 211.2-B-3 §3.5.2: true while caller's staged PLTU octets are still shifting out.
bool csTxPltuInProgress(CsTxStream const& s) noexcept
{
  return !s.active_pltu.empty();
}

// CCSDS 211.2-B-3 §3.3.5: request Tail sequence after current PLTU finishes.
void csTxEndData(CsTxStream& s) noexcept
{
  s.end_requested = true;
  if (s.phase == CsTxPhase::data && s.active_pltu.empty())
  {
    enterTailOrDone(s);
  }
}

// CCSDS 211.2-B-3 §3.3 / §3.5: pull MSB-first encoded channel octets for TX FIFO/DMA.
std::size_t csTxPull(CsTxStream& s, std::span<std::byte> out) noexcept
{
  std::size_t count = 0U;
  while (count < out.size() && s.phase != CsTxPhase::idle_off &&
         s.phase != CsTxPhase::done)
  {
    bool ok = false;
    const std::byte oct = pullChannelOctet(s, ok);
    if (!ok)
    {
      break;
    }
    out[count++] = oct;
  }
  return count;
}

// CCSDS 211.2-B-3 §3.5.6: dequeue oldest egress ASM time-tag mark.
bool csTxPollAsmMark(CsTxStream& s, CsTxAsmMark& out) noexcept
{
  if (s.mark_count == 0U)
  {
    return false;
  }
  out = s.marks[s.mark_head];
  s.mark_head = static_cast<std::uint8_t>((s.mark_head + 1U) % kCsTxMarkCap);
  --s.mark_count;
  return true;
}

// CCSDS 211.2-B-3 §3.6: initialize continuous C&S receive synchronizer in place.
void csRxInit(CsRxSync& r, CsRxConfig const& cfg) noexcept
{
  std::memset(static_cast<void*>(&r), 0, sizeof(r));
  r.cfg = cfg;
  r.cfg.max_frame_length = static_cast<std::uint16_t>(normalizeMaxFrameLen(cfg.max_frame_length));
  convDecodeInit(r.conv, true);
  r.carrier_present = true;
}

// CCSDS 211.2-B-3 §3.6: reset bit ring and lock state while preserving configuration.
void csRxReset(CsRxSync& r) noexcept
{
  r.write_bit = 0ULL;
  r.scan_bit = 0ULL;
  r.channel_symbols_in = 0ULL;
  r.last_decoded_write_bit = 0ULL;
  r.last_decoded_chan_sym = 0ULL;
  r.has_decoded_sym = false;
  r.stream_locked = false;
  r.bits_since_lock = 0U;
  r.scan_win = 0U;
  r.scan_win_valid = false;
  convDecodeInit(r.conv, true);
}

// CCSDS 211.2-B-3 §3.6.3 / 211.0 §6.5: reflect PHY carrier/preamble state into ASM tolerance.
void csRxSetCarrierPresent(CsRxSync& r, bool present) noexcept
{
  r.carrier_present = present;
  if (!present)
  {
    r.stream_locked = false;
  }
}

// CCSDS 211.2-B-3 §3.6.3 / §3.3.4: true when 0x352EF853 idle PN or valid PLTU locked.
bool csRxStreamLocked(CsRxSync const& r) noexcept
{
  return r.stream_locked;
}

// CCSDS 211.2-B-3 §3.6.1–3.6.8: ingest MSB-first channel octets and emit verified frames.
CsRxStepResult csRxStep(CsRxSync& r, std::span<const std::byte> channel_octets,
                        std::span<std::byte> frame_out) noexcept
{
  CsRxStepResult step{};
  if (tryScanRing(r, frame_out, step))
  {
    return step;
  }
  for (std::size_t i = 0U; i < channel_octets.size();)
  {
    if ((r.cfg.coding == CsCoding::conv_k7_r12) && ((channel_octets.size() - i) >= 4U))
    {
      const std::uint32_t w32 =
          (static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(channel_octets[i])) << 24U) |
          (static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(channel_octets[i + 1U]))
           << 16U) |
          (static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(channel_octets[i + 2U]))
           << 8U) |
          static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(channel_octets[i + 3U]));
      ingestDecodedQuad(r, w32);
      i += 4U;
    }
    else
    {
      const std::uint32_t value = std::to_integer<std::uint32_t>(channel_octets[i]);
      for (std::int32_t b = static_cast<std::int32_t>(kOctetMsb); b >= 0; --b)
      {
        const std::uint8_t sbit =
            static_cast<std::uint8_t>((value >> static_cast<std::uint32_t>(b)) & 1U);
        pushChannelSymbol(r, sbit);
      }
      ++i;
    }
    step.bytes_consumed = i;
    if (tryScanRing(r, frame_out, step))
    {
      return step;
    }
  }
  return step;
}

}  // namespace starcom::ccsds
