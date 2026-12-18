// Proximity-1 Supervisory Protocol Data Units (SPDUs) and Annex B1 directives.
// No state.
// Book: CCSDS 211.0-B-6 section 3.2.4 and Annex B1.

#include "starcom/ccsds/spdu.h"

#include <bit>

namespace starcom::ccsds
{
namespace
{

// 211.0-B-6 1.5.3: bit 0 is the first bit sent and, in a value, the MSB. A
// directive word holds its 16 book bits in that order: book bit k is word bit
// 15 - k. bookPut places a field that starts at book bit `first` and is as
// wide as `mask`, MSB first; bookGet reads it back.
std::uint16_t bookPut(std::uint32_t value, std::uint32_t first, std::uint32_t mask) noexcept
{
  const auto width = static_cast<std::uint32_t>(std::bit_width(mask));
  return static_cast<std::uint16_t>((value & mask) << (kDirectiveBits - first - width));
}

std::uint32_t bookGet(std::uint16_t word, std::uint32_t first, std::uint32_t mask) noexcept
{
  const auto width = static_cast<std::uint32_t>(std::bit_width(mask));
  return (static_cast<std::uint32_t>(word) >> (kDirectiveBits - first - width)) & mask;
}

// Sends the word bit 0 first: octet 0 is book bits 0-7, octet 1 bits 8-15,
// bit k of an octet at 0x80 >> k.
[[nodiscard]] Result<std::size_t> writeBook16(std::span<std::byte> out, std::uint16_t book) noexcept
{
  if (out.size() < 2U)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  out[0] = std::byte{static_cast<std::uint8_t>(book >> 8U)};
  out[1] = std::byte{static_cast<std::uint8_t>(book)};
  return std::size_t{2U};
}

[[nodiscard]] Result<std::uint16_t> readBook16(std::span<const std::byte> octets) noexcept
{
  if (octets.size() < 2U)
  {
    return tl::unexpected(Error::truncated);
  }
  const auto hi = std::to_integer<std::uint32_t>(octets[0]);
  const auto lo = std::to_integer<std::uint32_t>(octets[1]);
  return static_cast<std::uint16_t>((hi << 8U) | lo);
}

// CCSDS 211.0-B-6 §B1.2.6.3 / §B1.4.6.3 default rate table ordered by 4-bit pattern.
constexpr std::array<std::uint32_t, 16U> kDefaultPhyRatesBps = {
    8000U,    // 0000: 8 NC
    8000U,    // 0001: 8 C
    32000U,   // 0010: 32 NC
    32000U,   // 0011: 32 C
    128000U,  // 0100: 128 NC
    128000U,  // 0101: 128 C
    256000U,  // 0110: 256 NC
    256000U,  // 0111: 256 C
    2000U,    // 1000: 2
    4000U,    // 1001: 4
    0U,       // 1010: R1 (Reserved)
    0U,       // 1011: R2 (Reserved)
    16000U,   // 1100: 16
    64000U,   // 1101: 64
    0U,       // 1110: R3 (Reserved)
    0U,       // 1111: R4 (Reserved)
};

// CCSDS 211.0-B-6 §B1.7.10 extended Physical Layer Data Rate Set.
constexpr std::array<std::uint32_t, 16U> kExtendedPhyRatesBps = {
    1000U,     // 0000
    2000U,     // 0001
    4000U,     // 0010
    8000U,     // 0011
    16000U,    // 0100
    32000U,    // 0101
    64000U,    // 0110
    128000U,   // 0111
    256000U,   // 1000
    512000U,   // 1001
    1024000U,  // 1010
    2048000U,  // 1011
    0U,        // 1100 (Reserved)
    0U,        // 1101 (Reserved)
    0U,        // 1110 (Reserved)
    0U,        // 1111 (Reserved)
};

constexpr std::uint32_t kLdpcInfoBits = 1024U;
constexpr std::uint32_t kLdpcCodedBitsWithCsm = 2112U;  // 64 CSM + 2048 codeword
constexpr std::uint32_t kMaxBookDataRateBps = 2048000U;
constexpr std::uint32_t kMinBookSymbolRate = 1000U;
constexpr std::uint32_t kMaxBookSymbolRate = 4096000U;
constexpr std::uint8_t kDefaultModPairedMaxCode = 0x07U;

bool isValidPowerOfTwoRate(std::uint32_t rate, std::uint32_t min_rate,
                           std::uint32_t max_rate) noexcept
{
  if (rate < min_rate || rate > max_rate || !std::has_single_bit(rate / min_rate))
  {
    return false;
  }
  return (rate % min_rate) == 0U;
}

}  // namespace

[[nodiscard]] Result<std::size_t> encodeSetVr(std::span<std::byte> out, std::uint8_t seq_ctrl_fsn,
                                              Pcid /*pcid*/) noexcept
{
  // B1.5: 16 bits. Bit 0-7 SEQ_CTRL_FSN, 8-12 spare 0, 13-15 type 011.
  // PCID is associated with the FOP-P on the MAC that queues this (7.2.3.2.2 b).
  if (out.size() < 2U)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  out[0] = static_cast<std::byte>(seq_ctrl_fsn);
  out[1] = static_cast<std::byte>(kSetVrDirectiveType);
  return std::size_t{2U};
}

[[nodiscard]] Result<std::uint8_t> decodeSetVr(std::span<const std::byte> octets,
                                               Pcid* /*pcid_out*/) noexcept
{
  if (octets.size() < 2U)
  {
    return tl::unexpected(Error::truncated);
  }
  const auto b1 = static_cast<std::uint8_t>(octets[1]);
  if ((b1 & kSpduTypeMask) != kSetVrDirectiveType || (b1 & kSetVrSpareMask) != 0U)
  {
    return tl::unexpected(Error::truncated);
  }
  return static_cast<std::uint8_t>(octets[0]);
}

[[nodiscard]] Result<std::size_t> encodeType1Spdus(std::span<std::byte> out,
                                                   std::span<const std::byte> directives) noexcept
{
  if (directives.size() % kSpduObjectOctets != 0U)
  {
    return tl::unexpected(Error::truncated);
  }
  std::size_t at = 0;
  std::size_t in = 0;
  while (in < directives.size())
  {
    const std::size_t left = directives.size() - in;
    const std::size_t len = left < kType1MaxDataOctets ? left : kType1MaxDataOctets;
    if (out.size() - at < 1U + len)
    {
      return tl::unexpected(Error::buffer_too_small);
    }
    // Header: bit 0 Format ID '0', bits 1-3 '000' (Type 1), bits 4-7 length.
    out[at] = static_cast<std::byte>(
        (static_cast<unsigned>(kSpduType1) << kSpduVarTypeShift) | static_cast<unsigned>(len));
    for (std::size_t i = 0; i < len; ++i)
    {
      out[at + 1U + i] = directives[in + i];
    }
    at += 1U + len;
    in += len;
  }
  return at;
}

[[nodiscard]] Result<SpduView> nextSpdu(std::span<const std::byte> data, std::size_t& pos) noexcept
{
  if (pos >= data.size())
  {
    return tl::unexpected(Error::truncated);
  }
  const auto rest = data.subspan(pos);
  const auto head = std::to_integer<std::uint8_t>(rest[0]);
  if ((head & kSpduFormatIdBit) != 0U)
  {
    // Format ID '1': 16 bits, Type Identifier in bit 1 (3.2.4.3.1).
    if (rest.size() < kSpduFixedOctets)
    {
      return tl::unexpected(Error::truncated);
    }
    pos += kSpduFixedOctets;
    const bool plcw = (head & kSpduFixedTypeIdBit) == 0U;
    return SpduView{plcw ? SpduKind::plcw : SpduKind::fixed_reserved,
                    rest.first(kSpduFixedOctets)};
  }
  // Format ID '0': one header octet, then Data Field Length octets (3.2.4.2.2).
  const std::size_t len = head & kSpduVarLengthMask;
  if (rest.size() < 1U + len)
  {
    return tl::unexpected(Error::truncated);
  }
  pos += 1U + len;
  const auto type = static_cast<std::uint8_t>(
      (static_cast<unsigned>(head) >> kSpduVarTypeShift) & static_cast<unsigned>(kSpduVarTypeMask));
  SpduKind kind = SpduKind::variable_other;
  if (type == kSpduType1)
  {
    kind = SpduKind::type1;
  }
  else if (type == kSpduType2)
  {
    kind = SpduKind::type2;
  }
  return SpduView{kind, rest.subspan(1U, len)};
}

std::uint8_t spduDirectiveType(std::span<const std::byte> octets) noexcept
{
  if (octets.size() < 2U)
  {
    return 0xFF;
  }
  return static_cast<std::uint8_t>(std::to_integer<std::uint32_t>(octets[1]) & kSpduTypeMask);
}

[[nodiscard]] Result<std::size_t> encodeSetPhy(std::span<std::byte> out, MacPhyParams const& p,
                                               bool transmitter) noexcept
{
  // B1.2 and B1.4: mode 0-2, data rate 3-6, modulation 7, encoding 8-9,
  // frequency 10-12, Directive Type 13-15 ('000' TX, '010' RX).
  std::uint16_t book = 0;
  book |= bookPut(p.mode, 0U, kPhyModeMask);
  book |= bookPut(p.data_rate, 3U, kPhyRateMask);
  book |= bookPut(p.modulation, kPhyModBit, 0x01U);
  book |= bookPut(p.encoding, 8U, 0x03U);
  book |= bookPut(p.frequency, kPhyFreqShift, kPhyFreqMask);
  book |= bookPut(transmitter ? kSetTxDirectiveType : kSetRxDirectiveType, kDirTypeMsb, kSpduTypeMask);
  return writeBook16(out, book);
}

[[nodiscard]] Result<MacPhyParams> decodeSetPhy(std::span<const std::byte> octets,
                                                bool* transmitter_out) noexcept
{
  const auto book = readBook16(octets);
  if (!book)
  {
    return tl::unexpected(book.error());
  }
  const std::uint16_t w = *book;
  const std::uint32_t type = bookGet(w, kDirTypeMsb, kSpduTypeMask);
  if (type != kSetTxDirectiveType && type != kSetRxDirectiveType)
  {
    return tl::unexpected(Error::truncated);
  }
  if (transmitter_out != nullptr)
  {
    *transmitter_out = (type == kSetTxDirectiveType);
  }
  MacPhyParams p{};
  p.mode = static_cast<std::uint8_t>(bookGet(w, 0U, kPhyModeMask));
  p.data_rate = static_cast<std::uint8_t>(bookGet(w, 3U, kPhyRateMask));
  p.modulation = static_cast<std::uint8_t>(bookGet(w, kPhyModBit, 0x01U));
  p.encoding = static_cast<std::uint8_t>(bookGet(w, 8U, 0x03U));
  p.frequency = static_cast<std::uint8_t>(bookGet(w, kPhyFreqShift, kPhyFreqMask));
  return p;
}

[[nodiscard]] Result<std::size_t> encodeSetControl(std::span<std::byte> out,
                                                   MacControlParams const& p) noexcept
{
  // Figure B-1, B1.3: time sample 0-5, duplex 6-8, reserved 9-10, Remote No
  // More Data 11, Token 12, Directive Type 13-15 '001'.
  std::uint16_t book = 0;
  book |= bookPut(p.time_sample, 0U, kCtrlTimeMask);
  book |= bookPut(p.duplex, kCtrlDuplexShift, kCtrlDuplexMask);
  book |= bookPut(p.rnmd ? 1U : 0U, kCtrlRnmdBit, 0x01U);
  book |= bookPut(p.pass ? 1U : 0U, kCtrlPassBit, 0x01U);
  book |= bookPut(kSetControlDirectiveType, kDirTypeMsb, kSpduTypeMask);
  return writeBook16(out, book);
}

[[nodiscard]] Result<MacControlParams> decodeSetControl(std::span<const std::byte> octets) noexcept
{
  const auto book = readBook16(octets);
  if (!book)
  {
    return tl::unexpected(book.error());
  }
  const std::uint16_t w = *book;
  if (bookGet(w, kDirTypeMsb, kSpduTypeMask) != kSetControlDirectiveType)
  {
    return tl::unexpected(Error::truncated);
  }
  MacControlParams p{};
  p.time_sample = static_cast<std::uint8_t>(bookGet(w, 0U, kCtrlTimeMask));
  p.duplex = static_cast<std::uint8_t>(bookGet(w, kCtrlDuplexShift, kCtrlDuplexMask));
  p.rnmd = bookGet(w, kCtrlRnmdBit, 0x01U) != 0U;
  p.pass = bookGet(w, kCtrlPassBit, 0x01U) != 0U;
  return p;
}

[[nodiscard]] Result<std::size_t> encodeSetPlExt(std::span<std::byte> out, MacPlExt const& p) noexcept
{
  // Figure B-1, B1.7: direction 0, frequency table 1, rate table 2, carrier
  // modulation 3-4, data modulation 5-6, mode select 7-8, scrambler 9-10,
  // differential encoding 11, R-S code 12, Directive Type 13-15 '110'.
  std::uint16_t book = 0;
  book |= bookPut(p.direction ? 1U : 0U, 0U, 0x01U);
  book |= bookPut(p.freq_table ? 1U : 0U, 1U, 0x01U);
  book |= bookPut(p.rate_table ? 1U : 0U, 2U, 0x01U);
  book |= bookPut(p.carrier_mod, 3U, 0x03U);
  book |= bookPut(p.data_mod, kPlExtDataShift, 0x03U);
  book |= bookPut(p.mode_select, kPlExtModeShift, 0x03U);
  book |= bookPut(p.scrambler, kPlExtScramShift, 0x03U);
  book |= bookPut(p.diff_mark ? 1U : 0U, kPlExtDiffBit, 0x01U);
  book |= bookPut(p.rs_code ? 1U : 0U, kPlExtRsBit, 0x01U);
  book |= bookPut(kSetPlExtDirectiveType, kDirTypeMsb, kSpduTypeMask);
  return writeBook16(out, book);
}

[[nodiscard]] Result<MacPlExt> decodeSetPlExt(std::span<const std::byte> octets) noexcept
{
  const auto book = readBook16(octets);
  if (!book)
  {
    return tl::unexpected(book.error());
  }
  const std::uint16_t w = *book;
  if (bookGet(w, kDirTypeMsb, kSpduTypeMask) != kSetPlExtDirectiveType)
  {
    return tl::unexpected(Error::truncated);
  }
  MacPlExt p{};
  p.direction = bookGet(w, 0U, 0x01U) != 0U;
  p.freq_table = bookGet(w, 1U, 0x01U) != 0U;
  p.rate_table = bookGet(w, 2U, 0x01U) != 0U;
  p.carrier_mod = static_cast<std::uint8_t>(bookGet(w, 3U, 0x03U));
  p.data_mod = static_cast<std::uint8_t>(bookGet(w, kPlExtDataShift, 0x03U));
  p.mode_select = static_cast<std::uint8_t>(bookGet(w, kPlExtModeShift, 0x03U));
  p.scrambler = static_cast<std::uint8_t>(bookGet(w, kPlExtScramShift, 0x03U));
  p.diff_mark = bookGet(w, kPlExtDiffBit, 0x01U) != 0U;
  p.rs_code = bookGet(w, kPlExtRsBit, 0x01U) != 0U;
  return p;
}

[[nodiscard]] SpduDirectives extractType1Directives(std::span<const std::byte> data) noexcept
{
  SpduDirectives out{};
  std::size_t pos = 0;
  while (pos < data.size())
  {
    const auto s = nextSpdu(data, pos);
    if (!s)
    {
      break;  // the SPDU runs past the data field; nothing after it is read
    }
    if (s->kind != SpduKind::type1)
    {
      continue;
    }
    const auto body = s->body;
    for (std::size_t i = 0;
         i + kSpduObjectOctets <= body.size() && out.n < out.d.size();
         i += kSpduObjectOctets)
    {
      out.d[out.n] = body.subspan(i, kSpduObjectOctets);
      ++out.n;
    }
  }
  return out;
}

[[nodiscard]] bool isMacDirectiveType(std::uint8_t type) noexcept
{
  return type == kSetPlExtDirectiveType ||
         type == kSetControlDirectiveType ||
         type == kSetRxDirectiveType ||
         type == kSetTxDirectiveType;
}

namespace
{

constexpr std::size_t kCuc53CoarseOctets = 5U;
constexpr std::size_t kTdClockCoarseOff = 1U;
constexpr std::size_t kTdClockFineOff = 6U;
constexpr std::size_t kTdSendDelayCoarseOff = 9U;
constexpr std::size_t kTdSendDelayFineOff = 10U;
constexpr std::size_t kTdOwltCoarseOff = 12U;
constexpr std::size_t kTdOwltFineOff = 13U;
constexpr std::uint32_t kByteShift8 = 8U;
constexpr std::uint32_t kByteShift16 = 16U;

void putBe16(std::span<std::byte> out, std::size_t off, std::uint16_t v) noexcept
{
  const auto val = static_cast<std::uint32_t>(v);
  out[off + 0U] = static_cast<std::byte>((val >> kByteShift8) & 0xFFU);
  out[off + 1U] = static_cast<std::byte>(val & 0xFFU);
}

void putBe24(std::span<std::byte> out, std::size_t off, std::uint32_t v) noexcept
{
  out[off + 0U] = static_cast<std::byte>((v >> kByteShift16) & 0xFFU);
  out[off + 1U] = static_cast<std::byte>((v >> kByteShift8) & 0xFFU);
  out[off + 2U] = static_cast<std::byte>(v & 0xFFU);
}

void putBe40(std::span<std::byte> out, std::size_t off, std::uint64_t v) noexcept
{
  for (std::size_t i = 0U; i < kCuc53CoarseOctets; ++i)
  {
    const std::uint32_t shift = static_cast<std::uint32_t>((kCuc53CoarseOctets - 1U - i) * kByteShift8);
    out[off + i] = static_cast<std::byte>((v >> shift) & 0xFFULL);
  }
}

std::uint16_t getBe16(std::span<const std::byte> in, std::size_t off) noexcept
{
  return static_cast<std::uint16_t>(
      (std::to_integer<std::uint32_t>(in[off]) << kByteShift8) |
      std::to_integer<std::uint32_t>(in[off + 1U]));
}

std::uint32_t getBe24(std::span<const std::byte> in, std::size_t off) noexcept
{
  return (std::to_integer<std::uint32_t>(in[off]) << kByteShift16) |
         (std::to_integer<std::uint32_t>(in[off + 1U]) << kByteShift8) |
         std::to_integer<std::uint32_t>(in[off + 2U]);
}

std::uint64_t getBe40(std::span<const std::byte> in, std::size_t off) noexcept
{
  std::uint64_t v = 0ULL;
  for (std::size_t i = 0U; i < kCuc53CoarseOctets; ++i)
  {
    v = (v << kByteShift8) | std::to_integer<std::uint64_t>(in[off + i]);
  }
  return v;
}

}  // namespace

[[nodiscard]] Result<std::size_t> encodeType2TimeDistSpdu(std::span<std::byte> out,
                                                          TimeDistSpdu const& td) noexcept
{
  if (out.size() < kType2TimeDistWireOctets)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  if (td.type != TimeDistType::null_dist && td.type != TimeDistType::time_transfer)
  {
    return tl::unexpected(Error::truncated);
  }
  out[0] = std::byte{kTimeDistHeaderOctet};
  auto body = out.subspan(1U, kType2TimeDistDataOctets);
  body[0] = static_cast<std::byte>(td.type);
  if (td.type == TimeDistType::null_dist)
  {
    for (std::size_t i = 1U; i < kType2TimeDistDataOctets; ++i)
    {
      body[i] = std::byte{0};
    }
    return kType2TimeDistWireOctets;
  }
  putBe40(body, kTdClockCoarseOff, td.clock_coarse_s & kCuc53CoarseMask);
  putBe24(body, kTdClockFineOff, td.clock_fine & kCuc53FineMask);
  body[kTdSendDelayCoarseOff] = std::byte{td.send_delay_coarse_s};
  putBe16(body, kTdSendDelayFineOff, td.send_delay_fine);
  body[kTdOwltCoarseOff] = std::byte{td.owlt_coarse_s};
  putBe16(body, kTdOwltFineOff, td.owlt_fine);
  return kType2TimeDistWireOctets;
}

[[nodiscard]] Result<TimeDistSpdu> decodeType2TimeDistBody(
    std::span<const std::byte> body) noexcept
{
  if (body.size() < kType2TimeDistDataOctets)
  {
    return tl::unexpected(Error::truncated);
  }
  const auto raw_type = std::to_integer<std::uint8_t>(body[0]);
  if (raw_type > static_cast<std::uint8_t>(TimeDistType::time_transfer))
  {
    return tl::unexpected(Error::truncated);
  }
  TimeDistSpdu td{};
  td.type = static_cast<TimeDistType>(raw_type);
  if (td.type == TimeDistType::null_dist)
  {
    return td;
  }
  td.clock_coarse_s = getBe40(body, kTdClockCoarseOff);
  td.clock_fine = getBe24(body, kTdClockFineOff);
  td.send_delay_coarse_s = std::to_integer<std::uint8_t>(body[kTdSendDelayCoarseOff]);
  td.send_delay_fine = getBe16(body, kTdSendDelayFineOff);
  td.owlt_coarse_s = std::to_integer<std::uint8_t>(body[kTdOwltCoarseOff]);
  td.owlt_fine = getBe16(body, kTdOwltFineOff);
  return td;
}

[[nodiscard]] Result<TimeDistSpdu> decodeType2TimeDistSpdu(
    std::span<const std::byte> data) noexcept
{
  if (data.size() == kType2TimeDistDataOctets)
  {
    return decodeType2TimeDistBody(data);
  }
  std::size_t pos = 0U;
  const auto view = nextSpdu(data, pos);
  if (!view || view->kind != SpduKind::type2)
  {
    return tl::unexpected(Error::truncated);
  }
  return decodeType2TimeDistBody(view->body);
}

// CCSDS 211.0-B-6 §B1.2.6 / §B1.4.6 / §B1.7.10: encode data rate (b/s) to 4-bit field.
std::uint8_t encodePhyDataRate(std::uint32_t rate_bps, bool coherent,
                               bool extended_table) noexcept
{
  if (rate_bps == 0U)
  {
    return kPhyRateInvalid;
  }
  if (extended_table)
  {
    for (std::size_t code = 0U; code < kExtendedPhyRatesBps.size(); ++code)
    {
      if (kExtendedPhyRatesBps[code] == rate_bps)
      {
        return static_cast<std::uint8_t>(code);
      }
    }
    return kPhyRateInvalid;
  }
  for (std::size_t code = 0U; code < kDefaultPhyRatesBps.size(); ++code)
  {
    if (kDefaultPhyRatesBps[code] != rate_bps)
    {
      continue;
    }
    if (code <= kDefaultModPairedMaxCode)
    {
      const bool code_is_coherent = (code & 1U) != 0U;
      if (code_is_coherent != coherent)
      {
        continue;
      }
    }
    return static_cast<std::uint8_t>(code);
  }
  return kPhyRateInvalid;
}

// CCSDS 211.0-B-6 §B1.2.6 / §B1.4.6 / §B1.7.10: decode 4-bit Data Rate field to b/s.
std::uint32_t decodePhyDataRateBps(std::uint8_t rate_code, bool extended_table) noexcept
{
  if (rate_code >= kDefaultPhyRatesBps.size())
  {
    return 0U;
  }
  return extended_table ? kExtendedPhyRatesBps[rate_code] : kDefaultPhyRatesBps[rate_code];
}

// CCSDS 211.0-B-6 §B1.2.6.1 NOTE / §B1.4.6.1 NOTE: validate modulation pairing.
bool phyDataRateMatchesModulation(std::uint8_t rate_code, std::uint8_t modulation,
                                  bool extended_table) noexcept
{
  if (modulation > kPhyModNonCoherent ||
      decodePhyDataRateBps(rate_code, extended_table) == 0U)
  {
    return false;
  }
  if (!extended_table && rate_code <= kDefaultModPairedMaxCode)
  {
    const bool code_is_coherent = (rate_code & 1U) != 0U;
    const bool mod_is_coherent = (modulation == kPhyModCoherent);
    return code_is_coherent == mod_is_coherent;
  }
  return true;
}

// CCSDS 211.0-B-6 §B1.2.6.4 / §B1.7.11: information data rate -> coded symbol rate R_cs.
std::uint32_t phyCodedSymbolRate(std::uint32_t data_rate_bps, std::uint8_t encoding) noexcept
{
  if (!isValidPowerOfTwoRate(data_rate_bps, kMinBookSymbolRate, kMaxBookDataRateBps))
  {
    return 0U;
  }
  if (encoding == kPhyEncodingBypass)
  {
    return data_rate_bps;
  }
  if (encoding == kPhyEncodingConv)
  {
    return data_rate_bps * 2U;
  }
  return 0U;
}

// CCSDS 211.0-B-6 §B1.2.6.4 / §B1.7.11 & 211.1-B-4 §3.3.6.1: R_cs -> information rate R_d.
std::uint32_t phyDataRateFromCodedSymbolRate(std::uint32_t coded_symbol_rate,
                                             std::uint8_t encoding) noexcept
{
  if (!isValidPowerOfTwoRate(coded_symbol_rate, kMinBookSymbolRate, kMaxBookSymbolRate))
  {
    return 0U;
  }
  if (encoding == kPhyEncodingBypass)
  {
    return (coded_symbol_rate <= kMaxBookDataRateBps) ? coded_symbol_rate : 0U;
  }
  if (encoding == kPhyEncodingConv)
  {
    return (coded_symbol_rate >= (2U * kMinBookSymbolRate)) ? (coded_symbol_rate / 2U) : 0U;
  }
  if (encoding == kPhyEncodingLdpc)
  {
    if (coded_symbol_rate < (2U * kMinBookSymbolRate))
    {
      return 0U;
    }
    return static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(coded_symbol_rate) * kLdpcInfoBits) /
        kLdpcCodedBitsWithCsm);
  }
  return 0U;
}

}  // namespace starcom::ccsds
