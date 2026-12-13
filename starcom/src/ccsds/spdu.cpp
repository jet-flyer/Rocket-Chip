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
  return SpduView{type == kSpduType1 ? SpduKind::type1 : SpduKind::variable_other,
                  rest.subspan(1U, len)};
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

}  // namespace starcom::ccsds
