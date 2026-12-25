// CCSDS 727.0-B-5 CFDP file checksums and PDU CRC-16-CCITT.
// Book: CCSDS 727.0-B-5 sections 4.1.2 and 4.2.2.

#include "starcom/cfdp/checksum.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::cfdp
{
namespace
{

constexpr std::uint16_t kCrc16Init = 0xFFFFU;
constexpr std::uint16_t kCrc16Poly = 0x1021U;
constexpr std::uint16_t kCrc16Msb = 0x8000U;
constexpr std::uint32_t kShiftByte = 8U;
constexpr std::uint32_t kModLaneMask = 3U;

}  // namespace

void ModularChecksum::update(std::uint32_t file_offset,
                             std::span<const std::byte> data) noexcept
{
  // §4.2.2: conceptual 4-octet big-endian aligned words summed modulo 2^32.
  // Adding each byte shifted by 8*(3 - (offset & 3)) is associative &
  // commutative modulo 2^32, so arbitrary splits and out-of-order writes
  // produce the exact same checksum.
  for (std::size_t i = 0U; i < data.size(); ++i)
  {
    const std::uint32_t off = file_offset + static_cast<std::uint32_t>(i);
    const std::uint32_t shift = (3U - (off & kModLaneMask)) * kShiftByte;
    const std::uint32_t val = static_cast<std::uint32_t>(
        std::to_integer<std::uint8_t>(data[i]));
    sum_ += (val << shift);
  }
}

std::uint16_t crc16Ccitt(std::span<const std::byte> data) noexcept
{
  std::uint16_t crc = kCrc16Init;
  for (const std::byte b : data)
  {
    const auto u8 = std::to_integer<std::uint8_t>(b);
    crc = static_cast<std::uint16_t>(
        crc ^ (static_cast<std::uint16_t>(u8) << kShiftByte));
    for (int bit = 0; bit < 8; ++bit)
    {
      if ((crc & kCrc16Msb) != 0U)
      {
        crc = static_cast<std::uint16_t>((crc << 1U) ^ kCrc16Poly);
      }
      else
      {
        crc = static_cast<std::uint16_t>(crc << 1U);
      }
    }
  }
  return crc;
}

}  // namespace starcom::cfdp
