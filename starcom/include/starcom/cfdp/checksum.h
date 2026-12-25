// CCSDS 727.0-B-5 CFDP file checksums (§4.2.2 modular, CFDP-1S-25 null)
// and PDU CRC-16-CCITT (§4.1.2 / CFDP-1S-06).
// Zero heap, sans-I/O, no Pico SDK dependencies.
// Book: CCSDS 727.0-B-5 sections 4.1.2 and 4.2.2.

#ifndef STARCOM_CFDP_CHECKSUM_H_
#define STARCOM_CFDP_CHECKSUM_H_

#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::cfdp
{

// CCSDS 727.0-B-5 / SANA CFDP Checksum Types (Table 5-9, 4-bit field).
enum class ChecksumType : std::uint8_t
{
  kModular = 0U,  // §4.2.2 32-bit modular checksum (mandatory)
  kNull = 15U,    // CFDP-1S-25 null checksum (always 0x00000000)
};

// CCSDS 727.0-B-5 §4.2.2 32-bit modular checksum.
// Supports arbitrary chunk sizes and out-of-order offsets (for Class 2 NAKs).
class ModularChecksum
{
public:
  void reset() noexcept { sum_ = 0U; }

  void update(std::uint32_t file_offset,
              std::span<const std::byte> data) noexcept;

  [[nodiscard]] std::uint32_t value() const noexcept { return sum_; }

private:
  std::uint32_t sum_ = 0U;
};

// CCSDS 727.0-B-5 §4.1.2 / CCSDS 232.0-B-3 CRC-16-CCITT:
// polynomial x^16 + x^12 + x^5 + 1 (0x1021), initial 0xFFFF, no final XOR.
[[nodiscard]] std::uint16_t crc16Ccitt(std::span<const std::byte> data) noexcept;

}  // namespace starcom::cfdp

#endif  // STARCOM_CFDP_CHECKSUM_H_
