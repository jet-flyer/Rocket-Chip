// Proximity-1 Supervisory Protocol Data Units (SPDUs) and Annex B1 directives.
// No state.
// Book: CCSDS 211.0-B-6 section 3.2.4 and Annex B1.

#ifndef STARCOM_CCSDS_SPDU_H_
#define STARCOM_CCSDS_SPDU_H_

#include "starcom/ccsds/types.h"
#include "starcom/result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// Annex B directives: the 16-bit protocol objects inside a Type 1 SPDU data
// field (3.2.4.4.2, B1.1.2). 1.5.3: bit 0 is the first bit sent and, in a
// value, the most significant bit. So octet[0] holds book bits 0-7 and
// octet[1] bits 8-15, bit k of an octet at 0x80 >> k; a field of several bits
// holds its value MSB first; the Directive Type (bits 13-15) is the low three
// bits of octet[1]. The same numbering as encodeSetVr, encodePlcw and the
// SPDU header.
inline constexpr std::uint8_t kSetTxDirectiveType = 0x00;
inline constexpr std::uint8_t kSetControlDirectiveType = 0x01;
inline constexpr std::uint8_t kSetRxDirectiveType = 0x02;
inline constexpr std::uint8_t kSetVrDirectiveType = 0x03;  // Annex B1.5: type 011
inline constexpr std::uint8_t kSetPlExtDirectiveType = 0x06;
inline constexpr std::uint8_t kPhyEncodingLdpc = 0x00U;    // Annex B1.2.4/B1.4.4 '00'
inline constexpr std::uint8_t kPhyEncodingConv = 0x01U;    // Annex B1.2.4/B1.4.4 '01'
inline constexpr std::uint8_t kPhyEncodingBypass = 0x02;   // Annex B '10'
inline constexpr std::uint8_t kPhyEncodingConcat = 0x03U;  // Annex B1.2.4/B1.4.4 '11'
inline constexpr std::uint8_t kPhyModCoherent = 0x00U;     // Annex B1.2.5/B1.4.5 '0'
inline constexpr std::uint8_t kPhyModNonCoherent = 0x01U;  // Annex B1.2.5/B1.4.5 '1'
inline constexpr std::uint8_t kPhyRateInvalid = 0xFFU;
inline constexpr std::uint8_t kPhyModeProximity1 = 0x01;

// CCSDS 211.0-B-6 B1.1.2: each directive is 16 bits. B1.2.1: bit 15 is the
// least significant bit, bit 0 the most significant (1.5.3).
inline constexpr std::uint32_t kDirectiveBits = 16U;

// CCSDS 211.0-B-6 3.2.4. Every SPDU names its own format in book bit 0 (the
// first bit sent, 0x80 of its first octet): the SPDU Format ID.
// - '1' (3.2.4.2.1, 3.2.4.3.1, table 3-5): a 16-bit fixed-length SPDU. Bit 1
//   is the SPDU Type Identifier: '0' = PLCW (Type F1), '1' = reserved (F2).
// - '0' (3.2.4.2.2, 3.2.4.4.1, table 3-6): a variable-length SPDU. Its header
//   is one octet: bit 0 Format ID, bits 1-3 SPDU Type Identifier ('000' =
//   Type 1, directives and reports), bits 4-7 Data Field Length, the number
//   of octets in the data field (0-15, not length minus one). The data field
//   follows the header.
// 3.2.4.4.2 and B1.1.2: a Type 1 data field holds zero to seven 16-bit
// directives or reports, concatenated.
inline constexpr std::uint8_t kSpduFormatIdBit = 0x80U;     // book bit 0
inline constexpr std::uint8_t kSpduFixedTypeIdBit = 0x40U;  // book bit 1 (fixed)
inline constexpr std::uint8_t kSpduVarTypeShift = 4U;       // book bits 1-3 (variable)
inline constexpr std::uint8_t kSpduVarTypeMask = 0x07U;
inline constexpr std::uint8_t kSpduVarLengthMask = 0x0FU;   // book bits 4-7 (variable)
inline constexpr std::uint8_t kSpduType1 = 0x00U;           // '000'
inline constexpr std::uint8_t kSpduType2 = 0x01U;           // '001' (3.2.4.4.3 Time Distribution)
inline constexpr std::size_t kSpduFixedOctets = 2U;
inline constexpr std::size_t kSpduObjectOctets = 2U;        // one directive or report
inline constexpr std::size_t kType1MaxDataOctets = 14U;     // seven 16-bit objects
inline constexpr std::size_t kType2TimeDistDataOctets = 15U;
inline constexpr std::size_t kType2TimeDistWireOctets = 16U;
inline constexpr std::uint8_t kTimeDistHeaderOctet = 0x1FU;  // '0' + '001' + len=15
inline constexpr std::uint64_t kCuc53CoarseMask = 0xFFFFFFFFFFULL;
inline constexpr std::uint32_t kCuc53FineMask = 0xFFFFFFU;

// CCSDS 211.0-B-6 B1.5.2. Directive Type is 3 bits. B1.5.3 spare bits are zero.
inline constexpr std::uint32_t kSpduTypeMask = 0x07U;
inline constexpr std::uint32_t kSetVrSpareMask = 0xF8U;

// CCSDS 211.0-B-6 figure B-1. Directive Type occupies bits 13, 14, and 15;
// bit 13 is its most significant bit (1.5.3). Width: kSpduTypeMask.
inline constexpr std::uint32_t kDirTypeMsb = 13U;

// CCSDS 211.0-B-6 figure B-1 and B1.2. SET TRANSMITTER / SET RECEIVER.
// A *Shift or *Bit name is the field's first book bit (its MSB); a *Mask
// name is the field's width.
inline constexpr std::uint32_t kPhyModeMask = 0x07U;
inline constexpr std::uint32_t kPhyRateMask = 0x0FU;
inline constexpr std::uint32_t kPhyModBit = 7U;
inline constexpr std::uint32_t kPhyFreqMask = 0x07U;
inline constexpr std::uint32_t kPhyFreqShift = 10U;

// CCSDS 211.0-B-6 figure B-1. SET CONTROL PARAMETERS.
inline constexpr std::uint32_t kCtrlTimeMask = 0x3FU;
inline constexpr std::uint32_t kCtrlDuplexMask = 0x07U;
inline constexpr std::uint32_t kCtrlDuplexShift = 6U;
inline constexpr std::uint32_t kCtrlRnmdBit = 11U;
inline constexpr std::uint32_t kCtrlPassBit = 12U;

// CCSDS 211.0-B-6 figure B-1. SET PL EXTENSIONS.
inline constexpr std::uint32_t kPlExtDataShift = 5U;
inline constexpr std::uint32_t kPlExtModeShift = 7U;
inline constexpr std::uint32_t kPlExtScramShift = 9U;
inline constexpr std::uint32_t kPlExtDiffBit = 11U;
inline constexpr std::uint32_t kPlExtRsBit = 12U;

// Local extraction buffer capacity for directives in one P-frame data field
// (four times a 4-directive hail frame).
inline constexpr std::size_t kMaxFrameDirectives = 16U;

// One SPDU read from a P-frame data field.
enum class SpduKind : std::uint8_t
{
  plcw,            // fixed, Type Identifier '0' (Type F1)
  fixed_reserved,  // fixed, Type Identifier '1' (Type F2, reserved)
  type1,           // variable, '000': directives and reports
  type2,           // variable, '001': TIME DISTRIBUTION
  variable_other,  // variable, Type 3 to Type 8
};

// CCSDS 211.0-B-6 §B2.2.2 TIME DISTRIBUTION Directive Type.
enum class TimeDistType : std::uint8_t
{
  null_dist = 0x00U,
  time_transfer = 0x01U,
};

// CCSDS 211.0-B-6 §3.2.4.4.3 / §B2 TIME DISTRIBUTION SPDU data field (15 octets).
struct TimeDistSpdu
{
  TimeDistType type = TimeDistType::null_dist;
  std::uint64_t clock_coarse_s = 0ULL;  // B2.3: 5 octets (low 40 bits)
  std::uint32_t clock_fine = 0U;        // B2.3: 3 octets (low 24 bits)
  std::uint8_t send_delay_coarse_s = 0U;  // B2.4: 1 octet
  std::uint16_t send_delay_fine = 0U;     // B2.4: 2 octets
  std::uint8_t owlt_coarse_s = 0U;        // B2.5: 1 octet
  std::uint16_t owlt_fine = 0U;           // B2.5: 2 octets
};

struct SpduView
{
  SpduKind kind = SpduKind::plcw;
  // Fixed: both octets of the SPDU. Variable: the data field, header removed.
  std::span<const std::byte> body{};
};

struct SpduDirectives
{
  std::array<std::span<const std::byte>, kMaxFrameDirectives> d{};
  std::size_t n = 0;
};

struct MacPhyParams
{
  std::uint8_t mode = kPhyModeProximity1;  // bits 0-2; 001 = Prox-1
  std::uint8_t data_rate = 0;              // bits 3-6; 211.1 kb/s table, not LoRa
  std::uint8_t modulation = 1;             // bit 7; 1 = non-coherent PSK
  std::uint8_t encoding = kPhyEncodingBypass;  // bits 8-9
  std::uint8_t frequency = 0;              // bits 10-12; 211.1 Ch0-7, not enacted
};

struct MacControlParams
{
  std::uint8_t time_sample = 0;  // bits 0-5
  std::uint8_t duplex = 0;       // bits 6-8; 0 = no change, 2 = half
  bool rnmd = false;             // bit 11
  bool pass = false;             // bit 12 Token = Transmit
};

struct MacPlExt
{
  bool direction = false;        // bit 0
  bool freq_table = false;       // bit 1
  bool rate_table = false;       // bit 2
  std::uint8_t carrier_mod = 0;  // bits 3-4
  std::uint8_t data_mod = 0;     // bits 5-6
  std::uint8_t mode_select = 0;  // bits 7-8
  std::uint8_t scrambler = 0;    // bits 9-10
  bool diff_mark = false;        // bit 11
  bool rs_code = false;          // bit 12
};

// Hail / COMM_CHANGE working set. LoRa SF/BW live in PL EXTENSIONS at the
// consumer; this library only stores the 16-bit SPDUs.
struct MacCommValue
{
  MacPhyParams tx{};
  MacPhyParams rx{};
  MacPlExt pl_tx{};
  MacPlExt pl_rx{};
  bool has_pl_tx = false;
  bool has_pl_rx = false;
};

[[nodiscard]] Result<std::size_t> encodeSetVr(std::span<std::byte> out, std::uint8_t seq_ctrl_fsn,
                                              Pcid pcid) noexcept;
[[nodiscard]] Result<std::uint8_t> decodeSetVr(std::span<const std::byte> octets, Pcid* pcid_out) noexcept;
[[nodiscard]] Result<std::size_t> encodeSetPhy(std::span<std::byte> out, MacPhyParams const& p,
                                               bool transmitter) noexcept;
[[nodiscard]] Result<MacPhyParams> decodeSetPhy(std::span<const std::byte> octets,
                                                bool* transmitter_out) noexcept;
[[nodiscard]] Result<std::size_t> encodeSetControl(std::span<std::byte> out,
                                                   MacControlParams const& p) noexcept;
[[nodiscard]] Result<MacControlParams> decodeSetControl(std::span<const std::byte> octets) noexcept;
[[nodiscard]] Result<std::size_t> encodeSetPlExt(std::span<std::byte> out, MacPlExt const& p) noexcept;
[[nodiscard]] Result<MacPlExt> decodeSetPlExt(std::span<const std::byte> octets) noexcept;
std::uint8_t spduDirectiveType(std::span<const std::byte> octets) noexcept;

// 3.2.4: reads the SPDU that starts at data[pos] by its Format ID and moves pos
// past it. Error::truncated if the SPDU runs past the end of data.
[[nodiscard]] Result<SpduView> nextSpdu(std::span<const std::byte> data, std::size_t& pos) noexcept;

// 3.2.4.2.2 and 3.2.4.4.2: puts 16-bit directives behind Type 1 headers, seven
// at most in each SPDU. Returns the octets written (0 for no directives).
[[nodiscard]] Result<std::size_t> encodeType1Spdus(std::span<std::byte> out,
                                                   std::span<const std::byte> directives) noexcept;

// 3.2.4 / B1.1.2: collects the 16-bit directive spans from all Type 1 SPDUs
// in a P-frame data field, stopping if a truncated SPDU is reached.
[[nodiscard]] SpduDirectives extractType1Directives(std::span<const std::byte> data) noexcept;

// True for MAC control/PHY directives (SET TX, SET RX, SET CONTROL, SET PL EXT).
[[nodiscard]] bool isMacDirectiveType(std::uint8_t type) noexcept;

// CCSDS 211.0-B-6 §3.2.4.4.3 / §B2: encode/decode Type 2 TIME DISTRIBUTION SPDU.
// encodeType2TimeDistSpdu writes 16 octets (header 0x1F + 15 data octets).
// decodeType2TimeDistBody accepts the 15-octet SpduView::body.
// decodeType2TimeDistSpdu accepts a full 16-octet wire SPDU or 15-octet body.
[[nodiscard]] Result<std::size_t> encodeType2TimeDistSpdu(std::span<std::byte> out,
                                                          TimeDistSpdu const& td) noexcept;
[[nodiscard]] Result<TimeDistSpdu> decodeType2TimeDistBody(
    std::span<const std::byte> body) noexcept;
[[nodiscard]] Result<TimeDistSpdu> decodeType2TimeDistSpdu(
    std::span<const std::byte> data) noexcept;

// CCSDS 211.0-B-6 §B1.2.6 / §B1.4.6 / §B1.7.10: encode data rate (b/s prior to encoding)
// to 4-bit directive Data Rate field. Returns kPhyRateInvalid when unsupported.
[[nodiscard]] std::uint8_t encodePhyDataRate(std::uint32_t rate_bps,
                                             bool coherent = false,
                                             bool extended_table = false) noexcept;

// CCSDS 211.0-B-6 §B1.2.6 / §B1.4.6 / §B1.7.10: decode 4-bit directive Data Rate field
// to b/s (0 = Reserved).
[[nodiscard]] std::uint32_t decodePhyDataRateBps(std::uint8_t rate_code,
                                                 bool extended_table = false) noexcept;

// CCSDS 211.0-B-6 §B1.2.6.1 NOTE / §B1.4.6.1 NOTE: validate rate_code against
// modulation bit (0 = Coherent, 1 = Non-coherent) and reserved codes.
[[nodiscard]] bool phyDataRateMatchesModulation(std::uint8_t rate_code,
                                                std::uint8_t modulation,
                                                bool extended_table = false) noexcept;

// CCSDS 211.0-B-6 §B1.2.6.4 / §B1.7.11: map valid Proximity-1 information data rate (b/s)
// and encoding option to coded channel symbol rate R_cs (0 when unsupported/N/A).
[[nodiscard]] std::uint32_t phyCodedSymbolRate(std::uint32_t data_rate_bps,
                                               std::uint8_t encoding) noexcept;

// CCSDS 211.0-B-6 §B1.2.6.4 / §B1.7.11 & 211.1-B-4 §3.3.6.1: map valid channel symbol
// rate R_cs (sym/s) and encoding option to information data rate R_d (0 when N/A).
[[nodiscard]] std::uint32_t phyDataRateFromCodedSymbolRate(std::uint32_t coded_symbol_rate,
                                                          std::uint8_t encoding) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_SPDU_H_
