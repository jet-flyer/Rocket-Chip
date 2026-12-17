// Continuous C&S bitstream engine: Idle PN generation, PLTU serialization,
// bit-level ASM hunting, and ASM time-tag offset capture.
// No library global state; caller owns CsTxStream and CsRxSync.
// Book: CCSDS 211.2-B-3 sections 3.3, 3.4, 3.5, and 3.6.

#ifndef STARCOM_CCSDS_CS_STREAM_H_
#define STARCOM_CCSDS_CS_STREAM_H_

#include "starcom/ccsds/conv.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/types.h"
#include "starcom/result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// CCSDS 211.2-B-3 §3.3.2.2: 32-bit cyclic PN idle pattern.
inline constexpr std::uint32_t kCsIdlePn = 0x352EF853U;
// CCSDS 211.2-B-3 §3.2.3.2: 24-bit Attached Synchronization Marker.
inline constexpr std::uint32_t kCsAsm24 = 0xFAF320U;
inline constexpr std::size_t kCsAsmBits = 24U;
inline constexpr std::size_t kCsIdlePnBits = 32U;
inline constexpr std::size_t kCsMaxPltuBytes =
    kPltuAsmSize + kTransferFrameMax + kPltuCrcSize;  // 2055 octets
inline constexpr std::size_t kCsTxMarkCap = 8U;
inline constexpr std::size_t kCsRxRingBytes = 4096U;  // > 2055 B max PLTU for ASM+1 rewind
inline constexpr std::size_t kCsRxRingBits = kCsRxRingBytes * 8U;
inline constexpr std::uint32_t kCsDefaultAcqBits = 128U;
inline constexpr std::uint32_t kCsDefaultTailBits = 128U;
inline constexpr std::uint32_t kCsDefaultLockTimeoutBits = 20480U;

// CCSDS 211.2-B-3 §3.4.2.2: coding options supported on continuous FSK stream.
enum class CsCoding : std::uint8_t
{
  uncoded = 0U,
  conv_k7_r12 = 1U,
};

// CCSDS 211.2-B-3 §3.3.2.1: continuous transmission turn phases.
enum class CsTxPhase : std::uint8_t
{
  idle_off = 0U,
  preamble = 1U,
  acquisition = 2U,
  data = 3U,
  tail = 4U,
  done = 5U,
};

struct CsTxConfig
{
  CsCoding coding = CsCoding::uncoded;
  std::uint32_t acq_bits = kCsDefaultAcqBits;
  std::uint32_t tail_bits = kCsDefaultTailBits;
  std::uint16_t preamble_octets = 0U;  // optional raw 0x55 octets prior to Acquisition
};

// CCSDS 211.2-B-3 §3.5.6: outgoing ASM trailing-edge bit/symbol capture mark.
struct CsTxAsmMark
{
  std::uint64_t info_bit_idx = 0ULL;
  std::uint64_t channel_symbol_idx = 0ULL;
  std::uint8_t fsn = 0U;
  bool qos_expedited = false;
};

struct CsTxStream
{
  CsTxConfig cfg{};
  CsTxPhase phase = CsTxPhase::idle_off;
  ConvEnc conv{};
  std::uint32_t phase_bits_left = 0U;
  std::uint8_t pn_bit_pos = 0U;
  std::span<const std::byte> active_pltu{};
  std::size_t pltu_bit_pos = 0U;
  bool end_requested = false;
  std::uint8_t pending_sym = 0U;
  bool has_pending_sym = false;
  std::uint64_t info_bits_emitted = 0ULL;
  std::uint64_t channel_symbols_emitted = 0ULL;
  std::array<CsTxAsmMark, kCsTxMarkCap> marks{};
  std::uint8_t mark_head = 0U;
  std::uint8_t mark_count = 0U;
};

void csTxStart(CsTxStream& s, CsTxConfig const& cfg) noexcept;
[[nodiscard]] Result<std::size_t> csTxQueuePltu(CsTxStream& s,
                                                std::span<const std::byte> pltu) noexcept;
[[nodiscard]] bool csTxPltuInProgress(CsTxStream const& s) noexcept;
void csTxEndData(CsTxStream& s) noexcept;
[[nodiscard]] std::size_t csTxPull(CsTxStream& s, std::span<std::byte> out) noexcept;
[[nodiscard]] bool csTxPollAsmMark(CsTxStream& s, CsTxAsmMark& out) noexcept;

struct CsRxConfig
{
  CsCoding coding = CsCoding::uncoded;
  std::uint16_t max_frame_length = 0U;  // 0 -> kTransferFrameMax (2048)
  std::uint16_t uslp_truncated_len = 0U;
  bool allow_uslp = false;
  bool allow_1bit_asm_when_locked = true;
  std::uint32_t lock_timeout_bits = kCsDefaultLockTimeoutBits;
};

struct CsRxFrame
{
  std::span<const std::byte> frame{};
  std::uint64_t decoded_asm_bit23_idx = 0ULL;
  std::uint64_t channel_asm_bit23_idx = 0ULL;
  std::uint8_t asm_bit_errors = 0U;
  std::uint8_t bit_phase = 0U;
};

struct CsRxStats
{
  std::uint32_t idle_pn_hits = 0U;
  std::uint32_t asm_hits = 0U;
  std::uint32_t frames_ok = 0U;
  std::uint32_t bad_tfvn_count = 0U;
  std::uint32_t bad_length_count = 0U;
  std::uint32_t bad_crc_count = 0U;
};

struct CsRxStepResult
{
  std::size_t bytes_consumed = 0U;
  bool has_frame = false;
  bool buffer_too_small = false;
  CsRxFrame frame{};
};

// Large state struct (~5.5 KiB): initialize via csRxInit on static/BSS storage,
// never allocate as a stack temporary inside flight AOs (4 KiB stack).
struct CsRxSync
{
  CsRxConfig cfg{};
  ConvDec conv{};
  std::array<std::byte, kCsRxRingBytes> ring{};
  std::uint64_t write_bit = 0ULL;
  std::uint64_t scan_bit = 0ULL;
  std::uint64_t channel_symbols_in = 0ULL;
  std::uint64_t last_decoded_write_bit = 0ULL;
  std::uint64_t last_decoded_chan_sym = 0ULL;
  bool has_decoded_sym = false;
  bool carrier_present = true;
  bool stream_locked = false;
  std::uint32_t bits_since_lock = 0U;
  std::uint32_t scan_win = 0U;
  bool scan_win_valid = false;
  CsRxStats stats{};
};

void csRxInit(CsRxSync& r, CsRxConfig const& cfg) noexcept;
void csRxReset(CsRxSync& r) noexcept;
void csRxSetCarrierPresent(CsRxSync& r, bool present) noexcept;
[[nodiscard]] bool csRxStreamLocked(CsRxSync const& r) noexcept;
[[nodiscard]] CsRxStepResult csRxStep(CsRxSync& r,
                                    std::span<const std::byte> channel_octets,
                                    std::span<std::byte> frame_out) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_CS_STREAM_H_
