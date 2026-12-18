// LDPC (2048, 1024) encoder: one block, or a stream with a sync marker before each block.
// No state.
// Book: CCSDS 131.0-B-6 section 8.4. CCSDS 211.2-B-3 sections 3.4.4 and 3.4.5.

#ifndef STARCOM_CCSDS_LDPC_H_
#define STARCOM_CCSDS_LDPC_H_

#include "starcom/result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// 211.2 3.4.4-3.4.5 -> 131.0-B-6 8.4, rate 1/2 (n=2048, k=1024). Encode only.
// CSM is not randomized. Decode is not this increment (GCS/Pi).

inline constexpr std::size_t kLdpcMessageOctets = 128;
inline constexpr std::size_t kLdpcCodewordOctets = 256;
inline constexpr std::size_t kLdpcCsmOctets = 8;
inline constexpr std::size_t kLdpcCodedOctets = kLdpcCsmOctets + kLdpcCodewordOctets;
inline constexpr std::size_t kLdpcSubmatrixM = 512;
inline constexpr std::size_t kLdpcVarNodes = 2560;
inline constexpr std::size_t kLdpcCheckNodes = 1536;
inline constexpr std::size_t kLdpcEdges = 7680;
inline constexpr std::uint8_t kLdpcDefaultMaxIters = 20;
inline constexpr std::uint8_t kLdpcDefaultCsmMaxErrors = 6;

// 211.2 section 3.4.4. Not randomized.
inline constexpr std::array<std::byte, kLdpcCsmOctets> kLdpcCsm{
    std::byte{0x03}, std::byte{0x47}, std::byte{0x76}, std::byte{0xC7},
    std::byte{0x27}, std::byte{0x28}, std::byte{0x95}, std::byte{0xB0}};

struct LdpcDecodeWork
{
  std::array<std::int8_t, kLdpcVarNodes> v_llr{};
  std::array<std::int8_t, kLdpcEdges> c2v{};
};

struct LdpcDecodeStats
{
  std::uint8_t iterations = 0U;
  bool converged = false;
};

struct LdpcCsmSync
{
  std::uint64_t shift_reg = 0ULL;
  std::uint8_t shift_bits = 0U;
  bool collecting = false;
  std::uint16_t cw_bits = 0U;
  std::uint8_t max_csm_errors = kLdpcDefaultCsmMaxErrors;
  std::uint8_t pending_byte = 0U;
  std::uint8_t pending_bits = 0U;
  std::array<std::byte, kLdpcCodewordOctets> cw_buf{};
  std::uint32_t blocks_decoded = 0U;
  std::uint32_t blocks_failed = 0U;
  std::uint32_t csm_locks = 0U;
  std::uint32_t total_iterations = 0U;
};

struct LdpcCsmStepResult
{
  std::size_t bytes_consumed = 0U;
  bool has_block = false;
  bool converged = false;
  std::uint8_t iterations = 0U;
};

// XOR the 256-octet codeword with the 211.2 section 3.4.5 PN (not the CSM).
[[nodiscard]] Result<std::size_t> ldpcRandomize(std::span<std::byte> codeword) noexcept;

// Systematic randomized codeword (256 octets). No CSM.
[[nodiscard]] Result<std::size_t> ldpcEncodeBlock(std::span<std::byte> out,
                                      std::span<const std::byte> message) noexcept;

// Partition bitstream into 128-octet messages. Each block emits CSM + codeword
// with no fill between them. Length not a multiple of 128 -> truncated
// (Idle/fill is the caller's job).
[[nodiscard]] Result<std::size_t> ldpcEncodeStream(std::span<std::byte> out,
                                       std::span<const std::byte> bitstream) noexcept;

// Decode one randomized (2048, 1024) LDPC block (caller-supplied workspace, zero heap).
[[nodiscard]] Result<std::size_t> ldpcDecodeBlock(
    std::span<std::byte> message_out,
    std::span<const std::byte> randomized_codeword,
    LdpcDecodeWork& work,
    std::uint8_t max_iters = kLdpcDefaultMaxIters,
    LdpcDecodeStats* stats_out = nullptr) noexcept;

// Initialize or reset 64-bit CSM bit-stream synchronizer for LDPC(2048,1024).
void ldpcCsmSyncInit(LdpcCsmSync& s,
                     std::uint8_t max_csm_errors = kLdpcDefaultCsmMaxErrors) noexcept;
void ldpcCsmSyncReset(LdpcCsmSync& s) noexcept;

// Scan incoming stream for 64-bit CSM at any bit phase and decode complete blocks.
LdpcCsmStepResult ldpcCsmSyncStep(
    LdpcCsmSync& s,
    std::span<const std::byte> in_bytes,
    std::span<std::byte> msg_out,
    LdpcDecodeWork& work,
    std::uint8_t max_iters = kLdpcDefaultMaxIters) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_LDPC_H_
