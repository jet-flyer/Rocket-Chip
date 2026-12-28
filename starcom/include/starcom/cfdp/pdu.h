// CCSDS 727.0-B-5 (Issue 5, Jul 2020) CFDP PDU wire codecs.
// Zero heap, sans-I/O, no Pico SDK dependencies.
// Book: CCSDS 727.0-B-5 sections 5.1, 5.2, 5.3, 5.4 (Tables 5-1..5-17).

#ifndef STARCOM_CFDP_PDU_H_
#define STARCOM_CFDP_PDU_H_

#include "starcom/cfdp/checksum.h"
#include <tl/expected.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace starcom::cfdp
{

inline constexpr std::uint8_t kCfdpVersionIssue5 = 1U;  // Table 5-1: binary 001
inline constexpr std::size_t kFixedHeaderBytes = 4U;
inline constexpr std::size_t kPduCrcBytes = 2U;
inline constexpr std::size_t kMaxFileNameBytes = 64U;
inline constexpr std::size_t kMaxNakSegments = 16U;
inline constexpr std::uint8_t kMetadataClosureMask = 0x40U;  // Table 5-9 bit 6 (NOT 0x80)
inline constexpr std::uint8_t kTlvFilestoreRequest = 0x00U;  // Table 5-15/5-16
inline constexpr std::uint8_t kTlvFilestoreResponse = 0x01U; // Table 5-17/5-18
inline constexpr std::uint8_t kAckSubtypeOther = 0x00U;      // Table 5-8: 0000 for EOF
inline constexpr std::uint8_t kAckSubtypeFinished = 0x01U;   // Table 5-8: 0001 for Finished

enum class CfdpError : std::uint8_t
{
  kTruncated = 0U,
  kBadVersion,
  kBadLength,
  kBadCrc,
  kBufferTooSmall,
  kUnsupportedLargeFile,
  kBadDirective,
  kBadIdLength,
  kInvalidField,
};

template <typename T>
using CfdpResult = tl::expected<T, CfdpError>;

enum class PduType : std::uint8_t
{
  kFileDirective = 0U,
  kFileData = 1U,
};

enum class Direction : std::uint8_t
{
  kTowardReceiver = 0U,
  kTowardSender = 1U,
};

enum class TransmissionMode : std::uint8_t
{
  kAcknowledged = 0U,    // Class 2 (Phase 8 RF)
  kUnacknowledged = 1U,  // Class 1 (Phase 6 USB)
};

enum class DirectiveCode : std::uint8_t
{
  kEof = 0x04U,
  kFinished = 0x05U,
  kAck = 0x06U,
  kMetadata = 0x07U,
  kNak = 0x08U,
};

enum class ConditionCode : std::uint8_t
{
  kNoError = 0x0U,
  kPositiveAckLimit = 0x1U,
  kKeepAliveLimit = 0x2U,
  kInvalidTransmissionMode = 0x3U,
  kFilestoreRejection = 0x4U,
  kFileChecksumFailure = 0x5U,
  kFileSizeError = 0x6U,
  kNakLimit = 0x7U,
  kInactivityDetected = 0x8U,
  kInvalidFileStructure = 0x9U,
  kCheckLimitReached = 0xAU,
  kUnsupportedChecksumType = 0xBU,
  kSuspendRequest = 0xEU,
  kCancelRequest = 0xFU,
};

enum class FileStatus : std::uint8_t
{
  kDiscardedDeliberately = 0U,
  kDiscardedFilestoreRejection = 1U,
  kRetainedSuccessfully = 2U,
  kUnreported = 3U,
};

// CCSDS 727.0-B-5 §5.2.4 Transaction Status parameter (2 bits).
enum class TransactionStatus : std::uint8_t
{
  kUndefined = 0U,
  kActive = 1U,
  kTerminated = 2U,
  kUnrecognized = 3U,
};

enum class FilestoreAction : std::uint8_t
{
  kCreateFile = 0x00U,
  kDeleteFile = 0x01U,
  kRenameFile = 0x02U,
  kAppendFile = 0x03U,
  kReplaceFile = 0x04U,
  kCreateDir = 0x05U,
  kRemoveDir = 0x06U,
  kDenyFile = 0x07U,
  kDenyDir = 0x08U,
};

// Fixed-capacity ASCII path/file name (zero heap).
struct FixedName
{
  std::array<char, kMaxFileNameBytes> chars{};
  std::uint8_t len = 0U;

  void assign(std::string_view sv) noexcept;
  [[nodiscard]] std::string_view view() const noexcept
  {
    return std::string_view(chars.data(), len);
  }
};

// CCSDS 727.0-B-5 Table 5-1 PDU Header (fixed 4 B + variable IDs).
struct PduHeader
{
  PduType pdu_type = PduType::kFileDirective;
  Direction direction = Direction::kTowardReceiver;
  TransmissionMode tx_mode = TransmissionMode::kUnacknowledged;
  bool crc_flag = true;
  bool large_file = false;
  bool seg_ctrl = false;
  bool seg_meta = false;
  std::uint8_t entity_id_len = 2U;  // 1..8 bytes
  std::uint8_t seq_num_len = 2U;    // 1..8 bytes
  std::uint64_t src_entity_id = 0U;
  std::uint64_t tx_seq_num = 0U;
  std::uint64_t dst_entity_id = 0U;
};

struct DecodedPdu
{
  PduHeader header{};
  std::span<const std::byte> data_field{};  // Excluding trailing 2 B CRC if crc_flag=1
  std::size_t total_wire_bytes = 0U;
};

// Table 5-9 Metadata PDU (+ optional Table 5-16 Filestore Request TLV).
struct MetadataPdu
{
  bool closure_requested = true;
  ChecksumType checksum_type = ChecksumType::kModular;
  std::uint32_t file_size = 0U;
  FixedName src_name{};
  FixedName dst_name{};
  bool has_filestore_req = false;
  FilestoreAction filestore_action = FilestoreAction::kDeleteFile;
  FixedName filestore_name{};
};

// Table 5-14 File Data PDU (small file, 32-bit offset).
struct FileDataPdu
{
  std::uint32_t offset = 0U;
  std::span<const std::byte> data{};
};

// Table 5-6 EOF PDU (small file, 32-bit size; Condition Code Table 5-5).
struct EofPdu
{
  ConditionCode condition = ConditionCode::kNoError;
  std::uint32_t checksum = 0U;
  std::uint32_t file_size = 0U;
};

// Table 5-7 Finished PDU (+ optional Table 5-17/5-18 Filestore Response TLV).
struct FinishedPdu
{
  ConditionCode condition = ConditionCode::kNoError;
  bool data_complete = true;  // Table 5-7 bit 2: 0 = complete, 1 = incomplete
  FileStatus file_status = FileStatus::kRetainedSuccessfully;
  bool has_filestore_resp = false;
  FilestoreAction filestore_action = FilestoreAction::kDeleteFile;
  std::uint8_t filestore_status = 0U;
};

// Table 5-8 ACK PDU (§5.2.4). Only EOF and Finished PDUs are acknowledged.
struct AckPdu
{
  DirectiveCode acked_directive = DirectiveCode::kEof;
  std::uint8_t directive_subtype = kAckSubtypeOther;
  ConditionCode condition = ConditionCode::kNoError;
  TransactionStatus tx_status = TransactionStatus::kActive;
};

// Table 5-11 Segment Request Form (§5.2.6.2). (0, 0) requests Metadata PDU.
struct SegmentRequest
{
  std::uint32_t start_offset = 0U;
  std::uint32_t end_offset = 0U;
};

// Table 5-10 NAK PDU (§5.2.6.1, small file 32-bit offsets).
struct NakPdu
{
  std::uint32_t start_of_scope = 0U;
  std::uint32_t end_of_scope = 0U;
  std::array<SegmentRequest, kMaxNakSegments> segments{};
  std::uint8_t segment_count = 0U;
};

[[nodiscard]] std::size_t pduHeaderSize(PduHeader const& hdr) noexcept;

// Decode outer CFDP PDU header and verify mandatory CRC-16 when crc_flag is set.
[[nodiscard]] CfdpResult<DecodedPdu> decodePdu(std::span<const std::byte> wire) noexcept;

// Full PDU encoders (header + directive/data payload + optional CRC-16).
[[nodiscard]] CfdpResult<std::size_t> encodeMetadataPdu(
    std::span<std::byte> out, PduHeader hdr, MetadataPdu const& meta) noexcept;
[[nodiscard]] CfdpResult<std::size_t> encodeFileDataPdu(
    std::span<std::byte> out, PduHeader hdr, FileDataPdu const& fd) noexcept;
[[nodiscard]] CfdpResult<std::size_t> encodeEofPdu(
    std::span<std::byte> out, PduHeader hdr, EofPdu const& eof) noexcept;
[[nodiscard]] CfdpResult<std::size_t> encodeFinishedPdu(
    std::span<std::byte> out, PduHeader hdr, FinishedPdu const& fin) noexcept;
[[nodiscard]] CfdpResult<std::size_t> encodeAckPdu(
    std::span<std::byte> out, PduHeader hdr, AckPdu const& ack) noexcept;
[[nodiscard]] CfdpResult<std::size_t> encodeNakPdu(
    std::span<std::byte> out, PduHeader hdr, NakPdu const& nak) noexcept;

// Inner PDU data-field decoders (pass DecodedPdu::data_field).
[[nodiscard]] CfdpResult<MetadataPdu> decodeMetadataData(
    std::span<const std::byte> data_field) noexcept;
[[nodiscard]] CfdpResult<FileDataPdu> decodeFileData(
    std::span<const std::byte> data_field) noexcept;
[[nodiscard]] CfdpResult<EofPdu> decodeEofData(
    std::span<const std::byte> data_field) noexcept;
[[nodiscard]] CfdpResult<FinishedPdu> decodeFinishedData(
    std::span<const std::byte> data_field) noexcept;
[[nodiscard]] CfdpResult<AckPdu> decodeAckData(
    std::span<const std::byte> data_field) noexcept;
[[nodiscard]] CfdpResult<NakPdu> decodeNakData(
    std::span<const std::byte> data_field) noexcept;

}  // namespace starcom::cfdp

#endif  // STARCOM_CFDP_PDU_H_
