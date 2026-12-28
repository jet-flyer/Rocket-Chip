// CCSDS 727.0-B-5 Class 1 (Unacknowledged) + Transaction Closure (§4.6.3)
// sans-I/O Sender and Receiver state machines.
//
// Zero heap, zero vtables, stack-bounded (< 512 B frames), no Pico SDK deps.
// File payload reads/writes are pushed/pulled by caller spans so NOR flash,
// future SD cards (LogStore::read_session), and host files share one core.
// Book: CCSDS 727.0-B-5 sections 4.6.1, 4.6.2, 4.6.3.

#ifndef STARCOM_CFDP_ENTITY_H_
#define STARCOM_CFDP_ENTITY_H_

#include "starcom/cfdp/checksum.h"
#include "starcom/cfdp/pdu.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace starcom::cfdp
{

enum class SenderState : std::uint8_t
{
  kIdle = 0U,
  kSendMetadata,
  kSendFileData,
  kSendEof,
  kAwaitFinished,
  kComplete,
  kFailed,
};

struct SenderConfig
{
  std::uint64_t src_entity_id = 1U;
  std::uint64_t dst_entity_id = 2U;
  std::uint64_t tx_seq_num = 1U;
  std::uint8_t entity_id_len = 2U;
  std::uint8_t seq_num_len = 2U;
  bool crc_flag = true;             // CFDP-1S-06: mandatory PDU CRC-16
  bool closure_requested = true;    // Table 5-9 0x40 closure bit
  ChecksumType checksum_type = ChecksumType::kModular;
  std::uint32_t closure_timeout_ms = 5000U;
  bool request_delete_on_finish = false;
};

class Class1Sender
{
public:
  void reset() noexcept;

  bool begin(SenderConfig const& cfg, std::uint32_t file_size,
             std::string_view src_name, std::string_view dst_name,
             std::uint32_t now_ms) noexcept;

  [[nodiscard]] SenderState state() const noexcept { return state_; }
  [[nodiscard]] std::uint32_t nextFileOffset() const noexcept { return offset_; }
  [[nodiscard]] std::uint32_t remainingBytes() const noexcept
  {
    return (offset_ < file_size_) ? (file_size_ - offset_) : 0U;
  }
  [[nodiscard]] bool needsFileChunk() const noexcept
  {
    return (state_ == SenderState::kSendFileData) && (offset_ < file_size_);
  }

  // Emit next outbound PDU. When state() == kSendFileData, caller supplies
  // the next contiguous chunk starting at nextFileOffset() in `file_chunk`.
  // Returns encoded wire bytes (0 if nothing to send right now).
  [[nodiscard]] CfdpResult<std::size_t> pollEmit(
      std::span<std::byte> out_pdu,
      std::span<const std::byte> file_chunk,
      std::uint32_t now_ms) noexcept;

  // Feed an inbound PDU (expected: Finished PDU when closure_requested=true).
  // Returns true if the PDU matched this transaction and was consumed.
  bool onRxPdu(std::span<const std::byte> wire_pdu) noexcept;

  // Advance closure timeout timer (§4.6.3).
  void tick(std::uint32_t now_ms) noexcept;

  // True ONLY when a CRC-valid Finished PDU confirmed NoError + DataComplete +
  // RetainedSuccessfully (safe gate for auto-erase / Filestore Delete).
  [[nodiscard]] bool closureVerifiedOk() const noexcept { return closure_ok_; }
  [[nodiscard]] ConditionCode lastCondition() const noexcept { return last_cond_; }
  [[nodiscard]] std::uint32_t computedChecksum() const noexcept;

private:
  [[nodiscard]] PduHeader makeHeader() const noexcept;

  SenderConfig cfg_{};
  SenderState state_ = SenderState::kIdle;
  std::uint32_t file_size_ = 0U;
  std::uint32_t offset_ = 0U;
  FixedName src_name_{};
  FixedName dst_name_{};
  ModularChecksum checksum_{};
  std::uint32_t eof_sent_ms_ = 0U;
  bool closure_ok_ = false;
  ConditionCode last_cond_ = ConditionCode::kNoError;
};

enum class ReceiverState : std::uint8_t
{
  kIdle = 0U,
  kReceiving,
  kCheckWait,
  kEmitFinished,
  kComplete,
};

struct ReceiverConfig
{
  std::uint64_t local_entity_id = 2U;
  std::uint32_t check_timeout_ms = 2000U;  // §4.6.3 Class 1 Check timer
};

struct ReceivedChunk
{
  std::uint32_t offset = 0U;
  std::span<const std::byte> data{};
  bool has_data = false;
};

class Class1Receiver
{
public:
  void reset(ReceiverConfig const& cfg) noexcept;

  // Process one inbound CFDP PDU. If it is a File Data PDU belonging to the
  // active transaction, fills `chunk_out` with offset + slice into `wire_pdu`
  // so caller can write it to its destination buffer/file with zero copies.
  [[nodiscard]] CfdpResult<ReceivedChunk> onRxPdu(
      std::span<const std::byte> wire_pdu, std::uint32_t now_ms) noexcept;

  // Advance §4.6.3 Check timer when EOF arrived with incomplete data.
  void tick(std::uint32_t now_ms) noexcept;

  // Emit Finished PDU when closure was requested and transaction concluded.
  [[nodiscard]] CfdpResult<std::size_t> pollEmitFinished(
      std::span<std::byte> out_pdu) noexcept;

  [[nodiscard]] ReceiverState state() const noexcept { return state_; }
  [[nodiscard]] bool finishedPending() const noexcept
  {
    return state_ == ReceiverState::kEmitFinished;
  }
  [[nodiscard]] ConditionCode condition() const noexcept { return cond_; }
  [[nodiscard]] bool dataComplete() const noexcept { return data_complete_; }
  [[nodiscard]] std::uint32_t receivedBytes() const noexcept { return bytes_rx_; }
  [[nodiscard]] std::uint32_t expectedFileSize() const noexcept { return expected_size_; }
  [[nodiscard]] MetadataPdu const& metadata() const noexcept { return meta_; }

private:
  void evaluateCompletion(std::uint32_t now_ms) noexcept;

  ReceiverConfig cfg_{};
  ReceiverState state_ = ReceiverState::kIdle;
  PduHeader tx_hdr_{};
  MetadataPdu meta_{};
  bool have_metadata_ = false;
  bool have_eof_ = false;
  EofPdu eof_{};
  ModularChecksum checksum_{};
  std::uint32_t expected_size_ = 0U;
  std::uint32_t bytes_rx_ = 0U;
  std::uint32_t check_start_ms_ = 0U;
  ConditionCode cond_ = ConditionCode::kNoError;
  bool data_complete_ = false;
  FileStatus file_status_ = FileStatus::kUnreported;
};

// ============================================================================
// Class 2 (Acknowledged Mode) — CCSDS 727.0-B-5 §4.6.4, §4.7, §4.10
// ============================================================================

inline constexpr std::size_t kMaxReceivedExtents = 32U;

enum class Class2SenderState : std::uint8_t
{
  kIdle = 0U,
  kSendMetadata,
  kSendFileData,
  kSendEof,
  kAwaitEofAck,
  kAwaitFinished,
  kSendFinishedAck,
  kComplete,
  kFailed,
};

struct Class2SenderConfig
{
  std::uint64_t src_entity_id = 1U;
  std::uint64_t dst_entity_id = 2U;
  std::uint64_t tx_seq_num = 1U;
  std::uint8_t entity_id_len = 2U;
  std::uint8_t seq_num_len = 2U;
  bool crc_flag = true;
  ChecksumType checksum_type = ChecksumType::kModular;
  bool request_delete_on_finish = false;
  std::uint32_t ack_timeout_ms = 2000U;         // §4.7.1 Positive ACK timer
  std::uint8_t ack_limit = 5U;                  // §4.7.1 Positive ACK retry limit
  std::uint32_t inactivity_timeout_ms = 15000U; // §4.10.1 Transaction inactivity
};

class Class2Sender
{
public:
  void reset() noexcept;

  bool begin(Class2SenderConfig const& cfg, std::uint32_t file_size,
             std::string_view src_name, std::string_view dst_name,
             std::uint32_t now_ms) noexcept;

  [[nodiscard]] Class2SenderState state() const noexcept { return state_; }
  [[nodiscard]] bool active() const noexcept
  {
    return (state_ != Class2SenderState::kIdle) &&
           (state_ != Class2SenderState::kComplete) &&
           (state_ != Class2SenderState::kFailed);
  }

  // True when the next pollEmit() call needs file bytes at nextFileOffset().
  [[nodiscard]] bool needsFileChunk() const noexcept;
  [[nodiscard]] std::uint32_t nextFileOffset() const noexcept;
  [[nodiscard]] std::uint32_t nextChunkMaxBytes() const noexcept;
  [[nodiscard]] std::uint32_t totalFileSize() const noexcept { return file_size_; }
  [[nodiscard]] std::uint8_t pendingRetransmitCount() const noexcept { return rtx_count_; }

  // Emit next outbound PDU (Metadata, FileData/retransmit, EOF, or ACK(Finished)).
  // Returns encoded wire bytes (0 if nothing to send right now).
  [[nodiscard]] CfdpResult<std::size_t> pollEmit(
      std::span<std::byte> out_pdu,
      std::span<const std::byte> file_chunk,
      std::uint32_t now_ms) noexcept;

  // Feed inbound ACK(EOF), NAK, or Finished PDU from receiver.
  bool onRxPdu(std::span<const std::byte> wire_pdu, std::uint32_t now_ms) noexcept;

  // Advance §4.7.1 Positive ACK and §4.10.1 Inactivity timers.
  void tick(std::uint32_t now_ms) noexcept;

  // True ONLY after CRC-valid Finished(NoError, Complete, Retained) AND ACK(Finished) emitted.
  [[nodiscard]] bool closureVerifiedOk() const noexcept { return closure_ok_; }
  [[nodiscard]] ConditionCode lastCondition() const noexcept { return last_cond_; }
  [[nodiscard]] std::uint32_t computedChecksum() const noexcept;

private:
  [[nodiscard]] PduHeader makeHeader() const noexcept;
  void queueRetransmitSegment(SegmentRequest seg) noexcept;
  [[nodiscard]] CfdpResult<std::size_t> emitMetadata(std::span<std::byte> out_pdu) noexcept;
  [[nodiscard]] CfdpResult<std::size_t> emitFileChunk(
      std::span<std::byte> out_pdu, std::span<const std::byte> file_chunk,
      bool is_retransmit) noexcept;
  [[nodiscard]] CfdpResult<std::size_t> emitEof(
      std::span<std::byte> out_pdu, std::uint32_t now_ms) noexcept;
  [[nodiscard]] CfdpResult<std::size_t> emitFinishedAck(
      std::span<std::byte> out_pdu) noexcept;

  Class2SenderConfig cfg_{};
  Class2SenderState state_ = Class2SenderState::kIdle;
  std::uint32_t file_size_ = 0U;
  std::uint32_t offset_ = 0U;
  FixedName src_name_{};
  FixedName dst_name_{};
  ModularChecksum checksum_{};
  bool rtx_metadata_ = false;
  std::array<SegmentRequest, kMaxNakSegments> rtx_queue_{};
  std::uint8_t rtx_count_ = 0U;
  bool eof_resend_due_ = false;
  std::uint32_t ack_timer_ms_ = 0U;
  std::uint8_t ack_retries_ = 0U;
  std::uint32_t last_rx_ms_ = 0U;
  bool dup_fin_ack_pending_ = false;
  ConditionCode fin_cond_ = ConditionCode::kNoError;
  bool fin_ok_ = false;
  bool closure_ok_ = false;
  ConditionCode last_cond_ = ConditionCode::kNoError;
};

enum class Class2ReceiverState : std::uint8_t
{
  kIdle = 0U,
  kReceiving,
  kSendFinished,
  kAwaitFinishedAck,
  kComplete,
  kFailed,
};

struct Class2ReceiverConfig
{
  std::uint64_t local_entity_id = 2U;
  std::uint32_t nak_timeout_ms = 1500U;         // §4.6.4.3 NAK timer
  std::uint8_t nak_limit = 8U;                  // §4.6.4.3 NAK retry limit
  std::uint32_t ack_timeout_ms = 2000U;         // §4.7.1 Finished Positive ACK timer
  std::uint8_t ack_limit = 5U;                  // §4.7.1 Finished Positive ACK limit
  std::uint32_t inactivity_timeout_ms = 15000U; // §4.10.1 Transaction inactivity
};

class Class2Receiver
{
public:
  void reset(Class2ReceiverConfig const& cfg) noexcept;

  // Process one inbound Class 2 PDU (Metadata, FileData, EOF, or ACK(Finished)).
  // Deduplicates overlapping/retransmitted FileData slices before updating checksum.
  [[nodiscard]] CfdpResult<ReceivedChunk> onRxPdu(
      std::span<const std::byte> wire_pdu, std::uint32_t now_ms) noexcept;

  // Emit next pending response PDU: ACK(EOF), NAK, or Finished (and retries).
  [[nodiscard]] CfdpResult<std::size_t> pollEmit(
      std::span<std::byte> out_pdu, std::uint32_t now_ms) noexcept;

  // Advance NAK, Finished Positive ACK, and Inactivity timers.
  void tick(std::uint32_t now_ms) noexcept;

  [[nodiscard]] Class2ReceiverState state() const noexcept { return state_; }
  [[nodiscard]] ConditionCode condition() const noexcept { return cond_; }
  [[nodiscard]] bool dataComplete() const noexcept { return data_complete_; }
  [[nodiscard]] std::uint32_t expectedFileSize() const noexcept { return expected_size_; }
  [[nodiscard]] std::uint32_t receivedUniqueBytes() const noexcept;
  [[nodiscard]] bool hasAllFileData() const noexcept;
  [[nodiscard]] MetadataPdu const& metadata() const noexcept { return meta_; }

private:
  void recordExtentAndChecksum(std::uint32_t offset,
                               std::span<const std::byte> data) noexcept;
  void insertMergedExtent(std::uint32_t start, std::uint32_t end) noexcept;
  void checkCompletion(std::uint32_t now_ms) noexcept;
  [[nodiscard]] NakPdu buildNakPdu() const noexcept;
  [[nodiscard]] CfdpResult<std::size_t> emitFinished(
      std::span<std::byte> out_pdu, std::uint32_t now_ms) noexcept;

  Class2ReceiverConfig cfg_{};
  Class2ReceiverState state_ = Class2ReceiverState::kIdle;
  PduHeader tx_hdr_{};
  MetadataPdu meta_{};
  bool have_metadata_ = false;
  bool have_eof_ = false;
  EofPdu eof_{};
  ModularChecksum checksum_{};
  std::array<SegmentRequest, kMaxReceivedExtents> extents_{};
  std::uint8_t extent_count_ = 0U;
  std::uint32_t expected_size_ = 0U;
  std::uint32_t high_water_ = 0U;
  bool eof_ack_pending_ = false;
  bool nak_pending_ = false;
  bool nak_timer_active_ = false;
  std::uint32_t nak_timer_ms_ = 0U;
  std::uint8_t nak_retries_ = 0U;
  bool fin_resend_due_ = false;
  std::uint32_t ack_timer_ms_ = 0U;
  std::uint8_t ack_retries_ = 0U;
  std::uint32_t last_rx_ms_ = 0U;
  ConditionCode cond_ = ConditionCode::kNoError;
  bool data_complete_ = false;
  FileStatus file_status_ = FileStatus::kUnreported;
};

}  // namespace starcom::cfdp

#endif  // STARCOM_CFDP_ENTITY_H_
