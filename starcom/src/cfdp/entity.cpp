// CCSDS 727.0-B-5 Class 1 + Transaction Closure sans-I/O entities.
// Book: CCSDS 727.0-B-5 sections 4.6.1, 4.6.2, 4.6.3.

#include "starcom/cfdp/entity.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::cfdp
{

// ============================================================================
// Class1Sender
// ============================================================================

void Class1Sender::reset() noexcept
{
  state_ = SenderState::kIdle;
  file_size_ = 0U;
  offset_ = 0U;
  checksum_.reset();
  eof_sent_ms_ = 0U;
  closure_ok_ = false;
  last_cond_ = ConditionCode::kNoError;
}

bool Class1Sender::begin(SenderConfig const& cfg, std::uint32_t file_size,
                         std::string_view src_name, std::string_view dst_name,
                         std::uint32_t now_ms) noexcept
{
  (void)now_ms;
  if ((cfg.entity_id_len < 1U) || (cfg.entity_id_len > 8U) ||
      (cfg.seq_num_len < 1U) || (cfg.seq_num_len > 8U))
  {
    return false;
  }
  cfg_ = cfg;
  file_size_ = file_size;
  offset_ = 0U;
  src_name_.assign(src_name);
  dst_name_.assign(dst_name);
  checksum_.reset();
  eof_sent_ms_ = 0U;
  closure_ok_ = false;
  last_cond_ = ConditionCode::kNoError;
  state_ = SenderState::kSendMetadata;
  return true;
}

PduHeader Class1Sender::makeHeader() const noexcept
{
  PduHeader hdr{};
  hdr.direction = Direction::kTowardReceiver;
  hdr.tx_mode = TransmissionMode::kUnacknowledged;
  hdr.crc_flag = cfg_.crc_flag;
  hdr.large_file = false;
  hdr.entity_id_len = cfg_.entity_id_len;
  hdr.seq_num_len = cfg_.seq_num_len;
  hdr.src_entity_id = cfg_.src_entity_id;
  hdr.tx_seq_num = cfg_.tx_seq_num;
  hdr.dst_entity_id = cfg_.dst_entity_id;
  return hdr;
}

std::uint32_t Class1Sender::computedChecksum() const noexcept
{
  return (cfg_.checksum_type == ChecksumType::kNull) ? 0U : checksum_.value();
}

CfdpResult<std::size_t> Class1Sender::pollEmit(
    std::span<std::byte> out_pdu,
    std::span<const std::byte> file_chunk,
    std::uint32_t now_ms) noexcept
{
  switch (state_)
  {
  case SenderState::kSendMetadata:
  {
    MetadataPdu meta{};
    meta.closure_requested = cfg_.closure_requested;
    meta.checksum_type = cfg_.checksum_type;
    meta.file_size = file_size_;
    meta.src_name = src_name_;
    meta.dst_name = dst_name_;
    if (cfg_.request_delete_on_finish)
    {
      meta.has_filestore_req = true;
      meta.filestore_action = FilestoreAction::kDeleteFile;
      meta.filestore_name = src_name_;
    }
    const auto n = encodeMetadataPdu(out_pdu, makeHeader(), meta);
    if (!n.has_value())
    {
      return n;
    }
    state_ = (file_size_ > 0U) ? SenderState::kSendFileData : SenderState::kSendEof;
    return n;
  }
  case SenderState::kSendFileData:
  {
    if (offset_ >= file_size_)
    {
      state_ = SenderState::kSendEof;
      return static_cast<std::size_t>(0U);
    }
    if (file_chunk.empty())
    {
      return static_cast<std::size_t>(0U);
    }
    const std::uint32_t rem = file_size_ - offset_;
    const std::size_t take = (file_chunk.size() < rem)
        ? file_chunk.size()
        : static_cast<std::size_t>(rem);
    const std::span<const std::byte> slice = file_chunk.subspan(0U, take);

    FileDataPdu fd{};
    fd.offset = offset_;
    fd.data = slice;
    const auto n = encodeFileDataPdu(out_pdu, makeHeader(), fd);
    if (!n.has_value())
    {
      return n;
    }
    if (cfg_.checksum_type == ChecksumType::kModular)
    {
      checksum_.update(offset_, slice);
    }
    offset_ += static_cast<std::uint32_t>(take);
    if (offset_ >= file_size_)
    {
      state_ = SenderState::kSendEof;
    }
    return n;
  }
  case SenderState::kSendEof:
  {
    EofPdu eof{};
    eof.condition = ConditionCode::kNoError;
    eof.checksum = computedChecksum();
    eof.file_size = file_size_;
    const auto n = encodeEofPdu(out_pdu, makeHeader(), eof);
    if (!n.has_value())
    {
      return n;
    }
    eof_sent_ms_ = now_ms;
    state_ = cfg_.closure_requested ? SenderState::kAwaitFinished : SenderState::kComplete;
    return n;
  }
  case SenderState::kIdle:
  case SenderState::kAwaitFinished:
  case SenderState::kComplete:
  case SenderState::kFailed:
  default:
    return static_cast<std::size_t>(0U);
  }
}

bool Class1Sender::onRxPdu(std::span<const std::byte> wire_pdu) noexcept
{
  if (state_ != SenderState::kAwaitFinished)
  {
    return false;
  }
  const auto dec = decodePdu(wire_pdu);
  if (!dec.has_value())
  {
    return false;
  }
  if ((dec->header.pdu_type != PduType::kFileDirective) ||
      (dec->header.direction != Direction::kTowardSender) ||
      (dec->header.src_entity_id != cfg_.src_entity_id) ||
      (dec->header.dst_entity_id != cfg_.dst_entity_id) ||
      (dec->header.tx_seq_num != cfg_.tx_seq_num))
  {
    return false;
  }
  const auto fin = decodeFinishedData(dec->data_field);
  if (!fin.has_value())
  {
    return false;
  }
  last_cond_ = fin->condition;
  closure_ok_ = (fin->condition == ConditionCode::kNoError) &&
                fin->data_complete &&
                (fin->file_status == FileStatus::kRetainedSuccessfully);
  state_ = closure_ok_ ? SenderState::kComplete : SenderState::kFailed;
  return true;
}

void Class1Sender::tick(std::uint32_t now_ms) noexcept
{
  if (state_ != SenderState::kAwaitFinished)
  {
    return;
  }
  if ((now_ms - eof_sent_ms_) >= cfg_.closure_timeout_ms)
  {
    last_cond_ = ConditionCode::kCheckLimitReached;
    closure_ok_ = false;
    state_ = SenderState::kFailed;
  }
}

// ============================================================================
// Class1Receiver
// ============================================================================

void Class1Receiver::reset(ReceiverConfig const& cfg) noexcept
{
  cfg_ = cfg;
  state_ = ReceiverState::kIdle;
  tx_hdr_ = PduHeader{};
  meta_ = MetadataPdu{};
  have_metadata_ = false;
  have_eof_ = false;
  eof_ = EofPdu{};
  checksum_.reset();
  expected_size_ = 0U;
  bytes_rx_ = 0U;
  check_start_ms_ = 0U;
  cond_ = ConditionCode::kNoError;
  data_complete_ = false;
  file_status_ = FileStatus::kUnreported;
}

void Class1Receiver::evaluateCompletion(std::uint32_t now_ms) noexcept
{
  if (!have_eof_)
  {
    return;
  }
  if (bytes_rx_ < eof_.file_size)
  {
    if (state_ != ReceiverState::kCheckWait)
    {
      check_start_ms_ = now_ms;
      state_ = ReceiverState::kCheckWait;
    }
    return;
  }
  if (bytes_rx_ != eof_.file_size)
  {
    cond_ = ConditionCode::kFileSizeError;
    data_complete_ = false;
    file_status_ = FileStatus::kDiscardedDeliberately;
  }
  else
  {
    const bool use_null = have_metadata_ &&
                          (meta_.checksum_type == ChecksumType::kNull);
    const std::uint32_t calc = use_null ? 0U : checksum_.value();
    if (calc == eof_.checksum)
    {
      cond_ = ConditionCode::kNoError;
      data_complete_ = true;
      file_status_ = FileStatus::kRetainedSuccessfully;
    }
    else
    {
      cond_ = ConditionCode::kFileChecksumFailure;
      data_complete_ = true;
      file_status_ = FileStatus::kDiscardedDeliberately;
    }
  }
  const bool want_closure = have_metadata_ && meta_.closure_requested;
  state_ = want_closure ? ReceiverState::kEmitFinished : ReceiverState::kComplete;
}

CfdpResult<ReceivedChunk> Class1Receiver::onRxPdu(
    std::span<const std::byte> wire_pdu, std::uint32_t now_ms) noexcept
{
  const auto dec = decodePdu(wire_pdu);
  if (!dec.has_value())
  {
    return tl::unexpected(dec.error());
  }
  if ((dec->header.direction != Direction::kTowardReceiver) ||
      (dec->header.dst_entity_id != cfg_.local_entity_id))
  {
    return ReceivedChunk{};
  }
  if (state_ == ReceiverState::kIdle)
  {
    tx_hdr_ = dec->header;
    state_ = ReceiverState::kReceiving;
  }
  else if ((dec->header.src_entity_id != tx_hdr_.src_entity_id) ||
           (dec->header.tx_seq_num != tx_hdr_.tx_seq_num))
  {
    return ReceivedChunk{};
  }

  ReceivedChunk out{};
  if (dec->header.pdu_type == PduType::kFileData)
  {
    const auto fd = decodeFileData(dec->data_field);
    if (!fd.has_value())
    {
      return tl::unexpected(fd.error());
    }
    checksum_.update(fd->offset, fd->data);
    bytes_rx_ += static_cast<std::uint32_t>(fd->data.size());
    out.offset = fd->offset;
    out.data = fd->data;
    out.has_data = true;
    evaluateCompletion(now_ms);
    return out;
  }

  if (dec->data_field.empty())
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  const auto code = static_cast<DirectiveCode>(
      std::to_integer<std::uint8_t>(dec->data_field[0]));
  if (code == DirectiveCode::kMetadata)
  {
    const auto m = decodeMetadataData(dec->data_field);
    if (!m.has_value())
    {
      return tl::unexpected(m.error());
    }
    meta_ = *m;
    have_metadata_ = true;
    expected_size_ = m->file_size;
    evaluateCompletion(now_ms);
    return out;
  }
  if (code == DirectiveCode::kEof)
  {
    const auto e = decodeEofData(dec->data_field);
    if (!e.has_value())
    {
      return tl::unexpected(e.error());
    }
    eof_ = *e;
    have_eof_ = true;
    expected_size_ = e->file_size;
    evaluateCompletion(now_ms);
    return out;
  }
  return tl::unexpected(CfdpError::kBadDirective);
}

void Class1Receiver::tick(std::uint32_t now_ms) noexcept
{
  if (state_ != ReceiverState::kCheckWait)
  {
    return;
  }
  if ((now_ms - check_start_ms_) >= cfg_.check_timeout_ms)
  {
    cond_ = ConditionCode::kCheckLimitReached;
    data_complete_ = false;
    file_status_ = FileStatus::kDiscardedDeliberately;
    const bool want_closure = have_metadata_ && meta_.closure_requested;
    state_ = want_closure ? ReceiverState::kEmitFinished : ReceiverState::kComplete;
  }
}

CfdpResult<std::size_t> Class1Receiver::pollEmitFinished(
    std::span<std::byte> out_pdu) noexcept
{
  if (state_ != ReceiverState::kEmitFinished)
  {
    return static_cast<std::size_t>(0U);
  }
  FinishedPdu fin{};
  fin.condition = cond_;
  fin.data_complete = data_complete_;
  fin.file_status = file_status_;
  if (have_metadata_ && meta_.has_filestore_req && (cond_ == ConditionCode::kNoError))
  {
    fin.has_filestore_resp = true;
    fin.filestore_action = meta_.filestore_action;
    fin.filestore_status = 0U;  // Successful
  }
  PduHeader hdr = tx_hdr_;
  hdr.direction = Direction::kTowardSender;
  hdr.pdu_type = PduType::kFileDirective;
  const auto n = encodeFinishedPdu(out_pdu, hdr, fin);
  if (n.has_value())
  {
    state_ = ReceiverState::kComplete;
  }
  return n;
}

}  // namespace starcom::cfdp
