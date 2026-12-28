// CCSDS 727.0-B-5 Class 2 (Acknowledged Mode) sans-I/O Sender and Receiver.
// Book: CCSDS 727.0-B-5 sections 4.6.4, 4.7, 4.10; Tables 5-8, 5-10, 5-11.

#include "starcom/cfdp/entity.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::cfdp
{

// ============================================================================
// Class2Sender
// ============================================================================

void Class2Sender::reset() noexcept
{
  state_ = Class2SenderState::kIdle;
  file_size_ = 0U;
  offset_ = 0U;
  checksum_.reset();
  rtx_metadata_ = false;
  rtx_count_ = 0U;
  eof_resend_due_ = false;
  ack_timer_ms_ = 0U;
  ack_retries_ = 0U;
  last_rx_ms_ = 0U;
  dup_fin_ack_pending_ = false;
  fin_cond_ = ConditionCode::kNoError;
  fin_ok_ = false;
  closure_ok_ = false;
  last_cond_ = ConditionCode::kNoError;
}

bool Class2Sender::begin(Class2SenderConfig const& cfg, std::uint32_t file_size,
                         std::string_view src_name, std::string_view dst_name,
                         std::uint32_t now_ms) noexcept
{
  if ((cfg.entity_id_len < 1U) || (cfg.entity_id_len > 8U) ||
      (cfg.seq_num_len < 1U) || (cfg.seq_num_len > 8U))
  {
    return false;
  }
  reset();
  cfg_ = cfg;
  file_size_ = file_size;
  src_name_.assign(src_name);
  dst_name_.assign(dst_name);
  last_rx_ms_ = now_ms;
  state_ = Class2SenderState::kSendMetadata;
  return true;
}

PduHeader Class2Sender::makeHeader() const noexcept
{
  PduHeader hdr{};
  hdr.direction = Direction::kTowardReceiver;
  hdr.tx_mode = TransmissionMode::kAcknowledged;
  hdr.crc_flag = cfg_.crc_flag;
  hdr.large_file = false;
  hdr.entity_id_len = cfg_.entity_id_len;
  hdr.seq_num_len = cfg_.seq_num_len;
  hdr.src_entity_id = cfg_.src_entity_id;
  hdr.tx_seq_num = cfg_.tx_seq_num;
  hdr.dst_entity_id = cfg_.dst_entity_id;
  return hdr;
}

std::uint32_t Class2Sender::computedChecksum() const noexcept
{
  return (cfg_.checksum_type == ChecksumType::kNull) ? 0U : checksum_.value();
}

bool Class2Sender::needsFileChunk() const noexcept
{
  if (rtx_metadata_ || dup_fin_ack_pending_ ||
      (state_ == Class2SenderState::kSendFinishedAck))
  {
    return false;
  }
  if (rtx_count_ > 0U)
  {
    return active();
  }
  return (state_ == Class2SenderState::kSendFileData) && (offset_ < file_size_);
}

std::uint32_t Class2Sender::nextFileOffset() const noexcept
{
  if (rtx_count_ > 0U)
  {
    return rtx_queue_[0].start_offset;
  }
  return offset_;
}

std::uint32_t Class2Sender::nextChunkMaxBytes() const noexcept
{
  if (rtx_count_ > 0U)
  {
    return (rtx_queue_[0].end_offset > rtx_queue_[0].start_offset)
        ? (rtx_queue_[0].end_offset - rtx_queue_[0].start_offset)
        : 0U;
  }
  return (offset_ < file_size_) ? (file_size_ - offset_) : 0U;
}

void Class2Sender::queueRetransmitSegment(SegmentRequest seg) noexcept
{
  if ((seg.start_offset == 0U) && (seg.end_offset == 0U))
  {
    rtx_metadata_ = true;
    return;
  }
  if (seg.start_offset >= file_size_)
  {
    return;
  }
  if (seg.end_offset > file_size_)
  {
    seg.end_offset = file_size_;
  }
  if (seg.start_offset >= seg.end_offset)
  {
    return;
  }
  // Coalesce with an existing overlapping/adjacent queued segment if present.
  for (std::uint8_t i = 0U; i < rtx_count_; ++i)
  {
    auto& q = rtx_queue_[i];
    if ((seg.start_offset <= q.end_offset) && (seg.end_offset >= q.start_offset))
    {
      q.start_offset = std::min(q.start_offset, seg.start_offset);
      q.end_offset = std::max(q.end_offset, seg.end_offset);
      return;
    }
  }
  if (rtx_count_ < kMaxNakSegments)
  {
    rtx_queue_[rtx_count_++] = seg;
  }
}

CfdpResult<std::size_t> Class2Sender::emitMetadata(std::span<std::byte> out_pdu) noexcept
{
  MetadataPdu meta{};
  meta.closure_requested = false;  // Class 2 uses §4.6.4 Finished + ACK, not Class 1 closure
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
  return encodeMetadataPdu(out_pdu, makeHeader(), meta);
}

CfdpResult<std::size_t> Class2Sender::emitFileChunk(
    std::span<std::byte> out_pdu, std::span<const std::byte> file_chunk,
    bool is_retransmit) noexcept
{
  if (file_chunk.empty())
  {
    return static_cast<std::size_t>(0U);
  }
  const std::uint32_t off = is_retransmit ? rtx_queue_[0].start_offset : offset_;
  const std::uint32_t max_b = nextChunkMaxBytes();
  if (max_b == 0U)
  {
    return static_cast<std::size_t>(0U);
  }
  const std::size_t take = (file_chunk.size() < max_b)
      ? file_chunk.size()
      : static_cast<std::size_t>(max_b);
  const std::span<const std::byte> slice = file_chunk.subspan(0U, take);

  FileDataPdu fd{};
  fd.offset = off;
  fd.data = slice;
  const auto n = encodeFileDataPdu(out_pdu, makeHeader(), fd);
  if (!n.has_value())
  {
    return n;
  }
  if (is_retransmit)
  {
    rtx_queue_[0].start_offset += static_cast<std::uint32_t>(take);
    if (rtx_queue_[0].start_offset >= rtx_queue_[0].end_offset)
    {
      for (std::uint8_t i = 1U; i < rtx_count_; ++i)
      {
        rtx_queue_[i - 1U] = rtx_queue_[i];
      }
      --rtx_count_;
    }
  }
  else
  {
    if (cfg_.checksum_type == ChecksumType::kModular)
    {
      checksum_.update(offset_, slice);
    }
    offset_ += static_cast<std::uint32_t>(take);
    if (offset_ >= file_size_)
    {
      state_ = Class2SenderState::kSendEof;
    }
  }
  return n;
}

CfdpResult<std::size_t> Class2Sender::emitEof(
    std::span<std::byte> out_pdu, std::uint32_t now_ms) noexcept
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
  ack_timer_ms_ = now_ms;
  eof_resend_due_ = false;
  if (state_ == Class2SenderState::kSendEof)
  {
    ack_retries_ = 0U;
    state_ = Class2SenderState::kAwaitEofAck;
  }
  return n;
}

CfdpResult<std::size_t> Class2Sender::emitFinishedAck(
    std::span<std::byte> out_pdu) noexcept
{
  AckPdu ack{};
  ack.acked_directive = DirectiveCode::kFinished;
  ack.directive_subtype = kAckSubtypeFinished;
  ack.condition = fin_cond_;
  ack.tx_status = (state_ == Class2SenderState::kComplete)
      ? TransactionStatus::kTerminated
      : TransactionStatus::kActive;
  const auto n = encodeAckPdu(out_pdu, makeHeader(), ack);
  if (!n.has_value())
  {
    return n;
  }
  dup_fin_ack_pending_ = false;
  if (state_ == Class2SenderState::kSendFinishedAck)
  {
    closure_ok_ = fin_ok_;
    state_ = fin_ok_ ? Class2SenderState::kComplete : Class2SenderState::kFailed;
  }
  return n;
}

CfdpResult<std::size_t> Class2Sender::pollEmit(
    std::span<std::byte> out_pdu,
    std::span<const std::byte> file_chunk,
    std::uint32_t now_ms) noexcept
{
  // §4.7.2: immediately emit ACK(Finished) (including duplicate Finished retries).
  if ((state_ == Class2SenderState::kSendFinishedAck) || dup_fin_ack_pending_)
  {
    return emitFinishedAck(out_pdu);
  }
  if (!active())
  {
    return static_cast<std::size_t>(0U);
  }
  // Priority 1: NAK-requested Metadata or FileData retransmissions (§4.6.4.2.1).
  if (rtx_metadata_)
  {
    const auto n = emitMetadata(out_pdu);
    if (n.has_value())
    {
      rtx_metadata_ = false;
    }
    return n;
  }
  if (rtx_count_ > 0U)
  {
    return emitFileChunk(out_pdu, file_chunk, true);
  }
  // Priority 2: Positive ACK retry for EOF (§4.7.1 b).
  if ((state_ == Class2SenderState::kAwaitEofAck) && eof_resend_due_)
  {
    return emitEof(out_pdu, now_ms);
  }
  // Priority 3: Normal forward progression.
  switch (state_)
  {
  case Class2SenderState::kSendMetadata:
  {
    const auto n = emitMetadata(out_pdu);
    if (n.has_value())
    {
      state_ = (file_size_ > 0U) ? Class2SenderState::kSendFileData
                                 : Class2SenderState::kSendEof;
    }
    return n;
  }
  case Class2SenderState::kSendFileData:
    if (offset_ >= file_size_)
    {
      state_ = Class2SenderState::kSendEof;
      return static_cast<std::size_t>(0U);
    }
    return emitFileChunk(out_pdu, file_chunk, false);
  case Class2SenderState::kSendEof:
    return emitEof(out_pdu, now_ms);
  default:
    return static_cast<std::size_t>(0U);
  }
}

bool Class2Sender::onRxPdu(std::span<const std::byte> wire_pdu,
                           std::uint32_t now_ms) noexcept
{
  if (state_ == Class2SenderState::kIdle)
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
      (dec->header.tx_seq_num != cfg_.tx_seq_num) ||
      dec->data_field.empty())
  {
    return false;
  }

  last_rx_ms_ = now_ms;
  const auto code = static_cast<DirectiveCode>(
      std::to_integer<std::uint8_t>(dec->data_field[0]));

  if (code == DirectiveCode::kAck)
  {
    const auto ack = decodeAckData(dec->data_field);
    if (!ack.has_value() || (ack->acked_directive != DirectiveCode::kEof))
    {
      return false;
    }
    if (state_ == Class2SenderState::kAwaitEofAck)
    {
      eof_resend_due_ = false;
      state_ = Class2SenderState::kAwaitFinished;
    }
    return true;
  }

  if (code == DirectiveCode::kNak)
  {
    if (!active())
    {
      return false;
    }
    const auto nak = decodeNakData(dec->data_field);
    if (!nak.has_value())
    {
      return false;
    }
    for (std::uint8_t i = 0U; i < nak->segment_count; ++i)
    {
      queueRetransmitSegment(nak->segments[i]);
    }
    return true;
  }

  if (code == DirectiveCode::kFinished)
  {
    const auto fin = decodeFinishedData(dec->data_field);
    if (!fin.has_value())
    {
      return false;
    }
    fin_cond_ = fin->condition;
    last_cond_ = fin->condition;
    if ((state_ == Class2SenderState::kComplete) ||
        (state_ == Class2SenderState::kFailed))
    {
      // §4.7.2 NOTE 2: re-ACK duplicate Finished even after transaction closed.
      dup_fin_ack_pending_ = true;
      return true;
    }
    if (!active())
    {
      return false;
    }
    fin_ok_ = (fin->condition == ConditionCode::kNoError) &&
              fin->data_complete &&
              (fin->file_status == FileStatus::kRetainedSuccessfully);
    rtx_metadata_ = false;
    rtx_count_ = 0U;
    eof_resend_due_ = false;
    state_ = Class2SenderState::kSendFinishedAck;
    return true;
  }
  return false;
}

void Class2Sender::tick(std::uint32_t now_ms) noexcept
{
  if (!active())
  {
    return;
  }
  // §4.7.1: Positive ACK timer while awaiting ACK(EOF).
  if ((state_ == Class2SenderState::kAwaitEofAck) && !eof_resend_due_)
  {
    if ((now_ms - ack_timer_ms_) >= cfg_.ack_timeout_ms)
    {
      if (ack_retries_ >= cfg_.ack_limit)
      {
        last_cond_ = ConditionCode::kPositiveAckLimit;
        closure_ok_ = false;
        state_ = Class2SenderState::kFailed;
        return;
      }
      ++ack_retries_;
      eof_resend_due_ = true;
    }
  }
  // §4.10.1: Transaction inactivity timeout while waiting on receiver responses.
  if ((state_ == Class2SenderState::kAwaitEofAck) ||
      (state_ == Class2SenderState::kAwaitFinished))
  {
    if ((now_ms - last_rx_ms_) >= cfg_.inactivity_timeout_ms)
    {
      last_cond_ = ConditionCode::kInactivityDetected;
      closure_ok_ = false;
      state_ = Class2SenderState::kFailed;
    }
  }
}

// ============================================================================
// Class2Receiver
// ============================================================================

void Class2Receiver::reset(Class2ReceiverConfig const& cfg) noexcept
{
  cfg_ = cfg;
  state_ = Class2ReceiverState::kIdle;
  tx_hdr_ = PduHeader{};
  meta_ = MetadataPdu{};
  have_metadata_ = false;
  have_eof_ = false;
  eof_ = EofPdu{};
  checksum_.reset();
  extent_count_ = 0U;
  expected_size_ = 0U;
  high_water_ = 0U;
  eof_ack_pending_ = false;
  nak_pending_ = false;
  nak_timer_active_ = false;
  nak_timer_ms_ = 0U;
  nak_retries_ = 0U;
  fin_resend_due_ = false;
  ack_timer_ms_ = 0U;
  ack_retries_ = 0U;
  last_rx_ms_ = 0U;
  cond_ = ConditionCode::kNoError;
  data_complete_ = false;
  file_status_ = FileStatus::kUnreported;
}

std::uint32_t Class2Receiver::receivedUniqueBytes() const noexcept
{
  std::uint32_t total = 0U;
  for (std::uint8_t i = 0U; i < extent_count_; ++i)
  {
    total += (extents_[i].end_offset - extents_[i].start_offset);
  }
  return total;
}

bool Class2Receiver::hasAllFileData() const noexcept
{
  if (!have_eof_)
  {
    return false;
  }
  if (eof_.file_size == 0U)
  {
    return true;
  }
  return (extent_count_ == 1U) && (extents_[0].start_offset == 0U) &&
         (extents_[0].end_offset == eof_.file_size);
}

void Class2Receiver::insertMergedExtent(std::uint32_t start,
                                        std::uint32_t end) noexcept
{
  if (start >= end)
  {
    return;
  }
  std::uint8_t idx = 0U;
  while ((idx < extent_count_) && (extents_[idx].end_offset < start))
  {
    ++idx;
  }
  std::uint32_t m_start = start;
  std::uint32_t m_end = end;
  std::uint8_t merge_end = idx;
  while ((merge_end < extent_count_) && (extents_[merge_end].start_offset <= m_end))
  {
    m_start = std::min(m_start, extents_[merge_end].start_offset);
    m_end = std::max(m_end, extents_[merge_end].end_offset);
    ++merge_end;
  }
  const std::uint8_t merged_cnt = static_cast<std::uint8_t>(merge_end - idx);
  if (merged_cnt == 0U)
  {
    if (extent_count_ >= kMaxReceivedExtents)
    {
      return;
    }
    for (std::uint8_t j = extent_count_; j > idx; --j)
    {
      extents_[j] = extents_[j - 1U];
    }
    extents_[idx] = SegmentRequest{m_start, m_end};
    ++extent_count_;
    return;
  }
  extents_[idx] = SegmentRequest{m_start, m_end};
  const std::uint8_t shift = static_cast<std::uint8_t>(merged_cnt - 1U);
  if (shift > 0U)
  {
    for (std::uint8_t j = merge_end; j < extent_count_; ++j)
    {
      extents_[j - shift] = extents_[j];
    }
    extent_count_ = static_cast<std::uint8_t>(extent_count_ - shift);
  }
}

void Class2Receiver::recordExtentAndChecksum(
    std::uint32_t offset, std::span<const std::byte> data) noexcept
{
  if (data.empty())
  {
    return;
  }
  const std::uint32_t end = offset + static_cast<std::uint32_t>(data.size());
  // Feed ONLY uncovered sub-slices into ModularChecksum so duplicate retransmissions
  // never corrupt the modular word sum.
  std::uint32_t cursor = offset;
  for (std::uint8_t i = 0U; (i < extent_count_) && (cursor < end); ++i)
  {
    const auto& ex = extents_[i];
    if (ex.end_offset <= cursor)
    {
      continue;
    }
    if (ex.start_offset >= end)
    {
      break;
    }
    if (ex.start_offset > cursor)
    {
      const std::uint32_t gap_len = ex.start_offset - cursor;
      checksum_.update(cursor, data.subspan(cursor - offset, gap_len));
    }
    cursor = std::max(cursor, ex.end_offset);
  }
  if (cursor < end)
  {
    const std::uint32_t tail_len = end - cursor;
    checksum_.update(cursor, data.subspan(cursor - offset, tail_len));
  }
  insertMergedExtent(offset, end);
  if (end > high_water_)
  {
    high_water_ = end;
  }
}

NakPdu Class2Receiver::buildNakPdu() const noexcept
{
  NakPdu nak{};
  const std::uint32_t scope_end = have_eof_ ? eof_.file_size : high_water_;
  nak.start_of_scope = 0U;
  nak.end_of_scope = scope_end;

  if (!have_metadata_ && (nak.segment_count < kMaxNakSegments))
  {
    nak.segments[nak.segment_count++] = SegmentRequest{0U, 0U};
  }
  std::uint32_t cursor = 0U;
  for (std::uint8_t i = 0U; (i < extent_count_) && (nak.segment_count < kMaxNakSegments); ++i)
  {
    const auto& ex = extents_[i];
    if (ex.start_offset > cursor)
    {
      const std::uint32_t gap_end = std::min(ex.start_offset, scope_end);
      if (gap_end > cursor)
      {
        nak.segments[nak.segment_count++] = SegmentRequest{cursor, gap_end};
      }
    }
    cursor = std::max(cursor, ex.end_offset);
    if (cursor >= scope_end)
    {
      break;
    }
  }
  if ((cursor < scope_end) && (nak.segment_count < kMaxNakSegments))
  {
    nak.segments[nak.segment_count++] = SegmentRequest{cursor, scope_end};
  }
  return nak;
}

void Class2Receiver::checkCompletion(std::uint32_t now_ms) noexcept
{
  if ((state_ != Class2ReceiverState::kReceiving) || !have_eof_)
  {
    return;
  }
  if (high_water_ > eof_.file_size)
  {
    cond_ = ConditionCode::kFileSizeError;
    data_complete_ = false;
    file_status_ = FileStatus::kDiscardedDeliberately;
    nak_pending_ = false;
    nak_timer_active_ = false;
    state_ = Class2ReceiverState::kSendFinished;
    return;
  }
  if (have_metadata_ && hasAllFileData())
  {
    const bool use_null = (meta_.checksum_type == ChecksumType::kNull);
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
    nak_pending_ = false;
    nak_timer_active_ = false;
    state_ = Class2ReceiverState::kSendFinished;
    return;
  }
  // Missing metadata or file gaps after EOF -> arm NAK timer (§4.6.4.3.3).
  if (!nak_timer_active_)
  {
    nak_pending_ = true;
    nak_timer_active_ = true;
    nak_timer_ms_ = now_ms;
    nak_retries_ = 0U;
  }
}

CfdpResult<ReceivedChunk> Class2Receiver::onRxPdu(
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
  if (state_ == Class2ReceiverState::kIdle)
  {
    tx_hdr_ = dec->header;
    state_ = Class2ReceiverState::kReceiving;
    last_rx_ms_ = now_ms;
  }
  else if ((dec->header.src_entity_id != tx_hdr_.src_entity_id) ||
           (dec->header.tx_seq_num != tx_hdr_.tx_seq_num))
  {
    return ReceivedChunk{};
  }

  last_rx_ms_ = now_ms;
  ReceivedChunk out{};

  if (dec->header.pdu_type == PduType::kFileData)
  {
    const auto fd = decodeFileData(dec->data_field);
    if (!fd.has_value())
    {
      return tl::unexpected(fd.error());
    }
    if (state_ == Class2ReceiverState::kReceiving)
    {
      const std::uint32_t prev_unique = receivedUniqueBytes();
      recordExtentAndChecksum(fd->offset, fd->data);
      out.offset = fd->offset;
      out.data = fd->data;
      out.has_data = true;
      if (receivedUniqueBytes() > prev_unique)
      {
        nak_retries_ = 0U;
        nak_timer_ms_ = now_ms;
      }
      // §4.6.4.3.2: detect missing metadata on first FileData PDU.
      if (!have_metadata_ && !nak_timer_active_)
      {
        nak_pending_ = true;
        nak_timer_active_ = true;
        nak_timer_ms_ = now_ms;
        nak_retries_ = 0U;
      }
      checkCompletion(now_ms);
    }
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
    if (!have_eof_ && (buildNakPdu().segment_count == 0U))
    {
      nak_pending_ = false;
      nak_timer_active_ = false;
      nak_retries_ = 0U;
    }
    checkCompletion(now_ms);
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
    // §4.7.2: ALWAYS immediately emit ACK(EOF) on receipt (even on retries).
    eof_ack_pending_ = true;
    checkCompletion(now_ms);
    return out;
  }

  if (code == DirectiveCode::kAck)
  {
    const auto ack = decodeAckData(dec->data_field);
    if (!ack.has_value() || (ack->acked_directive != DirectiveCode::kFinished))
    {
      return tl::unexpected(CfdpError::kInvalidField);
    }
    if (state_ == Class2ReceiverState::kAwaitFinishedAck)
    {
      fin_resend_due_ = false;
      state_ = (cond_ == ConditionCode::kNoError)
          ? Class2ReceiverState::kComplete
          : Class2ReceiverState::kFailed;
    }
    return out;
  }

  return tl::unexpected(CfdpError::kBadDirective);
}

CfdpResult<std::size_t> Class2Receiver::emitFinished(
    std::span<std::byte> out_pdu, std::uint32_t now_ms) noexcept
{
  FinishedPdu fin{};
  fin.condition = cond_;
  fin.data_complete = data_complete_;
  fin.file_status = file_status_;
  if (have_metadata_ && meta_.has_filestore_req && (cond_ == ConditionCode::kNoError))
  {
    fin.has_filestore_resp = true;
    fin.filestore_action = meta_.filestore_action;
    fin.filestore_status = 0U;
  }
  PduHeader hdr = tx_hdr_;
  hdr.direction = Direction::kTowardSender;
  hdr.tx_mode = TransmissionMode::kAcknowledged;
  const auto n = encodeFinishedPdu(out_pdu, hdr, fin);
  if (!n.has_value())
  {
    return n;
  }
  ack_timer_ms_ = now_ms;
  fin_resend_due_ = false;
  if (state_ == Class2ReceiverState::kSendFinished)
  {
    ack_retries_ = 0U;
    state_ = Class2ReceiverState::kAwaitFinishedAck;
  }
  return n;
}

CfdpResult<std::size_t> Class2Receiver::pollEmit(
    std::span<std::byte> out_pdu, std::uint32_t now_ms) noexcept
{
  // Priority 1: §4.7.2 immediate ACK(EOF) upon EOF receipt.
  if (eof_ack_pending_)
  {
    AckPdu ack{};
    ack.acked_directive = DirectiveCode::kEof;
    ack.directive_subtype = kAckSubtypeOther;
    ack.condition = eof_.condition;
    ack.tx_status = (state_ == Class2ReceiverState::kComplete)
        ? TransactionStatus::kTerminated
        : TransactionStatus::kActive;
    PduHeader hdr = tx_hdr_;
    hdr.tx_mode = TransmissionMode::kAcknowledged;
    const auto n = encodeAckPdu(out_pdu, hdr, ack);
    if (n.has_value())
    {
      eof_ack_pending_ = false;
    }
    return n;
  }

  // Priority 2: Finished PDU (initial or §4.7.1 Positive ACK retry).
  if ((state_ == Class2ReceiverState::kSendFinished) ||
      ((state_ == Class2ReceiverState::kAwaitFinishedAck) && fin_resend_due_))
  {
    return emitFinished(out_pdu, now_ms);
  }

  // Priority 3: NAK PDU for missing metadata/file gaps (§4.6.4.3.3).
  if ((state_ == Class2ReceiverState::kReceiving) && nak_pending_)
  {
    const NakPdu nak = buildNakPdu();
    if (nak.segment_count == 0U)
    {
      nak_pending_ = false;
      nak_timer_active_ = false;
      return static_cast<std::size_t>(0U);
    }
    PduHeader hdr = tx_hdr_;
    hdr.tx_mode = TransmissionMode::kAcknowledged;
    const auto n = encodeNakPdu(out_pdu, hdr, nak);
    if (n.has_value())
    {
      nak_pending_ = false;
      nak_timer_ms_ = now_ms;
      nak_timer_active_ = true;
    }
    return n;
  }

  return static_cast<std::size_t>(0U);
}

void Class2Receiver::tick(std::uint32_t now_ms) noexcept
{
  if ((state_ == Class2ReceiverState::kIdle) ||
      (state_ == Class2ReceiverState::kComplete) ||
      (state_ == Class2ReceiverState::kFailed))
  {
    return;
  }
  // §4.6.4.3.3: NAK timer while gaps remain.
  if ((state_ == Class2ReceiverState::kReceiving) && nak_timer_active_ && !nak_pending_)
  {
    if ((now_ms - nak_timer_ms_) >= cfg_.nak_timeout_ms)
    {
      if (nak_retries_ >= cfg_.nak_limit)
      {
        cond_ = ConditionCode::kNakLimit;
        data_complete_ = false;
        file_status_ = FileStatus::kDiscardedDeliberately;
        nak_timer_active_ = false;
        state_ = Class2ReceiverState::kSendFinished;
        return;
      }
      ++nak_retries_;
      nak_pending_ = true;
    }
  }
  // §4.7.1: Finished Positive ACK timer.
  if ((state_ == Class2ReceiverState::kAwaitFinishedAck) && !fin_resend_due_)
  {
    if ((now_ms - ack_timer_ms_) >= cfg_.ack_timeout_ms)
    {
      if (ack_retries_ >= cfg_.ack_limit)
      {
        cond_ = ConditionCode::kPositiveAckLimit;
        state_ = Class2ReceiverState::kFailed;
        return;
      }
      ++ack_retries_;
      fin_resend_due_ = true;
    }
  }
  // §4.10.1: Inactivity timer.
  if ((now_ms - last_rx_ms_) >= cfg_.inactivity_timeout_ms)
  {
    cond_ = ConditionCode::kInactivityDetected;
    state_ = Class2ReceiverState::kFailed;
  }
}

}  // namespace starcom::cfdp
