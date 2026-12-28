// CCSDS 727.0-B-5 (Issue 5) CFDP PDU wire encoders and decoders.
// Book: CCSDS 727.0-B-5 sections 5.1, 5.2, 5.3, 5.4.

#include "starcom/cfdp/pdu.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

namespace starcom::cfdp
{
namespace
{

constexpr std::uint8_t kVersionShift = 5U;
constexpr std::uint8_t kVersionMask = 0x07U;
constexpr std::uint8_t kPduTypeBit = 0x10U;
constexpr std::uint8_t kDirectionBit = 0x08U;
constexpr std::uint8_t kTxModeBit = 0x04U;
constexpr std::uint8_t kCrcFlagBit = 0x02U;
constexpr std::uint8_t kLargeFileBit = 0x01U;
constexpr std::uint8_t kSegCtrlBit = 0x80U;
constexpr std::uint8_t kEntityLenShift = 4U;
constexpr std::uint8_t kLenFieldMask = 0x07U;
constexpr std::uint8_t kSegMetaBit = 0x08U;

constexpr std::uint8_t kCondShift = 4U;
constexpr std::uint8_t kFinIncompleteBit = 0x04U;
constexpr std::uint8_t kFinFileStatusMask = 0x03U;
constexpr std::uint8_t kChecksumMask = 0x0FU;

std::uint8_t u8At(std::span<const std::byte> s, std::size_t idx) noexcept
{
  return std::to_integer<std::uint8_t>(s[idx]);
}

void putBe16(std::span<std::byte> out, std::size_t off, std::uint16_t v) noexcept
{
  out[off] = std::byte{static_cast<std::uint8_t>((v >> 8U) & 0xFFU)};
  out[off + 1U] = std::byte{static_cast<std::uint8_t>(v & 0xFFU)};
}

std::uint16_t getBe16(std::span<const std::byte> s, std::size_t off) noexcept
{
  return static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(u8At(s, off)) << 8U) |
      static_cast<std::uint16_t>(u8At(s, off + 1U)));
}

void putBe32(std::span<std::byte> out, std::size_t off, std::uint32_t v) noexcept
{
  out[off] = std::byte{static_cast<std::uint8_t>((v >> 24U) & 0xFFU)};
  out[off + 1U] = std::byte{static_cast<std::uint8_t>((v >> 16U) & 0xFFU)};
  out[off + 2U] = std::byte{static_cast<std::uint8_t>((v >> 8U) & 0xFFU)};
  out[off + 3U] = std::byte{static_cast<std::uint8_t>(v & 0xFFU)};
}

std::uint32_t getBe32(std::span<const std::byte> s, std::size_t off) noexcept
{
  return (static_cast<std::uint32_t>(u8At(s, off)) << 24U) |
         (static_cast<std::uint32_t>(u8At(s, off + 1U)) << 16U) |
         (static_cast<std::uint32_t>(u8At(s, off + 2U)) << 8U) |
         static_cast<std::uint32_t>(u8At(s, off + 3U));
}

void putVarU64(std::span<std::byte> out, std::size_t off, std::uint8_t len,
               std::uint64_t val) noexcept
{
  for (std::uint8_t i = 0U; i < len; ++i)
  {
    const std::uint32_t shift = static_cast<std::uint32_t>((len - 1U - i) * 8U);
    out[off + i] = std::byte{static_cast<std::uint8_t>((val >> shift) & 0xFFU)};
  }
}

std::uint64_t getVarU64(std::span<const std::byte> s, std::size_t off,
                        std::uint8_t len) noexcept
{
  std::uint64_t val = 0U;
  for (std::uint8_t i = 0U; i < len; ++i)
  {
    val = (val << 8U) | static_cast<std::uint64_t>(u8At(s, off + i));
  }
  return val;
}

bool validHeaderDims(PduHeader const& hdr) noexcept
{
  return (hdr.entity_id_len >= 1U) && (hdr.entity_id_len <= 8U) &&
         (hdr.seq_num_len >= 1U) && (hdr.seq_num_len <= 8U);
}

CfdpResult<std::size_t> finalizePdu(std::span<std::byte> out, PduHeader const& hdr,
                                    std::size_t data_field_len) noexcept
{
  if (!validHeaderDims(hdr))
  {
    return tl::unexpected(CfdpError::kBadIdLength);
  }
  if (hdr.large_file)
  {
    return tl::unexpected(CfdpError::kUnsupportedLargeFile);
  }
  const std::size_t crc_len = hdr.crc_flag ? kPduCrcBytes : 0U;
  const std::size_t wire_data_len = data_field_len + crc_len;
  if (wire_data_len > 0xFFFFU)
  {
    return tl::unexpected(CfdpError::kBadLength);
  }
  const std::size_t hdr_len = pduHeaderSize(hdr);
  const std::size_t total = hdr_len + wire_data_len;
  if (out.size() < total)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }

  std::uint8_t b0 = static_cast<std::uint8_t>(kCfdpVersionIssue5 << kVersionShift);
  if (hdr.pdu_type == PduType::kFileData) { b0 |= kPduTypeBit; }
  if (hdr.direction == Direction::kTowardSender) { b0 |= kDirectionBit; }
  if (hdr.tx_mode == TransmissionMode::kUnacknowledged) { b0 |= kTxModeBit; }
  if (hdr.crc_flag) { b0 |= kCrcFlagBit; }
  if (hdr.large_file) { b0 |= kLargeFileBit; }
  out[0] = std::byte{b0};

  putBe16(out, 1U, static_cast<std::uint16_t>(wire_data_len));

  std::uint8_t b3 = static_cast<std::uint8_t>(
      ((hdr.entity_id_len - 1U) & kLenFieldMask) << kEntityLenShift);
  b3 |= static_cast<std::uint8_t>((hdr.seq_num_len - 1U) & kLenFieldMask);
  if (hdr.seg_ctrl) { b3 |= kSegCtrlBit; }
  if (hdr.seg_meta) { b3 |= kSegMetaBit; }
  out[3] = std::byte{b3};

  std::size_t pos = kFixedHeaderBytes;
  putVarU64(out, pos, hdr.entity_id_len, hdr.src_entity_id);
  pos += hdr.entity_id_len;
  putVarU64(out, pos, hdr.seq_num_len, hdr.tx_seq_num);
  pos += hdr.seq_num_len;
  putVarU64(out, pos, hdr.entity_id_len, hdr.dst_entity_id);

  if (hdr.crc_flag)
  {
    const std::size_t crc_off = hdr_len + data_field_len;
    const std::uint16_t crc = crc16Ccitt(out.subspan(0U, crc_off));
    putBe16(out, crc_off, crc);
  }
  return total;
}

bool readLvName(std::span<const std::byte> data, std::size_t* pos,
                FixedName* out) noexcept
{
  if (*pos >= data.size())
  {
    return false;
  }
  const std::uint8_t n = u8At(data, *pos);
  ++(*pos);
  if ((*pos + n) > data.size())
  {
    return false;
  }
  if (n > kMaxFileNameBytes)
  {
    return false;
  }
  out->len = n;
  if (n > 0U)
  {
    std::memcpy(out->chars.data(), data.data() + *pos, n);
  }
  *pos += n;
  return true;
}

void writeLvName(std::span<std::byte> out, std::size_t* pos,
                 FixedName const& name) noexcept
{
  out[*pos] = std::byte{name.len};
  ++(*pos);
  if (name.len > 0U)
  {
    std::memcpy(out.data() + *pos, name.chars.data(), name.len);
    *pos += name.len;
  }
}

}  // namespace

void FixedName::assign(std::string_view sv) noexcept
{
  const std::size_t n = std::min(sv.size(), kMaxFileNameBytes);
  len = static_cast<std::uint8_t>(n);
  if (n > 0U)
  {
    std::memcpy(chars.data(), sv.data(), n);
  }
}

std::size_t pduHeaderSize(PduHeader const& hdr) noexcept
{
  return kFixedHeaderBytes + (2U * static_cast<std::size_t>(hdr.entity_id_len)) +
         static_cast<std::size_t>(hdr.seq_num_len);
}

CfdpResult<DecodedPdu> decodePdu(std::span<const std::byte> wire) noexcept
{
  if (wire.size() < kFixedHeaderBytes)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  const std::uint8_t b0 = u8At(wire, 0U);
  const std::uint8_t ver = static_cast<std::uint8_t>((b0 >> kVersionShift) & kVersionMask);
  if (ver != kCfdpVersionIssue5)
  {
    return tl::unexpected(CfdpError::kBadVersion);
  }
  PduHeader hdr{};
  hdr.pdu_type = ((b0 & kPduTypeBit) != 0U) ? PduType::kFileData : PduType::kFileDirective;
  hdr.direction = ((b0 & kDirectionBit) != 0U) ? Direction::kTowardSender : Direction::kTowardReceiver;
  hdr.tx_mode = ((b0 & kTxModeBit) != 0U) ? TransmissionMode::kUnacknowledged
                                          : TransmissionMode::kAcknowledged;
  hdr.crc_flag = (b0 & kCrcFlagBit) != 0U;
  hdr.large_file = (b0 & kLargeFileBit) != 0U;
  if (hdr.large_file)
  {
    return tl::unexpected(CfdpError::kUnsupportedLargeFile);
  }

  const std::uint16_t wire_data_len = getBe16(wire, 1U);
  const std::uint8_t b3 = u8At(wire, 3U);
  hdr.seg_ctrl = (b3 & kSegCtrlBit) != 0U;
  hdr.entity_id_len = static_cast<std::uint8_t>(((b3 >> kEntityLenShift) & kLenFieldMask) + 1U);
  hdr.seg_meta = (b3 & kSegMetaBit) != 0U;
  hdr.seq_num_len = static_cast<std::uint8_t>((b3 & kLenFieldMask) + 1U);

  const std::size_t hdr_len = pduHeaderSize(hdr);
  const std::size_t total = hdr_len + wire_data_len;
  if (wire.size() < total)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }

  std::size_t pos = kFixedHeaderBytes;
  hdr.src_entity_id = getVarU64(wire, pos, hdr.entity_id_len);
  pos += hdr.entity_id_len;
  hdr.tx_seq_num = getVarU64(wire, pos, hdr.seq_num_len);
  pos += hdr.seq_num_len;
  hdr.dst_entity_id = getVarU64(wire, pos, hdr.entity_id_len);

  std::size_t payload_len = wire_data_len;
  if (hdr.crc_flag)
  {
    if (wire_data_len < kPduCrcBytes)
    {
      return tl::unexpected(CfdpError::kBadLength);
    }
    const std::size_t crc_off = total - kPduCrcBytes;
    const std::uint16_t got_crc = getBe16(wire, crc_off);
    const std::uint16_t calc_crc = crc16Ccitt(wire.subspan(0U, crc_off));
    if (got_crc != calc_crc)
    {
      return tl::unexpected(CfdpError::kBadCrc);
    }
    payload_len -= kPduCrcBytes;
  }

  DecodedPdu out{};
  out.header = hdr;
  out.data_field = wire.subspan(hdr_len, payload_len);
  out.total_wire_bytes = total;
  return out;
}

CfdpResult<std::size_t> encodeMetadataPdu(
    std::span<std::byte> out, PduHeader hdr, MetadataPdu const& meta) noexcept
{
  hdr.pdu_type = PduType::kFileDirective;
  hdr.direction = Direction::kTowardReceiver;
  const std::size_t hdr_len = pduHeaderSize(hdr);

  // Directive(1) + Flags/Checksum(1) + FileSize(4) + SrcLV + DstLV + optional Filestore TLV
  std::size_t df_len = 6U + 1U + meta.src_name.len + 1U + meta.dst_name.len;
  std::size_t fs_tlv_val_len = 0U;
  if (meta.has_filestore_req)
  {
    fs_tlv_val_len = 1U + 1U + meta.filestore_name.len;
    df_len += 2U + fs_tlv_val_len;
  }
  const std::size_t total_need = hdr_len + df_len + (hdr.crc_flag ? kPduCrcBytes : 0U);
  if (out.size() < total_need)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }

  std::size_t pos = hdr_len;
  out[pos++] = std::byte{static_cast<std::uint8_t>(DirectiveCode::kMetadata)};
  // CCSDS 727.0-B-5 Table 5-9: bit 6 (0x40) = Closure Requested, bits 3..0 = Checksum Type
  std::uint8_t flags = static_cast<std::uint8_t>(meta.checksum_type) & kChecksumMask;
  if (meta.closure_requested)
  {
    flags |= kMetadataClosureMask;
  }
  out[pos++] = std::byte{flags};
  putBe32(out, pos, meta.file_size);
  pos += 4U;
  writeLvName(out, &pos, meta.src_name);
  writeLvName(out, &pos, meta.dst_name);
  if (meta.has_filestore_req)
  {
    out[pos++] = std::byte{kTlvFilestoreRequest};
    out[pos++] = std::byte{static_cast<std::uint8_t>(fs_tlv_val_len)};
    out[pos++] = std::byte{static_cast<std::uint8_t>(
        static_cast<std::uint8_t>(meta.filestore_action) << 4U)};
    writeLvName(out, &pos, meta.filestore_name);
  }
  return finalizePdu(out, hdr, df_len);
}

CfdpResult<std::size_t> encodeFileDataPdu(
    std::span<std::byte> out, PduHeader hdr, FileDataPdu const& fd) noexcept
{
  hdr.pdu_type = PduType::kFileData;
  hdr.direction = Direction::kTowardReceiver;
  const std::size_t hdr_len = pduHeaderSize(hdr);
  const std::size_t df_len = 4U + fd.data.size();
  const std::size_t total_need = hdr_len + df_len + (hdr.crc_flag ? kPduCrcBytes : 0U);
  if (out.size() < total_need)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }
  putBe32(out, hdr_len, fd.offset);
  if (!fd.data.empty())
  {
    std::memcpy(out.data() + hdr_len + 4U, fd.data.data(), fd.data.size());
  }
  return finalizePdu(out, hdr, df_len);
}

CfdpResult<std::size_t> encodeEofPdu(
    std::span<std::byte> out, PduHeader hdr, EofPdu const& eof) noexcept
{
  hdr.pdu_type = PduType::kFileDirective;
  hdr.direction = Direction::kTowardReceiver;
  const std::size_t hdr_len = pduHeaderSize(hdr);
  constexpr std::size_t kEofDfLen = 10U;
  const std::size_t total_need = hdr_len + kEofDfLen + (hdr.crc_flag ? kPduCrcBytes : 0U);
  if (out.size() < total_need)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }
  out[hdr_len] = std::byte{static_cast<std::uint8_t>(DirectiveCode::kEof)};
  out[hdr_len + 1U] = std::byte{static_cast<std::uint8_t>(
      static_cast<std::uint8_t>(eof.condition) << kCondShift)};
  putBe32(out, hdr_len + 2U, eof.checksum);
  putBe32(out, hdr_len + 6U, eof.file_size);
  return finalizePdu(out, hdr, kEofDfLen);
}

CfdpResult<std::size_t> encodeFinishedPdu(
    std::span<std::byte> out, PduHeader hdr, FinishedPdu const& fin) noexcept
{
  hdr.pdu_type = PduType::kFileDirective;
  hdr.direction = Direction::kTowardSender;
  const std::size_t hdr_len = pduHeaderSize(hdr);
  std::size_t df_len = 2U;
  if (fin.has_filestore_resp)
  {
    // TLV: type(1) + len(1=3) + action|status(1) + empty first_name LV(1) + empty msg LV(1)
    df_len += 5U;
  }
  const std::size_t total_need = hdr_len + df_len + (hdr.crc_flag ? kPduCrcBytes : 0U);
  if (out.size() < total_need)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }
  std::size_t pos = hdr_len;
  out[pos++] = std::byte{static_cast<std::uint8_t>(DirectiveCode::kFinished)};
  std::uint8_t b1 = static_cast<std::uint8_t>(
      static_cast<std::uint8_t>(fin.condition) << kCondShift);
  if (!fin.data_complete)
  {
    b1 |= kFinIncompleteBit;
  }
  b1 |= (static_cast<std::uint8_t>(fin.file_status) & kFinFileStatusMask);
  out[pos++] = std::byte{b1};
  if (fin.has_filestore_resp)
  {
    out[pos++] = std::byte{kTlvFilestoreResponse};
    out[pos++] = std::byte{3U};
    out[pos++] = std::byte{static_cast<std::uint8_t>(
        (static_cast<std::uint8_t>(fin.filestore_action) << 4U) |
        (fin.filestore_status & 0x0FU))};
    out[pos++] = std::byte{0U};
    out[pos++] = std::byte{0U};
  }
  return finalizePdu(out, hdr, df_len);
}

CfdpResult<std::size_t> encodeAckPdu(
    std::span<std::byte> out, PduHeader hdr, AckPdu const& ack) noexcept
{
  if ((ack.acked_directive != DirectiveCode::kEof) &&
      (ack.acked_directive != DirectiveCode::kFinished))
  {
    return tl::unexpected(CfdpError::kInvalidField);
  }
  hdr.pdu_type = PduType::kFileDirective;
  hdr.direction = (ack.acked_directive == DirectiveCode::kEof)
      ? Direction::kTowardSender
      : Direction::kTowardReceiver;
  const std::uint8_t subtype = (ack.acked_directive == DirectiveCode::kFinished)
      ? kAckSubtypeFinished
      : kAckSubtypeOther;
  const std::size_t hdr_len = pduHeaderSize(hdr);
  constexpr std::size_t kAckDfLen = 3U;
  const std::size_t total_need = hdr_len + kAckDfLen + (hdr.crc_flag ? kPduCrcBytes : 0U);
  if (out.size() < total_need)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }
  out[hdr_len] = std::byte{static_cast<std::uint8_t>(DirectiveCode::kAck)};
  out[hdr_len + 1U] = std::byte{static_cast<std::uint8_t>(
      (static_cast<std::uint8_t>(ack.acked_directive) << 4U) | (subtype & 0x0FU))};
  out[hdr_len + 2U] = std::byte{static_cast<std::uint8_t>(
      (static_cast<std::uint8_t>(ack.condition) << kCondShift) |
      (static_cast<std::uint8_t>(ack.tx_status) & 0x03U))};
  return finalizePdu(out, hdr, kAckDfLen);
}

CfdpResult<std::size_t> encodeNakPdu(
    std::span<std::byte> out, PduHeader hdr, NakPdu const& nak) noexcept
{
  if (nak.segment_count > kMaxNakSegments)
  {
    return tl::unexpected(CfdpError::kInvalidField);
  }
  for (std::uint8_t i = 0U; i < nak.segment_count; ++i)
  {
    const auto& seg = nak.segments[i];
    const bool is_meta = (seg.start_offset == 0U) && (seg.end_offset == 0U);
    if (!is_meta && (seg.start_offset >= seg.end_offset))
    {
      return tl::unexpected(CfdpError::kInvalidField);
    }
  }
  hdr.pdu_type = PduType::kFileDirective;
  hdr.direction = Direction::kTowardSender;
  const std::size_t hdr_len = pduHeaderSize(hdr);
  const std::size_t df_len = 9U + (8U * static_cast<std::size_t>(nak.segment_count));
  const std::size_t total_need = hdr_len + df_len + (hdr.crc_flag ? kPduCrcBytes : 0U);
  if (out.size() < total_need)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }
  std::size_t pos = hdr_len;
  out[pos++] = std::byte{static_cast<std::uint8_t>(DirectiveCode::kNak)};
  putBe32(out, pos, nak.start_of_scope);
  pos += 4U;
  putBe32(out, pos, nak.end_of_scope);
  pos += 4U;
  for (std::uint8_t i = 0U; i < nak.segment_count; ++i)
  {
    putBe32(out, pos, nak.segments[i].start_offset);
    pos += 4U;
    putBe32(out, pos, nak.segments[i].end_offset);
    pos += 4U;
  }
  return finalizePdu(out, hdr, df_len);
}

CfdpResult<MetadataPdu> decodeMetadataData(
    std::span<const std::byte> data_field) noexcept
{
  if (data_field.size() < 8U)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  if (u8At(data_field, 0U) != static_cast<std::uint8_t>(DirectiveCode::kMetadata))
  {
    return tl::unexpected(CfdpError::kBadDirective);
  }
  MetadataPdu out{};
  const std::uint8_t flags = u8At(data_field, 1U);
  out.closure_requested = (flags & kMetadataClosureMask) != 0U;
  out.checksum_type = static_cast<ChecksumType>(flags & kChecksumMask);
  out.file_size = getBe32(data_field, 2U);

  std::size_t pos = 6U;
  if (!readLvName(data_field, &pos, &out.src_name) ||
      !readLvName(data_field, &pos, &out.dst_name))
  {
    return tl::unexpected(CfdpError::kTruncated);
  }

  while ((pos + 2U) <= data_field.size())
  {
    const std::uint8_t tlv_type = u8At(data_field, pos);
    const std::uint8_t tlv_len = u8At(data_field, pos + 1U);
    pos += 2U;
    if ((pos + tlv_len) > data_field.size())
    {
      return tl::unexpected(CfdpError::kTruncated);
    }
    if ((tlv_type == kTlvFilestoreRequest) && (tlv_len >= 2U))
    {
      std::size_t tpos = pos;
      const std::uint8_t act_byte = u8At(data_field, tpos++);
      FixedName fname{};
      if (readLvName(data_field.subspan(0U, pos + tlv_len), &tpos, &fname))
      {
        out.has_filestore_req = true;
        out.filestore_action = static_cast<FilestoreAction>(act_byte >> 4U);
        out.filestore_name = fname;
      }
    }
    pos += tlv_len;
  }
  return out;
}

CfdpResult<FileDataPdu> decodeFileData(
    std::span<const std::byte> data_field) noexcept
{
  if (data_field.size() < 4U)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  FileDataPdu out{};
  out.offset = getBe32(data_field, 0U);
  out.data = data_field.subspan(4U);
  return out;
}

CfdpResult<EofPdu> decodeEofData(
    std::span<const std::byte> data_field) noexcept
{
  if (data_field.size() < 10U)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  if (u8At(data_field, 0U) != static_cast<std::uint8_t>(DirectiveCode::kEof))
  {
    return tl::unexpected(CfdpError::kBadDirective);
  }
  EofPdu out{};
  out.condition = static_cast<ConditionCode>(u8At(data_field, 1U) >> kCondShift);
  out.checksum = getBe32(data_field, 2U);
  out.file_size = getBe32(data_field, 6U);
  return out;
}

CfdpResult<FinishedPdu> decodeFinishedData(
    std::span<const std::byte> data_field) noexcept
{
  if (data_field.size() < 2U)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  if (u8At(data_field, 0U) != static_cast<std::uint8_t>(DirectiveCode::kFinished))
  {
    return tl::unexpected(CfdpError::kBadDirective);
  }
  FinishedPdu out{};
  const std::uint8_t b1 = u8At(data_field, 1U);
  out.condition = static_cast<ConditionCode>(b1 >> kCondShift);
  out.data_complete = (b1 & kFinIncompleteBit) == 0U;
  out.file_status = static_cast<FileStatus>(b1 & kFinFileStatusMask);

  std::size_t pos = 2U;
  while ((pos + 2U) <= data_field.size())
  {
    const std::uint8_t tlv_type = u8At(data_field, pos);
    const std::uint8_t tlv_len = u8At(data_field, pos + 1U);
    pos += 2U;
    if ((pos + tlv_len) > data_field.size())
    {
      return tl::unexpected(CfdpError::kTruncated);
    }
    if ((tlv_type == kTlvFilestoreResponse) && (tlv_len >= 1U))
    {
      const std::uint8_t rs = u8At(data_field, pos);
      out.has_filestore_resp = true;
      out.filestore_action = static_cast<FilestoreAction>(rs >> 4U);
      out.filestore_status = static_cast<std::uint8_t>(rs & 0x0FU);
    }
    pos += tlv_len;
  }
  return out;
}

CfdpResult<AckPdu> decodeAckData(
    std::span<const std::byte> data_field) noexcept
{
  if (data_field.size() < 3U)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  if (u8At(data_field, 0U) != static_cast<std::uint8_t>(DirectiveCode::kAck))
  {
    return tl::unexpected(CfdpError::kBadDirective);
  }
  const std::uint8_t b1 = u8At(data_field, 1U);
  const std::uint8_t b2 = u8At(data_field, 2U);
  const auto acked = static_cast<DirectiveCode>(b1 >> 4U);
  if ((acked != DirectiveCode::kEof) && (acked != DirectiveCode::kFinished))
  {
    return tl::unexpected(CfdpError::kInvalidField);
  }
  AckPdu out{};
  out.acked_directive = acked;
  out.directive_subtype = static_cast<std::uint8_t>(b1 & 0x0FU);
  out.condition = static_cast<ConditionCode>(b2 >> kCondShift);
  out.tx_status = static_cast<TransactionStatus>(b2 & 0x03U);
  return out;
}

CfdpResult<NakPdu> decodeNakData(
    std::span<const std::byte> data_field) noexcept
{
  if (data_field.size() < 9U)
  {
    return tl::unexpected(CfdpError::kTruncated);
  }
  if (u8At(data_field, 0U) != static_cast<std::uint8_t>(DirectiveCode::kNak))
  {
    return tl::unexpected(CfdpError::kBadDirective);
  }
  const std::size_t rem = data_field.size() - 9U;
  if ((rem % 8U) != 0U)
  {
    return tl::unexpected(CfdpError::kBadLength);
  }
  const std::size_t count = rem / 8U;
  if (count > kMaxNakSegments)
  {
    return tl::unexpected(CfdpError::kBufferTooSmall);
  }
  NakPdu out{};
  out.start_of_scope = getBe32(data_field, 1U);
  out.end_of_scope = getBe32(data_field, 5U);
  out.segment_count = static_cast<std::uint8_t>(count);
  std::size_t pos = 9U;
  for (std::size_t i = 0U; i < count; ++i)
  {
    const std::uint32_t s = getBe32(data_field, pos);
    const std::uint32_t e = getBe32(data_field, pos + 4U);
    pos += 8U;
    const bool is_meta = (s == 0U) && (e == 0U);
    if (!is_meta && (s >= e))
    {
      return tl::unexpected(CfdpError::kInvalidField);
    }
    out.segments[i] = SegmentRequest{s, e};
  }
  return out;
}

}  // namespace starcom::cfdp
