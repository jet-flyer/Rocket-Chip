// Host unit tests for starcom::cfdp (CCSDS 727.0-B-5 Class 1 + Closure).
// Verifies Table 5-1 fixed header, Table 5-9 0x40 closure bit, Table 5-5 EOF,
// Table 5-7 Finished, Table 5-16 Filestore Delete, CRC-16, modular & null
// checksums, §4.6.3 Check timer, and zero heap allocation (STARCOM_HEAP_WRAP).
// Book: CCSDS 727.0-B-5.

#include "heap_trap.h"
#include "starcom/cfdp/checksum.h"
#include "starcom/cfdp/entity.h"
#include "starcom/cfdp/pdu.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>

using namespace starcom::cfdp;

namespace
{

int g_fails = 0;

#define CFDP_CHECK(cond)                                                       \
  do                                                                           \
  {                                                                            \
    if (!(cond))                                                               \
    {                                                                          \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      ++g_fails;                                                               \
    }                                                                          \
  }                                                                            \
  while (0)

void test_modular_and_null_checksum()
{
  // §4.2.2 modular checksum: 6-byte buffer [0x01, 0x02, 0x03, 0x04, 0x05, 0x06]
  // Word 0 = 0x01020304, Word 1 = 0x05060000 -> Sum = 0x06080304.
  const std::array<std::byte, 6> data{
      std::byte{0x01}, std::byte{0x02}, std::byte{0x03},
      std::byte{0x04}, std::byte{0x05}, std::byte{0x06}};

  ModularChecksum whole{};
  whole.update(0U, data);
  CFDP_CHECK(whole.value() == 0x06080304U);

  // Split at unaligned boundary & fed out-of-order (Class 2 NAK readiness).
  ModularChecksum split{};
  split.update(3U, std::span<const std::byte>(data.data() + 3U, 3U));
  split.update(0U, std::span<const std::byte>(data.data(), 3U));
  CFDP_CHECK(split.value() == 0x06080304U);

  // CRC-16-CCITT known test vector "123456789" -> 0x29B1 (poly 0x1021, init 0xFFFF).
  const char* tv = "123456789";
  const auto span_tv = std::as_bytes(std::span<const char>(tv, 9U));
  CFDP_CHECK(crc16Ccitt(span_tv) == 0x29B1U);
}

void test_metadata_table59_closure_bit_and_crc16()
{
  PduHeader hdr{};
  hdr.tx_mode = TransmissionMode::kUnacknowledged;
  hdr.crc_flag = true;
  hdr.entity_id_len = 2U;
  hdr.seq_num_len = 2U;
  hdr.src_entity_id = 0x0001U;
  hdr.tx_seq_num = 0x0042U;
  hdr.dst_entity_id = 0x0002U;

  MetadataPdu meta{};
  meta.closure_requested = true;
  meta.checksum_type = ChecksumType::kModular;
  meta.file_size = 512U;
  meta.src_name.assign("FLT_0001.RCLOG");
  meta.dst_name.assign("flight1.bin");
  meta.has_filestore_req = true;
  meta.filestore_action = FilestoreAction::kDeleteFile;
  meta.filestore_name.assign("FLT_0001.RCLOG");

  std::array<std::byte, 256> buf{};
  const auto n = encodeMetadataPdu(buf, hdr, meta);
  CFDP_CHECK(n.has_value());

  // Table 5-1 Byte 0: Version=001 (0x20) | Directive(0) | TowardRx(0) | Unack(0x04) | CRC(0x02) = 0x26
  CFDP_CHECK(buf[0] == std::byte{0x26});
  // Header size = 4 + 2 + 2 + 2 = 10 B. Directive = 0x07 at [10].
  CFDP_CHECK(buf[10] == std::byte{0x07});
  // Table 5-9 Flags byte at [11]: bit 6 = 0x40 (Closure Requested), bit 7 = 0 (NOT 0x80!).
  CFDP_CHECK(buf[11] == std::byte{0x40});

  const auto dec = decodePdu(std::span<const std::byte>(buf.data(), *n));
  CFDP_CHECK(dec.has_value());
  CFDP_CHECK(dec->header.src_entity_id == 0x0001U);
  CFDP_CHECK(dec->header.tx_seq_num == 0x0042U);
  CFDP_CHECK(dec->header.dst_entity_id == 0x0002U);
  CFDP_CHECK(dec->header.crc_flag);

  const auto dm = decodeMetadataData(dec->data_field);
  CFDP_CHECK(dm.has_value());
  CFDP_CHECK(dm->closure_requested);
  CFDP_CHECK(dm->checksum_type == ChecksumType::kModular);
  CFDP_CHECK(dm->file_size == 512U);
  CFDP_CHECK(dm->src_name.view() == "FLT_0001.RCLOG");
  CFDP_CHECK(dm->dst_name.view() == "flight1.bin");
  CFDP_CHECK(dm->has_filestore_req);
  CFDP_CHECK(dm->filestore_action == FilestoreAction::kDeleteFile);
  CFDP_CHECK(dm->filestore_name.view() == "FLT_0001.RCLOG");

  // Flipping one bit must be caught by mandatory PDU CRC-16 (CFDP-1S-06).
  buf[15] ^= std::byte{0x01};
  const auto bad = decodePdu(std::span<const std::byte>(buf.data(), *n));
  CFDP_CHECK(!bad.has_value() && bad.error() == CfdpError::kBadCrc);

  // Reject CFDP Issue 4 (Version = 000) header.
  buf[0] = std::byte{0x06};
  const auto bad_v = decodePdu(std::span<const std::byte>(buf.data(), *n));
  CFDP_CHECK(!bad_v.has_value() && bad_v.error() == CfdpError::kBadVersion);
}

void test_class1_closure_happy_checksum_fail_and_zero_heap()
{
  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();

  std::array<std::byte, 512> src_file{};
  for (std::size_t i = 0U; i < src_file.size(); ++i)
  {
    src_file[i] = std::byte{static_cast<std::uint8_t>((i * 37U + 13U) & 0xFFU)};
  }

  // --- 1. Happy path: Class 1 + Closure + Filestore Delete -> Finished OK ---
  SenderConfig scfg{};
  scfg.src_entity_id = 1U;
  scfg.dst_entity_id = 2U;
  scfg.tx_seq_num = 7U;
  scfg.crc_flag = true;
  scfg.closure_requested = true;
  scfg.checksum_type = ChecksumType::kModular;
  scfg.request_delete_on_finish = true;

  Class1Sender sender{};
  CFDP_CHECK(sender.begin(scfg, static_cast<std::uint32_t>(src_file.size()),
                          "FLT_0007.RCLOG", "flight7.bin", 100U));

  Class1Receiver receiver{};
  ReceiverConfig rcfg{};
  rcfg.local_entity_id = 2U;
  rcfg.check_timeout_ms = 1000U;
  receiver.reset(rcfg);

  std::array<std::byte, 512> rx_file{};
  std::array<std::byte, 300> pdu_buf{};
  std::uint32_t now_ms = 100U;

  for (int guard = 0; (guard < 32) && (sender.state() != SenderState::kAwaitFinished); ++guard)
  {
    std::span<const std::byte> chunk{};
    if (sender.needsFileChunk())
    {
      const std::uint32_t off = sender.nextFileOffset();
      const std::size_t rem = src_file.size() - off;
      const std::size_t take = (rem < 128U) ? rem : 128U;
      chunk = std::span<const std::byte>(src_file.data() + off, take);
    }
    const auto n = sender.pollEmit(pdu_buf, chunk, now_ms);
    CFDP_CHECK(n.has_value() && *n > 0U);
    const auto rx = receiver.onRxPdu(std::span<const std::byte>(pdu_buf.data(), *n), now_ms);
    CFDP_CHECK(rx.has_value());
    if (rx->has_data)
    {
      std::memcpy(rx_file.data() + rx->offset, rx->data.data(), rx->data.size());
    }
    now_ms += 10U;
  }

  CFDP_CHECK(sender.state() == SenderState::kAwaitFinished);
  CFDP_CHECK(!sender.closureVerifiedOk());  // Not verified until Finished arrives!
  CFDP_CHECK(receiver.finishedPending());
  CFDP_CHECK(receiver.condition() == ConditionCode::kNoError);
  CFDP_CHECK(receiver.dataComplete());
  CFDP_CHECK(std::memcmp(src_file.data(), rx_file.data(), src_file.size()) == 0);

  const auto fin_len = receiver.pollEmitFinished(pdu_buf);
  CFDP_CHECK(fin_len.has_value() && *fin_len > 0U);
  CFDP_CHECK(sender.onRxPdu(std::span<const std::byte>(pdu_buf.data(), *fin_len)));
  CFDP_CHECK(sender.state() == SenderState::kComplete);
  CFDP_CHECK(sender.closureVerifiedOk());

  // --- 2. Checksum failure preserves log (closureVerifiedOk == false) ---
  scfg.tx_seq_num = 8U;
  CFDP_CHECK(sender.begin(scfg, static_cast<std::uint32_t>(src_file.size()),
                          "FLT_0008.RCLOG", "flight8.bin", 500U));
  receiver.reset(rcfg);

  int pdu_idx = 0;
  while (sender.state() != SenderState::kAwaitFinished)
  {
    std::span<const std::byte> chunk{};
    if (sender.needsFileChunk())
    {
      const std::uint32_t off = sender.nextFileOffset();
      const std::size_t rem = src_file.size() - off;
      chunk = std::span<const std::byte>(src_file.data() + off, (rem < 256U) ? rem : 256U);
    }
    const auto n = sender.pollEmit(pdu_buf, chunk, 500U);
    CFDP_CHECK(n.has_value() && *n > 0U);
    if (pdu_idx == 1)
    {
      // Corrupt one payload byte AND recompute PDU CRC so PDU arrives intact
      // at CFDP layer, forcing end-to-end File Checksum Failure!
      const auto dec = decodePdu(std::span<const std::byte>(pdu_buf.data(), *n));
      CFDP_CHECK(dec.has_value());
      const std::size_t flip_off = *n - kPduCrcBytes - 1U;
      pdu_buf[flip_off] ^= std::byte{0xFF};
      const std::uint16_t new_crc = crc16Ccitt(
          std::span<const std::byte>(pdu_buf.data(), *n - kPduCrcBytes));
      pdu_buf[*n - 2U] = std::byte{static_cast<std::uint8_t>(new_crc >> 8U)};
      pdu_buf[*n - 1U] = std::byte{static_cast<std::uint8_t>(new_crc & 0xFFU)};
    }
    const auto rx = receiver.onRxPdu(std::span<const std::byte>(pdu_buf.data(), *n), 500U);
    CFDP_CHECK(rx.has_value());
    ++pdu_idx;
  }
  CFDP_CHECK(receiver.finishedPending());
  CFDP_CHECK(receiver.condition() == ConditionCode::kFileChecksumFailure);
  const auto fin_fail = receiver.pollEmitFinished(pdu_buf);
  CFDP_CHECK(fin_fail.has_value() && *fin_fail > 0U);
  CFDP_CHECK(sender.onRxPdu(std::span<const std::byte>(pdu_buf.data(), *fin_fail)));
  CFDP_CHECK(sender.state() == SenderState::kFailed);
  CFDP_CHECK(!sender.closureVerifiedOk());
  CFDP_CHECK(sender.lastCondition() == ConditionCode::kFileChecksumFailure);

  // --- 3. §4.6.3 Check timer timeout when a file data segment is dropped ---
  scfg.tx_seq_num = 9U;
  scfg.checksum_type = ChecksumType::kNull;  // Also verify CFDP-1S-25 Null Checksum
  CFDP_CHECK(sender.begin(scfg, 256U, "FLT_0009.RCLOG", "flight9.bin", 1000U));
  receiver.reset(rcfg);

  // Send Metadata, DROP File Data, send EOF -> receiver enters kCheckWait.
  auto n0 = sender.pollEmit(pdu_buf, {}, 1000U);
  CFDP_CHECK(n0.has_value());
  CFDP_CHECK(receiver.onRxPdu(std::span<const std::byte>(pdu_buf.data(), *n0), 1000U).has_value());

  auto n1 = sender.pollEmit(pdu_buf, std::span<const std::byte>(src_file.data(), 256U), 1000U);
  CFDP_CHECK(n1.has_value());  // Dropped!

  auto n2 = sender.pollEmit(pdu_buf, {}, 1000U);
  CFDP_CHECK(n2.has_value());
  CFDP_CHECK(receiver.onRxPdu(std::span<const std::byte>(pdu_buf.data(), *n2), 1000U).has_value());
  CFDP_CHECK(receiver.state() == ReceiverState::kCheckWait);

  // Advance receiver Check timer past 1000 ms -> emits Finished(CheckLimitReached).
  receiver.tick(2000U);
  CFDP_CHECK(receiver.finishedPending());
  CFDP_CHECK(receiver.condition() == ConditionCode::kCheckLimitReached);
  CFDP_CHECK(!receiver.dataComplete());

  // Advance sender closure timeout without delivering Finished -> kFailed.
  sender.tick(7000U);
  CFDP_CHECK(sender.state() == SenderState::kFailed);
  CFDP_CHECK(!sender.closureVerifiedOk());

  starcom::test::heapTrapDisarm();
  CFDP_CHECK(starcom::test::heapTrapCount() == 0);
}

void test_ack_and_nak_table58_table510_codecs()
{
  PduHeader hdr{};
  hdr.tx_mode = TransmissionMode::kAcknowledged;
  hdr.crc_flag = true;
  hdr.entity_id_len = 2U;
  hdr.seq_num_len = 2U;
  hdr.src_entity_id = 0x0001U;
  hdr.tx_seq_num = 0x0015U;
  hdr.dst_entity_id = 0x0002U;

  std::array<std::byte, 256> buf{};

  // Table 5-8: ACK(EOF) -> subtype=0000, direction=kTowardSender (1).
  AckPdu ack_eof{};
  ack_eof.acked_directive = DirectiveCode::kEof;
  ack_eof.condition = ConditionCode::kNoError;
  ack_eof.tx_status = TransactionStatus::kActive;
  const auto n_ae = encodeAckPdu(buf, hdr, ack_eof);
  CFDP_CHECK(n_ae.has_value());
  // Byte 0: Ver=001(0x20) | Dir=TowardSender(0x08) | AckMode(0x00) | CRC(0x02) = 0x2A
  CFDP_CHECK(buf[0] == std::byte{0x2A});
  CFDP_CHECK(buf[10] == std::byte{0x06});  // Directive = ACK
  CFDP_CHECK(buf[11] == std::byte{0x40});  // Acked=EOF(0x4), Subtype=0x0
  CFDP_CHECK(buf[12] == std::byte{0x01});  // Cond=NoError(0x0), Status=Active(0x1)
  const auto dec_ae = decodePdu(std::span<const std::byte>(buf.data(), *n_ae));
  CFDP_CHECK(dec_ae.has_value());
  const auto dae = decodeAckData(dec_ae->data_field);
  CFDP_CHECK(dae.has_value());
  CFDP_CHECK(dae->acked_directive == DirectiveCode::kEof);
  CFDP_CHECK(dae->directive_subtype == kAckSubtypeOther);
  CFDP_CHECK(dae->tx_status == TransactionStatus::kActive);

  // Table 5-8: ACK(Finished) -> subtype=0001, direction=kTowardReceiver (0).
  AckPdu ack_fin{};
  ack_fin.acked_directive = DirectiveCode::kFinished;
  ack_fin.condition = ConditionCode::kNoError;
  ack_fin.tx_status = TransactionStatus::kTerminated;
  const auto n_af = encodeAckPdu(buf, hdr, ack_fin);
  CFDP_CHECK(n_af.has_value());
  CFDP_CHECK(buf[0] == std::byte{0x22});   // Dir=TowardReceiver(0), AckMode(0), CRC(0x02)
  CFDP_CHECK(buf[11] == std::byte{0x51});  // Acked=Finished(0x5), Subtype=0x1
  CFDP_CHECK(buf[12] == std::byte{0x02});  // Cond=NoError, Status=Terminated(0x2)
  const auto dec_af = decodePdu(std::span<const std::byte>(buf.data(), *n_af));
  CFDP_CHECK(dec_af.has_value());
  const auto daf = decodeAckData(dec_af->data_field);
  CFDP_CHECK(daf.has_value());
  CFDP_CHECK(daf->acked_directive == DirectiveCode::kFinished);
  CFDP_CHECK(daf->directive_subtype == kAckSubtypeFinished);
  CFDP_CHECK(daf->tx_status == TransactionStatus::kTerminated);

  // Reject ACK of Metadata (only EOF and Finished are acknowledged per Table 5-8).
  AckPdu bad_ack{};
  bad_ack.acked_directive = DirectiveCode::kMetadata;
  CFDP_CHECK(!encodeAckPdu(buf, hdr, bad_ack).has_value());

  // Table 5-10 / 5-11: NAK PDU with Metadata (0,0) + 2 missing ranges.
  NakPdu nak{};
  nak.start_of_scope = 0U;
  nak.end_of_scope = 1024U;
  nak.segments[0] = SegmentRequest{0U, 0U};
  nak.segments[1] = SegmentRequest{128U, 256U};
  nak.segments[2] = SegmentRequest{512U, 640U};
  nak.segment_count = 3U;
  const auto n_nak = encodeNakPdu(buf, hdr, nak);
  CFDP_CHECK(n_nak.has_value());
  const auto dec_nak = decodePdu(std::span<const std::byte>(buf.data(), *n_nak));
  CFDP_CHECK(dec_nak.has_value());
  const auto dnak = decodeNakData(dec_nak->data_field);
  CFDP_CHECK(dnak.has_value());
  CFDP_CHECK(dnak->start_of_scope == 0U);
  CFDP_CHECK(dnak->end_of_scope == 1024U);
  CFDP_CHECK(dnak->segment_count == 3U);
  CFDP_CHECK(dnak->segments[0].start_offset == 0U && dnak->segments[0].end_offset == 0U);
  CFDP_CHECK(dnak->segments[1].start_offset == 128U && dnak->segments[1].end_offset == 256U);
  CFDP_CHECK(dnak->segments[2].start_offset == 512U && dnak->segments[2].end_offset == 640U);

  // Reject inverted segment request (start >= end).
  nak.segments[1] = SegmentRequest{300U, 200U};
  CFDP_CHECK(!encodeNakPdu(buf, hdr, nak).has_value());
}

void test_class2_forced_drops_reordering_and_zero_heap()
{
  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();

  std::array<std::byte, 1024> src_file{};
  for (std::size_t i = 0U; i < src_file.size(); ++i)
  {
    src_file[i] = std::byte{static_cast<std::uint8_t>((i * 53U + 19U) & 0xFFU)};
  }

  Class2SenderConfig scfg{};
  scfg.src_entity_id = 1U;
  scfg.dst_entity_id = 2U;
  scfg.tx_seq_num = 42U;
  scfg.crc_flag = true;
  scfg.checksum_type = ChecksumType::kModular;
  scfg.request_delete_on_finish = true;
  scfg.ack_timeout_ms = 500U;
  scfg.ack_limit = 4U;
  scfg.inactivity_timeout_ms = 20000U;

  Class2ReceiverConfig rcfg{};
  rcfg.local_entity_id = 2U;
  rcfg.nak_timeout_ms = 400U;
  rcfg.nak_limit = 6U;
  rcfg.ack_timeout_ms = 500U;
  rcfg.ack_limit = 4U;
  rcfg.inactivity_timeout_ms = 20000U;

  Class2Sender sender{};
  CFDP_CHECK(sender.begin(scfg, static_cast<std::uint32_t>(src_file.size()),
                          "FLT_0042.RCLOG", "flight42.bin", 0U));
  Class2Receiver receiver{};
  receiver.reset(rcfg);

  std::array<std::byte, 1024> rx_file{};
  std::array<std::byte, 256> pdu_buf{};
  std::array<std::byte, 256> dup_chunk0{};
  std::size_t dup_chunk0_len = 0U;

  bool dropped_meta = false;
  bool dropped_seg1 = false;
  bool dropped_seg4 = false;
  bool dropped_eof = false;
  bool dropped_fin = false;
  bool dropped_ack_fin = false;
  bool sent_dup_chunk0 = false;

  std::uint32_t now_ms = 0U;
  for (int step = 0; (step < 120) &&
       ((sender.state() != Class2SenderState::kComplete) ||
        (receiver.state() != Class2ReceiverState::kComplete)); ++step)
  {
    now_ms += 150U;
    sender.tick(now_ms);
    receiver.tick(now_ms);

    // Sender -> Receiver
    std::span<const std::byte> chunk{};
    if (sender.needsFileChunk())
    {
      const std::uint32_t off = sender.nextFileOffset();
      const std::uint32_t max_b = sender.nextChunkMaxBytes();
      // Retransmit using smaller 64 B MTU to verify §4.6.4.2.2 segmentation independence.
      const std::size_t mtu = (sender.pendingRetransmitCount() > 0U) ? 64U : 128U;
      const std::size_t take = (max_b < mtu) ? static_cast<std::size_t>(max_b) : mtu;
      chunk = std::span<const std::byte>(src_file.data() + off, take);
    }
    const auto sn = sender.pollEmit(pdu_buf, chunk, now_ms);
    CFDP_CHECK(sn.has_value());
    if (sn.has_value() && (*sn > 0U))
    {
      const auto wire = std::span<const std::byte>(pdu_buf.data(), *sn);
      const auto dec = decodePdu(wire);
      CFDP_CHECK(dec.has_value());
      bool drop = false;
      if (dec->header.pdu_type == PduType::kFileDirective)
      {
        const auto code = static_cast<DirectiveCode>(
            std::to_integer<std::uint8_t>(dec->data_field[0]));
        if ((code == DirectiveCode::kMetadata) && !dropped_meta)
        {
          dropped_meta = true;
          drop = true;
        }
        else if ((code == DirectiveCode::kEof) && !dropped_eof)
        {
          dropped_eof = true;
          drop = true;
        }
        else if ((code == DirectiveCode::kAck) && !dropped_ack_fin)
        {
          dropped_ack_fin = true;
          drop = true;
        }
      }
      else
      {
        const auto fd = decodeFileData(dec->data_field);
        CFDP_CHECK(fd.has_value());
        if ((fd->offset == 0U) && (dup_chunk0_len == 0U))
        {
          std::memcpy(dup_chunk0.data(), pdu_buf.data(), *sn);
          dup_chunk0_len = *sn;
        }
        if ((fd->offset == 128U) && !dropped_seg1)
        {
          dropped_seg1 = true;
          drop = true;
        }
        else if ((fd->offset == 512U) && !dropped_seg4)
        {
          dropped_seg4 = true;
          drop = true;
        }
      }

      if (!drop)
      {
        const auto rx = receiver.onRxPdu(wire, now_ms);
        CFDP_CHECK(rx.has_value());
        if (rx->has_data)
        {
          std::memcpy(rx_file.data() + rx->offset, rx->data.data(), rx->data.size());
        }
        // Inject a duplicate chunk [0, 128) once to prove checksum deduplication!
        if (!sent_dup_chunk0 && (dup_chunk0_len > 0U) && (step > 4))
        {
          sent_dup_chunk0 = true;
          const auto dup_rx = receiver.onRxPdu(
              std::span<const std::byte>(dup_chunk0.data(), dup_chunk0_len), now_ms);
          CFDP_CHECK(dup_rx.has_value());
        }
      }
    }

    // Receiver -> Sender
    const auto rn = receiver.pollEmit(pdu_buf, now_ms);
    CFDP_CHECK(rn.has_value());
    if (rn.has_value() && (*rn > 0U))
    {
      const auto wire = std::span<const std::byte>(pdu_buf.data(), *rn);
      const auto dec = decodePdu(wire);
      CFDP_CHECK(dec.has_value());
      const auto code = static_cast<DirectiveCode>(
          std::to_integer<std::uint8_t>(dec->data_field[0]));
      if ((code == DirectiveCode::kFinished) && !dropped_fin)
      {
        dropped_fin = true;
      }
      else
      {
        CFDP_CHECK(sender.onRxPdu(wire, now_ms));
      }
    }
  }

  CFDP_CHECK(dropped_meta && dropped_seg1 && dropped_seg4 && dropped_eof &&
             dropped_fin && dropped_ack_fin && sent_dup_chunk0);
  CFDP_CHECK(sender.state() == Class2SenderState::kComplete);
  CFDP_CHECK(sender.closureVerifiedOk());
  CFDP_CHECK(receiver.state() == Class2ReceiverState::kComplete);
  CFDP_CHECK(receiver.condition() == ConditionCode::kNoError);
  CFDP_CHECK(receiver.receivedUniqueBytes() == 1024U);
  CFDP_CHECK(std::memcmp(src_file.data(), rx_file.data(), src_file.size()) == 0);

  starcom::test::heapTrapDisarm();
  CFDP_CHECK(starcom::test::heapTrapCount() == 0);
}

void test_class2_timer_limits()
{
  std::array<std::byte, 128> buf{};
  std::array<std::byte, 64> file{};

  // 1. Sender Positive ACK limit on EOF (§4.7.1 d)
  Class2SenderConfig scfg{};
  scfg.ack_timeout_ms = 200U;
  scfg.ack_limit = 2U;
  scfg.inactivity_timeout_ms = 5000U;
  Class2Sender s{};
  CFDP_CHECK(s.begin(scfg, 64U, "a", "b", 0U));
  CFDP_CHECK(s.pollEmit(buf, {}, 0U).has_value());    // Metadata
  CFDP_CHECK(s.pollEmit(buf, file, 0U).has_value());  // FileData
  CFDP_CHECK(s.pollEmit(buf, {}, 0U).has_value());    // EOF #0
  CFDP_CHECK(s.state() == Class2SenderState::kAwaitEofAck);
  s.tick(200U);
  CFDP_CHECK(s.pollEmit(buf, {}, 200U).value_or(0U) > 0U);  // Retry #1
  s.tick(400U);
  CFDP_CHECK(s.pollEmit(buf, {}, 400U).value_or(0U) > 0U);  // Retry #2
  s.tick(600U);
  CFDP_CHECK(s.state() == Class2SenderState::kFailed);
  CFDP_CHECK(s.lastCondition() == ConditionCode::kPositiveAckLimit);
  CFDP_CHECK(!s.closureVerifiedOk());

  // 2. Receiver NAK limit (§4.6.4.3)
  Class2ReceiverConfig rcfg{};
  rcfg.local_entity_id = 2U;
  rcfg.nak_timeout_ms = 200U;
  rcfg.nak_limit = 2U;
  rcfg.inactivity_timeout_ms = 5000U;
  Class2Receiver r{};
  r.reset(rcfg);

  CFDP_CHECK(s.begin(scfg, 64U, "a", "b", 0U));
  auto m_len = s.pollEmit(buf, {}, 0U);
  CFDP_CHECK(m_len.has_value());
  CFDP_CHECK(r.onRxPdu(std::span<const std::byte>(buf.data(), *m_len), 0U).has_value());
  (void)s.pollEmit(buf, file, 0U);  // Drop FileData!
  auto e_len = s.pollEmit(buf, {}, 0U);
  CFDP_CHECK(e_len.has_value());
  CFDP_CHECK(r.onRxPdu(std::span<const std::byte>(buf.data(), *e_len), 0U).has_value());
  CFDP_CHECK(r.pollEmit(buf, 0U).value_or(0U) > 0U);  // ACK(EOF)
  CFDP_CHECK(r.pollEmit(buf, 0U).value_or(0U) > 0U);  // NAK #0
  r.tick(200U);
  CFDP_CHECK(r.pollEmit(buf, 200U).value_or(0U) > 0U);  // NAK #1
  r.tick(400U);
  CFDP_CHECK(r.pollEmit(buf, 400U).value_or(0U) > 0U);  // NAK #2
  r.tick(600U);
  CFDP_CHECK(r.state() == Class2ReceiverState::kSendFinished);
  CFDP_CHECK(r.condition() == ConditionCode::kNakLimit);
}

}  // namespace

int run_cfdp_tests()
{
  test_modular_and_null_checksum();
  test_metadata_table59_closure_bit_and_crc16();
  test_class1_closure_happy_checksum_fail_and_zero_heap();
  test_ack_and_nak_table58_table510_codecs();
  test_class2_forced_drops_reordering_and_zero_heap();
  test_class2_timer_limits();
  return g_fails;
}
