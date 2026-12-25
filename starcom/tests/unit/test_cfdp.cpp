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

}  // namespace

int run_cfdp_tests()
{
  test_modular_and_null_checksum();
  test_metadata_table59_closure_bit_and_crc16();
  test_class1_closure_happy_checksum_fail_and_zero_heap();
  return g_fails;
}
