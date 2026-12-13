// Host checks for the Space Packet codec.
// This file owns the check-fail count.
// No protocol state.
// Book: none.

// IVP increment 0+1 - Space Packet (docs/TESTING.md, docs/IVP.md)
// Accept: sp-idle; v3-one-sp-n (PLTU 18+N)
// Reject: sp-too-short, sp-pvn, buffer_too_small

#include "heap_trap.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/ccsds/space_packet_service.h"
#include "starcom/ccsds/v3.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

using starcom::ccsds::Apid;
using starcom::ccsds::decodePltu;
using starcom::ccsds::decodeSpacePacket;
using starcom::ccsds::decodeV3;
using starcom::ccsds::encodePltu;
using starcom::ccsds::encodeSpacePacket;
using starcom::ccsds::encodeV3;
using starcom::ccsds::Error;
using starcom::ccsds::kIdleApid;
using starcom::ccsds::kSpacePacketHeaderSize;
using starcom::ccsds::kSpacePacketMinSize;
using starcom::ccsds::OctetStringRequest;
using starcom::ccsds::ServiceType;
using starcom::ccsds::SpacePacketEndpoint;
using starcom::ccsds::SpacePacketFields;
using starcom::ccsds::V3Fields;

namespace
{

int g_fails = 0;

#define CHECK(cond)                                                            \
  do                                                                           \
  {                                                                            \
    if (!(cond))                                                               \
    {                                                                          \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      ++g_fails;                                                               \
    }                                                                          \
  }                                                                            \
  while (0)

std::span<const std::byte> asSpan(const auto& a)
{
  return std::span<const std::byte>(a.data(), a.size());
}

void test_sp_idle()
{
  // IVP sp-idle: APID all-ones, secondary header 0
  SpacePacketFields f{};
  f.apid = kIdleApid;
  f.seq_flags = 0b11;
  const std::array<std::byte, 1> data{std::byte{0x00}};
  std::array<std::byte, 16> out{};
  const auto n = encodeSpacePacket(out, f, asSpan(data));
  CHECK(n.has_value());
  CHECK(*n == kSpacePacketMinSize);
  CHECK(out[0] == std::byte{0x07});
  CHECK(out[1] == std::byte{0xFF});
  CHECK(out[2] == std::byte{0xC0});
  CHECK(out[3] == std::byte{0x00});
  CHECK(out[4] == std::byte{0x00});
  CHECK(out[5] == std::byte{0x00});
  CHECK(out[6] == std::byte{0x00});

  const auto v = decodeSpacePacket(std::span<const std::byte>(out.data(), *n));
  CHECK(v.has_value());
  CHECK(!v->fields.telecommand);
  CHECK(!v->fields.secondary_header);
  CHECK(v->fields.apid == kIdleApid);
  CHECK(v->fields.seq_flags == 0b11);
  CHECK(v->data.size() == 1u);

  // 133.0-B-2 section 4.1.3.3.3.4: a set flag is still forced off for APID 0x7FF.
  f.secondary_header = true;
  const auto forced = encodeSpacePacket(out, f, asSpan(data));
  CHECK(forced.has_value());
  CHECK(out[0] == std::byte{0x07});
  const auto fv =
      decodeSpacePacket(std::span<const std::byte>(out.data(), *forced));
  CHECK(fv.has_value());
  CHECK(!fv->fields.secondary_header);
  CHECK(fv->fields.apid == kIdleApid);
}

void test_roundtrip()
{
  SpacePacketFields f{};
  f.telecommand = true;
  f.secondary_header = true;
  f.apid = Apid{0x123};
  f.seq_flags = 0b01;
  f.seq_count = 0x2ABC;
  const std::array<std::byte, 3> data{std::byte{0xAA}, std::byte{0xBB},
                                      std::byte{0xCC}};
  std::array<std::byte, 32> out{};
  const auto n = encodeSpacePacket(out, f, asSpan(data));
  CHECK(n.has_value());
  CHECK(*n == 9u);
  const auto v = decodeSpacePacket(std::span<const std::byte>(out.data(), *n));
  CHECK(v.has_value());
  CHECK(v->fields.telecommand);
  CHECK(v->fields.secondary_header);
  CHECK(v->fields.apid == Apid{0x123});
  CHECK(v->fields.seq_flags == 0b01);
  CHECK(v->fields.seq_count == 0x2ABC);
  CHECK(v->data.size() == 3u);
  CHECK(v->data[0] == std::byte{0xAA});
}

void test_reject_sp_too_short()
{
  // IVP sp-too-short
  const auto empty = decodeSpacePacket({});
  CHECK(!empty.has_value());
  CHECK(empty.error() == Error::sp_too_short);

  std::array<std::byte, 6> hdr_only{};
  const auto six = decodeSpacePacket(asSpan(hdr_only));
  CHECK(!six.has_value());
  CHECK(six.error() == Error::sp_too_short);

  // C = 1 implies 2 data octets; only 1 present after header
  std::array<std::byte, 7> claims_two{
      std::byte{0x00}, std::byte{0x00}, std::byte{0xC0}, std::byte{0x00},
      std::byte{0x00}, std::byte{0x01}, std::byte{0x00}};
  const auto cut = decodeSpacePacket(asSpan(claims_two));
  CHECK(!cut.has_value());
  CHECK(cut.error() == Error::sp_too_short);

  SpacePacketFields f{};
  std::array<std::byte, 16> out{};
  const auto enc = encodeSpacePacket(out, f, {});
  CHECK(!enc.has_value());
  CHECK(enc.error() == Error::sp_too_short);
}

void test_reject_sp_pvn()
{
  // IVP sp-pvn
  std::array<std::byte, 7> pkt{
      std::byte{0x20}, std::byte{0x00}, std::byte{0xC0}, std::byte{0x00},
      std::byte{0x00}, std::byte{0x00}, std::byte{0x00}};  // PVN 001
  const auto r = decodeSpacePacket(asSpan(pkt));
  CHECK(!r.has_value());
  CHECK(r.error() == Error::sp_pvn);
}

void test_encode_buffer_too_small()
{
  SpacePacketFields f{};
  const std::array<std::byte, 1> data{std::byte{0x00}};
  std::array<std::byte, 6> too_small{};
  const auto r = encodeSpacePacket(too_small, f, asSpan(data));
  CHECK(!r.has_value());
  CHECK(r.error() == Error::buffer_too_small);
}

void test_v3_one_sp_n()
{
  // IVP v3-one-sp-n: PLTU = 18+N
  constexpr std::size_t n_user = 4;
  SpacePacketFields sp{};
  sp.apid = Apid{0x042};
  const std::array<std::byte, n_user> user{std::byte{1}, std::byte{2},
                                           std::byte{3}, std::byte{4}};
  std::array<std::byte, 32> packet{};
  const auto pn = encodeSpacePacket(packet, sp, asSpan(user));
  CHECK(pn.has_value());
  CHECK(*pn == kSpacePacketHeaderSize + n_user);

  V3Fields v3{};
  v3.dfc_id = 0;  // integer packets
  std::array<std::byte, 64> frame{};
  const auto fn =
      encodeV3(frame, v3, std::span<const std::byte>(packet.data(), *pn));
  CHECK(fn.has_value());
  CHECK(*fn == 5 + *pn);

  std::array<std::byte, 80> pltu{};
  const auto plen =
      encodePltu(pltu, std::span<const std::byte>(frame.data(), *fn));
  CHECK(plen.has_value());
  CHECK(*plen == 18 + n_user);

  const auto env = decodePltu(std::span<const std::byte>(pltu.data(), *plen));
  CHECK(env.has_value());
  const auto vf = decodeV3(env->frame);
  CHECK(vf.has_value());
  const auto spv = decodeSpacePacket(vf->data);
  CHECK(spv.has_value());
  CHECK(spv->fields.apid == Apid{0x042});
  CHECK(spv->data.size() == n_user);
}

void test_heap()
{
  SpacePacketFields f{};
  const std::array<std::byte, 1> data{std::byte{0x00}};
  std::array<std::byte, 16> out{};
  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();
  const auto n = encodeSpacePacket(out, f, asSpan(data));
  if (n.has_value())
  {
    (void)decodeSpacePacket(std::span<const std::byte>(out.data(), *n));
  }
  starcom::test::heapTrapDisarm();
  CHECK(n.has_value());
  CHECK(starcom::test::heapTrapCount() == 0);
}

void test_endpoint_bounded_and_gap_tracking()
{
  // T1-F: bounded MCU footprint (safe on a 4 KiB stack).
  static_assert(sizeof(SpacePacketEndpoint<4>) <= 64u);

  SpacePacketEndpoint<2> ep{};
  constexpr Apid kNav{0x001};
  constexpr Apid kCmd{0x003};
  constexpr Apid kExtra{0x006};
  CHECK(ep.registerPath(kNav, ServiceType::octet_string));
  CHECK(ep.registerPath(kCmd, ServiceType::packet));
  CHECK(!ep.registerPath(kExtra, ServiceType::octet_string));

  const std::array<std::byte, 2> payload{std::byte{0x12}, std::byte{0x34}};
  std::array<std::byte, 16> wire{};
  OctetStringRequest req{};
  req.octets = asSpan(payload);
  req.apid = kNav;
  req.secondary_header = true;

  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();

  // TX increments per-APID mod 16384; unregistered APID rejected with sp_sap.
  const auto n0 = ep.octetStringRequest(wire, req);
  CHECK(n0.has_value());
  CHECK(ep.txCount(kNav) == 1u);
  CHECK(ep.txCount(kCmd) == 0u);
  req.apid = kExtra;
  const auto unreg = ep.octetStringRequest(wire, req);
  CHECK(!unreg.has_value() && unreg.error() == Error::sp_sap);

  // Re-registering preserves sequence counters (133.0-B-2 4.1.3.4.3.4).
  CHECK(ep.registerPath(kNav, ServiceType::octet_string));
  CHECK(ep.txCount(kNav) == 1u);

  // RX continuity, Data Loss Indicator (3.4.2.4 / 4.3.2.2), and reboot resync.
  SpacePacketFields f{};
  f.apid = kNav;
  f.seq_flags = 0b11;
  f.seq_count = 0;
  auto len = encodeSpacePacket(wire, f, asSpan(payload));
  CHECK(len.has_value());
  auto rx = ep.octetStringIndication(std::span<const std::byte>(wire.data(), *len));
  CHECK(rx.has_value() && !rx->data_loss && rx->lost_count == 0u);
  CHECK(ep.rxExpect(kNav) == 1u && ep.rxLost(kNav) == 0u);

  // Skip seq 1 and 2 -> gap of 2 reported as Data Loss Indicator.
  f.seq_count = 3;
  len = encodeSpacePacket(wire, f, asSpan(payload));
  CHECK(len.has_value());
  rx = ep.octetStringIndication(std::span<const std::byte>(wire.data(), *len));
  CHECK(rx.has_value() && rx->data_loss && rx->lost_count == 2u);
  CHECK(ep.rxExpect(kNav) == 4u && ep.rxLost(kNav) == 2u);

  // Peer reboot reset to seq 0 (backward jump >= 8192): resync, no wrap loss.
  f.seq_count = 0;
  len = encodeSpacePacket(wire, f, asSpan(payload));
  CHECK(len.has_value());
  rx = ep.octetStringIndication(std::span<const std::byte>(wire.data(), *len));
  CHECK(rx.has_value() && !rx->data_loss && rx->lost_count == 0u);
  CHECK(ep.rxExpect(kNav) == 1u && ep.rxLost(kNav) == 2u);

  // Packet Service path demuxes intact without modifying Octet String loss.
  f.apid = kCmd;
  f.telecommand = true;
  f.seq_count = 9;
  len = encodeSpacePacket(wire, f, asSpan(payload));
  CHECK(len.has_value());
  const auto demux = ep.packetReception(std::span<const std::byte>(wire.data(), *len));
  CHECK(demux.has_value() && demux->service == ServiceType::packet);
  CHECK(demux->octets.size() == *len && !demux->data_loss);

  starcom::test::heapTrapDisarm();
  CHECK(starcom::test::heapTrapCount() == 0);
}

}  // namespace

int run_space_packet_tests()
{
  test_sp_idle();
  test_roundtrip();
  test_reject_sp_too_short();
  test_reject_sp_pvn();
  test_encode_buffer_too_small();
  test_v3_one_sp_n();
  test_heap();
  test_endpoint_bounded_and_gap_tracking();
  return g_fails;
}
