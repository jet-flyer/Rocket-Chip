// Runs the Packet service and the Octet String service.
// No state.
// The caller owns SpacePacketService or SpacePacketEndpoint<MaxPaths>.
// Book: CCSDS 133.0-B-2 sections 3.3, 3.4, 4.1.3.4.3.4, 4.2, and 4.3.

#include "starcom/ccsds/space_packet_service.h"

#include <algorithm>

namespace starcom::ccsds
{
namespace
{

constexpr std::size_t apidIndex(Apid apid) noexcept
{
  return static_cast<std::size_t>(static_cast<std::uint16_t>(apid) & kSpApidMask);
}

constexpr std::uint16_t apidValue(Apid apid) noexcept
{
  return static_cast<std::uint16_t>(static_cast<std::uint16_t>(apid) & kSpApidMask);
}

// Octets in the whole packet: primary header plus Packet Data Field.
std::size_t delimitedSize(SpacePacketView const& view) noexcept
{
  return kSpacePacketHeaderSize + view.data.size();
}

// 4.2.2.2-.4: build one Space Packet and advance tx_count mod 16384 on success.
[[nodiscard]] Result<std::size_t> assembleWithCounter(
    std::uint16_t& tx_count, std::span<std::byte> out,
    OctetStringRequest const& request) noexcept
{
  const std::uint16_t apid = apidValue(request.apid);
  SpacePacketFields fields{};
  fields.telecommand = request.telecommand;  // 4.1.3.3.2
  // 3.4.2.3.3 / 4.2.2.4 / 4.1.3.3.3.4: Idle Packet flag is always 0.
  fields.secondary_header =
      request.secondary_header &&
      apid != static_cast<std::uint16_t>(kIdleApid);
  fields.apid = Apid{apid};
  // 133.0-B-2 4.1.3.4.2.3: Octet String service is unsegmented.
  fields.seq_flags = 0b11;
  fields.seq_count = static_cast<std::uint16_t>(tx_count & kSpacePacketSeqMask);
  const auto n = encodeSpacePacket(out, fields, request.octets);
  if (!n)
  {
    return tl::unexpected(n.error());
  }
  // 4.1.3.4.3.4: advance only after a packet is generated. Modulo-16384.
  tx_count = static_cast<std::uint16_t>((tx_count + 1U) & kSpacePacketSeqMask);
  return n;
}

}  // namespace

void setReceiveService(SpacePacketService& svc, Apid apid, ServiceType type) noexcept
{
  // 133.0-B-2 2.2.2.1 and 4.3.3.3: the SPP user for this APID is Packet or
  // Octet String. 211.0-B-6 3.2.2.5 DFC ID is the frame's own packet or
  // user-defined choice.
  svc.receive_service[apidIndex(apid)] = type;
}

[[nodiscard]] Result<std::size_t> packetTransfer(
    std::span<std::byte> out, std::span<const std::byte> packet) noexcept
{
  // 133.0-B-2 4.2.3.1: the caller buffer is the handoff. 4.2.3.3 examines the
  // APID in the packet. 3.3.1 copies the octets with no further formatting.
  // 211.0-B-6 3.2.2.8.3 puts the output port in the frame Port ID. This copy
  // does not set that field.
  // 4.2.3.2: a multiplex queue is used if necessary, and CCSDS does not specify
  // its order. One packet is transferred per call, in submission order (2.2.1).
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  const std::size_t n = delimitedSize(*view);
  if (out.size() < n)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  std::copy_n(packet.begin(), n, out.begin());
  return n;
}

[[nodiscard]] Result<std::size_t> packetRequest(SpacePacketService& /*svc*/,
                                                std::span<std::byte> out,
                                                std::span<const std::byte> packet,
                                                Apid /*apid*/) noexcept
{
  // 133.0-B-2 3.3.3.2.4 transfers the Space Packet. 3.3.1 leaves the octets,
  // including the header APID, as the user formatted them. 211.0-B-6 2.2.2.2
  // carries that packet in the frame; 3.2.2.8.3 names the output port there.
  // 133.0 4.2.2.1: Packet Service skips Packet Assembly and its counter.
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  return packetTransfer(out, packet);
}

[[nodiscard]] Result<std::size_t> packetAssembly(
    SpacePacketService& svc, std::span<std::byte> out,
    OctetStringRequest const& request) noexcept
{
  // 4.2.2.2: build one Space Packet by generating the Packet Primary Header.
  const std::size_t idx = apidIndex(request.apid);
  return assembleWithCounter(svc.tx_count[idx], out, request);
}

[[nodiscard]] Result<std::size_t> octetStringRequest(
    SpacePacketService& svc, std::span<std::byte> out,
    OctetStringRequest const& request) noexcept
{
  // 3.4.3.2.4: receipt causes the provider to transfer the Octet String.
  // 4.2.3.1: the assembled packet in `out` is the handoff to the caller.
  return packetAssembly(svc, out, request);
}

[[nodiscard]] Result<OctetStringIndication> packetExtraction(
    SpacePacketService& svc, std::span<const std::byte> packet) noexcept
{
  // 4.3.2.2: extract the Octet String by removing the Packet Primary Header.
  // A packet the codec rejects is not an Octet String.
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  // 133.0-B-2 4.3.2.2 reads the Packet Sequence Count. The receive-path counter
  // for this APID becomes the next count modulo-16384 (4.1.3.4.3.4).
  const std::size_t idx = apidIndex(view->fields.apid);
  svc.rx_count[idx] =
      static_cast<std::uint16_t>((view->fields.seq_count + 1U) & kSpacePacketSeqMask);

  OctetStringIndication indication{};
  indication.octets = view->data;
  indication.apid = view->fields.apid;
  // 4.3.2.2: the Secondary Header Indicator reports the flag.
  indication.secondary_header = view->fields.secondary_header;
  return indication;
}

[[nodiscard]] Result<PacketIndication> packetIndication(
    SpacePacketService const& svc, std::span<const std::byte> packet) noexcept
{
  // 3.3.3.3: deliver the Space Packet to the user identified with the APID.
  // 4.3.3.3: Packet Service delivery is the packet intact.
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  const std::size_t idx = apidIndex(view->fields.apid);
  if (svc.receive_service[idx] != ServiceType::packet)
  {
    // 2.2.1: no delivery on a path that is not preconfigured for this service.
    return tl::unexpected(Error::sp_sap);
  }
  PacketIndication indication{};
  indication.packet = packet.subspan(0, delimitedSize(*view));
  indication.apid = view->fields.apid;
  return indication;
}

[[nodiscard]] Result<OctetStringIndication> octetStringIndication(
    SpacePacketService& svc, std::span<const std::byte> packet) noexcept
{
  // 3.4.3.3: deliver the Octet String to the user identified with the APID.
  // 4.3.3.3: Octet String delivery goes through Packet Extraction.
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  if (svc.receive_service[apidIndex(view->fields.apid)] != ServiceType::octet_string)
  {
    return tl::unexpected(Error::sp_sap);
  }
  return packetExtraction(svc, packet);
}

[[nodiscard]] Result<PacketReception> packetReception(
    SpacePacketService& svc, std::span<const std::byte> packet) noexcept
{
  // 4.3.3.1 / 4.3.3.2: receive from the caller and demultiplex on the packet APID.
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  const ServiceType service = svc.receive_service[apidIndex(view->fields.apid)];
  if (service == ServiceType::unset)
  {
    return tl::unexpected(Error::sp_sap);
  }
  PacketReception reception{};
  reception.service = service;
  reception.apid = view->fields.apid;
  if (service == ServiceType::packet)
  {
    const auto indication = packetIndication(svc, packet);
    if (!indication)
    {
      return tl::unexpected(indication.error());
    }
    reception.octets = indication->packet;
    return reception;
  }
  const auto indication = packetExtraction(svc, packet);
  if (!indication)
  {
    return tl::unexpected(indication.error());
  }
  reception.octets = indication->octets;
  reception.secondary_header = indication->secondary_header;
  return reception;
}

// 2.2.1 / 4.1.3.4.3.4: register managed APID; re-register preserves counters.
[[nodiscard]] bool spPathRegister(std::span<SpacePacketPath> paths, Apid apid,
                                  ServiceType receive_service) noexcept
{
  const Apid masked{apidValue(apid)};
  SpacePacketPath* free_slot = nullptr;
  for (SpacePacketPath& entry : paths)
  {
    if (entry.in_use && entry.apid == masked)
    {
      entry.receive_service = receive_service;
      return true;
    }
    if (!entry.in_use && free_slot == nullptr)
    {
      free_slot = &entry;
    }
  }
  if (free_slot == nullptr)
  {
    return false;
  }
  *free_slot = SpacePacketPath{};
  free_slot->apid = masked;
  free_slot->receive_service = receive_service;
  free_slot->in_use = true;
  return true;
}

[[nodiscard]] SpacePacketPath* spPathFind(std::span<SpacePacketPath> paths,
                                          Apid apid) noexcept
{
  const Apid masked{apidValue(apid)};
  for (SpacePacketPath& entry : paths)
  {
    if (entry.in_use && entry.apid == masked)
    {
      return &entry;
    }
  }
  return nullptr;
}

[[nodiscard]] SpacePacketPath const* spPathFind(
    std::span<SpacePacketPath const> paths, Apid apid) noexcept
{
  const Apid masked{apidValue(apid)};
  for (SpacePacketPath const& entry : paths)
  {
    if (entry.in_use && entry.apid == masked)
    {
      return &entry;
    }
  }
  return nullptr;
}

// 133.0-B-2 4.1.3.4.3.4 / 4.3.2.2 / 3.4.2.4: check modulo-16384 continuity.
// Gaps >= half range (8192) indicate peer reboot reset or stale duplicate:
// resync rx_expect without adding spurious wraparound loss.
std::uint16_t spPathNoteRxSeq(SpacePacketPath& path,
                              std::uint16_t seq_count) noexcept
{
  const std::uint16_t got =
      static_cast<std::uint16_t>(seq_count & kSpacePacketSeqMask);
  const std::uint16_t gap = static_cast<std::uint16_t>(
      (static_cast<std::uint32_t>(got) - path.rx_expect) & kSpacePacketSeqMask);
  std::uint16_t lost = 0;
  if (gap != 0U && gap < kSpacePacketSeqHalf)
  {
    path.rx_lost += gap;
    lost = gap;
  }
  path.rx_expect = static_cast<std::uint16_t>(
      (static_cast<std::uint32_t>(got) + 1U) & kSpacePacketSeqMask);
  return lost;
}

std::uint16_t spPathNoteRx(std::span<SpacePacketPath> paths, Apid apid,
                           std::uint16_t seq_count) noexcept
{
  SpacePacketPath* path = spPathFind(paths, apid);
  if (path == nullptr)
  {
    return 0;
  }
  return spPathNoteRxSeq(*path, seq_count);
}

// 133.0-B-2 4.2.2 / 3.4.3.2: assemble one Space Packet on a registered APID.
[[nodiscard]] Result<std::size_t> spPathPacketAssembly(
    std::span<SpacePacketPath> paths, std::span<std::byte> out,
    OctetStringRequest const& request) noexcept
{
  SpacePacketPath* path = spPathFind(paths, request.apid);
  if (path == nullptr)
  {
    return tl::unexpected(Error::sp_sap);
  }
  return assembleWithCounter(path->tx_count, out, request);
}

// 133.0-B-2 4.3.2.2 / 3.4.2.4: extract Octet String and generate Data Loss Indicator.
[[nodiscard]] Result<OctetStringIndication> spPathPacketExtraction(
    std::span<SpacePacketPath> paths, std::span<const std::byte> packet) noexcept
{
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  SpacePacketPath* path = spPathFind(paths, view->fields.apid);
  if (path == nullptr)
  {
    return tl::unexpected(Error::sp_sap);
  }
  const std::uint16_t lost = spPathNoteRxSeq(*path, view->fields.seq_count);
  OctetStringIndication indication{};
  indication.octets = view->data;
  indication.apid = view->fields.apid;
  indication.secondary_header = view->fields.secondary_header;
  indication.data_loss = lost != 0U;
  indication.lost_count = lost;
  return indication;
}

// 133.0-B-2 3.3.3.3: Packet Service delivery on a registered APID.
[[nodiscard]] Result<PacketIndication> spPathPacketIndication(
    std::span<SpacePacketPath const> paths,
    std::span<const std::byte> packet) noexcept
{
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  SpacePacketPath const* path = spPathFind(paths, view->fields.apid);
  if (path == nullptr || path->receive_service != ServiceType::packet)
  {
    return tl::unexpected(Error::sp_sap);
  }
  PacketIndication indication{};
  indication.packet = packet.subspan(0, delimitedSize(*view));
  indication.apid = view->fields.apid;
  return indication;
}

// 133.0-B-2 3.4.3.3 / 3.4.2.4: Octet String delivery with Data Loss Indicator.
[[nodiscard]] Result<OctetStringIndication> spPathOctetStringIndication(
    std::span<SpacePacketPath> paths, std::span<const std::byte> packet) noexcept
{
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  SpacePacketPath* path = spPathFind(paths, view->fields.apid);
  if (path == nullptr || path->receive_service != ServiceType::octet_string)
  {
    return tl::unexpected(Error::sp_sap);
  }
  const std::uint16_t lost = spPathNoteRxSeq(*path, view->fields.seq_count);
  OctetStringIndication indication{};
  indication.octets = view->data;
  indication.apid = view->fields.apid;
  indication.secondary_header = view->fields.secondary_header;
  indication.data_loss = lost != 0U;
  indication.lost_count = lost;
  return indication;
}

// 133.0-B-2 4.3.3: demultiplex Packet vs Octet String by registered APID.
[[nodiscard]] Result<PacketReception> spPathPacketReception(
    std::span<SpacePacketPath> paths, std::span<const std::byte> packet) noexcept
{
  const auto view = decodeSpacePacket(packet);
  if (!view)
  {
    return tl::unexpected(view.error());
  }
  SpacePacketPath* path = spPathFind(paths, view->fields.apid);
  if (path == nullptr || path->receive_service == ServiceType::unset)
  {
    return tl::unexpected(Error::sp_sap);
  }
  PacketReception reception{};
  reception.service = path->receive_service;
  reception.apid = view->fields.apid;
  if (path->receive_service == ServiceType::packet)
  {
    reception.octets = packet.subspan(0, delimitedSize(*view));
    return reception;
  }
  const std::uint16_t lost = spPathNoteRxSeq(*path, view->fields.seq_count);
  reception.octets = view->data;
  reception.secondary_header = view->fields.secondary_header;
  reception.data_loss = lost != 0U;
  reception.lost_count = lost;
  return reception;
}

}  // namespace starcom::ccsds
