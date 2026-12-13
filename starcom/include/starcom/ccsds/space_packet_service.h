// Packet service and Octet String service for managed APID tables.
// No state.
// The caller owns SpacePacketService or SpacePacketEndpoint<MaxPaths>.
// Book: CCSDS 133.0-B-2 sections 3.3, 3.4, 4.1.3.4.3.4, 4.2, and 4.3.

#ifndef STARCOM_CCSDS_SPACE_PACKET_SERVICE_H_
#define STARCOM_CCSDS_SPACE_PACKET_SERVICE_H_

#include "starcom/ccsds/space_packet.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// 11-bit APID space (4.1.3.3.4). Index 0x7FF is the Idle Packet.
inline constexpr std::size_t kManagedPathCount = 2048;

// 4.1.3.4.3.4: 14-bit continuous modulo-16384 Packet Sequence Count.
inline constexpr std::uint16_t kSpacePacketSeqMask = 0x3FFFU;
inline constexpr std::uint16_t kSpacePacketSeqHalf = 0x2000U;

// 2.2.2.1: each receiving SAP is Packet or Octet String.
enum class ServiceType : std::uint8_t
{
  unset = 0,
  packet = 1,
  octet_string = 2,
};

// 3.4.3.2 OCTET_STRING.request parameters. Packet Name is not a parameter here.
struct OctetStringRequest
{
  std::span<const std::byte> octets{};
  Apid apid{};
  bool secondary_header = false;
  bool telecommand = false;
};

// 3.3.3.3 PACKET.indication. Packet Loss Indicator is not provided.
struct PacketIndication
{
  std::span<const std::byte> packet{};
  Apid apid{};
};

// 3.4.3.3 OCTET_STRING.indication. SpacePacketEndpoint populates the optional
// Data Loss Indicator (3.4.2.4, PICS SPP-9); SpacePacketService leaves it false.
struct OctetStringIndication
{
  std::span<const std::byte> octets{};
  Apid apid{};
  bool secondary_header = false;
  bool data_loss = false;
  std::uint16_t lost_count = 0;
};

// 4.3.3 demultiplex result. `octets` is the intact packet or the extracted string.
struct PacketReception
{
  ServiceType service = ServiceType::unset;
  Apid apid{};
  std::span<const std::byte> octets{};
  bool secondary_header = false;
  bool data_loss = false;
  std::uint16_t lost_count = 0;
};

// One managed APID path for SpacePacketEndpoint (4.1.3.3.4.2, 4.1.3.4.3.3-.4).
struct SpacePacketPath
{
  Apid apid{};
  std::uint16_t tx_count = 0;
  std::uint16_t rx_expect = 0;
  ServiceType receive_service = ServiceType::unset;
  bool in_use = false;
  std::uint32_t rx_lost = 0;
};

// One full-table SPP entity. The per-APID tables are about 10 KiB, so keep the
// object off a 4 KiB stack. Prefer SpacePacketEndpoint<MaxPaths> on MCUs.
struct SpacePacketService
{
  // 133.0-B-2 4.1.3.4.3.3: the count is per APID, unique to that user
  // application, and not shared across APIDs.
  // 4.1.3.3.4.2: the APID names the managed data path.
  // 2.2.1 NOTE: "two separate managed data paths, one for each direction,
  // should be used." The NOTE says "should", not "shall". Two senders
  // sharing APID 0x003 is not addressed by the text.
  std::array<std::uint16_t, kManagedPathCount> tx_count{};
  std::array<std::uint16_t, kManagedPathCount> rx_count{};
  std::array<ServiceType, kManagedPathCount> receive_service{};
};

// 4.3.3.3 / 2.2.1: the receiving user's service is preconfigured per APID.
void setReceiveService(SpacePacketService& svc, Apid apid, ServiceType type) noexcept;

// 3.3.3.2 PACKET.request. Transfers the user's packet unchanged.
[[nodiscard]] Result<std::size_t> packetRequest(SpacePacketService& svc,
                                                std::span<std::byte> out,
                                                std::span<const std::byte> packet,
                                                Apid apid) noexcept;

// 3.3.3.3 PACKET.indication.
[[nodiscard]] Result<PacketIndication> packetIndication(
    SpacePacketService const& svc, std::span<const std::byte> packet) noexcept;

// 3.4.3.2 OCTET_STRING.request. One call creates one Space Packet.
[[nodiscard]] Result<std::size_t> octetStringRequest(
    SpacePacketService& svc, std::span<std::byte> out,
    OctetStringRequest const& request) noexcept;

// 3.4.3.3 OCTET_STRING.indication.
[[nodiscard]] Result<OctetStringIndication> octetStringIndication(
    SpacePacketService& svc, std::span<const std::byte> packet) noexcept;

// 4.2.2 Packet Assembly.
[[nodiscard]] Result<std::size_t> packetAssembly(
    SpacePacketService& svc, std::span<std::byte> out,
    OctetStringRequest const& request) noexcept;

// 4.2.3 Packet Transfer. Hands one packet to the caller buffer.
[[nodiscard]] Result<std::size_t> packetTransfer(
    std::span<std::byte> out, std::span<const std::byte> packet) noexcept;

// 4.3.2 Packet Extraction.
[[nodiscard]] Result<OctetStringIndication> packetExtraction(
    SpacePacketService& svc, std::span<const std::byte> packet) noexcept;

// 4.3.3 Packet Reception.
[[nodiscard]] Result<PacketReception> packetReception(
    SpacePacketService& svc, std::span<const std::byte> packet) noexcept;

// Non-template bounded path-table helpers backing SpacePacketEndpoint<MaxPaths>.
[[nodiscard]] bool spPathRegister(std::span<SpacePacketPath> paths, Apid apid,
                                  ServiceType receive_service) noexcept;
[[nodiscard]] SpacePacketPath* spPathFind(std::span<SpacePacketPath> paths,
                                          Apid apid) noexcept;
[[nodiscard]] SpacePacketPath const* spPathFind(
    std::span<SpacePacketPath const> paths, Apid apid) noexcept;
std::uint16_t spPathNoteRxSeq(SpacePacketPath& path,
                              std::uint16_t seq_count) noexcept;
std::uint16_t spPathNoteRx(std::span<SpacePacketPath> paths, Apid apid,
                           std::uint16_t seq_count) noexcept;
[[nodiscard]] Result<std::size_t> spPathPacketAssembly(
    std::span<SpacePacketPath> paths, std::span<std::byte> out,
    OctetStringRequest const& request) noexcept;
[[nodiscard]] Result<OctetStringIndication> spPathPacketExtraction(
    std::span<SpacePacketPath> paths, std::span<const std::byte> packet) noexcept;
[[nodiscard]] Result<PacketIndication> spPathPacketIndication(
    std::span<SpacePacketPath const> paths,
    std::span<const std::byte> packet) noexcept;
[[nodiscard]] Result<OctetStringIndication> spPathOctetStringIndication(
    std::span<SpacePacketPath> paths, std::span<const std::byte> packet) noexcept;
[[nodiscard]] Result<PacketReception> spPathPacketReception(
    std::span<SpacePacketPath> paths, std::span<const std::byte> packet) noexcept;

// Bounded SPP entity for MCUs (133.0-B-2 3.4, 4.1.3.4.3.4, 4.3.2.2).
// Holds at most MaxPaths managed APID paths with zero heap allocation.
// Re-registering an existing APID updates receive_service without clearing its
// continuous modulo-16384 sequence counters.
template <std::size_t MaxPaths>
struct SpacePacketEndpoint
{
  static_assert(MaxPaths > 0U, "SpacePacketEndpoint requires at least one path");

  std::array<SpacePacketPath, MaxPaths> paths{};

  [[nodiscard]] bool registerPath(
      Apid apid, ServiceType receive_service = ServiceType::octet_string) noexcept
  {
    return spPathRegister(paths, apid, receive_service);
  }

  [[nodiscard]] SpacePacketPath const* findPath(Apid apid) const noexcept
  {
    return spPathFind(std::span<SpacePacketPath const>(paths), apid);
  }

  [[nodiscard]] std::uint16_t txCount(Apid apid) const noexcept
  {
    SpacePacketPath const* p = findPath(apid);
    return (p != nullptr) ? p->tx_count : std::uint16_t{0};
  }

  [[nodiscard]] std::uint16_t rxExpect(Apid apid) const noexcept
  {
    SpacePacketPath const* p = findPath(apid);
    return (p != nullptr) ? p->rx_expect : std::uint16_t{0};
  }

  [[nodiscard]] std::uint32_t rxLost(Apid apid) const noexcept
  {
    SpacePacketPath const* p = findPath(apid);
    return (p != nullptr) ? p->rx_lost : std::uint32_t{0};
  }

  [[nodiscard]] Result<std::size_t> packetRequest(
      std::span<std::byte> out, std::span<const std::byte> packet,
      Apid apid) const noexcept
  {
    (void)apid;
    return packetTransfer(out, packet);
  }

  [[nodiscard]] Result<PacketIndication> packetIndication(
      std::span<const std::byte> packet) const noexcept
  {
    return spPathPacketIndication(std::span<SpacePacketPath const>(paths), packet);
  }

  [[nodiscard]] Result<std::size_t> octetStringRequest(
      std::span<std::byte> out, OctetStringRequest const& request) noexcept
  {
    return spPathPacketAssembly(paths, out, request);
  }

  [[nodiscard]] Result<std::size_t> packetAssembly(
      std::span<std::byte> out, OctetStringRequest const& request) noexcept
  {
    return spPathPacketAssembly(paths, out, request);
  }

  [[nodiscard]] Result<OctetStringIndication> packetExtraction(
      std::span<const std::byte> packet) noexcept
  {
    return spPathPacketExtraction(paths, packet);
  }

  [[nodiscard]] Result<OctetStringIndication> octetStringIndication(
      std::span<const std::byte> packet) noexcept
  {
    return spPathOctetStringIndication(paths, packet);
  }

  [[nodiscard]] Result<PacketReception> packetReception(
      std::span<const std::byte> packet) noexcept
  {
    return spPathPacketReception(paths, packet);
  }

  std::uint16_t noteRxSeq(Apid apid, std::uint16_t seq_count) noexcept
  {
    return spPathNoteRx(paths, apid, seq_count);
  }
};

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_SPACE_PACKET_SERVICE_H_
