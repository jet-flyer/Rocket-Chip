// COP-1 endpoint wrapper for one virtual channel.
// No state.
// The caller owns Cop1Endpoint.
// Book: CCSDS 232.1-B-2 sections 5 (FOP-1) and 6 (FARM-1); 232.0 section 4.1.3.3.

#ifndef STARCOM_CCSDS_COP1_H_
#define STARCOM_CCSDS_COP1_H_

#include "starcom/ccsds/farm1.h"
#include "starcom/ccsds/fop1.h"
#include "starcom/ccsds/uslp.h"
#include "starcom/result.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace starcom::ccsds
{

// 232.0 section 4.1.3.3
inline constexpr std::byte kCop1Unlock{0x00};
inline constexpr std::byte kCop1SetVr0{0x82};
inline constexpr std::byte kCop1SetVr1{0x00};
inline constexpr std::uint8_t kUslpUpidCop1Control = 0b00001;

enum class Cop1Event : std::uint8_t
{
  none = 0,
  farm_accepted,
  fop_alert,
  t1_expired,
  suspend,
};

struct Cop1Endpoint
{
  Farm1 farm{};
  Fop1 fop{};
  UslpScid local_scid{};
  UslpScid remote_scid{};
  Vcid vcid{};
  MapId map_id{};
  bool farm_accepted_latched = false;
  std::array<std::array<std::byte, kCop1Hold>, kCop1SeqSlots> ad_q{};
  std::array<std::size_t, kCop1SeqSlots> ad_len{};
  std::uint8_t ad_n = 0;
  std::array<std::byte, kCop1Hold> bd_q{};
  std::size_t bd_len = 0;
  bool bd_full = false;
  // Sent copies on Fop1 still exceed a 4 KiB Pico stack. cop1Init memsets
  // in place - do not `e = Cop1Endpoint{}`.
  std::array<std::array<std::byte, kCop1Hold>, kCop1SeqSlots> rx_q{};
  std::array<std::size_t, kCop1SeqSlots> rx_len{};
  std::uint8_t rx_n = 0;
};

void cop1Init(Cop1Endpoint& e, Cop1Mib const& mib, UslpScid local, UslpScid remote,
              Vcid vcid, MapId map) noexcept;
bool cop1InitiateAd(Cop1Endpoint& e) noexcept;
bool cop1InitiateAdWithClcwCheck(Cop1Endpoint& e) noexcept;
bool cop1InitiateAdUnlock(Cop1Endpoint& e) noexcept;
bool cop1InitiateAdSetVr(Cop1Endpoint& e, std::uint8_t v_star) noexcept;
void cop1TerminateAd(Cop1Endpoint& e) noexcept;
bool cop1ResumeAd(Cop1Endpoint& e) noexcept;
bool cop1SetVs(Cop1Endpoint& e, std::uint8_t v_star) noexcept;
void cop1SetK(Cop1Endpoint& e, std::uint8_t k) noexcept;
void cop1SetT1Initial(Cop1Endpoint& e, Tick t1) noexcept;
void cop1SetTransmissionLimit(Cop1Endpoint& e, std::uint8_t n) noexcept;
void cop1SetTimeoutType(Cop1Endpoint& e, std::uint8_t tt) noexcept;
void cop1AdAccept(Cop1Endpoint& e) noexcept;
void cop1AdReject(Cop1Endpoint& e) noexcept;
void cop1BcAccept(Cop1Endpoint& e) noexcept;
void cop1BcReject(Cop1Endpoint& e) noexcept;
void cop1BdAccept(Cop1Endpoint& e) noexcept;
void cop1BdReject(Cop1Endpoint& e) noexcept;
void cop1Tick(Cop1Endpoint& e, Tick now) noexcept;
void cop1ReceiveBytes(Cop1Endpoint& e, std::span<const std::byte> octets) noexcept;
[[nodiscard]] Result<std::size_t> cop1BytesToSend(Cop1Endpoint& e,
                                                  std::span<std::byte> out) noexcept;
[[nodiscard]] Result<std::size_t> cop1SubmitSdu(Cop1Endpoint& e,
                                                std::span<const std::byte> packet,
                                                bool expedited) noexcept;
[[nodiscard]] Result<std::size_t> cop1TakeSdu(Cop1Endpoint& e,
                                              std::span<std::byte> out) noexcept;
Cop1Event cop1PollEvent(Cop1Endpoint& e) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_COP1_H_
