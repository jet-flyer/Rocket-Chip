// FOP-1 sender state machine for one virtual channel.
// No state.
// The caller owns Fop1.
// Book: CCSDS 232.1-B-2 section 5 (FOP-1).

#ifndef STARCOM_CCSDS_FOP1_H_
#define STARCOM_CCSDS_FOP1_H_

#include "starcom/ccsds/clcw.h"
#include "starcom/ccsds/farm1.h"
#include "starcom/ccsds/types.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace starcom::ccsds
{

using Tick = std::uint32_t;

enum class Fop1State : std::uint8_t
{
  s1_active = 0,
  s2_retransmit,
  s3_retransmit_wait,
  s4_init_no_bc,
  s5_init_bc,
  s6_initial,
};

enum class Fop1Send : std::uint8_t
{
  none = 0,
  ad,
  bd,
  bc_unlock,
  bc_set_vr,
  resend_ad
};

enum class Fop1Bc : std::uint8_t
{
  none = 0, unlock, set_vr
};

// 232.1-B-2 section 5.1.12 K <= 255. T1_Initial 0 = timer never expires (caller unit).
struct Cop1Mib
{
  std::uint8_t k = 1;
  Tick t1_initial = 0;
  std::uint8_t transmission_limit = 1;  // 1 = no retransmission (5.1.10.2)
  std::uint8_t timeout_type = 0;        // 232.1-B-2 Table 7-1; 0 or 1
  Farm1Mib farm{};
};

inline constexpr std::size_t kFop1SentCap = 255;  // 232.1-B-2 section 5.1.12 K < 256
inline constexpr std::size_t kCop1Hold = 64;      // host-loop cap, not MIB
inline constexpr std::size_t kCop1SeqSlots = 4;   // host-loop cap, not MIB

struct Fop1
{
  Fop1State state = Fop1State::s6_initial;
  std::uint8_t v_s = 0;
  std::uint8_t nn_r = 0;
  std::uint8_t last_send_ns = 0;
  std::uint8_t transmission_count = 1;
  bool t1_running = false;
  Tick t1_deadline = 0;
  bool t1_expired_latched = false;
  bool alert_latched = false;
  Cop1Mib mib{};
  std::array<std::uint8_t, kFop1SentCap> sent{};
  std::array<bool, kFop1SentCap> to_retransmit{};
  std::array<std::array<std::byte, kCop1Hold>, kFop1SentCap> sent_payload{};
  std::array<std::size_t, kFop1SentCap> sent_payload_len{};
  std::uint8_t sent_n = 0;
  Fop1Bc pending_bc = Fop1Bc::none;
  std::uint8_t set_vr_value = 0;
  bool bc_to_send = false;
  std::uint8_t ss = 0;  // 232.1-B-2 section 5.1.11 Suspend_State; 0 = not suspended
  bool suspend_latched = false;
  bool ad_out_ready = true;  // null LLIF default Ready
  bool bc_out_ready = true;
  bool bd_out_ready = true;
};

void fop1Init(Fop1& f, Cop1Mib const& mib) noexcept;
bool fop1InitiateAd(Fop1& f) noexcept;                            // E23 without CLCW check
bool fop1InitiateAdWithClcwCheck(Fop1& f) noexcept;               // E24 -> S4
bool fop1InitiateAdUnlock(Fop1& f) noexcept;                      // E25 -> S5
bool fop1InitiateAdSetVr(Fop1& f, std::uint8_t v_star) noexcept;  // E27 -> S5
void fop1TerminateAd(Fop1& f) noexcept;                           // E29
bool fop1ResumeAd(Fop1& f) noexcept;                              // E30-E34
bool fop1SetVs(Fop1& f, std::uint8_t v_star) noexcept;            // E35
void fop1SetK(Fop1& f, std::uint8_t k) noexcept;                  // E36
void fop1SetT1Initial(Fop1& f, Tick t1) noexcept;                 // E37
void fop1SetTransmissionLimit(Fop1& f, std::uint8_t n) noexcept;  // E38
void fop1SetTimeoutType(Fop1& f, std::uint8_t tt) noexcept;       // E39
void fop1AdAccept(Fop1& f) noexcept;                              // E41
void fop1AdReject(Fop1& f) noexcept;                              // E42 Alert [LLIF]
void fop1BcAccept(Fop1& f) noexcept;                              // E43
void fop1BcReject(Fop1& f) noexcept;                              // E44
void fop1BdAccept(Fop1& f) noexcept;                              // E45
void fop1BdReject(Fop1& f) noexcept;                              // E46
Fop1Send fop1NeedFrame(Fop1& f, bool bd_available, bool ad_available) noexcept;
void fop1OnClcw(Fop1& f, Clcw32 const& w, bool format_ok) noexcept;
void fop1Tick(Fop1& f, Tick now) noexcept;

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_FOP1_H_
