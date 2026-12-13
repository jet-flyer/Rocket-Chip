// FARM-1 receiver state machine for one virtual channel.
// No state.
// The caller owns Farm1.
// Book: CCSDS 232.1-B-2 section 6 (FARM-1).

#ifndef STARCOM_CCSDS_FARM1_H_
#define STARCOM_CCSDS_FARM1_H_

#include "starcom/ccsds/clcw.h"
#include "starcom/ccsds/types.h"

#include <cstdint>

namespace starcom::ccsds
{

// 232.1-B-2 section 5.2.1 / section 6.2 note: 8-bit FSN, modulo-256 compare.
inline constexpr std::uint8_t cop1SeqDelta(std::uint8_t a, std::uint8_t b) noexcept
{
  return static_cast<std::uint8_t>(a - b);
}

inline constexpr bool cop1SeqLt(std::uint8_t b, std::uint8_t a) noexcept
{
  const std::uint8_t d = cop1SeqDelta(a, b);
  return d >= 1U && d <= kSeqHalfRange;
}

// CCSDS 232.1-B-2 6.1.8.2 as changed by Corrigendum 1: FARM_Sliding_Window_Width
// W is an even number from 2 to 254. This limit applies only when COP-1 runs as
// 6.1.8.3.1 describes.
inline constexpr std::uint32_t kFarm1WindowMax = 254U;

// 232.1-B-2 section 6.1.8.3.1: 2 <= W <= 254, even; PW = NW = W/2.
struct Farm1Mib
{
  std::uint8_t w = 2;
};

enum class Farm1State : std::uint8_t
{
  s1_open = 0, s2_wait, s3_lockout
};

enum class Farm1Disposition : std::uint8_t
{
  discarded = 0, accepted
};

struct Farm1
{
  Farm1State state = Farm1State::s1_open;
  std::uint8_t v_r = 0;
  bool lockout_flag = false;
  bool wait_flag = false;
  bool retransmit_flag = false;
  std::uint8_t farm_b_counter = 0;  // 2 LSBs in CLCW
  bool need_clcw = false;
  Farm1Mib mib{};
};

void farm1Init(Farm1& f, Farm1Mib const& mib) noexcept;
Farm1Disposition farm1OnAd(Farm1& f, std::uint8_t n_s, bool buffer_ok) noexcept;
Farm1Disposition farm1OnBd(Farm1& f) noexcept;              // E6
void farm1OnUnlock(Farm1& f) noexcept;                      // E7
void farm1OnSetVr(Farm1& f, std::uint8_t v_star) noexcept;  // E8
void farm1OnInvalid(Farm1& f) noexcept;                     // E9
void farm1BufferRelease(Farm1& f) noexcept;                 // E10
Clcw32 farm1Report(Farm1 const& f, std::uint8_t vcid) noexcept;  // E11

}  // namespace starcom::ccsds

#endif  // STARCOM_CCSDS_FARM1_H_
