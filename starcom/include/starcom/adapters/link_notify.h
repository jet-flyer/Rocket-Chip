// Non-core Starcom adapter: CCSDS Proximity-1 link state to generic notification surface.
// Portable sans-I/O C++20. Zero hardware, dBm, radio-silicon, LED, or RTOS dependencies.
// Book: CCSDS 211.0-B-6 §6.2.2 (MAC MODE/states), §7.2.3.3 (FOP-P S1/S2, SE2/SE4), Annex D.

#ifndef STARCOM_ADAPTERS_LINK_NOTIFY_H_
#define STARCOM_ADAPTERS_LINK_NOTIFY_H_

#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/mac.h"

#include <cstdint>

namespace starcom::adapters
{

// CCSDS 211.0-B-6 §6.2.2, §7.2.3.3, Annex D: protocol-level link notification state.
enum class LinkNotifyKind : std::uint8_t
{
  kInactive = 0,    // MacMode::inactive (S1/S2), no prior active session
  kHailing,         // MacMode::connecting_t / connecting_l or initial S80 before first session
  kCommChange,      // Live COMM_CHANGE transition while session data path is active
  kActiveUnsynced,  // MacMode::active (not S80), FopPState::s1_active, no valid PLCW yet
  kCoppResync,      // MacMode::active (not S80), FopPState::s2_resync (SE4 / Annex D #8)
  kActiveSynced,    // MacMode::active (not S80), FopPState::s1_active && plcw_heard
  kLinkLost,        // Session dropped (!mac_data_active) after a prior active session
};

// Generic signal health grade for an active synced link.
enum class SignalGrade : std::uint8_t
{
  kNone = 0,     // No active synced link
  kNominal = 1,  // Signal margin above floor and link not degraded
  kMarginal = 2, // Signal margin below floor or caller flagged link_degraded
};

// Margin Schmitt-trigger default thresholds on normalized signal_pct (0..100).
// 35% enter / 45% exit gives a 10% deadband (4 dB on a 40 dB full-scale margin span).
// Callers may override per mission profile or flight phase via LinkNotifyThresholds.
inline constexpr std::uint8_t kSignalPctMax = 100U;
inline constexpr std::uint8_t kMarginMarginalEnterPct = 35U;
inline constexpr std::uint8_t kMarginNominalExitPct = 45U;
inline constexpr std::uint8_t kLevelHysteresisPct = 5U;

struct LinkNotifyThresholds
{
  std::uint8_t marginal_enter_pct = kMarginMarginalEnterPct;
  std::uint8_t nominal_exit_pct = kMarginNominalExitPct;
};

// Input snapshot for evaluateLinkNotify() (grouped into a struct per JPL-25).
struct LinkNotifyInput
{
  ccsds::MacMode mac_mode = ccsds::MacMode::inactive;
  ccsds::MacState mac_state = ccsds::MacState::s1;
  ccsds::FopPState fop_state = ccsds::FopPState::s1_active;
  bool plcw_heard = false;
  bool comm_change_active = false;
  bool loss_active = false;
  bool had_active_session = false;
  bool link_degraded = false;
  std::uint8_t signal_pct = kSignalPctMax;
  SignalGrade prev_margin_grade = SignalGrade::kNone;
  LinkNotifyThresholds thresholds{};
};

struct LinkNotifyState
{
  LinkNotifyKind kind = LinkNotifyKind::kInactive;
  SignalGrade grade = SignalGrade::kNone;
  SignalGrade margin_grade = SignalGrade::kNone;
  std::uint8_t signal_pct = 0U;
};

// CCSDS 211.0-B-6 §6.2.2 / Table 6-2 S80: active data transfer excludes S80 reconnect wait.
inline constexpr bool macDataActive(ccsds::MacMode mode,
                                    ccsds::MacState state) noexcept
{
  return (mode == ccsds::MacMode::active) && (state != ccsds::MacState::s80);
}

// Single-metric Schmitt trigger on normalized signal_pct (0..100).
inline constexpr SignalGrade evaluateSignalMarginGrade(
    std::uint8_t signal_pct, SignalGrade prev_grade,
    LinkNotifyThresholds thresholds = {}) noexcept
{
  const std::uint8_t pct = (signal_pct > kSignalPctMax) ? kSignalPctMax : signal_pct;
  const std::uint8_t enter =
      (thresholds.marginal_enter_pct > kSignalPctMax) ? kSignalPctMax
                                                      : thresholds.marginal_enter_pct;
  const std::uint8_t raw_exit =
      (thresholds.nominal_exit_pct > kSignalPctMax) ? kSignalPctMax
                                                    : thresholds.nominal_exit_pct;
  const std::uint8_t exit = (raw_exit < enter) ? enter : raw_exit;
  if (prev_grade == SignalGrade::kMarginal)
  {
    return (pct >= exit) ? SignalGrade::kNominal : SignalGrade::kMarginal;
  }
  if (prev_grade == SignalGrade::kNominal)
  {
    return (pct < enter) ? SignalGrade::kMarginal : SignalGrade::kNominal;
  }
  return (pct < enter) ? SignalGrade::kMarginal : SignalGrade::kNominal;
}

// CCSDS 211.0-B-6 §6.2.2, §7.2.3.3 (SE2 in S2, SE4), Table 6-11, Annex D.
// Strict top-to-bottom priority:
//   1. comm_change_active && data_active -> kCommChange
//   2. !data_active -> kLinkLost (if had_active_session), else kHailing, else kInactive
//   3. data_active -> kCoppResync (s2_resync checked before plcw_heard), else kActiveUnsynced, else kActiveSynced
inline constexpr LinkNotifyKind evaluateLinkNotifyKind(
    LinkNotifyInput const& in) noexcept
{
  const bool data_active =
      macDataActive(in.mac_mode, in.mac_state) && !in.loss_active;
  if (in.comm_change_active && data_active)
  {
    return LinkNotifyKind::kCommChange;
  }
  if (!data_active)
  {
    if (in.had_active_session)
    {
      return LinkNotifyKind::kLinkLost;
    }
    const bool connecting =
        (in.mac_mode == ccsds::MacMode::connecting_t) ||
        (in.mac_mode == ccsds::MacMode::connecting_l) ||
        (in.mac_state == ccsds::MacState::s80);
    return connecting ? LinkNotifyKind::kHailing : LinkNotifyKind::kInactive;
  }
  if (in.fop_state == ccsds::FopPState::s2_resync)
  {
    return LinkNotifyKind::kCoppResync;
  }
  if (!in.plcw_heard)
  {
    return LinkNotifyKind::kActiveUnsynced;
  }
  return LinkNotifyKind::kActiveSynced;
}

// CCSDS 211.0-B-6 §6.2.2, §7.2.3.3: evaluate protocol link kind and dual-guard SignalGrade.
inline constexpr LinkNotifyState evaluateLinkNotify(
    LinkNotifyInput const& in) noexcept
{
  LinkNotifyState out{};
  out.kind = evaluateLinkNotifyKind(in);
  const std::uint8_t pct =
      (in.signal_pct > kSignalPctMax) ? kSignalPctMax : in.signal_pct;
  out.signal_pct = pct;
  if (out.kind != LinkNotifyKind::kActiveSynced)
  {
    out.grade = SignalGrade::kNone;
    out.margin_grade = SignalGrade::kNone;
    return out;
  }
  out.margin_grade =
      evaluateSignalMarginGrade(pct, in.prev_margin_grade, in.thresholds);
  out.grade = (out.margin_grade == SignalGrade::kMarginal || in.link_degraded)
                  ? SignalGrade::kMarginal
                  : SignalGrade::kNominal;
  return out;
}

// CCSDS 211.0-B-6 §6.2.2, §7.2.3.3: convenience overload reading MacSession + CoppEndpoint directly.
inline constexpr LinkNotifyState evaluateLinkNotify(
    ccsds::MacSession const& mac, ccsds::CoppEndpoint const& copp,
    LinkNotifyInput const& ctx) noexcept
{
  LinkNotifyInput merged = ctx;
  merged.mac_mode = mac.mode;
  merged.mac_state = mac.state;
  merged.fop_state = copp.fop.state;
  merged.plcw_heard = copp.fop.plcw_heard;
  return evaluateLinkNotify(merged);
}

// Quantize normalized signal_pct (0..100) into 1..num_steps with +/-kLevelHysteresisPct
// deadband around prev_level (0 = no previous bar, returns raw bucket immediately).
inline constexpr std::uint8_t quantizeSignalLevel(
    std::uint8_t signal_pct, std::uint8_t num_steps,
    std::uint8_t prev_level = 0U) noexcept
{
  if (num_steps == 0U)
  {
    return 0U;
  }
  const std::uint8_t pct = (signal_pct > kSignalPctMax) ? kSignalPctMax : signal_pct;
  if (num_steps == 1U)
  {
    return 1U;
  }
  const std::uint16_t scaled =
      static_cast<std::uint16_t>(pct) * static_cast<std::uint16_t>(num_steps);
  const std::uint8_t raw =
      (pct >= kSignalPctMax) ? num_steps
                             : static_cast<std::uint8_t>(1U + (scaled / kSignalPctMax));
  if (prev_level == 0U || prev_level > num_steps || raw == prev_level)
  {
    return raw;
  }
  if (raw < prev_level)
  {
    const std::uint16_t lo_pct =
        (static_cast<std::uint16_t>(prev_level - 1U) * kSignalPctMax) / num_steps;
    const std::uint16_t down_thresh =
        (lo_pct > kLevelHysteresisPct) ? (lo_pct - kLevelHysteresisPct) : 0U;
    if (static_cast<std::uint16_t>(pct) >= down_thresh)
    {
      return prev_level;
    }
    return raw;
  }
  const std::uint16_t hi_pct =
      (static_cast<std::uint16_t>(prev_level) * kSignalPctMax) / num_steps;
  const std::uint16_t up_thresh =
      (hi_pct + kLevelHysteresisPct <= kSignalPctMax)
          ? (hi_pct + kLevelHysteresisPct)
          : kSignalPctMax;
  if (static_cast<std::uint16_t>(pct) < up_thresh)
  {
    return prev_level;
  }
  return raw;
}

inline constexpr char const* linkNotifyKindName(LinkNotifyKind kind) noexcept
{
  switch (kind)
  {
    case LinkNotifyKind::kInactive:       return "inactive";
    case LinkNotifyKind::kHailing:        return "hailing";
    case LinkNotifyKind::kCommChange:     return "comm_change";
    case LinkNotifyKind::kActiveUnsynced: return "active_unsynced";
    case LinkNotifyKind::kCoppResync:     return "copp_resync";
    case LinkNotifyKind::kActiveSynced:   return "active_synced";
    case LinkNotifyKind::kLinkLost:       return "link_lost";
  }
  return "unknown";
}

inline constexpr char const* signalGradeName(SignalGrade grade) noexcept
{
  switch (grade)
  {
    case SignalGrade::kNone:     return "none";
    case SignalGrade::kNominal:  return "nominal";
    case SignalGrade::kMarginal: return "marginal";
  }
  return "unknown";
}

}  // namespace starcom::adapters

#endif  // STARCOM_ADAPTERS_LINK_NOTIFY_H_
