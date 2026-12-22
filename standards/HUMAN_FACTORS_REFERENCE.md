# Human-Factors Reference for Status Indicators

**Status:** Informative reference (non-binding guidance, analogous to CCSDS Green Books).
**Date:** 2026-12-22
**Origin:** Owner direction (`2026-12-21`) and 4-persona council review (`JPL`, `Rocketeer`, `CubeSat`, `ArduPilot`).

Consult this reference when designing status LEDs, alerts, or operator indicators where no stricter project or aerospace standard governs. It does not establish a formal conformance claim.

---

## 1. MIL-STD-1472 Indicator Color Semantics

Reference: **MIL-STD-1472** (*Department of Defense Design Criteria Standard: Human Engineering* — Visual Displays / Indicator Lights).

| Color | Operational Meaning | Guidance |
|---|---|---|
| **Red** | Emergency (`3–5 Hz` flash), critical failure, loss, or stop | Reserve for loss, fault, or hazard states. Do not use red for benign pre-link standby or healthy working links. |
| **Yellow** | Caution, marginal condition, degraded state, or transition | Signals operator attention or re-check while the subsystem is still operating or transitioning. |
| **Green** | Nominal, in-tolerance, ready, or Go | Indicates healthy operation within normal limits. |
| **White** | Neutral or auxiliary status | General-purpose status or locator visibility with no inherent pass/fail meaning. |
| **Blue** | Advisory or informational standby | Non-urgent standby or search status. Use sparingly. |

## 2. Redundant Coding & Hardware-Legibility Rules

- **Do not rely on color alone:** Pair color with cadence or motion (solid vs. low-duty standby blink vs. smooth pulse/breathe vs. fast flash) so states remain distinguishable under sunlight glare or color-vision deficiency.
- **Do not use flat dimness as a state cue:** Dim steady LEDs are easily mistaken for unpowered hardware in daylight. Use a low-duty heartbeat blink (for example, `1 Hz` at `25%` duty: `250 ms` on / `750 ms` off) for standby/idle states so they stay readable outdoors while saving battery power.
- **Avoid continuous hue blending across status states:** On RGB NeoPixels, intermediate blends (yellow-green, amber, orange) look ambiguous outdoors and blur the operator decision boundary. Use discrete transitions (Green nominal vs. Yellow marginal, backed by Schmitt-trigger hysteresis) and reserve Red for loss or failure.
- **Avoid confusable WS2812B hues:** Yellow (`{0x40, 0x40, 0x00}`) and orange (`{0x40, 0x20, 0x00}`) look nearly identical outdoors. Separate adjacent states by cadence or motion instead of subtle hue shifts.
- **Keep emergency cadence distinct:** Reserve `5 Hz` red fast-blink for critical hardware faults and aborts. Use slower flash (`2 Hz`) or sweep motion for non-emergency link loss.

## 3. Canonical 1-LED Core vs. Auxiliary Multi-LED Renderings

- **1-LED canonical core:** Single-indicator patterns (solid, low-duty standby blink, smooth breathe/pulse for "working/searching" states, and `2 Hz` flash) form the essential core notification vocabulary. On a 1-LED board, operational status and health grade take priority over quantitative signal strength. Any future non-PWM binary GPIO LED backend maps `kBreathe` to `1 Hz` blink.
- **>1-LED auxiliary renderings:** Multi-pixel effects (bar height for signal margin, 1-pixel Cylon sweep) are optional auxiliary renderings in the hardware display driver (`AO_LedEngine`). They are not part of the Starcom protocol adapter or the essential notification contract. *(A Rocket-Chip product-specific pattern layer may later build on top of this core.)*
