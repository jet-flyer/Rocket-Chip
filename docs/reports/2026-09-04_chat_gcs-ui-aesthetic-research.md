# RocketChip GCS — UI Aesthetic Research

**Date:** 2026-09-04
**Topic:** Visual language and UI framework selection for the RocketChip Ground Control Station
**Status:** Research complete, no decision ratified. Candidate for a council review before committing.

*Provenance (2026-12-11): this write-up existed only as a loose file, `Downloads\GCS_UI_Research.md` (2026-09-04), and was never committed. The closing section is a chat transcript between Nathan and an assistant, so the author is recorded as "chat". The 2026-12-11 workspace cleanup found it and copied it here unchanged, apart from this note, so it is tracked. It is the background research for the `AGENT_WHITEBOARD.md` row "GCS glass: LCARS skin (WANTED)".*

---

## 1. Executive Summary

The GCS started as a "locally hosted program" concept and shifted during this conversation to an **OpenMCT-based architecture with a themed wrapper**. OpenMCT provides the telemetry engine (real-time plots, historical playback, telemetry dictionaries, plugin architecture); the theme layer provides the visual identity.

Three aesthetic directions were evaluated:

| Direction | Framework maturity | Fit for RocketChip | Verdict |
|---|---|---|---|
| **LCARS** (Star Trek) | High — multiple complete frameworks | Strong, but carries Trek brand association | **Strong contender** — alternative/optional theme |
| **NASA Punk / Cassette Futurism** | Low — no all-in-one kit, must assemble | Excellent — authentic aerospace, function-first | **Recommended default** |
| **General sci-fi** (Star Wars, tactical HUD) | Medium — Arwes, augmented-ui, Cosmic UI | Flexible but less distinctive identity | Useful component sources, not a primary direction |

**Working recommendation:** NASA Punk as the default theme, LCARS as a selectable alternative, OpenMCT as the shared core underneath both.

A secondary finding — the **monospace/tabular-numerals discussion in §7** — applies to RocketChip's UI regardless of which theme wins, and arguably to the serial console and log formats too.

---

## 2. Architecture Direction

```
RocketChip (in flight)
    ↓ [RFM95W LoRa, 915 MHz]
RFM95W + Raspberry Pi Zero 2W (ground station)
    ↓ [USB serial]
Telemetry adapter (packet parse → OpenMCT provider)
    ↓ [WebSocket]
OpenMCT core
    ↓
Theme layer (NASA Punk default / LCARS alternative)
    ↓
Browser — desktop, tablet, phone on local network
```

### Three integration strategies considered

**A. CSS theme override** — drop a theme stylesheet in after OpenMCT's own, override its variables and DOM styling. Lowest effort, least control.

**B. Custom Vue plugin** — OpenMCT's UI is Vue; wrap or replace components with themed equivalents. Most control, most work.

**C. Frame wrapper (hybrid)** — themed chrome (header, sidebar, status footer) around an OpenMCT view. Cleanest separation; the two layers can be maintained and upgraded independently. **This was the favored approach.**

---

## 3. Resource Index

### 3.1 LCARS

| Resource | Type | Link |
|---|---|---|
| `@starfleet-technology/lcars-react` | React components, TypeScript; Stencil web components (React/Vue compatible) | npm: `@starfleet-technology/lcars-react` |
| `joernweissenborn/lcars` | Pure CSS/HTML framework, ~70KB, no JS dependencies, written in Stylus | https://github.com/joernweissenborn/lcars |
| `louh/lcars` | Responsive HTML/CSS/JS; explicitly targets tablets ("PADDs") | https://github.com/louh/lcars |
| LCARS-SDK | Webview-based dev kit with a JS API and data connectors; built for functional (not decorative) interfaces | Search "LCARS-SDK" — link not captured during research |
| lcarsde | Full Linux desktop environment, Xlib window manager | Search "lcarsde" — link not captured during research |
| LCARS 47 | Complete standalone app (Windows/macOS), voice/touch control | Freeware; link not captured during research |

**Note:** `louh/lcars` was the one flagged as interesting for a potential iPad/mobile companion app.

### 3.2 NASA Punk / Cassette Futurism / Terminal

| Resource | Type | Link |
|---|---|---|
| `Imetomi/retro-futuristic-ui-design` | React components — CRT terminal with amber phosphor, curved screen, layered glass, scanlines. MIT licensed. | https://github.com/Imetomi/retro-futuristic-ui-design |
| `HairyDuck/terminal` | CRT template — flicker, scanlines, glitch, glow, boot sequence, VT323 font, mobile responsive | https://github.com/HairyDuck/terminal |
| SRCL | React terminal component library — buttons, inputs, tables, modals, DataTable, CodeBlock; monospace grid alignment; theming via CSS variables | https://reactscript.com/component-library-terminal-ui/ |
| `fraawlen/cassette` | C23 POSIX GUI toolkit with cassette-futurism aesthetic. **Not web-based** — included as a design-philosophy reference (grid layout, mandatory monospace font). | https://github.com/fraawlen/cassette |
| hacker.css | Tiny classless CSS framework — green on black, glow. Link the stylesheet, done. | https://www.cssscript.com/retro-terminal-hacker/ |
| theme.park Retro Terminal | CSS variable-driven terminal themes: amber, red, green, blue, white | https://docs.theme-park.dev/themes/addons/unraid/login-page/retro-terminal/ |
| Retro Terminal UI writeup | Explains the `.crt::before` scanline gradient + misconvergence animation technique | https://medium.com/@benjamib/retro-terminal-ui-ae9ac8eae71a |

### 3.3 General Sci-Fi / Tactical

| Resource | Type | Link |
|---|---|---|
| Arwes | Full sci-fi framework — animations, sound effects, React 18 + SSR. Alpha; does not work with React strict mode or RSC. | https://arwes.dev/ · https://github.com/arwes/arwes |
| augmented-ui | Pure CSS, no JS. Angled/clipped corners, borders, inlays via ~150 custom properties. ~93% browser support. BSD-2. | https://augmented-ui.com/ · https://github.com/propjockey/augmented-ui |
| Cosmic UI | TailwindCSS + SVG-first, zag.js for accessible interactive logic, framework agnostic | https://next.jqueryscript.net/tailwind-css/sci-fi-ui-components-cosmic/ |
| `MYRWYR/CSS-sci-fi-ui` | Small CSS framework for sci-fi/futuristic UI | https://github.com/MYRWYR/CSS-sci-fi-ui |
| uiverse.io | ~90 free open-source "star wars"-tagged CSS/Tailwind elements, copyable to Figma | https://uiverse.io/elements?search=star+wars |

### 3.4 Visual Reference (no code — inspiration only)

| Resource | Link |
|---|---|
| Game UI Database — Starfield (UI screenshots) | https://www.gameuidatabase.com/gameData.php?id=1880 |
| HUDS+GUIS — Star Wars UI analysis across all eras | https://www.hudsandguis.com/home/2016/3/14/star-wars |
| Star Wars UI Library (Figma community file) | https://www.figma.com/community/file/975862977200081795/star-wars-ui-library |
| Cassette Futurism UI collection | https://andrewsuniverse.com/post/ui-inspiration-cassette-futurism |
| NASA SDO live dashboard (real NASA telemetry UI) | https://sdo.gsfc.nasa.gov/data/dashboard/ |
| Apollo Launch Control panels (KSC Firing Room hardware) | https://apollolaunchcontrol.com/Apollo_Launch_Control/Control_Panels/Control_Panels.html |
| Project Apollo NASSP — CSM panel controls & displays | https://nassp.space/index.php/Panel_Controls_and_Displays_(CSM) |
| Starfield Wiki — "NASA punk" definition | https://starfieldwiki.net/wiki/General:NASA_punk |

---

## 4. Aesthetic Definitions

### NASA Punk

Coined by Starfield art director Istvan Pely. The style is characterized by 1970s NASA inspiration and a prioritization of function over style — his framing was that there aren't holograms everywhere, there are tactile buttons you want to press, and that it should be thought of as a period piece rather than something futuristic.

Lead artist framing: a grounded, relatable sci-fi universe extrapolated believably from current-day space technology.

**Design consequences:**
- Chunky physical controls (even when virtual)
- Analog gauges alongside digital readouts
- Monospace type
- CRT / terminal displays
- Beige, gray, black; green or amber phosphor
- Visible structure — no decoration that isn't doing a job

### Cassette Futurism

The 1970s–80s analog-electronics aesthetic: Alien (1979), Blade Runner, Battlestar Galactica, Signalis, Severance, Silo. Chunky bezels, monochromatic displays, amber-on-black, physical buttons. Overlaps heavily with NASA Punk but is broader and more consumer-electronics-flavored.

### Alien (1979) MOTHER terminal — the strongest single reference

**Visual:**
- Monospace green on black
- Chunky rectangular panels
- Blinking cursor
- Slow typewriter text reveal
- CRT scanlines
- Slight screen curvature
- Phosphor glow on glyphs

**Interaction:**
- Keyboard-only
- Command-line query/response
- Procedural status readouts

---

## 5. UI Mockups

### 5.1 Terminal-wrapper GCS layout

```
┌────────────────────────────────────────────────┐
│ ROCKETCHIP MISSION CONTROL SYSTEM  V1.0        │
│ LINK ESTABLISHED // TELEMETRY ACTIVE           │
├────────────────────────────────────────────────┤
│                                                │
│  [ANALOG GAUGE: ALT]  [ANALOG GAUGE: VEL]      │
│                                                │
│  ┌──────────────────────────────────────────┐  │
│  │ ALTITUDE (M ASL)        [PLOT AREA]      │  │
│  │                                          │  │
│  │ VELOCITY (M/S)          [PLOT AREA]      │  │
│  │                                          │  │
│  │ ACCELERATION (G)        [PLOT AREA]      │  │
│  └──────────────────────────────────────────┘  │
│                                                │
│  SYSTEMS STATUS:                               │
│  ├─ POWER       [████████░░] 87% NOMINAL       │
│  ├─ TELEMETRY   [██████████] OK  -78dBm        │
│  ├─ SENSORS     [██████████] ALL ACTIVE        │
│  └─ PYRO        [░░░░░░░░░░] SAFED             │
│                                                │
├────────────────────────────────────────────────┤
│ T+ 00:14:27 | ALT: 2847M | Vz: +127M/S         │
└────────────────────────────────────────────────┘
```

### 5.2 Hybrid dashboard — themed chrome around OpenMCT

```
┌─────────────────────────────────────────┐
│ ROCKETCHIP GCS - TELEMETRY LINK ACTIVE  │ ← themed header
├──────────┬──────────────────────────────┤
│ SYSTEMS  │                              │
│ ├ POWER  │  OpenMCT Telemetry Plots     │ ← OpenMCT core
│ ├ COMMS  │  (real-time data)            │
│ ├ FLIGHT │                              │
│          │                              │
├──────────┴──────────────────────────────┤
│ ALT: 2847m | VEL: 127m/s | LINK: -82dBm │ ← themed status bar
└─────────────────────────────────────────┘
```

### 5.3 Generic theme-layer structure

```
┌─────────────────────────────────────────┐
│ Theme Chrome (NASA Punk or LCARS)       │
│ ├─ Header (mission info, clock)         │
│ ├─ Sidebar (systems status)             │
│ ├─ Main: OpenMCT telemetry display      │
│ │   └─ Real-time plots, gauges, data    │
│ └─ Footer (link status, key metrics)    │
└─────────────────────────────────────────┘
```

### 5.4 Telemetry readout block (monospace alignment demo)

```
T+ 00:14:27
ALT   2847.3 M ASL
VEL    127.8 M/S  ↑
ACC     -9.2 G
TEMP   +23.4 C
BATT    3.78 V
RSSI     -78 dBm
```

---

## 6. Code Fragments

### 6.1 Phosphor-green base theme with scanline overlay

```css
@import url('https://fonts.googleapis.com/css2?family=VT323&display=swap');

:root {
  --phosphor-green: #33ff33;
  --screen-bg:      #0a0a0a;
  --panel-bg:       #1a1a1a;
  --border-color:   #2a4a2a;
}

body {
  background: var(--screen-bg);
  color: var(--phosphor-green);
  font-family: 'VT323', 'Share Tech Mono', monospace;
  font-size: 18px;
}

/* Scanline overlay — sits above everything, passes clicks through */
body::before {
  content: '';
  position: fixed;
  inset: 0;
  background: repeating-linear-gradient(
    0deg,
    transparent,
    transparent 2px,
    rgba(51, 255, 51, 0.03) 2px,
    rgba(51, 255, 51, 0.03) 4px
  );
  pointer-events: none;
  z-index: 9999;
}
```

### 6.2 Hybrid font strategy (the general-purpose lesson from §7)

```css
/* Prose, labels, documentation */
body {
  font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
}

/* Anything where character position carries meaning */
.telemetry-value,
.sensor-reading,
.log-output,
.code-block,
.timer-display {
  font-family: 'IBM Plex Mono', 'Consolas', monospace;
  font-variant-numeric: tabular-nums;
}
```

### 6.3 Frame-wrapper skeleton

```html
<div class="crt-terminal">
  <div class="scanline"></div>
  <div class="terminal-header">
    ROCKETCHIP MISSION CONTROL - FLIGHT 047
    TELEMETRY ACTIVE
  </div>
  <iframe src="openmct/index.html" class="mission-display"></iframe>
  <div class="terminal-footer">
    STATUS: NOMINAL | LINK: STRONG | TIME: [MISSION CLOCK]
  </div>
</div>
```

### 6.4 Deployment sketch (Raspberry Pi)

```bash
sudo apt install nginx
git clone https://github.com/nasa/openmct.git
cd openmct && npm install && npm run build
# add theme CSS, configure nginx for LAN access
# reachable at http://groundstation.local
```

---

## 7. Monospace — The General-Purpose Finding

This came out of a side question and turned out to be the most broadly applicable result of the session. It is **not** tied to the retro aesthetic.

### Definition

Monospace (fixed-width) means every glyph occupies identical horizontal space. `i` and `M` are the same width. Proportional fonts vary width per glyph.

### Why 1980s terminals used it

1. **Character grid** — displays were a fixed grid (VT100: 80 columns × 24 rows). Glyphs were drawn into identically-sized cells.
2. **Hardware simplicity** — character ROM stored same-size bitmaps (8×8, 9×16). Rendering was a bitmap blit at a computed cell offset; no width tables, no kerning.
3. **Memory efficiency** — the screen buffer stored bare ASCII. `"HELLO"` was 5 bytes with no position or width metadata; column N was always at offset N.

### Why it still matters

Monospace is the *correct technical choice*, independent of styling, whenever character position carries meaning:

- **Numeric columns** — digits align, the eye scans down instead of re-parsing each row
- **Code and indentation** — structure is visible
- **Log and serial output** — timestamps and fields line up
- **Fixed-width UI elements** — `[████████░░] 80%` only renders predictably in monospace
- **ASCII diagrams and box-drawing** — box characters only join correctly on a fixed grid

### Real-world precedent

The Apollo Guidance Computer DSKY was a 2×16 character display where position *was* semantics — `V16N36` (Verb 16, Noun 36) and sign-aligned `+00123` readouts depended on every character occupying a known slot.

### The practical rule

Use proportional type for prose and labels. Use monospace for machine output, numbers, code, and anything with fixed-width layout. When a proportional face is wanted but numbers must still align, `font-variant-numeric: tabular-nums` forces same-width digits without switching the whole face.

**Applies to RocketChip beyond the GCS:** the CLI over USB CDC, serial console output, and any fixed-frame log format rendering are all cases where this is a correctness concern, not a taste one.

---

## 8. Why There's No All-in-One NASA Punk Kit

**LCARS has mature frameworks because:** it's a single coherent, canonical design system with explicit visual rules and a large fanbase — easy to codify.

**NASA Punk doesn't because:** the term was coined in 2022–23 around a single game; cassette futurism is broader and less codified; and there's no canonical reference to encode. The pieces exist (CRT effects, terminal components, monospace type, gauge widgets) but nobody has assembled them into a telemetry-oriented kit.

**Implication for RocketChip:** assembling one is the path, and doing so produces something extractable later. The suggested shape, if it is ever pulled out as a standalone library:

```
rocketchip-ui/
├── components/
│   ├── AnalogGauge.jsx
│   ├── SevenSegmentDisplay.jsx
│   ├── StatusPanel.jsx
│   ├── MissionClock.jsx
│   └── TelemetryPlot.jsx
├── themes/
│   ├── apollo.css   (green on black)
│   ├── shuttle.css  (amber)
│   └── mother.css   (Alien aesthetic)
├── layouts/
│   ├── MissionControl.jsx
│   └── FlightDirector.jsx
└── openmct-integration/
    └── nasa-punk-plugin.js
```

Caveat worth flagging before anyone commits to this: extracting a UI framework is scope that competes with flight software work. Treat it as a possible byproduct, not a goal.

---

## 9. Open Questions

- Theme switching mechanism — build-time or runtime? Runtime implies both themes ship, which doubles the CSS surface.
- Does the Fruit Jam (RP2350B) field GCS share any of this? It uses bespoke C/C++ with DispHSTX or Adafruit_DVI_HSTX — no web stack, so the *aesthetic* transfers but no code does. Keeping the two visually consistent is a design constraint worth stating explicitly.
- Sunlight legibility at the pad — green-on-black is high contrast but low total luminance. Does an outdoor/high-brightness variant need to exist?
- CRT effects (scanlines, flicker) are charming for five minutes and then potentially annoying during a real flight. Toggleable? Off by default during active telemetry?
- Sound: event beeps are thematically right and operationally useful, but need to not become alarm fatigue.
- Does the LCARS theme create any trademark exposure for a crowdfunded open-source project? The existing frameworks are careful to describe themselves obliquely ("a certain popular sci-fi franchise") — that hedging is a signal.

---

## 10. Recommended Next Steps

1. **Prototype (1–2 days)** — OpenMCT on the Pi Zero 2W, green-on-black terminal CSS, VT323, custom header, fed with canned telemetry. Purely to validate that the aesthetic survives contact with real data density.
2. **Telemetry adapter** — RFM95W serial → packet parse → OpenMCT telemetry provider. This is the real work and is independent of theme choice.
3. **Core widgets** — AnalogGauge, DigitalReadout, StatusIndicator, MissionClock, SystemsPanel.
4. **LCARS theme** — only after NASA Punk is working end to end.
5. **Council review** — theme selection is a branding decision with crowdfunding implications, which makes it a candidate for the council process rather than a solo call.

---

## Appendix A — Conversation Transcript (condensed)

> Condensed from the working session. Assistant turns are summarized; the substance and all findings are preserved above in §1–§10.

**User:** For an actual computer side program to help with RC and serve as the GCS I'm considering LCARS for the visual language. Are there any texture packs or whatever you'd call out there it that I could use for the UI?

**Assistant:** Searched for LCARS frameworks. Found four web-based options — `@starfleet-technology/lcars-react` (React/TypeScript, Stencil web components), `joernweissenborn/lcars` (pure CSS, ~70KB, no JS), `louh/lcars` (responsive, tablet-friendly), and LCARS-SDK (webview dev kit with data connectors) — plus two complete applications, LCARS 47 (Windows/macOS freeware) and lcarsde (Linux desktop environment). Recommended starting with the pure-CSS framework for OpenMCT theming, or the React package for custom panels.

**User:** Ooh I was initially thinking of a locally hosted program but a MCT wrapper actually seems like a really cool idea

**Assistant:** Argued the wrapper approach is better than a standalone program — OpenMCT already provides real-time visualization, historical playback, telemetry dictionaries, plugin architecture, and layout persistence. Laid out three integration options (CSS override, custom Vue plugin, frame wrapper), a Pi deployment sketch, the RFM95W→adapter→OpenMCT data flow, and an example telemetry dictionary entry.

**User:** That's very intriguing. Especially the one that's designed to work with iPads for a potential mobile app. I know there's a bit more variance in this but what about Star Wars?

**Assistant:** Searched. Found no Star Wars–specific UI framework — the aesthetic isn't codified the way LCARS is. Redirected to general sci-fi frameworks: Arwes (animations + sound, React 18, alpha), augmented-ui (pure CSS clipped corners, ~150 custom properties, 93% browser support), Cosmic UI (Tailwind + SVG + zag.js). Noted the three Star Wars visual dialects (Imperial: clean/geometric/sharp-angled; Rebel: utilitarian/lived-in; Mandalorian: HUD overlays) and suggested the tactical-HUD direction fits rocket telemetry better than either LCARS or generic Star Wars. Listed Figma and HUDS+GUIS as visual reference.

**User:** Ok now leaning towards what I might want the actual default UI to be. What about anything that's evocative of the shuttle era or even Starfields "NASA Punk" or aka shuttle punk style

**Assistant:** Searched NASA Punk and cassette futurism. Quoted Pely's definition (1970s NASA inspiration, function over style, tactile buttons not holograms, "think of it as a period piece"). Found `Imetomi/retro-futuristic-ui-design` (React CRT components, MIT), `HairyDuck/terminal` (CRT effects + VT323), SRCL (terminal component library), `fraawlen/cassette` (C23 toolkit — philosophy reference only), hacker.css, theme.park terminal themes. Gave color scheme options (green/amber/white/beige), font list, three OpenMCT integration approaches with CSS, the terminal-wrapper mockup, and the hybrid dashboard mockup. Argued this direction wins for RocketChip on authenticity, legibility, professionalism, and outdoor contrast.

**User:** Alien MOTHER UI is a great reference. So I guess there isn't any specific all in one kit that fits this?

**Assistant:** Confirmed the gap. Explained why LCARS has frameworks (single canonical system, large fanbase, explicit rules) and NASA Punk doesn't (term coined 2022–23, cassette futurism broader and less defined, no canonical reference). Broke down the MOTHER terminal into visual and interaction elements. Proposed assembling a kit from parts, sketched the `rocketchip-ui/` library structure, gave a phased plan and a starter HTML/CSS scaffold.

**User:** Summarize your findings and prompt Claude Code to add this to a new feature document called GCS_Program. I think we can include off of the potential resources the LCARS one is a strong contender as is the more simple NASA Punk UI for the default

**Assistant:** Summarized the three directions in a comparison table and produced a full Claude Code prompt for `docs/features/GCS_Program.md` — overview, hardware/software stack, both themes with their resource lists, integration strategy, core features, five development phases, data flow, network access, open questions, related documents, and references.

**User:** What exactly do you mean by monospace in regards to the 80s crt UI?

**Assistant:** Explained fixed-width vs. proportional, then the three historical reasons terminals used monospace (character grid, character-ROM bitmap simplicity, screen-buffer memory efficiency). Covered the functional benefits (column alignment, predictable layout, technical feel), listed modern web faces (VT323, Share Tech Mono, Courier New, IBM Plex Mono), and cited the Apollo Guidance Computer's position-dependent `V16N36` display format.

**User:** Oh so that's definitely something good to note even in general when not going for a certain "vibe"

**Assistant:** Agreed and generalized it. Monospace is the correct choice — independent of aesthetic — for numeric tables, code, log/serial output, fixed-width elements like progress bars, and ASCII diagrams. Recommended the hybrid strategy (proportional for prose, monospace for machine output) and `font-variant-numeric: tabular-nums` as the middle path. Cited GitHub, IDEs, dashboards, and cockpit displays as precedent.

**User:** give me a md file summarizing this entire conversation including links to any visual packs we found and any UI mockups we did as well. If you can fit it in the file give a transcript of the conversation as well

**Assistant:** This document.

---

## Appendix B — Sources Consulted

- Starfield Wiki, "NASA punk" — https://starfieldwiki.net/wiki/General:NASA_punk
- NME on Starfield's NASA-Punk style — https://www.nme.com/news/starfield-developers-share-details-on-the-games-nasa-punk-style-3165137
- PC Gamer on the NASA-punk visual style — https://www.pcgamer.com/starfield-aims-for-a-nasa-punk-visual-style/
- Domus, "Starfield's NASApunk" — https://www.domusweb.it/en/news/2023/09/01/nasapunk-the-new-aesthetics-of-spacial-exploration.html
- Game Rant, NASA Punk explained — https://gamerant.com/starfield-nasa-punk-aesthetic-explained/
- TV Tropes, Cassette Futurism — https://tvtropes.org/pmwiki/pmwiki.php/Main/CassetteFuturism
- augmented-ui docs — https://augmented-ui.com/docs/
- Arwes — https://arwes.dev/
- OSnews on the Cassette toolkit — https://www.osnews.com/story/141697/cassette-a-posix-application-framework-featuring-a-retro-futurist-gui-toolkit/
