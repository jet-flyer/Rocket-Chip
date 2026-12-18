# Starcom Whiteboard

**Purpose:** Active flags for **Starcom-only** work. Rocket-Chip firmware leftovers stay on the repo-root [`AGENT_WHITEBOARD.md`](../AGENT_WHITEBOARD.md).

> Same IRL-whiteboard rule as the root board: when an item is done, **erase the row**. The library log is [`CHANGELOG.md`](CHANGELOG.md); this file only surfaces what still needs attention.

Phase / next increment: [`STATUS.md`](STATUS.md). Sequence: [`docs/IVP.md`](docs/IVP.md) (through 25). Living locks: SAD / ICD / CONFORMANCE / IVP. Do not duplicate the IVP table here.

Consumer how-to: [`docs/USER_GUIDE.md`](docs/USER_GUIDE.md).

Worktree: `C:\Users\pow-w\Documents\starcom_dev` (`grok/sc-dev`).

---

## Re-evaluate Prox-1 vs USLP for Starcom (OPEN) (2026-10-05)

Order: Row A (deviation survey) research deliverable is in `docs/research/` (survey, rationale, clause map, R-rows, `prox1_vs_uslp.md`). Product outcome still waits on Nathan.
Why: Earth-orbit and deep-space ground links normally use TM, TC, AOS, or USLP, not Prox-1. 210.0-G-1 2.2.1 says the name "Proximity" contrasts the protocol with Packet Telemetry/AOS used for Earth-deep space links, and says distance is "not intended to be the only distinguishing feature".

211.0-B-6 1.1: proximity links are "short-range, bi-directional, fixed or mobile radio links ... short time delays, moderate (not weak) signals, and short, independent sessions". This profile may still fit a rocket-to-pad link. Not decided.

211.1-B-4 3.3.1 provides for near-Earth use by changing only the Physical Layer frequencies, with strict ITU compliance. Pink Book 211.1-P-4.2 3.3.1 drops that sentence (Duke); no replacement text found.

USLP 732.1-B-3 (June 2024) 1.1: for "space-to-ground, ground-to-space, or space-to-space communications links". OreSat uses USLP + COP-1 + SDLS.

Inputs: `docs/research/` Row A results; Duke side-by-side (hail, half-duplex turnaround, COP-P vs COP-1, frame overhead, sync/coding books each one needs) with clause citations; current pink books and other book colors.

Outcome is Nathan's decision. No code or doc claims change until then.

OPEN. Nothing is decided.

---

## ASD-STE100 for documents (LATER) (2026-10-04)

Same row as the root `AGENT_WHITEBOARD.md`. Owner will make ASD-STE100 the wording standard for Rocket-Chip documents and Starcom documents. Not this sitting.

`docs/USER_GUIDE.md` is the example and is done. Do not rewrite it again for this row. Do not rewrite the other Starcom docs until the root row is scheduled.

---

## Space Packet as the core unit (LATER) (2026-10-19)

Moved from the root board 2026-10-21. The RC-side file list (MAVLink paths to sort) stays on the root board.

- Nathan (2026-10-19): the code handles the core unit of information, the CCSDS Space Packet (133.0-B-2, June 2020). Every other format is a translation layer on top. No translating back and forth, and not through MAVLink. Larger job, after the FSK pivot.
- Today the ground station re-encodes received packets for its USB output (root board, RC side).
- Candidate path (not decided): the ground station passes Space Packets over USB. Yamcs decodes CCSDS natively and loads XTCE packet definitions; Open MCT displays through the openmct-yamcs plugin (Goddard 2026-10-19: yamcs.org, docs.yamcs.org mdb, github.com/akhenry/openmct-yamcs).
- Network forwarding (wanted now, not only pro; Nathan via Duke 2026-10-19): station passes what it receives to another GCS over Wi-Fi or a network. Space Packets over TCP first; Yamcs takes packets over TCP natively (docs.yamcs.org links). SLE (913.1-B-2 transport; RAF / FCLTU service books, issues unverified) only when the other end is an outside ground system that expects it (Duke inference). SLE has sessions (bind, start, transfer), so it costs more than a raw stream.
- Pro version: XTCE 660.0-B-2 describes packets for the PC side (Duke; current issue not yet checked on the ccsds.org index). SLE (Space Link Extension) moves space-link data between ground stations, control centres and users over ordinary networks, never the radio link (910.3-G-3, Duke 2026-10-19). Services: Return All Frames 911.1, Return Channel Frames 911.2, Return OCF 911.5, Forward CLTU 912.1, Forward Space Packet 912.3; Internet mapping 913.1-B-2. Issues of 911.x/912.x unverified (ccsds.org links 404 on 2026-10-19). Yamcs plugin yamcs-sle covers RAF, RCF, FCLTU.

---

## COP-P sync indication (OPEN) (2026-10-19)

Moved from the root board 2026-10-21 (root row: COP-P open checks, item 4, "lock" never goes stale). **What Prox-1 says (Duke, 211.0-B-6).** It has no COP-P "lock". The closest concept is FOP-P sync. SYNCH_TIMER (7.2.2 i) is cleared by a valid PLCW (SE2) and started by an invalid one (SE3), and expiry (SE4) gives COP-P LOSS OF SYNCHRONIZATION (Annex D item 8). No table event starts it on plain silence (Duke's reading). The informative prose in 4.2.2.1 expects a not-synchronized notice when no valid PLCW arrives in time. Timeout values and display behavior are left to the implementation.

---

## CCSDS-driven LED and notification bridge (OPEN) (2026-12-16)

Replace the Station LoRa-only RSSI LED bar logic (`src/active_objects/ao_radio.cpp` `handle_rssi_bar()` -> `AO_LedEngine`) with a CCSDS-driven link-state notification surface (MAC hailing/connecting, active session, COP-P sync/loss, and signal quality across both LoRa and FSK bearers). Keep Starcom core (`starcom/src/ccsds/`) strictly protocol-pure; place the CCSDS-to-notification mapping in a non-core Starcom layer (adapter/helper) so RocketChip's `AO_LedEngine` only renders hardware LEDs. Tied to `COP-P sync indication` above.

---

## APID-to-path assignment (LOOK) (2026-10-21)

Moved from the root board 2026-10-21. When the network grows past one ground/vehicle pair (other nodes, repeaters), revisit how APIDs map to managed data paths. Project decision (133.0-B-2 2.1.3). Options: a separate ACK APID, or a written rule that APID 0x003 plus the Packet Type bit names the path (4.1.3.3.4.2, 4.1.3.3.2). Relays forward packets without owning the count (2.1).

---

## ESP32 repeater station with two-radio duplex (LATER) (2026-11-21)

Nathan's idea: a dedicated ground repeater station on the ESP32-S3 Reverse TFT Feather (#5691) on hand, or an RP2350 board. The RFM95W (SX1276) and LoRa in general are half-duplex, and no LoRa chip receives while it transmits, so a one-radio repeater is store-and-forward and spends double airtime. With two of the four RFM95s, one radio always listens on the downlink frequency and the other re-sends on a second frequency, so the station never goes deaf while it sends. Planned build: the Feather plus two RFM95W FeatherWings on Adafruit's FeatherWing Tripler. Both wings share one SPI bus, so wire each wing's CS, RST and IRQ jumpers to different pins. On the Tripler the radios sit only centimeters apart, so take each wing's antenna out on coax to its own external antenna and space those antennas apart (vertical spacing on a mast, or a few meters). Both radios are in 902-928 MHz, so put the two frequencies near opposite ends of the band. Measure how much the RX radio loses while the TX radio sends before buying a cavity duplexer. Builds on the Stage 12A relay test (0 CRC errors) and IVP 7 `repeatPltu` / IVP 12 buffered. ESP32 extras on the same box: phone dashboard over Wi-Fi, MAVLink UDP to QGC, TFT pages on the three buttons.

---

## Station readiness bit on air (WANTED)

Moved from RC board. Council A3: one bit the vehicle GO/NO-GO can consume (station ready). Today the channel is command-only; no periodic TM-back. COP-P is the air; do not invent a second ARQ. Not IVP 0–25. Not a license this sitting.

---

## SDLS 355.0 telecommand auth (WANTED)

Moved from RC board. CCSDS 355.0 for the Rocket profile — frame auth, not CFDP checksum. Library increment when scheduled, above `starcom::ccsds`. Magenta 354.0-M-1 (Symmetric Key Management, Dec 2023) is a design checklist for this row: it adds no wire format and leaves the initial shared secret to the mission. SDLS itself is Blue (355.0-B-2, 355.1-B-1), so no Orange decision. Cite it when this row is scheduled. Review: Duke 2026-10-03; notes not in repo. Not IVP 0–25. Not a license this sitting.

---

## CFDP post-mission offload (WANTED) (2026-08-27)

Owner-wanted. **CCSDS 727.0** file delivery with a checksum over the blob — data offload after a mission, not live TM. Rides in Space Packet user data. Not IVP 0–25. Not SDLS 355.0 (that is telecommand frame auth; RC whiteboard has SDLS for the Rocket profile). Not PLTU CRC-32.

When scheduled: own stack module above `starcom::ccsds`, not a codec sitting.

Magenta 722.1-M-2 (CFDP Unitdata Transfer Layers) is the book to read when this row is scheduled. Its PDF is marked "DRAFT RECOMMENDED PRACTICE" on every page although ccsds.org lists it as July 2026, so UNVERIFIED as final. Review: Duke 2026-10-03; notes not in repo.

---

## Magenta Books triage (REFERENCE) (2026-10-03)

CCSDS A02.1-Y-4 6.1.4.3 (p. 6-5) calls a Magenta Book "a full-fledged specification at a peer level with Recommended Standards (Blue Books)" but "typically not directly implementable for interoperability or cross support". Its Statement of Intent is not identical to Blue: it adds "more descriptive in nature ... general guidance" and drops Blue's "following understandings" bullets. Where a Magenta Book uses shall, it defines it as "binding and verifiable", same as Blue. 211.0-B-6 lists 320.0-M-7 among provisions that "constitute provisions of this document".

Useful now: 354.0-M-1 (SDLS row above) and 320.0-M-7 SCID assignment (rules to know and document; its only self-assigned-ID allowance covers simulators that never radiate RF; whether a hobby rocket counts as a spacecraft is UNVERIFIED). Useful later: 722.1-M-2 (CFDP row above), 351.0-M-1, 350.8-M-3, 311.0-M-2. Not useful for the RP2350 or the Starcom link: 523.2-M-1 (its 1.3 says it does not address flight software or embedded systems), 652.0-M-2 (use only as a self-check list for our own archive), SOIS 851 to 855 (service definitions only; SpaceWire mapping is left to other groups per 850.0-G-2 2.9.5), 876.1-M-1, 882.0-M-1, 901/902/921 cross support. No Magenta text searched mentions LoRa, amateur, or hobby use. Not decided; nothing scheduled. Notes: Duke, 2026-10-03. Research note: `docs/research/magenta_review.md`.

---

## FPGA compliant PHY + decode port (HELD) (2026-08-28)

Held until **base-level verification on the FPGA board**. Not increment 19. Not a license to start without that sitting.

**Already in (do not redo):** increment 18 uncoded `PhyTier` none / best_effort on the host path. Increment 19 is host encode (conv K=7 r=1/2 with G2 inversion, LDPC (2048,1024) + CSM + codeword randomize). Host goldens close 19. Buzz: Forgix / Snickerdoodle / Pi stay off the bench while 19 is host encode.

**Held — cut these as their own sittings, not as 19 leftovers:**

1. **`PhyTier::compliant` / 211.1 waveform / FPGA bitstream** (the 18 claim we did not make). HDL sim before bitstream (Researcher). Same codec vectors as the host uncoded path. No Electra / UT product claim.

2. **Decode port.** Researcher 2026-08-27: projection, not P&R. Encode is tiny. Viterbi K=7 decode is the wrong class for Forgix T8 (~7.4k LE), let alone LDPC (2048,1024) decode. Snickerdoodle on hand is the one (~17.6k LUT). Same call as Pluto: not in the LDPC decode ballpark.
   - Honest default for this stack: **Pi as GCS decode** (can hang on HW Nathan already has, after encode goldens exist).
   - Hook the Snickerdoodle when we want a **real utilization number** for a decode port, not to close 19.

**Board order (Nathan 2026-08-28):** Forgix first, Snickerdoodle later. Snickerdoodle was only in play because it is on hand (the one, ~17.6k LUT). Forgix T8 is the encode / `PhyTier::compliant` vehicle (encode is tiny).

Owner split: Researcher FPGA / Blue Book / sim-before-bitstream. Hamilton decode as a later software port (Pi first). Buzz bench bring-up when Nathan says.

---

## Dead code vs unused Starcom features (OPEN) (2026-10-04)

Source: the LoRa/CCSDS stack audit of origin/main 53bfaedd (2026-10-04). Nathan wants these items noted although they are not fixed. Nothing is removed yet. Every item below needs Nathan's decision.

**A) Dead code on the RC side (no caller, no plan)**

- **F3: `ROCKETCHIP_STAGE_T3_MAVLINK`.** Where: `CMakeLists.txt:1100-1103`. Option still exists in CMake (off by default); confirm removal with the RC-side Space Packet / MAVLink cleanup. Disposition: needs Nathan's decision.

**B) Starcom features RC does not use (yet)**

- **cop1, clcw.** The firmware does not link `cop1` or `clcw` (`conv` and `ldpc` are now live in continuous FSK). Disposition: needs Nathan's decision.
- **USLP (F11).** Where: `uslp.cpp`, `crc32.cpp:29-45`. No code calls `coppInitUslp`, so `e.uslp` stays false. The firmware links `uslp.cpp.obj` (2,070 B text), `crc16Fecf` (78 B), `coppEncodeUslp` (226 B), `coppReceiveUslp` (186 B), `coppInitUslp` (64 B), and `uslpFrameLen` (140 B). Cost: about 2.6 to 2.8 KB of flash (measured or derived). Disposition: needs Nathan's decision.
- **`starcom/adapters/rp2350` radio abstraction and PIO bit pipe (F12).** Where: `radio_bus.cpp`, `pio_port.cpp`, `phy.cpp`, `radio_port.hpp` in `starcom/adapters/rp2350`. Second radio abstraction; firmware links only `Starcom::starcom`. Cost: 0 B of flash today. Disposition: needs Nathan's decision.
- **`huntPltu`.** Where: `pltu.cpp:196`. Not called by RC firmware today. Disposition: needs Nathan's decision.

Nothing is removed yet.

---

## Cite the book section for each function (OPEN) (2026-10-04)

Nathan wants each function to show which book section it comes from. Nathan says almost all Starcom functions come from the CCSDS books.

**Rule:** every Starcom function that comes from a CCSDS book cites the book number and the section in a short comment. Use one line per function. Example: `CCSDS 211.2-B-3 3.6.5`. Do not use long comment blocks. The code stays clean.

A function with no book section needs a reason or a review.

Nathan said on 2026-10-04 that the byte pump file was written without need, and that it grew into a kitchen sink file. This row records his statement. This row does not check it.

**Current practice** (checked with grep in `starcom/src` on 2026-10-04):

- `starcom/src/ccsds/pltu.cpp:185`: `// 211.2 §3.6.4 c: unrecognized version — keep searching for the next ASM.`
- `starcom/src/ccsds/space_packet.cpp:51`: `// 133.0-B-2 §4.1.3.3.3.4: Idle Packet secondary header flag is 0.`

The current cites do not always name the issue. Line 185 of `pltu.cpp` writes `211.2`, not `211.2-B-3`. No count was made of functions with a cite and functions without a cite. No code is changed yet.

---

## Project choices the books leave to us (OPEN) (2026-12-06)

the user asked on 2026-12-06 to go over each point where a CCSDS book says the choice is ours. He is not sure these choices got enough thought. Make a list of each such point, the book text, what Starcom does today, and the reason. Then go over the list with Nathan. Examples found so far (Duke, 2026-12-06), not a full list:

- Hailing channel: "enterprise specific", set by the default Physical Layer configuration (211.0-B-6 6.2.4.15; 211.1-B-4 3.3.2.3.1 NOTE). Today the hail value is the boot default (ruling HC1), loaded only at session init (`src/starcom_adapt/prox_link_session.cpp`, replacing retired `byte_pump.cpp`). AO_Radio does not read a saved radio config (`ao_radio.cpp`, `main.cpp`).
- Hail_Lifetime: "may be locally defined" as a duration or a repeat count (211.0-B-6 6.2.4.14.2).
- How the service primitives are made available to the user: "not constrained" (211.2-B-3 B1).
- APID-to-path assignment: see the APID row above (133.0-B-2 2.1.3).
- COP-P timeout values and display behavior: see the COP-P sync row above.

Search each book for words like "enterprise specific", "locally defined", "implementation", "mission", and "managed parameter" to find the rest. Do not change code or CONFORMANCE rows from this row alone.

---
