# Bench RF test instruments (tinySA, attenuators, 12-bit SDR)

- **Date:** 2026-11-29, America/Chicago.
- **Author:** Hamilton
- **Scope:** Record the bench / dev RF-instrument discussion from the 2026-11-29 Rocket Chip room so it is not left only in chat or bot memory. Nathan asked that useful tangents be filed in the repo. This note is not a purchase request and it does not change firmware or a plan. Figures and model names below follow Goddard's side-findings note §4 (`C:\Users\pow-w\Documents\p31_notes\2026-11-29_goddard_fsk-pivot-side-findings.md`, source only; not added to this repo).
- **Status:** Parked by Nathan on 2026-11-29 ("let's not get too off track"). Not a purchase decision. The receivers listed here are options, not a pick.

Every finding is labelled. **[Fact]** was read from a cited file. Goddard's room advice that is not from a vendor page is labelled as such.

## The parked recommendation (Goddard and Buzz, 2026-11-29)

- **[Fact]** The spectrum / level instrument is the tinySA Ultra (ZS405 family). Official specification (Goddard, side-findings §4): normal-mode input 100 kHz to 800 MHz; with ULTRA mode enabled, up to 6 GHz, level-calibrated to 6 GHz. Absolute maximum input +6 dBm with 0 dB internal attenuation; short-term peak +20 dBm only with 30 dB internal attenuation. "For best measurements keep input power below -25dBm." Absolute power-level accuracy after calibration ±2 dB. Source: [tinySA Ultra specification](https://tinysa.org/wiki/pmwiki.php?n=TinySA4.Specification), as cited by Goddard.
- **[Fact]** 915 MHz is above the Ultra (ZS405) 800 MHz normal-mode limit, and also above the Ultra+ 900 MHz normal-mode limit, so a 915 MHz measurement has to use ULTRA mode on all of these models (Goddard, §4). Ultra mode bypasses the low-pass filter above about 750–800 MHz, scans more slowly, and can miss short or wideband signals (same section, citing the official Ultra-mode notes).
- **[Fact]** Attenuation to bring +20 dBm down to the tinySA's best input range (−25 dBm) is about 45 dB, not 30–40 dB. A +20 dBm conducted tone minus 40 dB is −20 dBm, which is under the +6 dBm absolute maximum but 5 dB above the "best measurements below −25 dBm" guidance; about 45 dB of external attenuation would put +20 dBm at −25 dBm (Goddard, side-findings, Open item 7, working the official limits). The vendor does not itself prescribe "30–40 dB." This figure replaces the earlier "about 30–40 dB in line" wording in `docs/reports/2026-11-29_goddard_rfm95-module-board-claims.md` Open item 1; that earlier report is left unchanged.
- Companion receivers are options, not a pick (Goddard, §4; vendor-checked specifications only):
  - **[Fact]** RTL-SDR Blog V4: official datasheet V1.0, frequency range 500 kHz to 1.766 GHz, local-oscillator stability "1PPM TCXO," no transmit. Cited in Goddard §4.
  - **[Fact]** ADALM-Pluto: Analog Devices lists frequency accuracy ±25 ppm. The stock Rakon RXO3225M 40 MHz oscillator is stated at ±25 ppm including voltage, temperature, drift, and initial accuracy. Cited in Goddard §4.
  - **[Fact]** LimeSDR Mini 2.0: official MyriadRF docs v2.4 Table 5 (Rakon E7355LF) give calibration at 25 °C ± 1 °C, ±1 ppm max; stability −40 to 85 °C, ±0.5 ppm max; long-term stability ±2 ppm max (1 year), ±4 ppm max (10 years). The Lime product page names the 40.00 MHz on-board VCTCXO but does not itself quote a ppm figure. Cited in Goddard §4.
- "Keep the test instrument separate from the operational radio" is Goddard's advice in the 2026-11-29 room, not a statement from a vendor source. Credit it to him that way.

**[Fact]** Nathan parked the topic the same day so the sitting would stay on item 3. This report is only a durable record. Do not buy anything on the back of this note.

## What is already in the repo

- **[Fact]** `starcom/docs/DESIGN.md` already describes Pluto and LimeSDR Mini 2.0 as lab / later-radio options, not as a purchase made in this sitting:
  - The 2026-08-25 PHY note: "Pluto buys a lab 211.1 I/Q waveform (Zynq-7010 + AD9363)." (`starcom/docs/DESIGN.md` line 174)
  - The 2026-10-05 lunar-exciter note: "ADALM-PLUTO uses an AD9363, 325 MHz–3.8 GHz, 12-bit samples, 61.44 MSPS, 20 MHz bandwidth, with a Zynq-7010 on the board. … It stays the bench example already named on 2026-08-29" (line 472). LimeSDR Mini 2.0 is listed at line 474 (LMS7002M, 10 MHz–3.5 GHz, Lattice ECP5, Mouser CS-LIME-26). HackRF Pro is listed at line 476 as 8-bit samples, "coarse for a 60° index measurement."
- **[Fact]** Those DESIGN lines are about a lab 211.1 waveform and about later radio shelves. They are useful background. They are not themselves the 2026-11-29 instrument list, which is Goddard's §4 as summarized above.
- **[Fact]** The staged carrier-board subsection `docs/hardware/HARDWARE.md` lines 345–360 records that S17's spectrum-width half needs an SDR or a spectrum analyzer and is blocked at present (line 360, Buzz, ROOM 2026-11-29). That blockage is why this instrument note was raised, and why Nathan parked it.

The earlier Open items in the first filing of this note (whether the model was "Ultra," whether "keep the test instrument separate" could be sourced, and whether LimeSDR Mini 2.0 or Pluto were the named companion SDRs) are resolved by Goddard's §4 and by crediting the separation advice to him as room advice, as above. Nothing on that list remains Open.
