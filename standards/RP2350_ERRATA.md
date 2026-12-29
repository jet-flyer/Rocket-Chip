# RP2350 Silicon Errata — Compliance Matrix

**Status:** Full 6-month sweep complete 2026-12-29. Covers all 31 errata (`E1`–`E31`) in [RP2350 Datasheet Release 9](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf) build `f6dffdf503a8` (19/11/2026).
**Last datasheet revision checked:** [RP2350 Datasheet Release 9](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf), build `f6dffdf503a8` (19/11/2026), Appendix D (`E1`–`E31`).
**Last pico-sdk version checked:** `2.2.0` (installed locally); upstream `2.3.1` (2026-09-04) release notes reviewed (adds `E30` wrapper, `hardware_flash` QSPI pad preservation, and `PICO_SYNC_EXCLUSIVE_ACCESS_EVENT_WORKAROUND`).
**Last full-sweep date:** 2026-12-29.

**Scope:** All documented RP2350 silicon errata, their applicability to
our hardware (RP2350A on the Adafruit Feather, RP2350B on the Adafruit
Fruit Jam, and other RP2350 boards on hand), and our handling status for
each. Stepping is per board, not per model. Measured steppings: "Silicon
stepping reference" below.

**Why this document exists:** the RP2350 is early-life silicon with an
active errata list. Relying on the SDK to transparently handle every
erratum is unsafe — some errata are acknowledged but not mitigated, and
some mitigations have trigger-path gaps. Without a tracked list, errata
slip through during onboarding and reappear months later as mysterious
deadlocks. See `AGENT_WHITEBOARD.md` 2026-04-22 and LL Entry 36 for
the rot pattern this document prevents.

---

## How to use this document

1. **Before adding any `PICO_…` or RP2350-specific compile flag to
   `CMakeLists.txt`**, scan this document for errata whose workaround
   involves that flag. If the flag is here, add an inline comment
   referencing this file. If not, verify you understand why the flag
   is needed and whether it has errata implications.

2. **When a peripheral misbehaves on RP2350 in a way that doesn't
   reproduce on a different chip**, grep this document by silicon
   block (SIO, QMI, XIP, DMA, …). The observable-symptom column is
   meant to match field behavior quickly.

3. **When a new datasheet revision or pico-sdk release ships**, run
   the maintenance procedure (see "Maintenance" section at the bottom)
   and update the headers at the top.

4. **When a new erratum is discovered by us** (not from the official
   datasheet), add it with ID prefix `R-` (for "RocketChip") and
   document as a candidate for upstream report.

---

## Schema

Each actively-tracked erratum is documented with the following fields.
The schema itself is load-bearing — if a field doesn't apply, write
"N/A" explicitly rather than omitting it, so readers know the question
was asked.

| Field | Purpose |
|---|---|
| **ID** | `E1`, `E2`, … for datasheet-documented; `R-N` for our discoveries |
| **Name** | One-line title from the datasheet (or our coinage for `R-` entries) |
| **Datasheet ref** | Section / page in the RP2350 datasheet |
| **Affected steppings** | A0 / A1 / A2 / A3 / A4 / "all" |
| **Our stepping** | Which of our boards are in the affected set, per board (measured steppings: "Silicon stepping reference") |
| **Silicon block** | IP block or subsystem |
| **Description** | 2-3 sentences of what's broken and when |
| **Trigger conditions** | *All* mentioned trigger paths, not just the primary one |
| **Observable symptom** | How do I recognize this in the wild? |
| **SDK status** | `transparent` / `flag-gated` / `acknowledged-only` / `none` |
| **Our status** | `none-needed` / `SDK-handles` / `workaround-applied` / `gap` / `unverified` |
| **Workaround reference** | `file:line` in our tree, or SDK path, or "N/A" |
| **Fixed in stepping** | Silicon stepping fixed, if any — matters at chip upgrade |
| **Notes** | Incidents, dates, linked whiteboard/LL entries, upstream issues |

For errata that are `none-needed` (we don't use the affected silicon
block), we use the abbreviated **Not-Applicable Table** at the bottom
rather than a full row — keeps the active-risk portion of the document
readable.

---

## Silicon stepping reference

**Our hardware (measured 2026-10-08, Buzz):**
- **Adafruit Feather RP2350 HSTX (vehicle setup):** RP2350**A** package (QFN-60), stepping A2 (SWD read of CHIP_ID).
- **Adafruit Fruit Jam (station setup):** RP2350**B** package (QFN-80), stepping A4 (`picotool info -a`).
- **Forgix:** RP2350**A** package (QFN-60), stepping A4 (`picotool info -a`).
- **Pimoroni Tiny 2350:** RP2350**A** package (QFN-60), stepping A2 (`picotool info -a -f`).

**Stepping source:** the measured list in `docs/hardware/HARDWARE.md`,
"Important Notes" item 2 (chip IDs and read method per board). Stepping
is per board. A board that is not measured has no confirmed stepping.

**A4 silicon is now shipping on new Adafruit Feather HSTX boards** (as
of 2026-03-20 per Adafruit product page revision history). A4 "fixes
E9 and others." If we buy replacement boards, they will likely be A4 —
**the `Affected steppings` and `Our stepping` columns in this document
must be re-checked at that point**, because a non-trivial number of
errata rows move from "affected" to "fixed-in-A3" or "fixed-in-A4" on
that silicon. The Fruit Jam (station setup) is A4 (measured 2026-10-08).

**Procurement note — prefer A4 silicon on future purchases.** On A4
our active-attention errata list shrinks from {E2, E12} down toward
{E2} alone (E9 fixed, E11 still SDK-handled same as A2, E12 at least
partially mitigated). The only remaining active risk on A4 would be
E2's picotool/SWD gap cases. For any multi-board order, specifically
request or verify A4 stepping before accepting. For mixed-stock (some
A2, some A4), label the boards physically so we know which chip has
which errata profile during debug.

**RP2350A vs RP2350B:** different *package* (QFN-60 vs QFN-80, different
pin-out), same silicon die and therefore same errata. An erratum in the
SIO block affects both; a pinout-specific note may differ. Only one
erratum currently differentiates by package: **E3** (A2, QFN-60 package
only).

---

## Summary — Our applicable errata

Of 31 documented errata, one requires active attention from our code
(with incident tracking for its gap cases), one was audited and found
to have only low residual risk, two are fully handled by the SDK /
default clock config, and 27 are not applicable:

| ID | Silicon block | Our status | One-line |
|---|---|---|---|
| **E2** | SIO spinlocks | workaround-applied (R-1/R-2 incident log) | Spinlock mirror writes — primary path closed, warm-reboot and SWD-halt gap cases tracked |
| **E9** | GPIO | audited, no functional exposure | Bank 0 pad leakage — per-pin audit clean, one technically-exposed SPI MISO pin but harmless |
| **E11** | XIP cache | SDK-handles | Cache clean-by-set/way modifies dirty line tag |
| **E12** | USB | SDK-handles (via default clock config) | USB status signal sync — default `clk_sys` > `clk_usb` margin satisfies datasheet workaround |

The remaining 27 errata are listed in the **Not-Applicable Table** at
the bottom, each with a short datasheet reference and reason we're not at risk.

---

## Active Erratum Rows

### E2 — SIO SPINLOCK writes mirrored at +0x80 offset

| Field | Value |
|---|---|
| **ID** | E2 |
| **Name** | SIO SPINLOCK writes mirrored at +0x80 offset (writes to new SIO registers at offsets 0x128-0x17c alias the spinlock registers at 0x108-0x17c) |
| **Datasheet ref** | Appendix D, D.9.2, page 1365 (build 80d627281ed5) |
| **Affected steppings** | A2, A3, A4 (all shipped silicon) |
| **Our stepping** | Per board: Feather (vehicle) A2, Tiny 2350 A2, Fruit Jam (station) A4, Forgix A4 — **all affected** |
| **Silicon block** | SIO — spinlock hardware |
| **Description** | SIO address decoder detects writes to spinlocks by decoding bit 7 of the address. Writes in the range 0x128-0x17c (new RP2350 registers: Doorbells, PERL_NONSEC, RISC-V soft IRQ, RISC-V MTIME, TMDS encoder) are spuriously detected as writes to the corresponding spinlock address 128 bytes below (range 0x108-0x17c). Writing to these high-addressed SIO registers silently sets the corresponding lock to unclaimed. Only affects writes to spinlock registers; reads are correctly decoded. |
| **Trigger conditions** | <ul><li>**Primary (datasheet):** any code writing to SIO registers at offsets 0x128-0x17c while hardware spinlocks are in use. SDK 2.2.0 default of SW spinlocks avoids the primary path.</li><li>**Observed in-tree — warm-reboot path (R-1):** After `picotool -f` calls (USB vendor reboot into BOOTSEL + back), the next boot can hit an E2-signature deadlock. Recovery requires full board VBUS cycle + probe depower. Target reset alone does not clear it.</li><li>**Observed in-tree — SWD halt path (R-2):** `monitor halt` during an in-progress `spin_lock_blocking` wait leaves Core 0 unable to resume cleanly. Same full-power-cycle recovery.</li></ul> |
| **Observable symptom** | Core 0 deadlock at `spin_lock_blocking`, eventual HardFault with **PC=0xeffffffe, LR=0xffffffe9** — canonical lockup signature. USB CDC never enumerates. Core 1 stuck at bootrom `0x000000da` (waiting on a Core-0 cross-core flag that never comes). LED patterns may or may not be visible depending on how early the deadlock fires. |
| **SDK status** | `flag-gated`: SDK 2.2.0 defaults to SW spinlocks on RP2350 (partial mitigation), but does NOT set `PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL=1` by default. This flag disables the EXTEXCLALL bit in `M33_ACTLR` per-core at runtime_init, closing the primary boot-time trigger path. `acknowledged-only` for the picotool/SWD trigger paths — not mitigated. |
| **Our status** | `workaround-applied` for primary boot-time path; `gap` for picotool and SWD paths. |
| **Workaround reference** | `CMakeLists.txt:420` — `PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL=1` under `PICO_PLATFORM STREQUAL rp2350*` guard (paired with `PICO_FLASH_ASSUME_CORE1_SAFE=1` at `CMakeLists.txt:421` for Stage 2B zero-XIP Core 1 SRAM isolation). Closes the primary datasheet path. Operational recovery for R-1/R-2 gaps: unplug board VBUS + replug probe. Avoid warm-reboot triggers (`picotool -f`, `monitor halt` mid-spinlock) where possible — see `docs/FLASHING.md` troubleshooting section. |
| **Fixed in stepping** | Not fixed in any shipping silicon (A2, A3, A4 all affected). Per pico-sdk issues #2495 and #2706. |
| **Notes** | Discovered 2026-04-22: a tiny code diff in `ao_rcos.cpp` shifted the ELF enough to deterministically trigger the boot-time path. R-1 / R-2 tracked in the **Incident log** below — collecting occurrence data before deciding whether to file upstream. |

**Incident log (R-1 / R-2 recurrences).** Add a row every time you hit
an E2-signature deadlock that the `PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL=1`
workaround didn't prevent. Capture enough detail to let future-us spot
patterns without re-investigating from scratch.

| Date | Path | What I did right before | Symptom | Recovery action | USB port / hub | Notes |
|---|---|---|---|---|---|---|
| 2026-08-20 | R-1 then R-2 | NOLINT-bucket flash: `picotool load -f --ser 02FBDDB8E1CA1281`, then OpenOCD `program`/`halt`/`reset halt` for 3-boot. No extra post-flash reboot before first `bench_sim`. | E2 lockup: Core0 PC=`0xeffffffe` LR=`0xffffffe9` IPSR=3; Core1 bootrom `0x000000da`; COM5 ghost/no banner. Stacked PC/LR was `clock_get_hz` ← `psram_calc_timing` (**not** in the NOLINT diff). | Feather USB unplug **alone** did not clear (probe residual power). Full VBUS cut + probe depower → green LED, CDC, `bench_sim` 2/2 ×3. SWD `reset` without that power cut did not recover. Rescue-DP not tried (replug was enough). | unknown | Do **not** patch the stacked PC when it is outside the session diff. First `bench_sim` 2/2 before extra reboot may have been leftover image. |
| 2026-04-22 | R-1 (picotool warm reboot) | During Frankenstein-flash recovery: issued 4+ `picotool info -f --bus X --address Y` and `picotool info -f --ser <serial> -a` calls in under 2 min, interleaved with `sleep 3-5` polling | Board unresponsive after last `-f` call. User observed red/dead RSSI pattern (Frankenstein anti-pattern) — separately from this incident, but the board was also stuck per this trigger | Unplugged board VBUS + probe, replugged both. Target reset alone was insufficient. Probe itself verified fine on re-connect. | unknown (typical dev bench, not checked at time) | First observed-in-tree R-1. Triggered a rethink of flash-verification discipline that led to `docs/FLASHING.md` |
| (earlier) | R-2 (SWD halt mid-spinlock) | `monitor halt` via GDB during a `spin_lock_blocking` wait | Core 0 never resumes on `monitor resume`. Eventual HardFault with PC=0xeffffffe, LR=0xffffffe9 | Full board power cycle + probe replug. Documented workflow workaround: use `monitor reset halt` + `load` + `monitor resume` instead of bare `monitor halt` mid-run | unknown | Captured in `AGENT_WHITEBOARD.md` 2026-04-22 errata entry before the tracker existed |

**Columns to capture on each new row:**

- **Date** — when it happened.
- **Path** — R-1 (warm reboot from picotool / debug halt) or R-2 (debug halt during spinlock wait). If it's a new trigger, give it a new R-N ID.
- **What I did right before** — specific commands, how many, how close together in time, and any recent config / toolchain changes.
- **Symptom** — what was the observable sign? PC / LR register values via GDB if you can get them, USB enumeration state, LED state, CLI response.
- **Recovery action** — did board-replug alone work? Probe-replug alone? Both? `taskkill openocd` first? Record what actually cleared it.
- **USB port / hub** — which USB port on the host the probe + board were plugged into (USB 2 vs 3, powered hub vs direct, etc.). [forum.raspberrypi.com t=393873](https://forums.raspberrypi.com/viewtopic.php?t=393873) reports USB-3-port + newer debugprobe firmware as a real confound for unrelated-but-similar "probe needs replug" cases.
- **Notes** — anything unusual. Probe firmware version. OpenOCD version. Recent pico-sdk update. Concurrent work on another USB device, etc.

**Why we're tracking rather than upstream-reporting yet.** Online
search (2026-04-22) found no exact match for our full pattern
(`picotool -f` × spinlock wait × requires board VBUS + probe replug
on RP2350). Related issues exist in the family (pico-sdk #1812 / #2495
/ #2706 for SW-spinlock sticky state, debugprobe #189 for
flashing-hangs + USB cable replug on RP2350, probe-rs #2950 for
probe-side sticky state), but none cover our exact intersection. Before
filing upstream, we want two or three data points from the Incident
log showing the same signature so the bug report has a clean
reproducer + statistical confidence. If it turns out we only see it
when I'm hammering picotool in a tight loop, that's a usage-pattern
issue and the right answer is changing workflow, not filing a
datasheet-gap report.

**Related prior art (reference, not corroboration):**

- [pico-sdk #2495](https://github.com/raspberrypi/pico-sdk/issues/2495) — SW spinlocks LDAEXB/STREXB set the ARM event flag, breaks WFE. Source of the `PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL` flag as a "big hammer" mitigation.
- [pico-sdk #2706](https://github.com/raspberrypi/pico-sdk/issues/2706) — Mutex + alarm stalls on RP2350 with SW spinlocks. Symptom-adjacent but self-clears.
- [pico-sdk #1812](https://github.com/raspberrypi/pico-sdk/issues/1812) — Original thread on RP2350 SW spinlocks setting the event flag.
- [debugprobe #189](https://github.com/raspberrypi/debugprobe/issues/189) — RP2350 flashing hangs, resolved by USB cable replug (ambiguous on probe vs target).
- [probe-rs #2950](https://github.com/probe-rs/probe-rs/issues/2950) — Generic probe-side sticky state requiring power cycle.
- [debugprobe #201](https://github.com/raspberrypi/debugprobe/issues/201) — Probe firmware v2.3.0 regression ("fails to start"). Our probe firmware version should be recorded per-incident.
- [raspberrypi/openocd #104, #111, #112, #120](https://github.com/raspberrypi/openocd/issues) — RP2350 SWD / reset / multi-core handling changes; "Examination failed" / "cannot read IDR" patterns.
- [forums.raspberrypi.com viewtopic 393873](https://forums.raspberrypi.com/viewtopic.php?t=393873) — USB-3 port + newer debugprobe firmware confound. Hence the USB-port-and-hub column in the log above.
- RP2350 datasheet documents an `RP_AP:CTRL:RESCUE_RESTART` bit for DAP-stuck scenarios — Raspberry Pi themselves expect this failure class, though the Pico Probe / OpenOCD typically doesn't invoke it automatically.

---

### E9 — GPIO Bank 0 pad leakage with input-enable in undefined voltage region

| Field | Value |
|---|---|
| **ID** | E9 |
| **Name** | Increased leakage current on Bank 0 GPIO when pad input enabled (in undefined logic region between V_L and V_H) |
| **Datasheet ref** | Appendix D, D.5.1, page 1358 (build 80d627281ed5) |
| **Affected steppings** | A2 |
| **Our stepping** | Per board: Feather (vehicle) A2 and Tiny 2350 A2 — **affected**. Fruit Jam (station) A4 and Forgix A4 — not affected. |
| **Silicon block** | GPIO (bank 0 pads 0-47 only) |
| **Description** | When a Bank 0 GPIO pad is configured as input-enabled (IE=1), output-disabled, isolation-clear, and the pad voltage sits in the undefined logic region (~0.8V-2.0V), leakage current can latch the pad at ~2.2V. Peak current ~30µA. Only ≤8.2kΩ external pull-down or a low-impedance driver overcomes this. Adafruit's guidance on both Feather HSTX and Fruit Jam learn guides matches: if a pull-down is used, it must be ≤8.2kΩ. A4 silicon fixes this entirely; current Adafruit Feather HSTX stock as of 2026-03-20+ is A4 and unaffected. |
| **Trigger conditions** | Bank 0 pad with **IE=1**, no active driver, no ≤8.2kΩ external pull, idle voltage in the 0.8V-2.0V undefined region. The load-bearing condition is **IE=1** — at reset, `PADS_BANK0_GPIO*_IE_RESET = 0` (pico-sdk `hardware/regs/pads_bank0.h`). Pads we never configure stay at IE=0 and are **not E9-vulnerable regardless of external pulls**. `gpio_init()` and `gpio_set_function()` both explicitly set IE=1. |
| **Observable symptom** | Floating GPIO pad measures ~2.2V instead of 0V / rail voltage. Input read returns HIGH when expected LOW. ADC reads show incorrect values on an ADC-configured pin. A weak external pull-down (say 100kΩ) fails to hold the pad low. |
| **SDK status** | `acknowledged-only`. The SDK does not auto-clear IE on unused pads — `IE=0` comes from the silicon reset default, not SDK action. ADC channels clear IE per datasheet §12.4.3 during ADC operation (partial mitigation for ADC-active pins). The SDK's `gpio_init()` and `gpio_set_function()` affirmatively set IE=1. |
| **Our status** | `workaround-applied` by-construction — per-pin audit 2026-04-22 (see table below) finds zero pins with actual E9 exposure that affects functionality. Two pins (SPI MISO on each board) are technically exposed during CS-high idle periods but the SPI peripheral doesn't sample during those windows, so leakage-induced voltage has no functional impact. Every other pin is either (a) left at reset IE=0 by our firmware never touching it, (b) actively driven by us or an external device, or (c) externally pulled by Adafruit board-level resistors. |
| **Workaround reference** | Per-pin audit tables below. If a new pin is configured in the future as a floating input (IE=1, no driver, no pull), a new row must be added to the at-risk table and either (a) an external ≤8.2kΩ pull added, (b) the input disabled when not actively reading, or (c) the pin moved to an A4-silicon board. |
| **Fixed in stepping** | A3 |
| **Notes** | Measured 2026-10-08: the vehicle Feather is A2 (affected); the Fruit Jam (station setup) is A4 (not affected). Stepping is per board. Shop note: the Adafruit product page for the Feather HSTX says A4 ships after 2026-03-20; a new Feather can be A4, so read its stepping. The Feather and Tiny 2350 audit tables below are the authoritative checks for A2 boards. The Fruit Jam table is historical. |

**Per-pin E9 audit — Feather RP2350 HSTX (vehicle, RP2350A QFN60, GPIOs 0-29)**

Reset default `IE=0` holds for every pin our firmware doesn't touch.
Every pin below traces the "what sets IE=1" → "what protects the pad"
chain. Sources: our `src/`, schematic via Adafruit-Feather-RP2350-PCB
GitHub repo (R-designators R7/R15/R16/R17 verified via schematic fetch
2026-04-22).

| GPIO | Our config | IE after config | Idle driver / pull | E9 exposure | Notes |
|---|---|---|---|---|---|
| 0 | UART0 TX | 1 | RP2350 actively drives | None | — |
| 1 | UART0 RX | 1 | PA1010D GPS push-pull drives NMEA | None | GPS-module-attached is assumed; if GPS detached, see open items |
| 2 | I2C1 SDA | 1 | 10kΩ to 3V3 via R16 (Feather on-board) + STEMMA QT module pulls | None | Always pulled — E9-safe |
| 3 | I2C1 SCL | 1 | 10kΩ to 3V3 via R17 + STEMMA QT pulls | None | Always pulled |
| 4, 5 | Not configured | 0 (reset default) | — | **None by IE=0** | Unused by our firmware |
| 6 | Radio DIO0 input (pulls disabled) | 1 | SX1276 push-pull drives DIO0 in all modes per SX1276 datasheet | None | Radio-always-attached assumed |
| 7 | LED output | 1 (but OD=0) | We drive; off-state the 10kΩ R7 + red LED acts as weak pull to GND via ~1.8V forward drop | None | Pin is output-driven. If ever reconfigured as input, R7+LED ~10kΩ is above Adafruit's 8.2kΩ threshold — treat as at-risk in that case |
| 8 | PSRAM CS (XIP_CS1) | N/A — QSPI macro | 10kΩ to 3V3 via R15 | None | QSPI pads are datasheet-excepted from E9 |
| 9 | Not configured | 0 | — | **None** | — |
| 10 | Radio CS output | 1 (OUT) | We drive | None | — |
| 11 | Radio RST output | 1 (OUT) | We drive | None | — |
| 12 | Pyro drogue backup (PIO) | 1 (PIO OUT) | PIO drives LOW when disarmed | None | — |
| 13 | Pyro main backup (PIO) | 1 (PIO OUT) | PIO drives LOW | None | — |
| 14-19 | Not configured (HSTX pins, not used) | 0 | — | **None** | HSTX pads exist on silicon, not used by us |
| **20** | SPI0 MISO | 1 (FUNC_SPI) | SX1276 drives CS-low; tri-stated CS-high | **Exposed CS-high, harmless** | SPI peripheral gates sampling on CS. Leakage-latched voltage is never read by the peripheral. No mitigation needed. |
| 21 | NeoPixel (PIO OUT) | 1 (PIO OUT) | PIO drives | None | — |
| 22 | SPI0 SCK | 1 | We drive | None | — |
| 23 | SPI0 MOSI | 1 | We drive | None | — |
| 24-29 | Not configured | 0 | — | **None** | Unused ADC/digital pins |

**Feather verdict:** Zero functionally-exposed pins. Safe without action.

**Per-pin E9 audit — Fruit Jam (station, RP2350B QFN80, GPIOs 0-47)**

> **Historical (2026-10-08).** The Fruit Jam is A4 (measured). E9 affects
> A2 only, so this audit does not apply to this board. The text stays as
> a record of the 2026-04-22 audit.

| GPIO | Our config | IE after config | Idle driver / pull | E9 exposure | Notes |
|---|---|---|---|---|---|
| 0 | Not configured (boot button) | 0 | — | **None** | Button has onboard pull-up regardless |
| 1, 2 | Not configured (USB host) | 0 | — | **None** | USB PHY macro |
| 3 | Not configured (ESP32-C6 ACK) | 0 | — | **None** | We don't use ESP32-C6 today |
| 4 | Not configured (Button2) | 0 | — | **None** | Onboard pull-up on button |
| 5 | Radio DIO0 input (shared with Button3) | 1 | Button3 pull-up + SX1276 push-pull drives | None | Dual protection (pull + driver) |
| 6 | Radio RST output | 1 (OUT) | We drive | None | — |
| 7-9 | Not configured | 0 | — | **None** | — |
| 10 | Radio CS output | 1 (OUT) | We drive | None | — |
| 11-19 | Not configured (USB host 5V, HSTX DVI pins) | 0 | — | **None** | HSTX unused by us |
| 20 | I2C0 SDA | 1 | STEMMA QT pull-up (value 2.2kΩ or 10kΩ — Adafruit docs ambiguous; either is ≤8.2kΩ safe) | None | Always pulled |
| 21 | I2C0 SCL | 1 | STEMMA QT pull-up | None | Always pulled |
| 22 | Peripheral RESET output | 1 (OUT) | We drive HIGH | None | Shared RESET for ESP32-C6 + DAC |
| 23-27 | Not configured (I2S DAC + DAC IRQ) | 0 | — | **None** | Audio DAC unused; see open items if we add audio |
| **28** | SPI1 MISO | 1 (FUNC_SPI) | Radio drives CS-low; tri-stated CS-high | **Exposed CS-high, harmless** | Same rationale as Feather GPIO 20 |
| 29 | LED output | 1 (OUT) | We drive | None | Active-low LED |
| 30 | SPI1 SCK | 1 | We drive | None | — |
| 31 | SPI1 MOSI | 1 | We drive | None | — |
| 32 | NeoPixel (PIO OUT) | 1 (PIO OUT) | PIO drives | None | 5-LED NeoPixel chain |
| 33 | Not configured (undocumented on Adafruit pinout page) | 0 | — | **None by IE=0** | Schematic check deferred — if routed to something we use later, re-assess |
| 34-39 | Not configured (SD card SPI + SDIO) | 0 | — | **None** | SD card unused |
| 40-45 | Not configured (ADC pins) | 0 | — | **None** | Unused ADC inputs |
| 46 | Not configured (ESP32-C6 CS) | 0 | — | **None** | Unused today |
| 47 | PSRAM CS (XIP_CS1) | N/A — QSPI macro | Pulled by QMI | None | QSPI macro E9-excepted |

**Fruit Jam verdict:** Zero functionally-exposed pins. Safe without action.

**Per-pin E9 audit — Pimoroni Tiny 2350 (Core stand-in, RP2350A QFN60, A2, GPIOs 0–29, audited 2026-12-29)**

Source: `include/rocketchip/board_tiny_2350.h` and `src/` init paths (`kRadioAvailable`, `kPyroAvailable`, `kUartGpsAvailable`, `kPsramAvailable` all `false`; `kNeoPixelCount = 0`).

| GPIO | Our config | IE after config | Idle driver / pull | E9 exposure | Notes |
|---|---|---|---|---|---|
| 12, 13 | I2C0 SDA / SCL (Qw/ST) | 1 (`FUNC_I2C`) | Qw/ST module pull-ups + internal pull-up | None | Always pulled — E9-safe |
| 18, 19, 20 | Onboard RGB LED (R/G/B, active low) | 1 (`FUNC_PWM`) | RP2350 PWM push-pull drives | None | Actively driven (`status_led.cpp`) |
| 0–11, 14–17, 21–29 | Not configured | 0 (reset default) | — | **None by IE=0** | Unused / unpopulated expansion pins; `mcu_temp.cpp` uses internal ADC ch 4 (not Bank 0) |

**Tiny 2350 verdict:** Zero functionally-exposed pins. Safe without action.

**Current ADC usage — internal temperature sensor only.** We call `adc_init()` + `adc_set_temp_sensor_enabled(true)` + `adc_select_input()` in `src/drivers/mcu_temp.cpp` against the die-internal temperature sensor channel (ADC input 4 on Feather/RP2350A, ADC input 8 on Fruit Jam/RP2350B). These channels are **not Bank 0 GPIO pads** — they're dedicated internal analog sources. No GPIO-level E9 concern from `mcu_temp`. The `adc_init()` call itself does not touch GPIO pad IE bits; only `adc_gpio_init()` (which we do not call) configures external ADC-capable pins.

**Audit triggers for re-assessment.** This audit must be re-run if any of the following change:

- We add a new `gpio_init()`, `gpio_set_function()`, or PIO pindir-input call for a previously unconfigured pin. New pin must be added to the at-risk table with driver/pull analysis.
- We start using **external-pin ADC** via `adc_gpio_init()` (battery monitor, external sensor — not yet implemented but planned per battery-monitoring note in repo). External ADC pins (Feather GPIO 26-29 / Fruit Jam GPIO 40-45) become IE=1 during ADC use; leakage could distort readings if the pin floats between reads. Per datasheet §12.4.3, the SDK clears IE during `adc_read()` on external ADC pins, but the between-reads window is not protected by SDK. When added, either (a) tie the unused-read period to an external pull, or (b) ensure the voltage divider / sensor always drives the pin low-impedance.
- We start driving HSTX (Fruit Jam DVI output) or I2S DAC. Those pads become IE=1 and need driver/tri-state analysis.
- A Fruit Jam firmware path starts using the ESP32-C6 (GPIO 3, 22, 46). GPIO 3 ACK specifically is a tri-state-when-C6-off case worth checking.
- We remove a board-level protection (e.g., lose STEMMA QT module → the STEMMA connector pulls go away, and only the on-board Feather R16/R17 pull-ups remain — Fruit Jam likely has on-board pull-ups too but schematic verification would be needed).

---

### E11 — XIP cache clean by set/way modifies tag of dirty lines

| Field | Value |
|---|---|
| **ID** | E11 |
| **Name** | XIP cache clean by set/way operation modifies tag of dirty lines |
| **Datasheet ref** | Appendix D, D.10.1, page 1365 (build 80d627281ed5) |
| **Affected steppings** | A2, A3, A4 (all shipped silicon) |
| **Our stepping** | Per board: Feather (vehicle) A2, Tiny 2350 A2, Fruit Jam (station) A4, Forgix A4 — **all affected** |
| **Silicon block** | XIP (execute-in-place cache) |
| **Description** | Cache clean-by-set/way maintenance, when applied to a dirty line, both writes the dirty data downstream (correct) AND erroneously updates the line's tag to the address bits 25-13 of the maintenance write that initiated the clean (incorrect). This breaks the cache's address-to-tag invariant. Subsequent reads from the originally cached address can hit the now-mistagged line and return stale data from the wrong downstream window (e.g., PSRAM data returned for a flash address, or vice versa). |
| **Trigger conditions** | XIP cache clean by set/way on dirty lines when multiple QMI windows are in use and an address in one window aliases in the cache to data previously cached from another window. Spurious cache hits possible after the clean operation. |
| **Observable symptom** | Incorrect data reads from addresses in QMI windows after a cache-clean operation. In our context: if flash_flush writes to PSRAM dirty lines and we've got cached PSRAM data at a window address that aliases. No observable symptom in practice with our current usage (single flash window). |
| **SDK status** | `transparent`: the SDK's `xip_cache_clean_all()` function implements the workaround by choosing a maintenance-write address that can't alias with cached QMI data (upper 16 kB of the maintenance space). Calling the SDK API gets the fix for free. |
| **Our status** | `SDK-handles` — all NOR writes use Pico SDK `flash_range_program()` / `flash_range_erase()`, which invoke the SDK `xip_cache_clean_all()` E11 workaround internally (OEM Pico SDK 2.2.0: https://github.com/raspberrypi/pico-sdk/blob/2.2.0/src/rp2_common/hardware_xip_cache/xip_cache.c#L88-L93 and https://github.com/raspberrypi/pico-sdk/blob/2.2.0/src/rp2_common/hardware_flash/flash.c#L138); we never construct raw set/way operations ourselves. |
| **Workaround reference** | `src/logging/sensor_page_store.h:52` (`TargetNorFlashBackend` calls OEM Pico SDK `flash_range_program()` / `flash_range_erase()`; legacy `flash_flush.cpp` retired in Logging Rework Phase 2). |
| **Fixed in stepping** | Not fixed in any shipping silicon. SDK-only fix. |
| **Notes** | If we ever add lower-level cache maintenance (per-line clean, specific range invalidate), we must re-verify those paths against the erratum — only `xip_cache_clean_all()` is known-safe. |

---

### E12 — USB: Inadequate synchronisation of USB status signals

| Field | Value |
|---|---|
| **ID** | E12 |
| **Name** | USB: Inadequate synchronisation of USB status signals |
| **Datasheet ref** | Appendix D, D.11.1, page 1366 (build 80d627281ed5) |
| **Affected steppings** | A2, A3 (mitigated on A3 — hardware timing fixes applied but software "must not rely on these fixes"), A4 |
| **Our stepping** | Per board: Feather (vehicle) A2, Tiny 2350 A2, Fruit Jam (station) A4, Forgix A4 — **all affected** |
| **Silicon block** | USB |
| **Description** | Certain Host and Device controller events cross from `clk_usb` to `clk_sys` inside the USB peripheral without appropriate synchronisation. Events can be lost when `clk_sys` ≤ `clk_usb` (datasheet: "Many of these signals don't have appropriate synchronisation methods to ensure that they are correctly registered when `clk_sys` is equal to or slower than `clk_usb`"). Affected signals: SIE_STATUS fields (TRANS_COMPLETE, SETUP_REC, STALL_REC, NAK_REC, RX_SHORT_PACKET, ACK_REC, DATA_SEQ_ERROR, RX_OVERFLOW) and INTR fields (HOST_SOF, ERROR_CRC, ERROR_BIT_STUFF, ERROR_RX_OVERFLOW, ERROR_RX_TIMEOUT, ERROR_DATA_SEQ). |
| **Trigger conditions** | Any USB operation where `clk_sys` ≤ `clk_usb` frequency. Datasheet highlights the USB bootloader as particularly vulnerable because it derives `clk_sys` from `pll_usb` making the two frequencies identical. Quasi-static states (reset, suspend, resume) are unaffected. Not TinyUSB-specific — hardware-level CDC issue. Affects both Host and Device modes. |
| **Observable symptom** | Lost transaction-complete / setup-received / error events → unreliable USB bootloader, intermittent enumeration failures, CDC data loss if bits are dropped. Datasheet describes it as "unreliable USB bootloader behaviour." |
| **SDK status** | `flag-gated` in effect. The SDK's default clock setup on RP2350 (133 MHz `clk_sys` with USB PLL at 48 MHz) already satisfies the datasheet's ≥10% margin requirement. No explicit SDK flag named for E12 — the mitigation lives in the default clock config. |
| **Our status** | `SDK-handles` — we use the SDK default clock configuration, which keeps `clk_sys` (typically 133 MHz) well above `clk_usb` (48 MHz). We do not override clock setup to push `clk_sys` toward or below `clk_usb`. |
| **Workaround reference** | Datasheet: "Run `clk_sys` faster than `clk_usb` by at least 10% when the peripheral is in use." SDK default satisfies this. No in-tree action required unless we change clock configuration. |
| **Fixed in stepping** | A3 partial hardware mitigation, but datasheet says software still must not rely on it — the 10% clock-margin rule still applies. A4 presumed further improved but not explicitly stated. |
| **Notes** | LL entries 12 (USB CDC init order), 15 (CLI stops on terminal connect), 22 (Core 1 IMU rate degrades after USB reconnect on LiPo power) are explained by our own init-order and sync bugs, not by E12 — their root causes are documented in tree. E12 would manifest as *bit-level* event loss (SIE_STATUS or INTR flags missed), not the init-order symptoms we've seen. **If we ever add overclock/underclock support or a low-power mode that drops `clk_sys` near `clk_usb`**, this row must be re-assessed. |

---

## Not-Applicable Table — 27 errata

(E9 moved to active rows after the per-pin audit 2026-04-22 found one
low-residual-risk pin category worth tracking — see E9 row above.)

Short pointer to [RP2350 Datasheet Release 9](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf) Appendix D (build `f6dffdf503a8`, 19/11/2026; local copy `docs/hardware/datasheets/rp2350-datasheet.pdf`) and why each row does not apply. Rows with "A2 only" or "A2, A3" affect the Feather (vehicle) and Tiny 2350 (A2), not the Fruit Jam (station) or Forgix (A4). Rows with "A2, A3, A4" affect all four boards. Re-promote any row to the active matrix if we adopt the affected silicon block or change security posture.

| ID | Silicon block | Datasheet ref; steppings | Why not applicable to us |
|---|---|---|---|
| E1 | SIO interpolator | D.9.1 p.1364; A2, A3, A4 | We don't use the interpolator. No `interp_*` calls in `src/`. |
| E3 | ACCESSCTRL (QFN-60) | D.1.1 p.1351; A2, QFN-60 only | Feather (vehicle) and Tiny 2350 are A2 QFN-60 (affected); Forgix (A4) and Fruit Jam (station, A4, QFN-80) are not. E3 affects only Non-secure writes to PADS registers. Stage 2B `core1_lock_xip_accessctrl()` (`src/safety/fault_protection.cpp`) writes only `xip_main`, `xip_ctrl`, `xip_qmi`, `xip_aux`, and `lock` from Secure mode with the OEM `0xACCE0000` write password (`docs/hardware/datasheets/rp2350-datasheet.pdf` §10.6 p. 824); empirically verified on both A2 QFN-60 Feather and A4 QFN-80 Fruit Jam (`xip_main=0xdf`, `xip_qmi=0x98`, `lock=0x06`, positive-control HardFault at `bfar=0x10000000`). |
| E4 | Hazard3 (RISC-V) | D.6.1 p.1360; A2, A3, A4 | We build ARM only (`rp2350-arm-s`), never RISC-V. Hazard3-specific errata N/A. |
| E5 | DMA CHAIN_TO + ABORT | D.4.1 p.1357; A2, A3, A4 | Two non-chained DMA channels (`tx_dma`, `rx_dma`) in `src/drivers/sx1276_pio_dma.cpp` apply the OEM `RP2350-E5` workaround (`docs/hardware/datasheets/rp2350-datasheet.pdf` §D.4.1, PDF p. 1365; https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf) via Pico SDK `dma_channel_cleanup()` (clears `EN` and `CHAIN_TO` before `CHAN_ABORT`, `src/rp2_common/hardware_dma/dma.c` lines 73–84); no `CHAIN_TO` or DMA IRQs are enabled. Re-promote to Active if chained DMA is added. |
| E6 | Hazard3 PMPCFG | D.6.2 p.1360; A2, A3, A4 | RISC-V only — N/A. |
| E7 | Hazard3 mstatus.mie | D.6.3 p.1361; A2, A3, A4 | RISC-V only — N/A. |
| E8 | DMA zero-length CHAIN_TO | D.4.2 p.1358; A2, A3, A4 | `src/drivers/sx1276_pio_dma.cpp` uses non-chained DMA only, guards TX `word_count > 0U`, and uses `kSx1276RxDmaReloadCount` for RX — satisfies OEM `RP2350-E8` workaround (`docs/hardware/datasheets/rp2350-datasheet.pdf` §D.4.2, PDF p. 1365; https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf). Re-promote if chained zero-length DMA is added. |
| E10 | Bootrom UF2 drag-drop with partition table | D.2.1 p.1351; A2 only | We don't use partition tables. Standard UF2 flashing. Handled by picotool regardless. |
| E13 | Bootrom invalid IMAGE_DEF before valid | D.2.2 p.1352; A2 only | We have a single valid IMAGE_DEF. SDK's IGNORED item handling is used. |
| E14 | Bootrom connect_internal_flash() CS1 pin | D.2.3 p.1352; A2 only | We don't call this function. Flash connected to pin 0 by default on Adafruit boards. |
| E15 | OTP otp_access() permissions | D.2.4 p.1352; A2 only | We don't program or read OTP. |
| E16 | OTP USB_OTP_VDD disruption | D.7.1 p.1362; A2 only | No OTP use. Requires physical attack. |
| E17 | OTP guarded ECC read on paired row | D.7.2 p.1363; A2, A3, A4 | No OTP use. |
| E18 | Bootrom FLASH_PARTITION_SLOT_SIZE ECC | D.2.5 p.1353; A2, A3 | We don't program this OTP row. |
| E19 | Bootrom reboot hang with FRCE_OFF bits | D.2.6 p.1353; A2 only | We don't use WATCHDOG or POWMAN boot paths with non-default FRCE_OFF. Standard reboot only. |
| E20 | Bootrom reboot() glitch attack | D.2.7 p.1353; A2 only | Physical attack. We don't ship secure-boot firmware; no adversary model includes physical glitch attacks. |
| E21 | OTP glitch attack in BOOTSEL | D.2.8 p.1354; A2 only | Physical attack, same as E20. |
| E22 | Bootrom "lollipop" block loop | D.2.9 p.1355; A2 only | Block loops are SDK-generated; SDK doesn't produce lollipops. |
| E23 | PICOBOOT GET_INFO PACKAGE_SEL | D.2.10 p.1355; A2 only | We don't call GET_INFO from firmware. picotool already handles the workaround. |
| E24 | Bootrom signature-check bypass glitch attack | D.2.11 p.1355; A2, A3 | Physical attack on secure boot. Not our threat model. |
| E25 | LOAD_MAP non-word sizes | D.2.12 p.1356; A2, A3 | SDK uses word-sized, word-aligned linker sections. N/A. |
| E26 | RCP delay side-channel | D.8.1 p.1364; A2, A3, A4 | We don't use the Redundancy Coprocessor. |
| E27 | BUS_PRIORITY wrong-wire | D.3.1 p.1356; A2, A3, A4 | We don't set bus priorities (`BUSCTRL`). Default round-robin arbitration. |
| E28 | OTP lock-word key protection | D.7.3 p.1363; A2, A3, A4 | No OTP use. |
| E29 | Hazard3 (RISC-V) | D.6.4 p.1362; A2, A3, A4 | RISC-V hardware-breakpoint CSR erratum — we build ARM only (`rp2350-arm-s`). |
| E30 | Bootrom `reboot()` | D.2.13 p.1357; A2, A3, A4 | `reboot()` fails for `delay_ms == 0` — firmware never calls `rom_reboot(..., 0)` (`src/cli/cli_actions.cpp:441` uses non-zero `watchdog_reboot`); SDK `2.3.0+` wraps automatically. |
| E31 | Hazard3 (RISC-V) | D.6.5 p.1363; A2, A3, A4 | RISC-V `cm.popret*` `mepc` erratum — we build ARM only (`rp2350-arm-s`). |

---

## Maintenance

**When to re-check:**

- **Every pico-sdk release.** Read the release notes. Grep the changed
  files in `src/rp2_common/hardware_sync/`, `src/rp2_common/hardware_xip_cache/`,
  `src/rp2_common/hardware_dma/`, `src/rp2350/hardware_regs/`, and
  `src/rp2_common/pico_bootrom/` for new errata references. New errata
  mitigations frequently ship between SDK releases.
- **Every datasheet revision.** Raspberry Pi occasionally updates the
  RP2350 datasheet; the errata appendix grows. Download the latest from
  the RP2350 product page, diff against our referenced revision, and
  add rows for any new errata.
- **Every 6 months, unconditionally.** Calendar-driven check. Even if no
  SDK release or datasheet update has triggered an ad-hoc check, time-
  based review catches quiet slippage.

**What to record after each check:**
- Update the "Last datasheet revision checked" header at the top.
- Update the "Last pico-sdk version checked" header.
- For any new errata found, add a row with `unverified` status and
  flag in `AGENT_WHITEBOARD.md` for triage.

**What to watch upstream:**
- [pico-sdk releases](https://github.com/raspberrypi/pico-sdk/releases)
- [pico-sdk issues tagged "errata"](https://github.com/raspberrypi/pico-sdk/issues?q=errata) (if they tag consistently)
- Raspberry Pi RP2350 product page for datasheet revision bumps.

---

## Open items / deferred

1. **Silicon-stepping read procedure.** Closed 2026-10-08. `picotool
   info -a` gives the stepping (the vehicle Feather was read by SWD
   CHIP_ID). All four boards are measured: `docs/hardware/HARDWARE.md`,
   "Important Notes" item 2.

2. **E2 incident tracking.** Log every R-1 / R-2 occurrence in the
   Incident log table above. Re-assess whether to file an upstream
   issue once we have ≥3 data points showing a consistent reproducer.

3. **Regression test per erratum (where feasible).** Deferred per
   initial sweep council review. For errata with observable symptoms
   (E2 deadlock signature, E11 cache range), a smoke test or firmware
   assertion that fails loudly if the workaround's preconditions are
   violated. Converts "documented assumption" to "enforced assumption."

4. **Pre-commit enforcement of doc update on CMake flag changes.**
   Deferred per initial sweep council review. Any diff touching
   RP2350-specific `add_compile_definitions` should also touch this
   document. Mechanical gate instead of honor-system (per LL Entry 36).
   Tooling-cost vs value is a later scope decision.

---

## See also

- `AGENT_WHITEBOARD.md` 2026-04-22 errata-sweep entry — tracking item
- `CMakeLists.txt:419` — E2 primary-path workaround applied in-tree
- `src/logging/sensor_page_store.h:52` — E11 handled inside OEM Pico SDK 2.2.0 `flash_range_program()` / `flash_range_erase()` (`xip_cache_clean_all()`)
- `docs/agents/LESSONS_LEARNED.md` Entry 36 — "infrastructure vs artifact"
  discipline; this document is structured as infrastructure
- `standards/CODING_STANDARDS.md` RP2350 Platform Constraints section —
  one-line pointer back to this document
