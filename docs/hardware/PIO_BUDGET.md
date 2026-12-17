# RP2350 PIO budget (Rocket Chip)

**Status:** Living map as of 2026-09-05 research pass (Goddard). Firmware claim sites
are authoritative; update this when SMs move.

RP2350 has **3 PIO blocks × 4 state machines** (12 SMs) and **32 instructions of
shared program memory per block**. Instruction memory is usually the scarce resource,
not raw SM count.

## Locked partition

| Block | Role | Rule |
|-------|------|------|
| **PIO0** | Status / soft peripherals | **WS2812** lives here today. Do not put safety timers here. |
| **PIO1** | Continuous FSK bitstream | SX1276 `DataMode=0` (`DIO1`/`DIO2` via `SM0` TX + `SM1` RX, `<= 16` of `32` insns). `2` SMs remain free. |
| **PIO2** | Safety only | Heartbeat WDT + backup pyro timers + autonomous RF TX kill (`SM3`). Do not rent for product features. |

**Parked / non-starter for now:** I²C-via-PIO (needs rewiring; HW I2C is fine).

## Live claim map

| Block | Program / owner | SMs | Sources |
|-------|-----------------|-----|---------|
| PIO0 | WS2812 status LED | 1 (pinned to `pio0`; `gpiobase=16` when `pin >= 32`) | `src/drivers/ws2812_status.cpp`, SDK `ws2812.pio` |
| PIO1 | SX1276 FSK bitstream (TX SM0 + RX SM1) | 2 / 4 (`13 / 32` insns; `gpiobase=0` Vehicle, `16` Station) | `pio/sx1276_fsk_bitstream.pio`, `src/drivers/sx1276_pio_dma.*` |
| PIO1 | *(2 SMs free)* | **2 free** (`19 / 32` insns free) | — |
| PIO2 | Heartbeat watchdog | 1 (`pio_claim_unused_sm`) | `pio/heartbeat_watchdog.pio`, `src/safety/pio_watchdog.*` |
| PIO2 | Backup drogue + main timers | 2 (same `backup_timer` program, two SMs) | `pio/backup_timer.pio`, `src/safety/pio_backup_timer.*` |
| PIO2 | Autonomous RF TX kill watchdog (SM3) | 1 (`pio_sm_claim(pio2, 3)`) | `pio/rf_tx_kill.pio`, `src/safety/rf_tx_kill.*` |
| PIO2 | *(full — 0 SMs free)* | **0 free** | — |

Watchdog + backup both load programs into **PIO2 instruction memory** (shared 32-slot pool).

## Next rent (gated — not a queue)

**Default: PIO1 stays empty on purpose.** Do not rent PIO just because SMs are free.

Rent PIO only for a real **independence or timing** win (same bar as PHY work).

| Candidate | When it earns a sitting |
|-----------|-------------------------|
| **PIO WDT role policy** | Policy on the *existing* PIO2 WDT SM (Go/No-Go vs ARM) — not a new program. |
| *(Stage 2a live above)* | `PIO1` continuous FSK `DATA`/`DCLK` TX/RX (`SM0`/`SM1`) moved to Live claim map (`sx1276_fsk_bitstream.pio`). |

*(Retired per `OD-1` (2026-12-16): `"RF last-gasp beacon on PIO1"` — autonomous ARM-dead RF conflicts with the hard TX timeout enforced by `PIO2 SM3` `rf_tx_kill.pio`. LED/`b` find-me + pyro PIO timers remain the hang coverage.)*
## Leave alone

- ESKF / fusion math, NeoPixel (done), HW SPI/I2C/UART workloads that already work.
- “Use PIO because we have spare SMs” without a timing or independence requirement.

## First-flight note (passive Estes)

No pyro on first flight. Backup timer SMs may still init but are not load-bearing for chute.
Do not casually free PIO2 SMs without a profile gate; do not use that as an excuse to crowd PIO2 with beacon work — the beacon is never on **PIO2**.

## Related

- WB: *Fault beacon last-gasp (HELD)*; research row *PIO beacon + SPI last-gasp*.
- `docs/audits/EARLY_IMPL_REWORK_2026-08-31.md` (PIO backup-timer KEEP).
