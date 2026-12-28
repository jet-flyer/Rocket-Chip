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
| PIO2 | Heartbeat watchdog | 1 (`pio_claim_unused_sm`; `10 / 32` insns, `irq 0`) | `pio/heartbeat_watchdog.pio`, `src/safety/pio_watchdog.*` |
| PIO2 | Autonomous RF TX kill watchdog (SM3) | 1 (`pio_sm_claim(pio2, 3)`; `9 / 32` insns, `irq 2`) | `pio/rf_tx_kill.pio`, `src/safety/rf_tx_kill.*` |
| PIO2 | Backup drogue + main timers *(WIP opt-in OFF by default)* | 0 live (`2` SMs / `12` insns reserved for future HPR when `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER=ON`; `31 / 32` insns total with all 3 loaded) | `pio/backup_timer.pio`, `src/safety/pio_backup_timer.*` |
| PIO2 | *(2 SMs reserved for future HPR backup timers)* | **2 free on passive builds** (`13 / 32` insns free) — do not rent for non-safety features | — |

Watchdog + backup both load programs into **PIO2 instruction memory** (shared 32-slot pool).

## Next rent (gated — not a queue)

**Default: spare SMs on PIO0/PIO1 stay empty on purpose.** Do not rent PIO just because SMs are free.

Rent PIO only for a real **independence or timing** win (same bar as PHY work).

| Candidate | When it earns a sitting |
|-----------|-------------------------|
| **PIO WDT role policy** | Policy on the *existing* PIO2 WDT SM (Go/No-Go vs ARM) — not a new program. |
| *(Stage 2a live above)* | `PIO1` continuous FSK `DATA`/`DCLK` TX/RX (`SM0`/`SM1`) moved to Live claim map (`sx1276_fsk_bitstream.pio`). |

*(Retired per `OD-1` (2026-12-16): `"RF last-gasp beacon on PIO1"` — autonomous ARM-dead RF conflicts with the hard TX timeout enforced by `PIO2 SM3` `rf_tx_kill.pio`. LED/`b` find-me + pyro PIO timers remain the hang coverage.)*

## FSK bitstream reclamation alternatives

If future work tightens the PIO budget (`PIO1` currently holds `2` SMs and `13 / 32` insns), Continuous Mode FSK (`sx1276_fsk_bitstream.pio`) can reclaim PIO slots along three paths:

| Alternate | PIO cost | Tradeoff |
|---|---|---|
| **Time-multiplexed single SM on `PIO1`** | `1` SM, max `7 / 32` insns (saves `1` SM, `6` insns) | Half-duplex Proximity-1 never runs TX and RX simultaneously; reload TX (`6` insns) vs RX (`7` insns) on turn switch. Zero CCSDS/PHY loss. |
| **RP2350 HW SPI Slave + DMA** | `0` SMs, `0` insns (reclaims all of `PIO1`) | Clock an auxiliary hardware SPI controller externally from `DIO1 (DCLK)` -> `SCK` and `DIO2 (DATA)` -> `TX`/`RX`. Preserves Continuous Mode; requires SPI-capable pin routing and a spare SPI block. |
| **SX1276 Packet/FIFO Mode (`DataMode = 1`)** | `0` SMs, `0` insns (reclaims all of `PIO1`) | SPI-only via `64 B` `RegFifo`; sacrifices continuous `0x352EF853` Idle radiation, chip-free `2055 B` PLTUs, and `DCLK` bit-edge timestamping (`211.2-B-3 §3.5.6`/`§3.6.8`). |

## Leave alone

- ESKF / fusion math, NeoPixel (done), HW SPI/I2C/UART workloads that already work.
- “Use PIO because we have spare SMs” without a timing or independence requirement.

## First-flight note (passive Estes)

No pyro on first flight. Backup timer SMs may still init but are not load-bearing for chute.
Do not casually free PIO2 SMs without a profile gate; do not use that as an excuse to crowd PIO2 with beacon work — the beacon is never on **PIO2**.

## PIO Program & Pin Lifecycle Rules (LL Entry 42)

1. **`pio_add_program` / `pio_remove_program` pair with driver init/teardown — NEVER arm/disarm.** Removing an already-removed offset asserts inside Pico SDK `hardware_pio/pio.c` (`_used_instruction_space` bitmap). Start/stop SMs via `pio_sm_set_enabled(pio, sm, true/false)`.
2. **Restore PIO pin function on re-arm** if disarm switched the pin back to `GPIO_FUNC_SIO`. Re-calling the generated `<program>_program_init()` is idempotent.
3. **Clear SM state before re-enabling** when starting a fresh cycle (`pio_sm_restart()` + `pio_sm_clear_fifos()` or full `pio_sm_init()`), because `pio_sm_set_enabled(false)` freezes mid-instruction without resetting shift registers or FIFOs.
4. **OEM primary sources:** RP2350 Datasheet §11.7 (`docs/hardware/datasheets/rp2350-datasheet.pdf`) and Pico SDK `hardware/pio.h` / `hardware_pio/pio.c`.

## Related

- WB: *Fault beacon last-gasp (HELD)*; research row *PIO beacon + SPI last-gasp*.
- `docs/audits/EARLY_IMPL_REWORK_2026-08-31.md` (PIO backup-timer KEEP).
