# R-75 Remediation & Driver Rewrite Plan (2026-12-15)

- **Date:** 2026-12-15
- **Status:** Completed (2026-12-15; Push 1 `e393be2f` + Push 2 `R-78`)
- **Related PRs:** `R-75`, `R-78` (`docs/PROBLEM_REPORTS.md`)
- **Council Review:** 2026-12-15 four-member panel (`NASA/JPL`, `Professor`, `ArduPilot`, `Cubesat`) — unanimous consensus

Incorporates the 2026-12-15 Council review, live `COM7` abort-ring findings (`0x07800001 -> 0x00010000` `ABRT_USER_ABRT` double-abort + byte-255 `STOP_DET` drain race), and the 9-clock recovery sweep (`9d2da5c9` regression).

> [!IMPORTANT]
> **Plan Lifecycle & Push Isolation:**
> 1. **Tracked Repo Plan (`docs/plans/`):** Committed under `docs/plans/active/` at execution start (`!**/*.md` in `scripts/ci/firmware_paths.txt` keeps the firmware build ID untouched), and moved to `docs/plans/historical/` once Push 1 & Push 2 land (`docs/plans/README.md`, `docs/agents/PROTECTED_FILES.md`).
> 2. **Push Isolation (`docs/agents/SESSION_CHECKLIST.md` Item 6b):** Both `i2c_master.cpp`/`gps_pa1010d.cpp` and `board_fruit_jam.h` are in `[isolate:safety-critical]` in `scripts/ci/firmware_paths.txt`. They ship as **two separate single-firmware-commit pushes**, each benched via `pre_push_gate.py --bench` before doc updates are folded in (Item 5).

---

## Push 1 — `DW_apb_i2c` Async Engine & `gps_pa1010d` State-Machine Rewrite (`R-75`)

### 1.1 `src/drivers/i2c_master.h` & `src/drivers/i2c_master.cpp`
Keep the proven ~750-line Core 1 blocking transfer, stretch-wait, mutex, and `flash_safe_execute` reset core intact. Modify only:

1. **Retire `i2c_master_recover_bus()` & restore `clock_sda_stuck()` early-exit:**
   - Delete `i2c_master_recover_bus()` (`SDA=1` unframed 9-clocking violates `UM10204 §3.1.4` / `LL-28` / `f17ae3da` and was firing on Vehicle Feather boot whenever UART GPS was absent).
   - In `clock_sda_stuck()`, check `if (gpio_get(kI2cMasterSdaPin)) { return; }` before each pulse so clocking halts immediately once the stuck slave releases `SDA`, followed by `bitbang_stop()` at the caller.
   - Document the explicit hardware invariant (`SDA == 0 && SCL == 1` only; when `SDA == 1`, hardware `START` resets any mid-byte slave per `UM10204 §3.1.4`).
2. **Rewrite the ~200-line IRQ async engine (`AsyncXfer`) as a single-owner ISR state machine:**
   - **Single hardware owner:** Only `i2c_async_isr()` pumps `data_cmd` / masks while armed. `async_poll_common()` checks `done.load(acquire)` and enforces `time_reached(deadline)` only after disabling `g_i2cIrqNum`.
   - **Mathematical RX-overflow prevention (no `IC_CON` divergence from Core 1):** In `async_fill()`, enforce `(g_async.queued - g_async.got) < kI2cFifoDepth` (`16`) on reads so `txflr + shifting + rxflr <= 16` always (`RX_OVER` impossible under arbitrary ISR latency). Set `hw->tx_tl = 8U` and `hw->rx_tl = 7U` during async transfers; restore `0U` on disarm/finish so blocking `write_one_byte()` `TX_EMPTY` semantics remain identical.
   - **Clean `TX_ABRT` termination (no `0x00010000` `ABRT_USER_ABRT` double-abort):** When `RAW_INTR_STAT.TX_ABRT` fires, record `tx_abrt_source`, read `clr_tx_abrt`, do **not** set `IC_ENABLE.ABORT` (`DW_apb_i2c` already issued `STOP` and flushed FIFOs), wait boundedly for `STOP_DET` or `(status & MST_ACTIVITY) == 0`, drain RX, and finish with `PICO_ERROR_GENERIC`.
   - **Byte-255 `STOP_DET` race elimination:** Check `STOP_DET` *after* `async_drain()` and *before* `async_fill()`; whenever `STOP_DET` is seen, run `async_drain()` **one final time** before comparing `got == len`.
3. **Probe-filtered 1-byte abort address (`g_abortAddr`):**
   - Store `g_abortAddr` (`uint8_t`, `IC_TAR & 0x7F`) alongside `g_abortReason` on non-probe aborts (`i2c_master_probe()` suppresses overwriting `g_abortReason`/`g_abortAddr` on expected `ABRT_7B_ADDR_NOACK`), exposed via `i2c_master_last_abort_addr()`. Zero `#ifdef ROCKETCHIP_DEV_MODE` divergence between `dev` and `field` Tier 1 objects.

### 1.2 `src/drivers/gps_pa1010d.h`, `src/drivers/gps_pa1010d.cpp`, & `src/main.cpp`
Clean ~320-line rewrite replacing the 4 duplicated sync/async init and read paths with one deterministic state machine:

```mermaid
stateDiagram-v2
    [*] --> kIdle
    kIdle --> kProbeXfer : init_start()
    kProbeXfer --> kWakeGap : 1B read ACK (20 ms gap)
    kProbeXfer --> kRetrySettle : NACK on boot (50 ms quiet gap, once)
    kRetrySettle --> kProbeXfer : retry probe (no 9-clock bit-bang)
    kProbeXfer --> kIdle : NACK -> kFailed
    kWakeGap --> kPmtkXfer : arm PMTK[0..2] (314, 220, 314)
    kPmtkXfer --> kPmtkGap : write ok (50 ms gap)
    kPmtkGap --> kPmtkXfer : next PMTK
    kPmtkGap --> kHuntXfer : 3/3 PMTK ok
    kHuntXfer --> kHuntGap : 255B drain (2 ms refill, up to 4x)
    kHuntXfer --> kRunning : '$' seen -> kDone
    kHuntGap --> kRunning : 4 drains done -> kDone
    kRunning --> kPollXfer : >= 500 ms
    kPollXfer --> kPollRefill : 255B read ok (2 ms GlobalTop refill)
    kPollRefill --> kRunning : filter + lwgps_process()
    kPollRefill --> kRebootSettle : "$PMTK010" detected (rst++, >= 5 s since last reinit)
    kRebootSettle --> kWakeGap : 100 ms quiet boot gap -> re-apply PMTK
```

- **Boot wrapper:** `gps_pa1010d_init()` drives the exact same state machine boundedly during early boot; `src/main.cpp` `init_gps()` removes `i2c_master_recover_bus()` and performs at most one `50 ms` quiet-settle retry if lines are idle.
- **Mid-session `$PMTK010` self-heal & `rst:N` counter:** An 8-byte cross-read sliding window detects `$PMTK010` (startup message per GlobalTop PMTK manual), increments `g_rebootCount` (`uint16_t`), pauses polling for `kRebootSettleMs = 100` (`0` bus traffic while MT3333 finishes startup), and re-runs `PMTK314`/`PMTK220` configuration (rate-limited to once per `5 s` minimum interval).
- **CLI status (`src/cli/cli_hw_status.cpp` / `gps_pa1010d_get_debug_status`):** Appends `rst:<N>` and `abrt_addr=0x%02x` to `[DBG ] GPS early-init:` / `g -> s` diagnostic output without altering any `station_bench_sim.py` regex match lines.

### 1.3 Host Unit Tests
- Verify `i2c_master_recover_bus()` removal: `0x10` probe NACK with `SDA=1, SCL=1` triggers **zero** GPIO bit-bang clocks.
- Verify `clock_sda_stuck()` halts pulsing on the exact clock where `SDA` releases high.
- Verify async `(queued - got) <= 16` FIFO bound across 255-byte read bursts.
- Verify `TX_ABRT` (`0x07800001`) finishes via `STOP_DET` without writing `IC_ENABLE.ABORT` (`0x00010000`).
- Verify byte-255 `STOP_DET` arriving before thread poll still drains byte 255 and returns `255` (`0` false errors).
- Verify mid-session `$PMTK010,001*2E` across a 255-byte read boundary increments `rst`, waits `100 ms` quiet gap, re-sends `PMTK314`/`PMTK220`, and respects the `5 s` rate limit.

### 1.4 Documentation Ride-Alongs (folded in after `--bench` PASS per `SESSION_CHECKLIST.md` Item 5)
- `docs/PROBLEM_REPORTS.md` (`R-75`): Record root causes fixed, active bench results, and why a heavy `DEV_MODE` I2C fault ring in Tier 1 `i2c_master.cpp` was evaluated and set aside in favor of probe-filtered `abrt_addr` + `rst:N`.
- `AGENT_WHITEBOARD.md`: Add a concise deferred note under Open noting that a general `ROCKETCHIP_DEV_MODE` I2C trace ring was considered during `R-75` (prototype preserved on `grok/r75-diag` `3ea74b85`) and deferred unless a future multi-sensor bus issue needs per-transfer tracing.

---

## Push 2 — Fruit Jam `ESP_CS` (`GPIO 46`) Shared-MISO Fix (`R-78`, `[station-only]`)

1. Allocate `R-78` against `origin/main` right before merge (`ESP_CS` `GPIO 46` RP2350 reset pull-down enables Fruit Jam `74AHC1G125` buffer onto shared `SPI1 MISO` `GPIO 28`).
2. In `include/rocketchip/board_fruit_jam.h` (`board_release_peripheral_reset()`): initialize `kEsp32CsPin` (`GPIO 46`) as output HIGH **before** releasing `kPeripheralResetPin` (`GPIO 22`) so the `74AHC1G125` `!OE` stays tri-stated before the ESP32-C6 boots.
3. Bench via `pre_push_gate.py --bench` (station-only path), fold `R-78` row into `docs/PROBLEM_REPORTS.md`, and push.

---

## Plan-Stage Checklists (`docs/HARDWARE_BUDGETS.md` & `SESSION_CHECKLIST.md` Item 5a)

### MCU Resource Budget Check
| Resource | Impact | Gate Check |
|---|---|---|
| **SRAM (`.data` + `.bss`)** | **Net ~0 B** (`+4 B` for `g_abortAddr` + `g_rebootCount`, offset by removing duplicate sync/async globals in `gps_pa1010d.cpp`; Vehicle stays ~61.8% / Station ~22.6% of `520 KiB`) | `check_elf_budget.py` |
| **Core 0 / Core 1 stacks** | **No new large frames** (`< 128 B` local stack in rewritten state machine; `4 KiB` MPU-guarded stacks unchanged) | Bounded locals, no recursion |
| **Flash (`.text` + `.data`)** | **Net reduction (~150–250 LoC removed)** by collapsing duplicated `gps_pa1010d` sync/async paths | `check_elf_budget.py` |
| **PIO state machines** | **`0` SMs touched** | Unchanged |
| **Bus / IRQ timing** | **Core 1 unchanged** (`400 kHz` blocking path untouched). **Station Core 0 improved:** async `tx_tl=8`/`rx_tl=7` cuts I2C ISR rate ~8× during 255 B GPS reads; zero `50 ms` blocking spins in idle hook | Host tests + live bench |

### Change Impact & Symbol-Removal Analysis (`i2c_master_recover_bus`)
- **Touched firmware files:**
  - Push 1: `src/drivers/i2c_master.{h,cpp}`, `src/drivers/gps_pa1010d.{h,cpp}`, `src/main.cpp`, `src/cli/cli_hw_status.cpp`, `test/test_gps_pa1010d_init_service.cpp` (+ async I2C unit tests).
  - Push 2: `include/rocketchip/board_fruit_jam.h`.
- **Removed symbol walk (`i2c_master_recover_bus`):**
  - **Callers:** `src/main.cpp:131`, `src/drivers/gps_pa1010d.cpp:325,467`, and mock stub in `test/test_gps_pa1010d_init_service.cpp:88` — all updated in Push 1.
  - **Callees:** `join_async()`, `abort_controller()`, `sio_pads()`, `clock_sda_stuck()`, `bitbang_stop()`, `i2c_master_reattach()` — all remain live via `i2c_master_abort_and_idle()`, `on_timeout()`, and `i2c_master_init()` (`0` orphaned callees).
  - **Protected-doc references:** `docs/**/*.md` and `standards/**/*.md` contain `0` mentions of `i2c_master_recover_bus`.
- **Verification & tooling matrix (beyond `pre-commit` Gates 1–4):**
  - **Codegen evaluation (`STARS` / `board_profiles`):** `STARS` (`tools/stars_prox/`) emits QP/C `QHsm` handlers for event-driven Active Objects under `SWE-146` and is intentionally not used for `gps_pa1010d.cpp` (a non-AO slice-polled hardware driver); instead, `gps_pa1010d.cpp` uses a plain `< 60`-line-per-function C++ state machine verified by a state-transition unit test.
  - **Off-hook static & graph checkers:** `check_function_size_lizard.py`, `find_dead_code.py`, `scf_graph.py`, and `graphify update .`.
  - **SPIN formal model check (`tools/spin/`):** `rocketchip_flash_protocol.pml` and `run_stage_o_ao_spin.sh` via Cygwin `spin`.
  - **Hardware bench & push:** OpenOCD check (`127.0.0.1:3333` from main checkout), active warm-reset + `$PMTK104` check on Station, `pre_push_gate.py --bench` for Push 1 and Push 2, then move this plan to `docs/plans/historical/`.
