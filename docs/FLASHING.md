# Flashing

**Purpose:** How to put RocketChip firmware on a board and prove it is
running. This file is the source of truth. Scripts implement it;
`docs/agents/DEBUG_PROBE_NOTES.md` is inspect/debug, not a second flash
recipe.

---

## Hard rules

These are not optional. They come from the 2026-09 STEMMA sitting
(PA1010D / ICM-20948 / DPS310 on Feather QT, Analog AN-686).

1. **Never OpenOCD `program`.** `program` is `reset init` then write.
   `rp2350.cfg` has no SRST, so that reset is MCU-only SYSRESETREQ.
   STEMMA 3V3 stays up. The *old* image reboots, Core 1 starts I2C,
   then halt lands mid-byte and slaves latch (`I2C_IF_DIS` until a
   real 3V3 drop).
2. **Never `reset halt` / `reset run` / extra post-write reset.** An
   extra `reset halt` after write latched Hardware 10/13 (ICM and baro
   NACK, GPS still ACK). `reset run` can leave Core 1 at bootrom
   `0x000000da`.
3. **USB unplug is recovery when stuck, never a pass/fail step and
   never a counted boot.** It is a module power cycle (STEMMA 3V3
   drops). Do not unplug to "make the flash count."
4. **Do not flash unless CDC is live.** Park (`u`) needs a running
   image. No CDC → refuse. Flashing a live bus without park is the
   `program` failure mode.
5. **Hold DTR low** on any serial open used for park. pyserial pulses
   DTR on open/close by default; that USB-resets Core 0 into bootrom
   (`pc=0x1ea`) so `u` never holds.
6. **Score live `s` twice.** `I=` must rise. Banner Hardware 13/13 is
   init only. A freeze after a green banner is a fail.
7. **Operator never holds BOOTSEL** and never uses a 1200-baud serial
   poke. Last-resort button BOOTSEL is only if CDC is dead **and** the
   probe cannot attach (LL Entry 5). Fruit Jam has no SWD, so that case
   is a button BOOTSEL and a UF2 copy to the RPI-RP2 volume:
   `python scripts/wait_jam_uf2.py --uf2 <station-uf2>`. This is not the
   normal USB `picotool load -f` path.

---

## Why the probe path is this shape

| Piece | Why |
|---|---|
| CLI `u` park | ABORT-then-STOP, Core 1 off the bus, `tud_disconnect`, then WFI. TinyUSB ISRs live in flash; erase with USB IRQs armed kills CDC. |
| Halt both cores, no reset | Cores stopped. STEMMA slaves still powered, but the master is idle. |
| `flash write_image erase` + `verify_image` | Writes the ELF. Does not `reset init` first. |
| MSP/PC from `0x10000000`, `xpsr=0x01000000`, resume Core 0 | Vector-table start of the **new** image. `runtime_init` / `multicore_reset_core1` bring Core 1 up via PSM, not SYSRESETREQ. |
| Repo `openocd_cmsis_dap.cfg` | Session `reset_config none` (no SRST) and gdb-attach halt-only. Do not `cortex_m reset_config none` — this OpenOCD only accepts `sysresetreq`/`vectreset` there. Starting on stock `rp2350.cfg` reintroduces SYSRESETREQ on connect. |

Do not reconstruct this with GDB `load` + `monitor reset halt`. That is
the old recipe and it is wrong on this hardware.

---

## Two flash paths

- **USB `picotool load -f`:** running CDC → vendor BOOTSEL → write → app. Station (Fruit Jam, no SWD) and any board the probe is not on. This is the year-old USB path. Do **not** wrap `rom_reset_usb_boot_extra` / `watchdog_reboot` in I2C quiesce — that broke `-f` (2026-09-03; last-known-good `6c6b0a3`).
- **Probe halt-write:** vehicle Feather + STEMMA, so MCU-only SYSRESETREQ does not land mid-byte on a live 3V3 bus. `scripts/flash_elf_halt_write.py`. Not the Jam USB recipe.

---

## Iterative flash (debug probe) — vehicle / STEMMA

Probe must be on the board you are flashing (typical: vehicle Feather).

### 1. Start OpenOCD once per session

From repo root:

```powershell
powershell -ExecutionPolicy Bypass -File scripts/start_openocd_pico_sdk.ps1
```

Confirm `127.0.0.1:3333` (GDB) and `:4444` (telnet). The script kills
any existing `openocd.exe`, waits 2 s, and starts Pico SDK OpenOCD
(`%USERPROFILE%\.pico-sdk\openocd\0.12.0+dev\`) with
`openocd_cmsis_dap.cfg`. Do **not** start with
`interface/cmsis-dap.cfg` + `target/rp2350.cfg` alone.

Two OpenOCD installs exist. Chocolatey `openocd` has no RP2350 support.
Always the Pico SDK path. Details: `docs/agents/DEBUG_PROBE_NOTES.md`.

Kill OpenOCD before a user power cycle so the next attach is not a
stale DAP: `taskkill /F /IM openocd.exe`.

### 2. Build

```powershell
cmake --build build_flight
```

Station (probe usually not wired there):
`cmake --build build_station_flight`.

### 3. Flash

CDC must already be up (LED on, COM port present):

```powershell
python scripts/flash_elf_halt_write.py --elf build_flight/rocketchip.elf
```

`--dump` waits ~12 s then prints banner, Hardware `b`, and two `s`
samples. `--no-park` skips CLI `u` — only if the core is already in
WFI park. `--dump-only` is inspect, no write.

The script will **refuse** if no vehicle CDC is found. That is
intentional.

On `verify_image` OK it writes `rocketchip.elf.flashed.json` next to the
ELF (sha256 of those bytes). `scripts/bench_sim.py` **refuses** unless
that record matches the ELF it is about to talk to **and** the banner
`flight-<sha>` matches the ELF's `kGitHash`. Leftover firmware on the
chip is a failed gate. `--record-only` records without writing flash —
only after a documented non-probe load of **this** ELF (picotool). Do
not record an ELF that is not on the chip.

### 4. What the script does (do not re-type this by hand unless debugging the script)

1. Open the vehicle CDC with DTR held low. Send `q` then `u`. Close
   still holding DTR low.
2. OpenOCD telnet `:4444`:
   - `rp2350.cm0 cortex_m smp off`
   - halt Core 1, halt Core 0
   - `flash write_image erase <elf>`
   - `verify_image <elf>`
   - `read_memory 0x10000000 32 2` → `reg msp` / `reg pc`
   - `reg xpsr 0x01000000`
   - `resume` Core 0
3. Success text contains `verified`. Vector-resume **is** Boot 1 once
   CDC and LED are back. Do not follow it with another reset.

Attach stops the cores (LED off for the duration). That is halt, not
RP2350-E2. After resume, LED and CDC should return. If they do not:
kill OpenOCD first (it may still be holding halt), then VBUS + probe
unplug if still dead. Do not halt-to-inspect a missing banner and do
not write again until the LED is on.

### 5. Prove it ran

- LED on, CDC enumerates.
- Boot banner `Board:` matches the physical board.
- Hardware `b`: sensors the bench has should ACK. GPS PMTK is only a
  gate if the PA1010D is on the chain; UART GPS is `gps_uart.cpp` and
  is not this bus.
- `s` twice, a second or two apart: `I=` must increase. Stuck `I=`
  after a 13/13 banner is a fail.

The pre-push gate (`scripts/hooks/pre-push`) runs
`scripts/bench_sim.py --commit <sha>` once per push when firmware paths
changed. It talks to whatever image is already on the chip and refuses
an image that is not the pushed build; flash first, then push.

---

## Picotool — station / no-SWD board

Use when the probe is on the other board (typical: Feather has SWD,
Fruit Jam does not). Identify the board by **chip serial** in PnP/pyusb
first (Jam `BEC71B8EDC6AEBD1` COM7, vehicle `02FBDDB8E1CA1281` COM5).
Never load a station UF2 onto the Feather.

Flag order: **filename, then `-f`, then device-selection**. `--bus` /
`--address` before the filename is “unexpected option.” After `-f`,
`--ser` can miss Jam picoboot (unread/garbage iSerial). Map serial →
bus/address, then:

```bash
picotool load <path-to-rocketchip.uf2> -f --bus <bus> --address <addr>
```

Success is a load bar to 100% and “rebooted to start the application”
(or verify OK). `exit -7` with no load bar is a failed write — stop;
do not pile on `reboot -f` / WinUSB / COM7 open.

`-f` talks to a **running** CDC device, issues a USB vendor reboot,
writes, returns to the app. That is a **warm MCU reset**. STEMMA 3V3
stays up. Firmware must bring the bus up without a cable pull. CLI `k`
is the I2C-safe MCU restart (ABORT-then-STOP then watchdog), not the
USB SETUP callback.

Do **not** use `picotool reboot -f` or `reboot -a -f` for extra counted
boots (2026-08-20: CDC gone until a physical USB replug). Slave POR:
VBUS cycle. Close any serial monitor if picotool cannot find the
device.

`picotool info` without `-f` reads without rebooting.

---

## Counted boots (HW gate Rule 2)

See `standards/HW_GATE_DISCIPLINE.md` Rule 2.

| Action | What it is |
|---|---|
| Vector-resume after `flash_elf_halt_write.py` | Boot 1 once LED+CDC are up |
| CLI `k` | MCU restart, bus idle (ABORT-then-STOP then watchdog) |
| USB VBUS unplug/replug | Slave POR (3V3 drops). Recovery, not a gate step |
| `reset halt` / `program` / picotool `reboot -f` | Not a valid counted boot on STEMMA |

---

## Multi-board targeting by chip serial

When more than one RP2350 is connected, every `picotool` command uses
`--ser <chip-serial>`.

**The repo is the source of truth.** Grep `docs/` for the serial. A hit
that names station vs vehicle is authoritative.

When flashing two boards with a new build, flash the easier-to-recover
board in your current desk setup first (probe-attached or accessible
BOOTSEL) and confirm USB CDC and boot banner before flashing the second
board.

Do not trust: agent memory, USB bus/address order, COM-port numbers.
If the mapping is not in the repo, ask the user.

Inspect a flashed UF2:

```bash
picotool info -f --ser <chip-serial> -a
```

That reports what is **in the UF2**, not whether it is on the correct
physical board. See verification below.

### Board roles (local config)

The bench and the pre-push gate take each board's role from
`scripts/ci/boards.local.json` (gitignored). Copy
`scripts/ci/boards.example.json` and list each board's USB serial with
`"role": "vehicle"` or `"station"`. One board per role.

- If the file is missing: `RC_VEHICLE_USB_SERIAL` /
  `RC_STATION_USB_SERIAL`, then the banner peek (unchanged behaviour).
- If the file exists: only the listed serial is used for a role. An
  attached board whose serial is not listed is reported and never used.
- The config has no `probe` field. The debug probe is a debug-only tool,
  and nothing in the config or the gate tracks it. A leftover `"probe"` key
  in a local file is ignored.
- Ports are filtered by VID:PID `2E8A:0009`, which our firmware's USB
  descriptor sets (pico-sdk `stdio_usb`).
- `RC_BOARDS_CONFIG` points at a different file.
- `RC_UPTIME_GAP_S` (test-only) sets the seconds between the 3 uptime readings; unset keeps the defaults.
- `RC_UPTIME_HOLD_S` (test-only) keeps reading uptime for up to N s after the 3 readings; a reset gives exit 4, no reset fails with 'hold expired: no reset seen' (exit 3).

### Expected hardware (board profiles and inhibits)

Nathan, 2026-11-23: the bench checks each board against what it is expected to
carry, not a fixed list.

- Add `"board": "<profile>"` to a board in `boards.local.json` to name its
  profile in `scripts/ci/board_profiles.json` (tracked). Without it, that
  board's bench keeps the legacy rules.
- Levels per part: **required** means it must be detected. Only the IMU and baro
  are required, and either counts as any supported part, not a particular chip.
  **optional** (radio, GPS) means it is checked when detected and shown as N/A
  by name when not; a missing part is never a fail. **absent** means it is not
  expected, and fitting one is a warning only. The usual setup is in
  `docs/hardware/HARDWARE.md`, Typical Bench Setup.
- A push that changes radio code (`[radio]` in `firmware_paths.txt`) requires
  the radio fitted and passing on every benched board that has a profile. If
  one is absent or marked not fitted, the push is blocked with the reason
  before any bench runs. If the radio is missing on the bench, that bench
  fails. This is separate from the two-board radio-link bench
  (`scripts/radio_link_bench.py`). The gate runs that bench on a radio push
  when its own checkout has the script committed and unchanged at HEAD. If it
  does not, the gate prints `WARNING [radio-gap]`.
- How each bench reads the radio. Station: `RegVersion=0x12` in the diag dump
  is the chip; no line, `0x00` or `0xFF` is no chip; any other value is a
  wrong chip. Vehicle: the preflight `T2 Radio HW` line, `GO` (SX1276 came
  up) or `NO-GO NOT INIT` (no chip came up). The preflight `VERDICT` is Tier 1
  only, so it reads GO with no radio; the bench judges the radio line itself.
  The vehicle line can't tell "not there" from "there but init failed".
- On the vehicle, a preflight NO-GO with the IMU or baro expected is a test
  fail. A warm reboot can cause it, so power-cycle and rerun. The preflight
  GPS line is lock, not presence, so the vehicle bench doesn't judge GPS; a
  vehicle profile that expects GPS fitted fails until a vehicle Hardware
  Status check exists.
- `scripts/ci/gate_inhibits.json` (tracked, empty on main) holds per-branch
  entries, like an aircraft warning-panel inhibit. `"kind": "warning"` with a
  warning `id` (printed as `WARNING [id]`) shows that warning as `INHIBITED`.
  It is still printed, never hidden. `"kind": "not-fitted"` with `role` and
  `part` marks a part as off the board for that work. A required part can't
  be marked. Every entry needs a `reason`. An entry applies only to pushes to
  its `branch`, so it ends when the branch merges. An optional `until`
  (YYYY-MM-DD) ends it sooner.
- Failures can never be inhibited. A not-fitted part is N/A by name only
  while it reads absent (`[N/A ]` or no Hardware Status line; no radio chip).
  A wrong radio chip or a `[FAIL]` still fails, whatever the profile or
  inhibit says. A not-fitted or absent part that reads present and healthy is
  a warning (`hw-unexpected:<role>:<part>`) and the check passes.
- The bench note records the expected hardware (`expect:`) and the N/A checks
  (`na:`). A note is reused only for the same expected hardware. In a PASS
  result, the Rule 3 citation names the N/A checks; they are not counted as
  passes.
- `scripts/ci/split_push.py` (**evaluation only, not yet permanent**) prints
  the `git push <remote> <sha>:<branch>` sequence that fits the push-shape
  rules. It pushes nothing.

---

## Board / firmware verification

A binary that links, flashes, and boots can still have the wrong
`PICO_BOARD` / role. The firmware will drive the pins it was compiled
for. That is a Frankenstein board: banner looks fine, peripherals are
dead.

Run in order. Stop at the first fail.

**Pre-flight:** chip-serial ↔ board from the repo (above).

**Tier 1 — physical (authoritative):**

1. Status LED / NeoPixel lights at all. Completely dark from boot is a
   strong wrong-board signal (each board wires the LED to a different
   GPIO).
2. Role-specific peripherals:
   - **Station:** RSSI bar climbs, `Pkts:` advances, `Last:` stays low
     once the vehicle is transmitting.
   - **Vehicle:** `s` shows IMU/baro completing, not zeros. Core 1
     loop count advances. `I=` rises on a second sample.
3. Board-unique features only on their board (Fruit Jam HSTX/DVI;
   Feather does not).

**Tier 2 — binary ↔ serial (necessary, not sufficient):**

4. `picotool info -f --ser <serial>` `pico_board:` matches the repo.
5. Running banner `Board:` matches (4).

Tier 2 always passes for a correctly-built UF2 on the wrong chip.
**Tier 1 is the verdict.**

---

## Build-time prevention

1. Before a new `build_*` directory, copy the `cmake` invocation from a
   working build's `CMakeCache.txt`.
2. After configure:
   `grep -E "PICO_BOARD|ROCKETCHIP_JOB" build_xxx/CMakeCache.txt`.
   Single flight binary per role; test hooks are runtime-gated by
   `rc::test_mode_active()` (`docs/decisions/BENCH_TIER_DEPRECATION_2026-05-13.md`).
3. After flash, read the banner before any soak.
4. Root `CMakeLists.txt` picks `PICO_BOARD` when
   `ROCKETCHIP_JOB_STATION=1` on a **fresh** configure, not a cached
   wrong one.
5. Monotonic build tag during long debug (`kBuildTag`); `__DATE__
   __TIME__` blurs. LL Entry 2.

---

## Troubleshooting

- **Park refused / no CDC:** Do not flash. Kill OpenOCD if cores may
  still be halted. If LED is off, resume is missing — not an automatic
  E2. If still dead: VBUS + probe unplug (recovery).
- **CDC dies during write:** TinyUSB ISRs are in flash. Park `u` must
  `tud_disconnect` first. DTR pulse on serial close will also kill the
  park. Use the script, not a hand `Serial()` open.
- **`I=` stuck after GPS on, banner still green:** STEMMA 4-cores
  twisted as an FPV rope (LL 47 / `docs/hardware/HARDWARE.md`). Untwist;
  score `s` twice (`I=` must rise). Not a driver rewrite until the
  cables are confirmed not twisted. USB unplug is recovery.
- **Hardware 10/13, ICM/baro NACK, GPS ACK:** MCU-only reset with
  STEMMA 3V3 up (`I2C_IF_DIS`). USB POR is the unwedge. Do not retry
  `reset halt` or `program`. Untwist does not fix this class.
- **Core 0 in bootrom after "flash":** DTR pulsed, or `reset` was
  issued. Replug is recovery. Next flash: park with DTR held low.
- **Serial monitor blocks picotool:** Close the COM holder and retry.
- **GDB "Remote communication error" / errno 10061:** Pico SDK GDB
  (`…/toolchain/14_2_Rel1/bin/arm-none-eabi-gdb.exe`), not Chocolatey.
- **"Unable to find CMSIS-DAP device":** Stale OpenOCD.
  `taskkill /F /IM openocd.exe`, wait 2 s, run the start script.
- **New COM port after flash:** Normal on Windows. Do not use COM
  numbers as identity.
- **Unresponsive after picotool `-f` or halt-mid-spinlock (E2):** See
  `standards/RP2350_ERRATA.md` E2. Recovery is VBUS unplug (and often
  probe replug). A target-only warm reset will not clear SIO state.
  Prevention: prefer the probe path above; do not `picotool info -f`
  when you only needed `info`. Do not `monitor halt` inside
  `spin_lock_blocking`. Missing LED right after attach is usually
  still-halted cores — kill OpenOCD / resume, do not log E2 until
  that is ruled out.
- **Rescue-DP:** `RP_AP:CTRL` `RESCUE_RESTART` /
  `target/rp2040-rescue.cfg` is **not** our primary recovery. Replug
  first. Try Rescue-DP only if physical replug stops working, and log
  it on the E2 incident table.

---

## See also

- `scripts/flash_elf_halt_write.py` — implements the iterative path
- `scripts/wait_jam_uf2.py` — last-resort Jam UF2 copy when CDC is dead and no probe can attach (rule 7)
- `scripts/start_openocd_pico_sdk.ps1` / `openocd_cmsis_dap.cfg`
- `docs/agents/DEBUG_PROBE_NOTES.md` — inspect, GDB, OpenOCD installs
- `standards/HW_GATE_DISCIPLINE.md` Rule 2 — counted boots
- `docs/BENCH_TEST_PROCEDURE.md` — soak; uses this file as the flash
  precondition
- `docs/agents/LESSONS_LEARNED.md` — historical flash failures (do not
  treat old `reset halt` recipes there as current procedure)
- `docs/deprecated/` — pre-rewrite snapshots of this file and
  `DEBUG_PROBE_NOTES.md` (`origin/main` `9f8aef4`). Not procedure.
- `standards/DEBUG_OUTPUT.md` — build tags, serial-terminal notes

## Stuck board: wrong PC on the probe

When the board is stuck and the probe stacked PC/LR is **not a line this sitting edited**, do **not** patch that site first. Check E2 / probe residual power (\standards/RP2350_ERRATA.md\): VBUS cycle; Feather-only unplug is not enough while the probe still feeds the board. See \docs/agents/DEBUG_PROBE_NOTES.md\.

