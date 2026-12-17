# Teensy 4 & sigrok/PulseView FSK Logic Analyzer Tooling

Tool-agnostic local setup for capturing `SX1276` Continuous-Mode `DCLK`/`DATA`/`DIO0`/`NRESET` signals with a **Teensy 4.0 / 4.1**, visualizing waveforms in **PulseView**, checking USB cable integrity, and extracting CCSDS bitstreams for Stage 0.5 / Stage 1A verification.

## 1. Local PC Tools

| Tool | Location / Install | Purpose |
|---|---|---|
| **PulseView (`0.4.2`)** | `C:\Program Files (x86)\sigrok\PulseView\pulseview.exe` | Waveform GUI (`Openbench Logic Sniffer & SUMP Compatible` driver) + CSV export + SPI/I2C/UART decoders |
| **`sigrok-cli` (`0.7.2`)** *(optional CLI capture)* | Elevated PowerShell: `choco install sigrok-cli -y` | Scripted headless captures (`-O csv`) for automation |
| **TeensyLogicAnalyzer V4.2** | `C:\Users\pow-w\Documents\Rocket_Chip\tools_external\TeensyLogicAnalyzer` | Pre-built Teensy 4 HEXs (`Hex\TeensyLogicAnalyzer_600.TEENSY40.hex`, `TEENSY41.hex`) + `Hex\tycmd.exe` flasher |
| **Arduino CLI (`1.6.0`) + `teensy:avr@1.62.0`** | `C:\Program Files\Arduino CLI\arduino-cli.exe` | Retained CLI toolchain for future Teensy 4 F' / RTOS / bare-metal builds |

*(Note: VSCode PlatformIO in `%USERPROFILE%\.platformio` remains untouched and can coexist cleanly.)*

## 2. Wiring Map (`3.3 V` CMOS Only)

> **Warning:** Teensy 4.x GPIO pins are **3.3 V only** (never connect 5 V signals). Always connect a dedicated `GND`-to-`GND` wire alongside probe leads for clean edges up to `256 kb/s`.

`TeensyLogicAnalyzer` V4.2 maps SUMP channels `0..7` in order to Teensy 4.x pins `14..21`:

| SUMP Ch | Teensy 4 Pin | Signal | Vehicle (Feather RP2350 + `#3231`) | Station (Fruit Jam + `#3072`) |
|---|---|---|---|---|
| `CH0` (`0`) | Pin `14` | `DIO1` (`DCLK`) | `A0` (`GPIO 26`) | `A1` (`GPIO 41`) |
| `CH1` (`1`) | Pin `15` | `DIO2` (`DATA`) | `A1` (`GPIO 27`) | `A2` (`GPIO 42`) |
| `CH2` (`2`) | Pin `16` | `DIO0` (Sync/Misc) | `GPIO 6` | `GPIO 5` |
| `CH3` (`3`) | Pin `17` | `NRESET` (Kill check) | `GPIO 11` | `GPIO 6` |
| — | `GND` | Common ground | Feather `GND` | Fruit Jam `GND` |

## 3. Workflow Commands

### A. Flash Off-the-Shelf `TeensyLogicAnalyzer` Firmware (No Compile Required)
```powershell
# List connected Teensy boards (confirm serial/model)
C:\Users\pow-w\Documents\Rocket_Chip\tools_external\TeensyLogicAnalyzer\Hex\tycmd.exe list

# Flash Teensy 4.0 (use TeensyLogicAnalyzer_600.TEENSY41.hex for Teensy 4.1)
C:\Users\pow-w\Documents\Rocket_Chip\tools_external\TeensyLogicAnalyzer\Hex\tycmd.exe upload `
  C:\Users\pow-w\Documents\Rocket_Chip\tools_external\TeensyLogicAnalyzer\Hex\TeensyLogicAnalyzer_600.TEENSY40.hex
```

### B. Verify Micro-USB Cable Speed & CDC Stress Test
Check that Teensy 4 negotiates **USB 2.0 High-Speed (`480 Mbit/s`)** and sustains clean bulk SUMP reads across your cable:
```powershell
python tools/logic_analyzer/test_usb_cable.py --check-usb
python tools/logic_analyzer/test_usb_cable.py --sump-stress COMx --iters 30 --samples 65536
```

### C. Capture Waveforms (PulseView GUI or `sigrok-cli`)
- **PulseView GUI:** Open `pulseview.exe` -> Connect to Device -> Driver: **`Openbench Logic Sniffer & SUMP Compatible (ols)`** -> Serial Port: Teensy `COMx` (`115200` baud) -> Capture -> Export CSV (`-O csv` format).
- **Headless CLI (`sigrok-cli`):**
  ```powershell
  sigrok-cli -d ols:conn=COMx -c samplerate=2000000 --samples 500000 -O csv -o capture.csv
  ```

### D. Extract `DCLK`-Synchronous Bits & CCSDS Metrics
```powershell
python tools/logic_analyzer/extract_fsk_bits.py capture.csv `
  --dclk-col 0 --data-col 1 --expected-bps 256000 --out-bin capture_bits.bin
```
Checks:
- `DCLK` measured bitrate and error against `211.1-B-4 §3.3.6` (`< 0.1%`)
- `0..7`-phase search for `0x352EF853` (Acquisition/Idle) and `0xFAF320` (CCSDS ASM)
- Longest consecutive identical-bit run (`SX1276 DS §4.2.3.3` `16-bit` limit)
- Packed MSB-first binary export for Stage 1A `CsRxSync` host replay

## 4. Longer Continuous Captures (If RAM Depth Is Exceeded)

`TeensyLogicAnalyzer` buffers captures in Teensy RAM (`~512 KB`, ~`250 ms` at `2 MHz` for `256 kb/s`, or ~`1 s` at `500 kHz` for `<= 64 kb/s`). If multi-second unbroken wire traces are needed later, **within this same PulseView / `sigrok-cli` stack**:
1. **Forgix (`RP2354`) with [`pico-coder/sigrok-pico`](https://github.com/pico-coder/sigrok-pico):** Streams continuously over USB via PIO + DMA using the existing `pico-sdk` toolchain (requires a PulseView/`sigrok` build with the `raspberrypi-pico` driver).
2. **Cypress FX2LP (`fx2lafw`) 8-channel `24 MHz` USB analyzer:** Streams continuously at up to `24 MHz` over `480 Mbit/s` USB directly into PulseView.

## 5. Tests
```powershell
python -m unittest discover -s tools/logic_analyzer -v
```
