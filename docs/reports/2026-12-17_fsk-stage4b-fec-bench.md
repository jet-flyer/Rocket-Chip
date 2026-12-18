# Stage 4b Continuous-Stream FEC Benchmark Report (`S6`)

**Date:** 2026-12-17
**Plan:** [FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md](../plans/active/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md) (Stage 4b — `C6`, `C10`, `K2`)
**Runner:** [stage4b_fec_bench.py](../../scripts/stage4b_fec_bench.py) (**18/18 live RF points PASS**, `all_ok: true`, `1m50s`)
**Host Benchmark:** [test_stage4b_fec_bench.cpp](../../test/test_stage4b_fec_bench.cpp) (`Stage4bFecBench.EqualInfoRateBscFerComparison`, `Stage4bFecBench.TenBurstFramingWithNoiseGapsAllThreeModes`)
**Raw Artifacts:** `logs/soak/stage4b_fec_bench/summary.json`

---

## 1. Purpose & Configuration Decision (`Transmitter Data Encoding`)

Stage 4b evaluates the three CCSDS `211.2-B-3` continuous-stream coding options at equal information rate (`32 kb/s`) on both simulated BSC / noncoherent 2-FSK channels and live two-board RP2350 + SX1276 hardware:

1. **Uncoded FSK (`211.2-B-3 §3.4.2`, `32 kb/s` / `32 ksym/s`):** `CsCoding::uncoded`, `fsk_32k_hail` (`idx=4`).
2. **Convolutional `K=7, r=1/2` (`211.2-B-3 §3.4.3`, `32 kb/s` info / `64 ksym/s`):** `CsCoding::conv_k7_r12` (`G1=171o`, `G2=133o` inverted), `fsk_64k` (`idx=5`).
3. **`LDPC(2048,1024)` + 64-bit CSM + `255`-bit PN (`211.2-B-3 §3.4.4–3.4.5`, `32 kb/s` info / `64 ksym/s`):** Zero-heap Station decoder (`starcom::ccsds::ldpcCsmSyncStep`, layered normalized min-sum) + Vehicle block encoder (`starcom::ccsds::ldpcEncodeStream`), `fsk_64k` (`idx=5`).

### Decision — Default `Transmitter Data Encoding`

**Confirm `211.2-B-3 §3.4.3` Convolutional `K=7, r=1/2` (`phy_encoding = 0x01U` across [fsk_catalog_gen.h](../../include/rocketchip/fsk_catalog_gen.h)) as the RocketChip default bidirectional continuous-stream FSK encoding.**

- Achieves **`100/100`** (`0` CRC errors, `0` PIO overruns) across all six Station LNA steps (`AGC` down to `G6 -48 dB`), outperforming Uncoded at `G6` (`99/100`, `1` CRC error) on the live bench and gaining **`~2.3 dB` in $E_b/N_0$** (`FER = 0.010` at `11.0 dB` vs Uncoded `0.015` at `13.0 dB`) at equal `32 kb/s` information rate.
- Bounds SX1276 `BitSync` identical-symbol run length to **`14 < 16`** across all payloads without block framing.
- Consumes minimal static SRAM (`ConvDec` arrays = `704 B` + scalars, `< 730 B` total, bidirectional) with `0` block quantization delay (`69 B` single-PLTU TX), vs **`10.0 KiB`** (`LdpcDecodeWork` = `2,560 B` `v_llr` + `7,680 B` `c2v`) plus **`128 B` block quantization** (`1,024` info bits/codeword) required for `LDPC(2048,1024)`.
- **Retained optional downlink capability:** `LDPC(2048,1024)` + 64-bit CSM ([ldpc.h](../../starcom/include/starcom/ccsds/ldpc.h), [ldpc.cpp](../../starcom/src/ccsds/ldpc.cpp)) remains compiled, tested, and verified real-time capable (`100/100`, `60/60` blocks, `0` PIO overruns, `~6.3–6.5 ms` max tick on RP2350 Station RX) as a selectable future downlink-only coding profile (`+~1.0 dB` hard-decision gain over `K=7` at `FER = 0.01–0.015`), while dev-only RF bench instrumentation (`ROCKETCHIP_DEV_MODE=OFF`) adds **`0 B`** to field ELFs.

---

## 2. Live Two-Board `S6` RF Hardware Bench (`stage4b_fec_bench.py`)

- **Boards:** Vehicle Feather RP2350 (`02FBDDB8E1CA1281`, `COM5`, SX1276 TX at Part 15 `<= 2 dBm`, `915 MHz`) and Station Fruit Jam RP2350 (`BEC71B8EDC6AEBD1`, `COM7`, SX1276 continuous FSK RX over `PIO1` + `DMA`).
- **Burst Profile:** `10` micro-bursts x `10` `69-B` PLTUs (`62 B` payload + `3 B` ASM + `4 B` CRC-32) = `100` unique sequenced frames per point; Station RX center frequency pre-compensated using measured LoRa `FEI` (`base_hz - fei_hz`), `AfcAutoOn` enabled for Mode `0`/`1`/`2`, `AO_Telemetry` tick & `AO_Radio_set_controls()` paused during bench (`[debug] m`), clean LoRa RX restore (`restored=1`) after each point.
- **LoRa Link Bookends:**
  - `init-lora-2dBm`: **PASS** (`DISARM ACK=True seq=0`, `-68 dBm / 6 dB`)
  - `post-lora-restore`: **PASS** (`DISARM ACK=True seq=1`, `-68 dBm / 6 dB`)

| Station `RegLna` | Mode (`32 kb/s` info) | `ok/100` | FER | `bad_crc` | `ldpc_ok/fail` | Avg Iter | RSSI Peak / Avg (dBm) | Decode Avg / Max / Tot (us) | PIO `ovr` | LoRa `restored` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `AGC (0 dB)` | Uncoded `32k` | `100/100` | `0.00` | `0` | `0/0` | — | `-55 / -58` | `1148 / 523 / 114889` | `0` | `1` |
| `AGC (0 dB)` | Conv `K=7 r=1/2` `64k` | `100/100` | `0.00` | `0` | `0/0` | — | `-53 / -57` | `4912 / 1682 / 491290` | `0` | `1` |
| `AGC (0 dB)` | `LDPC(2048,1024)` `64k` | `100/100` | `0.00` | `0` | `60/0` | `1.0` | `-52 / -55` | `4329 / 6319 / 432931` | `0` | `1` |
| `G4 (-24 dB)` | Uncoded `32k` | `100/100` | `0.00` | `0` | `0/0` | — | `-58 / -61` | `1182 / 557 / 118267` | `0` | `1` |
| `G4 (-24 dB)` | Conv `K=7 r=1/2` `64k` | `100/100` | `0.00` | `0` | `0/0` | — | `-58 / -60` | `4927 / 1734 / 492753` | `0` | `1` |
| `G4 (-24 dB)` | `LDPC(2048,1024)` `64k` | `100/100` | `0.00` | `0` | `60/0` | `1.0` | `-58 / -60` | `4309 / 6324 / 430955` | `0` | `1` |
| `G5+boost (-36 dB)` | Uncoded `32k` | `100/100` | `0.00` | `0` | `0/0` | — | `-55 / -57` | `1164 / 534 / 116454` | `0` | `1` |
| `G5+boost (-36 dB)` | Conv `K=7 r=1/2` `64k` | `100/100` | `0.00` | `0` | `0/0` | — | `-54 / -56` | `5035 / 1716 / 503584` | `0` | `1` |
| `G5+boost (-36 dB)` | `LDPC(2048,1024)` `64k` | `100/100` | `0.00` | `0` | `60/0` | `1.0` | `-54 / -56` | `4284 / 6456 / 428447` | `0` | `1` |
| `G5 (-36 dB)` | Uncoded `32k` | `100/100` | `0.00` | `0` | `0/0` | — | `-56 / -57` | `1163 / 510 / 116373` | `0` | `1` |
| `G5 (-36 dB)` | Conv `K=7 r=1/2` `64k` | `100/100` | `0.00` | `0` | `0/0` | — | `-53 / -56` | `4910 / 1749 / 491054` | `0` | `1` |
| `G5 (-36 dB)` | `LDPC(2048,1024)` `64k` | `100/100` | `0.00` | `0` | `60/0` | `1.0` | `-53 / -56` | `4289 / 6287 / 428924` | `0` | `1` |
| `G6+boost (-48 dB)` | Uncoded `32k` | `100/100` | `0.00` | `0` | `0/0` | — | `-51 / -53` | `1198 / 560 / 119827` | `0` | `1` |
| `G6+boost (-48 dB)` | Conv `K=7 r=1/2` `64k` | `100/100` | `0.00` | `0` | `0/0` | — | `-48 / -52` | `4977 / 1717 / 497710` | `0` | `1` |
| `G6+boost (-48 dB)` | `LDPC(2048,1024)` `64k` | `100/100` | `0.00` | `0` | `60/0` | `1.0` | `-48 / -52` | `4284 / 6454 / 428444` | `0` | `1` |
| `G6 (-48 dB)` | Uncoded `32k` | `99/100` | `0.01` | `1` | `0/0` | — | `-50 / -53` | `2061 / 733 / 204075` | `0` | `1` |
| `G6 (-48 dB)` | Conv `K=7 r=1/2` `64k` | `100/100` | `0.00` | `0` | `0/0` | — | `-50 / -52` | `5004 / 1725 / 500422` | `0` | `1` |
| `G6 (-48 dB)` | `LDPC(2048,1024)` `64k` | `100/100` | `0.00` | `0` | `60/0` | `1.0` | `-50 / -52` | `4272 / 6456 / 427276` | `0` | `1` |

**Note on `dec_us_avg` vs `dec_us_max`:** `dec_us_tot` sums nonzero-drain ticks across all 10 bursts and `dec_us_avg` divides by `ok_count` (`100`), whereas `dec_us_max` records the peak single-tick (`<= 256 B` RX chunk) execution time (`~0.51–0.73 ms` Uncoded, `~1.68–1.75 ms` `K=7` Viterbi, `~6.29–6.46 ms` single `LDPC` block decode). All 18 runs held `ovr=0`.

---

## 3. Host BSC & Equal-$E_b/N_0$ FER Sweep (`test_stage4b_fec_bench.cpp`, $N=200$, `69 B` PLTU)

At `10 cm` desk spacing (`2 dBm`), SX1276 antenna-port coupling keeps raw SNR above the FEC waterfall even at `RegLna=G6` (just touching the Uncoded edge at `1` bad CRC in `100`). To quantify threshold performance cleanly across the full error-rate waterfall, [test_stage4b_fec_bench.cpp](../../test/test_stage4b_fec_bench.cpp) sweeps hard-decision BSC and equal-info-rate noncoherent 2-FSK $E_b/N_0$ ($P_b = 0.5\exp(-E_s / 2N_0)$, with $E_s = E_b/2$ for rate-1/2 coding):

### Raw Channel BER Sweep ($N=200$)

| Raw Channel BER | Uncoded FER | Conv `K=7` FER | `LDPC(2048,1024)` FER | LDPC Avg Iters |
|---:|---:|---:|---:|---:|
| `0.000` | `0.000` | `0.000` | `0.000` | `1.00` |
| `0.005` | `0.925` | `0.000` | `0.000` | `2.00` |
| `0.010` | `1.000` | `0.000` | `0.000` | `2.08` |
| `0.020` | `1.000` | `0.010` | `0.000` | `2.71` |
| `0.030` | `1.000` | `0.055` | `0.010` | `3.06` |
| `0.040` | `1.000` | `0.145` | `0.005` | `3.85` |
| `0.050` | `1.000` | `0.480` | `0.040` | `4.34` |

### Equal-Info-Rate Noncoherent 2-FSK $E_b/N_0$ Sweep (`32 kb/s` info, $E_s = E_b/2$, $N=200$)

| $E_b/N_0$ (dB) | Uncoded FER | Conv `K=7` FER | `LDPC(2048,1024)` FER | LDPC Avg Iters |
|---:|---:|---:|---:|---:|
| `10.0` | `0.820` | `0.150` | `0.015` | `3.84` |
| `11.0` | `0.340` | `0.010` | `0.000` | `2.73` |
| `12.0` | `0.070` | `0.000` | `0.000` | `2.05` |
| `13.0` | `0.015` | `0.000` | `0.000` | `2.00` |
| `14.0` | `0.000` | `0.000` | `0.000` | `1.82` |
| `15.0` | `0.000` | `0.000` | `0.000` | `1.30` |

---

## 4. RP2350 Compute, Memory, and Protocol Comparison

| Dimension | Uncoded (`§3.4.2`) | Conv `K=7 r=1/2` (`§3.4.3`, Default) | `LDPC(2048,1024)` (`§3.4.4–3.4.5`) |
|---|---|---|---|
| **Equal-rate noncoherent 2-FSK $E_b/N_0$ (`FER <= 0.015`)** | `13.0 dB` (`0 dB` ref) | `11.0 dB` (`~+2.0–2.3 dB` net coding gain) | `10.0 dB` (`~+3.0 dB` hard-decision net gain) |
| **Decoder Static RAM (`starcom/`)** | `0 B` (`CsRxSync` only) | `< 730 B` (`ConvDec` metrics `128 B` + `tb` `512 B` + `err_ring` `64 B`) | **`10.0 KiB`** (`LdpcDecodeWork` `2,560+7,680 B`) + `LdpcCsmSync` (`256 B cw_buf`) |
| **RP2350 Peak Single-Tick Decode (`dec_us_max`)** | `0.51–0.73 ms` | `1.68–1.75 ms` (`64 ksym/s`, `.time_critical` SIMD) | `6.29–6.46 ms` (single block at `1` iter; `-O3` 64-bit `xorCirc`) |
| **Encoder Work & Quantization** | Inline bit stream | Inline bit stream (`ConvEnc` = `1 B`) | `256 B` block encode (`128 B` info unit; `< 0.15 ms` with 64-bit `xorCirc`) |
| **SX1276 `DCLK` BitSync Safety** | Unconstrained run length (fails `>= 16` identical bits without external whitener) | Bounded max identical-symbol run **`14 < 16`** across all payloads | Bounded via `255`-bit PN randomizer (`§3.4.5`) + alternating filler; fixed `64`-bit CSM |
| **Bidirectionality on Vehicle (`build_flight_field`)** | Yes | **Yes (`<= 32 ksym/s` Vehicle RX proven)** | Downlink Station RX only (10 KiB decode budget impractical on Vehicle) |
| **Field ELF (`ROCKETCHIP_DEV_MODE=OFF`) Overhead** | Baseline | Default (`0 B` added) | Dev bench isolated (`0` dev/bench symbols in `build_*_field`) |

---

## 5. Build, Static Audit, and Test Verification Summary

- **Host CTest (`build_host`):** `1584/1584` (`100%` PASS).
- **RP2350 Field ELF Budgets (`check_elf_budget.py` & `check_field_elf_symbols.py`):**
  - `build_flight_field/rocketchip.elf`: `Flash=333.4 KiB (8.1%)`, `SRAM=323.1 KiB (62.1%)` — **PASS** (`0` dev/bench symbols).
  - `build_station_flight_field/rocketchip.elf`: `Flash=336.6 KiB (8.2%)`, `SRAM=119.4 KiB (23.0%)` — **PASS** (`0` dev/bench symbols).
- **Static & Coverage Audits:** `check_warning_gate_coverage.py` OK (`115` files); `check_function_size_lizard.py` `fail=0 review=0 exempt=2` (`129` files); `check_elf_paths.py` OK; gated `clang-tidy` on `src/diag/fsk_fec_bench.cpp` (`build_flight` and `build_station_flight`) `0` gated warnings.
