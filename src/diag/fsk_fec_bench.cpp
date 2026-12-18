// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 4b (S6 Book FEC Bench): DEV_MODE-only non-blocking two-board RF
// burst bench (10 micro-bursts x 10 69-B PLTUs = 100 frames per run).

#include "diag/fsk_fec_bench.h"

#if defined(ROCKETCHIP_DEV_MODE)

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <span>

#include "active_objects/ao_flight_director.h"
#include "active_objects/ao_radio.h"
#include "active_objects/ao_radio_fsk.h"
#include "drivers/spi_bus.h"
#include "drivers/sx1276_fsk.h"
#include "drivers/sx1276_pio_dma.h"
#include "drivers/sx1276_regs.h"
#include "pico/time.h"
#include "rocketchip/board.h"
#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/rc_log.h"
#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/ldpc.h"
#include "starcom/ccsds/pltu.h"

namespace {

constexpr uint8_t kBenchMaxMode = 2U;
constexpr uint8_t kBenchMaxLnaStep = 5U;
constexpr uint16_t kTotalFrames = 100U;
constexpr size_t kFrameLen = 62U;

enum class BenchState : uint8_t {
    kIdle = 0U,
    kInit = 1U,
    kTxPrepLdpc = 2U,
    kTxBurstWait = 3U,
    kTxGap = 4U,
    kRxListen = 5U,
};

struct BenchCtrl {
    BenchState state = BenchState::kIdle;
    uint8_t mode = 0U;
    uint8_t lna_step = 0U;
    uint32_t freq_hz = 0U;
    int32_t fei_hz = 0;
    uint8_t burst_idx = 0U;
    uint8_t ldpc_blk_idx = 0U;
    uint8_t settle_ticks = 0U;
    uint16_t tick_count = 0U;
};

BenchCtrl g_bench{};

uint8_t catalog_idx_for_mode(uint8_t mode) {
    return (mode == 0U) ? 4U : 5U;  // [4]=32k, [5]=64k
}

#if !defined(ROCKETCHIP_JOB_STATION)

constexpr uint8_t kBurstCount = 10U;
constexpr uint8_t kBurstFrames = 10U;
constexpr size_t kPltuLen = 69U;
constexpr size_t kPreambleOctets = 16U;
constexpr uint32_t kConvAcqBits = 256U;
constexpr uint64_t kTxTurnGuardUs = 1000000ULL;
constexpr uint8_t kTxTailSettleTicks = 2U;
constexpr uint8_t kTxInterBurstTicks = 2U;
constexpr size_t kTxOctetsCap = 1664U;
constexpr size_t kTxWordsCap = 512U;
constexpr uint8_t kLdpcBlocksPerBurst = 6U;
constexpr size_t kLdpcMsgBurstLen =
    kLdpcBlocksPerBurst * starcom::ccsds::kLdpcMessageOctets;
constexpr size_t kLdpcLeadIdleOctets = 8U;

std::byte g_txOctets[kTxOctetsCap]{};
uint32_t g_txWords[kTxWordsCap]{};
std::byte g_ldpcMsg[kLdpcMsgBurstLen]{};
starcom::ccsds::CsTxStream g_txStream{};

void fill_bench_frame(uint8_t seq, std::span<std::byte> frame) {
    frame[0] = std::byte{0x80U};
    frame[1] = std::byte{0x5AU};
    frame[2] = std::byte{0x20U};
    frame[3] = std::byte{static_cast<uint8_t>(kFrameLen - 1U)};
    frame[4] = std::byte{seq};
    for (size_t i = 5U; i < kFrameLen; ++i) {
        const uint32_t v = (static_cast<uint32_t>(seq) * 31U) + (i * 17U);
        frame[i] = std::byte{static_cast<uint8_t>(v & 0xFFU)};
    }
}

bool build_pltu_for_seq(uint8_t seq, std::span<std::byte> pltu_out) {
    std::array<std::byte, kFrameLen> frame{};
    fill_bench_frame(seq, frame);
    const auto enc = starcom::ccsds::encodePltu(pltu_out, frame);
    return enc.has_value() && (*enc == kPltuLen);
}

uint32_t build_cs_burst_words(uint8_t mode, uint8_t burst_idx) {
    std::memset(g_txOctets, 0x55, kPreambleOctets);
    starcom::ccsds::CsTxConfig tcfg{};
    tcfg.coding = (mode == 1U)
        ? starcom::ccsds::CsCoding::conv_k7_r12
        : starcom::ccsds::CsCoding::uncoded;
    tcfg.preamble_octets = 0U;
    tcfg.acq_bits = (mode == 1U) ? kConvAcqBits : starcom::ccsds::kCsDefaultAcqBits;
    tcfg.tail_bits = starcom::ccsds::kCsDefaultTailBits;
    starcom::ccsds::csTxStart(g_txStream, tcfg);

    size_t total = kPreambleOctets;
    std::array<std::byte, kPltuLen + 8U> pltu{};
    for (uint8_t k = 0U; k < kBurstFrames; ++k) {
        const uint8_t seq = static_cast<uint8_t>((burst_idx * kBurstFrames) + k);
        if (!build_pltu_for_seq(seq, pltu)) {
            return 0U;
        }
        const std::span<const std::byte> pspan(pltu.data(), kPltuLen);
        if (!starcom::ccsds::csTxQueuePltu(g_txStream, pspan).has_value()) {
            return 0U;
        }
        while (starcom::ccsds::csTxPltuInProgress(g_txStream) &&
               (total < kTxOctetsCap)) {
            total += starcom::ccsds::csTxPull(
                g_txStream, std::span<std::byte>(&g_txOctets[total], 1U));
        }
    }
    starcom::ccsds::csTxEndData(g_txStream);
    total += starcom::ccsds::csTxPull(
        g_txStream,
        std::span<std::byte>(&g_txOctets[total], kTxOctetsCap - total));
    return rc::sx1276_pack_bytes_to_pio_words(
        reinterpret_cast<const uint8_t*>(g_txOctets),
        static_cast<uint32_t>(total), g_txWords, kTxWordsCap, 0x35U);
}

void write_idle_pn_bytes(std::span<std::byte> dst) {
    static constexpr uint8_t kPn[4] = {0x35U, 0x2EU, 0xF8U, 0x53U};
    for (size_t i = 0U; i < dst.size(); ++i) {
        dst[i] = std::byte{kPn[i & 3U]};
    }
}

bool prepare_ldpc_msg_buffer(uint8_t burst_idx) {
    write_idle_pn_bytes(std::span<std::byte>(g_ldpcMsg, kLdpcLeadIdleOctets));
    size_t pos = kLdpcLeadIdleOctets;
    for (uint8_t k = 0U; k < kBurstFrames; ++k) {
        const uint8_t seq = static_cast<uint8_t>((burst_idx * kBurstFrames) + k);
        if (!build_pltu_for_seq(seq, std::span<std::byte>(&g_ldpcMsg[pos], kPltuLen + 8U))) {
            return false;
        }
        pos += kPltuLen;
    }
    write_idle_pn_bytes(
        std::span<std::byte>(&g_ldpcMsg[pos], kLdpcMsgBurstLen - pos));
    std::memset(g_txOctets, 0x55, kPreambleOctets);
    g_bench.ldpc_blk_idx = 0U;
    return true;
}

void abort_tx_bench(uint16_t frames_sent) {
    const bool restored = AO_Radio_restore_lora_rx();
    rc::rc_log("\nFEC_BENCH_TX: mode=%u bursts=%u frames=%u restored=%u\n",
               static_cast<unsigned>(g_bench.mode),
               static_cast<unsigned>(g_bench.burst_idx),
               static_cast<unsigned>(frames_sent),
               restored ? 1U : 0U);
    g_bench.state = BenchState::kIdle;
}

void launch_tx_words(Sx1276Fsk* fsk, uint32_t words) {
    if ((words == 0U) ||
        (sx1276_fsk_start_tx_stream(fsk, g_txWords, words, kTxTurnGuardUs) !=
         Sx1276Status::kOk)) {
        abort_tx_bench(0U);
        return;
    }
    g_bench.settle_ticks = 0U;
    g_bench.state = BenchState::kTxBurstWait;
}

void step_ldpc_prep_tick(Sx1276Fsk* fsk) {
    const uint8_t blk = g_bench.ldpc_blk_idx;
    const size_t dst_off =
        kPreambleOctets + (static_cast<size_t>(blk) * starcom::ccsds::kLdpcCodedOctets);
    std::copy(starcom::ccsds::kLdpcCsm.begin(), starcom::ccsds::kLdpcCsm.end(),
              &g_txOctets[dst_off]);
    const std::span<std::byte> cw_out(
        &g_txOctets[dst_off + starcom::ccsds::kLdpcCsmOctets],
        starcom::ccsds::kLdpcCodewordOctets);
    const std::span<const std::byte> msg_in(
        &g_ldpcMsg[static_cast<size_t>(blk) * starcom::ccsds::kLdpcMessageOctets],
        starcom::ccsds::kLdpcMessageOctets);
    if (!starcom::ccsds::ldpcEncodeBlock(cw_out, msg_in).has_value()) {
        abort_tx_bench(0U);
        return;
    }
    ++g_bench.ldpc_blk_idx;
    if (g_bench.ldpc_blk_idx >= kLdpcBlocksPerBurst) {
        const uint32_t total = static_cast<uint32_t>(
            kPreambleOctets + (kLdpcBlocksPerBurst * starcom::ccsds::kLdpcCodedOctets));
        const uint32_t words = rc::sx1276_pack_bytes_to_pio_words(
            reinterpret_cast<const uint8_t*>(g_txOctets),
            total, g_txWords, kTxWordsCap, 0x55U);
        launch_tx_words(fsk, words);
    }
}

void start_next_tx_burst(Sx1276Fsk* fsk) {
    if (g_bench.mode == 2U) {
        if (!prepare_ldpc_msg_buffer(g_bench.burst_idx)) {
            abort_tx_bench(0U);
            return;
        }
        g_bench.state = BenchState::kTxPrepLdpc;
        step_ldpc_prep_tick(fsk);
        return;
    }
    launch_tx_words(fsk, build_cs_burst_words(g_bench.mode, g_bench.burst_idx));
}

void tx_tick(Sx1276Fsk* fsk) {
    if (g_bench.state == BenchState::kTxPrepLdpc) {
        step_ldpc_prep_tick(fsk);
        return;
    }
    if (g_bench.state == BenchState::kTxBurstWait) {
        if (rc::sx1276_pio_tx_is_busy()) {
            return;
        }
        ++g_bench.settle_ticks;
        if (g_bench.settle_ticks < kTxTailSettleTicks) {
            return;
        }
        (void)sx1276_fsk_stop_tx(fsk, true);
        ++g_bench.burst_idx;
        if (g_bench.burst_idx >= kBurstCount) {
            abort_tx_bench(kTotalFrames);
            return;
        }
        g_bench.settle_ticks = 0U;
        g_bench.state = BenchState::kTxGap;
        return;
    }
    if (g_bench.state == BenchState::kTxGap) {
        ++g_bench.settle_ticks;
        if (g_bench.settle_ticks >= kTxInterBurstTicks) {
            start_next_tx_burst(fsk);
        }
    }
}

#else  // ROCKETCHIP_JOB_STATION

constexpr uint16_t kRxListenTicks = 550U;
constexpr uint16_t kRxDoneTailTicks = 15U;
constexpr size_t kRxChunkCap = 256U;
constexpr size_t kRxFrameCap = 256U;
constexpr int16_t kRssiInvalidDbm = -127;
constexpr int16_t kRssiSignalBandDb = 10;

struct RxBenchData {
    starcom::ccsds::CsRxSync cs_sync{};
    starcom::ccsds::LdpcCsmSync ldpc_sync{};
    starcom::ccsds::LdpcDecodeWork ldpc_work{};
    uint8_t rx_chunk[kRxChunkCap]{};
    std::byte rx_frame[kRxFrameCap]{};
    std::byte ldpc_msg[starcom::ccsds::kLdpcMessageOctets]{};
    uint32_t seen_mask[4]{};
    uint16_t ok_count = 0U;
    uint16_t done_tail_ticks = 0U;
    uint32_t rx_overruns = 0U;
    uint32_t dec_us_tot = 0U;
    uint32_t dec_us_max = 0U;
    int16_t rssi_samples[kRxListenTicks]{};
    uint16_t rssi_count = 0U;
    int16_t rssi_peak = kRssiInvalidDbm;
};

RxBenchData g_rx{};

constexpr uint8_t kLnaRegTable[6] = {0x23U, 0x80U, 0xA3U, 0xA0U, 0xC3U, 0xC0U};
constexpr uint8_t kRxCfgAutoAgcRssi = 0x09U;  // AgcAutoOn=1, AfcAutoOn=0, RxTrigger=Rssi
constexpr uint8_t kRxCfgFixedOff = 0x00U;     // AgcAutoOn=0, AfcAutoOn=0, RxTrigger=none
constexpr uint8_t kRssiThreshAuto = 0xC8U;    // -100 dBm
constexpr uint8_t kRssiThreshFixed = 0xF0U;   // -120 dBm
constexpr uint8_t kAfcClearOnly = 0x02U;      // AfcClear strobe

void record_valid_frame(std::span<const std::byte> frame) {
    if (frame.size() != kFrameLen) {
        return;
    }
    if ((std::to_integer<uint8_t>(frame[0]) != 0x80U) ||
        (std::to_integer<uint8_t>(frame[1]) != 0x5AU) ||
        (std::to_integer<uint8_t>(frame[2]) != 0x20U) ||
        (std::to_integer<uint8_t>(frame[3]) != static_cast<uint8_t>(kFrameLen - 1U))) {
        return;
    }
    const uint8_t seq = std::to_integer<uint8_t>(frame[4]);
    if (seq >= kTotalFrames) {
        return;
    }
    for (size_t i = 5U; i < kFrameLen; ++i) {
        const uint8_t exp = static_cast<uint8_t>(
            ((static_cast<uint32_t>(seq) * 31U) + (i * 17U)) & 0xFFU);
        if (std::to_integer<uint8_t>(frame[i]) != exp) {
            return;
        }
    }
    const uint32_t bit = static_cast<uint32_t>(1U) << (seq & 31U);
    uint32_t& word = g_rx.seen_mask[seq >> 5U];
    if ((word & bit) == 0U) {
        word |= bit;
        ++g_rx.ok_count;
    }
}

void feed_cs_rx(std::span<const std::byte> data) {
    std::span<const std::byte> rem = data;
    while (!rem.empty() || true) {
        const auto step = starcom::ccsds::csRxStep(
            g_rx.cs_sync, rem, std::span<std::byte>(g_rx.rx_frame, sizeof(g_rx.rx_frame)));
        rem = rem.subspan(step.bytes_consumed);
        if (step.has_frame) {
            record_valid_frame(step.frame.frame);
        }
        if (!step.has_frame && (step.bytes_consumed == 0U)) {
            break;
        }
        if (rem.empty() && !step.has_frame) {
            break;
        }
    }
}

void feed_ldpc_rx(std::span<const std::byte> data) {
    std::span<const std::byte> rem = data;
    while (!rem.empty() || true) {
        const auto cstep = starcom::ccsds::ldpcCsmSyncStep(
            g_rx.ldpc_sync, rem, g_rx.ldpc_msg, g_rx.ldpc_work);
        rem = rem.subspan(cstep.bytes_consumed);
        if (cstep.has_block && cstep.converged) {
            feed_cs_rx(g_rx.ldpc_msg);
        }
        if (!cstep.has_block && (cstep.bytes_consumed == 0U)) {
            break;
        }
        if (rem.empty() && !cstep.has_block) {
            break;
        }
    }
}

void sample_rx_rssi(const Sx1276Fsk* fsk) {
    const uint8_t raw = spi_bus_read_reg(fsk->core.cs_pin, sx1276::reg::kRssiValue);
    if ((raw == 0U) || (raw == 0xFFU) || (g_rx.rssi_count >= kRxListenTicks)) {
        return;
    }
    const int16_t dbm = -static_cast<int16_t>(raw / 2U);
    g_rx.rssi_samples[g_rx.rssi_count++] = dbm;
    if (dbm > g_rx.rssi_peak) {
        g_rx.rssi_peak = dbm;
    }
}

int16_t compute_signal_avg_rssi() {
    if (g_rx.rssi_count == 0U) {
        return kRssiInvalidDbm;
    }
    int32_t sum = 0;
    uint16_t cnt = 0U;
    const int16_t floor_dbm = static_cast<int16_t>(g_rx.rssi_peak - kRssiSignalBandDb);
    for (uint16_t i = 0U; i < g_rx.rssi_count; ++i) {
        if (g_rx.rssi_samples[i] >= floor_dbm) {
            sum += g_rx.rssi_samples[i];
            ++cnt;
        }
    }
    return (cnt > 0U) ? static_cast<int16_t>(sum / static_cast<int32_t>(cnt)) : g_rx.rssi_peak;
}

void apply_station_lna(Sx1276Fsk* fsk, uint8_t lna_step) {
    const bool is_auto = (lna_step == 0U);
    const uint8_t rx_cfg = is_auto ? kRxCfgAutoAgcRssi : kRxCfgFixedOff;
    const uint8_t rssi_th = is_auto ? kRssiThreshAuto : kRssiThreshFixed;
    const uint8_t lna = kLnaRegTable[(lna_step <= kBenchMaxLnaStep) ? lna_step : 0U];
    spi_bus_write_reg(fsk->core.cs_pin, sx1276::reg::kRssiThresh, rssi_th);
    spi_bus_write_reg(fsk->core.cs_pin, sx1276::reg::kRxConfig, rx_cfg);
    spi_bus_write_reg(fsk->core.cs_pin, sx1276::reg::kLna, lna);
    spi_bus_write_reg(fsk->core.cs_pin, sx1276::reg::kAfcFei, kAfcClearOnly);
}

void finish_rx_bench(Sx1276Fsk* fsk) {
    (void)sx1276_fsk_stop_rx(fsk);
    const bool restored = AO_Radio_restore_lora_rx();
    const uint32_t dec_us_avg = (g_rx.ok_count > 0U)
        ? (g_rx.dec_us_tot / static_cast<uint32_t>(g_rx.ok_count))
        : 0U;
    const uint32_t ldpc_done =
        g_rx.ldpc_sync.blocks_decoded + g_rx.ldpc_sync.blocks_failed;
    const uint32_t iter_x10 = (ldpc_done > 0U)
        ? ((g_rx.ldpc_sync.total_iterations * 10U) / ldpc_done)
        : 0U;
    rc::rc_log(
        "\nFEC_BENCH_RX: mode=%u lna=%u ok=%u/100 bad_crc=%lu ovr=%lu restored=%u\n",
        static_cast<unsigned>(g_bench.mode),
        static_cast<unsigned>(g_bench.lna_step),
        static_cast<unsigned>(g_rx.ok_count),
        static_cast<unsigned long>(g_rx.cs_sync.stats.bad_crc_count),
        static_cast<unsigned long>(g_rx.rx_overruns),
        restored ? 1U : 0U);
    rc::rc_log(
        "FEC_BENCH_PERF: ldpc=%lu/%lu iter_x10=%lu rssi=%d/%d dec=%lu/%lu/%lu\n",
        static_cast<unsigned long>(g_rx.ldpc_sync.blocks_decoded),
        static_cast<unsigned long>(g_rx.ldpc_sync.blocks_failed),
        static_cast<unsigned long>(iter_x10),
        static_cast<int>(g_rx.rssi_peak),
        static_cast<int>(compute_signal_avg_rssi()),
        static_cast<unsigned long>(dec_us_avg),
        static_cast<unsigned long>(g_rx.dec_us_max),
        static_cast<unsigned long>(g_rx.dec_us_tot));
    g_bench.state = BenchState::kIdle;
}

void rx_tick(Sx1276Fsk* fsk) {
    sample_rx_rssi(fsk);
    const rc::Sx1276RxDrainResult drain =
        sx1276_fsk_drain_rx(fsk, g_rx.rx_chunk, sizeof(g_rx.rx_chunk));
    if (drain.overrun) {
        ++g_rx.rx_overruns;
    }
    if (drain.bytes_read > 0U) {
        const uint64_t t0 = time_us_64();
        const std::span<const std::byte> data(
            reinterpret_cast<const std::byte*>(g_rx.rx_chunk), drain.bytes_read);
        if (g_bench.mode == 2U) {
            feed_ldpc_rx(data);
        } else {
            feed_cs_rx(data);
        }
        const uint32_t dt = static_cast<uint32_t>(time_us_64() - t0);
        g_rx.dec_us_tot += dt;
        if (dt > g_rx.dec_us_max) {
            g_rx.dec_us_max = dt;
        }
    }
    ++g_bench.tick_count;
    if (g_rx.ok_count >= kTotalFrames) {
        ++g_rx.done_tail_ticks;
    }
    if ((g_bench.tick_count >= kRxListenTicks) ||
        (g_rx.done_tail_ticks >= kRxDoneTailTicks)) {
        finish_rx_bench(fsk);
    }
}

#endif  // ROCKETCHIP_JOB_STATION

bool init_bench_hardware(Sx1276Fsk* fsk) {
    const uint8_t idx = catalog_idx_for_mode(g_bench.mode);
    uint32_t freq = g_bench.freq_hz;
#if defined(ROCKETCHIP_JOB_STATION)
    const uint32_t base_hz =
        (g_bench.freq_hz != 0U) ? g_bench.freq_hz : sx1276_default_carrier_hz();
    freq = static_cast<uint32_t>(
        static_cast<int64_t>(base_hz) - static_cast<int64_t>(g_bench.fei_hz));
#endif
    Sx1276FskConfig cfg = rc::ao_radio_fsk_cfg_from_idx(idx, freq);
#if defined(ROCKETCHIP_JOB_STATION)
    cfg.preamble_detect_afc = false;
#endif
    if (sx1276_fsk_init(fsk, board::kRadioCsPin, board::kRadioRstPin,
                        board::kRadioIrqPin, cfg) != Sx1276Status::kOk) {
        return false;
    }
#if defined(ROCKETCHIP_JOB_STATION)
    g_rx.ok_count = 0U;
    g_rx.done_tail_ticks = 0U;
    g_rx.rx_overruns = 0U;
    g_rx.dec_us_tot = 0U;
    g_rx.dec_us_max = 0U;
    g_rx.rssi_count = 0U;
    g_rx.rssi_peak = kRssiInvalidDbm;
    std::memset(g_rx.seen_mask, 0, sizeof(g_rx.seen_mask));
    starcom::ccsds::CsRxConfig rcfg{};
    rcfg.coding = (g_bench.mode == 1U)
        ? starcom::ccsds::CsCoding::conv_k7_r12
        : starcom::ccsds::CsCoding::uncoded;
    rcfg.allow_1bit_asm_when_locked = true;
    rcfg.lock_timeout_bits = starcom::ccsds::kCsDefaultLockTimeoutBits;
    starcom::ccsds::csRxInit(g_rx.cs_sync, rcfg);
    starcom::ccsds::csRxSetCarrierPresent(g_rx.cs_sync, true);
    starcom::ccsds::ldpcCsmSyncInit(g_rx.ldpc_sync);
    apply_station_lna(fsk, g_bench.lna_step);
    return sx1276_fsk_start_rx(fsk) == Sx1276Status::kOk;
#else
    return true;
#endif
}

}  // namespace

bool fsk_fec_bench_start(uint8_t mode, uint8_t lna_step) {
    if ((mode > kBenchMaxMode) || (lna_step > kBenchMaxLnaStep)) {
        rc::rc_log("FEC bench refused: bad args mode=%u lna=%u\n",
                   static_cast<unsigned>(mode), static_cast<unsigned>(lna_step));
        return false;
    }
    if (g_bench.state != BenchState::kIdle) {
        rc::rc_log("FEC bench refused: already active\n");
        return false;
    }
    if (!AO_FlightDirector_is_ground_state()) {
        rc::rc_log("FEC bench refused: not IDLE\n");
        return false;
    }
    const RadioAoState* st = AO_Radio_get_state();
    if ((st == nullptr) || !st->initialized) {
        rc::rc_log("FEC bench refused: radio absent\n");
        return false;
    }
    g_bench.mode = mode;
    g_bench.lna_step = lna_step;
    g_bench.freq_hz = st->radio.core.freq_hz;
    g_bench.fei_hz = (st->last_rx_fei_valid &&
                      (st->last_rx_fei_hz >= -15000) &&
                      (st->last_rx_fei_hz <= 15000))
        ? st->last_rx_fei_hz
        : 0;
    g_bench.burst_idx = 0U;
    g_bench.ldpc_blk_idx = 0U;
    g_bench.settle_ticks = 0U;
    g_bench.tick_count = 0U;
    g_bench.state = BenchState::kInit;
    rc::rc_log("FEC_BENCH: starting mode=%u lna=%u\n",
               static_cast<unsigned>(mode), static_cast<unsigned>(lna_step));
    return true;
}

bool fsk_fec_bench_active() {
    return g_bench.state != BenchState::kIdle;
}

void fsk_fec_bench_tick(Sx1276Fsk* fsk) {
    if ((fsk == nullptr) || (g_bench.state == BenchState::kIdle)) {
        return;
    }
    if (g_bench.state == BenchState::kInit) {
        if (!init_bench_hardware(fsk)) {
            const bool restored = AO_Radio_restore_lora_rx();
            rc::rc_log("\nFEC_BENCH: init failed restored=%u\n",
                       restored ? 1U : 0U);
            g_bench.state = BenchState::kIdle;
            return;
        }
#if defined(ROCKETCHIP_JOB_STATION)
        g_bench.state = BenchState::kRxListen;
#else
        start_next_tx_burst(fsk);
#endif
        return;
    }
#if defined(ROCKETCHIP_JOB_STATION)
    rx_tick(fsk);
#else
    tx_tick(fsk);
#endif
}

#endif  // ROCKETCHIP_DEV_MODE
