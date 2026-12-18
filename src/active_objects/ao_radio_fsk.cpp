// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Continuous-mode FSK radio bridge for AO_Radio.

#include "active_objects/ao_radio_fsk.h"

#include <cstring>
#include <span>

#include "drivers/sx1276_pio_dma.h"
#include "rocketchip/fsk_time_cal.h"
#include "starcom/ccsds/pltu.h"

namespace rc {

namespace {

constexpr std::uint32_t kFskViterbiGateMaxBps = 64000U;
constexpr std::uint64_t kFskForceTimeoutUs = 150000ULL;
constexpr std::uint64_t kFskTurnMarginUs = 50000ULL;
constexpr std::uint8_t kFskPreambleByte = 0x55U;
constexpr std::uint16_t kMaxAirPltuU8 = 255U;
constexpr std::uint8_t kPhyEncodingConvK7 = 0x01U;

std::uint8_t clamp_fsk_idx(std::uint8_t idx) {
    return (idx < kFskCatalogSize) ? idx : kFskHailingCatalogIdx;
}

void update_rx_carrier_state(RadioFskBridge& b, bool carrier_seen) {
    if (carrier_seen) {
        b.carrier_hold_ticks = kRadioFskCarrierHoldTicks;
        starcom::ccsds::csRxSetCarrierPresent(b.rx_sync, true);
        return;
    }
    if (b.carrier_hold_ticks > 0U) {
        --b.carrier_hold_ticks;
        if (b.carrier_hold_ticks == 0U) {
            starcom::ccsds::csRxSetCarrierPresent(b.rx_sync, false);
            starcom::ccsds::csRxReset(b.rx_sync);
        }
    }
}

struct RxChunkTiming {
    std::uint64_t pio_sym = 0ULL;
    std::uint64_t cs_sym = 0ULL;
    std::uint32_t sym_bps = 0U;
};

std::uint64_t compute_rx_asm_ref_us(const Sx1276WordAnchor& anchor,
                                    const RxChunkTiming& timing,
                                    std::uint64_t frame_chan_sym,
                                    std::uint8_t rx_idx) {
    if ((anchor.word_count == 0U) || (anchor.timestamp_us == 0ULL) ||
        (timing.sym_bps == 0U)) {
        return 0ULL;
    }
    const std::int64_t offset = static_cast<std::int64_t>(frame_chan_sym) -
                                static_cast<std::int64_t>(timing.cs_sym);
    const std::int64_t signed_sym = static_cast<std::int64_t>(timing.pio_sym) + offset;
    if (signed_sym < 0) {
        return 0ULL;
    }
    std::uint64_t pio_us = 0ULL;
    if (!sx1276_interpolate_bit_timestamp_us(
            anchor, static_cast<std::uint64_t>(signed_sym), timing.sym_bps, &pio_us)) {
        return 0ULL;
    }
    const std::uint64_t rx_delay = static_cast<std::uint64_t>(fsk_rx_modem_delay_us(rx_idx));
    return (pio_us >= rx_delay) ? (pio_us - rx_delay) : 0ULL;
}

std::uint8_t deliver_rx_frames(RadioFskBridge& b, std::uint32_t bytes_read,
                               const RxChunkTiming& timing,
                               RadioFskPltuCallback on_pltu, void* ctx) {
    std::uint8_t delivered = 0U;
    const Sx1276WordAnchor anchor = sx1276_pio_rx_anchor();
    std::span<const std::byte> rem(
        reinterpret_cast<const std::byte*>(b.rx_drain_buf), bytes_read);
    for (std::uint8_t i = 0U; i < kRadioFskPollMaxFrames; ++i) {
        const auto step = starcom::ccsds::csRxStep(
            b.rx_sync, rem, std::span<std::byte>(b.rx_frame_buf, sizeof(b.rx_frame_buf)));
        rem = rem.subspan(step.bytes_consumed);
        if (!step.has_frame) {
            break;
        }
        const auto enc = starcom::ccsds::encodePltu(
            std::span<std::byte>(b.rx_pltu_buf, sizeof(b.rx_pltu_buf)),
            step.frame.frame);
        if (enc.has_value() && (*enc > 0U) && (*enc <= kMaxAirPltuU8) &&
            (on_pltu != nullptr)) {
            const std::uint64_t rx_ref_us = compute_rx_asm_ref_us(
                anchor, timing, step.frame.channel_asm_bit23_idx, b.rx_idx);
            on_pltu(ctx, reinterpret_cast<const std::uint8_t*>(b.rx_pltu_buf),
                    static_cast<std::uint16_t>(*enc), rx_ref_us);
            ++delivered;
        }
    }
    return delivered;
}

}  // namespace

Sx1276FskConfig ao_radio_fsk_cfg_from_idx(std::uint8_t idx,
                                          std::uint32_t freq_hz) {
    const FskCatalogEntry& e = kFskCatalogTable[clamp_fsk_idx(idx)];
    Sx1276FskConfig cfg{};
    cfg.freq_hz = freq_hz;
    cfg.bitrate_bps = e.symbol_rate_bps;
    cfg.fdev_hz = e.fdev_hz;
    cfg.rxbw_reg = e.rxbw_reg;
    cfg.afcbw_reg = e.afcbw_reg;
    cfg.bt_shaping = e.bt_shaping;
    cfg.power_dbm = e.power_dbm;
    cfg.preamble_detect_afc = e.preamble_detect_afc;
    return cfg;
}

void ao_radio_fsk_bridge_init(RadioFskBridge& b, std::uint8_t tx_idx,
                              std::uint8_t rx_idx) {
    std::memset(static_cast<void*>(&b), 0, sizeof(b));
    b.tx_idx = clamp_fsk_idx(tx_idx);
    b.rx_idx = clamp_fsk_idx(rx_idx);
    b.chip_idx = kFskCatalogNoIndex;
    starcom::ccsds::CsRxConfig rx_cfg{};
    rx_cfg.coding = (kFskCatalogTable[b.rx_idx].phy_encoding == kPhyEncodingConvK7)
        ? starcom::ccsds::CsCoding::conv_k7_r12
        : starcom::ccsds::CsCoding::uncoded;
    rx_cfg.max_frame_length = starcom::ccsds::kTransferFrameMax;
    rx_cfg.allow_1bit_asm_when_locked = true;
    rx_cfg.lock_timeout_bits = starcom::ccsds::kCsDefaultLockTimeoutBits;
    starcom::ccsds::csRxInit(b.rx_sync, rx_cfg);
}

bool ao_radio_fsk_ensure_rate(Sx1276Fsk& dev, RadioFskBridge& b,
                              std::uint8_t target_idx, bool for_rx) {
    const std::uint8_t clamped = clamp_fsk_idx(target_idx);
    if (b.chip_idx == clamped) {
        if (for_rx && !dev.rx_streaming) {
            starcom::ccsds::csRxSetCarrierPresent(b.rx_sync, false);
            starcom::ccsds::csRxReset(b.rx_sync);
            b.carrier_hold_ticks = 0U;
        }
        return true;
    }
    const Sx1276FskConfig cfg = ao_radio_fsk_cfg_from_idx(clamped, dev.core.freq_hz);
    if (sx1276_fsk_apply_config(&dev, cfg) != Sx1276Status::kOk) {
        return false;
    }
    b.chip_idx = clamped;
    if (for_rx) {
        starcom::ccsds::CsRxConfig rx_cfg = b.rx_sync.cfg;
        rx_cfg.coding = (kFskCatalogTable[clamped].phy_encoding == kPhyEncodingConvK7)
            ? starcom::ccsds::CsCoding::conv_k7_r12
            : starcom::ccsds::CsCoding::uncoded;
        starcom::ccsds::csRxInit(b.rx_sync, rx_cfg);
        b.last_bad_crc_total = 0U;
        b.carrier_hold_ticks = 0U;
    }
    return true;
}

bool ao_radio_fsk_start_carrier(Sx1276Fsk& dev, RadioFskBridge& b,
                                std::uint64_t planned_us) {
    if (!ao_radio_fsk_ensure_rate(dev, b, b.tx_idx, false)) {
        return false;
    }
    return sx1276_fsk_start_carrier_only(&dev, planned_us) == Sx1276Status::kOk;
}

bool ao_radio_fsk_start_tx(Sx1276Fsk& dev, RadioFskBridge& b,
                           const std::uint8_t* pltu, std::uint16_t len,
                           bool force_timeout) {
    if ((pltu == nullptr) || (len == 0U) || (len > sizeof(b.tx_pltu_buf))) {
        return false;
    }
    if (!ao_radio_fsk_ensure_rate(dev, b, b.tx_idx, false)) {
        return false;
    }
    std::memcpy(b.tx_pltu_buf, pltu, len);
    const FskCatalogEntry& entry = kFskCatalogTable[clamp_fsk_idx(b.tx_idx)];

    starcom::ccsds::CsTxConfig tx_cfg{};
    tx_cfg.coding = (entry.phy_encoding == kPhyEncodingConvK7)
        ? starcom::ccsds::CsCoding::conv_k7_r12
        : starcom::ccsds::CsCoding::uncoded;
    const std::uint32_t idle_bits =
        ao_radio_fsk_idle_info_bits(entry.symbol_rate_bps);
    tx_cfg.preamble_octets = kFskDefaultPreambleOctets;
    tx_cfg.acq_bits = idle_bits;
    tx_cfg.tail_bits = idle_bits;
    starcom::ccsds::csTxStart(b.tx_stream, tx_cfg);

    const std::span<const std::byte> pltu_span(
        reinterpret_cast<const std::byte*>(b.tx_pltu_buf), len);
    if (!starcom::ccsds::csTxQueuePltu(b.tx_stream, pltu_span).has_value()) {
        return false;
    }
    starcom::ccsds::csTxEndData(b.tx_stream);

    const std::size_t octets = starcom::ccsds::csTxPull(
        b.tx_stream, std::span<std::byte>(b.tx_octets, sizeof(b.tx_octets)));
    if (octets == 0U) {
        return false;
    }
    b.tx_asm_mark_valid =
        starcom::ccsds::csTxPollAsmMark(b.tx_stream, b.tx_asm_mark);
    b.last_tx_asm_valid = false;
    const std::uint32_t word_count = sx1276_pack_bytes_to_pio_words(
        reinterpret_cast<const std::uint8_t*>(b.tx_octets),
        static_cast<std::uint32_t>(octets),
        b.tx_words, kRadioFskTxWordsCap, kFskPreambleByte);
    if (word_count == 0U) {
        return false;
    }

    const std::uint64_t rate = static_cast<std::uint64_t>(entry.symbol_rate_bps);
    const std::uint64_t tx_air_us =
        ((static_cast<std::uint64_t>(word_count) * 32ULL * 1000000ULL) + (rate - 1ULL)) / rate;
    const std::uint64_t planned_us = force_timeout
        ? kFskForceTimeoutUs
        : (tx_air_us + kFskTurnMarginUs);

    if (sx1276_fsk_start_tx_stream(&dev, b.tx_words, word_count, planned_us) !=
        Sx1276Status::kOk) {
        return false;
    }
    b.tx_expected_words = word_count;
    b.tx_last_air_us = static_cast<std::uint32_t>(tx_air_us);
    b.force_hang = force_timeout;
    return true;
}

Sx1276TxPollResult ao_radio_fsk_poll_tx(Sx1276Fsk& dev, RadioFskBridge& b) {
    if (sx1276_core_tx_hard_expired(&dev.core)) {
        (void)sx1276_fsk_stop_tx(&dev, true);
        b.force_hang = false;
        const std::uint8_t rx_i = clamp_fsk_idx(b.rx_idx);
        const Sx1276FskConfig cfg = ao_radio_fsk_cfg_from_idx(rx_i, dev.core.freq_hz);
        if (sx1276_fsk_init(&dev, dev.core.cs_pin, dev.core.rst_pin,
                            dev.core.irq_pin, cfg) == Sx1276Status::kOk) {
            b.chip_idx = rx_i;
            starcom::ccsds::csRxReset(b.rx_sync);
        } else {
            b.chip_idx = kFskCatalogNoIndex;
        }
        return Sx1276TxPollResult::kTimeout;
    }
    if (b.force_hang) {
        return Sx1276TxPollResult::kBusy;
    }
    if (!sx1276_pio_tx_is_busy() &&
        (sx1276_pio_tx_anchor().word_count >= b.tx_expected_words)) {
        if (b.tx_asm_mark_valid) {
            std::uint64_t pio_us = 0ULL;
            if (sx1276_interpolate_bit_timestamp_us(
                    sx1276_pio_tx_anchor(), b.tx_asm_mark.channel_symbol_idx,
                    dev.cfg.bitrate_bps, &pio_us) &&
                (pio_us > 0ULL)) {
                b.last_tx_asm_ref_us =
                    pio_us + static_cast<std::uint64_t>(fsk_tx_modem_delay_us(b.tx_idx));
                b.last_tx_asm_fsn = b.tx_asm_mark.fsn;
                b.last_tx_asm_qos_exp = b.tx_asm_mark.qos_expedited;
                b.last_tx_asm_valid = true;
            }
            b.tx_asm_mark_valid = false;
        }
        (void)sx1276_fsk_stop_tx(&dev, true);
        return Sx1276TxPollResult::kDone;
    }
    return Sx1276TxPollResult::kBusy;
}

std::uint8_t ao_radio_fsk_poll_rx(Sx1276Fsk& dev, RadioFskBridge& b,
                                  radio_top::ModemSample& sample_out,
                                  RadioFskPltuCallback on_pltu, void* ctx) {
    b.last_poll_crc_errors = 0U;
    sample_out = sx1276_fsk_read_modem_sample(
        &dev, starcom::ccsds::csRxStreamLocked(b.rx_sync));
    update_rx_carrier_state(b, sample_out.carrier_seen);

    const Sx1276RxDrainResult dr =
        sx1276_fsk_drain_rx(&dev, b.rx_drain_buf, sizeof(b.rx_drain_buf));
    if (dr.overrun) {
        ++b.rx_overruns;
        starcom::ccsds::csRxReset(b.rx_sync);
        return 0U;
    }
    const bool decode_active =
        (dev.cfg.bitrate_bps <= kFskViterbiGateMaxBps) ||
        sample_out.carrier_seen || (b.carrier_hold_ticks > 0U) ||
        starcom::ccsds::csRxStreamLocked(b.rx_sync);
    std::uint8_t delivered = 0U;
    if ((dr.bytes_read > 0U) && decode_active) {
        const std::uint64_t read_syms =
            static_cast<std::uint64_t>(sx1276_pio_rx_read_words()) * 32ULL;
        const std::uint64_t drained_syms =
            static_cast<std::uint64_t>(dr.bytes_read) * 8ULL;
        const RxChunkTiming timing{
            (read_syms >= drained_syms) ? (read_syms - drained_syms) : 0ULL,
            b.rx_sync.channel_symbols_in,
            dev.cfg.bitrate_bps};
        delivered = deliver_rx_frames(b, dr.bytes_read, timing, on_pltu, ctx);
    }
    if (b.rx_sync.stats.bad_crc_count >= b.last_bad_crc_total) {
        b.last_poll_crc_errors =
            b.rx_sync.stats.bad_crc_count - b.last_bad_crc_total;
    }
    b.last_bad_crc_total = b.rx_sync.stats.bad_crc_count;
    return delivered;
}

}  // namespace rc
