// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// CLI radio and station GPS status displays and helpers.

#include "cli/cli_radio_gps.h"
#include "cli/rc_os_commands.h"
#include "cli/rc_os_dashboard.h"

#include "active_objects/ao_radio.h"
#include "active_objects/ao_telemetry.h"
#include "core1/sensor_core1.h"
#include "diag/link_baseline.h"
#include "diag/radio_rate_counters.h"
#include "drivers/gps_pa1010d.h"
#include "drivers/i2c_master.h"
#include "drivers/sx1276_lora.h"
#include "rocketchip/fsk_catalog_gen.h"
#include "flight_director/flight_state.h"
#include "rocketchip/job.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/shared_state.h"
#include "rocketchip/telemetry_state.h"
#include "rocketchip/version.h"
#include "safety/health_monitor.h"

#include "pico/time.h"

#include <math.h>

static constexpr float kRadToDeg = 180.0F / 3.14159265F;
static constexpr double kGpsCoordScale = 1e7;
static constexpr float kGpsCountsToDegrees = 1.0F / static_cast<float>(kGpsCoordScale);
static constexpr uint16_t kMavCmdSetHome = 179;  // MAV_CMD_DO_SET_HOME

static void print_pa_ocp(const Sx1276LoRa* radio) {
    const int8_t pa_dbm = sx1276_core_read_tx_power_dbm(&radio->core);
    const uint8_t ocp = sx1276_core_read_ocp_reg(&radio->core);
    const unsigned imax = static_cast<unsigned>(sx1276::ocp_imax_ma(ocp));
    if (pa_dbm == -1) {
        rc::rc_log("PA: unread  OCP=0x%02x Imax=%u mA\n",
                   static_cast<unsigned>(ocp), imax);
    } else if (pa_dbm == -2) {
        rc::rc_log("PA: unverified  OCP=0x%02x Imax=%u mA\n",
                   static_cast<unsigned>(ocp), imax);
    } else {
        rc::rc_log("PA: %d dBm (reg)  OCP=0x%02x Imax=%u mA\n",
                   static_cast<int>(pa_dbm),
                   static_cast<unsigned>(ocp), imax);
    }
}

static void print_radio_fei(const RadioAoState* rs) {
    if (!rs->last_rx_fei_valid) {
        rc::rc_log("FEI: none\n");
        return;
    }
    const int64_t p = rs->last_rx_fei_ppm_x10;
    const char* sign = (p < 0) ? "-" : "+";
    const int64_t ap = (p < 0) ? -p : p;
    rc::rc_log("FEI: raw=%ld err=%ldHz (%s%ld.%ldppm)\n",
               static_cast<long>(rs->last_rx_fei_raw),
               static_cast<long>(rs->last_rx_fei_hz),
               sign,
               static_cast<long>(ap / 10),
               static_cast<long>(ap % 10));
}

// ============================================================================
// Station RX Telemetry Display
// ============================================================================

static void print_station_rx_fields(const rc::TelemetryState& t,
                                     const RadioAoState* rs,
                                     uint32_t met_ms, uint16_t seq) {
    static constexpr float kMmToM  = 0.001F;
    static constexpr float kMmToFt = 0.00328084F;
    static constexpr float kCmsToMs = 0.01F;

    float msl_m  = static_cast<float>(t.alt_mm) * kMmToM;
    float msl_ft = static_cast<float>(t.alt_mm) * kMmToFt;
    float agl_m  = static_cast<float>(t.baro_alt_mm) * kMmToM;
    float vvel   = static_cast<float>(t.baro_vvel_cms) * kCmsToMs;
    uint8_t fix  = (t.gps_fix_sats >> 4) & 0x0F;
    uint8_t sats = t.gps_fix_sats & 0x0F;
    bool eskf_ok = (rc::health_eskf(t.health) >= rc::kHealthDegraded);

    uint32_t age_ms = to_ms_since_boot(get_absolute_time()) - rs->last_rx_ms;
    uint32_t lost = 0;
    if (rs->rx_count > 1) {
        uint32_t expected = static_cast<uint32_t>(rs->last_rx_seq) + 1;
        if (expected > rs->rx_count) { lost = expected - rs->rx_count; }
    }

    const char* phase = rc::flight_phase_name(
        static_cast<rc::FlightPhase>(t.flight_state));

    rc::rc_log("State: %-8s  Pkts: %lu (%lu lost)\n", phase,
           (unsigned long)rs->rx_count, (unsigned long)lost);
    rc::rc_log("Alt:   %.1f m (%.0f ft) MSL  Baro AGL: %.1f m  Vvel: %.1f m/s\n",
           static_cast<double>(msl_m), static_cast<double>(msl_ft),
           static_cast<double>(agl_m), static_cast<double>(vvel));
    rc::rc_log("RSSI:  %d dBm  SNR: %d dB\n",
           static_cast<int>(rs->last_rx_rssi),
           static_cast<int>(rs->last_rx_snr));
    rc::rc_log("GPS:   fix=%u sats=%u  Batt: %.2f V\n",
           static_cast<unsigned>(fix), static_cast<unsigned>(sats),
           static_cast<double>(t.battery_mv) * 0.001);
    rc::rc_log("ESKF:  %s  Temp: %d C\n",
           eskf_ok ? "HEALTHY" : "UNHEALTHY",
           static_cast<int>(t.temperature_c));
    rc::rc_log("Last:  %lu.%lus ago  MET: %lu.%lus  seq=%u\n",
           (unsigned long)(age_ms / 1000), (unsigned long)((age_ms % 1000) / 100),
           (unsigned long)(met_ms / 1000), (unsigned long)((met_ms % 1000) / 100),
           static_cast<unsigned>(seq));
    if (rs->rx_crc_errors > 0) {
        rc::rc_log("CRC errors: %lu\n", (unsigned long)rs->rx_crc_errors);
    }
}

void cli_print_station_status() {
    const auto* rs = AO_Radio_get_state();
    const auto* rx = AO_Telemetry_get_rx_state();

    rc::rc_log("\n=== RocketChip Station ===\n");
    if (!rs->initialized) {
#if defined(ROCKETCHIP_RADIO_OFF)
        cli_print_radio_disabled_by_build();
#else
        rc::rc_log("Radio: not initialized\n");
#endif
        return;
    }
    {
        const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
        if (sc.on) {
            static const char* kMacMode = "ILTA";
            const char mc =
                (sc.mac_mode < 4) ? kMacMode[sc.mac_mode] : '?';
            const bool copp_sync = sc.peer_plcw && (sc.mac_mode == 3U);
            rc::rc_log("COP-P: %s  N(R)=%u V(S)=%u V(R)=%u  MAC %c/s%u%s\n",
                       copp_sync ? "sync" : "waiting peer PLCW",
                       static_cast<unsigned>(sc.nn_r),
                       static_cast<unsigned>(sc.v_s),
                       static_cast<unsigned>(sc.farm_vr),
                       mc, static_cast<unsigned>(sc.mac_state),
                       sc.nav_sdu ? "  nav" : "");
        }
    }
    int32_t latency_s = 0;
    if (ansi_dashboard_latency(&latency_s)) {
        rc::rc_log("Link age: %ld s (both GPS)\n", (long)latency_s);
    } else {
        rc::rc_log("Link age: -- (needs GPS time on both)\n");
    }
    if (!rx->valid) {
        rc::rc_log("Waiting for vehicle packets...\n");
        rc::rc_log("RX: %lu pkts  %lu CRC err\n",
               (unsigned long)rs->rx_count, (unsigned long)rs->rx_crc_errors);
        radio_rate_counters_dump();
        return;
    }
    print_station_rx_fields(rx->telem, rs, rx->met_ms, rx->seq);
    radio_rate_counters_dump();
}

// ============================================================================
// Radio Status
// ============================================================================

void cmd_radio_status() {
    const auto* rs = AO_Radio_get_state();
    if (!rs->initialized) {
#if defined(ROCKETCHIP_RADIO_OFF)
        cli_print_radio_disabled_by_build();
#else
        rc::rc_log("Radio not initialized.\n");
#endif
        return;
    }

    uint32_t now = to_ms_since_boot(get_absolute_time());

    if constexpr (job::kRadioModeRx) {
        uint32_t gap = (rs->rx_count > 0) ? (now - rs->last_rx_ms) : 0;
        rc::rc_log("RX: %lu pkts  seq=%u  %ddBm  %ddB SNR  %lu CRC err\n",
               (unsigned long)rs->rx_count,
               static_cast<unsigned>(rs->last_rx_seq),
               static_cast<int>(rs->last_rx_rssi),
               static_cast<int>(rs->last_rx_snr),
               (unsigned long)rs->rx_crc_errors);
        rc::rc_log("    last=%lu.%lus ago  tx=%s\n",
               (unsigned long)(gap / 1000),
               (unsigned long)((gap % 1000) / 100),
               rs->tx_active ? "busy" : "idle");
        if constexpr (job::kRole == job::DeviceRole::kRelay) {
            rc::rc_log("    relayed=%lu\n", (unsigned long)rs->relay_count);
        }
    } else {
        rc::rc_log("TX: %lu sent  %u fail  tx=%s\n",
               (unsigned long)rs->tx_count,
               static_cast<unsigned>(rs->tx_consec_fail),
               rs->tx_active ? "busy" : "idle");
        rc::rc_log("RX: %lu pkts  %lu CRC err\n",
               (unsigned long)rs->rx_count,
               (unsigned long)rs->rx_crc_errors);
        {
            const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
            static const char* kMacMode = "ILTA";
            const char mc =
                (sc.mac_mode < 4) ? kMacMode[sc.mac_mode] : '?';
            const bool copp_sync = sc.peer_plcw && (sc.mac_mode == 3U);
            rc::rc_log("COP-P: %s  N(R)=%u V(S)=%u V(R)=%u  MAC %c/s%u%s\n",
                       copp_sync ? "sync" : "waiting peer PLCW",
                       static_cast<unsigned>(sc.nn_r),
                       static_cast<unsigned>(sc.v_s),
                       static_cast<unsigned>(sc.farm_vr),
                       mc, static_cast<unsigned>(sc.mac_state),
                       sc.nav_sdu ? "  nav" : "");
        }
    }

    rc::rc_log("CFG: BW=%u SF=%u CR=%u nav=%uHz pwr=%udBm\n",
           static_cast<unsigned>(rs->runtime_config.bandwidth_khz),
           static_cast<unsigned>(rs->runtime_config.spreading_factor),
           static_cast<unsigned>(rs->runtime_config.coding_rate),
           static_cast<unsigned>(rs->runtime_config.nav_rate_hz),
           static_cast<unsigned>(rs->runtime_config.power_dbm));
    if (rs->active_modem == Sx1276Modem::kFsk) {
        const uint8_t ti = (rs->fsk_tx_idx < rc::kFskCatalogSize)
            ? rs->fsk_tx_idx : rc::kFskHailingCatalogIdx;
        const uint8_t ri = (rs->fsk_rx_idx < rc::kFskCatalogSize)
            ? rs->fsk_rx_idx : rc::kFskHailingCatalogIdx;
        rc::rc_log("FSK: tx_idx=%u(%luk) rx_idx=%u(%luk) ovr=%lu lock=%u\n",
                   static_cast<unsigned>(ti),
                   static_cast<unsigned long>(rc::kFskCatalogTable[ti].symbol_rate_bps / 1000U),
                   static_cast<unsigned>(ri),
                   static_cast<unsigned long>(rc::kFskCatalogTable[ri].symbol_rate_bps / 1000U),
                   static_cast<unsigned long>(rs->fsk_rx_overruns),
                   rs->fsk_stream_locked ? 1U : 0U);
        AO_Telemetry_print_timing_status();
    }

    rc::rc_log("ID: flight-%s tree=%s\n", kGitHash, kFirmwareTreeId);
    print_pa_ocp(&rs->radio);
    print_radio_fei(rs);

    // Boot-register audit on every `t` (InvertIQ / CRC / LNA / CFG3).
    if (rs->boot_audit_valid) {
        const Sx1276Audit& a = rs->boot_audit;
        bool iq_ok   = (a.invert_iq == sx1276::kAuditInvertIqExpected);
        bool crc_ok  = (a.modem_config2 & sx1276::kAuditModemCfg2CrcBitMask) != 0;
        bool lna_ok  = ((a.lna & sx1276::kLnaReadbackMask) ==
                        (sx1276::kAuditLnaExpected & sx1276::kLnaReadbackMask));
        bool cfg3_ok = (a.modem_config3 == sx1276::kAuditModemCfg3Expected);
        rc::rc_log("Audit: IQ=0x%02x(%s) CFG2=0x%02x CRC=%s LNA=0x%02x(%s) CFG3=0x%02x(%s)\n",
               a.invert_iq,     iq_ok   ? "OK" : "MISMATCH",
               a.modem_config2, crc_ok  ? "on" : "OFF",
               a.lna,           lna_ok  ? "OK" : "MISMATCH",
               a.modem_config3, cfg3_ok ? "OK" : "MISMATCH");
    }
    radio_rate_counters_dump();
    link_baseline_dump();
}

// ============================================================================
// Station GPS Commands
// ============================================================================

[[maybe_unused]]
static float haversine_m(int32_t lat1_e7, int32_t lon1_e7,
                          int32_t lat2_e7, int32_t lon2_e7) {
    static constexpr float kDegToRad = 3.14159265F / 180.0F;
    static constexpr float kEarthR   = 6371000.0F;
    static constexpr float kScale    = 1e-7F;

    float lat1 = static_cast<float>(lat1_e7) * kScale * kDegToRad;
    float lat2 = static_cast<float>(lat2_e7) * kScale * kDegToRad;
    float dlat = lat2 - lat1;
    float dlon = (static_cast<float>(lon2_e7 - lon1_e7)) * kScale * kDegToRad;

    float a = sinf(dlat * 0.5F) * sinf(dlat * 0.5F)
            + cosf(lat1) * cosf(lat2) * sinf(dlon * 0.5F) * sinf(dlon * 0.5F);
    float c = 2.0F * atan2f(sqrtf(a), sqrtf(1.0F - a));
    return kEarthR * c;
}

void cmd_station_gps() {
    if constexpr (!job::kRadioModeRx) { return; }

    const bool inited = g_gpsInitialized.load(std::memory_order_acquire);
    rc::rc_log("Station GPS: %s (attempted=%u)\n",
           inited ? "initialized" : "not connected",
           g_gpsInitAttempted ? 1U : 0U);

    char gps_dbg[96] = { 0 };
    gps_pa1010d_get_debug_status(gps_dbg, sizeof(gps_dbg));
    rc::rc_log("  %s  i2c_abrt=0x%08lx@0x%02x\n",
               gps_dbg,
               static_cast<unsigned long>(i2c_master_last_abort_source()),
               static_cast<unsigned>(i2c_master_last_abort_addr()));

    char gps_trace[96] = { 0 };
    gps_pa1010d_get_event_trace(gps_trace, sizeof(gps_trace));
    rc::rc_log("  %s\n", gps_trace);

    shared_sensor_data_t snap = {};
    (void)seqlock_read(&g_sensorSeqlock, &snap);
    rc::rc_log("  G=%lu E=%lu RMC=%c GGA=%u sats=%u valid=%u time=%u\n",
           (unsigned long)snap.gps_read_count,
           (unsigned long)snap.gps_error_count,
           snap.gps_rmc_valid ? 'A' : 'V',
           snap.gps_gga_fix,
           snap.gps_satellites,
           snap.gps_valid ? 1U : 0U,
           snap.gps_time_valid ? 1U : 0U);
    if (snap.gps_time_valid) {
        rc::rc_log("  UTC %02u:%02u:%02uZ\n",
               static_cast<unsigned>(snap.gps_hour),
               static_cast<unsigned>(snap.gps_minute),
               static_cast<unsigned>(snap.gps_second));
    }

    const uint8_t* raw = nullptr;
    size_t raw_len = 0;
    if (gps_pa1010d_get_last_raw(&raw, &raw_len) && raw != nullptr && raw_len > 0) {
        char snippet[49];
        const size_t n = (raw_len < 48U) ? raw_len : 48U;
        for (size_t i = 0; i < n; i++) {
            const char c = static_cast<char>(raw[i]);
            snippet[i] = (c >= 32 && c < 127) ? c : '.';
        }
        snippet[n] = '\0';
        rc::rc_log("  raw[%u]: %s\n", static_cast<unsigned>(raw_len), snippet);
    }

    if (!inited) {
        return;
    }
    best_gps_fix_t best{};
    if (!core1_read_best_gps_fix(&best)) {
        best = {};
    }
    rc::rc_log("  Best fix=%u sats=%u hdop=%.1f\n",
           best.fix_type, best.satellites,
           static_cast<double>(best.hdop));
    rc::rc_log("  Lat=%.7f Lon=%.7f Alt=%.1fm\n",
           static_cast<double>(best.lat_1e7) / 1e7,
           static_cast<double>(best.lon_1e7) / 1e7,
           static_cast<double>(best.alt_msl_m));
}

// Bearing station → vehicle, degrees 0-360.
[[maybe_unused]]
static float bearing_deg(int32_t lat1_e7, int32_t lon1_e7,
                          int32_t lat2_e7, int32_t lon2_e7) {
    static constexpr float kDegToRad = 3.14159265F / 180.0F;
    // kRadToDeg: use the file-scope constant (no shadowing local) — see top of file.
    static constexpr float kScale    = 1e-7F;

    float lat1 = static_cast<float>(lat1_e7) * kScale * kDegToRad;
    float lat2 = static_cast<float>(lat2_e7) * kScale * kDegToRad;
    float dlon = static_cast<float>(lon2_e7 - lon1_e7) * kScale * kDegToRad;

    float y = sinf(dlon) * cosf(lat2);
    float x = cosf(lat1) * sinf(lat2) - sinf(lat1) * cosf(lat2) * cosf(dlon);
    float bearing = atan2f(y, x) * kRadToDeg;
    return fmodf(bearing + 360.0F, 360.0F);
}

void cmd_station_distance() {
    if constexpr (!job::kRadioModeRx) { return; }
    best_gps_fix_t best{};
    if (!g_gpsInitialized.load(std::memory_order_acquire) ||
        !core1_read_best_gps_fix(&best) ||
        best.fix_type < 2) {
        rc::rc_log("Distance: station GPS has no fix\n");
        return;
    }
    const RxTelemSnapshot* rx = AO_Telemetry_get_rx_state();
    if (!rx || !rx->valid) {
        rc::rc_log("Distance: no vehicle telemetry received\n");
        return;
    }
#ifndef ROCKETCHIP_HOST_TEST
    const RadioAoState* rs = AO_Radio_get_state();
    uint32_t age_ms = to_ms_since_boot(get_absolute_time()) - rs->last_rx_ms;
    if (age_ms > 5000) {
        rc::rc_log("Distance: telemetry stale (%lu ms)\n", static_cast<unsigned long>(age_ms));
        return;
    }
#endif
    if (rx->telem.lat_1e7 == 0 && rx->telem.lon_1e7 == 0) {
        rc::rc_log("Distance: no vehicle GPS\n");
        return;
    }

    float dist = haversine_m(best.lat_1e7, best.lon_1e7,
                             rx->telem.lat_1e7, rx->telem.lon_1e7);
    float brg = bearing_deg(best.lat_1e7, best.lon_1e7,
                            rx->telem.lat_1e7, rx->telem.lon_1e7);
    rc::rc_log("Distance: %.0f m  Bearing: %.0f deg\n",
           static_cast<double>(dist), static_cast<double>(brg));
}

// Station GPS position push to vehicle over LoRa
[[maybe_unused]]
static void cmd_station_gps_push() {
    shared_sensor_data_t snap = {};
    if (seqlock_read(&g_sensorSeqlock, &snap) &&
        snap.gps_valid && snap.gps_fix_type >= 3) {
        float lat = static_cast<float>(snap.gps_lat_1e7) * kGpsCountsToDegrees;
        float lon = static_cast<float>(snap.gps_lon_1e7) * kGpsCountsToDegrees;
        AO_Telemetry_send_command(kMavCmdSetHome, {.p5 = lat, .p6 = lon});
        rc::rc_log("GPS push: %.5f, %.5f\n",
               static_cast<double>(lat), static_cast<double>(lon));
    } else {
        rc::rc_log("No GPS 3D fix on station\n");
    }
}
