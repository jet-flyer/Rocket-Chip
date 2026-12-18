// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host-only test helper that emits live C++ Space Packet bytes from
// rc_sdu_codecs + prox_link_session as JSON for Yamcs XTCE parity tests
// (Item 4 Step 4.4b / C-D1). Never compiled into MCU firmware.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/rc_sdu_codecs.h"

namespace {

void print_hex(std::span<const std::byte> data) {
    for (std::byte b : data) {
        std::printf("%02x", std::to_integer<unsigned>(b));
    }
}

}  // namespace

int main() {
    using namespace rc::starcom_adapt;
    static ProxLinkSession veh{};
    static ProxLinkSession stn{};
    pump_init(veh, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_init(stn, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});

    std::array<std::byte, 128> pkt{};

    // 1. APID 0x001 NavTm (TM, sec_hdr=1, correlated CUC L1 TAI)
    rc::TelemetryState nav{};
    nav.q_w = 0x7FFF;
    nav.q_x = -0x1234;
    nav.q_y = 0x0055;
    nav.q_z = -1;
    nav.lat_1e7 = 301725466;
    nav.lon_1e7 = -978601816;
    nav.alt_mm = 231900;
    nav.vel_n_cms = 100;
    nav.vel_e_cms = -250;
    nav.vel_d_cms = 12;
    nav.baro_alt_mm = 350;
    nav.baro_vvel_cms = -33;
    nav.gps_speed_cms = 1234;
    nav.gps_fix_sats = 0x3C;
    nav.flight_state = 2;
    nav.health = 0xAB;
    nav.temperature_c = -10;
    nav.battery_mv = 3700;
    nav.met_ms = 12500U;
    nav.flags = static_cast<uint8_t>(
        rc::kFlagsZuptActive | rc::kFlagsMetMission | rc::kFlagsUtcValid);
    nav.utc_year = 26;
    nav.utc_month = 12;
    nav.utc_day = 13;
    nav.utc_hour = 1;
    nav.utc_minute = 2;
    nav.utc_second = 3;

    const auto nav_n = pump_pack_nav_packet(veh, pkt, nav);
    if (!nav_n.has_value()) {
        return 1;
    }

    std::printf("{\n  \"vectors\": [\n");

    std::printf("    {\"name\": \"nav_tm\", \"container\": \"NavTm\", \"hex\": \"");
    print_hex(std::span<const std::byte>(pkt.data(), *nav_n));
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 1, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 50, "
        "\"cuc_l2_coarse_s\": 12, \"cuc_l2_fine\": 32768, "
        "\"q_w\": 32767, \"q_x\": -4660, \"q_y\": 85, \"q_z\": -1, "
        "\"lat_1e7\": 301725466, \"lon_1e7\": -978601816, \"alt_mm\": 231900, "
        "\"vel_n_cms\": 100, \"vel_e_cms\": -250, \"vel_d_cms\": 12, "
        "\"baro_alt_mm\": 350, \"baro_vvel_cms\": -33, \"gps_speed_cms\": 1234, "
        "\"gps_fix_sats\": 60, \"flight_state\": 2, \"health\": 171, "
        "\"temperature_c\": -10, \"battery_mv\": 3700, \"flags\": 7, "
        "\"cuc_l1_tai_s\": 2175814960}},\n");

    // 2. APID 0x003 CmdTc (TC, sec_hdr=0)
    const rc::CmdSduFields cmd{400U, 7U, {1.0F, 2.0F, 3.0F, -4.5F, 1000000.0F}};
    const auto cmd_n = pump_pack_cmd_packet(stn, pkt, cmd);
    if (!cmd_n.has_value()) {
        return 2;
    }
    std::printf("    {\"name\": \"cmd_tc\", \"container\": \"CmdTcInspect\", \"hex\": \"");
    print_hex(std::span<const std::byte>(pkt.data(), *cmd_n));
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 1, \"ccsds_sec_hdr_flag\": 0, "
        "\"ccsds_apid\": 3, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 23, "
        "\"tc_cmd_id\": 400, \"tc_cmd_seq\": 7, \"tc_reserved\": 0, "
        "\"tc_p1\": 1.0, \"tc_p2\": 2.0, \"tc_p3\": 3.0, \"tc_p4\": -4.5, \"tc_p5\": 1000000.0}},\n");

    // 3. APID 0x006 CmdAckNone (TM, sec_hdr=0, kNone)
    rc::ccsds::CommandAckPayload ack_none{};
    ack_none.cmd_seq = 3U;
    ack_none.cmd_id = 400U;
    ack_none.result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied);
    ack_none.reserved = 2U;
    ack_none.payload_kind = rc::ccsds::AckPayloadKind::kNone;
    const auto ack0_n = pump_pack_ack_packet(veh, pkt, ack_none);
    if (!ack0_n.has_value()) {
        return 3;
    }
    std::printf("    {\"name\": \"ack_none\", \"container\": \"CmdAckNone\", \"hex\": \"");
    print_hex(std::span<const std::byte>(pkt.data(), *ack0_n));
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 0, "
        "\"ccsds_apid\": 6, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 5, "
        "\"ack_cmd_seq\": 3, \"ack_cmd_id\": 400, \"ack_result\": \"DENIED\", "
        "\"ack_reject_reason\": 2, \"ack_payload_kind\": \"NONE\"}},\n");

    // 4. APID 0x006 CmdAckRadioConfig (TM, sec_hdr=0, kRadioConfig)
    rc::ccsds::CommandAckPayload ack_cfg{};
    ack_cfg.cmd_seq = 9U;
    ack_cfg.cmd_id = 31012U;
    ack_cfg.result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
    ack_cfg.payload_kind = rc::ccsds::AckPayloadKind::kRadioConfig;
    ack_cfg.radio_cfg = {250U, 10U, 7U, 5U, 2U};
    const auto ack1_n = pump_pack_ack_packet(veh, pkt, ack_cfg);
    if (!ack1_n.has_value()) {
        return 4;
    }
    std::printf("    {\"name\": \"ack_radio_config\", \"container\": \"CmdAckRadioConfig\", \"hex\": \"");
    print_hex(std::span<const std::byte>(pkt.data(), *ack1_n));
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 0, "
        "\"ccsds_apid\": 6, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 1, "
        "\"ccsds_data_len\": 11, "
        "\"ack_cmd_seq\": 9, \"ack_cmd_id\": 31012, \"ack_result\": \"ACCEPTED\", "
        "\"ack_reject_reason\": 0, \"ack_payload_kind\": \"RADIO_CONFIG\", "
        "\"ack_bw_khz\": 250, \"ack_nav_hz\": 10, \"ack_sf\": 7, \"ack_cr\": 5, \"ack_power_dbm\": 2}},\n");

    // 5. APID 0x006 CmdAckTMinus (TM, sec_hdr=0, kTMinusEcho)
    rc::ccsds::CommandAckPayload ack_tm{};
    ack_tm.cmd_seq = 12U;
    ack_tm.cmd_id = 31013U;
    ack_tm.result = static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted);
    ack_tm.payload_kind = rc::ccsds::AckPayloadKind::kTMinusEcho;
    ack_tm.tminus = {43500U, 43200U};
    const auto ack2_n = pump_pack_ack_packet(veh, pkt, ack_tm);
    if (!ack2_n.has_value()) {
        return 5;
    }
    std::printf("    {\"name\": \"ack_tminus\", \"container\": \"CmdAckTMinus\", \"hex\": \"");
    print_hex(std::span<const std::byte>(pkt.data(), *ack2_n));
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 0, "
        "\"ccsds_apid\": 6, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 2, "
        "\"ccsds_data_len\": 13, "
        "\"ack_cmd_seq\": 12, \"ack_cmd_id\": 31013, \"ack_result\": \"ACCEPTED\", "
        "\"ack_reject_reason\": 0, \"ack_payload_kind\": \"TMINUS_ECHO\", "
        "\"ack_tminus_accepted_sod\": 43500, \"ack_tminus_vehicle_now_sod\": 43200}},\n");

    // 6. APID 0x002 DiagTm (TM, sec_hdr=1, 37 B SDU -> 43 B total)
    rc::DiagTmFields diag{};
    diag.met_ms = 25000U;
    diag.flags = static_cast<uint8_t>(
        rc::kDiagFlagFskActive | rc::kDiagFlagTaiCorrelated |
        rc::kDiagFlagTimeDistSynced | rc::kDiagFlagTxTagValid |
        rc::kDiagFlagRxTagValid);
    diag.tx_rate_idx = 5U;
    diag.rx_rate_idx = 4U;
    diag.last_tx_fsn = 17U;
    diag.last_rx_fsn = 9U;
    diag.last_rssi_dbm = -58;
    diag.last_fei_hz = -2136;
    diag.tx_tag_coarse_s = 2176243250U;
    diag.tx_tag_fine = 0x4000U;
    diag.rx_tag_coarse_s = 2176243249U;
    diag.rx_tag_fine = 0xC000U;
    diag.corr_err_us = -142;
    diag.time_dist_rx_count = 3U;
    diag.rx_crc_errors = 1U;
    const auto diag_n = pump_pack_diag_packet(veh, pkt, diag);
    if (!diag_n.has_value()) {
        return 6;
    }
    std::printf("    {\"name\": \"diag_tm\", \"container\": \"DiagTm\", \"hex\": \"");
    print_hex(std::span<const std::byte>(pkt.data(), *diag_n));
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 2, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 36, "
        "\"cuc_l2_coarse_s\": 25, \"cuc_l2_fine\": 0, "
        "\"diag_flags\": 31, \"diag_tx_rate_idx\": 5, \"diag_rx_rate_idx\": 4, "
        "\"diag_last_tx_fsn\": 17, \"diag_last_rx_fsn\": 9, "
        "\"diag_last_rssi_dbm\": -58, \"diag_last_fei_hz\": -2136, "
        "\"diag_tx_tag_coarse_s\": 2176243250, \"diag_tx_tag_fine\": 16384, "
        "\"diag_rx_tag_coarse_s\": 2176243249, \"diag_rx_tag_fine\": 49152, "
        "\"diag_corr_err_us\": -142, \"diag_time_dist_rx_count\": 3, "
        "\"diag_rx_crc_errors\": 1}}\n");

    std::printf("  ]\n}\n");
    return 0;
}
