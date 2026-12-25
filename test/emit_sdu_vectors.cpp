// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Host-only test helper that emits live C++ Space Packet bytes from
// rc_sdu_codecs + prox_link_session + log_ccsds_codecs as JSON for Yamcs
// XTCE parity tests (Item 4 Step 4.4b / Phase 1 SEDS codegen) and optionally
// writes a Format 3 SPG1 binary page image for C++->Python round-trip tests.
// Never compiled into MCU firmware.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>

#include "logging/log_ccsds_codecs.h"
#include "logging/sensor_page_log.h"
#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/rc_sdu_codecs.h"

namespace {

void print_hex(std::span<const std::byte> data) {
    for (std::byte b : data) {
        std::printf("%02x", std::to_integer<unsigned>(b));
    }
}

void print_hex_u8(const uint8_t* data, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        std::printf("%02x", static_cast<unsigned>(data[i]));
    }
}

int emit_format3_pages(const char* out_path) {
    using namespace rc::log_ccsds;
    FILE* fp = std::fopen(out_path, "wb");
    if (fp == nullptr) {
        return 10;
    }

    LogSeqCounters seq{};
    std::array<uint8_t, kMaxLogPacketBytes> pkt{};

    // Page 0: LogSessionTm + LogBaroTm + LogMagTm + LogEventTm + LogStatusTm
    rc::spl::PageBuilder pb0;
    pb0.begin(1U, 0U, rc::spl::kPageFlagRecovery);

    LogSessionSdu sess{};
    sess.cuc_l2_coarse_s = 10U;
    sess.cuc_l2_fine = 0U;
    sess.sess_fw_git_hash = 0x0B92453AU;
    sess.sess_reset_reason = 0x00000001U;
    sess.sess_cuc_l1_tai_epoch_s = 2175814960U;
    sess.sess_board_id = 2U;
    sess.sess_profile_id = 1U;
    sess.sess_boot_flags = 0x03U;
    sess.sess_sensors_mask = 0x07U;
    sess.sess_accel_fs_sel = 3U;
    sess.sess_gyro_fs_sel = 3U;
    sess.sess_gyro_smplrt_div = 4U;
    sess.sess_gyro_config1 = 0x1FU;
    sess.sess_accel_smplrt_div1 = 0U;
    sess.sess_accel_smplrt_div2 = 4U;
    sess.sess_accel_config = 0x1FU;
    sess.sess_baro_hz = 32U;
    sess.sess_fused_hz_x10 = 125U;
    sess.sess_imu_odr_hz = 225U;
    sess.sess_log_flags = 0x01U;
    size_t n = encode_log_session_packet(pkt.data(), pkt.size(), seq, sess);
    if ((n == 0U) || !pb0.add(pkt.data(), static_cast<uint32_t>(n))) {
        std::fclose(fp);
        return 11;
    }

    LogBaroSdu baro{};
    baro.cuc_l2_coarse_s = 10U;
    baro.cuc_l2_fine = 32768U;
    baro.baro_pressure_pa = 101325.25F;
    baro.baro_temp_c = 22.5F;
    n = encode_log_baro_packet(pkt.data(), pkt.size(), seq, baro);
    if ((n == 0U) || !pb0.add(pkt.data(), static_cast<uint32_t>(n))) {
        std::fclose(fp);
        return 12;
    }

    LogMagSdu mag{};
    mag.cuc_l2_coarse_s = 10U;
    mag.cuc_l2_fine = 49152U;
    mag.mag_raw_x = 120;
    mag.mag_raw_y = -240;
    mag.mag_raw_z = 360;
    n = encode_log_mag_packet(pkt.data(), pkt.size(), seq, mag);
    if ((n == 0U) || !pb0.add(pkt.data(), static_cast<uint32_t>(n))) {
        std::fclose(fp);
        return 13;
    }

    LogEventSdu ev{};
    ev.cuc_l2_coarse_s = 11U;
    ev.cuc_l2_fine = 0U;
    ev.event_id = LogEventId::kTriggerFired;
    ev.event_d0 = 1U;
    ev.event_d1 = 2U;
    ev.event_d2 = 3U;
    ev.event_d3 = 4U;
    n = encode_log_event_packet(pkt.data(), pkt.size(), seq, ev);
    if ((n == 0U) || !pb0.add(pkt.data(), static_cast<uint32_t>(n))) {
        std::fclose(fp);
        return 14;
    }

    LogStatusSdu st{};
    st.cuc_l2_coarse_s = 11U;
    st.cuc_l2_fine = 16384U;
    st.status_i2c_errors = 1U;
    st.status_dropped_records = 0U;
    st.status_imu_gaps = 2U;
    st.status_accel_overrange = 0U;
    st.status_gyro_overrange = 0U;
    st.status_i2c_recoveries = 1U;
    st.status_imu_reinits = 0U;
    st.status_baro_rejects = 0U;
    st.status_baro_settle = 1U;
    st.status_imu_temp_raw = 1000;
    st.status_mcu_temp_c10 = 315;
    st.status_flash_prog_max_us = 1250U;
    st.status_core0_wcet_max_us = 3400U;
    st.status_fault_mask = 0x01U;
    st.status_logger_state = 2U;
    n = encode_log_status_packet(pkt.data(), pkt.size(), seq, st);
    if ((n == 0U) || !pb0.add(pkt.data(), static_cast<uint32_t>(n))) {
        std::fclose(fp);
        return 15;
    }
    const uint8_t* p0 = pb0.finalize();
    if (std::fwrite(p0, 1U, rc::spl::kPageBytes, fp) != rc::spl::kPageBytes) {
        std::fclose(fp);
        return 16;
    }

    // Page 1: LogImuBatchTm (3 samples) + LogDiagTier2Tm
    rc::spl::PageBuilder pb1;
    pb1.begin(1U, 1U);
    ImuBatchAccumulator acc;
    acc.reset(4444U);
    (void)acc.push(11500000ULL, 100U, {1U, 100, -200, 2048, 10, -20, 30}, 0U);
    (void)acc.push(11504444ULL, 101U, {1U, 110, -210, 2050, 11, -21, 31}, 0U);
    (void)acc.push(11508888ULL, 102U, {1U, 120, -220, 2052, 12, -22, 32}, 0x04U);
    LogImuBatchSdu batch{};
    if (!acc.take(&batch)) {
        std::fclose(fp);
        return 17;
    }
    n = encode_log_imu_batch_packet(pkt.data(), pkt.size(), seq, batch);
    if ((n == 0U) || !pb1.add(pkt.data(), static_cast<uint32_t>(n))) {
        std::fclose(fp);
        return 18;
    }

    LogDiagTier2Sdu t2{};
    t2.cuc_l2_coarse_s = 12U;
    t2.cuc_l2_fine = 0U;
    t2.t2_mahony_qw = 32767;
    t2.t2_gyro_bias_x = 0.001F;
    t2.t2_gyro_bias_y = -0.002F;
    t2.t2_gyro_bias_z = 0.003F;
    t2.t2_zupt_still_flags = 0x0003U;
    t2.t2_conf_state = 2U;
    t2.t2_last_snr_c4 = 36;
    t2.t2_eskf_mahony_div_cdeg = 45U;
    t2.t2_last_rssi_dbm = -62;
    t2.t2_raw_accel_z = 9.81F;
    t2.t2_cal_accel_z = 9.80665F;
    n = encode_log_diag_tier2_packet(pkt.data(), pkt.size(), seq, t2);
    if ((n == 0U) || !pb1.add(pkt.data(), static_cast<uint32_t>(n))) {
        std::fclose(fp);
        return 19;
    }
    const uint8_t* p1 = pb1.finalize();
    if (std::fwrite(p1, 1U, rc::spl::kPageBytes, fp) != rc::spl::kPageBytes) {
        std::fclose(fp);
        return 20;
    }

    // Page 2: Torn page (invalid CRC at end of session) to verify torn-page isolation
    std::array<uint8_t, rc::spl::kPageBytes> torn{};
    std::memcpy(torn.data(), p1, rc::spl::kPageBytes);
    torn[20] ^= 0x5AU;
    if (std::fwrite(torn.data(), 1U, rc::spl::kPageBytes, fp) != rc::spl::kPageBytes) {
        std::fclose(fp);
        return 21;
    }

    std::fclose(fp);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if ((argc == 3) && (std::strcmp(argv[1], "--emit-format3-pages") == 0)) {
        return emit_format3_pages(argv[2]);
    }

    using namespace rc::starcom_adapt;
    using namespace rc::log_ccsds;
    static ProxLinkSession veh{};
    static ProxLinkSession stn{};
    pump_init(veh, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    pump_init(stn, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});

    std::array<std::byte, 256> pkt{};
    std::array<uint8_t, 256> lpkt{};
    LogSeqCounters log_seq{};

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
        "\"diag_rx_crc_errors\": 1}},\n");

    // 7. APID 0x010 LogSessionTm
    LogSessionSdu sess{};
    sess.cuc_l2_coarse_s = 100U;
    sess.cuc_l2_fine = 16384U;
    sess.sess_fw_git_hash = 0x12345678U;
    sess.sess_reset_reason = 0x00010002U;
    sess.sess_cuc_l1_tai_epoch_s = 2175814960U;
    sess.sess_board_id = 1U;
    sess.sess_profile_id = 2U;
    sess.sess_boot_flags = 5U;
    sess.sess_sensors_mask = 0x1FU;
    sess.sess_accel_fs_sel = 3U;
    sess.sess_gyro_fs_sel = 3U;
    sess.sess_gyro_smplrt_div = 4U;
    sess.sess_gyro_config1 = 0x1FU;
    sess.sess_accel_smplrt_div1 = 0U;
    sess.sess_accel_smplrt_div2 = 4U;
    sess.sess_accel_config = 0x1FU;
    sess.sess_reserved = 0U;
    sess.sess_baro_hz = 32U;
    sess.sess_fused_hz_x10 = 125U;
    sess.sess_imu_odr_hz = 225U;
    sess.sess_log_flags = 3U;
    size_t ln = encode_log_session_packet(lpkt.data(), lpkt.size(), log_seq, sess);
    if (ln == 0U) {
        return 7;
    }
    std::printf("    {\"name\": \"log_session_tm\", \"container\": \"LogSessionTm\", \"hex\": \"");
    print_hex_u8(lpkt.data(), ln);
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 16, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 37, \"cuc_l2_coarse_s\": 100, \"cuc_l2_fine\": 16384, "
        "\"sess_fw_git_hash\": 305419896, \"sess_reset_reason\": 65538, "
        "\"sess_cuc_l1_tai_epoch_s\": 2175814960, \"sess_board_id\": 1, "
        "\"sess_profile_id\": 2, \"sess_boot_flags\": 5, \"sess_sensors_mask\": 31, "
        "\"sess_accel_fs_sel\": 3, \"sess_gyro_fs_sel\": 3, \"sess_gyro_smplrt_div\": 4, "
        "\"sess_gyro_config1\": 31, \"sess_accel_smplrt_div1\": 0, "
        "\"sess_accel_smplrt_div2\": 4, \"sess_accel_config\": 31, \"sess_reserved\": 0, "
        "\"sess_baro_hz\": 32, \"sess_fused_hz_x10\": 125, \"sess_imu_odr_hz\": 225, "
        "\"sess_log_flags\": 3}},\n");

    // 8. APID 0x011 LogImuBatchTm (2 samples)
    LogImuBatchSdu batch{};
    batch.cuc_l2_coarse_s = 101U;
    batch.cuc_l2_fine = 32768U;
    batch.imu_first_sample_seq = 500U;
    batch.imu_period_us = 4444U;
    batch.imu_sample_count = 2U;
    batch.imu_quality = 0x05U;
    batch.imu_samples[0] = {1U, -100, 200, 2048, -10, 20, -30};
    batch.imu_samples[1] = {2U, -110, 210, 2050, -11, 21, -31};
    ln = encode_log_imu_batch_packet(lpkt.data(), lpkt.size(), log_seq, batch);
    if (ln == 0U) {
        return 8;
    }
    std::printf("    {\"name\": \"log_imu_batch_tm\", \"container\": \"LogImuBatchTm\", \"hex\": \"");
    print_hex_u8(lpkt.data(), ln);
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 17, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 37, \"cuc_l2_coarse_s\": 101, \"cuc_l2_fine\": 32768, "
        "\"imu_first_sample_seq\": 500, \"imu_period_us\": 4444, "
        "\"imu_sample_count\": 2, \"imu_quality\": 5, "
        "\"imu_samples\": ["
        "{\"delta_ticks\": 1, \"ax\": -100, \"ay\": 200, \"az\": 2048, \"gx\": -10, \"gy\": 20, \"gz\": -30},"
        "{\"delta_ticks\": 2, \"ax\": -110, \"ay\": 210, \"az\": 2050, \"gx\": -11, \"gy\": 21, \"gz\": -31}"
        "]}},\n");

    // 9. APID 0x012 LogBaroTm
    LogBaroSdu baro{};
    baro.cuc_l2_coarse_s = 102U;
    baro.cuc_l2_fine = 0U;
    baro.baro_pressure_pa = 101325.5F;
    baro.baro_temp_c = 23.25F;
    ln = encode_log_baro_packet(lpkt.data(), lpkt.size(), log_seq, baro);
    if (ln == 0U) {
        return 9;
    }
    std::printf("    {\"name\": \"log_baro_tm\", \"container\": \"LogBaroTm\", \"hex\": \"");
    print_hex_u8(lpkt.data(), ln);
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 18, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 13, \"cuc_l2_coarse_s\": 102, \"cuc_l2_fine\": 0, "
        "\"baro_pressure_pa\": 101325.5, \"baro_temp_c\": 23.25}},\n");

    // 10. APID 0x013 LogMagTm
    LogMagSdu mag{};
    mag.cuc_l2_coarse_s = 103U;
    mag.cuc_l2_fine = 49152U;
    mag.mag_raw_x = -321;
    mag.mag_raw_y = 654;
    mag.mag_raw_z = -987;
    ln = encode_log_mag_packet(lpkt.data(), lpkt.size(), log_seq, mag);
    if (ln == 0U) {
        return 10;
    }
    std::printf("    {\"name\": \"log_mag_tm\", \"container\": \"LogMagTm\", \"hex\": \"");
    print_hex_u8(lpkt.data(), ln);
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 19, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 11, \"cuc_l2_coarse_s\": 103, \"cuc_l2_fine\": 49152, "
        "\"mag_raw_x\": -321, \"mag_raw_y\": 654, \"mag_raw_z\": -987}},\n");

    // 11. APID 0x014 LogStatusTm
    LogStatusSdu st{};
    st.cuc_l2_coarse_s = 104U;
    st.cuc_l2_fine = 0U;
    st.status_i2c_errors = 3U;
    st.status_dropped_records = 4U;
    st.status_imu_gaps = 5U;
    st.status_accel_overrange = 6U;
    st.status_gyro_overrange = 7U;
    st.status_i2c_recoveries = 8U;
    st.status_imu_reinits = 9U;
    st.status_baro_rejects = 10U;
    st.status_baro_settle = 11U;
    st.status_imu_temp_raw = -1234;
    st.status_mcu_temp_c10 = 285;
    st.status_flash_prog_max_us = 1850U;
    st.status_core0_wcet_max_us = 4120U;
    st.status_fault_mask = 0x55U;
    st.status_logger_state = 2U;
    ln = encode_log_status_packet(lpkt.data(), lpkt.size(), log_seq, st);
    if (ln == 0U) {
        return 11;
    }
    std::printf("    {\"name\": \"log_status_tm\", \"container\": \"LogStatusTm\", \"hex\": \"");
    print_hex_u8(lpkt.data(), ln);
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 20, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 43, \"cuc_l2_coarse_s\": 104, \"cuc_l2_fine\": 0, "
        "\"status_i2c_errors\": 3, \"status_dropped_records\": 4, "
        "\"status_imu_gaps\": 5, \"status_accel_overrange\": 6, "
        "\"status_gyro_overrange\": 7, \"status_i2c_recoveries\": 8, "
        "\"status_imu_reinits\": 9, \"status_baro_rejects\": 10, "
        "\"status_baro_settle\": 11, \"status_imu_temp_raw\": -1234, "
        "\"status_mcu_temp_c10\": 285, \"status_flash_prog_max_us\": 1850, "
        "\"status_core0_wcet_max_us\": 4120, \"status_fault_mask\": 85, "
        "\"status_logger_state\": 2}},\n");

    // 12. APID 0x015 LogEventTm
    LogEventSdu ev{};
    ev.cuc_l2_coarse_s = 105U;
    ev.cuc_l2_fine = 8192U;
    ev.event_id = LogEventId::kOpeningShock;
    ev.event_d0 = 10U;
    ev.event_d1 = 20U;
    ev.event_d2 = 30U;
    ev.event_d3 = 40U;
    ln = encode_log_event_packet(lpkt.data(), lpkt.size(), log_seq, ev);
    if (ln == 0U) {
        return 12;
    }
    std::printf("    {\"name\": \"log_event_tm\", \"container\": \"LogEventTm\", \"hex\": \"");
    print_hex_u8(lpkt.data(), ln);
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 21, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 10, \"cuc_l2_coarse_s\": 105, \"cuc_l2_fine\": 8192, "
        "\"event_id\": \"OPENING_SHOCK\", \"event_d0\": 10, \"event_d1\": 20, "
        "\"event_d2\": 30, \"event_d3\": 40}},\n");

    // 13. APID 0x016 LogDiagTier2Tm
    LogDiagTier2Sdu t2{};
    t2.cuc_l2_coarse_s = 106U;
    t2.cuc_l2_fine = 0U;
    t2.t2_mahony_qw = 32767;
    t2.t2_mahony_qx = -100;
    t2.t2_mahony_qy = 200;
    t2.t2_mahony_qz = -300;
    t2.t2_gyro_bias_x = 0.01F;
    t2.t2_gyro_bias_y = -0.02F;
    t2.t2_gyro_bias_z = 0.03F;
    t2.t2_zupt_still_flags = 0x1234U;
    t2.t2_conf_state = 2U;
    t2.t2_last_snr_c4 = -12;
    t2.t2_eskf_mahony_div_cdeg = 123U;
    t2.t2_last_rssi_dbm = -75;
    t2.t2_raw_accel_x = 0.5F;
    t2.t2_raw_accel_y = -1.5F;
    t2.t2_raw_accel_z = 9.75F;
    t2.t2_cal_accel_x = 0.25F;
    t2.t2_cal_accel_y = -1.25F;
    t2.t2_cal_accel_z = 9.8125F;
    ln = encode_log_diag_tier2_packet(lpkt.data(), lpkt.size(), log_seq, t2);
    if (ln == 0U) {
        return 13;
    }
    std::printf("    {\"name\": \"log_diag_tier2_tm\", \"container\": \"LogDiagTier2Tm\", \"hex\": \"");
    print_hex_u8(lpkt.data(), ln);
    std::printf(
        "\", \"expected\": {"
        "\"ccsds_version\": 0, \"ccsds_type\": 0, \"ccsds_sec_hdr_flag\": 1, "
        "\"ccsds_apid\": 22, \"ccsds_seq_flags\": 3, \"ccsds_seq_count\": 0, "
        "\"ccsds_data_len\": 57, \"cuc_l2_coarse_s\": 106, \"cuc_l2_fine\": 0, "
        "\"t2_mahony_qw\": 32767, \"t2_mahony_qx\": -100, \"t2_mahony_qy\": 200, "
        "\"t2_mahony_qz\": -300, \"t2_gyro_bias_x\": 0.01, \"t2_gyro_bias_y\": -0.02, "
        "\"t2_gyro_bias_z\": 0.03, \"t2_zupt_still_flags\": 4660, \"t2_conf_state\": 2, "
        "\"t2_last_snr_c4\": -12, \"t2_eskf_mahony_div_cdeg\": 123, "
        "\"t2_last_rssi_dbm\": -75, \"t2_raw_accel_x\": 0.5, \"t2_raw_accel_y\": -1.5, "
        "\"t2_raw_accel_z\": 9.75, \"t2_cal_accel_x\": 0.25, \"t2_cal_accel_y\": -1.25, "
        "\"t2_cal_accel_z\": 9.8125}}\n");

    std::printf("  ]\n}\n");
    return 0;
}
