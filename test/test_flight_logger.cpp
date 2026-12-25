// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Host tests for Phase 2 FlightLogger (STARS HSM), NorFlashLogStore (vtable-free
// SD-ready seam with O(1) random-access read_session), and end-to-end Format 3
// CCSDS flight-log lifecycle.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "logging/flight_logger.h"
#include "logging/log_ccsds_codecs.h"
#include "logging/log_store.h"
#include "logging/sensor_page_log.h"

namespace {

using rc::log_ccsds::ImuRawSample;
using rc::log_ccsds::LogBaroSdu;
using rc::log_ccsds::LogDiagTier2Sdu;
using rc::log_ccsds::LogEventId;
using rc::log_ccsds::LogEventSdu;
using rc::log_ccsds::LogImuBatchSdu;
using rc::log_ccsds::LogMagSdu;
using rc::log_ccsds::LogSessionSdu;
using rc::log_ccsds::LogStatusSdu;
using rc::log_ccsds::PagePacketIter;
using rc::log_store::LogFullPolicy;
using rc::log_store::MemoryFlashBackend;
using rc::log_store::NorFlashLogStore;
using rc::log_store::SessionSpan;
using rc::logging::FlightLogger;
using rc::logging::FlightLoggerConfig;
using rc::logging::PendingPage;

// Flush all staged pages from FlightLogger into NorFlashLogStore (simulates QV idle loop).
template <typename Store>
uint32_t drain_idle_pages(FlightLogger& logger, Store& store) {
    uint32_t written = 0U;
    while (const PendingPage* p = logger.peek_pending_page()) {
        const bool ok = store.append_page(p->bytes.data());
        logger.pop_pending_page(ok, store.free_pages());
        if (ok) {
            ++written;
        }
    }
    return written;
}

// Execute non-blocking Idle-only sector erase via store.
template <typename Store>
bool run_idle_erase(FlightLogger& logger, Store& store) {
    if (!logger.erase_pending()) {
        return false;
    }
    for (uint32_t s = 0U; s < store.total_sectors(); ++s) {
        if (!store.erase_sector_step(s)) {
            return false;
        }
    }
    logger.on_erase_complete(store.free_pages());
    return true;
}

}  // namespace

// ============================================================================
// 1. Exhaustive STARS FlightLogger HSM Invariant & Transition Matrix Tests
// ============================================================================

TEST(FlightLoggerHsm, EraseOnlyPermittedInIdle) {
    MemoryFlashBackend<64U> backend;
    NorFlashLogStore<MemoryFlashBackend<64U>> store(backend);
    store.scan();

    FlightLogger logger;
    FlightLoggerConfig cfg{};
    logger.init(cfg, store.free_pages(), store.last_session_id());

    // Idle permits erase
    EXPECT_EQ(logger.state(), LOGGER_HSM_IDLE);
    EXPECT_EQ(logger.on_erase_request(), LOGGER_HSM_IDLE);
    EXPECT_TRUE(logger.erase_pending());
    ASSERT_TRUE(run_idle_erase(logger, store));
    EXPECT_FALSE(logger.erase_pending());

    // Armed refuses erase
    ASSERT_EQ(logger.on_arm(1000ULL), LOGGER_HSM_ARMED);
    EXPECT_EQ(logger.on_erase_request(), LOGGER_HSM_ARMED);
    EXPECT_FALSE(logger.erase_pending());

    // Logging refuses erase
    ASSERT_EQ(logger.on_trigger(2000ULL, 2U), LOGGER_HSM_LOGGING);
    EXPECT_EQ(logger.on_erase_request(), LOGGER_HSM_LOGGING);
    EXPECT_FALSE(logger.erase_pending());

    // Stopped refuses erase until reset to Idle
    ASSERT_EQ(logger.on_stop_request(3000ULL), LOGGER_HSM_STOPPED);
    EXPECT_EQ(logger.on_erase_request(), LOGGER_HSM_STOPPED);
    EXPECT_FALSE(logger.erase_pending());

    // Return to Idle, drain pending pages, then erase is permitted again
    ASSERT_EQ(logger.on_reset_idle(), LOGGER_HSM_IDLE);
    (void)drain_idle_pages(logger, store);
    EXPECT_EQ(logger.on_erase_request(), LOGGER_HSM_IDLE);
    EXPECT_TRUE(logger.erase_pending());
}

TEST(FlightLoggerHsm, ArmedZeroFlashWritesAndDisarmDiscardsPretrigger) {
    MemoryFlashBackend<64U> backend;
    NorFlashLogStore<MemoryFlashBackend<64U>> store(backend);
    store.scan();

    FlightLogger logger;
    FlightLoggerConfig cfg{};
    logger.init(cfg, store.free_pages(), store.last_session_id());

    ASSERT_EQ(logger.on_arm(1000ULL), LOGGER_HSM_ARMED);
    // Feed 50 IMU samples (below 3g accel trigger threshold) + baro + mag
    for (uint16_t i = 0U; i < 50U; ++i) {
        logger.ingest_imu_sample(1000ULL + (static_cast<uint64_t>(i) * 4444ULL), i,
                                 {1U, 0, 0, 2048, 0, 0, 0});
    }
    logger.ingest_baro({1U, 0U, 101325.0F, 22.0F});
    EXPECT_EQ(logger.state(), LOGGER_HSM_ARMED);
    EXPECT_FALSE(logger.has_pending_page());
    EXPECT_EQ(backend.program_count(), 0U);

    // Disarm discards pre-trigger and returns to Idle with zero flash writes
    EXPECT_EQ(logger.on_disarm(500000ULL), LOGGER_HSM_IDLE);
    EXPECT_FALSE(logger.has_pending_page());
    EXPECT_EQ(backend.program_count(), 0U);
}

TEST(FlightLoggerHsm, StickyFullRefusesArmAndRequiresResetIdle) {
    MemoryFlashBackend<16U> backend;
    NorFlashLogStore<MemoryFlashBackend<16U>> store(backend);
    store.scan();

    FlightLogger logger;
    FlightLoggerConfig cfg{};
    // Start with 0 free pages
    logger.init(cfg, 0U, 3U);

    EXPECT_EQ(logger.on_arm(1000ULL), LOGGER_HSM_FULL);
    EXPECT_EQ(logger.on_trigger(2000ULL, 1U), LOGGER_HSM_FULL);
    EXPECT_EQ(logger.on_manual_start(3000ULL), LOGGER_HSM_FULL);
    EXPECT_EQ(logger.on_erase_request(), LOGGER_HSM_FULL);
    EXPECT_FALSE(logger.erase_pending());

    // Only explicit reset_idle leaves Full
    EXPECT_EQ(logger.on_reset_idle(), LOGGER_HSM_IDLE);
    EXPECT_EQ(logger.on_erase_request(), LOGGER_HSM_IDLE);
    EXPECT_TRUE(logger.erase_pending());
}

// ============================================================================
// 2. NorFlashLogStore: Boot Scan, Torn-Page Isolation, O(1) Random-Access Read
// ============================================================================

TEST(NorFlashLogStoreTest, MultiSessionScanTornIsolationAndRandomAccessRead) {
    MemoryFlashBackend<64U> backend;
    NorFlashLogStore<MemoryFlashBackend<64U>> store(backend);
    store.scan();
    EXPECT_EQ(store.free_pages(), 64U);
    EXPECT_EQ(store.last_session_id(), 0U);

    // Append 3 pages of session 1
    for (uint32_t seq = 0U; seq < 3U; ++seq) {
        rc::spl::PageBuilder pb;
        pb.begin(1U, seq);
        std::array<uint8_t, 12> dummy{};
        dummy.fill(static_cast<uint8_t>(0x10U + seq));
        ASSERT_TRUE(pb.add(dummy.data(), static_cast<uint32_t>(dummy.size())));
        ASSERT_TRUE(store.append_page(pb.finalize()));
    }

    // Inject torn page at index 3 (simulates power loss mid-program of session 1)
    backend.inject_torn_page(3U, 42U);

    // Rescan after reboot: cursor advances past torn page (endPage=4), lastSession=1
    store.scan();
    const auto st1 = store.stats();
    EXPECT_EQ(st1.used_pages, 4U);
    EXPECT_EQ(st1.free_pages, 60U);
    EXPECT_EQ(st1.torn_pages, 1U);
    EXPECT_EQ(st1.session_count, 1U);
    EXPECT_EQ(st1.last_session_id, 1U);

    // Append 2 pages of session 2 starting at page 4
    for (uint32_t seq = 0U; seq < 2U; ++seq) {
        rc::spl::PageBuilder pb;
        pb.begin(2U, seq, rc::spl::kPageFlagRecovery);
        std::array<uint8_t, 10> dummy{};
        dummy.fill(static_cast<uint8_t>(0xA0U + seq));
        ASSERT_TRUE(pb.add(dummy.data(), static_cast<uint32_t>(dummy.size())));
        ASSERT_TRUE(store.append_page(pb.finalize()));
    }

    SessionSpan s1{};
    SessionSpan s2{};
    ASSERT_TRUE(store.find_session(1U, &s1));
    ASSERT_TRUE(store.find_session(2U, &s2));
    EXPECT_EQ(s1.start_page, 0U);
    EXPECT_EQ(s1.page_count, 3U);
    EXPECT_EQ(s1.total_bytes, 3U * 256U);
    EXPECT_FALSE(s1.has_recovery_flag);

    EXPECT_EQ(s2.start_page, 4U);
    EXPECT_EQ(s2.page_count, 2U);
    EXPECT_EQ(s2.total_bytes, 2U * 256U);
    EXPECT_TRUE(s2.has_recovery_flag);

    // O(1) random-access read across page boundary (offset 200, len 150 -> spans pages 0 & 1 of s2)
    std::array<uint8_t, 150> slice{};
    ASSERT_EQ(store.read_session(2U, 200U, slice.data(), slice.size()), 150U);
    // Compare byte-for-byte with raw backend memory at page 4 offset 200
    EXPECT_EQ(std::memcmp(slice.data(), backend.raw_data() + (4U * 256U) + 200U, 150U), 0);

    // Read past EOF clamps cleanly; read at/beyond EOF returns 0
    std::array<uint8_t, 100> tail{};
    EXPECT_EQ(store.read_session(2U, 500U, tail.data(), tail.size()), 12U);
    EXPECT_EQ(store.read_session(2U, 512U, tail.data(), tail.size()), 0U);
    EXPECT_EQ(store.read_session(99U, 0U, tail.data(), tail.size()), 0U);

    // Full erase resets all pages and sessions
    ASSERT_TRUE(store.erase_all());
    EXPECT_EQ(store.free_pages(), 64U);
    EXPECT_EQ(store.stats().session_count, 0U);
}

// ============================================================================
// 3. End-to-End Flight Lifecycle: Pre-trigger -> AccelTrigger -> Logging ->
//    Post-Landing Window -> Stopped -> Verify Decoded Format 3 Packets
// ============================================================================

TEST(FlightLoggerEndToEnd, AccelTriggerPretriggerPostLandingAndTier2Gating) {
    MemoryFlashBackend<128U> backend;
    NorFlashLogStore<MemoryFlashBackend<128U>> store(backend);
    store.scan();

    FlightLogger logger;
    FlightLoggerConfig cfg{};
    cfg.post_landing_stop_ms = {true, 5000U};  // 5 s window for fast test
    cfg.log_diagnostics_en = true;             // Stage 17 IVP-135a enabled
    logger.init(cfg, store.free_pages(), store.last_session_id());

    LogSessionSdu tmpl{};
    tmpl.sess_fw_git_hash = 0xCAFEBABEU;
    tmpl.sess_imu_odr_hz = 225U;
    tmpl.sess_baro_hz = 32U;
    tmpl.sess_accel_fs_sel = 3U;
    tmpl.sess_gyro_fs_sel = 3U;
    logger.set_session_template(tmpl);

    // 1. Arm and buffer pre-trigger samples (1 g idle)
    ASSERT_EQ(logger.on_arm(1000000ULL), LOGGER_HSM_ARMED);
    uint64_t t_us = 1000000ULL;
    uint16_t seq = 0U;
    for (int i = 0; i < 20; ++i, t_us += 4444ULL, ++seq) {
        logger.ingest_imu_sample(t_us, seq, {1U, 0, 0, 2048, 0, 0, 0});
    }
    logger.ingest_baro({1U, 0U, 101325.0F, 21.0F});
    EXPECT_EQ(logger.state(), LOGGER_HSM_ARMED);
    EXPECT_EQ(backend.program_count(), 0U);

    // 2. Sustained >3 g acceleration (>6144 counts for >100 ms) triggers AccelTrigger
    for (int i = 0; i < 30 && logger.state() == LOGGER_HSM_ARMED; ++i, t_us += 4444ULL, ++seq) {
        logger.ingest_imu_sample(t_us, seq, {1U, 0, 0, 9000, 10, -10, 5});
    }
    ASSERT_EQ(logger.state(), LOGGER_HSM_LOGGING);
    EXPECT_GT(logger.telemetry().pretrigger_packets_drained, 0U);

    // 3. Emit flight packets across APIDs (IMU batch, Baro, Mag, Nav, Status, Event, Tier2)
    for (int i = 0; i < 16; ++i, t_us += 4444ULL, ++seq) {
        logger.ingest_imu_sample(t_us, seq, {1U, 100, -100, 8500, 20, -20, 15});
    }
    logger.ingest_baro({2U, 0U, 95000.5F, 18.25F});
    logger.ingest_mag({2U, 1000U, 100, -200, 300});
    rc::TelemetryState nav{};
    nav.met_ms = 2100U;
    nav.q_w = 32767;
    nav.baro_alt_mm = 520000;
    logger.ingest_nav(nav);
    LogStatusSdu st{};
    st.cuc_l2_coarse_s = 2U;
    st.status_flash_prog_max_us = 1100U;
    st.status_core0_wcet_max_us = 2900U;
    logger.ingest_status(st);
    LogDiagTier2Sdu t2{};
    t2.cuc_l2_coarse_s = 2U;
    t2.t2_mahony_qw = 32767;
    t2.t2_conf_state = 2U;
    logger.ingest_diag_tier2(t2);
    (void)drain_idle_pages(logger, store);

    // 4. Landing detected -> stays Logging during 5 s post-landing window
    ASSERT_EQ(logger.on_landed(t_us), LOGGER_HSM_LOGGING);
    EXPECT_EQ(logger.on_tick(t_us + 4999000ULL), LOGGER_HSM_LOGGING);
    // Once 5 s window elapses -> transitions to Stopped and seals final page
    EXPECT_EQ(logger.on_tick(t_us + 5000000ULL), LOGGER_HSM_STOPPED);
    (void)drain_idle_pages(logger, store);

    // 5. Inspect every stored Format 3 page via PagePacketIter
    SessionSpan span{};
    ASSERT_TRUE(store.find_session(1U, &span));
    EXPECT_GE(span.page_count, 2U);

    bool saw_session = false;
    bool saw_trigger_ev = false;
    bool saw_imu_batch = false;
    bool saw_baro = false;
    bool saw_mag = false;
    bool saw_nav = false;
    bool saw_status = false;
    bool saw_tier2 = false;
    bool saw_stopped_ev = false;

    std::array<uint8_t, 256> page{};
    for (uint32_t p = 0U; p < span.page_count; ++p) {
        ASSERT_EQ(store.read_session(1U, p * 256U, page.data(), page.size()), 256U);
        PagePacketIter it(page.data());
        ASSERT_TRUE(it.valid_page());
        PagePacketIter::DecodedPacket dec{};
        while (it.next(&dec)) {
            const uint16_t apid = static_cast<uint16_t>(dec.header.apid);
            if (apid == rc::log_ccsds::kApidLogSession) {
                saw_session = true;
            } else if (apid == rc::log_ccsds::kApidLogImuBatch) {
                saw_imu_batch = true;
            } else if (apid == rc::log_ccsds::kApidLogBaro) {
                saw_baro = true;
            } else if (apid == rc::log_ccsds::kApidLogMag) {
                saw_mag = true;
            } else if (apid == rc::log_ccsds::kApidNav) {
                saw_nav = true;
            } else if (apid == rc::log_ccsds::kApidLogStatus) {
                saw_status = true;
            } else if (apid == rc::log_ccsds::kApidLogDiagTier2) {
                saw_tier2 = true;
            } else if (apid == rc::log_ccsds::kApidLogEvent) {
                LogEventSdu ev{};
                ASSERT_TRUE(rc::log_ccsds::unpack_log_event_sdu(dec.sdu, dec.sdu_len, &ev));
                if (ev.event_id == LogEventId::kTriggerFired) {
                    saw_trigger_ev = true;
                } else if (ev.event_id == LogEventId::kLogStopped) {
                    saw_stopped_ev = true;
                }
            }
        }
        EXPECT_FALSE(it.has_error());
    }

    EXPECT_TRUE(saw_session);
    EXPECT_TRUE(saw_trigger_ev);
    EXPECT_TRUE(saw_imu_batch);
    EXPECT_TRUE(saw_baro);
    EXPECT_TRUE(saw_mag);
    EXPECT_TRUE(saw_nav);
    EXPECT_TRUE(saw_status);
    EXPECT_TRUE(saw_tier2);
    EXPECT_TRUE(saw_stopped_ev);
}

TEST(FlightLoggerEndToEnd, MidFlightRecoverySetsFlagAndEvent) {
    MemoryFlashBackend<32U> backend;
    NorFlashLogStore<MemoryFlashBackend<32U>> store(backend);
    store.scan();

    FlightLogger logger;
    FlightLoggerConfig cfg{};
    cfg.log_diagnostics_en = false;  // Confirm Tier 2 suppressed when disabled
    logger.init(cfg, store.free_pages(), 5U);

    ASSERT_EQ(logger.on_recovery_start(9000000ULL, 5U, 12U), LOGGER_HSM_LOGGING);
    EXPECT_TRUE(logger.telemetry().recovery_session);
    EXPECT_EQ(logger.telemetry().active_session_id, 5U);

    // Tier 2 must be silently dropped when log_diagnostics_en == false
    LogDiagTier2Sdu t2{};
    logger.ingest_diag_tier2(t2);
    ASSERT_EQ(logger.on_stop_request(9100000ULL), LOGGER_HSM_STOPPED);
    ASSERT_GT(drain_idle_pages(logger, store), 0U);

    SessionSpan span{};
    ASSERT_TRUE(store.find_session(5U, &span));
    EXPECT_TRUE(span.has_recovery_flag);

    std::array<uint8_t, 256> page{};
    ASSERT_EQ(store.read_session(5U, 0U, page.data(), page.size()), 256U);
    EXPECT_EQ(rc::spl::page_seq(page.data()), 12U);
    EXPECT_NE(rc::spl::page_flags(page.data()) & rc::spl::kPageFlagRecovery, 0U);

    PagePacketIter it(page.data());
    ASSERT_TRUE(it.valid_page());
    PagePacketIter::DecodedPacket dec{};
    bool saw_recovered = false;
    bool saw_tier2 = false;
    while (it.next(&dec)) {
        const uint16_t apid = static_cast<uint16_t>(dec.header.apid);
        if (apid == rc::log_ccsds::kApidLogDiagTier2) {
            saw_tier2 = true;
        }
        if (apid == rc::log_ccsds::kApidLogEvent) {
            LogEventSdu ev{};
            ASSERT_TRUE(rc::log_ccsds::unpack_log_event_sdu(dec.sdu, dec.sdu_len, &ev));
            if (ev.event_id == LogEventId::kResetRecovered) {
                saw_recovered = true;
            }
        }
    }
    EXPECT_TRUE(saw_recovered);
    EXPECT_FALSE(saw_tier2);
}

TEST(FlightLoggerEndToEnd, MediaFullTransitionsToStickyFullNoWrap) {
    // Tiny 16-page flash store -> fills rapidly and must stop without wrapping
    MemoryFlashBackend<16U> backend;
    NorFlashLogStore<MemoryFlashBackend<16U>> store(backend);
    store.scan();

    FlightLogger logger;
    FlightLoggerConfig cfg{};
    cfg.full_policy = LogFullPolicy::kStop;
    logger.init(cfg, store.free_pages(), store.last_session_id());

    ASSERT_EQ(logger.on_manual_start(1000000ULL), LOGGER_HSM_LOGGING);
    uint64_t t_us = 1000000ULL;
    for (uint16_t i = 0U; i < 600U && logger.state() == LOGGER_HSM_LOGGING; ++i) {
        logger.ingest_imu_sample(t_us, i, {1U, 1, 2, 3, 4, 5, 6});
        t_us += 4444ULL;
        (void)drain_idle_pages(logger, store);
    }

    EXPECT_EQ(logger.state(), LOGGER_HSM_FULL);
    EXPECT_TRUE(store.is_full());
    EXPECT_EQ(backend.program_count(), 16U);
    EXPECT_EQ(backend.erase_count(), 0U);  // Never wrapped or erased in flight!
}
