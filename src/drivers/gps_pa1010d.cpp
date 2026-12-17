// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// PA1010D I2C NMEA unified state machine.
// Prior Art: GlobalTop NMEA-over-I2C v1.2; MediaTek PMTK manual; lwGPS.

#include "gps_pa1010d.h"
#include "i2c_master.h"
#include "lwgps/lwgps.h"
#include "etl/string.h"
#include "etl/to_string.h"
#include "pico/time.h"
#include <string.h>

constexpr uint8_t  kNmeaLf             = 0x0AU;
constexpr uint8_t  kNmeaCr             = 0x0DU;
constexpr uint8_t  kBusErr             = 0xFFU;
constexpr char     kNmeaStart          = '$';
constexpr uint16_t kGpsYearBase        = 2000U;
constexpr uint8_t  kGsaFixMode3d       = 3U;
constexpr uint8_t  kGsaFixMode2d       = 2U;
constexpr size_t   kGpsMaxRead         = 255U;       // GlobalTop NMEA-over-I2C v1.2
constexpr uint32_t kGpsReadTimeoutUs   = 50000U;     // GlobalTop 50 ms budget
constexpr uint32_t kPollMinUs          = 500000U;    // GlobalTop 500 ms (2 Hz)
constexpr uint32_t kPostReadUs         = 2000U;      // GlobalTop 2 ms slave refill
constexpr int      kNmeaMaxBody        = 82;         // NMEA-0183 max sentence
constexpr int      kPmtkUnset          = -999;
constexpr uint8_t  kPmtkCount          = 3U;
constexpr uint8_t  kNmeaHuntTries      = 4U;         // GlobalTop 4 x 255 B drain
constexpr uint32_t kPmtkGapMs          = 50U;        // Post-PMTK write settle
constexpr uint32_t kWakeGapMs          = 20U;        // Post-probe wake settle
constexpr uint32_t kUsPerMs            = 1000U;
constexpr uint32_t kRebootSettleUs     = 100000U;    // 100 ms quiet gap on $PMTK010
constexpr uint64_t kReinitCooldownUs   = 5000000ULL; // Max 1 PMTK re-init per 5 s
constexpr uint32_t kSyncInitSleepMs    = 1U;
constexpr uint32_t kSyncInitMaxSlices  = 1500U;      // P10-2 bound (~1.5 s cap)
constexpr size_t   kPmtk314Len         = 51U;
constexpr size_t   kPmtk220Len         = 18U;
constexpr char     kStartupPrefix[]    = "$PMTK010,"; // MediaTek sys msg prefix
constexpr size_t   kStartupPrefixLen   = sizeof(kStartupPrefix) - 1U;
constexpr size_t   kStartupCodeLen     = 3U;          // 3-digit subtype (001/002/...)
constexpr size_t   kStartupBannerLen   = kStartupPrefixLen + kStartupCodeLen;
constexpr uint32_t kUsPerMs32          = 1000U;

constexpr uint8_t nmea_checksum_constexpr(const char* body) {
    uint8_t c = 0U;
    for (int i = 0; i < kNmeaMaxBody; i++) {
        if (body[i] == '\0') {
            break;
        }
        c ^= static_cast<uint8_t>(body[i]);
    }
    return c;
}

constexpr char kPmtk314Body[] = "PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0";
constexpr uint8_t kPmtk314Sentence[] =
    "$PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28\r\n";
static_assert(nmea_checksum_constexpr(kPmtk314Body) == 0x28U, "PMTK314 checksum");
static_assert(sizeof(kPmtk314Sentence) - 1U == kPmtk314Len, "PMTK314 length");

constexpr char kPmtk220Body[] = "PMTK220,1000";
constexpr uint8_t kPmtk220Sentence[] = "$PMTK220,1000*1F\r\n";
static_assert(nmea_checksum_constexpr(kPmtk220Body) == 0x1FU, "PMTK220 checksum");
static_assert(sizeof(kPmtk220Sentence) - 1U == kPmtk220Len, "PMTK220 length");

enum class GpsState : uint8_t {
    kIdle = 0,
    kProbeXfer,
    kWakeGap,
    kPmtkXfer,
    kPmtkGap,
    kRetryWakeGap,
    kRetryWakeXfer,
    kHuntXfer,
    kHuntGap,
    kRunning,
    kPollXfer,
    kPollRefill,
    kRebootSettle,
};

static GpsState g_state = GpsState::kIdle;
static bool g_initialized = false;
static bool g_reinitActive = false;
static bool g_pmtkWindowHit = false;
static bool g_initProbeAcked = false;
static bool g_initStartFailed = false;
static bool g_readFailed = false;
static int g_pmtkWriteResults[kPmtkCount] = {kPmtkUnset, kPmtkUnset, kPmtkUnset};
static uint16_t g_rebootCount = 0U;
static uint16_t g_other010Count = 0U;
static bool g_hasFirst010 = false;
static uint32_t g_first010Ms = 0U;
static char g_last010Code[kStartupCodeLen + 1U] = "---";
static bool g_hasFirstErr = false;
static uint32_t g_firstErrMs = 0U;
static uint8_t g_firstErrState = 0U;
static uint32_t g_firstErrAbrt = 0U;
static uint64_t g_nextReinitAllowedUs = 0U;
static absolute_time_t g_deadline{};
static uint32_t g_lastPollUs = 0U;
static int g_asyncCount = 0;
static uint8_t g_wakeByte = 0U;
static uint8_t g_attempt = 0U;
static uint8_t g_pmtkIdx = 0U;
static uint8_t g_huntIdx = 0U;
static char g_bannerWin[kStartupBannerLen]{};
static size_t g_bannerFill = 0U;
static lwgps_t g_gps{};
static gps_data_t g_data{};
static uint8_t g_buffer[kGpsMaxRead + 1U]{};
static uint8_t g_raw[kGpsMaxRead]{};
static size_t g_lastReadLen = 0U;

static int filter_nmea(int ret, uint8_t* buffer, size_t max_len) {
    if (ret <= 0) {
        return -1;
    }
    int32_t out = 0;
    for (int i = 0; i < ret; i++) {
        const uint8_t b = g_raw[static_cast<size_t>(i)];
        if (b == kBusErr) {
            continue;
        }
        if (static_cast<size_t>(out) >= max_len) {
            break;
        }
        if (b == kNmeaLf) {
            const bool have_cr = (out > 0) &&
                (buffer[static_cast<size_t>(out - 1)] == kNmeaCr);
            if (!have_cr) {
                continue;
            }
        }
        buffer[static_cast<size_t>(out)] = b;
        out++;
    }
    g_lastReadLen = static_cast<size_t>(out);
    return out;
}

static void update_from_lwgps() {
    g_data.latitude = g_gps.latitude;
    g_data.longitude = g_gps.longitude;
    g_data.altitudeM = static_cast<float>(g_gps.altitude);
    g_data.speedKnots = static_cast<float>(g_gps.speed);
    g_data.speedMps = static_cast<float>(lwgps_to_speed(g_gps.speed, LWGPS_SPEED_MPS));
    g_data.courseDeg = static_cast<float>(g_gps.course);
    if (g_gps.fix >= 1U) {
        g_data.fix = (g_gps.fix_mode == kGsaFixMode2d) ? GPS_FIX_2D : GPS_FIX_3D;
    } else {
        g_data.fix = GPS_FIX_NONE;
    }
    g_data.satellites = g_gps.sats_in_use;
    g_data.hdop = static_cast<float>(g_gps.dop_h);
    g_data.vdop = static_cast<float>(g_gps.dop_v);
    g_data.pdop = static_cast<float>(g_gps.dop_p);
    g_data.hour = g_gps.hours;
    g_data.minute = g_gps.minutes;
    g_data.second = g_gps.seconds;
    g_data.day = g_gps.date;
    g_data.month = g_gps.month;
    g_data.year = static_cast<uint16_t>(kGpsYearBase + g_gps.year);
    g_data.valid = (lwgps_is_valid(&g_gps) != 0U) && (g_data.fix >= GPS_FIX_2D);
    g_data.timeValid = (g_gps.time_valid != 0U);
    g_data.dateValid = (g_gps.date_valid != 0U);
    g_data.ggaFix = g_gps.fix;
    g_data.gsaFixMode = g_gps.fix_mode;
    g_data.rmcValid = (lwgps_is_valid(&g_gps) != 0U);
}

static void record_first_err(GpsState st) {
    if (g_hasFirstErr) {
        return;
    }
    g_hasFirstErr = true;
    g_firstErrMs = static_cast<uint32_t>(time_us_64() / kUsPerMs32);
    g_firstErrState = static_cast<uint8_t>(st);
    g_firstErrAbrt = i2c_master_last_abort_source();
}

static void append_hex32(etl::istring& out, uint32_t val) {
    static constexpr char kHex[] = "0123456789abcdef";
    for (int shift = 28; shift >= 0; shift -= 4) {
        const char ch = kHex[(val >> static_cast<unsigned>(shift)) & 0xFU];
        out.push_back(ch);
    }
}

static bool handle_startup_banner_match() {
    if (memcmp(g_bannerWin, kStartupPrefix, kStartupPrefixLen) != 0) {
        return false;
    }
    memcpy(g_last010Code, g_bannerWin + kStartupPrefixLen, kStartupCodeLen);
    g_last010Code[kStartupCodeLen] = '\0';
    if (!g_hasFirst010) {
        g_hasFirst010 = true;
        g_first010Ms = static_cast<uint32_t>(time_us_64() / kUsPerMs32);
    }
    g_bannerFill = 0U;
    if (memcmp(g_last010Code, "001", kStartupCodeLen) == 0) {
        g_rebootCount++;
        return true;
    }
    g_other010Count++;
    return false;
}

static bool scan_startup_banner(const uint8_t* data, size_t len) {
    bool found = false;
    for (size_t i = 0; i < len; i++) {
        const char ch = static_cast<char>(data[i]);
        if (g_bannerFill < kStartupBannerLen) {
            g_bannerWin[g_bannerFill] = ch;
            g_bannerFill++;
        } else {
            memmove(g_bannerWin, g_bannerWin + 1, kStartupBannerLen - 1U);
            g_bannerWin[kStartupBannerLen - 1U] = ch;
        }
        if ((g_bannerFill == kStartupBannerLen) && handle_startup_banner_match()) {
            found = true;
        }
    }
    return found;
}

static bool pmtk_all_ok() {
    return (g_pmtkWriteResults[0] > 0) &&
           (g_pmtkWriteResults[1] > 0) &&
           (g_pmtkWriteResults[2] > 0);
}

static void arm_pmtk(uint8_t idx) {
    static const uint8_t* const kCmds[kPmtkCount] = {
        kPmtk314Sentence, kPmtk220Sentence, kPmtk314Sentence
    };
    static const size_t kLens[kPmtkCount] = {
        kPmtk314Len, kPmtk220Len, kPmtk314Len
    };
    if ((idx < kPmtkCount) &&
        i2c_master_write_async_start(kGpsPa1010dAddr, kCmds[idx], kLens[idx],
                                     kGpsReadTimeoutUs)) {
        g_state = GpsState::kPmtkXfer;
        return;
    }
    if (idx < kPmtkCount) {
        g_pmtkWriteResults[idx] = -1;
    }
    g_deadline = make_timeout_time_us(static_cast<uint64_t>(kPmtkGapMs) * kUsPerMs);
    g_state = GpsState::kPmtkGap;
}

static void arm_hunt_read() {
    if (i2c_master_read_async_start(kGpsPa1010dAddr, g_buffer, kGpsMaxRead,
                                    kGpsReadTimeoutUs)) {
        g_state = GpsState::kHuntXfer;
        return;
    }
    g_deadline = make_timeout_time_us(kPostReadUs);
    g_state = GpsState::kHuntGap;
}

static GpsPa1010dInitStatus enter_running(bool window_hit) {
    g_pmtkWindowHit = window_hit;
    g_initialized = true;
    g_reinitActive = false;
    g_bannerFill = 0U;
    g_lastPollUs = time_us_32();
    g_state = GpsState::kRunning;
    return GpsPa1010dInitStatus::kDone;
}

static GpsPa1010dInitStatus step_probe_xfer() {
    int res = 0;
    const int st = i2c_master_read_async_poll(&res);
    if (st == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if ((st < 0) || (res <= 0)) {
        // LL 28 / f17ae3da: never 9-clock bit-bang on a simple NACK (SDA=1).
        g_state = GpsState::kIdle;
        return GpsPa1010dInitStatus::kFailed;
    }
    g_initProbeAcked = true;
    g_deadline = make_timeout_time_us(static_cast<uint64_t>(kWakeGapMs) * kUsPerMs);
    g_state = GpsState::kWakeGap;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus step_wake_gap() {
    if (!time_reached(g_deadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_pmtkIdx = 0U;
    arm_pmtk(0U);
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus step_pmtk_xfer() {
    int res = 0;
    const int st = i2c_master_write_async_poll(&res);
    if (st == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if (g_pmtkIdx < kPmtkCount) {
        g_pmtkWriteResults[g_pmtkIdx] = (st > 0) ? res : ((res < 0) ? res : -1);
    }
    if ((st < 0) || (res < 0)) {
        record_first_err(GpsState::kPmtkXfer);
    }
    g_deadline = make_timeout_time_us(static_cast<uint64_t>(kPmtkGapMs) * kUsPerMs);
    g_state = GpsState::kPmtkGap;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus step_pmtk_gap() {
    if (!time_reached(g_deadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_pmtkIdx++;
    if (g_pmtkIdx < kPmtkCount) {
        arm_pmtk(g_pmtkIdx);
        return GpsPa1010dInitStatus::kBusy;
    }
    if (!pmtk_all_ok()) {
        if (g_attempt == 0U) {
            g_attempt = 1U;
            g_deadline = make_timeout_time_us(static_cast<uint64_t>(kWakeGapMs) * kUsPerMs);
            g_state = GpsState::kRetryWakeGap;
            return GpsPa1010dInitStatus::kBusy;
        }
        if (g_reinitActive) {
            g_reinitActive = false;
            g_readFailed = true;
            g_lastPollUs = time_us_32();
            g_state = GpsState::kRunning;
            return GpsPa1010dInitStatus::kFailed;
        }
        g_initialized = false;
        g_state = GpsState::kIdle;
        return GpsPa1010dInitStatus::kFailed;
    }
    g_huntIdx = 0U;
    arm_hunt_read();
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus step_retry_wake_gap() {
    if (!time_reached(g_deadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if (i2c_master_read_async_start(kGpsPa1010dAddr, &g_wakeByte, 1U,
                                    kGpsReadTimeoutUs)) {
        g_state = GpsState::kRetryWakeXfer;
        return GpsPa1010dInitStatus::kBusy;
    }
    g_deadline = make_timeout_time_us(static_cast<uint64_t>(kWakeGapMs) * kUsPerMs);
    g_state = GpsState::kWakeGap;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus step_retry_wake_xfer() {
    int res = 0;
    if (i2c_master_read_async_poll(&res) == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_deadline = make_timeout_time_us(static_cast<uint64_t>(kWakeGapMs) * kUsPerMs);
    g_state = GpsState::kWakeGap;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus step_hunt_xfer() {
    int res = 0;
    const int st = i2c_master_read_async_poll(&res);
    if (st == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if ((st > 0) && (res > 0)) {
        for (int i = 0; i < res; i++) {
            if (g_buffer[static_cast<size_t>(i)] == static_cast<uint8_t>(kNmeaStart)) {
                return enter_running(true);
            }
        }
    }
    g_deadline = make_timeout_time_us(kPostReadUs);
    g_state = GpsState::kHuntGap;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus step_hunt_gap() {
    if (!time_reached(g_deadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_huntIdx++;
    if (g_huntIdx < kNmeaHuntTries) {
        arm_hunt_read();
        return GpsPa1010dInitStatus::kBusy;
    }
    return enter_running(false);
}

static GpsPa1010dInitStatus step_config_machine() {
    switch (g_state) {
        case GpsState::kProbeXfer:     return step_probe_xfer();
        case GpsState::kWakeGap:       return step_wake_gap();
        case GpsState::kPmtkXfer:      return step_pmtk_xfer();
        case GpsState::kPmtkGap:       return step_pmtk_gap();
        case GpsState::kRetryWakeGap:  return step_retry_wake_gap();
        case GpsState::kRetryWakeXfer: return step_retry_wake_xfer();
        case GpsState::kHuntXfer:      return step_hunt_xfer();
        case GpsState::kHuntGap:       return step_hunt_gap();
        case GpsState::kRebootSettle:
            return step_retry_wake_gap();
        case GpsState::kRunning:
            return GpsPa1010dInitStatus::kDone;
        case GpsState::kIdle:
        case GpsState::kPollXfer:
        case GpsState::kPollRefill:
        default:
            return GpsPa1010dInitStatus::kIdle;
    }
}

static void start_mid_session_reinit() {
    const uint64_t now_us = time_us_64();
    if (now_us < g_nextReinitAllowedUs) {
        return;
    }
    g_nextReinitAllowedUs = now_us + kReinitCooldownUs;
    g_reinitActive = true;
    g_attempt = 0U;
    g_pmtkIdx = 0U;
    g_huntIdx = 0U;
    for (uint8_t i = 0U; i < kPmtkCount; i++) {
        g_pmtkWriteResults[i] = kPmtkUnset;
    }
    g_deadline = make_timeout_time_us(kRebootSettleUs);
    g_state = GpsState::kRebootSettle;
}

static void ingest_filtered_nmea(int len) {
    if (len <= 0) {
        return;
    }
    g_buffer[static_cast<size_t>(len)] = '\0';
    lwgps_process(&g_gps, g_buffer, static_cast<size_t>(len));
    update_from_lwgps();
    if (scan_startup_banner(g_buffer, static_cast<size_t>(len))) {
        start_mid_session_reinit();
    }
}

static bool step_poll_idle() {
    const uint32_t now_us = time_us_32();
    if ((now_us - g_lastPollUs) < kPollMinUs) {
        return false;
    }
    g_lastPollUs = now_us;
    if (!i2c_master_read_async_start(kGpsPa1010dAddr, g_raw, kGpsMaxRead,
                                     kGpsReadTimeoutUs)) {
        record_first_err(GpsState::kRunning);
        g_readFailed = true;
        return true;
    }
    g_state = GpsState::kPollXfer;
    return false;
}

static bool step_poll_xfer() {
    int result = 0;
    const int st = i2c_master_read_async_poll(&result);
    if (st == 0) {
        return false;
    }
    g_state = GpsState::kRunning;
    if ((st < 0) || (result < 0)) {
        record_first_err(GpsState::kPollXfer);
        g_readFailed = true;
        return true;
    }
    g_asyncCount = result;
    g_deadline = make_timeout_time_us(kPostReadUs);
    g_state = GpsState::kPollRefill;
    return false;
}

static bool step_poll_refill() {
    if (!time_reached(g_deadline)) {
        return false;
    }
    g_state = GpsState::kRunning;
    const int len = filter_nmea(g_asyncCount, g_buffer, kGpsMaxRead);
    if (len < 0) {
        record_first_err(GpsState::kPollRefill);
        g_readFailed = true;
        return true;
    }
    g_readFailed = false;
    ingest_filtered_nmea(len);
    return true;
}

void gps_pa1010d_init_start() {
    lwgps_init(&g_gps);
    memset(&g_data, 0, sizeof(g_data));
    memset(g_bannerWin, 0, sizeof(g_bannerWin));
    g_bannerFill = 0U;
    g_initialized = false;
    g_reinitActive = false;
    g_pmtkWindowHit = false;
    g_readFailed = false;
    g_rebootCount = 0U;
    g_other010Count = 0U;
    g_hasFirst010 = false;
    g_first010Ms = 0U;
    memcpy(g_last010Code, "---", kStartupCodeLen + 1U);
    g_hasFirstErr = false;
    g_firstErrMs = 0U;
    g_firstErrState = 0U;
    g_firstErrAbrt = 0U;
    g_nextReinitAllowedUs = 0U;
    g_lastReadLen = 0U;
    for (uint8_t i = 0U; i < kPmtkCount; i++) {
        g_pmtkWriteResults[i] = kPmtkUnset;
    }
    g_initProbeAcked = false;
    g_initStartFailed = false;
    g_attempt = 0U;
    g_pmtkIdx = 0U;
    g_huntIdx = 0U;
    if (!i2c_master_lines_idle()) {
        (void)i2c_master_reset();
    }
    if (i2c_master_read_async_start(kGpsPa1010dAddr, &g_wakeByte, 1U,
                                    kGpsReadTimeoutUs)) {
        g_state = GpsState::kProbeXfer;
        return;
    }
    g_initStartFailed = true;
    g_state = GpsState::kIdle;
}

GpsPa1010dInitStatus gps_pa1010d_init_service() {
    if (g_initStartFailed) {
        g_initStartFailed = false;
        return GpsPa1010dInitStatus::kFailed;
    }
    return step_config_machine();
}

bool gps_pa1010d_init() {
    // Respect GlobalTop post-probe wake gap after main.cpp's 0x10 presence probe.
    sleep_ms(kWakeGapMs);
    gps_pa1010d_init_start();
    for (uint32_t slice = 0U; slice < kSyncInitMaxSlices; slice++) {
        const GpsPa1010dInitStatus st = gps_pa1010d_init_service();
        if (st == GpsPa1010dInitStatus::kDone) {
            return true;
        }
        if (st == GpsPa1010dInitStatus::kFailed) {
            return false;
        }
        sleep_ms(kSyncInitSleepMs);
    }
    g_initialized = false;
    g_state = GpsState::kIdle;
    return false;
}

bool gps_pa1010d_init_probe_acked() {
    return g_initProbeAcked;
}

bool gps_pa1010d_ready() {
    return g_initialized;
}

bool gps_pa1010d_service() {
    if (!g_initialized) {
        return false;
    }
    if (g_reinitActive) {
        (void)step_config_machine();
        return false;
    }
    if (g_state == GpsState::kPollXfer) {
        return step_poll_xfer();
    }
    if (g_state == GpsState::kPollRefill) {
        return step_poll_refill();
    }
    return step_poll_idle();
}

bool gps_pa1010d_consume_read_ok() {
    const bool ok = !g_readFailed;
    g_readFailed = false;
    return ok;
}

bool gps_pa1010d_update() {
    if (!g_initialized) {
        return false;
    }
    const uint32_t now_us = time_us_32();
    if ((now_us - g_lastPollUs) < kPollMinUs) {
        return true;
    }
    g_lastPollUs = now_us;
    const int ret = i2c_master_read(kGpsPa1010dAddr, g_raw, kGpsMaxRead,
                                    kGpsReadTimeoutUs);
    const int len = filter_nmea(ret, g_buffer, kGpsMaxRead);
    busy_wait_us(kPostReadUs);
    if (len < 0) {
        return false;
    }
    ingest_filtered_nmea(len);
    return true;
}

bool gps_pa1010d_get_data(gps_data_t* data) {
    if (data == nullptr) {
        return false;
    }
    *data = g_data;
    return g_data.valid;
}

bool gps_pa1010d_has_fix() {
    return g_data.valid && (g_data.fix >= GPS_FIX_2D);
}

bool gps_pa1010d_get_last_raw(const uint8_t** buf, size_t* len) {
    if (!g_initialized || (g_lastReadLen == 0U) || (buf == nullptr) || (len == nullptr)) {
        return false;
    }
    *buf = g_buffer;
    *len = g_lastReadLen;
    return true;
}

uint16_t gps_pa1010d_reboot_count() {
    return g_rebootCount;
}

void gps_pa1010d_get_debug_status(char* buf, size_t len) {
    if ((buf == nullptr) || (len == 0U)) {
        return;
    }
    etl::string<96> tmp;
    tmp.append("PMTK writes: [");
    etl::to_string(g_pmtkWriteResults[0], tmp, true);
    tmp.append(",");
    etl::to_string(g_pmtkWriteResults[1], tmp, true);
    tmp.append(",");
    etl::to_string(g_pmtkWriteResults[2], tmp, true);
    tmp.append("]  window_hit:");
    etl::to_string(g_pmtkWindowHit ? 1 : 0, tmp, true);
    tmp.append("  init:");
    etl::to_string(g_initialized ? 1 : 0, tmp, true);
    tmp.append("  rst:");
    etl::to_string(static_cast<unsigned>(g_rebootCount), tmp, true);
    const size_t n = (tmp.size() < (len - 1U)) ? tmp.size() : (len - 1U);
    memcpy(buf, tmp.data(), n);
    buf[n] = '\0';
}

void gps_pa1010d_get_event_trace(char* buf, size_t len) {
    if ((buf == nullptr) || (len == 0U)) {
        return;
    }
    etl::string<96> tmp;
    if (!g_hasFirstErr) {
        tmp.append("err0=none");
    } else {
        tmp.append("err0=@");
        etl::to_string(static_cast<unsigned long>(g_firstErrMs), tmp, true);
        tmp.append("ms(st=");
        etl::to_string(static_cast<unsigned>(g_firstErrState), tmp, true);
        tmp.append(",ab=0x");
        append_hex32(tmp, g_firstErrAbrt);
        tmp.append(")");
    }
    if (!g_hasFirst010) {
        tmp.append("  010=none");
    } else {
        tmp.append("  010=@");
        etl::to_string(static_cast<unsigned long>(g_first010Ms), tmp, true);
        tmp.append("ms(");
        tmp.append(g_last010Code);
        tmp.append(")");
    }
    tmp.append("  o010=");
    etl::to_string(static_cast<unsigned>(g_other010Count), tmp, true);
    const size_t n = (tmp.size() < (len - 1U)) ? tmp.size() : (len - 1U);
    memcpy(buf, tmp.data(), n);
    buf[n] = '\0';
}
