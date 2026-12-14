// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// PA1010D I2C NMEA. Prior Art: GlobalTop v1.2; Adafruit GPS I2C; lwGPS.

#include "gps_pa1010d.h"
#include "i2c_master.h"
#include "lwgps/lwgps.h"
#include "etl/string.h"
#include "etl/to_string.h"
#include "pico/time.h"
#include <string.h>

constexpr uint8_t  kNmeaLf = 0x0A;
constexpr uint8_t  kNmeaCr = 0x0D;
constexpr uint8_t  kBusErr = 0xFF;
constexpr char     kNmeaStart = '$';
constexpr uint16_t kGpsYearBase = 2000;
constexpr uint8_t  kGsaFixMode3d = 3;
constexpr uint8_t  kGsaFixMode2d = 2;
constexpr size_t   kGpsMaxRead = 255;             // GlobalTop NMEA-over-I2C
constexpr uint32_t kGpsReadTimeoutUs = 50000;     // GlobalTop 50 ms
constexpr uint32_t kPollMinUs = 500000;           // GlobalTop 500 ms poll
constexpr uint32_t kPostReadUs = 2000;            // GlobalTop 2 ms refill
constexpr int      kNmeaMaxBody = 82;             // NMEA-0183 max
constexpr int      kPmtkUnset = -999;
constexpr uint8_t  kPmtkCount = 3;
constexpr uint8_t  kNmeaHuntTries = 4;            // GlobalTop: several 255 B packets
constexpr uint32_t kPmtkGapMs = 50;
constexpr uint32_t kWakeGapMs = 20;
constexpr size_t   kPmtk314Len = 51;
constexpr size_t   kPmtk220Len = 18;

constexpr uint8_t nmea_checksum_constexpr(const char* body) {
    uint8_t c = 0;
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
static_assert(nmea_checksum_constexpr(kPmtk314Body) == 0x28, "PMTK314 checksum");
static_assert(sizeof(kPmtk314Sentence) - 1 == kPmtk314Len, "PMTK314 length");

constexpr char kPmtk220Body[] = "PMTK220,1000";
constexpr uint8_t kPmtk220Sentence[] = "$PMTK220,1000*1F\r\n";
static_assert(nmea_checksum_constexpr(kPmtk220Body) == 0x1F, "PMTK220 checksum");
static_assert(sizeof(kPmtk220Sentence) - 1 == kPmtk220Len, "PMTK220 length");

static bool g_initialized = false;
static int g_pmtkWriteResults[kPmtkCount] = {kPmtkUnset, kPmtkUnset, kPmtkUnset};
static bool g_pmtkWindowHit = false;
static lwgps_t g_gps;
static gps_data_t g_data;
static uint32_t g_lastPollUs = 0;
static uint8_t g_buffer[kGpsMaxRead + 1];
static size_t g_lastReadLen = 0;
static uint8_t g_raw[kGpsMaxRead];

static void update_from_lwgps();

static int filter_nmea(int ret, uint8_t* buffer, size_t max_len) {
    if (ret <= 0) {
        return -1;
    }
    int32_t out = 0;
    for (int i = 0; i < ret; i++) {
        const uint8_t b = g_raw[static_cast<size_t>(i)];
        if (b != kBusErr) {
            if (static_cast<size_t>(out) >= max_len) {
                break;
            }
            if (b == kNmeaLf) {
                const bool have_cr = (out > 0) &&
                    (buffer[static_cast<size_t>(out - 1)] == kNmeaCr);
                if (have_cr) {
                    buffer[static_cast<size_t>(out)] = b;
                    out++;
                }
            } else {
                buffer[static_cast<size_t>(out)] = b;
                out++;
            }
        }
    }
    g_lastReadLen = static_cast<size_t>(out);
    return out;
}

static int read_nmea_data(uint8_t* buffer, size_t max_len) {
    const int ret = i2c_master_read(kGpsPa1010dAddr, g_raw, max_len,
                                    kGpsReadTimeoutUs);
    return filter_nmea(ret, buffer, max_len);
}

enum class GpsSvc : uint8_t { kIdle = 0, kXfer, kSettle };

static GpsSvc g_svc = GpsSvc::kIdle;
static absolute_time_t g_settleAt{};
static int g_asyncCount = 0;
static bool g_readFailed = false;

static bool service_idle() {
    const uint32_t now_us = time_us_32();
    if ((now_us - g_lastPollUs) < kPollMinUs) {
        return false;
    }
    g_lastPollUs = now_us;
    if (!i2c_master_read_async_start(kGpsPa1010dAddr, g_raw, kGpsMaxRead,
                                     kGpsReadTimeoutUs)) {
        g_readFailed = true;
        return true;
    }
    g_svc = GpsSvc::kXfer;
    return false;
}

static bool service_xfer() {
    int result = 0;
    const int st = i2c_master_read_async_poll(&result);
    if (st == 0) {
        return false;
    }
    g_svc = GpsSvc::kIdle;
    if (st < 0 || result < 0) {
        g_readFailed = true;
        return true;
    }
    g_asyncCount = result;
    g_settleAt = make_timeout_time_us(kPostReadUs);
    g_svc = GpsSvc::kSettle;
    return false;
}

static bool service_settle() {
    if (!time_reached(g_settleAt)) {
        return false;
    }
    g_svc = GpsSvc::kIdle;
    const int len = filter_nmea(g_asyncCount, g_buffer, kGpsMaxRead);
    if (len < 0) {
        g_readFailed = true;
        return true;
    }
    g_readFailed = false;
    if (len > 0) {
        g_buffer[static_cast<size_t>(len)] = '\0';
        lwgps_process(&g_gps, g_buffer, static_cast<size_t>(len));
        update_from_lwgps();
    }
    return true;
}

static void update_from_lwgps() {
    g_data.latitude = g_gps.latitude;
    g_data.longitude = g_gps.longitude;
    g_data.altitudeM = static_cast<float>(g_gps.altitude);
    g_data.speedKnots = static_cast<float>(g_gps.speed);
    g_data.speedMps = static_cast<float>(lwgps_to_speed(g_gps.speed, LWGPS_SPEED_MPS));
    g_data.courseDeg = static_cast<float>(g_gps.course);
    if (g_gps.fix >= 1) {
        if (g_gps.fix_mode == kGsaFixMode2d) {
            g_data.fix = GPS_FIX_2D;
        } else if (g_gps.fix_mode == kGsaFixMode3d) {
            g_data.fix = GPS_FIX_3D;
        } else {
            g_data.fix = GPS_FIX_3D;  // GGA fix, GSA mode not yet latched
        }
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
    g_data.year = kGpsYearBase + g_gps.year;
    g_data.valid = lwgps_is_valid(&g_gps) && (g_data.fix >= GPS_FIX_2D);
    g_data.timeValid = (g_gps.time_valid != 0U);
    g_data.dateValid = (g_gps.date_valid != 0U);
    g_data.ggaFix = g_gps.fix;
    g_data.gsaFixMode = g_gps.fix_mode;
    g_data.rmcValid = lwgps_is_valid(&g_gps);
}

static void wake_bridge() {
    // 1-byte poke only. A 255-byte drain here is the NMEA hunt, after PMTK;
    // doing it first steals the cold-ACK window PMTK needs.
    uint8_t wake = 0;
    (void)i2c_master_read(kGpsPa1010dAddr, &wake, 1, kGpsReadTimeoutUs);
    sleep_ms(kWakeGapMs);
}

static bool send_pmtk() {
    g_pmtkWriteResults[0] = i2c_master_write(
        kGpsPa1010dAddr, kPmtk314Sentence,
        sizeof(kPmtk314Sentence) - 1, kGpsReadTimeoutUs);
    sleep_ms(kPmtkGapMs);
    g_pmtkWriteResults[1] = i2c_master_write(
        kGpsPa1010dAddr, kPmtk220Sentence,
        sizeof(kPmtk220Sentence) - 1, kGpsReadTimeoutUs);
    sleep_ms(kPmtkGapMs);
    g_pmtkWriteResults[2] = i2c_master_write(
        kGpsPa1010dAddr, kPmtk314Sentence,
        sizeof(kPmtk314Sentence) - 1, kGpsReadTimeoutUs);
    sleep_ms(kPmtkGapMs);
    return (g_pmtkWriteResults[0] > 0) && (g_pmtkWriteResults[1] > 0) &&
           (g_pmtkWriteResults[2] > 0);
}

static bool find_nmea() {
    // After PMTK. GlobalTop: one 255-byte packet, then 2 ms refill.
    // 1-byte hunt never saw '$' (window_hit:0 with 3D fix). 8x255 with
    // 150 ms gaps was a twist-era wedge (LL 47); 4 packets + 2 ms is the
    // vendor drain, not that loop.
    for (int retry = 0; retry < kNmeaHuntTries; retry++) {
        int ret = i2c_master_read(kGpsPa1010dAddr, g_buffer, kGpsMaxRead,
                                  kGpsReadTimeoutUs);
        busy_wait_us(kPostReadUs);
        if (ret > 0) {
            for (int i = 0; i < ret; i++) {
                if (g_buffer[static_cast<size_t>(i)] == kNmeaStart) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool gps_pa1010d_init() {
    lwgps_init(&g_gps);
    memset(&g_data, 0, sizeof(g_data));
    // Respect GlobalTop 2 ms refill / wake gap after init_gps()'s 0x10 probe.
    sleep_ms(kWakeGapMs);
    wake_bridge();
    if (!send_pmtk()) {
        sleep_ms(kWakeGapMs);
        wake_bridge();
        (void)send_pmtk();
    }
    const bool pmtk_ok = (g_pmtkWriteResults[0] > 0) &&
                         (g_pmtkWriteResults[1] > 0) &&
                         (g_pmtkWriteResults[2] > 0);
    g_pmtkWindowHit = pmtk_ok && find_nmea();
    g_initialized = pmtk_ok;
    return g_initialized;
}

enum class InitStep : uint8_t {
    kIdle = 0,
    kProbeWait,
    kWakeWait,
    kPmtkWriteWait,
    kPmtkGapWait,
    kRetryWakeGap,
    kRetryWakeWait,
    kHuntReadWait,
    kHuntGapWait,
};

static InitStep g_initStep = InitStep::kIdle;
static absolute_time_t g_initDeadline{};
static uint8_t g_initWakeByte = 0;
static uint8_t g_initAttempt = 0;
static uint8_t g_initPmtkIdx = 0;
static uint8_t g_initHuntIdx = 0;
static bool g_initProbeAcked = false;
static bool g_initStartFailed = false;

static bool init_pmtk_all_ok() {
    return (g_pmtkWriteResults[0] > 0) &&
           (g_pmtkWriteResults[1] > 0) &&
           (g_pmtkWriteResults[2] > 0);
}

static void init_arm_pmtk(uint8_t idx) {
    static const uint8_t* const kCmds[kPmtkCount] = {
        kPmtk314Sentence, kPmtk220Sentence, kPmtk314Sentence
    };
    static const size_t kLens[kPmtkCount] = {
        sizeof(kPmtk314Sentence) - 1U,
        sizeof(kPmtk220Sentence) - 1U,
        sizeof(kPmtk314Sentence) - 1U,
    };
    if (idx < kPmtkCount &&
        i2c_master_write_async_start(kGpsPa1010dAddr, kCmds[idx], kLens[idx],
                                     kGpsReadTimeoutUs)) {
        g_initStep = InitStep::kPmtkWriteWait;
        return;
    }
    if (idx < kPmtkCount) {
        g_pmtkWriteResults[idx] = -1;
    }
    g_initDeadline = make_timeout_time_us(kPmtkGapMs * 1000U);
    g_initStep = InitStep::kPmtkGapWait;
}

static void init_arm_hunt_read() {
    if (i2c_master_read_async_start(kGpsPa1010dAddr, g_buffer, kGpsMaxRead,
                                    kGpsReadTimeoutUs)) {
        g_initStep = InitStep::kHuntReadWait;
        return;
    }
    g_initDeadline = make_timeout_time_us(kPostReadUs);
    g_initStep = InitStep::kHuntGapWait;
}

static GpsPa1010dInitStatus init_step_probe() {
    int res = 0;
    const int st = i2c_master_read_async_poll(&res);
    if (st == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if (st < 0 || res <= 0) {
        (void)i2c_master_recover_bus();
        g_initStep = InitStep::kIdle;
        return GpsPa1010dInitStatus::kFailed;
    }
    g_initProbeAcked = true;
    g_initDeadline = make_timeout_time_us(kWakeGapMs * 1000U);
    g_initStep = InitStep::kWakeWait;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus init_step_wake() {
    if (!time_reached(g_initDeadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_initPmtkIdx = 0U;
    init_arm_pmtk(0U);
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus init_step_pmtk_write() {
    int res = 0;
    const int st = i2c_master_write_async_poll(&res);
    if (st == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if (g_initPmtkIdx < kPmtkCount) {
        g_pmtkWriteResults[g_initPmtkIdx] = (st > 0) ? res : ((res < 0) ? res : -1);
    }
    g_initDeadline = make_timeout_time_us(kPmtkGapMs * 1000U);
    g_initStep = InitStep::kPmtkGapWait;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus init_step_pmtk_gap() {
    if (!time_reached(g_initDeadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_initPmtkIdx++;
    if (g_initPmtkIdx < kPmtkCount) {
        init_arm_pmtk(g_initPmtkIdx);
        return GpsPa1010dInitStatus::kBusy;
    }
    if (!init_pmtk_all_ok()) {
        if (g_initAttempt == 0U) {
            g_initAttempt = 1U;
            g_initDeadline = make_timeout_time_us(kWakeGapMs * 1000U);
            g_initStep = InitStep::kRetryWakeGap;
            return GpsPa1010dInitStatus::kBusy;
        }
        g_initialized = false;
        g_initStep = InitStep::kIdle;
        return GpsPa1010dInitStatus::kFailed;
    }
    g_initHuntIdx = 0U;
    init_arm_hunt_read();
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus init_step_retry_wake_gap() {
    if (!time_reached(g_initDeadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if (i2c_master_read_async_start(kGpsPa1010dAddr, &g_initWakeByte, 1U,
                                    kGpsReadTimeoutUs)) {
        g_initStep = InitStep::kRetryWakeWait;
        return GpsPa1010dInitStatus::kBusy;
    }
    g_initDeadline = make_timeout_time_us(kWakeGapMs * 1000U);
    g_initStep = InitStep::kWakeWait;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus init_step_retry_wake_wait() {
    int res = 0;
    if (i2c_master_read_async_poll(&res) == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_initDeadline = make_timeout_time_us(kWakeGapMs * 1000U);
    g_initStep = InitStep::kWakeWait;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus init_finish(bool window_hit) {
    g_pmtkWindowHit = window_hit;
    g_initialized = true;
    g_svc = GpsSvc::kIdle;
    g_lastPollUs = time_us_32();
    g_initStep = InitStep::kIdle;
    return GpsPa1010dInitStatus::kDone;
}

static GpsPa1010dInitStatus init_step_hunt_read() {
    int res = 0;
    const int st = i2c_master_read_async_poll(&res);
    if (st == 0) {
        return GpsPa1010dInitStatus::kBusy;
    }
    if (st > 0 && res > 0) {
        for (int i = 0; i < res; i++) {
            if (g_buffer[static_cast<size_t>(i)] == kNmeaStart) {
                return init_finish(true);
            }
        }
    }
    g_initDeadline = make_timeout_time_us(kPostReadUs);
    g_initStep = InitStep::kHuntGapWait;
    return GpsPa1010dInitStatus::kBusy;
}

static GpsPa1010dInitStatus init_step_hunt_gap() {
    if (!time_reached(g_initDeadline)) {
        return GpsPa1010dInitStatus::kBusy;
    }
    g_initHuntIdx++;
    if (g_initHuntIdx < kNmeaHuntTries) {
        init_arm_hunt_read();
        return GpsPa1010dInitStatus::kBusy;
    }
    return init_finish(false);
}

void gps_pa1010d_init_start() {
    lwgps_init(&g_gps);
    memset(&g_data, 0, sizeof(g_data));
    g_initialized = false;
    g_pmtkWindowHit = false;
    for (uint8_t i = 0; i < kPmtkCount; i++) {
        g_pmtkWriteResults[i] = kPmtkUnset;
    }
    g_initProbeAcked = false;
    g_initStartFailed = false;
    g_initAttempt = 0U;
    g_initPmtkIdx = 0U;
    g_initHuntIdx = 0U;
    if (!i2c_master_lines_idle()) {
        (void)i2c_master_reset();
    }
    if (i2c_master_read_async_start(kGpsPa1010dAddr, &g_initWakeByte, 1U,
                                    kGpsReadTimeoutUs)) {
        g_initStep = InitStep::kProbeWait;
        return;
    }
    (void)i2c_master_recover_bus();
    g_initStartFailed = true;
    g_initStep = InitStep::kIdle;
}

GpsPa1010dInitStatus gps_pa1010d_init_service() {
    if (g_initStartFailed) {
        g_initStartFailed = false;
        return GpsPa1010dInitStatus::kFailed;
    }
    switch (g_initStep) {
        case InitStep::kProbeWait:     return init_step_probe();
        case InitStep::kWakeWait:      return init_step_wake();
        case InitStep::kPmtkWriteWait: return init_step_pmtk_write();
        case InitStep::kPmtkGapWait:   return init_step_pmtk_gap();
        case InitStep::kRetryWakeGap:  return init_step_retry_wake_gap();
        case InitStep::kRetryWakeWait: return init_step_retry_wake_wait();
        case InitStep::kHuntReadWait:  return init_step_hunt_read();
        case InitStep::kHuntGapWait:   return init_step_hunt_gap();
        case InitStep::kIdle:
        default:                       return GpsPa1010dInitStatus::kIdle;
    }
}

bool gps_pa1010d_init_probe_acked() {
    return g_initProbeAcked;
}

void gps_pa1010d_get_debug_status(char* buf, size_t len) {
    if (buf == nullptr || len == 0) {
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
    const size_t n = (tmp.size() < (len - 1U)) ? tmp.size() : (len - 1U);
    memcpy(buf, tmp.data(), n);
    buf[n] = '\0';
}

bool gps_pa1010d_ready() {
    return g_initialized;
}

bool gps_pa1010d_service() {
    if (!g_initialized) {
        return false;
    }
    if (g_svc == GpsSvc::kXfer) {
        return service_xfer();
    }
    if (g_svc == GpsSvc::kSettle) {
        return service_settle();
    }
    return service_idle();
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
    int len = read_nmea_data(g_buffer, kGpsMaxRead);
    busy_wait_us(kPostReadUs);
    if (len < 0) {
        return false;
    }
    if (len == 0) {
        return true;
    }
    g_buffer[static_cast<size_t>(len)] = '\0';
    lwgps_process(&g_gps, g_buffer, static_cast<size_t>(len));
    update_from_lwgps();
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
    if (!g_initialized || g_lastReadLen == 0 || buf == nullptr || len == nullptr) {
        return false;
    }
    *buf = g_buffer;
    *len = g_lastReadLen;
    return true;
}
