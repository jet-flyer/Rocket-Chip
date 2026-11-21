// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
//
// Tiny 2350 raw sensor flight logger (scratch tool). Pins, I2C bus and board
// name come from board.h; flash regions from flash_layout.h; sensors through
// the flight drivers; rates, trigger and timeouts from logger_config.h.
// Boot auto-arms: a RAM ring holds the last 1.5 s; a sustained-accel trigger
// flushes it and logs live. Reboots re-arm and append. L/S are bench-only.
//
// Build (PowerShell, from this directory):
//   cmake -B build_v2 -G Ninja
//   ninja -C build_v2
// Output: build_v2/tiny2350_logger_v2.uf2. Decode a dump: decode_log.py.

#include <cstdio>
#include <cstring>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"
#include "hardware/gpio.h"
#include "hardware/watchdog.h"
#include "hardware/structs/powman.h"

#include "rocketchip/board.h"
#include "rocketchip/flash_layout.h"
#include "rocketchip/rc_log.h"
#include "logging/launch_trigger.h"
#include "logging/record_ring.h"
#include "logging/sensor_page_log.h"
#include "logging/sensor_page_store.h"
#include "drivers/i2c_master.h"
#include "drivers/icm20948.h"
#include "drivers/icm20948_regs.h"
#include "drivers/baro_dps310.h"
#include "drivers/baro_dps310_limits.h"
#include "logger_config.h"

// Linker symbol: first byte after the image in flash (SDK memmap).
extern "C" char __flash_binary_end;

namespace {

namespace spl = rc::spl;
namespace cfg = logger_cfg;
namespace regs = icm20948_regs;

// UM10204 Rev. 7 §3.1.12: 0x00-0x07 and 0x78-0x7F are reserved addresses.
constexpr uint8_t  kI2cFirstAddr      = 0x08;
constexpr uint8_t  kI2cLastAddr       = 0x77;
constexpr uint32_t kI2cProbeTimeoutUs = 1000;  // 1-byte probe at 400 kHz is ~50 us
constexpr uint8_t  kI2cMaxFound       = kI2cLastAddr - kI2cFirstAddr + 1;

// JEDEC JESD216 / W25Q datasheet: 0x9F Read JEDEC ID, byte 3 is log2(size).
constexpr uint8_t  kFlashCmdJedecId    = 0x9F;
constexpr uint32_t kFlashSafeTimeoutMs = 100;  // single core: no lockout wait

constexpr int16_t  kRawMax = 32767;
constexpr int16_t  kRawMin = -32768;
constexpr float    kGyroLsbPerDps2000 = 16.4F;  // DS-000189 Table 1, ±2000 dps
constexpr float    kTempSensitivity   = 333.87F;  // DS-000189, as icm20948.cpp
constexpr float    kTempOffsetC       = 21.0F;

// Expected readback for the logger config (DS-000189 §10.1-10.2, §10.11-10.15).
constexpr icm20948_config_regs_t kExpectedRegs = {
    cfg::kImuConfig.gyro_smplrt_div,
    regs::config_value(static_cast<uint8_t>(cfg::kImuConfig.gyro_fs),
                       cfg::kImuConfig.gyro_dlpf_enable, cfg::kImuConfig.gyro_dlpfcfg),
    regs::accel_div_msb(cfg::kImuConfig.accel_smplrt_div),
    regs::accel_div_lsb(cfg::kImuConfig.accel_smplrt_div),
    regs::config_value(static_cast<uint8_t>(cfg::kImuConfig.accel_fs),
                       cfg::kImuConfig.accel_dlpf_enable, cfg::kImuConfig.accel_dlpfcfg),
};

// Log throughput for the free-time estimate (record sizes x rates).
constexpr uint32_t kLogBytesPerSecond =
    (cfg::kImuOdrMilliHz / 1000U) * spl::kImuRecordBytes +
    cfg::kBaroRateHz * spl::kBaroRecordBytes + spl::kStatusRecordBytes;

constexpr uint32_t kLedStepMs        = 500;
constexpr uint32_t kConfirmTimeoutMs = 10000;
constexpr uint32_t kConfirmPollUs    = 100000;
constexpr size_t   kDumpBytesPerLine = 32;
constexpr uint32_t kEraseProgressSectors = 64;

constexpr const char* kHelpText =
    "Commands:\n"
    "  h / ?  help\n"
    "  c      re-run checks and sensor init (not while armed or logging)\n"
    "  A      arm (automatic at boot and after any reboot)\n"
    "  L      bench: start logging now (manual trigger)\n"
    "  S      bench: stop logging (flushes) and disarm until A or reboot\n"
    "  d      dump log region as hex (not while armed or logging)\n"
    "  E      pre-flight erase of the log region (not while armed or logging; Y)\n";

enum class State : uint8_t {
    kIdle,
    kArmed,
    kLogging,
    kFull,
};

struct LedColor {
    bool r;
    bool g;
    bool b;
};

constexpr LedColor kLedCycle[] = {
    {true,  false, false},
    {false, true,  false},
    {false, false, true},
    {true,  true,  true},
    {false, false, false},
};
constexpr size_t kLedCycleLen = sizeof(kLedCycle) / sizeof(kLedCycle[0]);
constexpr LedColor kLedOff    = {false, false, false};
constexpr LedColor kLedArmed  = {false, true,  false};
constexpr LedColor kLedLog    = {true,  false, false};
constexpr LedColor kLedFull   = {false, false, true};

struct BootInfo {
    bool     watchdog;
    uint32_t resetReason;
    uint32_t imageEnd;
    bool     layoutOk;
    uint8_t  jedec[4];
    int      jedecRc;
    bool     busInit;
    bool     linesIdle;
    bool     imuWhoRead;
    uint8_t  imuWho;
    bool     baroIdRead;
    uint8_t  baroId;
    uint8_t  found[kI2cMaxFound];
    uint8_t  foundCount;
};

struct Imu {
    icm20948_t dev;
    bool       ok;
    icm20948_config_regs_t regs;
    bool       regsMatch;
    bool       haveLast;
    uint32_t   lastUs;
    uint32_t   staleRefUs;  // last sample or (re)init, for the stale check
    uint16_t   sample;
    uint32_t   events;
    uint32_t   gaps;
    uint32_t   accelOverrange;
    uint32_t   gyroOverrange;
    icm20948_raw_t last;
    uint32_t   perSecond;
    uint32_t   nextRetryMs;
};

struct Baro {
    bool     ok;
    bool     settled;   // first valid conversion seen since (re)config
    bool     tmpSeen;
    bool     prsSeen;
    uint32_t rangeRejects;
    uint32_t settleDiscards;
    baro_dps310_data_t last;
    uint32_t perSecond;
    uint32_t nextRetryMs;
};

struct Health {
    uint32_t i2cErrors;
    uint16_t recoveries;
    uint8_t  faults;  // latched until the next status record
};

struct Logger {
    State    state;
    bool     autoArm;
    uint16_t session;
    uint32_t seq;
    uint32_t writeOffset;  // store_cursor_offset(g_cursor) while armed/logging
    uint32_t pagesWritten;
    uint32_t dropped;
    uint32_t triggerUs;
    const char* armNote;  // why the last arm attempt was refused
    spl::PageBuilder page;
};

BootInfo g_boot = {};
spl::LogCursor g_cursor = {};  // cached append point (boot/erase scan + writes)
bool     g_cursorValid = false;
Imu      g_imu = {};
Baro     g_baro = {};
Health   g_health = {};
Logger   g_log = {};
spl::RecordRing<cfg::kRingSlots, cfg::kRingSlotBytes> g_ring;
spl::AccelTrigger g_trigger({cfg::kTriggerThresholdCounts, cfg::kTriggerHoldUs,
                             cfg::kTriggerMaxGapUs});

uint32_t now_ms() {
    return to_ms_since_boot(get_absolute_time());
}

bool time_reached(uint32_t nowMs, uint32_t atMs) {
    return static_cast<int32_t>(nowMs - atMs) >= 0;
}

void feed() {
    watchdog_update();
}

// Board pack: RGB channels share kLedActiveHigh.
void led_write(const LedColor& c) {
    gpio_put(board::kLedRedPin, c.r == board::kLedActiveHigh);
    gpio_put(board::kLedGreenPin, c.g == board::kLedActiveHigh);
    gpio_put(board::kLedBluePin, c.b == board::kLedActiveHigh);
}

void led_init() {
    const uint8_t pins[] = {board::kLedRedPin, board::kLedGreenPin, board::kLedBluePin};
    for (uint8_t pin : pins) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_OUT);
    }
    led_write(kLedOff);
}

void led_step(size_t step) {
    const bool on = (step & 1U) != 0U;
    switch (g_log.state) {
        case State::kArmed:   led_write(on ? kLedArmed : kLedOff); break;
        case State::kLogging: led_write(on ? kLedLog : kLedOff); break;
        case State::kFull:    led_write(kLedFull); break;
        case State::kIdle:    led_write(kLedCycle[step % kLedCycleLen]); break;
    }
}

const char* state_name(State s) {
    switch (s) {
        case State::kArmed:   return "ARMED";
        case State::kLogging: return "LOGGING";
        case State::kFull:    return "FULL";
        case State::kIdle:    return "IDLE";
    }
    return "?";
}

const char* pass_fail(bool ok) {
    return ok ? "PASS" : "FAIL";
}

void __no_inline_not_in_flash_func(flash_read_jedec)(void* param) {
    uint8_t tx[4] = {kFlashCmdJedecId, 0, 0, 0};
    flash_do_cmd(tx, static_cast<uint8_t*>(param), sizeof(tx));
}

// LL Entry 31: flash_safe_execute can leave the I2C block stuck; reattach.
void after_flash_op() {
    if (g_boot.busInit) {
        (void)i2c_master_reset();
    }
}

bool jedec_size_ok() {
    uint8_t capacity = g_boot.jedec[3];
    return g_boot.jedecRc == PICO_OK && capacity > 0 && capacity < 32 &&
           (1U << capacity) == PICO_FLASH_SIZE_BYTES;
}

bool flash_ready() {
    return g_boot.layoutOk && jedec_size_ok();
}

void imu_start() {
    g_imu.ok = icm20948_init(&g_imu.dev, kIcm20948AddrDefault) &&
               icm20948_apply_config(&g_imu.dev, &cfg::kImuConfig) &&
               icm20948_read_config(&g_imu.dev, &g_imu.regs);
    g_imu.regsMatch = g_imu.ok && memcmp(&g_imu.regs, &kExpectedRegs, sizeof(kExpectedRegs)) == 0;
    // haveLast survives a re-init so an outage shows up as gaps.
    g_imu.staleRefUs = time_us_32();
}

void baro_start() {
    g_baro.ok = baro_dps310_init(kBaroDps310AddrDefault) && baro_dps310_start_continuous();
    // Registers hold no valid result until the first conversions complete.
    g_baro.settled = false;
    g_baro.tmpSeen = false;
    g_baro.prsSeen = false;
}

// Boot and after erase only (~0.3 s); never while armed or logging.
void rescan_log() {
    g_cursorValid = flash_ready();
    if (g_cursorValid) {
        g_cursor = spl::store_scan();
    }
}

void run_boot_checks() {
    g_boot.jedecRc = flash_safe_execute(flash_read_jedec, g_boot.jedec, kFlashSafeTimeoutMs);
    g_boot.busInit = i2c_master_init();
    g_boot.linesIdle = false;
    g_boot.foundCount = 0;
    g_imu.ok = false;
    g_imu.haveLast = false;
    g_baro.ok = false;
    if (!g_boot.busInit) {
        return;
    }
    g_boot.linesIdle = i2c_master_lines_idle();
    g_boot.imuWhoRead = icm20948_read_who_am_i(kIcm20948AddrDefault, &g_boot.imuWho);
    g_boot.baroIdRead = baro_dps310_read_product_id(kBaroDps310AddrDefault, &g_boot.baroId);
    // Each init stays under the watchdog period (logger_config.h).
    feed();
    imu_start();
    feed();
    baro_start();
    feed();
    for (uint8_t addr = kI2cFirstAddr; addr <= kI2cLastAddr; ++addr) {
        if (i2c_master_probe(addr, kI2cProbeTimeoutUs)) {
            g_boot.found[g_boot.foundCount++] = addr;
        }
    }
}

// --- Log path ---------------------------------------------------------------

// Armed: keep the newest pre-trigger history. Logging: queue for the writer.
void emit(const uint8_t* rec, uint32_t len) {
    if (g_log.state == State::kArmed) {
        (void)g_ring.push_keep_newest(rec, len, cfg::kPreTriggerRecords);
    } else if (g_log.state == State::kLogging) {
        if (!g_ring.push(rec, len)) {
            ++g_log.dropped;
            g_health.faults |= spl::kFaultDropped;
        }
    }
}

bool arm(bool verbose) {
    if (g_log.state == State::kLogging || g_log.state == State::kArmed) {
        return g_log.state == State::kArmed;
    }
    const char* refusal = nullptr;
    const uint32_t end = spl::store_cursor_offset(g_cursor);
    if (!flash_ready() || !g_cursorValid) {
        refusal = "flash layout or JEDEC capacity mismatch";
    } else if (!g_imu.ok) {
        refusal = "IMU missing (retrying)";
    } else {
        // Cached cursor: no rescan here, so arming never stalls sampling.
        if (end >= spl::kStoreEnd) {
            refusal = "log full; dump (d) then erase (E) before flight";
            g_log.state = State::kFull;
        } else if (!spl::store_range_erased(end, spl::kPageBytes)) {
            refusal = "next write page not erased; erase (E) before flight";
        }
    }
    g_log.armNote = refusal;
    if (refusal != nullptr) {
        if (verbose) {
            printf("[FAIL] Not armed: %s\n", refusal);
        }
        return false;
    }
    g_log.session = static_cast<uint16_t>(g_cursor.lastSession + 1U);
    g_log.writeOffset = end;
    g_log.seq = 0;
    g_log.pagesWritten = 0;
    g_log.dropped = 0;
    g_ring.clear();
    g_trigger.reset();
    g_log.state = State::kArmed;
    const uint32_t freePages = (spl::kStoreEnd - end) / spl::kPageBytes;
    printf("[INFO] Armed: session %u appends at 0x%06lX, %lu pages free (~%lu s)\n",
           g_log.session, static_cast<unsigned long>(end), static_cast<unsigned long>(freePages),
           static_cast<unsigned long>(freePages * spl::kPayloadBytes / kLogBytesPerSecond));
    return true;
}

void trigger(uint8_t reason, uint32_t nowUs) {
    g_log.state = State::kLogging;
    g_log.triggerUs = nowUs;
    g_log.page.begin(g_log.session, 0);
    uint8_t buf[spl::kMaxRecordBytes];

    spl::SessionInfo s = {};
    s.t_us = nowUs;
    s.boot_flags = g_boot.watchdog ? spl::kBootWatchdog : 0U;
    s.sensors = static_cast<uint8_t>((g_imu.ok ? spl::kSensorImu : 0U) |
                                     (g_baro.ok ? spl::kSensorBaro : 0U));
    s.accel_fs = static_cast<uint8_t>(g_imu.dev.accel_fs);
    s.gyro_fs = static_cast<uint8_t>(g_imu.dev.gyro_fs);
    s.gyro_smplrt_div = g_imu.regs.gyro_smplrt_div;
    s.gyro_config1 = g_imu.regs.gyro_config1;
    s.accel_smplrt_div1 = g_imu.regs.accel_smplrt_div1;
    s.accel_smplrt_div2 = g_imu.regs.accel_smplrt_div2;
    s.accel_config = g_imu.regs.accel_config;
    s.baro_hz = cfg::kBaroRateHz;
    s.reset_reason = g_boot.resetReason;
    (void)g_log.page.add(buf, spl::encode_session(s, buf));

    spl::TriggerInfo t = {};
    t.t_us = nowUs;
    t.reason = reason;
    t.pretrigger_records = static_cast<uint16_t>(g_ring.size());
    t.above_since_us = (reason == spl::kTriggerAccel) ? g_trigger.above_since_us() : nowUs;
    (void)g_log.page.add(buf, spl::encode_trigger(t, buf));

    printf("[INFO] Trigger (%s) at %lu us: session %u, %lu pre-trigger records\n",
           reason == spl::kTriggerAccel ? "accel" : "manual", static_cast<unsigned long>(nowUs),
           g_log.session, static_cast<unsigned long>(g_ring.size()));
}

// Programs the open page and starts the next. Full region: stop, no wrap.
void program_page() {
    if (g_log.page.empty()) {
        return;
    }
    if (g_log.writeOffset >= spl::kStoreEnd) {
        g_log.dropped += g_log.page.count() + g_ring.size();
        g_ring.clear();
        g_log.state = State::kFull;
        printf("[INFO] Log region full at 0x%06lX; logging stopped (no wrap)\n",
               static_cast<unsigned long>(g_log.writeOffset));
        return;
    }
    int rc = spl::store_flash_write(spl::StoreOp::kProgramPage, g_log.writeOffset,
                                    g_log.page.finalize());
    after_flash_op();
    if (rc != PICO_OK) {
        g_log.state = State::kIdle;
        g_log.autoArm = false;
        printf("[FAIL] Page program at 0x%06lX (rc %d); logging stopped\n",
               static_cast<unsigned long>(g_log.writeOffset), rc);
        return;
    }
    g_cursor = spl::cursor_after_page(g_cursor, g_log.session);
    g_log.writeOffset = spl::store_cursor_offset(g_cursor);
    ++g_log.pagesWritten;
    g_log.page.begin(g_log.session, ++g_log.seq);
}

// Moves ring records into the open page; at most one page program per call.
void writer_step() {
    if (g_log.state != State::kLogging) {
        return;
    }
    uint32_t len = 0;
    const uint8_t* rec = g_ring.front(&len);
    while (rec != nullptr) {
        if (!g_log.page.add(rec, len)) {
            program_page();
            return;
        }
        g_ring.pop();
        rec = g_ring.front(&len);
    }
}

void emit_status(uint32_t nowUs) {
    if (!g_imu.ok) {
        g_health.faults |= spl::kFaultImuDown;
    }
    if (!g_baro.ok) {
        g_health.faults |= spl::kFaultBaroDown;
    }
    spl::LogStatus st = {nowUs, g_health.i2cErrors, g_log.dropped, g_imu.gaps,
                         g_imu.accelOverrange, g_imu.gyroOverrange, g_health.recoveries,
                         g_health.faults, static_cast<uint16_t>(g_baro.rangeRejects),
                         static_cast<uint16_t>(g_baro.settleDiscards)};
    uint8_t buf[spl::kMaxRecordBytes];
    emit(buf, spl::encode_status(st, buf));
    g_health.faults = 0;
}

// Flushes everything queued, including the partial page, then disarms.
void log_stop() {
    if (g_log.state == State::kArmed) {
        g_log.state = State::kIdle;
        g_log.autoArm = false;
        printf("[INFO] Disarmed (A or reboot re-arms)\n");
        return;
    }
    if (g_log.state != State::kLogging) {
        printf("[INFO] Not logging\n");
        return;
    }
    emit_status(time_us_32());
    while (g_log.state == State::kLogging && !g_ring.empty()) {
        feed();
        writer_step();
    }
    if (g_log.state == State::kLogging) {
        program_page();
    }
    if (g_log.state == State::kLogging) {
        g_log.state = State::kIdle;
    }
    g_log.autoArm = false;
    printf("[INFO] Logging stopped: session %u, %lu pages, %lu dropped, next 0x%06lX\n",
           g_log.session, static_cast<unsigned long>(g_log.pagesWritten),
           static_cast<unsigned long>(g_log.dropped),
           static_cast<unsigned long>(g_log.writeOffset));
}

// --- Sensors ------------------------------------------------------------------

// Read failure: mark down; the retry path recovers the bus and re-inits now.
void sensor_fault(bool imu, uint32_t nowMs) {
    ++g_health.i2cErrors;
    g_health.faults |= imu ? spl::kFaultImuRead : spl::kFaultBaroRead;
    if (imu) {
        g_imu.ok = false;
        g_imu.nextRetryMs = nowMs;
    } else {
        g_baro.ok = false;
        g_baro.nextRetryMs = nowMs;
    }
}

// 9 SCL clocks + STOP + I2C block reattach, then sensor re-init (bounded).
void sensor_recover(bool imu, uint32_t nowMs) {
    if (!i2c_master_recover_bus()) {
        (void)i2c_master_reset();
    }
    ++g_health.recoveries;
    g_health.faults |= spl::kFaultBusRecover;
    feed();
    if (imu) {
        imu_start();
        g_imu.nextRetryMs = nowMs + cfg::kSensorRetryMs;
    } else {
        baro_start();
        g_baro.nextRetryMs = nowMs + cfg::kSensorRetryMs;
    }
    feed();
}

bool any_at_limit(const int16_t v[3]) {
    for (int i = 0; i < 3; ++i) {
        if (v[i] == kRawMax || v[i] == kRawMin) {
            return true;
        }
    }
    return false;
}

void poll_imu(uint32_t nowUs) {
    if (!g_imu.ok) {
        return;
    }
    const int ready = icm20948_data_ready(&g_imu.dev);
    if (ready < 0) {
        sensor_fault(true, now_ms());
        return;
    }
    if (ready == 0) {
        if (static_cast<int32_t>(nowUs - g_imu.staleRefUs) > static_cast<int32_t>(cfg::kImuStaleUs)) {
            sensor_fault(true, now_ms());
        }
        return;
    }
    // One RAW_DATA_0_RDY seen. Missed samples come from the interval since
    // the last one (the chip has no overrun flag outside the FIFO), and the
    // sample counter skips them so the log shows each gap.
    uint32_t missed = 0;
    if (g_imu.haveLast) {
        const uint32_t dt = nowUs - g_imu.lastUs;
        if (dt > cfg::kGapThresholdUs) {
            missed = (dt + cfg::kImuPeriodUs / 2U) / cfg::kImuPeriodUs - 1U;
        }
    }
    g_imu.haveLast = true;
    g_imu.lastUs = nowUs;
    g_imu.staleRefUs = nowUs;
    g_imu.gaps += missed;
    g_imu.sample = static_cast<uint16_t>(g_imu.sample + missed);
    const uint16_t sample = g_imu.sample;
    g_imu.sample = static_cast<uint16_t>(g_imu.sample + 1U);
    ++g_imu.events;

    icm20948_raw_t raw = {};
    if (!icm20948_read_raw(&g_imu.dev, &raw)) {
        sensor_fault(true, now_ms());
        return;
    }
    ++g_imu.perSecond;
    if (any_at_limit(raw.accel)) {
        ++g_imu.accelOverrange;
    }
    if (any_at_limit(raw.gyro)) {
        ++g_imu.gyroOverrange;
    }
    g_imu.last = raw;

    spl::ImuRaw rec = {};
    rec.t_us = nowUs;
    rec.sample = sample;
    memcpy(rec.accel, raw.accel, sizeof(rec.accel));
    memcpy(rec.gyro, raw.gyro, sizeof(rec.gyro));
    rec.temp_raw = raw.temp;
    uint8_t buf[spl::kMaxRecordBytes];
    emit(buf, spl::encode_imu(rec, buf));

    // Launch-detect hook: the sustained-accel trigger.
    if (g_log.state == State::kArmed &&
        g_trigger.update(raw.accel[0], raw.accel[1], raw.accel[2], nowUs)) {
        trigger(spl::kTriggerAccel, nowUs);
    }
}

void poll_baro(uint32_t nowUs) {
    if (!g_baro.ok) {
        return;
    }
    if (!g_baro.settled) {
        uint8_t meas = 0;
        if (!baro_dps310_read_meas_cfg(&meas)) {
            sensor_fault(false, now_ms());
            return;
        }
        g_baro.tmpSeen = g_baro.tmpSeen || (meas & kBaroDps310MeasTmpRdy) != 0U;
        g_baro.prsSeen = g_baro.prsSeen || (meas & kBaroDps310MeasPrsRdy) != 0U;
    }
    baro_dps310_data_t d = {};
    if (!baro_dps310_read(&d)) {
        sensor_fault(false, now_ms());
        return;
    }
    // Discard (and count) until both results have been converted once.
    if (!g_baro.settled) {
        if (!(g_baro.tmpSeen && g_baro.prsSeen)) {
            ++g_baro.settleDiscards;
            return;
        }
        g_baro.settled = true;
    }
    if (!baro_dps310_sample_plausible(d.pressure_pa, d.temperature_c)) {
        ++g_baro.rangeRejects;
        g_health.faults |= spl::kFaultBaroReject;
        return;
    }
    g_baro.last = d;
    ++g_baro.perSecond;
    spl::BaroSample s = {nowUs, d.pressure_pa, d.temperature_c};
    uint8_t buf[spl::kMaxRecordBytes];
    emit(buf, spl::encode_baro(s, buf));
}

void retry_sensors(uint32_t nowMs) {
    if (!g_boot.busInit) {
        return;
    }
    if (!g_imu.ok && time_reached(nowMs, g_imu.nextRetryMs)) {
        sensor_recover(true, nowMs);
    }
    if (!g_baro.ok && time_reached(nowMs, g_baro.nextRetryMs)) {
        sensor_recover(false, nowMs);
    }
}

// Dump/erase pause sampling; restart gap and trigger tracking afterwards.
void resync_after_pause() {
    g_imu.haveLast = false;
    g_imu.staleRefUs = time_us_32();
    g_trigger.reset();
    if (g_log.state == State::kArmed) {
        g_ring.clear();
    }
}

// --- Console ------------------------------------------------------------------

void print_layout() {
    printf("[%s] Flash layout (flash_layout.h): image end 0x%06lX <= reserve 0x%06lX, "
           "log 0x%06lX-0x%06lX (%lu pages); writes gated to the log region\n",
           pass_fail(g_boot.layoutOk), static_cast<unsigned long>(g_boot.imageEnd),
           static_cast<unsigned long>(rc::kFlashFirmwareReserve),
           static_cast<unsigned long>(spl::kStoreStart),
           static_cast<unsigned long>(spl::kStoreEnd),
           static_cast<unsigned long>(spl::kStorePages));
}

void print_checks() {
    const BootInfo& b = g_boot;
    uint32_t jedecSize = (b.jedec[3] > 0 && b.jedec[3] < 32) ? (1U << b.jedec[3]) : 0;
    printf("[INFO] Reset: watchdog %s, POWMAN CHIP_RESET 0x%08lX%s%s%s\n",
           b.watchdog ? "YES" : "no", static_cast<unsigned long>(b.resetReason),
           (b.resetReason & POWMAN_CHIP_RESET_HAD_POR_BITS) ? " POR" : "",
           (b.resetReason & POWMAN_CHIP_RESET_HAD_BOR_BITS) ? " BOR" : "",
           (b.resetReason & POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS) ? " RUN" : "");
    printf("[%s] Flash JEDEC ID %02X %02X %02X -> %lu bytes (build %lu)\n",
           pass_fail(jedec_size_ok()), b.jedec[1], b.jedec[2], b.jedec[3],
           static_cast<unsigned long>(jedecSize),
           static_cast<unsigned long>(PICO_FLASH_SIZE_BYTES));
    printf("[%s] I2C master init, SDA=GP%u SCL=GP%u at %lu Hz, lines %s\n",
           pass_fail(b.busInit && b.linesIdle), board::kI2cSdaPin, board::kI2cSclPin,
           static_cast<unsigned long>(kI2cMasterFreqHz), b.linesIdle ? "idle" : "NOT idle");
    printf("[INFO] I2C scan 0x%02X-0x%02X: %u device(s)", kI2cFirstAddr, kI2cLastAddr,
           b.foundCount);
    for (uint8_t i = 0; i < b.foundCount; ++i) {
        printf(" 0x%02X", b.found[i]);
    }
    printf("\n");
    if (b.imuWhoRead) {
        printf("[%s] IMU ICM-20948 at 0x%02X: WHO_AM_I 0x%02X (expect 0x%02X)%s\n",
               pass_fail(g_imu.ok && b.imuWho == kIcm20948WhoAmI), kIcm20948AddrDefault,
               b.imuWho, kIcm20948WhoAmI, g_imu.ok ? "" : ", init failed");
    } else {
        printf("[MISS] IMU ICM-20948 at 0x%02X: WHO_AM_I no response (expect 0x%02X)\n",
               kIcm20948AddrDefault, kIcm20948WhoAmI);
    }
    if (g_imu.ok) {
        const icm20948_config_regs_t& r = g_imu.regs;
        const uint16_t accelDiv = regs::accel_div_from_regs(r.accel_smplrt_div1, r.accel_smplrt_div2);
        printf("[%s] IMU readback GYRO_SMPLRT_DIV=0x%02X GYRO_CONFIG_1=0x%02X "
               "ACCEL_SMPLRT_DIV_1=0x%02X ACCEL_SMPLRT_DIV_2=0x%02X ACCEL_CONFIG=0x%02X\n",
               pass_fail(g_imu.regsMatch), r.gyro_smplrt_div, r.gyro_config1,
               r.accel_smplrt_div1, r.accel_smplrt_div2, r.accel_config);
        printf("       gyro FS%u DLPF %s cfg %u ODR %lu mHz | accel FS%u DLPF %s cfg %u ODR %lu mHz\n",
               regs::config_fs_sel(r.gyro_config1),
               regs::config_dlpf_enabled(r.gyro_config1) ? "on" : "off",
               regs::config_dlpf_cfg(r.gyro_config1),
               static_cast<unsigned long>(regs::odr_mhz(r.gyro_smplrt_div)),
               regs::config_fs_sel(r.accel_config),
               regs::config_dlpf_enabled(r.accel_config) ? "on" : "off",
               regs::config_dlpf_cfg(r.accel_config),
               static_cast<unsigned long>(regs::odr_mhz(accelDiv)));
    }
    if (b.baroIdRead) {
        printf("[%s] Baro DPS310 at 0x%02X: PRODUCT_ID 0x%02X (expect 0x%02X)%s\n",
               pass_fail(g_baro.ok && b.baroId == kBaroDps310ProductIdExpected),
               kBaroDps310AddrDefault, b.baroId, kBaroDps310ProductIdExpected,
               g_baro.ok ? "" : ", init failed");
    } else {
        printf("[MISS] Baro DPS310 at 0x%02X: PRODUCT_ID no response (expect 0x%02X)\n",
               kBaroDps310AddrDefault, kBaroDps310ProductIdExpected);
    }
}

void print_banner() {
    printf("\n========================================\n");
    printf(" %s raw flight logger v2\n", board::kBoardName);
    printf(" git %s, built %s %s\n", BRINGUP_GIT_HASH, __DATE__, __TIME__);
    printf("========================================\n");
    print_layout();
    print_checks();
    printf("[INFO] IMU data-ready poll %lu us (ODR %lu mHz), baro %u Hz, trigger |a| > %lu g "
           "for > %lu ms, pre-trigger %lu records, watchdog %lu ms\n",
           static_cast<unsigned long>(cfg::kImuPollUs),
           static_cast<unsigned long>(cfg::kImuOdrMilliHz), cfg::kBaroRateHz,
           static_cast<unsigned long>(cfg::kTriggerAccelG),
           static_cast<unsigned long>(cfg::kTriggerHoldUs / 1000U),
           static_cast<unsigned long>(cfg::kPreTriggerRecords),
           static_cast<unsigned long>(cfg::kWatchdogMs));
    printf("[INFO] State %s%s%s\n", state_name(g_log.state),
           g_log.armNote != nullptr ? ", not armed: " : "",
           g_log.armNote != nullptr ? g_log.armNote : "");
    printf("%s\n", kHelpText);
}

void print_summary(uint32_t beat) {
    const icm20948_raw_t& i = g_imu.last;
    const float lsbG = static_cast<float>(cfg::kAccelLsbPerG);
    printf("[HB %lu] %s | imu %lu/s smp %u n%lu gap %lu ovr a%lu g%lu",
           static_cast<unsigned long>(beat), state_name(g_log.state),
           static_cast<unsigned long>(g_imu.perSecond), g_imu.sample,
           static_cast<unsigned long>(g_imu.events),
           static_cast<unsigned long>(g_imu.gaps),
           static_cast<unsigned long>(g_imu.accelOverrange),
           static_cast<unsigned long>(g_imu.gyroOverrange));
    if (g_imu.ok) {
        printf(" a=%.2f,%.2f,%.2f g=%.1f,%.1f,%.1f T=%.1f",
               static_cast<double>(i.accel[0] / lsbG), static_cast<double>(i.accel[1] / lsbG),
               static_cast<double>(i.accel[2] / lsbG),
               static_cast<double>(i.gyro[0] / kGyroLsbPerDps2000),
               static_cast<double>(i.gyro[1] / kGyroLsbPerDps2000),
               static_cast<double>(i.gyro[2] / kGyroLsbPerDps2000),
               static_cast<double>(i.temp / kTempSensitivity + kTempOffsetC));
    } else {
        printf(" MISSING");
    }
    printf(" | baro %lu/s rej %lu settle %lu", static_cast<unsigned long>(g_baro.perSecond),
           static_cast<unsigned long>(g_baro.rangeRejects),
           static_cast<unsigned long>(g_baro.settleDiscards));
    if (g_baro.ok && g_baro.settled) {
        printf(" P=%.1f T=%.2f", static_cast<double>(g_baro.last.pressure_pa),
               static_cast<double>(g_baro.last.temperature_c));
    } else {
        printf(" MISSING");
    }
    printf(" | i2c_err %lu rec %u | ring %lu",
           static_cast<unsigned long>(g_health.i2cErrors), g_health.recoveries,
           static_cast<unsigned long>(g_ring.size()));
    if (g_log.state == State::kLogging) {
        printf(" | log s%u p%lu drop %lu", g_log.session,
               static_cast<unsigned long>(g_log.pagesWritten),
               static_cast<unsigned long>(g_log.dropped));
    }
    printf("\n");
}

// Pad commands block the loop, so they need sampling not to matter.
bool idle_for_pad_command() {
    if (g_log.state == State::kLogging || g_log.state == State::kArmed) {
        printf("[FAIL] %s; S to stop/disarm first\n", state_name(g_log.state));
        return false;
    }
    return true;
}

bool flash_command_allowed() {
    if (!idle_for_pad_command()) {
        return false;
    }
    if (!flash_ready()) {
        printf("[FAIL] Flash access refused: layout or JEDEC capacity mismatch\n");
        return false;
    }
    return true;
}

void cmd_dump_log() {
    if (!flash_command_allowed()) {
        return;
    }
    if (!g_cursorValid) {
        printf("[FAIL] No cached append point; reboot to scan before dumping\n");
        return;
    }
    // Cached cursor: no rescan before dumping.
    const uint32_t used = spl::store_cursor_offset(g_cursor) - spl::kStoreStart;
    // Host capture: lines between BEGIN and END are "<offset>:<hex>".
    printf("LOGDUMP BEGIN offset=0x%06lX length=%lu area=%lu page=%lu\n",
           static_cast<unsigned long>(spl::kStoreStart), static_cast<unsigned long>(used),
           static_cast<unsigned long>(spl::kStoreBytes),
           static_cast<unsigned long>(spl::kPageBytes));
    const uint8_t* p = spl::store_ptr(spl::kStoreStart);
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < used; i += kDumpBytesPerLine) {
        feed();
        if (!stdio_usb_connected()) {
            resync_after_pause();
            return;  // No END marker: host must reject this incomplete dump.
        }
        printf("%06lX:", static_cast<unsigned long>(spl::kStoreStart + i));
        for (size_t j = 0; j < kDumpBytesPerLine; ++j) {
            printf("%02X", p[i + j]);
        }
        printf("\n");
        crc = rc::crc32_update(crc, &p[i], kDumpBytesPerLine);
    }
    printf("LOGDUMP END length=%lu crc32=%08lX\n", static_cast<unsigned long>(used),
           static_cast<unsigned long>(crc ^ 0xFFFFFFFFU));
    resync_after_pause();
}

bool confirm_yes() {
    while (getchar_timeout_us(0) != PICO_ERROR_TIMEOUT) {
    }
    for (uint32_t waited = 0; waited < kConfirmTimeoutMs; waited += kConfirmPollUs / 1000U) {
        feed();
        int ch = getchar_timeout_us(kConfirmPollUs);
        if (ch != PICO_ERROR_TIMEOUT) {
            return ch == 'Y';
        }
    }
    return false;
}

// Pre-flight only. Top-down by 4 KB sector so a cut mid-erase leaves the
// lower data intact and the append scan resumes above it.
void cmd_erase_log() {
    if (!flash_command_allowed()) {
        return;
    }
    printf("Erase log region 0x%06lX-0x%06lX? Press Y within 10 s.\n",
           static_cast<unsigned long>(spl::kStoreStart),
           static_cast<unsigned long>(spl::kStoreEnd));
    if (!confirm_yes()) {
        printf("Erase cancelled.\n");
        return;
    }
    g_log.state = State::kIdle;
    uint32_t off = spl::kStoreEnd;
    uint32_t erased = 0;
    int rc = PICO_OK;
    while (off > spl::kStoreStart) {
        feed();
        off -= FLASH_SECTOR_SIZE;
        if (spl::store_range_erased(off, FLASH_SECTOR_SIZE)) {
            continue;
        }
        rc = spl::store_flash_write(spl::StoreOp::kEraseSector, off, nullptr);
        after_flash_op();
        if (rc != PICO_OK) {
            break;
        }
        if (++erased % kEraseProgressSectors == 0U) {
            printf("  erased %lu sectors, at 0x%06lX\n", static_cast<unsigned long>(erased),
                   static_cast<unsigned long>(off));
        }
    }
    const bool ok = (rc == PICO_OK) && off == spl::kStoreStart;
    printf("[%s] Log region erase (rc %d, %lu sectors erased, stopped at 0x%06lX)\n",
           pass_fail(ok), rc, static_cast<unsigned long>(erased),
           static_cast<unsigned long>(off));
    feed();
    rescan_log();
    feed();
    resync_after_pause();
    g_log.autoArm = true;
    (void)arm(true);
}

void handle_command(int ch) {
    switch (ch) {
        case 'h':
        case '?':
            printf("%s", kHelpText);
            break;
        case 'c':
            if (!idle_for_pad_command()) {
                break;
            }
            run_boot_checks();
            print_checks();
            resync_after_pause();
            break;
        case 'A':
            g_log.autoArm = true;
            if (g_log.state == State::kFull) {
                g_log.state = State::kIdle;
            }
            (void)arm(true);
            break;
        case 'L':
            if (g_log.state == State::kIdle || g_log.state == State::kFull) {
                if (g_log.state == State::kFull) {
                    g_log.state = State::kIdle;
                }
                (void)arm(true);
            }
            if (g_log.state == State::kArmed) {
                trigger(spl::kTriggerManual, time_us_32());
            }
            break;
        case 'S':
            log_stop();
            break;
        case 'd':
            cmd_dump_log();
            break;
        case 'E':
            cmd_erase_log();
            break;
        case '\r':
        case '\n':
            break;
        default:
            printf("Unknown command '%c'. Press h for help.\n", ch);
            break;
    }
}

bool due(absolute_time_t* next, uint32_t periodUs) {
    if (absolute_time_diff_us(*next, get_absolute_time()) < 0) {
        return false;
    }
    *next = delayed_by_us(*next, periodUs);
    // Skip missed ticks instead of bursting to catch up.
    if (absolute_time_diff_us(*next, get_absolute_time()) >= 0) {
        *next = make_timeout_time_us(periodUs);
    }
    return true;
}

} // namespace

int main() {
    g_boot.watchdog = watchdog_caused_reboot();
    g_boot.resetReason = powman_hw->chip_reset;
    stdio_init_all();
    led_init();

    g_boot.imageEnd =
        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&__flash_binary_end) - XIP_BASE);
    g_boot.layoutOk = g_boot.imageEnd <= rc::kFlashFirmwareReserve;
    // Paused while a debugger halts the core; live during init/recovery too.
    watchdog_enable(cfg::kWatchdogMs, true);
    run_boot_checks();
    feed();
    rescan_log();
    feed();

    // Every boot (power-on, brownout, watchdog) re-arms and appends.
    g_log.autoArm = true;
    (void)arm(true);

    bool wasConnected = false;
    size_t ledStep = 0;
    uint32_t beat = 0;
    absolute_time_t nextImu = get_absolute_time();
    absolute_time_t nextBaro = get_absolute_time();
    absolute_time_t nextLed = get_absolute_time();
    absolute_time_t nextStatus = make_timeout_time_ms(cfg::kStatusPeriodMs);
    absolute_time_t nextArm = make_timeout_time_ms(cfg::kArmRetryMs);

    while (true) {
        feed();
        if (due(&nextImu, cfg::kImuPollUs)) {
            poll_imu(time_us_32());
        }
        if (due(&nextBaro, cfg::kBaroPeriodUs)) {
            poll_baro(time_us_32());
        }
        writer_step();
        retry_sensors(now_ms());

        bool connected = stdio_usb_connected();
        if (due(&nextStatus, cfg::kStatusPeriodMs * 1000U)) {
            emit_status(time_us_32());
            if (connected) {
                print_summary(beat++);
            }
            g_imu.perSecond = 0;
            g_baro.perSecond = 0;
        }
        if (due(&nextArm, cfg::kArmRetryMs * 1000U) && g_log.state == State::kIdle &&
            g_log.autoArm) {
            (void)arm(false);
        }
        if (due(&nextLed, kLedStepMs * 1000U)) {
            led_step(ledStep++);
        }

        if (connected && !wasConnected) {
            // Drain handshake bytes before the first banner (LL Entry 15).
            while (getchar_timeout_us(0) != PICO_ERROR_TIMEOUT) {
            }
            print_banner();
        }
        wasConnected = connected;
        if (connected) {
            int ch = getchar_timeout_us(0);
            if (ch != PICO_ERROR_TIMEOUT) {
                handle_command(ch);
            }
        }
        rc_log_drain_to_cdc();
        tight_loop_contents();
    }
}
