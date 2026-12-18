// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// rc_log — printf-subset via etl::to_string (one parser, format(printf)
// attribute). Specs: docs/audits/STDIO_FORMAT_SPEC_INVENTORY_2026-05-15.md
//
// Supported:
//   %s, %d, %u, %lu, %llu, %zu, %c, %%
//   %02x, %02X, %04X, %08lx, %08lX, %02lX (hex variants)
//   %.Nf, %N.Mf (float with precision/width)
//   width specifiers: %6lu, %3u, %-8s, %-10s, %-20s, %6s, etc.
//   flags: '-' (left-align), '0' (zero-pad), '+' (force sign), ' ' (space-pad-sign)
//
// Not supported (zero inventory use): %e %g %a %p %n %i.

#include "rocketchip/rc_log.h"

#include <math.h>
#include <stdarg.h>
#include <string.h>
#include <type_traits>

#include "etl/string.h"
#include "etl/to_string.h"
#include "etl/format_spec.h"

#ifndef ROCKETCHIP_HOST_TEST
#include "tusb.h"
#endif

namespace {

// Truncation marker appended when output exceeds buffer.
constexpr char kTruncMarker[] = "...\n";
constexpr size_t kTruncMarkerLen = sizeof(kTruncMarker) - 1U;  // 4 bytes

// Parsed printf-spec state (per-conversion).
struct ParsedSpec {
    bool left_align = false;
    bool zero_pad = false;
    bool force_sign = false;
    bool space_sign = false;
    uint32_t width = 0;
    uint32_t precision = 0;
    bool has_precision = false;
    enum class LengthMod : uint8_t { kNone, kH, kHH, kL, kLL, kZ, kT, kJ } length = LengthMod::kNone;
    char conversion = '\0';
};

const char* parse_spec_flags(const char* p, ParsedSpec& out) {
    while (true) {
        switch (*p) {
            case '-': out.left_align = true; ++p; break;
            case '0': out.zero_pad = true; ++p; break;
            case '+': out.force_sign = true; ++p; break;
            case ' ': out.space_sign = true; ++p; break;
            case '#': ++p; break;  // alt-form flag accepted, ignored
            default: return p;
        }
    }
}

const char* parse_uint_digits(const char* p, uint32_t& out) {
    while (*p >= '0' && *p <= '9') {
        out = out * 10U + static_cast<uint32_t>(*p - '0');
        ++p;
    }
    return p;
}

const char* parse_spec_length(const char* p, ParsedSpec& out) {
    if (*p == 'h') {
        if (*(p + 1) == 'h') {
            out.length = ParsedSpec::LengthMod::kHH;
            return p + 2;
        }
        out.length = ParsedSpec::LengthMod::kH;
        return p + 1;
    }
    if (*p == 'l') {
        if (*(p + 1) == 'l') {
            out.length = ParsedSpec::LengthMod::kLL;
            return p + 2;
        }
        out.length = ParsedSpec::LengthMod::kL;
        return p + 1;
    }
    if (*p == 'z') { out.length = ParsedSpec::LengthMod::kZ; return p + 1; }
    if (*p == 't') { out.length = ParsedSpec::LengthMod::kT; return p + 1; }
    if (*p == 'j') { out.length = ParsedSpec::LengthMod::kJ; return p + 1; }
    return p;
}

// Parse a printf %-spec starting at *p_inout (which points one PAST the %).
// Advances *p_inout to one past the conversion character. Returns the parsed spec.
// On error (unknown conversion, malformed), returns spec with conversion='\0'.
ParsedSpec parse_spec(const char** p_inout) {
    ParsedSpec out;
    const char* p = parse_spec_flags(*p_inout, out);
    p = parse_uint_digits(p, out.width);
    if (*p == '.') {
        out.has_precision = true;
        p = parse_uint_digits(p + 1, out.precision);
    }
    p = parse_spec_length(p, out);
    if (*p != '\0') {
        out.conversion = *p;
        ++p;
    }
    *p_inout = p;
    return out;
}

// Build an etl::format_spec from a parsed printf spec for integer/hex conversion.
etl::format_spec build_etl_spec(const ParsedSpec& spec, bool is_hex_upper, bool is_hex_lower) {
    etl::format_spec fmt;
    fmt.width(spec.width);
    if (spec.zero_pad && !spec.left_align) {
        fmt.fill('0');
    } else {
        fmt.fill(' ');
    }
    if (spec.left_align) {
        fmt.left();
    } else {
        fmt.right();
    }
    if (is_hex_upper || is_hex_lower) {
        fmt.hex();
        fmt.upper_case(is_hex_upper);
    } else {
        fmt.decimal();
    }
    if (spec.has_precision) {
        fmt.precision(spec.precision);
    }
    return fmt;
}

// Format a signed integer with optional + or space flag prefix.
// ETL's format_spec doesn't natively express '+'/' ' flags, so we
// prepend the sign-char manually for non-negative values.
template <typename T>
void format_signed_int(etl::istring& out, T value, const ParsedSpec& spec) {
    static_assert(std::is_signed_v<T> && std::is_integral_v<T>,
                  "format_signed_int requires a signed integral type");
    const char sign = (value >= T{0})
        ? (spec.force_sign ? '+' : (spec.space_sign ? ' ' : '\0'))
        : '\0';
    etl::format_spec fmt = build_etl_spec(spec, false, false);
    if (sign == '\0') {
        etl::to_string(value, out, fmt, true);
        return;
    }
    etl::string<32> digits;
    fmt.width(0U);
    etl::to_string(value, digits, fmt, true);
    const size_t total = 1U + digits.size();
    const size_t pad = (spec.width > total) ? (spec.width - total) : 0U;
    if (spec.left_align) {
        out.push_back(sign);
        out.append(digits.data(), digits.size());
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
    } else if (spec.zero_pad) {
        out.push_back(sign);
        for (size_t i = 0; i < pad; ++i) { out.push_back('0'); }
        out.append(digits.data(), digits.size());
    } else {
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
        out.push_back(sign);
        out.append(digits.data(), digits.size());
    }
}

// Format a string with width/alignment.
void format_string(etl::istring& out, const char* s, const ParsedSpec& spec) {
    if (s == nullptr) { s = "(null)"; }
    size_t slen = strlen(s);
    if (spec.has_precision && spec.precision < slen) {
        slen = spec.precision;
    }
    size_t pad = (spec.width > slen) ? (spec.width - slen) : 0U;
    if (spec.left_align) {
        out.append(s, slen);
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
    } else {
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
        out.append(s, slen);
    }
}

// Format a float with %.Nf style precision + optional width.
//
// Hand-rolled to match libc printf %.Nf byte-for-byte. ETL's
// add_floating_point uses round-half-away-from-zero (C `::round`) which
// differs from libc/IEEE 754's round-half-to-even on halfway values
// (1.25 → libc gives "1.2", round-away gives "1.3"). ETL also strips
// the sign of negative zero via etl::absolute. Both are real divergences
// from libc that downstream parsers depend on; council acceptance
// criterion #1 (2026-05-15) is fixed here.
//
// Algorithm:
//   1. Handle sign via signbit() (correctly detects negative zero).
//   2. Build absolute value's integer + fractional parts.
//   3. Scale fractional by 10^precision, round-half-to-even via
//      nearbyint() (uses FE_TONEAREST default = round-half-to-even).
//   4. Handle carry from fractional → integer.
//   5. Format "[-]integer.0Npaddedfractional" then apply width/alignment.
//
// NaN / Inf are emitted as "nan" / "inf" / "-inf" (libc convention).
// Append a NaN/Inf string with width padding. Returns true if the value
// was special (and was rendered); false otherwise.
bool emit_float_special(etl::istring& out, double value, const ParsedSpec& spec) {
    const char* s = nullptr;
    if (isnan(value)) {
        s = "nan";
    } else if (isinf(value)) {
        bool neg = (value < 0.0);
        s = neg ? "-inf" : (spec.force_sign ? "+inf" : (spec.space_sign ? " inf" : "inf"));
    } else {
        return false;
    }
    size_t slen = strlen(s);
    size_t pad = (spec.width > slen) ? (spec.width - slen) : 0U;
    if (spec.left_align) {
        out.append(s, slen);
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
    } else {
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
        out.append(s, slen);
    }
    return true;
}

// Convert an unsigned integer to ASCII digits in-buffer (little-endian),
// reverse to MSD-first. Returns digit count. buf must be ≥ 24 bytes.
size_t render_uint_digits(unsigned long long v, char* buf) {
    size_t n = 0U;
    if (v == 0U) {
        buf[n++] = '0';
        return n;
    }
    while (v > 0U) {
        buf[n++] = static_cast<char>('0' + (v % 10U));
        v /= 10U;
    }
    for (size_t i = 0; i < n / 2; ++i) {
        char t = buf[i];
        buf[i] = buf[n - 1 - i];
        buf[n - 1 - i] = t;
    }
    return n;
}

// Apply width padding + alignment when copying tmp[..tmp_len] into out.
// pad_char='0' triggers libc-style sign-aware zero padding.
void emit_padded(etl::istring& out, const char* tmp, size_t tmp_len, const ParsedSpec& spec) {
    size_t pad = (spec.width > tmp_len) ? (spec.width - tmp_len) : 0U;
    char pad_char = (spec.zero_pad && !spec.left_align) ? '0' : ' ';
    if (spec.left_align) {
        out.append(tmp, tmp_len);
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
    } else if (pad_char == '0' && tmp_len > 0 && (tmp[0] == '-' || tmp[0] == '+' || tmp[0] == ' ')) {
        out.push_back(tmp[0]);
        for (size_t i = 0; i < pad; ++i) { out.push_back('0'); }
        out.append(tmp + 1, tmp_len - 1);
    } else {
        for (size_t i = 0; i < pad; ++i) { out.push_back(pad_char); }
        out.append(tmp, tmp_len);
    }
}

void format_float(etl::istring& out, double value, const ParsedSpec& spec) {
    uint32_t prec = spec.has_precision ? spec.precision : 6U;  // libc default
    if (emit_float_special(out, value, spec)) { return; }

    // signbit() returns true for -0.0 (value < 0.0 wouldn't). nearbyint
    // uses FE_TONEAREST = round-half-to-even per C99 §7.12.9.3.
    bool neg = signbit(value);
    double abs_v = neg ? -value : value;
    double scale = 1.0;
    for (uint32_t i = 0; i < prec; ++i) { scale *= 10.0; }
    // Domain: |value| * 10^prec must fit in unsigned long long. In-tree
    // formats stay well below that (lat/lon ±180, bounded covariances).
    double rounded = nearbyint(abs_v * scale);
    unsigned long long combined = static_cast<unsigned long long>(rounded);
    unsigned long long denom = 1U;
    for (uint32_t i = 0; i < prec; ++i) { denom *= 10U; }
    unsigned long long int_part = (prec == 0U) ? combined : (combined / denom);
    unsigned long long frac_part = (prec == 0U) ? 0U : (combined % denom);

    char tmp[64];
    size_t tmp_len = 0U;
    if (neg)                 { tmp[tmp_len++] = '-'; }
    else if (spec.force_sign) { tmp[tmp_len++] = '+'; }
    else if (spec.space_sign) { tmp[tmp_len++] = ' '; }

    char int_digits[24];
    size_t int_len = render_uint_digits(int_part, int_digits);
    if (tmp_len + int_len < sizeof(tmp)) {
        memcpy(&tmp[tmp_len], int_digits, int_len);
        tmp_len += int_len;
    }

    if (prec > 0U && tmp_len + 1U + prec < sizeof(tmp)) {
        tmp[tmp_len++] = '.';
        char frac_digits[24];
        size_t frac_len = render_uint_digits(frac_part, frac_digits);
        for (uint32_t i = 0; i < prec - frac_len; ++i) { tmp[tmp_len++] = '0'; }
        memcpy(&tmp[tmp_len], frac_digits, frac_len);
        tmp_len += frac_len;
    }

    emit_padded(out, tmp, tmp_len, spec);
}

// Render one %c with width/alignment.
void format_char_spec(etl::istring& out, va_list& args, const ParsedSpec& spec) {
    char ch = static_cast<char>(va_arg(args, int));
    size_t pad = (spec.width > 1U) ? (spec.width - 1U) : 0U;
    if (spec.left_align) {
        out.push_back(ch);
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
    } else {
        for (size_t i = 0; i < pad; ++i) { out.push_back(' '); }
        out.push_back(ch);
    }
}

// Pull a signed integer of the appropriate width per spec.length, then
// format. Handles %d / %i (sign-extended).
void format_signed_spec(etl::istring& out, va_list& args, const ParsedSpec& spec) {
    switch (spec.length) {
        case ParsedSpec::LengthMod::kLL:
        case ParsedSpec::LengthMod::kZ:
        case ParsedSpec::LengthMod::kT:
        case ParsedSpec::LengthMod::kJ:
            format_signed_int(out, va_arg(args, long long), spec);
            break;
        case ParsedSpec::LengthMod::kL:
            format_signed_int(out, va_arg(args, long), spec);
            break;
        default:
            format_signed_int(out, va_arg(args, int), spec);
            break;
    }
}

// Pull an unsigned integer per spec.length, format via etl::to_string with
// `fmt`. Handles %u / %x / %X (the latter via caller-supplied hex flags).
void format_unsigned_spec(etl::istring& out, va_list& args,
                          const ParsedSpec& spec, const etl::format_spec& fmt) {
    switch (spec.length) {
        case ParsedSpec::LengthMod::kLL:
            etl::to_string(va_arg(args, unsigned long long), out, fmt, true);
            break;
        case ParsedSpec::LengthMod::kL:
            etl::to_string(va_arg(args, unsigned long), out, fmt, true);
            break;
        case ParsedSpec::LengthMod::kZ:
            etl::to_string(static_cast<unsigned long>(va_arg(args, size_t)),
                           out, fmt, true);
            break;
        default:
            etl::to_string(va_arg(args, unsigned int), out, fmt, true);
            break;
    }
}

// Format one printf-style conversion. Returns false if the conversion char
// is unsupported (caller writes the raw spec for visibility).
bool format_conversion(etl::istring& out, const ParsedSpec& spec, va_list& args) {
    switch (spec.conversion) {
        case 's':
            format_string(out, va_arg(args, const char*), spec);
            return true;
        case 'c':
            format_char_spec(out, args, spec);
            return true;
        case 'd':
        case 'i':
            format_signed_spec(out, args, spec);
            return true;
        case 'u':
            format_unsigned_spec(out, args, spec, build_etl_spec(spec, false, false));
            return true;
        case 'x':
        case 'X': {
            bool upper = (spec.conversion == 'X');
            format_unsigned_spec(out, args, spec, build_etl_spec(spec, upper, !upper));
            return true;
        }
        case 'f':
            format_float(out, va_arg(args, double), spec);
            return true;
        case '%':
            out.push_back('%');
            return true;
        default:
            return false;
    }
}

// Push raw bytes to the output buffer until it fills, then handle truncation.
// Returns true if the buffer is now full (and the truncation marker has been
// appended); subsequent writes should be no-ops.
bool buffer_append(etl::istring& out, const char* src, size_t len) {
    size_t available = out.capacity() - out.size();
    if (available > kTruncMarkerLen) {
        size_t writable = (len < (available - kTruncMarkerLen)) ? len : (available - kTruncMarkerLen);
        out.append(src, writable);
        if (writable < len) {
            // Truncation happened
            out.append(kTruncMarker, kTruncMarkerLen);
            return true;
        }
    } else {
        // Buffer is too full to safely append more — only room for truncation marker if any
        if (available >= kTruncMarkerLen) {
            out.append(kTruncMarker, kTruncMarkerLen);
        }
        return true;
    }
    return false;
}

// Sink wiring. On target, drain to USB CDC via a small ring buffer
// drained by tud_task on Core 0. On host (ROCKETCHIP_HOST_TEST), capture
// into a stub buffer the ctest can inspect.
#ifdef ROCKETCHIP_HOST_TEST
// Host-side capture buffer for ctest assertions.
namespace host_test {
    constexpr size_t kHostCaptureBytes = 4096U;
    static char s_capture[kHostCaptureBytes];
    static size_t s_capture_len = 0U;
}

void emit(const char* buf, size_t len) {
    using namespace host_test;
    size_t writable = (s_capture_len + len <= kHostCaptureBytes) ? len : (kHostCaptureBytes - s_capture_len);
    memcpy(&s_capture[s_capture_len], buf, writable);
    s_capture_len += writable;
}
#else
// Target sink: non-blocking, ring-buffered, drained from qv_idle_bridge.
// Council round 2 amendment #1 (Cubesat): never blocks the caller.
//
// Implementation: kRcLogRingBytes ring. emit() copies the message in
// full; if the ring is full, the OLDEST bytes are evicted to make room
// (drop-oldest). rc_log_drain_to_cdc() drains to USB CDC from Core 0
// idle (qv_idle_bridge), not tud_task. While CDC is disconnected,
// bytes accumulate; when the host attaches, drain emits what remains.
//
// Rationale for drop-oldest (not drop-newest):
//   - Boot output is the diagnostic high-value content. Before the host
//     attaches, the ring fills naturally with banner + init logs. When
//     the host attaches, the most recent ~1KB is more useful than the
//     first 1KB followed by silence.
//   - Pattern source: ArduPilot AP_HAL UART putchar (newest wins).
//
// Concurrency: rc_log is Core 0 cooperative except Q_onError, which
// is Q_NORETURN with IRQs already off (preempted producer never
// resumes). Drain is Core 0 idle. volatile head/tail are
// belt-and-braces against compiler reordering, not preemption. Coexistence with SDK's stdio_usb (un-migrated printf
// callers) is byte-stream-level: TinyUSB serializes its own TX FIFO,
// so our tud_cdc_write and the SDK's tud_cdc_write don't corrupt each
// other, they just interleave at byte boundaries — acceptable during
// R-5 migration; resolves at Unit J when stdio_usb is retired.

namespace target_sink {
    // 8192 bytes: sized for the burst-dump pattern.
    // Council 2026-05-16 (NASA/JPL + Prof + ArduPilot + Cubesat,
    // unanimous): diag_stats_dump() emits ~1.3 KB in tight succession
    // faster than the idle-bridge drain can keep up; the prior 1024-byte
    // ring hit drop-oldest mid-dump on the station, losing the T=0
    // Preconditions block (Identity/Radio RegVersion/NVIC_ISPR/SPI
    // error count) — that's a positive-control signal disappearing
    // silently, which is the LL Entry 36 pattern. 8 KB gives forward
    // margin for upcoming R-5 migrations (rc_os_dashboard ANSI render
    // + rc_os_commands.cpp 215-callsite file). 1.3% of 520 KB SRAM.
    //
    // Drop-oldest semantics unchanged — still the safety net for
    // boot-time bursts before host attaches. The two new counters
    // below (s_dropped_bytes + s_high_water) surface ring health so
    // future overflows are observable, not silent.
    //
    // Fault-window note: at 50ms visible-signal delay (per
    // memmanage_fault_handler's fault_reset_with_visible_signal),
    // 8 KB drain at ~150 KB/s USB CDC throughput requires ~55ms.
    // Acceptable because the fault-reset path only fires from kIdle
    // (pad faults) and the ring is typically near-empty at fault
    // time — rc_log is not on hot path.
    constexpr size_t kRingBytes = rc::kRcLogRingBytes;
    static volatile char g_ring[kRingBytes];
    static volatile size_t g_head = 0U;  // producer (rc_log writes here)
    static volatile size_t g_tail = 0U;  // consumer (drain reads here)

    // Council 2026-05-16: mandatory observability counters. Without
    // these, drop-oldest events convert the diag-stats dump from a
    // hard gate into a soft gate (LL Entry 36 pattern). Exposed via
    // diag_stats so soak scripts can detect ring health.
    static volatile uint32_t g_droppedBytes = 0U;  // cumulative evictions
    static volatile uint32_t g_highWater = 0U;     // max ring_used() seen

    inline size_t ring_used() {
        size_t h = g_head, t = g_tail;
        return (h >= t) ? (h - t) : (kRingBytes - (t - h));
    }
    inline size_t ring_free() { return kRingBytes - 1U - ring_used(); }
}

// Drop-oldest ring write (see Unit B-fixup #2 commit + LL Entry 39).
void emit(const char* buf, size_t len) {
    using namespace target_sink;
    if (len >= kRingBytes) {
        // Message bigger than ring (kRcLogBufferBytes=128 < kRingBytes,
        // so unreachable in practice — kept for defense).
        size_t evicted_pre = len - (kRingBytes - 1U);
        g_droppedBytes = g_droppedBytes + static_cast<uint32_t>(evicted_pre);
        buf += evicted_pre;
        len = kRingBytes - 1U;
    }
    size_t avail = ring_free();
    if (avail < len) {
        size_t evict = len - avail;
        g_droppedBytes = g_droppedBytes + static_cast<uint32_t>(evict);
        g_tail = (g_tail + evict) % kRingBytes;
    }
    for (size_t i = 0; i < len; ++i) {
        size_t h = g_head;
        g_ring[h] = buf[i];
        g_head = (h + 1U) % kRingBytes;
    }
    size_t used_now = ring_used();
    if (used_now > g_highWater) {
        g_highWater = static_cast<uint32_t>(used_now);
    }
}

// Ring-health observability getters (council 2026-05-16, mandatory).
// Defined inside the anonymous namespace block so they can read the
// static volatile counters in target_sink. Declared extern "C" with
// `__attribute__((used))` so the symbols are emitted with their
// rc_log.h signatures despite living in an anonymous namespace.
extern "C" __attribute__((used))
uint32_t rc_log_dropped_bytes(void) {
    return target_sink::g_droppedBytes;
}
extern "C" __attribute__((used))
uint32_t rc_log_high_water(void) {
    return target_sink::g_highWater;
}
extern "C" __attribute__((used))
uint32_t rc_log_pending_bytes(void) {
    return static_cast<uint32_t>(target_sink::ring_used());
}
#endif

// Handle one % spec at *p (caller skipped the '%'). Advances *p past the
// conversion char. Returns true if the buffer overflowed and the caller's
// loop should stop. args MUST be passed by reference so format_conversion's
// va_arg calls advance the caller's iterator (mirrors format_conversion).
void stamp_trunc_marker(etl::istring& out) {
    while (out.size() + kTruncMarkerLen > out.capacity() && out.size() > 0U) {
        out.pop_back();
    }
    if (out.size() + kTruncMarkerLen <= out.capacity()) {
        out.append(kTruncMarker, kTruncMarkerLen);
    }
}

bool handle_percent_token(etl::istring& out, const char** p, va_list& args) {
    ParsedSpec spec = parse_spec(p);
    if (spec.conversion == '\0') {
        return buffer_append(out, "%", 1U);
    }
    if (!format_conversion(out, spec, args)) {
        char tmp[3] = { '%', spec.conversion, '\0' };
        if (buffer_append(out, tmp, 2U)) { return true; }
    }
    if (out.size() + kTruncMarkerLen > out.capacity() ||
        out.size() == out.capacity()) {
        stamp_trunc_marker(out);
        return true;
    }
    return false;
}

// Shared parse+format loop for rc_log (CDC sink) and rc_snprintf (buf sink).
// SysV x86-64 defines va_list as __va_list_tag[1]. A by-value parameter
// decays to a pointer and cannot bind to va_list&. This parameter is a
// reference so the caller's array binds. va_copy makes a real array
// object for the helpers to advance. The caller's list stays for va_end.
void format_into(etl::istring& out, const char* fmt, va_list& args) {
    va_list local_args;
    va_copy(local_args, args);
    const char* p = fmt;
    while (*p != '\0') {
        if (*p == '%' && *(p + 1) != '\0') {
            ++p;
            if (handle_percent_token(out, &p, local_args)) { break; }
        } else {
            if (buffer_append(out, p, 1U)) { break; }
            ++p;
        }
    }
    va_end(local_args);
}

}  // namespace (anonymous)

namespace rc {

void rc_log(const char* fmt, ...) {
    etl::string<kRcLogBufferBytes> buf;
    va_list args;
    va_start(args, fmt);
    format_into(buf, fmt, args);
    va_end(args);
    // Drain runs from qv_idle_bridge; see rc_log.h + LL Entry 39.
    emit(buf.data(), buf.size());
}

constexpr size_t kRcSnprintfMaxBytes = 256U;

size_t rc_snprintf(char* buf, size_t n, const char* fmt, ...) {
    if (buf == nullptr || n == 0U) {
        return 0U;
    }
    etl::string<kRcSnprintfMaxBytes> work;
    va_list args;
    va_start(args, fmt);
    format_into(work, fmt, args);
    va_end(args);

    // Copy into caller buffer, truncating at n-1 to leave room for NUL.
    size_t writable = (work.size() < (n - 1U)) ? work.size() : (n - 1U);
    if (writable > 0U) {
        memcpy(buf, work.data(), writable);
    }
    buf[writable] = '\0';
    return writable;
}

void strbuf_init(strbuf* sb, char* buf, size_t cap) {
    sb->buf = buf;
    sb->cap = cap;
    sb->pos = 0U;
    sb->overflow = (buf == nullptr || cap == 0U);
    if (!sb->overflow) {
        buf[0] = '\0';
    }
}

void strbuf_printf(strbuf* sb, const char* fmt, ...) {
    if (sb == nullptr) {
        return;
    }
    if (sb->buf == nullptr || sb->cap == 0U) {
        sb->overflow = true;
        return;
    }
    if (sb->overflow) {
        return;
    }
    if (sb->pos + 1U >= sb->cap) {
        sb->overflow = true;
        return;
    }
    etl::string<kRcSnprintfMaxBytes> work;
    va_list args;
    va_start(args, fmt);
    format_into(work, fmt, args);
    va_end(args);

    size_t remaining = sb->cap - sb->pos - 1U;
    size_t writable = (work.size() < remaining) ? work.size() : remaining;
    if (writable > 0U) {
        memcpy(sb->buf + sb->pos, work.data(), writable);
        sb->pos += writable;
    }
    sb->buf[sb->pos] = '\0';
    if (writable < work.size()) {
        sb->overflow = true;
    }
}

}  // namespace rc

// ===========================================================================
// Sink drain — called by Core 0's main loop after tud_task to flush the ring
// into USB CDC. Non-blocking; only writes what the CDC has room for.
// ===========================================================================
#ifndef ROCKETCHIP_HOST_TEST
static bool g_cdc_hold = false;
static bool g_cdc_hold_binary = false;

extern "C" void rc_log_hold_cdc(int hold) {
    g_cdc_hold = (hold != 0);
}

extern "C" void rc_log_hold_cdc_binary(int hold) {
    g_cdc_hold_binary = (hold != 0);
}

extern "C" void rc_log_drain_to_cdc(void) {
    using namespace target_sink;
    if (g_cdc_hold || g_cdc_hold_binary) {
        return;
    }
    // Ring-empty fast path: when called from qv_idle_bridge every
    // idle tick, the ring is empty most of the time. Skip all
    // TinyUSB calls in that case to avoid mutex/IRQ contention with
    // the SDK's stdio_usb background task. Empirically required
    // 2026-05-16: every-idle-tick TinyUSB calls were correlated with
    // Core 1's I2C transactions failing (ICM-20948 stopped ACKing
    // mid-session). Reading two volatile size_t and comparing is
    // ~3 cycles, vs ~hundreds of cycles for a tud_cdc_* call.
    if (g_head == g_tail) {
        return;
    }
    // Hold-on-disconnect: if host hasn't opened the port + asserted
    // DTR yet, leave bytes in the ring. emit() applies drop-oldest
    // when the ring fills, so the most-recent boot output is what
    // the host sees on first attach. Returning early here (instead
    // of discarding s_tail = s_head) is the change that fixes boot
    // output loss.
    if (!tud_cdc_connected()) {
        return;
    }
    bool wrote_any = false;
    size_t cdc_avail = tud_cdc_write_available();
    while (cdc_avail > 0U && ring_used() > 0U) {
        size_t t = g_tail;
        // Compute contiguous span from tail to either head or end-of-ring
        size_t end = (g_head < t) ? kRingBytes : g_head;
        size_t span = end - t;
        if (span > cdc_avail) { span = cdc_avail; }
        // Cast away volatile for the const-data read; safe because we're the
        // only consumer and the bytes have been written by emit() already.
        uint32_t written = tud_cdc_write(const_cast<const char*>(reinterpret_cast<const volatile char*>(&g_ring[t])),
                                         static_cast<uint32_t>(span));
        if (written > 0U) {
            g_tail = (t + written) % kRingBytes;
            cdc_avail -= written;
            wrote_any = true;
        }
        if (written < span) { break; }  // CDC stalled — yield to next drain tick
    }
    // Push the TinyUSB TX FIFO toward the wire. Per pico SDK's
    // stdio_usb_out_chars pattern (sdk/2.2.0/.../stdio_usb.c:113).
    // tud_task() itself is driven by the SDK's IRQ-driven background
    // task (PICO_STDIO_USB_ENABLE_IRQ_BACKGROUND_TASK=1 by default),
    // so we don't call tud_task() here — that would race the SDK's
    // own mutex-protected invocation. tud_cdc_write_flush() is
    // thread-safe and just schedules the FIFO for transmission.
    if (wrote_any) {
        tud_cdc_write_flush();
    }
}
#endif

// ===========================================================================
// Host-test capture API — only compiled in ROCKETCHIP_HOST_TEST builds.
// ===========================================================================
#ifdef ROCKETCHIP_HOST_TEST
namespace rc {
namespace rc_log_test {
extern "C" const char* host_capture_data() { return ::host_test::s_capture; }
extern "C" size_t host_capture_size() { return ::host_test::s_capture_len; }
extern "C" void host_capture_reset() { ::host_test::s_capture_len = 0; }
}
}
// Host stubs for ring-health getters (no real ring on host).
extern "C" uint32_t rc_log_dropped_bytes(void) { return 0U; }
extern "C" uint32_t rc_log_high_water(void) { return 0U; }
extern "C" uint32_t rc_log_pending_bytes(void) { return 0U; }
extern "C" void rc_log_hold_cdc(int) {}
extern "C" void rc_log_hold_cdc_binary(int) {}
#endif
