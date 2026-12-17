// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Radio driver top edge: CCSDS 211.1-B-4 §3.2 (Figure 3-1).
//
// Four control variables go down from the MAC sublayer to the physical layer:
// MODE, DUPLEX, TRANSMIT and MODULATION. Two signals come up:
// CARRIER_ACQUIRED and SYMBOL_INLOCK_STATUS. The transmitter state follows
// Table 3-2 and the receiver state follows Table 3-3.
//
// Stand-ins (project substitutions, item 3 plan rows C2, C3, C4, C6). This
// header names no chip register: the radio driver maps its modem onto
// ModemSample (on the SX1276, sx1276_{lora,fsk}_read_modem_sample), and everything above
// the driver uses only ModemSample.
// - C2: CARRIER_ACQUIRED from ModemSample::carrier_seen.
// - C3: SYMBOL_INLOCK_STATUS from ModemSample::lock_seen, with header_seen
//   as fallback. A received packet (packet_ok) also proves both: the modem
//   cannot decode a packet without them.
// - C4: carrier loss is a timeout. CARRIER_ACQUIRED goes false
//   (211.1-B-4 §3.2.3.3.2) after a set time with no carrier evidence.
// - C6: the Table 3-2 carrier-only state (TRANSMIT on, MODULATION false)
//   cannot be radiated on LoRa. It reports TxState::carrier_only so the
//   caller can see it; the LoRa transmitter treats it as on with no frame.
//
// Pure logic, no SPI and no SDK calls, and no radio type: the driver
// (sx1276) and the MAC adapter (byte_pump) both include it. Host tests too.

#ifndef ROCKETCHIP_RADIO_TOP_EDGE_H
#define ROCKETCHIP_RADIO_TOP_EDGE_H

#include <stdint.h>

namespace rc::radio_top {

// 211.0-B-6 MODE values (the MAC's MODE control variable).
enum class Mode : uint8_t {
    inactive = 0,
    connecting_l,
    connecting_t,
    active,
};

// 211.0-B-6 DUPLEX values (the MAC's DUPLEX control variable).
enum class Duplex : uint8_t {
    full = 0,
    half,
    simplex_transmit,
    simplex_receive,
};

// The four 211.1-B-4 §3.2 control variables. No member initializers, so the
// type stays trivial (the radio AO clears its state with memset). Zeroed or
// value-initialized ({}) it is MODE inactive: transmitter and receiver off.
struct Controls {
    Mode mode;
    Duplex duplex;
    bool transmit;
    bool modulation;
};

// 211.1-B-4 Table 3-2 transmitter states.
enum class TxState : uint8_t {
    off = 0,
    carrier_only,  // TRANSMIT on, MODULATION false (C6 on LoRa)
    modulated,     // TRANSMIT on, MODULATION true
};

// 211.1-B-4 Table 3-2.
constexpr TxState transmitter_state(Controls const& c) noexcept {
    if (c.mode == Mode::inactive || !c.transmit) {
        return TxState::off;
    }
    return c.modulation ? TxState::modulated : TxState::carrier_only;
}

// 211.1-B-4 Table 3-3.
constexpr bool receiver_on(Controls const& c) noexcept {
    if (c.mode == Mode::inactive) {
        return false;
    }
    switch (c.duplex) {
    case Duplex::full:
    case Duplex::simplex_receive:
        return true;
    case Duplex::simplex_transmit:
        return false;
    case Duplex::half:
    default:
        return !c.transmit;
    }
}

// W4. Table 3-3 (211.1-B-4 §3.2.3.1): half duplex, TRANSMIT on means the
// receiver is off, so CARRIER_ACQUIRED (§3.2.3.3.2) and SYMBOL_INLOCK_STATUS
// (§3.2.3.4.2) cannot be true. Any MODE but inactive (the MAC drives TRANSMIT
// in the connecting modes too).
constexpr bool receiver_off_for_transmit(Controls const& c) noexcept {
    return (c.mode != Mode::inactive) && (c.duplex == Duplex::half) &&
           c.transmit;
}

// C6: LoRa cannot radiate a carrier with no data.
constexpr bool lora_supports(Controls const& c) noexcept {
    return transmitter_state(c) != TxState::carrier_only;
}

// One poll of the receiver status (C2, C3), or one received packet, in
// modem-neutral terms. This is the FSK seam: a later SX1276 FSK modem, packet
// or continuous mode, fills the same fields from its own registers in the
// driver, and nothing above the driver changes.
//
// Chip mapping (driver side, sx1276_lora_read_modem_sample):
//   field          SX1276 LoRa (in use)              SX1276 FSK (not built)
//   carrier_seen   RegModemStat 0x18 bit 0           RegIrqFlags1 0x3E bit 1
//                  'signal detected'                 PreambleDetect (0x02)
//   lock_seen      RegModemStat bit 1                RegIrqFlags1 bit 0
//                  'signal synchronized'             SyncAddressMatch (0x01)
//   header_seen    RegIrqFlags 0x12 ValidHeader      none (no header IRQ):
//                  (0x10)                            stays false
//   packet_ok      RxDone with no PayloadCrcErr      PayloadReady (CrcOk);
//                  (frame path)                      none in continuous mode
//   header_count   RegRxHeaderCnt 0x14/0x15 delta    0 (no such counter)
//   packet_count   RegRxPacketCnt 0x16/0x17 delta    driver-counted
//                                                    PayloadReady, packet mode
//                                                    only; 0 in continuous
// FSK continuous mode has no packets and no chip CRC: only carrier_seen and
// lock_seen can be set there (Rev. 4 RegIrqFlags1 p.104; SyncAddressMatch
// needs the sync word detector on).
//
// The counts are bookkeeping, not evidence: the driver can hand on counts it
// folded before a mode change (a send, a retune), so they may be late. Only
// the flags feed CARRIER_ACQUIRED and SYMBOL_INLOCK_STATUS.
struct ModemSample {
    bool carrier_seen = false;   // C2
    bool lock_seen = false;      // C3
    bool header_seen = false;    // C3 fallback
    bool packet_ok = false;      // a packet was received and its CRC passed
    uint32_t header_count = 0;   // valid headers since the last sample
    uint32_t packet_count = 0;   // valid packets since the last sample
};

// Counts never wrap: they stop at the top.
constexpr uint32_t sat_add(uint32_t a, uint32_t b) noexcept {
    return (b > (UINT32_MAX - a)) ? UINT32_MAX : (a + b);
}

// Evidence seen since the last read. The radio polls more often than the
// MAC owner reads, so flags are OR-ed and counts added until taken.
constexpr ModemSample merge(ModemSample a, ModemSample const& b) noexcept {
    a.carrier_seen = a.carrier_seen || b.carrier_seen;
    a.lock_seen = a.lock_seen || b.lock_seen;
    a.header_seen = a.header_seen || b.header_seen;
    a.packet_ok = a.packet_ok || b.packet_ok;
    a.header_count = sat_add(a.header_count, b.header_count);
    a.packet_count = sat_add(a.packet_count, b.packet_count);
    return a;
}

// Carrier comes before symbol lock (211.1-B-4 §3.2.3.2 NOTE: 'the receiver
// first attempts to lock to the carrier'): any lock evidence is also carrier
// evidence. Counts are not evidence (see ModemSample).
constexpr bool lock_evidence(ModemSample const& s) noexcept {
    return s.lock_seen || s.header_seen || s.packet_ok;
}

constexpr bool carrier_evidence(ModemSample const& s) noexcept {
    return s.carrier_seen || lock_evidence(s);
}

// The two 211.1-B-4 §3.2 signals.
struct Signals {
    bool carrier_acquired = false;
    bool symbol_inlock = false;
};

// Receive counts for one contact: the time on one set of radio settings,
// from one session start to the next (boot, or a re-init after a retune).
// Lets the bench tell whether anything was received on a hop's settings.
struct RxCounts {
    uint32_t headers = 0;  // valid headers
    uint32_t packets = 0;  // valid packets
};

// C2 to C4. Each signal is true from its last evidence until timeout_ms
// has passed with no more evidence. SYMBOL_INLOCK_STATUS is never true
// while CARRIER_ACQUIRED is false. All times come from one clock, the
// caller's.
struct SignalTracker {
    Signals out{};
    uint32_t last_carrier_ms = 0;
    uint32_t last_lock_ms = 0;
    RxCounts contact{};       // this contact so far
    RxCounts last_contact{};  // the contact ended by tracker_close_contact
};

constexpr void tracker_note(SignalTracker& t, ModemSample const& s,
                            uint32_t now_ms) noexcept {
    t.contact.headers = sat_add(t.contact.headers, s.header_count);
    t.contact.packets = sat_add(t.contact.packets, s.packet_count);
    if (carrier_evidence(s)) {
        t.out.carrier_acquired = true;
        t.last_carrier_ms = now_ms;
    }
    if (lock_evidence(s)) {
        t.out.symbol_inlock = true;
        t.last_lock_ms = now_ms;
    }
}

constexpr bool timed_out(uint32_t last_ms, uint32_t now_ms,
                         uint32_t timeout_ms) noexcept {
    const uint32_t gap = (now_ms > last_ms) ? (now_ms - last_ms) : 0U;
    return gap >= timeout_ms;
}

// C4. A timeout of 0 is read as 1 ms, so a signal never sticks.
constexpr void tracker_tick(SignalTracker& t, uint32_t now_ms,
                            uint32_t timeout_ms) noexcept {
    const uint32_t hold = (timeout_ms != 0U) ? timeout_ms : 1U;
    if (t.out.carrier_acquired && timed_out(t.last_carrier_ms, now_ms, hold)) {
        t.out.carrier_acquired = false;
    }
    if (t.out.symbol_inlock && timed_out(t.last_lock_ms, now_ms, hold)) {
        t.out.symbol_inlock = false;
    }
    if (!t.out.carrier_acquired) {
        t.out.symbol_inlock = false;
    }
}

// W4. The receiver went off for our own transmit: both signals are false at
// once, not after a hold. Contact counts stay. They come back only from new
// evidence (tracker_note).
constexpr void tracker_receiver_off(SignalTracker& t) noexcept {
    t.out = Signals{};
}

// Ends the contact: its counts move to last_contact, and the signals and
// the next contact start clear (a new session starts with both false).
constexpr void tracker_close_contact(SignalTracker& t) noexcept {
    const RxCounts ended = t.contact;
    t = SignalTracker{};
    t.last_contact = ended;
}

// W6. A retune inside the session: the counts of the old settings move to
// last_contact and the next contact starts from zero. The signals stay. Old
// evidence times out by C4 (tracker_tick), and the MAC sees that edge as it
// sees any other carrier loss.
constexpr void tracker_roll_contact(SignalTracker& t) noexcept {
    t.last_contact = t.contact;
    t.contact = RxCounts{};
}

}  // namespace rc::radio_top

#endif  // ROCKETCHIP_RADIO_TOP_EDGE_H
