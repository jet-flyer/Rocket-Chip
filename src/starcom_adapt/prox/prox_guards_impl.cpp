// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written hook bodies for the generated Prox machine (src/starcom_adapt/prox_gen). All guards. A guard reads MacSession only and changes nothing.
// Every hook carries its book words as a tag (// <row>: <book text> [ruling <id>: <why>]), checked word for word against the book
// by tools/stars_prox/prox_check.py. Do not edit prox_gen. A new or renamed hook is a link error here.

#include "ProxImpl.h"

#include "starcom/ccsds/mac.h"

namespace sc = starcom::ccsds;

namespace {

sc::MacSession& mac(ProxImpl* self) noexcept {
  return *static_cast<sc::MacSession*>(self->mac);
}

}  // namespace

extern "C" {

// E39: Y = 0 .AND. NEED_PLCW is false | X ≠ 1 .AND. X ≠ 4 [ruling PC1: S50 guard order E53/E55, E65, E39; the X condition is added by the project] [ruling U12b: project choice PC1, the order of the rows in S50]
bool ProxImpl_E39_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 0 && !sc::macNeedPlcw(m) && m.x != 1 && m.x != 4;
}

// E42: Y = 0
bool ProxImpl_E42_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 0;
}

// E43: Y ≠ 2
bool ProxImpl_E43_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y != 2;
}

// E44: Carrier Lock = true [ruling U9: Carrier Lock means CARRIER_ACQUIRED, 211.0-B-6 6.5.2]
bool ProxImpl_E44_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.carrier_acquired;
}

// E45: Carrier Lock = true [ruling U9: Carrier Lock means CARRIER_ACQUIRED, 211.0-B-6 6.5.2]
bool ProxImpl_E45_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.carrier_acquired;
}

// E46: Y ≠ 3
bool ProxImpl_E46_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y != 3;
}

// E48: Carrier Lock = false [ruling U9: Carrier Lock means CARRIER_ACQUIRED, 211.0-B-6 6.5.2]
bool ProxImpl_E48_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return !m.carrier_acquired;
}

// E50: Carrier Lock = false [ruling U9: Carrier Lock means CARRIER_ACQUIRED, 211.0-B-6 6.5.2]
bool ProxImpl_E50_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return !m.carrier_acquired;
}

// E62: Any State other than State S50 Y=0 [ruling U4: means not S50 and Y == 0]
bool ProxImpl_E62_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.state != sc::MacState::s50 && m.y == 0;
}

// PA2: Y ≠ 0 [ruling PA3: Duke 2026-11-28: the refusal also covers S56 with Y = 2 (the press is not held there)]
bool ProxImpl_PA2_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y != 0;
}

// E63: Y = 0 [ruling N3: guard Y = 0, project choice PC2] [ruling PC2: the guard is added by the project, not in the book row]
bool ProxImpl_E63_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 0;
}

// E65: Y = 2 | X ≠ 1 .AND. X ≠ 4 [ruling PC1: S50 guard order E53/E55, E65, E39; the X condition is added by the project]
bool ProxImpl_E65_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 2 && m.x != 1 && m.x != 4;
}

// E66: Y=2 [ruling N6: the result cell repeats the start cell, so no assignment]
bool ProxImpl_E66_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 2;
}

// E67: Y = 2
bool ProxImpl_E67_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 2;
}

// E68: Y=3
bool ProxImpl_E68_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 3;
}

// E51: X=0
bool ProxImpl_E51_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 0;
}

// E52: X=3
bool ProxImpl_E52_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 3;
}

// E53: X = 1
bool ProxImpl_E53_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 1;
}

// E55: X = 4
bool ProxImpl_E55_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 4;
}

// E56: X = 5
bool ProxImpl_E56_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 5;
}

// E58: X = 2
bool ProxImpl_E58_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 2;
}

// E59: X = 0
bool ProxImpl_E59_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 0;
}

// E60: X = 1
bool ProxImpl_E60_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 1;
}

// PA1_S80: Y = 2 .OR. Y = 3 .AND. Role = caller
bool ProxImpl_PA1_S80_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return (m.y == 2 || m.y == 3) && m.role == sc::MacRole::caller;
}

// PA1_S2: Y = 2 .OR. Y = 3 .AND. Role = responder
bool ProxImpl_PA1_S2_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return (m.y == 2 || m.y == 3) && m.role != sc::MacRole::caller;
}

// E83: Role = caller [ruling PA4: Duke 2026-11-28: E83 reconfigures the caller's transceiver; the responder takes PA4 to S2]
bool ProxImpl_E83_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.role == sc::MacRole::caller;
}

// PA4: Role = responder
bool ProxImpl_PA4_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.role != sc::MacRole::caller;
}

}  // extern "C"
