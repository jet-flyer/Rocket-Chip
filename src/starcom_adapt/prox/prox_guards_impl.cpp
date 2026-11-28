// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written hook bodies for the generated Prox machine (src/starcom_adapt/prox_gen). All guards. A guard reads MacSession only and changes nothing.
// One book reference per hook, as a comment. Do not edit prox_gen. A new or renamed hook is a link error here.

#include "ProxImpl.h"

#include "starcom/ccsds/mac.h"

namespace sc = starcom::ccsds;

namespace {

sc::MacSession& mac(ProxImpl* self) noexcept {
  return *static_cast<sc::MacSession*>(self->mac);
}

}  // namespace

extern "C" {

// E39, 211.0-B-6 Table 6-10 p.6-28: [Y==0 && NEED_PLCW==false && X!=1 && X!=4]
bool ProxImpl_E39_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 0 && !m.need_plcw && m.x != 1 && m.x != 4;
}

// E42, 211.0-B-6 Table 6-10 p.6-28: [Y==0]
bool ProxImpl_E42_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 0;
}

// E43, 211.0-B-6 Table 6-10 p.6-28: [Y!=2]
bool ProxImpl_E43_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y != 2;
}

// E44, 211.0-B-6 Table 6-10 p.6-28: [CarrierLock==true]
bool ProxImpl_E44_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.carrier_acquired;
}

// E45, 211.0-B-6 Table 6-10 p.6-28: [CarrierLock==true]
bool ProxImpl_E45_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.carrier_acquired;
}

// E46, 211.0-B-6 Table 6-10 p.6-28: [Y!=3]
bool ProxImpl_E46_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y != 3;
}

// E48, 211.0-B-6 Table 6-10 p.6-28: [CarrierLock==false]
bool ProxImpl_E48_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return !m.carrier_acquired;
}

// E50, 211.0-B-6 Table 6-10 p.6-28: [CarrierLock==false]
bool ProxImpl_E50_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return !m.carrier_acquired;
}

// E62, 211.0-B-6 Table 6-11 p.6-30: [state!=S50 && Y==0]
bool ProxImpl_E62_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.state != sc::MacState::s50 && m.y == 0;
}

// PA2, project addition (CONFORMANCE C8): [Y!=0]
bool ProxImpl_PA2_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y != 0;
}

// E63, 211.0-B-6 Table 6-11 p.6-30: [Y==0]
bool ProxImpl_E63_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 0;
}

// E65, 211.0-B-6 Table 6-11 p.6-30: [Y==2 && X!=1 && X!=4]
bool ProxImpl_E65_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 2 && m.x != 1 && m.x != 4;
}

// E66, 211.0-B-6 Table 6-11 p.6-30: [Y==2]
bool ProxImpl_E66_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 2;
}

// E67, 211.0-B-6 Table 6-11 p.6-30: [Y==2]
bool ProxImpl_E67_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 2;
}

// E68, 211.0-B-6 Table 6-11 p.6-30: [Y==3]
bool ProxImpl_E68_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.y == 3;
}

// E51, 211.0-B-6 Table 6-12 p.6-30: [X==0]
bool ProxImpl_E51_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 0;
}

// E52, 211.0-B-6 Table 6-12 p.6-30: [X==3]
bool ProxImpl_E52_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 3;
}

// E53, 211.0-B-6 Table 6-12 p.6-30: [X==1]
bool ProxImpl_E53_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 1;
}

// E55, 211.0-B-6 Table 6-12 p.6-31: [X==4]
bool ProxImpl_E55_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 4;
}

// E56, 211.0-B-6 Table 6-12 p.6-31: [X==5]
bool ProxImpl_E56_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 5;
}

// E58, 211.0-B-6 Table 6-12 p.6-31: [X==2]
bool ProxImpl_E58_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 2;
}

// E59, 211.0-B-6 Table 6-12 p.6-31: [X==0]
bool ProxImpl_E59_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 0;
}

// E60, 211.0-B-6 Table 6-12 p.6-31: [X==1]
bool ProxImpl_E60_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return m.x == 1;
}

// PA1, project addition (CONFORMANCE C5): [(Y==2 || Y==3) && CALLER==true]
bool ProxImpl_PA1_S80_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return (m.y == 2 || m.y == 3) && m.role == sc::MacRole::caller;
}

// PA1, project addition (CONFORMANCE C5): [(Y==2 || Y==3) && CALLER==false]
bool ProxImpl_PA1_S2_guard(ProxImpl* self) {
  const sc::MacSession& m = mac(self);
  return (m.y == 2 || m.y == 3) && m.role != sc::MacRole::caller;
}

}  // extern "C"
