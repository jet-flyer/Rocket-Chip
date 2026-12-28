// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Host test: menu engine (stack + ActionId). No Pico/QP.
#include <gtest/gtest.h>

#include "cli/cli_engine.h"
#include "cli/cli_menus.h"

using rc::cli::ActionId;
using rc::cli::Engine;
using rc::cli::Event;
using rc::cli::find;
using rc::cli::Gate;
using rc::cli::Item;
using rc::cli::MenuId;
using rc::cli::kEsc;
using rc::cli::kStationItemCount;
using rc::cli::kStationItems;
using rc::cli::kVehicleItemCount;
using rc::cli::kVehicleItems;
using rc::cli::init;
using rc::cli::on_key;
using rc::cli::top;

TEST(CliEngine, VehicleMainPreflightAndCalPush) {
    Engine e{};
    init(e);
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'p');
    EXPECT_EQ(r.ev, Event::kAction);
    EXPECT_EQ(r.act, ActionId::kPreflight);
    EXPECT_EQ(top(e), MenuId::kMain);

    r = on_key(e, kVehicleItems, kVehicleItemCount, 'c');
    EXPECT_EQ(r.ev, Event::kPushed);
    EXPECT_EQ(top(e), MenuId::kCal);

    r = on_key(e, kVehicleItems, kVehicleItemCount, 'g');
    EXPECT_EQ(r.ev, Event::kAction);
    EXPECT_EQ(r.act, ActionId::kCalGyro);

    r = on_key(e, kVehicleItems, kVehicleItemCount, 'x');
    EXPECT_EQ(r.ev, Event::kPopped);
    EXPECT_EQ(top(e), MenuId::kMain);
}

#if defined(ROCKETCHIP_DEV_MODE)
TEST(CliEngine, VehicleFlightHasInjectWhenDevCompiled) {
    Engine e{};
    init(e);
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'v');
    EXPECT_EQ(r.act, ActionId::kDevModeToggle);
    on_key(e, kVehicleItems, kVehicleItemCount, 'f');
    EXPECT_EQ(top(e), MenuId::kFlight);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'l');
    EXPECT_EQ(r.act, ActionId::kInjectLaunch);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'n');
    EXPECT_EQ(r.act, ActionId::kInjectLanding);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'a');
    EXPECT_EQ(r.act, ActionId::kFlightArm);
    on_key(e, kVehicleItems, kVehicleItemCount, 'z');
    on_key(e, kVehicleItems, kVehicleItemCount, 'c');
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'r');
    EXPECT_EQ(r.act, ActionId::kCalReset);
}
#else
TEST(CliEngine, VehicleFlightOmitsInjectWhenField) {
    Engine e{};
    init(e);
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'v');
    EXPECT_EQ(r.ev, Event::kUnknown);
    on_key(e, kVehicleItems, kVehicleItemCount, 'f');
    EXPECT_EQ(top(e), MenuId::kFlight);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'l');
    EXPECT_EQ(r.ev, Event::kUnknown);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'a');
    EXPECT_EQ(r.act, ActionId::kFlightArm);
}
#endif

TEST(CliEngine, VehicleSettingsCatalogKeys) {
    Engine e{};
    init(e);
    on_key(e, kVehicleItems, kVehicleItemCount, 's');
    EXPECT_EQ(top(e), MenuId::kSettings);
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'l');
    EXPECT_EQ(r.act, ActionId::kCatalogList);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'n');
    EXPECT_EQ(r.act, ActionId::kCatalogNavNext);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'f');
    EXPECT_EQ(r.act, ActionId::kCatalogFskNext);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'm');
    EXPECT_EQ(r.act, ActionId::kCatalogModemLora);
    r = on_key(e, kVehicleItems, kVehicleItemCount, kEsc);
    EXPECT_EQ(r.ev, Event::kPopped);
    EXPECT_EQ(top(e), MenuId::kMain);
}

TEST(CliEngine, StationHasNoCalAndZReturnsPadAction) {
    Engine e{};
    init(e);
    auto r = on_key(e, kStationItems, kStationItemCount, 'f');
    EXPECT_EQ(r.ev, Event::kUnknown);
    r = on_key(e, kStationItems, kStationItemCount, 'a');
    EXPECT_EQ(r.act, ActionId::kStationArmConfirm);
    r = on_key(e, kStationItems, kStationItemCount, 'X');
    EXPECT_EQ(r.act, ActionId::kStationDisarm);
    r = on_key(e, kStationItems, kStationItemCount, 'z');
    EXPECT_EQ(r.act, ActionId::kReturnPad);
}

TEST(CliEngine, StationClockAndGpsAreSubmenus) {
    Engine e{};
    init(e);
    auto r = on_key(e, kStationItems, kStationItemCount, 'c');
    EXPECT_EQ(r.ev, Event::kPushed);
    EXPECT_EQ(top(e), MenuId::kClock);
    r = on_key(e, kStationItems, kStationItemCount, 'n');
    EXPECT_EQ(r.act, ActionId::kTMinusMinutes);
    r = on_key(e, kStationItems, kStationItemCount, 't');
    EXPECT_EQ(r.act, ActionId::kTMinusZulu);
    r = on_key(e, kStationItems, kStationItemCount, 'c');
    EXPECT_EQ(r.act, ActionId::kTMinusClear);
    r = on_key(e, kStationItems, kStationItemCount, 'z');
    EXPECT_EQ(r.ev, Event::kPopped);
    EXPECT_EQ(top(e), MenuId::kMain);

    r = on_key(e, kStationItems, kStationItemCount, 'd');
    EXPECT_EQ(r.ev, Event::kUnknown);
    r = on_key(e, kStationItems, kStationItemCount, 'g');
    EXPECT_EQ(r.ev, Event::kPushed);
    EXPECT_EQ(top(e), MenuId::kGps);
    r = on_key(e, kStationItems, kStationItemCount, 's');
    EXPECT_EQ(r.act, ActionId::kStationGps);
    r = on_key(e, kStationItems, kStationItemCount, 'd');
    EXPECT_EQ(r.act, ActionId::kStationDistance);
}

TEST(CliEngine, VehicleDebugHasI2cKeysNoStationCalOrFlight) {
    Engine e{};
    init(e);
#if defined(ROCKETCHIP_DEV_MODE)
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'q');
    EXPECT_EQ(r.ev, Event::kPushed);
    EXPECT_EQ(top(e), MenuId::kDebug);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'i');
    EXPECT_EQ(r.act, ActionId::kDebugI2cScan);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'k');
    EXPECT_EQ(r.act, ActionId::kDebugI2cQuiesce);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'u');
    EXPECT_EQ(r.act, ActionId::kDebugI2cPark);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'j');
    EXPECT_EQ(r.act, ActionId::kDebugDioToggle);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'n');
    EXPECT_EQ(r.act, ActionId::kDebugFifoDepth);
    r = on_key(e, kVehicleItems, kVehicleItemCount, 'p');
    EXPECT_EQ(r.act, ActionId::kDebugRfKill);
#else
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'q');
    EXPECT_EQ(r.ev, Event::kUnknown);
    EXPECT_EQ(top(e), MenuId::kMain);
    for (size_t i = 0; i < kVehicleItemCount; ++i) {
        EXPECT_NE(kVehicleItems[i].menu, MenuId::kDebug);
    }
#endif

    Engine s{};
    init(s);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'c').ev, Event::kPushed);
    EXPECT_EQ(top(s), MenuId::kClock);
    on_key(s, kStationItems, kStationItemCount, 'z');
    EXPECT_EQ(top(s), MenuId::kMain);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'f').ev, Event::kUnknown);
#if defined(ROCKETCHIP_DEV_MODE)
    on_key(s, kStationItems, kStationItemCount, 'q');
    EXPECT_EQ(top(s), MenuId::kDebug);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'i').act,
              ActionId::kDebugI2cScan);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'r').act,
              ActionId::kDebugRfRates);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'e').ev, Event::kUnknown);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'j').act,
              ActionId::kDebugDioToggle);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'n').act,
              ActionId::kDebugFifoDepth);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'p').act,
              ActionId::kDebugRfKill);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'b').act,
              ActionId::kDebugBootHw);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'k').act,
              ActionId::kDebugI2cQuiesce);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'u').act,
              ActionId::kDebugI2cPark);
#else
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'q').ev, Event::kUnknown);
    EXPECT_EQ(top(s), MenuId::kMain);
    for (size_t i = 0; i < kStationItemCount; ++i) {
        EXPECT_NE(kStationItems[i].menu, MenuId::kDebug);
    }
#endif
}

#if defined(ROCKETCHIP_DEV_MODE)
TEST(CliEngine, DebugOForcesOneTxTimeout) {
    EXPECT_EQ(kVehicleItemCount, 71u);
    Engine e{};
    init(e);
    on_key(e, kVehicleItems, kVehicleItemCount, 'q');
    EXPECT_EQ(top(e), MenuId::kDebug);
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'y'), nullptr);
    const Item* xip_it = find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'x');
    ASSERT_NE(xip_it, nullptr);
    EXPECT_EQ(xip_it->act, ActionId::kDebugCore1XipTrap);
    EXPECT_EQ(xip_it->gate, Gate::kDevRuntime);
    const Item* it = find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'o');
    ASSERT_NE(it, nullptr);
    EXPECT_EQ(it->act, ActionId::kForceTxTimeout);
    EXPECT_EQ(it->gate, Gate::kDevRuntime);
    const auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'o');
    EXPECT_EQ(r.ev, Event::kAction);
    EXPECT_EQ(r.act, ActionId::kForceTxTimeout);

    const Item* log_it = find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'l');
    ASSERT_NE(log_it, nullptr);
    EXPECT_EQ(log_it->act, ActionId::kDebugLogToggle);
    EXPECT_EQ(log_it->gate, Gate::kDevRuntime);
}
#else
TEST(CliEngine, FieldDebugHasNoForceTxTimeout) {
    EXPECT_EQ(kVehicleItemCount, 40u);
    Engine e{};
    init(e);
    EXPECT_EQ(on_key(e, kVehicleItems, kVehicleItemCount, 'q').ev, Event::kUnknown);
    EXPECT_EQ(top(e), MenuId::kMain);
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'o'), nullptr);
}
#endif

#if defined(ROCKETCHIP_DEV_MODE)
TEST(CliEngine, StationDebugOForcesOneTxTimeout) {
    Engine e{};
    init(e);
    on_key(e, kStationItems, kStationItemCount, 'q');
    EXPECT_EQ(top(e), MenuId::kDebug);
    const Item* it = find(kStationItems, kStationItemCount, MenuId::kDebug, 'o');
    ASSERT_NE(it, nullptr);
    EXPECT_EQ(it->act, ActionId::kForceTxTimeout);
    EXPECT_EQ(it->gate, Gate::kDevRuntime);
    const auto r = on_key(e, kStationItems, kStationItemCount, 'o');
    EXPECT_EQ(r.ev, Event::kAction);
    EXPECT_EQ(r.act, ActionId::kForceTxTimeout);
}
#else
TEST(CliEngine, FieldStationDebugHasNoForceTxTimeout) {
    Engine e{};
    init(e);
    EXPECT_EQ(on_key(e, kStationItems, kStationItemCount, 'q').ev, Event::kUnknown);
    EXPECT_EQ(top(e), MenuId::kMain);
    EXPECT_EQ(find(kStationItems, kStationItemCount, MenuId::kDebug, 'o'), nullptr);
}
#endif

#if defined(ROCKETCHIP_DEV_MODE)
TEST(CliEngine, DebugWPrintsFlashStallBothRoles) {
    Engine e{};
    init(e);
    on_key(e, kVehicleItems, kVehicleItemCount, 'q');
    EXPECT_EQ(top(e), MenuId::kDebug);
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, 'w');
    EXPECT_EQ(r.ev, Event::kAction);
    EXPECT_EQ(r.act, ActionId::kDebugFlashStall);
    // Scratch toggle is 'f' and only in ROCKETCHIP_FLASH_STALL_SCRATCH builds.
    // Debug 'j' is the DIO jumper check, and only in ROCKETCHIP_DEV_MODE.
    const Item* jkey = find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'j');
    ASSERT_NE(jkey, nullptr);
    EXPECT_EQ(jkey->act, ActionId::kDebugDioToggle);

    Engine s{};
    init(s);
    on_key(s, kStationItems, kStationItemCount, 'q');
    EXPECT_EQ(top(s), MenuId::kDebug);
    r = on_key(s, kStationItems, kStationItemCount, 'w');
    EXPECT_EQ(r.ev, Event::kAction);
    EXPECT_EQ(r.act, ActionId::kDebugFlashStall);
}
#else
TEST(CliEngine, FieldDebugOmitsFlashStallAndDioToggle) {
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'w'), nullptr);
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'j'), nullptr);
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'p'), nullptr);
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'm'), nullptr);
    EXPECT_EQ(find(kStationItems, kStationItemCount, MenuId::kDebug, 'w'), nullptr);
    EXPECT_EQ(find(kStationItems, kStationItemCount, MenuId::kDebug, 'p'), nullptr);
    EXPECT_EQ(find(kStationItems, kStationItemCount, MenuId::kDebug, 'm'), nullptr);
}
#endif

TEST(CliEngine, HelpIsNotAPush) {
    Engine e{};
    init(e);
    auto r = on_key(e, kVehicleItems, kVehicleItemCount, '?');
    EXPECT_EQ(r.ev, Event::kHelp);
    EXPECT_EQ(top(e), MenuId::kMain);
}

TEST(CliEngine, StationSettingsHasQueryAndSetRadioKeys) {
    Engine s{};
    init(s);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 's').ev, Event::kPushed);
    EXPECT_EQ(top(s), MenuId::kSettings);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'q').act,
              ActionId::kQueryVehicleRadio);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'r').act,
              ActionId::kSetVehicleRadio);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'f').act,
              ActionId::kCatalogFskNext);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'm').act,
              ActionId::kCatalogModemLora);

    Engine v{};
    init(v);
    EXPECT_EQ(on_key(v, kVehicleItems, kVehicleItemCount, 's').ev, Event::kPushed);
    EXPECT_EQ(top(v), MenuId::kSettings);
    EXPECT_EQ(on_key(v, kVehicleItems, kVehicleItemCount, 'q').ev, Event::kUnknown);
    EXPECT_EQ(on_key(v, kVehicleItems, kVehicleItemCount, 'r').ev, Event::kUnknown);
}

#if defined(ROCKETCHIP_DEV_MODE)
TEST(CliEngine, DebugTControlsScTraceBothRoles) {
    Engine v{};
    init(v);
    on_key(v, kVehicleItems, kVehicleItemCount, 'q');
    const Item* vt = find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 't');
    ASSERT_NE(vt, nullptr);
    EXPECT_EQ(vt->act, ActionId::kDebugScTrace);
    EXPECT_EQ(vt->gate, Gate::kNone);
    const auto vr = on_key(v, kVehicleItems, kVehicleItemCount, 't');
    EXPECT_EQ(vr.ev, Event::kAction);
    EXPECT_EQ(vr.act, ActionId::kDebugScTrace);

    Engine s{};
    init(s);
    on_key(s, kStationItems, kStationItemCount, 'q');
    const Item* st = find(kStationItems, kStationItemCount, MenuId::kDebug, 't');
    ASSERT_NE(st, nullptr);
    EXPECT_EQ(st->act, ActionId::kDebugScTrace);
    EXPECT_EQ(st->gate, Gate::kNone);
    const auto sr = on_key(s, kStationItems, kStationItemCount, 't');
    EXPECT_EQ(sr.ev, Event::kAction);
    EXPECT_EQ(sr.act, ActionId::kDebugScTrace);

    const Item* vc = find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'c');
    ASSERT_NE(vc, nullptr);
    EXPECT_EQ(vc->act, ActionId::kDebugTimeDist);
    EXPECT_EQ(on_key(v, kVehicleItems, kVehicleItemCount, 'c').act,
              ActionId::kDebugTimeDist);

    const Item* sc = find(kStationItems, kStationItemCount, MenuId::kDebug, 'c');
    ASSERT_NE(sc, nullptr);
    EXPECT_EQ(sc->act, ActionId::kDebugTimeDist);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'c').act,
              ActionId::kDebugTimeDist);

    const Item* vm = find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'm');
    ASSERT_NE(vm, nullptr);
    EXPECT_EQ(vm->act, ActionId::kDebugFecBench);
    EXPECT_EQ(on_key(v, kVehicleItems, kVehicleItemCount, 'm').act,
              ActionId::kDebugFecBench);

    const Item* sm = find(kStationItems, kStationItemCount, MenuId::kDebug, 'm');
    ASSERT_NE(sm, nullptr);
    EXPECT_EQ(sm->act, ActionId::kDebugFecBench);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'm').act,
              ActionId::kDebugFecBench);
}
#else
TEST(CliEngine, FieldDebugHasNoScTrace) {
    Engine v{};
    init(v);
    EXPECT_EQ(on_key(v, kVehicleItems, kVehicleItemCount, 'q').ev, Event::kUnknown);
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 't'), nullptr);
    EXPECT_EQ(find(kVehicleItems, kVehicleItemCount, MenuId::kDebug, 'c'), nullptr);

    Engine s{};
    init(s);
    EXPECT_EQ(on_key(s, kStationItems, kStationItemCount, 'q').ev, Event::kUnknown);
    EXPECT_EQ(find(kStationItems, kStationItemCount, MenuId::kDebug, 't'), nullptr);
    EXPECT_EQ(find(kStationItems, kStationItemCount, MenuId::kDebug, 'c'), nullptr);
}
#endif
