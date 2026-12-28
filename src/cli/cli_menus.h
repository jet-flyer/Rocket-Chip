// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Shallow ops trees. Vehicle and station are different products.
// Debug / inject / cal-reset exist only when ROCKETCHIP_DEV_MODE is compiled
// in; mutators and force-TX still need the runtime `v` toggle on vehicle.
// Digit-RF / LED test stay omitted (probe test_mode, later sitting).
#ifndef ROCKETCHIP_CLI_MENUS_H
#define ROCKETCHIP_CLI_MENUS_H

#include "cli/cli_engine.h"

namespace rc {
namespace cli {

// Vehicle operator console.
inline constexpr Item kVehicleItems[] = {
    // main
    {MenuId::kMain, 'h', true,  "help",           MenuId::kNone,     ActionId::kHelp},
    {MenuId::kMain, '?', false, "help",           MenuId::kNone,     ActionId::kHelp},
    {MenuId::kMain, 'p', true,  "preflight",      MenuId::kNone,     ActionId::kPreflight},
    {MenuId::kMain, 'c', true,  "calibration",    MenuId::kCal,      ActionId::kNone},
    {MenuId::kMain, 'f', true,  "flight",         MenuId::kFlight,   ActionId::kNone},
#if defined(ROCKETCHIP_DEV_MODE)
    {MenuId::kMain, 'q', true,  "debug",          MenuId::kDebug,    ActionId::kNone},
#endif
    {MenuId::kMain, 's', true,  "settings",       MenuId::kSettings, ActionId::kNone},
    {MenuId::kMain, 'b', true,  "beacon",         MenuId::kNone,     ActionId::kBeacon},
    {MenuId::kMain, 't', true,  "radio status",   MenuId::kNone,     ActionId::kRadioStatus},
    {MenuId::kMain, 'g', true,  "list flights",   MenuId::kNone,     ActionId::kListFlights},
    {MenuId::kMain, 'd', true,  "download",       MenuId::kNone,     ActionId::kDownloadFlight},
    {MenuId::kMain, 'l', true,  "log status",     MenuId::kNone,     ActionId::kFlushLog},
    {MenuId::kMain, 'x', false, "erase flights",  MenuId::kNone,     ActionId::kEraseFlights},
#if defined(ROCKETCHIP_DEV_MODE)
    {MenuId::kMain, 'v', true,  "DEV MODE",       MenuId::kNone,     ActionId::kDevModeToggle},
#endif

    // cal
    {MenuId::kCal, 'g', true,  "gyro cal",       MenuId::kNone, ActionId::kCalGyro},
    {MenuId::kCal, 'l', true,  "level cal",      MenuId::kNone, ActionId::kCalLevel},
    {MenuId::kCal, 'b', true,  "baro cal",       MenuId::kNone, ActionId::kCalBaro},
    {MenuId::kCal, 'a', true,  "accel 6-pos",    MenuId::kNone, ActionId::kCalAccel6pos},
    {MenuId::kCal, 'm', true,  "mag cal",        MenuId::kNone, ActionId::kCalMag},
    {MenuId::kCal, 'w', true,  "wizard",         MenuId::kNone, ActionId::kCalWizard},
    {MenuId::kCal, 'v', true,  "save cal",       MenuId::kNone, ActionId::kCalSave},
#if defined(ROCKETCHIP_DEV_MODE)
    {MenuId::kCal, 'r', true,  "reset cal",      MenuId::kNone, ActionId::kCalReset, Gate::kDevRuntime},
#endif
    {MenuId::kCal, 'h', true,  "help",           MenuId::kNone, ActionId::kHelp},
    {MenuId::kCal, '?', false, "help",           MenuId::kNone, ActionId::kHelp},
    {MenuId::kCal, 'x', true,  "back",           MenuId::kNone, ActionId::kBack},
    {MenuId::kCal, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},

    {MenuId::kFlight, 'a', true,  "ARM",            MenuId::kNone, ActionId::kFlightArm},
    {MenuId::kFlight, 'd', true,  "DISARM",         MenuId::kNone, ActionId::kFlightDisarm},
    {MenuId::kFlight, 'x', true,  "ABORT",          MenuId::kNone, ActionId::kFlightAbort},
    {MenuId::kFlight, 'r', true,  "RESET",          MenuId::kNone, ActionId::kFlightReset},
#if defined(ROCKETCHIP_DEV_MODE)
    {MenuId::kFlight, 'l', true,  "inject LAUNCH",  MenuId::kNone, ActionId::kInjectLaunch,  Gate::kDevRuntime},
    {MenuId::kFlight, 'b', true,  "inject BURNOUT", MenuId::kNone, ActionId::kInjectBurnout, Gate::kDevRuntime},
    {MenuId::kFlight, 'p', true,  "inject APOGEE",  MenuId::kNone, ActionId::kInjectApogee,  Gate::kDevRuntime},
    {MenuId::kFlight, 'm', true,  "inject MAIN",    MenuId::kNone, ActionId::kInjectMain,    Gate::kDevRuntime},
    {MenuId::kFlight, 'n', true,  "inject LANDING", MenuId::kNone, ActionId::kInjectLanding, Gate::kDevRuntime},
#endif
    {MenuId::kFlight, 's', true,  "status",         MenuId::kNone, ActionId::kFlightStatus},
    {MenuId::kFlight, 'h', true,  "help",    MenuId::kNone, ActionId::kHelp},
    {MenuId::kFlight, '?', false, "help",    MenuId::kNone, ActionId::kHelp},
    {MenuId::kFlight, 'z', true,  "back",    MenuId::kNone, ActionId::kBack},
    {MenuId::kFlight, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},

#if defined(ROCKETCHIP_DEV_MODE)
    // debug — DEV_MODE images only (whole-menu gated; SAFETY_CRITICAL_FILES.md)
    {MenuId::kDebug, 's', true,  "sensors",    MenuId::kNone, ActionId::kDebugSensors},
    {MenuId::kDebug, 'r', true,  "RF rates",   MenuId::kNone, ActionId::kDebugRfRates},
    {MenuId::kDebug, 'i', true,  "I2C scan",   MenuId::kNone, ActionId::kDebugI2cScan},
    {MenuId::kDebug, 'k', true,  "I2C quiesce+reboot", MenuId::kNone, ActionId::kDebugI2cQuiesce},
    {MenuId::kDebug, 'u', true,  "I2C park (probe flash)", MenuId::kNone, ActionId::kDebugI2cPark},
    {MenuId::kDebug, 'b', true,  "boot/HW",    MenuId::kNone, ActionId::kDebugBootHw},
    {MenuId::kDebug, 'e', false, "ESKF live",  MenuId::kNone, ActionId::kDebugEskfLive},
#if defined(ROCKETCHIP_PIO_BACKUP_TIMER_ENABLED)
    {MenuId::kDebug, 'y', true,  "pyro log",   MenuId::kNone, ActionId::kDebugPyroLog},
#endif
    {MenuId::kDebug, 'd', true,  "diag",       MenuId::kNone, ActionId::kDebugDiag},
    {MenuId::kDebug, 'w', true,  "flash stall", MenuId::kNone, ActionId::kDebugFlashStall},
#if defined(ROCKETCHIP_FLASH_STALL_SCRATCH)
    {MenuId::kDebug, 'f', true,  "scratch loop", MenuId::kNone,
     ActionId::kDebugFlashScratch},
#endif
    {MenuId::kDebug, 'j', true,  "DIO1/DIO2 jumper", MenuId::kNone, ActionId::kDebugDioToggle},
    {MenuId::kDebug, 'n', true,  "Q31 FIFO depth",   MenuId::kNone, ActionId::kDebugFifoDepth},
    {MenuId::kDebug, 'p', true,  "PIO2 RF kill",     MenuId::kNone, ActionId::kDebugRfKill},
    {MenuId::kDebug, 'o', true,  "force 1 TX timeout", MenuId::kNone,
     ActionId::kForceTxTimeout, Gate::kDevRuntime},
    {MenuId::kDebug, 'g', true,  "brief fade 1.2s",    MenuId::kNone,
     ActionId::kDebugBriefFade, Gate::kDevRuntime},
    {MenuId::kDebug, 'l', true,  "log start/stop",     MenuId::kNone,
     ActionId::kDebugLogToggle, Gate::kDevRuntime},
    {MenuId::kDebug, 't', true,  "SC trace",           MenuId::kNone,
     ActionId::kDebugScTrace},
    {MenuId::kDebug, 'c', true,  "time dist/corr",     MenuId::kNone,
     ActionId::kDebugTimeDist},
    {MenuId::kDebug, 'm', true,  "FSK FEC bench",      MenuId::kNone,
     ActionId::kDebugFecBench},
    {MenuId::kDebug, 'x', true,  "Core1 XIP trap",     MenuId::kNone,
     ActionId::kDebugCore1XipTrap, Gate::kDevRuntime},
    {MenuId::kDebug, 'h', true,  "help",       MenuId::kNone, ActionId::kHelp},
    {MenuId::kDebug, '?', false, "help",       MenuId::kNone, ActionId::kHelp},
    {MenuId::kDebug, 'z', true,  "back",       MenuId::kNone, ActionId::kBack},
    {MenuId::kDebug, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},
#endif

    {MenuId::kSettings, 'l', true,  "list catalog", MenuId::kNone, ActionId::kCatalogList},
    {MenuId::kSettings, 'n', true,  "next radio preset", MenuId::kNone, ActionId::kCatalogNavNext},
    {MenuId::kSettings, 'f', true,  "next FSK preset",   MenuId::kNone, ActionId::kCatalogFskNext},
    {MenuId::kSettings, 'm', true,  "LoRa modem preset", MenuId::kNone, ActionId::kCatalogModemLora},
    {MenuId::kSettings, 'h', true,  "help", MenuId::kNone, ActionId::kHelp},
    {MenuId::kSettings, '?', false, "help", MenuId::kNone, ActionId::kHelp},
    {MenuId::kSettings, 'z', true,  "back", MenuId::kNone, ActionId::kBack},
    {MenuId::kSettings, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},
};

inline constexpr size_t kVehicleItemCount =
    sizeof(kVehicleItems) / sizeof(kVehicleItems[0]);

// Station console (after pad 'x'). No cal/flight inject.
inline constexpr Item kStationItems[] = {
    {MenuId::kMain, 'h', true,  "help",         MenuId::kNone,     ActionId::kHelp},
    {MenuId::kMain, '?', false, "help",         MenuId::kNone,     ActionId::kHelp},
    {MenuId::kMain, 'p', true,  "preflight",    MenuId::kNone,     ActionId::kPreflight},
    {MenuId::kMain, 'c', true,  "clock",        MenuId::kClock,    ActionId::kNone},
    {MenuId::kMain, 'g', true,  "gps",          MenuId::kGps,      ActionId::kNone},
    {MenuId::kMain, 't', true,  "radio status", MenuId::kNone,     ActionId::kRadioStatus},
    {MenuId::kMain, 'b', true,  "beacon",       MenuId::kNone,     ActionId::kBeacon},
    {MenuId::kMain, 'a', false, "ARM confirm",  MenuId::kNone,     ActionId::kStationArmConfirm},
    {MenuId::kMain, 'X', false, "DISARM",       MenuId::kNone,     ActionId::kStationDisarm},
    {MenuId::kMain, 'm', true,  "output mode",  MenuId::kNone,     ActionId::kCycleOutputMode},
#if defined(ROCKETCHIP_DEV_MODE)
    {MenuId::kMain, 'q', true,  "debug",        MenuId::kDebug,    ActionId::kNone},
#endif
    {MenuId::kMain, 's', true,  "settings",     MenuId::kSettings, ActionId::kNone},
    {MenuId::kMain, 'z', true,  "pad",          MenuId::kNone,     ActionId::kReturnPad},

    {MenuId::kClock, 'n', true,  "T- in N minutes", MenuId::kNone, ActionId::kTMinusMinutes},
    {MenuId::kClock, 't', true,  "T- at Zulu",      MenuId::kNone, ActionId::kTMinusZulu},
    {MenuId::kClock, 'c', true,  "clear T-",        MenuId::kNone, ActionId::kTMinusClear},
    {MenuId::kClock, 'h', true,  "help",            MenuId::kNone, ActionId::kHelp},
    {MenuId::kClock, '?', false, "help",            MenuId::kNone, ActionId::kHelp},
    {MenuId::kClock, 'z', true,  "back",            MenuId::kNone, ActionId::kBack},
    {MenuId::kClock, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},

    {MenuId::kGps, 's', true,  "station GPS", MenuId::kNone, ActionId::kStationGps},
    {MenuId::kGps, 'd', true,  "distance",    MenuId::kNone, ActionId::kStationDistance},
    {MenuId::kGps, 'h', true,  "help",        MenuId::kNone, ActionId::kHelp},
    {MenuId::kGps, '?', false, "help",        MenuId::kNone, ActionId::kHelp},
    {MenuId::kGps, 'z', true,  "back",        MenuId::kNone, ActionId::kBack},
    {MenuId::kGps, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},

#if defined(ROCKETCHIP_DEV_MODE)
    {MenuId::kDebug, 's', true,  "RX status",  MenuId::kNone, ActionId::kDebugSensors},
    {MenuId::kDebug, 'r', true,  "RF rates",   MenuId::kNone, ActionId::kDebugRfRates},
    {MenuId::kDebug, 'i', true,  "I2C scan",   MenuId::kNone, ActionId::kDebugI2cScan},
    {MenuId::kDebug, 'k', true,  "I2C quiesce+reboot", MenuId::kNone, ActionId::kDebugI2cQuiesce},
    {MenuId::kDebug, 'u', true,  "I2C park (probe flash)", MenuId::kNone, ActionId::kDebugI2cPark},
    {MenuId::kDebug, 'b', true,  "boot/HW",    MenuId::kNone, ActionId::kDebugBootHw},
    {MenuId::kDebug, 'd', true,  "diag",       MenuId::kNone, ActionId::kDebugDiag},
    {MenuId::kDebug, 'w', true,  "flash stall", MenuId::kNone, ActionId::kDebugFlashStall},
    {MenuId::kDebug, 'j', true,  "DIO1/DIO2 jumper", MenuId::kNone, ActionId::kDebugDioToggle},
    {MenuId::kDebug, 'n', true,  "Q31 FIFO depth",   MenuId::kNone, ActionId::kDebugFifoDepth},
    {MenuId::kDebug, 'p', true,  "PIO2 RF kill",     MenuId::kNone, ActionId::kDebugRfKill},
    // W2b (e): the same dev-only item as the vehicle debug menu. The latch fires
    // on the station's next TX start (a pad D DISARM starts one).
    {MenuId::kDebug, 'o', true,  "force 1 TX timeout", MenuId::kNone,
     ActionId::kForceTxTimeout, Gate::kDevRuntime},
    {MenuId::kDebug, 'a', true,  "FSK asym 256k/16k",  MenuId::kNone,
     ActionId::kDebugFskAsym},
    {MenuId::kDebug, 't', true,  "SC trace",           MenuId::kNone,
     ActionId::kDebugScTrace},
    {MenuId::kDebug, 'c', true,  "time dist/corr",     MenuId::kNone,
     ActionId::kDebugTimeDist},
    {MenuId::kDebug, 'm', true,  "FSK FEC bench",      MenuId::kNone,
     ActionId::kDebugFecBench},
    {MenuId::kDebug, 'x', true,  "Core1 XIP trap",     MenuId::kNone,
     ActionId::kDebugCore1XipTrap, Gate::kDevRuntime},
    {MenuId::kDebug, 'h', true,  "help",       MenuId::kNone, ActionId::kHelp},
    {MenuId::kDebug, '?', false, "help",       MenuId::kNone, ActionId::kHelp},
    {MenuId::kDebug, 'z', true,  "back",       MenuId::kNone, ActionId::kBack},
    {MenuId::kDebug, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},
#endif

    {MenuId::kSettings, 'l', true,  "list catalog", MenuId::kNone, ActionId::kCatalogList},
    {MenuId::kSettings, 'n', true,  "next radio preset", MenuId::kNone, ActionId::kCatalogNavNext},
    {MenuId::kSettings, 'f', true,  "next FSK preset",     MenuId::kNone, ActionId::kCatalogFskNext},
    {MenuId::kSettings, 'm', true,  "LoRa modem preset",   MenuId::kNone, ActionId::kCatalogModemLora},
    {MenuId::kSettings, 'q', true,  "query vehicle radio", MenuId::kNone, ActionId::kQueryVehicleRadio},
    {MenuId::kSettings, 'r', true,  "set vehicle radio",   MenuId::kNone, ActionId::kSetVehicleRadio},
    {MenuId::kSettings, 'h', true,  "help", MenuId::kNone, ActionId::kHelp},
    {MenuId::kSettings, '?', false, "help", MenuId::kNone, ActionId::kHelp},
    {MenuId::kSettings, 'z', true,  "back", MenuId::kNone, ActionId::kBack},
    {MenuId::kSettings, static_cast<char>(kEsc), false, "back", MenuId::kNone, ActionId::kBack},
};

inline constexpr size_t kStationItemCount =
    sizeof(kStationItems) / sizeof(kStationItems[0]);

}  // namespace cli
}  // namespace rc

#endif
