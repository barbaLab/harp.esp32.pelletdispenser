#pragma once

#include <cstddef>
#include <cstdint>

#include "core_registers.h"

#include "app_status_led.h"
#include "app_dispenser.h"
#include "app_detector.h"

namespace AppRegisterMap
{
    // Module order is defined here, once.
    constexpr std::size_t StatusLedBaseOffset   = 0;
    constexpr std::size_t DispenserBaseOffset   = StatusLedBaseOffset + StatusLedAppRegs::REGISTERCOUNT;
    constexpr std::size_t DetectorBaseOffset    = DispenserBaseOffset + DispenserAppRegs::REGISTERCOUNT;

    // Total number of app registers, relative to APPREGSTARTADDRESS.
    constexpr std::size_t TotalRegisterCount    = DetectorBaseOffset + 
                                                    DetectorAppRegs::REGISTERCOUNT;

    // Absolute Harp addresses, if you want them here too.
    constexpr uint8_t StatusLedBaseAddress =
        APP_REG_START_ADDRESS + static_cast<uint8_t>(StatusLedBaseOffset);

    constexpr uint8_t DispenserBaseAddress =
        APP_REG_START_ADDRESS + static_cast<uint8_t>(DispenserBaseOffset);

    constexpr uint8_t DetectorBaseAddress =
        APP_REG_START_ADDRESS + static_cast<uint8_t>(DetectorBaseOffset);

    // ── Combined register map list ───────────────────────────────────────────────
    // Module order is defined here once; consumers can expand the full register
    // list by passing a single entry macro.
    #define APP_REGISTER_LIST(X)                        \
        LED_REGISTER_LIST(X, StatusLedAppRegs)          \
        DISPENSER_REGISTER_LIST(X, DispenserAppRegs)    \
        DETECTOR_REGISTER_LIST(X, DetectorAppRegs)

}