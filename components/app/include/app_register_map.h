#pragma once

#include <cstddef>
#include <cstdint>

#include "core_registers.h"

#include "app_status_led.h"

namespace AppRegisterMap {

// Module order is defined here, once.
constexpr std::size_t StatusLedBaseOffset   = 0;

// Total number of app registers, relative to APPREGSTARTADDRESS.
constexpr std::size_t TotalRegisterCount    = StatusLedBaseOffset + 
                                                StatusLedAppRegs::REGISTERCOUNT;

// Absolute Harp addresses, if you want them here too.
constexpr uint8_t StatusLedBaseAddress =
    APP_REG_START_ADDRESS + static_cast<uint8_t>(StatusLedBaseOffset);

// ── Combined register map list ───────────────────────────────────────────────
// Module order is defined here once; consumers can expand the full register
// list by passing a single entry macro.
#define APP_REGISTER_LIST(X)                     \
    LED_REGISTER_LIST(X, StatusLedAppRegs)

} // namespace AppRegisterMap