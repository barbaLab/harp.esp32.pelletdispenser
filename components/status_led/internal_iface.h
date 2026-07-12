#pragma once

#include "status_led.h"

namespace StatusLedDriver
{
    struct VTable
    {
        void (*init)();
        void (*set_state)(bool on);
        void (*set_color)(uint8_t r, uint8_t g, uint8_t b);
        void (*set_brightness)(uint8_t value);
        bool (*supports_color)() noexcept;
        bool (*supports_brightness)() noexcept;
    };

    extern const VTable& get_vtable();   // returns the right one based on Kconfig
}