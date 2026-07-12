#pragma once

#include <cstdint>

namespace StatusLed
{
    enum class Mode : uint8_t
    {
        Off,
        On,
        Auto,      // controlled by other subsystems (WiFi/BT/OTA)
        Blink,     // user-configurable period
        Fault,     // fast blink
    };

    void init();
    void set_mode(Mode mode);
    Mode mode();
    void set_state(bool on);
    bool state();
    void set_blink_period_ms(uint16_t ms);
    uint16_t blink_period_ms();

    // RGB-only: no-op if the configured LED is mono.
    void set_color(uint8_t r, uint8_t g, uint8_t b);
    void set_brightness(uint8_t value);
}