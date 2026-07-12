#include "app_status_led.h"
#include "status_led.h"

#include "app_register_map.h"
#include <cstdint>

namespace StatusLedAppRegs
{
    using enum reg_type_t;

    constexpr uint8_t LED_MODE = AppRegisterMap::StatusLedBaseAddress + LED_MODE_REL;

    namespace
    {
        constexpr uint8_t kDefaultLedMode = static_cast<uint8_t>(StatusLed::Mode::Off);
    }

    RegValues values{
        .R_LED_MODE = kDefaultLedMode,
    };

    void reset()
    {
        values.R_LED_MODE = kDefaultLedMode;

        StatusLed::init();
        StatusLed::set_mode(StatusLed::Mode::Off);
    }

    void update()
    {
    }

    void write_led_mode(msg_t& msg)
    {
        if (msg.header.payload_type != reg_type_t::U8 || msg.header.payload_length() != 1)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        const auto requested_mode = *((uint8_t*)msg.payload);
        if (requested_mode > static_cast<uint8_t>(StatusLed::Mode::Fault))
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        StatusLed::set_mode(static_cast<StatusLed::Mode>(values.R_LED_MODE));
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }
}