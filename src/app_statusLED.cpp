#include "app_statusLED.h"
#include "pd_statusLED.h"

namespace StatusLedAppRegs
{
    using enum reg_type_t;

    namespace
    {
        constexpr uint8_t kDefaultLedState = 0;
        constexpr uint8_t kDefaultLedMode = static_cast<uint8_t>(StatusLed::Mode::Off);
        constexpr uint8_t kDefaultFlashLedState = 0;

        bool is_valid_u8_write(msg_t& msg)
        {
            return msg.header.payload_type == reg_type_t::U8 && msg.header.payload_length() == 1;
        }

        void send_write_error(uint8_t address)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, address);
        }
    }

    RegValues values{
        .R_LED_STATE = kDefaultLedState,
        .R_LED_MODE = kDefaultLedMode,
        .R_FLASH_LED_STATE = kDefaultFlashLedState,
    };

    RegSpecs specs[REGISTER_COUNT] =
    {
        {(uint8_t*)&values.R_LED_STATE, sizeof(values.R_LED_STATE), U8},
        {(uint8_t*)&values.R_LED_MODE, sizeof(values.R_LED_MODE), U8},
        {(uint8_t*)&values.R_FLASH_LED_STATE, sizeof(values.R_FLASH_LED_STATE), U8},
    };

    RegFnPair functions[REGISTER_COUNT] =
    {
        {&HarpCore::read_reg_generic, &write_led_state},
        {&HarpCore::read_reg_generic, &write_led_mode},
        {&HarpCore::read_reg_generic, &write_flash_led_state},
    };

    void reset()
    {
        values.R_LED_STATE = kDefaultLedState;
        values.R_LED_MODE = kDefaultLedMode;
        values.R_FLASH_LED_STATE = kDefaultFlashLedState;

        StatusLed::set_mode(StatusLed::Mode::Off);
        StatusLed::set_state(false);
        FlashLed::set_state(false);
    }

    void update()
    {
        StatusLed::update();
    }

    void write_led_mode(msg_t& msg)
    {
        if (!is_valid_u8_write(msg))
        {
            send_write_error(msg.header.address);
            return;
        }

        const auto requested_mode = *((uint8_t*)msg.payload);
        if (requested_mode > static_cast<uint8_t>(StatusLed::Mode::Fault))
        {
            send_write_error(msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        StatusLed::set_mode(static_cast<StatusLed::Mode>(values.R_LED_MODE));
        values.R_LED_STATE = StatusLed::state() ? 1 : 0;
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_led_state(msg_t& msg)
    {
        if (!is_valid_u8_write(msg))
        {
            send_write_error(msg.header.address);
            return;
        }

        const auto requested_state = *((uint8_t*)msg.payload);
        if (requested_state > 1)
        {
            send_write_error(msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        StatusLed::set_state(values.R_LED_STATE == 1);
        values.R_LED_MODE = values.R_LED_STATE == 1
            ? static_cast<uint8_t>(StatusLed::Mode::On)
            : static_cast<uint8_t>(StatusLed::Mode::Off);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_flash_led_state(msg_t& msg)
    {
        if (!is_valid_u8_write(msg))
        {
            send_write_error(msg.header.address);
            return;
        }

        const auto requested_state = *((uint8_t*)msg.payload);
        if (requested_state > 1)
        {
            send_write_error(msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        FlashLed::set_state(values.R_FLASH_LED_STATE == 1);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    // ---------------------------------------------------------------------------
    void read_led_mode(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_led_state(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_flash_led_state(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
}

