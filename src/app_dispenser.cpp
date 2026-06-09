#include "app_dispenser.h"
#include "pd_dispenser.h"

#include "esp_log.h"

namespace DispenserAppRegs
{
    using enum reg_type_t;

    namespace {
        constexpr char kTag[] = "app_dispenser";

        constexpr uint8_t  kDefaultCmd   = 0;
        constexpr uint8_t  kDefaultState = static_cast<uint8_t>(State::Idle);
        constexpr uint16_t kDefaultSpeed = 90;

        bool is_valid_u8_write(msg_t& msg)
        {
            return msg.header.payload_type == reg_type_t::U8
                && msg.header.payload_length() == 1;
        }

        bool is_valid_u16_write(msg_t& msg)
        {
            return msg.header.payload_type == reg_type_t::U16
                && msg.header.payload_length() == 2;
        }

        void send_write_error(uint8_t address)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, address);
        }

    } // anonymous

    // Register storage
    RegValues values {
        .R_DISPENSE_CMD   = kDefaultCmd,
        .R_DISPENSE_STATE = kDefaultState,
        .R_SPEED          = kDefaultSpeed,
    };

    RegSpecs specs[REGISTER_COUNT] = {
        {(uint8_t*)&values.R_DISPENSE_CMD,   sizeof(values.R_DISPENSE_CMD),   U8 },
        {(uint8_t*)&values.R_DISPENSE_STATE, sizeof(values.R_DISPENSE_STATE), U8 },
        {(uint8_t*)&values.R_SPEED,          sizeof(values.R_SPEED),          U16},
    };

    RegFnPair functions[REGISTER_COUNT] = {
        {&HarpCore::read_reg_generic, &write_dispense_cmd  },
        {&HarpCore::read_reg_generic, &write_dispense_state},
        {&HarpCore::read_reg_generic, &write_speed         },
    };

    // -----------------------------------------------------------------------
    void reset()
    {
        values.R_DISPENSE_CMD   = kDefaultCmd;
        values.R_DISPENSE_STATE = kDefaultState;
        values.R_SPEED          = kDefaultSpeed;

        Dispenser::reset_to_home(kDefaultSpeed);
    }

    // -----------------------------------------------------------------------
    void update()
    {
        // Service the servo motion controller every tick
        Dispenser::update();

        const auto cur_state = static_cast<State>(values.R_DISPENSE_STATE);

        if (cur_state == State::Dispensing && !Dispenser::is_busy())
        {
            // Dispense motion complete — start the return trip
            ESP_LOGI(kTag, "dispense complete → resetting to home");
            Dispenser::reset_to_home(values.R_SPEED);
            values.R_DISPENSE_STATE = static_cast<uint8_t>(State::Resetting);

            // Emit an unsolicited Harp event for the state change
            HarpCore::send_harp_reply(READ, DISPENSE_STATE);
        }
        else if (cur_state == State::Resetting && !Dispenser::is_busy())
        {
            // Home reached
            ESP_LOGI(kTag, "arm home — idle");
            values.R_DISPENSE_CMD   = 0;
            values.R_DISPENSE_STATE = static_cast<uint8_t>(State::Idle);
            HarpCore::send_harp_reply(READ, DISPENSE_STATE);
        }
    }

    // -----------------------------------------------------------------------
    void write_dispense_cmd(msg_t& msg)
    {
        if (!is_valid_u8_write(msg)) { send_write_error(msg.header.address); return; }

        const uint8_t cmd = *reinterpret_cast<uint8_t*>(msg.payload);
        if (cmd != 1) { send_write_error(msg.header.address); return; }

        // Only accept a new command when idle
        if (static_cast<State>(values.R_DISPENSE_STATE) != State::Idle)
        {
            ESP_LOGW(kTag, "dispense command ignored — not idle");
            send_write_error(msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        values.R_DISPENSE_STATE = static_cast<uint8_t>(State::Dispensing);
        Dispenser::dispense(values.R_SPEED);

        ESP_LOGI(kTag, "dispensing at %u°/s", static_cast<unsigned>(values.R_SPEED));
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_dispense_state(msg_t& msg)
    {
        // R_DISPENSE_STATE is read-only from the host side
        send_write_error(msg.header.address);
    }

    void write_speed(msg_t& msg)
    {
        if (!is_valid_u16_write(msg)) { send_write_error(msg.header.address); return; }

        const uint16_t spd = *reinterpret_cast<uint16_t*>(msg.payload);
        if (spd == 0 || spd > 360) { send_write_error(msg.header.address); return; }

        HarpCore::copy_msg_payload_to_register(msg);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

        // Read callbacks
    void read_dispense_cmd(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_dispense_state(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_speed(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }

}