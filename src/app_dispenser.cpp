#include "app_dispenser.h"
#include "pd_dispenser.h"

#include "esp_log.h"

namespace DispenserAppRegs
{
    using enum reg_type_t;

    namespace {
        constexpr char kTag[] = "app_dispenser";

        constexpr uint8_t  kDefaultCmd   = 0;
        constexpr uint8_t  kDefaultState = static_cast<uint8_t>(State::Ready);
        constexpr uint16_t kDefaultSpeed = 50; // degrees per second
        constexpr uint8_t  kHomeAngle = 92;
        constexpr uint8_t  kDispenseAngle = 1;

        bool notification_sent= false;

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
    RegValues values{
        .R_CURRENT_STATE = kDefaultState,
        .R_MOVE_TO = kDefaultCmd,
        .R_SPEED = kDefaultSpeed,
        .R_DISPENSE_DEG = kDispenseAngle,
        .R_RESET_DEG = kHomeAngle,
    };

    // -----------------------------------------------------------------------
    void reset()
    {
        values.R_MOVE_TO        = kDefaultCmd;
        values.R_CURRENT_STATE  = kDefaultState;
        values.R_SPEED          = kDefaultSpeed;

        Dispenser::reset_to_home(kDefaultSpeed, kHomeAngle);
    }

    // -----------------------------------------------------------------------
    void update()
    {
        // Service the servo motion controller every tick
        // Dispenser::update();

        const uint8_t position = values.R_MOVE_TO;

        if (!Dispenser::is_busy() && position == 1 && !notification_sent)
        {
            // Dispense motion complete — start the return trip
            ESP_LOGI(kTag, "dispense complete");
            values.R_CURRENT_STATE = static_cast<uint8_t>(State::Ready);
            // Emit an unsolicited Harp event for the state change
            HarpCore::send_harp_reply(EVENT, MOVE_TO);
            notification_sent = true; // prevent duplicate notifications until next command
        }
        else if (!Dispenser::is_busy() && position == 0 && !notification_sent)
        {
            // Home reached
            ESP_LOGI(kTag, "return complete");
            values.R_CURRENT_STATE = static_cast<uint8_t>(State::Ready);
            HarpCore::send_harp_reply(EVENT, MOVE_TO);
            notification_sent = true; // prevent duplicate notifications until next command
        }
        else if (Dispenser::is_busy())
        {
            values.R_CURRENT_STATE = static_cast<uint8_t>(State::Busy);
            notification_sent = false; // reset notification flag when a new command is in progress
        }
    }

    // -----------------------------------------------------------------------
    void write_move_to(msg_t& msg)
    {
        if (!is_valid_u8_write(msg)) { send_write_error(msg.header.address); return; }

        const uint8_t cmd = *reinterpret_cast<uint8_t*>(msg.payload);
        if (cmd > 1) { send_write_error(msg.header.address); return; }

        // Only accept a new command when idle
        if (static_cast<State>(values.R_CURRENT_STATE) != State::Ready)
        {
            ESP_LOGW(kTag, "dispense command ignored — not idle");
            send_write_error(msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        values.R_CURRENT_STATE = static_cast<uint8_t>(State::Busy);
        Dispenser::dispense(values.R_SPEED, values.R_MOVE_TO == 1 ? values.R_DISPENSE_DEG : values.R_RESET_DEG);

        ESP_LOGI(kTag, "dispensing at %u°/s", static_cast<unsigned>(values.R_SPEED));
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_speed(msg_t& msg)
    {
        if (!is_valid_u16_write(msg)) { send_write_error(msg.header.address); return; }

        const uint16_t spd = *reinterpret_cast<uint16_t*>(msg.payload);
        if (spd == 0 || spd > 360) { send_write_error(msg.header.address); return; }

        HarpCore::copy_msg_payload_to_register(msg);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    // Both DISPENSE_DEG and RESET_DEG use the same callback since they have the same validation rules and effects
    // The callback distinguishes them based on the register address in the message header and sets the appropriate target angle for the motion controller.
    void write_deg(msg_t &msg)
    {
        if (!is_valid_u8_write(msg)) { send_write_error(msg.header.address); return; }

        const uint8_t deg = *reinterpret_cast<uint8_t*>(msg.payload);
        if (deg > 180) { send_write_error(msg.header.address); return; }

        // Only accept a new command when idle
        if (static_cast<State>(values.R_CURRENT_STATE) != State::Ready)
        {
            ESP_LOGW(kTag, "Set point command ignored — not idle");
            send_write_error(msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        if (msg.header.address == DISPENSE_DEG)
        {
            ESP_LOGI(kTag, "Dispense target set to %u° at %u°/s", static_cast<unsigned>(deg), static_cast<unsigned>(values.R_SPEED));
        }
        else // if (msg.header.address == RESET_DEG)
        {
            ESP_LOGI(kTag, "Reset target set to %u° at %u°/s", static_cast<unsigned>(deg), static_cast<unsigned>(values.R_SPEED));
        }
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }
        // Read callbacks
    void read_current_state(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_move_to(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_speed(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_deg(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }

}