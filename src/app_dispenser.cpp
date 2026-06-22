#include "app_dispenser.h"
#include "pd_dispenser.h"

#include "esp_log.h"

namespace DispenserAppRegs
{
    // What the FIRMWARE does (internal FSM, never exposed directly)
    enum class FsmState : uint8_t
    {
        Idle,      // servo at rest, ready for command
        Moving,    // servo in motion
        Notifying, // motion done, event not yet sent
    };

    static FsmState s_fsm = FsmState::Idle;
    static uint8_t s_pending_cmd = 0; // the command that triggered the motion

    // What the HOST sees (register value)
    using enum reg_type_t;

    namespace {
        constexpr char kTag[] = "app_dispenser";

        constexpr uint8_t  kDefaultCmd   = 0;
        constexpr uint8_t  kDefaultState = static_cast<uint8_t>(State::Ready);
        constexpr uint16_t kDefaultSpeed = 50; // degrees per second
        constexpr uint8_t  kHomeAngle = 92;
        constexpr uint8_t  kDispenseAngle = 1;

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
        const bool busy = Dispenser::is_busy();  // one snapshot per tick

        switch (s_fsm)
        {
            case FsmState::Idle:
                // Nothing to do — waiting for write_move_to()
                break;

            case FsmState::Moving:
                if (!busy)
                    s_fsm = FsmState::Notifying;  // defer event to next tick
                break;

            case FsmState::Notifying:
                values.R_CURRENT_STATE = static_cast<uint8_t>(State::Ready);
                HarpCore::send_harp_reply(EVENT, MOVE_TO);
                s_fsm = FsmState::Idle;
                break;
        }
    }

    // -----------------------------------------------------------------------
    void write_move_to(msg_t& msg)
    {
        if (!is_valid_u8_write(msg)) { send_write_error(msg.header.address); return; }

        const uint8_t cmd = *reinterpret_cast<uint8_t*>(msg.payload);
        if (cmd > 1) { send_write_error(msg.header.address); return; }

        if (s_fsm != FsmState::Idle)  // ← guard against FSM, not register value
        {
            ESP_LOGW(kTag, "command ignored — not idle (fsm=%d)", (int)s_fsm);
            send_write_error(msg.header.address);
            return;
        }

        if (values.R_MOVE_TO == cmd)
        {
            ESP_LOGW(kTag, "Command ignored — already in requested position");
            HarpCore::send_harp_reply(WRITE, msg.header.address); // ACK, not an error
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        s_pending_cmd = cmd;
        s_fsm = FsmState::Moving;
        values.R_CURRENT_STATE = static_cast<uint8_t>(State::Busy);

        Dispenser::dispense(values.R_SPEED,
            cmd == 1 ? values.R_DISPENSE_DEG : values.R_RESET_DEG);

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