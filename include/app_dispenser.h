#pragma once
#include <cstdint>
#include <harp_c_app.h>

/**
 * @file app_dispenser.h
 * @brief Harp application register table for the pellet dispenser motor.
 *
 * Register map (relative to APP_REG_START_ADDRESS):
 *
 *  +0  R_CURRENT_STATE  U8  RO  Current state of the dispenser. 0=error, 1=ready, 2=busy.
 *  +1  R_MOVE_TO        U8  RW  0=reset set point, 1=dispense set point.
 *  +2  R_SPEED          U16 RW  Servo speed in deg/s (default 90).
 *  +3  R_DISPENSE_DEG   U8  RW  Target angle for dispense motion (0-180).
 *  +4  R_RESET_DEG      U8  RW  Target angle for reset motion (0-180).
 */

#ifndef DISPENSER_REG_BASE_OFFSET
#define DISPENSER_REG_BASE_OFFSET 0 // immediately after StatusLedAppRegs
#endif

namespace DispenserAppRegs
{

    using HarpCAppGlobal = ::HarpCApp;
    // Relative register offsets
    constexpr uint8_t CURRENT_STATE_REL = DISPENSER_REG_BASE_OFFSET + 0;
    constexpr uint8_t MOVE_TO_REL = DISPENSER_REG_BASE_OFFSET + 1;
    constexpr uint8_t SPEED_REL = DISPENSER_REG_BASE_OFFSET + 2;
    constexpr uint8_t DISPENSE_DEG_REL = DISPENSER_REG_BASE_OFFSET + 3;
    constexpr uint8_t RESET_DEG_REL = DISPENSER_REG_BASE_OFFSET + 4;

    // Absolute Harp addresses
    constexpr uint8_t CURRENT_STATE = APP_REG_START_ADDRESS + CURRENT_STATE_REL;
    constexpr uint8_t MOVE_TO = APP_REG_START_ADDRESS + MOVE_TO_REL;
    constexpr uint8_t SPEED = APP_REG_START_ADDRESS + SPEED_REL;
    constexpr uint8_t DISPENSE_DEG = APP_REG_START_ADDRESS + DISPENSE_DEG_REL;
    constexpr uint8_t RESET_DEG = APP_REG_START_ADDRESS + RESET_DEG_REL;

    constexpr size_t REGISTER_COUNT = 5;

#define DISPENSER_REGISTER_LIST(X, NS)                                                                \
    X(NS, values.R_CURRENT_STATE,   reg_type_t::U8,     read_current_state,     HarpCAppGlobal::write_to_read_only_reg_error)   \
    X(NS, values.R_MOVE_TO,         reg_type_t::U8,     read_move_to,           write_move_to)          \
    X(NS, values.R_SPEED,           reg_type_t::U16,    read_speed,             write_speed)          \
    X(NS, values.R_DISPENSE_DEG,    reg_type_t::U8,     read_deg,               write_deg)            \
    X(NS, values.R_RESET_DEG,       reg_type_t::U8,     read_deg,               write_deg)

    // Current state enum values stored in R_CURRENT_STATE
    enum class State : uint8_t
    {
        Error = 0,
        Ready = 1,
        Busy = 2,
    };

#pragma pack(push, 1)
    struct RegValues
    {
        volatile uint8_t    R_CURRENT_STATE;
        volatile uint8_t    R_MOVE_TO;
        volatile uint16_t   R_SPEED;
        volatile uint8_t    R_DISPENSE_DEG;
        volatile uint8_t    R_RESET_DEG;
    };
#pragma pack(pop)

    extern RegValues values;

    /**
     * @brief Initialize the dispenser application.
     */
    void init();

    /**
     * @brief Called every HarpCApp tick — updates motion controller state machine.
     */
    void update();

    /**
     * @brief Called on Harp reset — returns servo to home, restores defaults.
     */
    void reset();

    // Write callbacks
    // void write_current_state(msg_t &msg); RO — always WRITE_ERROR
    void write_move_to(msg_t &msg);
    void write_speed(msg_t &msg);
    void write_deg(msg_t &msg);

    // Read callbacks
    void read_current_state(uint8_t address);
    void read_move_to(uint8_t address);
    void read_speed(uint8_t address);
    void read_deg(uint8_t address);
}
