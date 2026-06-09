#pragma once
#include <cstdint>
#include <harp_c_app.h>

/**
 * @file app_dispenser.h
 * @brief Harp application register table for the pellet dispenser motor.
 *
 * Register map (relative to APP_REG_START_ADDRESS):
 *
 *  +0  R_DISPENSE_CMD   U8  WO  Write 1 to trigger a single dispense cycle.
 *  +1  R_DISPENSE_STATE U8  RO  0=idle, 1=dispensing, 2=resetting.
 *  +2  R_SPEED          U16 RW  Servo speed in deg/s (default 90).
 */

#ifndef DISPENSER_REG_BASE_OFFSET
#define DISPENSER_REG_BASE_OFFSET 3 // immediately after StatusLedAppRegs
#endif

namespace DispenserAppRegs
{
    // Relative register offsets
    constexpr uint8_t DISPENSE_CMD_REL = DISPENSER_REG_BASE_OFFSET + 0;
    constexpr uint8_t DISPENSE_STATE_REL = DISPENSER_REG_BASE_OFFSET + 1;
    constexpr uint8_t SPEED_REL = DISPENSER_REG_BASE_OFFSET + 2;

    // Absolute Harp addresses
    constexpr uint8_t DISPENSE_CMD = APP_REG_START_ADDRESS + DISPENSE_CMD_REL;
    constexpr uint8_t DISPENSE_STATE = APP_REG_START_ADDRESS + DISPENSE_STATE_REL;
    constexpr uint8_t SPEED = APP_REG_START_ADDRESS + SPEED_REL;

    constexpr size_t REGISTER_COUNT = 3;

#define DISPENSER_REGISTER_LIST(X, NS)                                                        \
    X(NS, values.R_DISPENSE_CMD,    reg_type_t::U8,     read_dispense_cmd,      write_dispense_cmd)       \
    X(NS, values.R_DISPENSE_STATE,  reg_type_t::U8,     read_dispense_state,    write_dispense_state) \
    X(NS, values.R_SPEED,           reg_type_t::U16,    read_speed,             write_speed)

    // Dispense state enum values stored in R_DISPENSE_STATE
    enum class State : uint8_t
    {
        Idle = 0,
        Dispensing = 1,
        Resetting = 2,
    };

#pragma pack(push, 1)
    struct RegValues
    {
        volatile uint8_t R_DISPENSE_CMD;
        volatile uint8_t R_DISPENSE_STATE;
        volatile uint16_t R_SPEED;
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
    void write_dispense_cmd(msg_t &msg);
    void write_dispense_state(msg_t &msg); // read-only: always replies WRITE_ERROR
    void write_speed(msg_t &msg);

    // Read callbacks
    void read_dispense_cmd(uint8_t address);
    void read_dispense_state(uint8_t address); // read-only: always replies WRITE_ERROR
    void read_speed(uint8_t address);
}
