#pragma once 
#include "pd_statusLED.h"
#include <harp_c_app.h>


/**
 * Status LED application registers.
 *
 * Harp application registers are exposed from APP_REG_START_ADDRESS.
 * Relative addresses are stable; absolute wire addresses are computed from
 * APP_REG_START_ADDRESS at compile time.
 */

#ifndef STATUS_LED_REG_BASE_OFFSET
#define STATUS_LED_REG_BASE_OFFSET 0
#endif

namespace StatusLedAppRegs
{
    constexpr uint8_t LED_STATE_REL = STATUS_LED_REG_BASE_OFFSET + 0;
    constexpr uint8_t LED_MODE_REL = STATUS_LED_REG_BASE_OFFSET + 1;
    constexpr uint8_t FLASH_LED_STATE_REL = STATUS_LED_REG_BASE_OFFSET + 2;

    constexpr uint8_t LED_STATE = APP_REG_START_ADDRESS + LED_STATE_REL;
    constexpr uint8_t LED_MODE = APP_REG_START_ADDRESS + LED_MODE_REL;
    constexpr uint8_t FLASH_LED_STATE = APP_REG_START_ADDRESS + FLASH_LED_STATE_REL;

    constexpr size_t REGISTER_COUNT = 3;

    #define STATUS_LED_REGISTER_LIST(X, NS)                                      \
        X(NS, values.R_LED_STATE,       reg_type_t::U8, read_led_state,         write_led_state)         \
        X(NS, values.R_LED_MODE,        reg_type_t::U8, read_led_mode,          write_led_mode)          \
        X(NS, values.R_FLASH_LED_STATE, reg_type_t::U8, read_flash_led_state,   write_flash_led_state)

#pragma pack(push, 1)
    struct RegValues
    {
        volatile uint8_t R_LED_STATE;
        volatile uint8_t R_LED_MODE;
        volatile uint8_t R_FLASH_LED_STATE;
    };
#pragma pack(pop)

    extern RegValues values;
    extern RegSpecs specs[REGISTER_COUNT];
    extern RegFnPair functions[REGISTER_COUNT];

    void update();
    void reset();

    void write_led_mode(msg_t& msg);
    void write_led_state(msg_t& msg);
    void write_flash_led_state(msg_t& msg);

    void read_led_mode(uint8_t address);
    void read_led_state(uint8_t address);
    void read_flash_led_state(uint8_t address);
}