#pragma once
#include <cstdint>
#include <harp_c_app.h>

/**
 * Status LED application registers.
 *
 * Harp application registers must be exposed at APP_REG_START_ADDRESS or above.
 * These are app-relative indices 0..3, so the wire/register addresses are:
 *   LED_MODE        = APP_REG_START_ADDRESS + 0 = 32
 *
 * The originally proposed addresses 18..21 are not used because this core
 * defines core registers at 0..17 and APP_REG_START_ADDRESS as 32.
 */

#ifndef STATUSLED_REG_BASE_OFFSET
    #define STATUSLED_REG_BASE_OFFSET 0
#endif

namespace StatusLedAppRegs
{
    using HarpCAppGlobal = ::HarpCApp;

    constexpr uint8_t LED_MODE_REL = 0;

#define LED_REGISTER_LIST(X, NS)                                                                            \
    X(NS, values.R_LED_MODE, reg_type_t::U8, HarpCAppGlobal::read_reg_generic, write_led_mode, true)                             

#define COUNT_ONE(ns, name, type, rd, wr, is_volatile) +1
constexpr std::size_t REGISTERCOUNT = 0 LED_REGISTER_LIST(COUNT_ONE, StatusLedAppRegs);
#undef COUNT_ONE


    #pragma pack(push, 1)
        struct RegValues
        {
            volatile uint8_t R_LED_MODE;
        };
    #pragma pack(pop)

    extern RegValues values;

    void update();
    void reset();

    void write_led_mode(msg_t &msg);
}