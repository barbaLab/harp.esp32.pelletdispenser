#pragma once
#include <cstdint>
#include <harp_c_app.h>

namespace DispenserAppRegs
{
    using HarpCAppGlobal = ::HarpCApp;

    constexpr uint8_t DISPENSER_POSITION_REL    = 0;
    constexpr uint8_t DISPENSER_CONFIG_REL      = 1;

#define DISPENSER_REGISTER_LIST(X, NS)                                                                                          \
    X(NS, values.R_DISPENSER_POSITION,  reg_type_t::Float, HarpCAppGlobal::read_reg_generic, write_dispenser_position,  true )  \
    X(NS, values.R_DISPENSER_CONFIG,    reg_type_t::Float, HarpCAppGlobal::read_reg_generic, write_dispenser_config,    false)                             

#define COUNT_ONE(ns, name, type, rd, wr, is_volatile) +1
constexpr std::size_t REGISTERCOUNT = 0 DISPENSER_REGISTER_LIST(COUNT_ONE, DispenserAppRegs);
#undef COUNT_ONE


    #pragma pack(push, 1)
        struct RegValues
        {
            volatile float R_DISPENSER_POSITION;
            volatile float R_DISPENSER_CONFIG[3];
        };
    #pragma pack(pop)

    extern RegValues values;

    void update();
    void reset();

    void write_dispenser_position(msg_t &msg);
    void write_dispenser_config(msg_t &msg);
}