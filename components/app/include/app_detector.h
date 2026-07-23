#pragma once
#include <cstdint>
#include <harp_c_app.h>

static constexpr uint8_t DETECTOR_OPERATION_CTRL_CAPTURE_BG_MASK        = 0x01;
static constexpr uint8_t DETECTOR_OPERATION_CTRL_RUN_DETECTION_MASK     = 1u << 1;
static constexpr uint8_t DETECTOR_OPERATION_CTRL_MONITOR_PELLET_MASK    = 1u << 2;

namespace DetectorAppRegs
{
    using HarpCAppGlobal = ::HarpCApp;

    constexpr uint8_t DETECTOR_OPERATION_CTRL_REL       = 0;
    constexpr uint8_t DETECTOR_OUTPUT_CLASS_REL         = 1;
    constexpr uint8_t DETECTOR_OUTPUT_CONFIDENCE_REL    = 2;

#define DETECTOR_REGISTER_LIST(X, NS)                                                                                                                      \
    X(NS, values.R_DETECTOR_OPERATION_CTRL,     reg_type_t::U8,     HarpCAppGlobal::read_reg_generic, write_detector_operation_ctrl,                true)  \
    X(NS, values.R_DETECTOR_OUTPUT_CLASS,       reg_type_t::U8,     HarpCAppGlobal::read_reg_generic, HarpCAppGlobal::write_to_read_only_reg_error, true)  \
    X(NS, values.R_DETECTOR_OUTPUT_CONFIDENCE,  reg_type_t::Float,  HarpCAppGlobal::read_reg_generic, HarpCAppGlobal::write_to_read_only_reg_error, true)                             

#define COUNT_ONE(ns, name, type, rd, wr, is_volatile) +1
constexpr std::size_t REGISTERCOUNT = 0 DETECTOR_REGISTER_LIST(COUNT_ONE, DetectorAppRegs);
#undef COUNT_ONE


    #pragma pack(push, 1)
        struct RegValues
        {
            volatile uint8_t    R_DETECTOR_OPERATION_CTRL;
            volatile uint8_t    R_DETECTOR_OUTPUT_CLASS;
            volatile float      R_DETECTOR_OUTPUT_CONFIDENCE;
        };
    #pragma pack(pop)

    extern RegValues values;

    void update();
    void reset();

    void write_detector_operation_ctrl(msg_t &msg);
}