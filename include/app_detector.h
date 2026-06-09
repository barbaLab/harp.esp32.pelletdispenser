#pragma once
#include <cstdint>
#include <harp_c_app.h>

/**
 * @file app_detector.h
 * @brief Harp application register table for the optical pellet detector.
 *
 * Register map (relative to APP_REG_START_ADDRESS + DispenserAppRegs offset):
 *
 *  This module allocates registers immediately after DispenserAppRegs.
 *  Set DETECTOR_REG_BASE_OFFSET = DispenserAppRegs::REGISTER_COUNT before
 *  including this header if both modules are used together.
 *
 *  +0  R_DETECT_CMD     U8   WO  Write 1 to trigger a single detection run.
 *  +1  R_PELLET_STATE   U8   RO  Last PelletState result (maps to Detector::PelletState).
 *  +2  R_CONFIDENCE     FLOAT RO  Classification confidence [0, 1].
 *  +3  R_BG_CAPTURE_CMD U8   WO  Write 1 to capture a new background frame.
 *  +4  R_AUTO_DETECT    U8   RW  0=manual, 1=auto-detect after each dispense event.
 */

#ifndef DETECTOR_REG_BASE_OFFSET
#define DETECTOR_REG_BASE_OFFSET 6 // immediately after StatusLedAppRegs and DispenserAppRegs
#endif

namespace DetectorAppRegs
{
    constexpr uint8_t DETECT_CMD_REL     = DETECTOR_REG_BASE_OFFSET + 0;
    constexpr uint8_t PELLET_STATE_REL   = DETECTOR_REG_BASE_OFFSET + 1;
    constexpr uint8_t CONFIDENCE_REL     = DETECTOR_REG_BASE_OFFSET + 2;
    constexpr uint8_t BG_CAPTURE_CMD_REL = DETECTOR_REG_BASE_OFFSET + 3;
    constexpr uint8_t AUTO_DETECT_REL    = DETECTOR_REG_BASE_OFFSET + 4;

    constexpr uint8_t DETECT_CMD     = APP_REG_START_ADDRESS + DETECT_CMD_REL;
    constexpr uint8_t PELLET_STATE   = APP_REG_START_ADDRESS + PELLET_STATE_REL;
    constexpr uint8_t CONFIDENCE     = APP_REG_START_ADDRESS + CONFIDENCE_REL;
    constexpr uint8_t BG_CAPTURE_CMD = APP_REG_START_ADDRESS + BG_CAPTURE_CMD_REL;
    constexpr uint8_t AUTO_DETECT    = APP_REG_START_ADDRESS + AUTO_DETECT_REL;

    constexpr size_t REGISTER_COUNT = 5;

#define DETECTOR_REGISTER_LIST(X, NS)                                                               \
    X(NS, values.R_DETECT_CMD,      reg_type_t::U8,     read_detect_cmd, write_detect_cmd)          \
    X(NS, values.R_PELLET_STATE,    reg_type_t::U8,     read_pellet_state, write_pellet_state)      \
    X(NS, values.R_CONFIDENCE,      reg_type_t::Float,    read_confidence, write_confidence)          \
    X(NS, values.R_BG_CAPTURE_CMD,  reg_type_t::U8,     read_bg_capture_cmd, write_bg_capture_cmd)  \
    X(NS, values.R_AUTO_DETECT,     reg_type_t::U8,    read_auto_detect, write_auto_detect)

#pragma pack(push, 1)
    struct RegValues {
        volatile uint8_t  R_DETECT_CMD;
        volatile uint8_t  R_PELLET_STATE;
        volatile float    R_CONFIDENCE;
        volatile uint8_t  R_BG_CAPTURE_CMD;
        volatile uint8_t  R_AUTO_DETECT;
    };
#pragma pack(pop)

    extern RegValues values;

    /**
     * @brief Trigger a detection run immediately (called by update() or externally).
     *        Updates R_PELLET_STATE and R_CONFIDENCE, emits Harp READ events.
     */
    void run_detection_now();

    /**
     * @brief Called by the dispenser's update() (or from HarpCApp) after a
     *        dispense cycle completes — triggers auto-detection if enabled.
     */
    void on_dispense_complete();

    void init();
    void update();
    void reset();

    void write_detect_cmd    (msg_t& msg);
    void write_pellet_state  (msg_t& msg);   // RO — always WRITE_ERROR
    void write_confidence    (msg_t& msg);   // RO — always WRITE_ERROR
    void write_bg_capture_cmd(msg_t& msg);
    void write_auto_detect   (msg_t& msg);

    void read_detect_cmd    (uint8_t address);
    void read_pellet_state  (uint8_t address);   // RO — always WRITE_ERROR
    void read_confidence    (uint8_t address);   // RO — always WRITE_ERROR
    void read_bg_capture_cmd(uint8_t address);
    void read_auto_detect   (uint8_t address);

}
