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
#define DETECTOR_REG_BASE_OFFSET 0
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

#pragma pack(push, 1)
    struct RegValues {
        volatile uint8_t  R_DETECT_CMD;
        volatile uint8_t  R_PELLET_STATE;
        volatile float    R_CONFIDENCE;
        volatile uint8_t  R_BG_CAPTURE_CMD;
        volatile uint8_t  R_AUTO_DETECT;
    };
#pragma pack(pop)

    extern RegValues  values;
    extern RegSpecs   specs[REGISTER_COUNT];
    extern RegFnPair  functions[REGISTER_COUNT];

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

    void update();
    void reset();

    void write_detect_cmd    (msg_t& msg);
    void write_pellet_state  (msg_t& msg);   // RO — always WRITE_ERROR
    void write_confidence    (msg_t& msg);   // RO — always WRITE_ERROR
    void write_bg_capture_cmd(msg_t& msg);
    void write_auto_detect   (msg_t& msg);
}
