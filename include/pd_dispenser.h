#pragma once
#include <cstdint>

/**
 * @file pd_dispenser.h
 * @brief Hardware-level API for the pellet dispenser servo motor.
 *
 * Wraps the servo controller so that higher-level app code never touches
 * GPIO/driver details directly.  Pin assignments and travel positions are
 * defined as compile-time constants inside the .cpp translation unit.
 */

namespace Dispenser {

/**
 * @brief Initialise the servo driver and move to the home position.
 *        Must be called once during device start-up.
 */
void init();

/**
 * @brief Drive the arm to the dispensing position and back.
 *        Non-blocking: call update() every loop iteration to service the
 *        motion controller.  is_busy() returns true while in progress.
 *
 * @param speed_deg_per_sec  Angular velocity in deg/s (0 = max speed).
 * @param target_deg  Target angle in degrees.
 */
void dispense(uint16_t speed_deg_per_sec = 60, uint8_t target_deg = 90);

/**
 * @brief Return the arm to the home (idle) position.
 *        Non-blocking.  Call update() and query is_busy() as above.
 * @param speed_deg_per_sec  Angular velocity in deg/s (0 = max speed).
 * @param target_deg  Target angle in degrees.
 */
void reset_to_home(uint16_t speed_deg_per_sec = 60, uint8_t target_deg = 0);

/**
 * @brief Service the internal servo speed-controller state machine.
 *        Must be called on every FreeRTOS tick / loop iteration.
 */
void update();

/** @return true while the servo is still moving. */
bool is_busy();

/** @return Current arm angle in degrees. */
float current_angle();

} // namespace Dispenser
