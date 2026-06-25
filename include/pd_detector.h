#pragma once
#include <cstdint>
#include <array>

/**
 * @file pd_detector.h
 * @brief Hardware-level API for the optical pellet detector.
 *
 * Implements camera capture and the image-pipeline (background subtraction →
 * centroid localisation → TFLite classification) from the original test
 * firmware.  The result is a single PelletState enum value that the
 * app layer can map directly into Harp register events.
 */

namespace Detector {

/**
 * Pellet states returned by run_detection().
 * Values match the TFLite model class indices for forward compatibility.
 */
enum class PelletState : uint8_t {
    Invalid         = 0,
    MultiplePellets = 1,
    NoPellet        = 2,
    SinglePellet    = 3,
    Unknown         = 0xFF,
};

/** @brief Initialise camera and TFLite detector model.  Call once at boot. */
void init();

/**
 * @brief Capture a frame, run the full pipeline, and return the result.
 *
 * This is a synchronous blocking call (runs camera capture + inference).
 * Typical latency is 50–200 ms depending on PSRAM availability.
 *
 * @param[out] confidence  Classification confidence in [0, 1].
 * @return                 Detected PelletState.
 */
PelletState run_detection(float& confidence);

/**
 * @brief Capture and cache a new background frame.
 *
 * Should be called while the dispenser arm is in a known "empty" position so
 * that subsequent run_detection() calls can subtract the background.
 *
 * @return true on success.
 */
bool capture_background();

/** @brief Return true if a background frame has been captured. */
bool has_background();

/** @brief Release all heap buffers (call on device reset). */
void release_buffers();

/** @brief Free the cached background frame (call when pellet detected). */
void clear_background();

} // namespace Detector
