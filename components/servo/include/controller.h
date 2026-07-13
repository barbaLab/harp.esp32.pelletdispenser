#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdint>
#include <optional>

#include "esp_err.h"
#include "servo.h"

class ServoController
{
public:
    explicit ServoController(Servo& servo,
                        float initial_angle = 90.0f,
                        float default_speed_deg_per_sec = 60.0f,
                        uint32_t min_update_interval_ms = 5,
                        uint32_t max_time_step_ms = 50);

    ~ServoController() = default;

    // This servo controller is bound to a specific Servo instance.
    ServoController(const ServoController&) = delete;
    ServoController& operator=(const ServoController&) = delete;
    ServoController(ServoController&&) = delete;
    ServoController& operator=(ServoController&&) = delete;

    // Default speed used when move_to() is called without an explicit speed.
    void set_speed(float speed_deg_per_sec);
    float speed() const;

    // Optional timing knobs
    void set_min_update_interval_ms(uint32_t interval_ms);
    uint32_t min_update_interval_ms() const;

    void set_max_time_step_ms(uint32_t max_step_ms);
    uint32_t max_time_step_ms() const;

    // Starts a motion toward target_angle.
    //
    // speed_deg_per_sec:
    //   - std::nullopt -> use the current default speed
    //   - value        -> override speed for this move only
    //
    // override_target:
    //   - true  -> replace current target even if already moving
    //   - false -> ignore the command if already moving
    //
    // Returns:
    //   ESP_OK  -> move accepted or ignored (if override_target=false and already moving)
    //   ESP_ERR_INVALID_STATE -> servo not initialized
    esp_err_t move_to(float angle,
                 std::optional<float> speed_deg_per_sec = std::nullopt,
                 bool override_target = true);

    // Call regularly from the main loop / task loop.
    // Motion is applied incrementally according to elapsed time and speed.
    esp_err_t update();

    void set_completion_task(TaskHandle_t task);

    bool is_busy() const;
    float current_angle() const;
    float target_angle() const;

private:
    static float clamp_angle(float angle);
    static float sanitize_speed(float speed_deg_per_sec);

private:
    Servo& servo_;

    float current_angle_;
    float target_angle_;

    float default_speed_deg_per_sec_;
    float active_speed_deg_per_sec_;

    bool is_busy_;
    int64_t last_update_us_;

    uint32_t min_update_interval_ms_;
    uint32_t max_time_step_ms_;

    TaskHandle_t completion_task_;
    bool completion_pending_;
};