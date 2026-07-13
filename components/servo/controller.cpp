#include "controller.h"

#include <cmath>

#include "esp_log.h"
#include "esp_timer.h"

namespace
{
    constexpr char kTag[] = "servo:controller";
}

ServoController::ServoController(Servo &servo,
                                 float initial_angle,
                                 float default_speed_deg_per_sec,
                                 uint32_t min_update_interval_ms,
                                 uint32_t max_time_step_ms)
    : servo_(servo),
      current_angle_(clamp_angle(initial_angle)),
      target_angle_(clamp_angle(initial_angle)),
      default_speed_deg_per_sec_(sanitize_speed(default_speed_deg_per_sec)),
      active_speed_deg_per_sec_(sanitize_speed(default_speed_deg_per_sec)),
      is_busy_(false),
      last_update_us_(0),
      min_update_interval_ms_(min_update_interval_ms),
      max_time_step_ms_(max_time_step_ms),
      completion_task_(nullptr),
      completion_pending_(false)
{
}

void ServoController::set_speed(float speed_deg_per_sec)
{
    default_speed_deg_per_sec_ = sanitize_speed(speed_deg_per_sec);
    ESP_LOGI(kTag, "Default speed set to %.2f deg/s", default_speed_deg_per_sec_);
}

float ServoController::speed() const
{
    return default_speed_deg_per_sec_;
}

void ServoController::set_min_update_interval_ms(uint32_t interval_ms)
{
    min_update_interval_ms_ = interval_ms;
}

uint32_t ServoController::min_update_interval_ms() const
{
    return min_update_interval_ms_;
}

void ServoController::set_max_time_step_ms(uint32_t max_step_ms)
{
    max_time_step_ms_ = max_step_ms;
}

uint32_t ServoController::max_time_step_ms() const
{
    return max_time_step_ms_;
}

void ServoController::set_completion_task(TaskHandle_t task)
{
    completion_task_ = task;
}

esp_err_t ServoController::move_to(float angle,
                              std::optional<float> speed_deg_per_sec,
                              bool override_target)
{
    if (!servo_.is_initialized())
    {
        ESP_LOGE(kTag, "Cannot move servo: servo not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (is_busy_ && !override_target)
    {
        ESP_LOGW(kTag,
                 "move_to(%.2f deg) ignored: servo is busy moving to %.2f deg (override_target=false)",
                 angle,
                 target_angle_);
        return ESP_ERR_NOT_FINISHED;
    }

    if (is_busy_ && override_target)
    {
        ESP_LOGI(kTag,
                 "move_to(%.2f deg) overriding current target %.2f deg",
                 angle,
                 target_angle_);
    }

    target_angle_ = clamp_angle(angle);

    active_speed_deg_per_sec_ = speed_deg_per_sec.has_value()
                                    ? sanitize_speed(*speed_deg_per_sec)
                                    : default_speed_deg_per_sec_;

    // If already at target, do not enter busy state.
    if (std::fabs(target_angle_ - current_angle_) <= 0.0001f)
    {
        is_busy_ = false;
        completion_pending_ = false;
        last_update_us_ = 0;

        ESP_LOGW(kTag,
                 "Already at target angle %.2f deg, no movement needed",
                 current_angle_);

        return ESP_ERR_NOT_FINISHED;
    }

    is_busy_ = true;
    completion_pending_ = true;

    // Important:
    // reset timing so the first update() after a new motion command is skipped.
    // This avoids a large jump if some blocking code ran before the next loop.
    last_update_us_ = 0;

    ESP_LOGI(kTag,
             "Started move_to(%.2f deg) with speed %.2f deg/s (current=%.2f deg, target=%.2f deg)",
             target_angle_,
             active_speed_deg_per_sec_,
             current_angle_,
             target_angle_);

    return ESP_OK;
}

esp_err_t ServoController::update()
{
    if (!is_busy_)
    {
        return ESP_OK;
    }

    const int64_t now_us = esp_timer_get_time();

    // Skip the very first update after move_to(), to avoid a large jump caused
    // by an arbitrarily long delay before the first loop iteration.
    if (last_update_us_ == 0)
    {
        last_update_us_ = now_us;
        return ESP_OK;
    }

    const int64_t elapsed_us = now_us - last_update_us_;
    if (elapsed_us <= 0)
    {
        return ESP_OK;
    }

    const int64_t min_interval_us =
        static_cast<int64_t>(min_update_interval_ms_) * 1000;

    // If the loop is running very fast, wait until enough time has accumulated.
    if (elapsed_us < min_interval_us)
    {
        return ESP_OK;
    }

    // Accept this cycle as the new time anchor.
    last_update_us_ = now_us;

    // Clamp dt so a long pause/block does not create a huge jump.
    const int64_t max_step_us =
        static_cast<int64_t>(max_time_step_ms_) * 1000;

    const int64_t effective_elapsed_us =
        (elapsed_us > max_step_us) ? max_step_us : elapsed_us;

    const float dt_s =
        static_cast<float>(effective_elapsed_us) / 1'000'000.0f;

    const float max_step_deg = active_speed_deg_per_sec_ * dt_s;

    const float diff = target_angle_ - current_angle_;
    const float abs_diff = std::fabs(diff);

    if (abs_diff <= max_step_deg)
    {
        current_angle_ = target_angle_;
        esp_err_t err = servo_.set_angle(current_angle_);

        ESP_LOGI(kTag,
                 "Reached target angle %.2f deg",
                 current_angle_);

        if (completion_pending_ && completion_task_ != nullptr)
        {
            xTaskNotifyGive(completion_task_);
        }

        is_busy_ = false;
        completion_pending_ = false;
        last_update_us_ = 0;

        return err;
    }

    current_angle_ += (diff > 0.0f ? 1.0f : -1.0f) * max_step_deg;
    current_angle_ = clamp_angle(current_angle_);

    return servo_.set_angle(current_angle_);
}

bool ServoController::is_busy() const
{
    return is_busy_;
}

float ServoController::current_angle() const
{
    return current_angle_;
}

float ServoController::target_angle() const
{
    return target_angle_;
}

float ServoController::clamp_angle(float angle)
{
    if (angle < 0.0f)
    {
        ESP_LOGW(kTag, "Angle %.2f deg is below 0.0 deg; clamping to 0.0 deg", angle);
        return 0.0f;
    }
    if (angle > 180.0f)
    {
        ESP_LOGW(kTag, "Angle %.2f deg is above 180.0 deg; clamping to 180.0 deg", angle);
        return 180.0f;
    }
    return angle;
}

float ServoController::sanitize_speed(float speed_deg_per_sec)
{
    if (speed_deg_per_sec <= 0.0f)
    {
        ESP_LOGW(kTag, "Speed %.2f deg/s is not positive; using 1.0 deg/s", speed_deg_per_sec);
        return 1.0f;
    }
    return speed_deg_per_sec;
}