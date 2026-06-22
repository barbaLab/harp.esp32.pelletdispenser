#include "pd_dispenser.h"

#include <cmath>
#include <atomic>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "pd_detector.h"

// ---------------------------------------------------------------------------
// Hardware constants  — adjust for your PCB layout
// ---------------------------------------------------------------------------
namespace {

constexpr char kTag[] = "pd_dispenser";

// Servo GPIO
constexpr gpio_num_t kServoGpio  = GPIO_NUM_14;

// LEDC channel for servo PWM (50 Hz, ~20 ms period)
constexpr ledc_timer_t   kLedcTimer   = LEDC_TIMER_1;
constexpr ledc_channel_t kLedcChannel = LEDC_CHANNEL_1;
constexpr uint32_t       kPwmFreqHz   = 50;
constexpr ledc_timer_bit_t kPwmResolution = LEDC_TIMER_16_BIT; // 65,535 counts @ 50Hz
constexpr uint16_t bg_deg = 5; // degrees within which to capture background

// Pulse widths (µs)  —  map angle→duty
constexpr uint32_t kPulseMinUs  = 500;   // 0°
constexpr uint32_t kPulseMaxUs  = 2500;  // 180°

// Travel positions (degrees)
constexpr float kHomeAngle      = 92.0f;
constexpr float kDispenseAngle  =  1.0f;

// Motion controller tick rate (ms)
constexpr TickType_t kUpdateIntervalTicks = pdMS_TO_TICKS(30);

// ---------------------------------------------------------------------------
// Internal state
// ---------------------------------------------------------------------------
std::atomic<float>  g_current_angle{kHomeAngle};
std::atomic<float>  g_target_angle {kHomeAngle};
std::atomic<float>  g_speed_dps   {50.0f};    // degrees/second
std::atomic<bool>   g_busy        {false};

std::atomic<TickType_t> g_last_tick{0};

// Convert an angle in [0, 180] to a LEDC duty count
uint32_t angle_to_duty(float angle)
{
    if (angle < 0.0f)  angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;

    // Period ticks at the chosen resolution
    const uint32_t period_ticks = (1u << static_cast<uint32_t>(kPwmResolution));
    const float period_us = 1'000'000.0f / static_cast<float>(kPwmFreqHz);

    const float pulse_us = kPulseMinUs +
        (kPulseMaxUs - kPulseMinUs) * (angle / 180.0f);

    return static_cast<uint32_t>((pulse_us / period_us) * static_cast<float>(period_ticks));
}

void apply_angle(float angle)
{
    const uint32_t duty = angle_to_duty(angle);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, kLedcChannel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, kLedcChannel);
    g_current_angle.store(angle, std::memory_order_relaxed);
}

} // anonymous namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
namespace Dispenser {

void init()
{
    // Configure LEDC timer
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode      = LEDC_LOW_SPEED_MODE;
    timer_cfg.timer_num       = kLedcTimer;
    timer_cfg.duty_resolution = kPwmResolution;
    timer_cfg.freq_hz         = kPwmFreqHz;
    timer_cfg.clk_cfg         = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    // Configure LEDC channel
    ledc_channel_config_t ch_cfg = {};
    ch_cfg.gpio_num   = kServoGpio;
    ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ch_cfg.channel    = kLedcChannel;
    ch_cfg.timer_sel  = kLedcTimer;
    ch_cfg.duty       = angle_to_duty(kHomeAngle);
    ch_cfg.hpoint     = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

    g_current_angle.store(kHomeAngle, std::memory_order_relaxed);
    g_target_angle .store(kHomeAngle, std::memory_order_relaxed);
    g_busy         .store(false,      std::memory_order_relaxed);
    g_last_tick = xTaskGetTickCount();

    ESP_LOGI(kTag, "Servo initialised on GPIO %d, home=%.1f°",
             static_cast<int>(kServoGpio), kHomeAngle);
}

void dispense(uint16_t speed_deg_per_sec, uint8_t target_deg)
{
    if (speed_deg_per_sec == 0) speed_deg_per_sec = 360;
    g_speed_dps.store(static_cast<float>(speed_deg_per_sec), std::memory_order_relaxed);
    g_target_angle.store(static_cast<float>(target_deg), std::memory_order_relaxed);
    g_busy.store(true, std::memory_order_relaxed);
    ESP_LOGI(kTag, "dispense → target=%.1f° speed=%u°/s", static_cast<float>(target_deg), speed_deg_per_sec);
}

void reset_to_home(uint16_t speed_deg_per_sec, uint8_t target_deg)
{
    if (speed_deg_per_sec == 0) speed_deg_per_sec = 360;
    g_speed_dps.store(static_cast<float>(speed_deg_per_sec), std::memory_order_relaxed);
    g_target_angle.store(static_cast<float>(target_deg), std::memory_order_relaxed);
    g_busy.store(true, std::memory_order_relaxed);
    ESP_LOGI(kTag, "reset_to_home → target=%.1f° speed=%u°/s", static_cast<float>(target_deg), speed_deg_per_sec);
}

void update()
{        
    if (!g_busy.load(std::memory_order_relaxed))
        return;

    if (g_last_tick.load(std::memory_order_relaxed) == 0) {
        g_last_tick.store(xTaskGetTickCount(), std::memory_order_relaxed);
        return; // skip update on first call to avoid large elapsed time
    }

    const TickType_t now = xTaskGetTickCount();
    const TickType_t elapsed_ticks = now - g_last_tick.load(std::memory_order_relaxed);
    g_last_tick.store(now, std::memory_order_relaxed);

    const float dt_s = pdTICKS_TO_MS(elapsed_ticks) / 1000.0f;
    const float step_deg = g_speed_dps.load(std::memory_order_relaxed) * dt_s;

    float current = g_current_angle.load(std::memory_order_relaxed);
    const float target = g_target_angle.load(std::memory_order_relaxed);
    const float diff   = target - current;

    if (std::fabs(diff) <= bg_deg && !Detector::has_background())
    {
        Detector::capture_background();
    }
    else if (std::fabs(diff) > bg_deg && Detector::has_background())
    {
        Detector::clear_background();
    }

    if (std::fabs(diff) <= step_deg)
    {
        ESP_LOGD(kTag, "moving... current=%.1f° target=%.1f°, diff=%.1f°", current, target, diff);
        current = target;
        g_busy.store(false, std::memory_order_relaxed);
        g_last_tick.store(0, std::memory_order_relaxed); // reset tick to avoid large dt on next command
    }
    else
    {
        current += (diff > 0.0f ? 1.0f : -1.0f) * step_deg;
        ESP_LOGD(kTag, "moving... current=%.1f° target=%.1f°, diff=%.1f°", current, target, diff);
    }

    apply_angle(current);
}

bool is_busy()
{
    return g_busy.load(std::memory_order_relaxed);
}

float current_angle()
{
    return g_current_angle.load(std::memory_order_relaxed);
}

} // namespace Dispenser
