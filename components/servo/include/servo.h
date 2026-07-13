#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"

class Servo
{
public:
    static constexpr ledc_channel_t kAutoChannel =
        static_cast<ledc_channel_t>(-1);

    Servo(gpio_num_t servo_gpio,
          ledc_channel_t channel = kAutoChannel,
          ledc_timer_t timer = LEDC_TIMER_0,
          ledc_mode_t speed_mode = LEDC_LOW_SPEED_MODE);

    ~Servo();

    // Non-copyable: this class owns hardware resources
    Servo(const Servo &) = delete;
    Servo &operator=(const Servo &) = delete;

    // Movable: ownership can be transferred safely
    Servo(Servo &&other) noexcept;
    Servo &operator=(Servo &&other) noexcept;

    esp_err_t init();
    esp_err_t deinit();
    esp_err_t set_angle(float angle);

    bool is_initialized() const { return initialized_; }

    gpio_num_t gpio() const { return servo_gpio_; }
    ledc_channel_t channel() const { return channel_; }
    ledc_timer_t timer() const { return timer_; }
    ledc_mode_t speed_mode() const { return speed_mode_; }

private:
    // These helpers are called only while the registry lock is already held.
    static esp_err_t ensure_timer_initialized_locked(ledc_mode_t speed_mode,
                                                     ledc_timer_t timer,
                                                     uint32_t freq_hz,
                                                     ledc_timer_bit_t resolution,
                                                     ledc_clk_cfg_t clk_cfg);

    static esp_err_t reserve_channel_locked(ledc_mode_t speed_mode,
                                            ledc_channel_t &channel,
                                            gpio_num_t gpio);

    static void release_channel_locked(ledc_mode_t speed_mode,
                                       ledc_channel_t channel,
                                       gpio_num_t gpio);

    static void release_timer_locked(ledc_mode_t speed_mode,
                                     ledc_timer_t timer);

    uint32_t angle_to_duty(float angle) const;

private:
    gpio_num_t servo_gpio_;
    ledc_channel_t channel_;
    ledc_timer_t timer_;
    ledc_mode_t speed_mode_;
    bool initialized_;

    static constexpr uint32_t kPwmFreqHz = 50;
    static constexpr ledc_timer_bit_t kPwmResolution = LEDC_TIMER_13_BIT;
    static constexpr uint32_t kPulseMinUs = 500;  // 0°
    static constexpr uint32_t kPulseMaxUs = 2500; // 180°
    static constexpr ledc_clk_cfg_t kClkCfg = LEDC_AUTO_CLK;
};