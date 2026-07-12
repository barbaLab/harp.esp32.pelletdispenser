#include "internal_iface.h"

#include <cstdint>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"

namespace
{
    constexpr char kTag[] = "status_led_mono";
    
    constexpr gpio_num_t kStatusLedGpio = static_cast<gpio_num_t>(CONFIG_STATUS_LED_GPIO);

    // Track current level to avoid redundant GPIO writes (e.g. during blink timer toggles).
    static bool s_level_on = false; // true = LED is on (GPIO=0, active-low)

    void mono_init()
    {
        gpio_config_t io_conf{};
        io_conf.pin_bit_mask  = (1ULL << static_cast<uint32_t>(kStatusLedGpio));
        io_conf.mode          = GPIO_MODE_OUTPUT;
        io_conf.pull_up_en    = GPIO_PULLUP_DISABLE;
        io_conf.pull_down_en  = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type     = GPIO_INTR_DISABLE;

        esp_err_t err = gpio_config(&io_conf);
        if (err != ESP_OK)
        {
            ESP_LOGE(kTag, "gpio_config failed: %s", esp_err_to_name(err));
            return;
        }
        // Active-low LED: level 0 = ON. Initialize to OFF by setting GPIO=1 first.
        gpio_set_level(kStatusLedGpio, 1);
        s_level_on = false;
        ESP_LOGI(kTag, "Initialized on GPIO %d", static_cast<int>(kStatusLedGpio));
    }

    void mono_set_state(bool on)
    {
        bool level = !on; // active-low: on=true -> GPIO=0, on=false -> GPIO=1
        if (level == s_level_on) return; // skip redundant write
        gpio_set_level(kStatusLedGpio, on ? 0 : 1);
        s_level_on = !on;
    }

    void mono_set_color(uint8_t, uint8_t, uint8_t) {} // no-op for mono

    void mono_set_brightness(uint8_t) {} // no-op for mono

    constexpr StatusLedDriver::VTable g_vtable = {
        mono_init, mono_set_state, mono_set_color, mono_set_brightness,
            []() noexcept { return false; },
            []() noexcept { return false; }
    };
}

namespace StatusLedDriver
{
    const VTable& get_vtable() { return g_vtable; }
}