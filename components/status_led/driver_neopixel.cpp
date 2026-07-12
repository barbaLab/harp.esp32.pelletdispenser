#include "internal_iface.h"

#include <cstdint>

#include "esp_err.h"
#include "esp_log.h"
#include "led_strip.h"

namespace
{
    constexpr char kTag[] = "status_led_neo";

    struct NeoState
    {
        led_strip_handle_t strip{};
        uint8_t brightness{255};
        uint8_t r{0}, g{0}, b{0};
        bool on{false};
    };

    static NeoState s_state{};

    void apply_color();

    void neo_init()
    {
        led_strip_config_t cfg{};
        cfg.strip_gpio_num          = CONFIG_STATUS_LED_NEOPIXEL_GPIO;
        cfg.max_leds                = 1;
        cfg.color_component_format  = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
        cfg.led_model               = LED_MODEL_WS2812;
        cfg.flags.invert_out        = false;

        led_strip_rmt_config_t rmt_cfg{};
        rmt_cfg.clk_src             = RMT_CLK_SRC_DEFAULT;
        rmt_cfg.resolution_hz       = 10 * 1000 * 1000; // 10 MHz, 0.1 us tick
        rmt_cfg.flags.with_dma      = false;

    #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
        rmt_cfg.mem_block_symbols   = 64;
    #endif

        esp_err_t err = led_strip_new_rmt_device(&cfg, &rmt_cfg, &s_state.strip);
        if (err != ESP_OK)
        {
            ESP_LOGE(kTag, "led_strip init failed: %s", esp_err_to_name(err));
            return;
        }

        s_state.brightness = CONFIG_STATUS_LED_BRIGHTNESS;
        s_state.r = CONFIG_STATUS_LED_DEFAULT_R;
        s_state.g = CONFIG_STATUS_LED_DEFAULT_G;
        s_state.b = CONFIG_STATUS_LED_DEFAULT_B;
        s_state.on = true;
        apply_color();

        ESP_LOGI(kTag, "NeoPixel initialized on GPIO %d", CONFIG_STATUS_LED_NEOPIXEL_GPIO);
    }

    void apply_color()
    {
        if (!s_state.strip) return;
        auto scale = [](uint8_t v, uint8_t brightness) {
            return static_cast<uint32_t>(v) * brightness / 255;
        };
        led_strip_set_pixel(
            s_state.strip,
            0,
            scale(s_state.r, s_state.brightness),
            scale(s_state.g, s_state.brightness),
            scale(s_state.b, s_state.brightness));
        led_strip_refresh(s_state.strip);
    }

    void neo_set_state(bool on)
    {
        if (!s_state.strip) return;
        s_state.on = on;
        if (on)
        {
            apply_color();
        } else
        {
            led_strip_clear(s_state.strip);
        }
    }

    void neo_set_color(uint8_t r, uint8_t g, uint8_t b)
    {
        s_state.r = r; s_state.g = g; s_state.b = b;
        // Re-apply only if currently on — avoids flicker when configuring before init()
        if (s_state.on) apply_color();
    }

    void neo_set_brightness(uint8_t v)
    {
        s_state.brightness = v & 0xFF;
        if (s_state.on) apply_color();
    }

    constexpr StatusLedDriver::VTable g_vtable = {
        neo_init, neo_set_state, neo_set_color, neo_set_brightness,
            []() noexcept { return true; },
            []() noexcept { return true; }
    };
}

namespace StatusLedDriver
{
    const VTable& get_vtable() { return g_vtable; }
}