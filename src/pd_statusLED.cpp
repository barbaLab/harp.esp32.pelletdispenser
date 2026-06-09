#include "pd_statusLED.h"

#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr char kTag[] = "status_led";

constexpr gpio_num_t kStatusLedGpio = GPIO_NUM_33;
constexpr gpio_num_t kFlashLedGpio = GPIO_NUM_4;

constexpr uint16_t kMinBlinkPeriodMs = 50;
constexpr uint16_t kDefaultBlinkPeriodMs = 500;
constexpr uint16_t kFaultBlinkPeriodMs = 150;

std::atomic<StatusLed::Mode> g_mode{StatusLed::Mode::Off};
std::atomic<bool> g_state{false};
std::atomic<uint16_t> g_blink_period_ms{kDefaultBlinkPeriodMs};
std::atomic<bool> g_flash_led_state{false};

TickType_t g_last_toggle_tick = 0;

void apply_status_gpio_state(bool on)
{
    esp_err_t err = gpio_set_level(kStatusLedGpio, on ? 1 : 0);
    if (err != ESP_OK)
    {
        ESP_LOGW(kTag, "gpio_set_level failed: %s", esp_err_to_name(err));
    }
}

void apply_flash_gpio_state(bool on)
{
    esp_err_t err = gpio_set_level(kFlashLedGpio, on ? 1 : 0);
    if (err != ESP_OK)
    {
        ESP_LOGW(kTag, "flash gpio_set_level failed: %s", esp_err_to_name(err));
    }
}

void apply_current_state()
{
    const bool on = g_state.load(std::memory_order_relaxed);
    apply_status_gpio_state(on);
}

esp_err_t init_gpio_output(gpio_num_t pin)
{
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << static_cast<uint32_t>(pin));
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    return gpio_config(&io_conf);
}

} // namespace

namespace StatusLed {

void init()
{
    esp_err_t err = init_gpio_output(kStatusLedGpio);

    if (err != ESP_OK)
    {
        ESP_LOGE(kTag, "status gpio_config failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(kTag, "Initialized red status LED output on GPIO %d", static_cast<int>(kStatusLedGpio));

    g_mode.store(Mode::Off, std::memory_order_relaxed);
    g_state.store(false, std::memory_order_relaxed);
    g_blink_period_ms.store(kDefaultBlinkPeriodMs, std::memory_order_relaxed);
    g_last_toggle_tick = xTaskGetTickCount();

    apply_status_gpio_state(false);
}

void set_mode(Mode mode)
{
    g_mode.store(mode, std::memory_order_relaxed);
    g_last_toggle_tick = xTaskGetTickCount();

    switch (mode)
    {
    case Mode::Off:
        g_state.store(false, std::memory_order_relaxed);
        break;

    case Mode::On:
    case Mode::Auto:
    case Mode::Blink:
    case Mode::Fault:
        g_state.store(true, std::memory_order_relaxed);
        break;

    default:
        g_mode.store(Mode::Off, std::memory_order_relaxed);
        g_state.store(false, std::memory_order_relaxed);
        break;
    }

    apply_current_state();
}

Mode mode()
{
    return g_mode.load(std::memory_order_relaxed);
}

void set_state(bool on)
{
    g_state.store(on, std::memory_order_relaxed);
    apply_current_state();
}

bool state()
{
    return g_state.load(std::memory_order_relaxed);
}

void set_blink_period_ms(uint16_t period_ms)
{
    if (period_ms < kMinBlinkPeriodMs)
    {
        period_ms = kMinBlinkPeriodMs;
    }

    g_blink_period_ms.store(period_ms, std::memory_order_relaxed);
}

uint16_t blink_period_ms()
{
    return g_blink_period_ms.load(std::memory_order_relaxed);
}

void update()
{
    const auto current_mode = mode();

    if (current_mode != Mode::Blink && current_mode != Mode::Fault)
    {
        return;
    }

    const uint16_t period_ms =
        current_mode == Mode::Fault
            ? kFaultBlinkPeriodMs
            : blink_period_ms();

    TickType_t half_period_ticks = pdMS_TO_TICKS(period_ms / 2);
    if (half_period_ticks == 0)
    {
        half_period_ticks = 1;
    }

    const TickType_t now = xTaskGetTickCount();

    if ((now - g_last_toggle_tick) >= half_period_ticks)
    {
        g_last_toggle_tick = now;
        set_state(!state());
    }
}

} // namespace StatusLed

namespace FlashLed {

void init()
{
    esp_err_t err = init_gpio_output(kFlashLedGpio);
    if (err != ESP_OK)
    {
        ESP_LOGE(kTag, "flash gpio_config failed: %s", esp_err_to_name(err));
        return;
    }

    g_flash_led_state.store(false, std::memory_order_relaxed);
    apply_flash_gpio_state(false);
    ESP_LOGI(kTag, "Initialized flash LED output on GPIO %d", static_cast<int>(kFlashLedGpio));
}

void set_state(bool on)
{
    g_flash_led_state.store(on, std::memory_order_relaxed);
    apply_flash_gpio_state(on);
}

bool state()
{
    return g_flash_led_state.load(std::memory_order_relaxed);
}

} // namespace FlashLed