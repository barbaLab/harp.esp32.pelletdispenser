#include "status_led.h"
#include "internal_iface.h"

#include <atomic>
#include <cstdint>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "freertos/task.h"

namespace
{
    constexpr char kTag[] = "status_led";

    constexpr uint16_t kMinBlinkMs      = 50;
    constexpr uint16_t kDefaultBlinkMs  = 500;
    constexpr uint16_t kFaultBlinkMs    = 150;

    std::atomic<StatusLed::Mode> g_mode{StatusLed::Mode::Off};
    std::atomic<bool>            g_state{false};
    std::atomic<uint16_t>        g_blink_period_ms{kDefaultBlinkMs};

    TimerHandle_t g_blink_timer         = nullptr;

    const char* mode_to_string(StatusLed::Mode mode) noexcept
    {
        switch (mode)
        {
            case StatusLed::Mode::Off:   return "Off";
            case StatusLed::Mode::On:    return "On";
            case StatusLed::Mode::Auto:  return "Auto";
            case StatusLed::Mode::Blink: return "Blink";
            case StatusLed::Mode::Fault: return "Fault";
            default:                     return "Unknown";
        }
    }

    // Timer callback toggles LED state. RGB drivers handle color re-application
    // internally via their stored s_state, so the vtable call is sufficient.
    void blink_timer_callback(TimerHandle_t handle)
    {
        (void)handle;
        bool new_state = !g_state.load();
        g_state.store(new_state);
        StatusLedDriver::get_vtable().set_state(new_state);
        ESP_LOGV(kTag, "Blink timer toggled LED to %s", new_state ? "ON" : "OFF");
    }

    static inline void start_timer(uint16_t period_ms)
    {
        if (g_blink_timer == nullptr) return;
        xTimerStart(g_blink_timer, 0);
    }

    static inline void stop_timer()
    {
        if (g_blink_timer == nullptr) return;
        xTimerStop(g_blink_timer, 0);
    }

    static inline void change_timer_period(uint16_t period_ms)
    {
        if (g_blink_timer == nullptr) return;
        xTimerChangePeriod(g_blink_timer, pdMS_TO_TICKS(period_ms / 2), 0);
    }
}

namespace StatusLed
{
    void init()
    {
        const auto& vt = StatusLedDriver::get_vtable();

        // Clean up any previous timer to avoid leaks on re-init.
        if (g_blink_timer != nullptr) {
            xTimerDelete(g_blink_timer, 0);
            g_blink_timer = nullptr;
        }

        vt.init();
        g_mode.store(Mode::Off);
        g_state.store(false);
        g_blink_period_ms.store(kDefaultBlinkMs);

        // Create a periodic auto-reload timer for blink/fault modes.
        g_blink_timer = xTimerCreate(
            "status_led_blink",
            pdMS_TO_TICKS(kDefaultBlinkMs / 2),
            pdTRUE,   // auto-reload
            nullptr,
            blink_timer_callback);

        ESP_LOGI(kTag, "Status LED initialized (%s%s)",
            vt.supports_color() ? "color+" : "", vt.supports_brightness() ? "brightness" : "mono");
    }

    void set_mode(Mode mode)
    {
        g_mode.store(mode);
        ESP_LOGV(kTag, "Status LED mode set to %s", mode_to_string(mode));

        switch (mode)
        {
            case Mode::Off:
                stop_timer();
                g_state.store(false);
                StatusLedDriver::get_vtable().set_state(false);
                break;

            case Mode::On:
                stop_timer();
                g_state.store(true);
                StatusLedDriver::get_vtable().set_state(true);
                break;

            case Mode::Auto:
                stop_timer();
                break;

            case Mode::Blink:
            case Mode::Fault:
                g_state.store(true);
                {
                    uint16_t period = (mode == Mode::Fault) ? kFaultBlinkMs : blink_period_ms();
                    if (period < kMinBlinkMs) period = kMinBlinkMs;
                    change_timer_period(period);
                    xTimerStart(g_blink_timer, 0);
                }
                StatusLedDriver::get_vtable().set_state(true);
                break;

            default:
                stop_timer();
                g_mode.store(Mode::Off);
                g_state.store(false);
                StatusLedDriver::get_vtable().set_state(false);
                break;
        }
    }

    Mode mode()             { return g_mode.load(); }
    void set_state(bool on) { g_state.store(on); StatusLedDriver::get_vtable().set_state(on); }
    bool state()            { return g_state.load(); }

    void set_blink_period_ms(uint16_t ms)
    {
        if (ms < kMinBlinkMs) ms = kMinBlinkMs;
        g_blink_period_ms.store(ms);

        auto cur = mode();
        if (cur == Mode::Blink || cur == Mode::Fault)
        {
            uint16_t period = (cur == Mode::Fault) ? kFaultBlinkMs : ms;
            change_timer_period(period);
        }
    }

    uint16_t blink_period_ms() { return g_blink_period_ms.load(); }

    void set_color(uint8_t r, uint8_t g, uint8_t b)
    {
        const auto& vt = StatusLedDriver::get_vtable();
        if (vt.supports_color())
        {
            auto cur = mode();
            if (cur == Mode::On || cur == Mode::Auto) {
                vt.set_color(r, g, b);
            }
        } else
        {
            ESP_LOGD(kTag, "set_color ignored: mono LED");
        }
    }

    void set_brightness(uint8_t v)
    {
        const auto& vt = StatusLedDriver::get_vtable();
        if (vt.supports_color())
        {
            auto cur = mode();
            if (cur == Mode::On || cur == Mode::Auto)
            {
                vt.set_brightness(v);
            }
        } else
        {
            ESP_LOGD(kTag, "set_brightness ignored: mono LED");
        }
    }
}