#include "servo.h"

#include <utility>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "soc/soc_caps.h"

namespace
{
    constexpr char kTag[] = "servo";
    constexpr gpio_num_t kInvalidGpio = static_cast<gpio_num_t>(-1);

    struct TimerEntry
    {
        bool used = false;
        ledc_mode_t mode = LEDC_LOW_SPEED_MODE;
        ledc_timer_t timer = LEDC_TIMER_0;
        uint32_t freq_hz = 0;
        ledc_timer_bit_t resolution = LEDC_TIMER_1_BIT;
        ledc_clk_cfg_t clk_cfg = LEDC_AUTO_CLK;
        uint32_t ref_count = 0;
    };

    struct ChannelEntry
    {
        bool used = false;
        ledc_mode_t mode = LEDC_LOW_SPEED_MODE;
        ledc_channel_t channel = LEDC_CHANNEL_0;
        gpio_num_t gpio = kInvalidGpio;
    };

    // Sparse fixed-capacity registries (no heap allocation)
    constexpr int kMaxTrackedTimers = 8;
    TimerEntry g_timer_entries[kMaxTrackedTimers];

#if SOC_LEDC_CHANNEL_NUM
    constexpr int kMaxChannelsPerMode = SOC_LEDC_CHANNEL_NUM;
#else
    constexpr int kMaxChannelsPerMode = 8; // safe fallback
#endif

#if SOC_LEDC_SUPPORT_HS_MODE
    constexpr int kSpeedModeCount = 2; // LOW + HIGH
#else
    constexpr int kSpeedModeCount = 1; // LOW only
#endif

    constexpr int kMaxTrackedChannels = kSpeedModeCount * kMaxChannelsPerMode;
    ChannelEntry g_channel_entries[kMaxTrackedChannels];

    StaticSemaphore_t g_registry_lock_buffer;
    SemaphoreHandle_t g_registry_lock = nullptr;

    SemaphoreHandle_t get_registry_lock()
    {
        if (g_registry_lock == nullptr)
        {
            g_registry_lock = xSemaphoreCreateMutexStatic(&g_registry_lock_buffer);
        }
        return g_registry_lock;
    }

    class RegistryLockGuard
    {
    public:
        RegistryLockGuard()
            : lock_(get_registry_lock()),
              locked_(false)
        {
            if (lock_ != nullptr)
            {
                locked_ = (xSemaphoreTake(lock_, portMAX_DELAY) == pdTRUE);
            }
        }

        ~RegistryLockGuard()
        {
            if (locked_)
            {
                xSemaphoreGive(lock_);
            }
        }

        bool locked() const
        {
            return locked_;
        }

    private:
        SemaphoreHandle_t lock_;
        bool locked_;
    };

    TimerEntry *find_timer_entry(ledc_mode_t mode, ledc_timer_t timer)
    {
        for (auto &entry : g_timer_entries)
        {
            if (entry.used &&
                entry.mode == mode &&
                entry.timer == timer)
            {
                return &entry;
            }
        }
        return nullptr;
    }

    TimerEntry *allocate_timer_entry()
    {
        for (auto &entry : g_timer_entries)
        {
            if (!entry.used)
            {
                entry.used = true;
                return &entry;
            }
        }
        return nullptr;
    }

    ChannelEntry *find_channel_entry(ledc_mode_t mode, ledc_channel_t channel)
    {
        for (auto &entry : g_channel_entries)
        {
            if (entry.used &&
                entry.mode == mode &&
                entry.channel == channel)
            {
                return &entry;
            }
        }
        return nullptr;
    }

    ChannelEntry *allocate_channel_entry()
    {
        for (auto &entry : g_channel_entries)
        {
            if (!entry.used)
            {
                entry.used = true;
                return &entry;
            }
        }
        return nullptr;
    }

    bool is_valid_channel_index(int ch)
    {
        return ch >= 0 && ch < kMaxChannelsPerMode;
    }
}

Servo::Servo(gpio_num_t servo_gpio,
             ledc_channel_t channel,
             ledc_timer_t timer,
             ledc_mode_t speed_mode)
    : servo_gpio_(servo_gpio),
      channel_(channel),
      timer_(timer),
      speed_mode_(speed_mode),
      initialized_(false)
{
}

Servo::~Servo()
{
    (void)deinit();
}

Servo::Servo(Servo &&other) noexcept
    : servo_gpio_(other.servo_gpio_),
      channel_(other.channel_),
      timer_(other.timer_),
      speed_mode_(other.speed_mode_),
      initialized_(other.initialized_)
{
    other.servo_gpio_ = kInvalidGpio;
    other.channel_ = kAutoChannel;
    other.timer_ = LEDC_TIMER_0;
    other.speed_mode_ = LEDC_LOW_SPEED_MODE;
    other.initialized_ = false;
}

Servo &Servo::operator=(Servo &&other) noexcept
{
    if (this != &other)
    {
        (void)deinit();

        servo_gpio_ = other.servo_gpio_;
        channel_ = other.channel_;
        timer_ = other.timer_;
        speed_mode_ = other.speed_mode_;
        initialized_ = other.initialized_;

        other.servo_gpio_ = kInvalidGpio;
        other.channel_ = kAutoChannel;
        other.timer_ = LEDC_TIMER_0;
        other.speed_mode_ = LEDC_LOW_SPEED_MODE;
        other.initialized_ = false;
    }

    return *this;
}

esp_err_t Servo::ensure_timer_initialized_locked(ledc_mode_t speed_mode,
                                                 ledc_timer_t timer,
                                                 uint32_t freq_hz,
                                                 ledc_timer_bit_t resolution,
                                                 ledc_clk_cfg_t clk_cfg)
{
    TimerEntry *entry = find_timer_entry(speed_mode, timer);

    if (entry == nullptr)
    {
        entry = allocate_timer_entry();
        if (entry == nullptr)
        {
            ESP_LOGE(kTag, "No free timer tracking slots available");
            return ESP_ERR_NO_MEM;
        }

        ledc_timer_config_t timer_cfg = {};
        timer_cfg.speed_mode = speed_mode;
        timer_cfg.timer_num = timer;
        timer_cfg.duty_resolution = resolution;
        timer_cfg.freq_hz = freq_hz;
        timer_cfg.clk_cfg = clk_cfg;

        const esp_err_t err = ledc_timer_config(&timer_cfg);
        if (err != ESP_OK)
        {
            entry->used = false;
            ESP_LOGE(kTag,
                     "ledc_timer_config failed for timer=%d mode=%d: %s",
                     static_cast<int>(timer),
                     static_cast<int>(speed_mode),
                     esp_err_to_name(err));
            return err;
        }

        entry->mode = speed_mode;
        entry->timer = timer;
        entry->freq_hz = freq_hz;
        entry->resolution = resolution;
        entry->clk_cfg = clk_cfg;
        entry->ref_count = 1;

        ESP_LOGI(kTag,
                 "Initialized timer=%d mode=%d freq=%luHz res=%d clk=%d ref_count=%lu",
                 static_cast<int>(timer),
                 static_cast<int>(speed_mode),
                 static_cast<unsigned long>(freq_hz),
                 static_cast<int>(resolution),
                 static_cast<int>(clk_cfg),
                 static_cast<unsigned long>(entry->ref_count));

        return ESP_OK;
    }

    if (entry->freq_hz != freq_hz ||
        entry->resolution != resolution ||
        entry->clk_cfg != clk_cfg)
    {
        ESP_LOGE(kTag,
                 "Timer conflict for timer=%d mode=%d\n"
                 "  existing : freq=%luHz res=%d clk=%d\n"
                 "  requested: freq=%luHz res=%d clk=%d",
                 static_cast<int>(timer),
                 static_cast<int>(speed_mode),
                 static_cast<unsigned long>(entry->freq_hz),
                 static_cast<int>(entry->resolution),
                 static_cast<int>(entry->clk_cfg),
                 static_cast<unsigned long>(freq_hz),
                 static_cast<int>(resolution),
                 static_cast<int>(clk_cfg));

        return ESP_ERR_INVALID_STATE;
    }

    entry->ref_count++;

    ESP_LOGI(kTag,
             "Reused timer=%d mode=%d ref_count=%lu",
             static_cast<int>(timer),
             static_cast<int>(speed_mode),
             static_cast<unsigned long>(entry->ref_count));

    return ESP_OK;
}

esp_err_t Servo::reserve_channel_locked(ledc_mode_t speed_mode,
                                        ledc_channel_t &channel,
                                        gpio_num_t gpio)
{
    // Auto-assign path
    if (channel == kAutoChannel)
    {
        for (int ch = 0; ch < kMaxChannelsPerMode; ++ch)
        {
            const ledc_channel_t candidate = static_cast<ledc_channel_t>(ch);

            if (find_channel_entry(speed_mode, candidate) == nullptr)
            {
                ChannelEntry *entry = allocate_channel_entry();
                if (entry == nullptr)
                {
                    ESP_LOGE(kTag, "No free channel tracking slots available");
                    return ESP_ERR_NO_MEM;
                }

                entry->mode = speed_mode;
                entry->channel = candidate;
                entry->gpio = gpio;
                channel = candidate;

                ESP_LOGI(kTag,
                         "Auto-assigned channel=%d mode=%d gpio=%d",
                         ch,
                         static_cast<int>(speed_mode),
                         static_cast<int>(gpio));

                return ESP_OK;
            }
        }

        ESP_LOGE(kTag, "No free LEDC channels available for mode=%d",
                 static_cast<int>(speed_mode));
        return ESP_ERR_NOT_FOUND;
    }

    // Explicit-channel path
    const int requested = static_cast<int>(channel);
    if (!is_valid_channel_index(requested))
    {
        ESP_LOGE(kTag, "Invalid LEDC channel index: %d", requested);
        return ESP_ERR_INVALID_ARG;
    }

    ChannelEntry *existing = find_channel_entry(speed_mode, channel);
    if (existing != nullptr)
    {
        ESP_LOGE(kTag,
                 "Requested channel already in use: channel=%d mode=%d existing_gpio=%d requested_gpio=%d",
                 requested,
                 static_cast<int>(speed_mode),
                 static_cast<int>(existing->gpio),
                 static_cast<int>(gpio));
        return ESP_ERR_INVALID_STATE;
    }

    ChannelEntry *entry = allocate_channel_entry();
    if (entry == nullptr)
    {
        ESP_LOGE(kTag, "No free channel tracking slots available");
        return ESP_ERR_NO_MEM;
    }

    entry->mode = speed_mode;
    entry->channel = channel;
    entry->gpio = gpio;

    ESP_LOGI(kTag,
             "Reserved explicit channel=%d mode=%d gpio=%d",
             requested,
             static_cast<int>(speed_mode),
             static_cast<int>(gpio));

    return ESP_OK;
}

void Servo::release_channel_locked(ledc_mode_t speed_mode,
                                   ledc_channel_t channel,
                                   gpio_num_t gpio)
{
    ChannelEntry *entry = find_channel_entry(speed_mode, channel);
    if (entry == nullptr)
    {
        return;
    }

    if (entry->gpio != gpio)
    {
        ESP_LOGW(kTag,
                 "Channel release ignored due to GPIO mismatch: channel=%d mode=%d entry_gpio=%d requested_gpio=%d",
                 static_cast<int>(channel),
                 static_cast<int>(speed_mode),
                 static_cast<int>(entry->gpio),
                 static_cast<int>(gpio));
        return;
    }

    entry->used = false;
    entry->mode = LEDC_LOW_SPEED_MODE;
    entry->channel = LEDC_CHANNEL_0;
    entry->gpio = kInvalidGpio;

    ESP_LOGI(kTag,
             "Released channel=%d mode=%d gpio=%d",
             static_cast<int>(channel),
             static_cast<int>(speed_mode),
             static_cast<int>(gpio));
}

void Servo::release_timer_locked(ledc_mode_t speed_mode,
                                 ledc_timer_t timer)
{
    TimerEntry *entry = find_timer_entry(speed_mode, timer);
    if (entry == nullptr)
    {
        return;
    }

    if (entry->ref_count > 0)
    {
        entry->ref_count--;
    }

    ESP_LOGI(kTag,
             "Released timer reference timer=%d mode=%d ref_count=%lu",
             static_cast<int>(timer),
             static_cast<int>(speed_mode),
             static_cast<unsigned long>(entry->ref_count));

    if (entry->ref_count == 0)
    {
        entry->used = false;
        entry->mode = LEDC_LOW_SPEED_MODE;
        entry->timer = LEDC_TIMER_0;
        entry->freq_hz = 0;
        entry->resolution = LEDC_TIMER_1_BIT;
        entry->clk_cfg = LEDC_AUTO_CLK;

        ESP_LOGI(kTag,
                 "Freed timer registry entry timer=%d mode=%d",
                 static_cast<int>(timer),
                 static_cast<int>(speed_mode));
    }
}

esp_err_t Servo::init()
{
    RegistryLockGuard lock_guard;
    if (!lock_guard.locked())
    {
        ESP_LOGE(kTag, "Failed to acquire registry lock for init");
        return ESP_FAIL;
    }

    if (initialized_)
    {
        ESP_LOGE(kTag, "Servo instance already initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // 1) Reserve/configure timer
    esp_err_t err = ensure_timer_initialized_locked(
        speed_mode_,
        timer_,
        kPwmFreqHz,
        kPwmResolution,
        kClkCfg);

    if (err != ESP_OK)
    {
        return err;
    }

    // 2) Reserve/assign channel
    err = reserve_channel_locked(speed_mode_, channel_, servo_gpio_);
    if (err != ESP_OK)
    {
        release_timer_locked(speed_mode_, timer_);
        return err;
    }

    // 3) Configure hardware channel
    ledc_channel_config_t channel_cfg = {};
    channel_cfg.gpio_num = servo_gpio_;
    channel_cfg.speed_mode = speed_mode_;
    channel_cfg.channel = channel_;
    channel_cfg.timer_sel = timer_;
    channel_cfg.duty = 0;
    channel_cfg.hpoint = 0;

    err = ledc_channel_config(&channel_cfg);
    if (err != ESP_OK)
    {
        ESP_LOGE(kTag, "ledc_channel_config failed: %s", esp_err_to_name(err));

        release_channel_locked(speed_mode_, channel_, servo_gpio_);
        release_timer_locked(speed_mode_, timer_);

        return err;
    }

    initialized_ = true;

    ESP_LOGI(kTag,
             "Servo initialized on GPIO %d (channel=%d, timer=%d, mode=%d)",
             static_cast<int>(servo_gpio_),
             static_cast<int>(channel_),
             static_cast<int>(timer_),
             static_cast<int>(speed_mode_));

    return ESP_OK;
}

esp_err_t Servo::deinit()
{
    RegistryLockGuard lock_guard;
    if (!lock_guard.locked())
    {
        ESP_LOGE(kTag, "Failed to acquire registry lock for deinit");
        return ESP_FAIL;
    }

    if (!initialized_)
    {
        return ESP_OK;
    }

    (void)ledc_stop(speed_mode_, channel_, 0);

    release_channel_locked(speed_mode_, channel_, servo_gpio_);
    release_timer_locked(speed_mode_, timer_);

    initialized_ = false;

    ESP_LOGI(kTag,
             "Servo deinitialized on GPIO %d (channel=%d, timer=%d, mode=%d)",
             static_cast<int>(servo_gpio_),
             static_cast<int>(channel_),
             static_cast<int>(timer_),
             static_cast<int>(speed_mode_));

    return ESP_OK;
}

esp_err_t Servo::set_angle(float angle)
{
    if (!initialized_)
    {
        ESP_LOGE(kTag, "Servo not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    const uint32_t duty = angle_to_duty(angle);

    esp_err_t err = ledc_set_duty(speed_mode_, channel_, duty);
    if (err != ESP_OK)
    {
        ESP_LOGE(kTag, "ledc_set_duty failed: %s", esp_err_to_name(err));
        return err;
    }

    err = ledc_update_duty(speed_mode_, channel_);
    if (err != ESP_OK)
    {
        ESP_LOGE(kTag, "ledc_update_duty failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGV(kTag,
             "Set servo angle to %.2f degrees (duty=%lu) on GPIO %d (channel=%d, timer=%d, mode=%d)",
             angle,
             static_cast<unsigned long>(duty),
             static_cast<int>(servo_gpio_),
             static_cast<int>(channel_),
             static_cast<int>(timer_),
             static_cast<int>(speed_mode_));

    return ESP_OK;
}

uint32_t Servo::angle_to_duty(float angle) const
{
    if (angle < 0.0f)
    {
        ESP_LOGW(kTag, "Angle %.2f deg is below 0.0 deg; clamping to 0.0 deg", angle);
        angle = 0.0f;
    }
    else if (angle > 180.0f)
    {
        ESP_LOGW(kTag, "Angle %.2f deg is above 180.0 deg; clamping to 180.0 deg", angle);
        angle = 180.0f;
    }
    const uint32_t pulse_width_us =
        kPulseMinUs +
        static_cast<uint32_t>((angle / 180.0f) * (kPulseMaxUs - kPulseMinUs));

    const uint32_t max_duty =
        (1u << static_cast<uint32_t>(kPwmResolution)) - 1u;

    const uint32_t period_us = 1000000u / kPwmFreqHz;

    return (pulse_width_us * max_duty) / period_us;
}