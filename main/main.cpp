#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <esp_log.h>
#include "bt_log_bridge.h"

#include <harp_core.h>
#include <harp_synchronizer.h>
#include <harp_c_app.h>

#include "app_register_map.h"

namespace
{
    constexpr char          kMainLogTag[]       = "main";

    constexpr uint16_t      kWhoAmI             = 0x0001;
    constexpr uint8_t       kHwVersionMajor     = 1;
    constexpr uint8_t       kHwVersionMinor     = 0;
    constexpr uint8_t       kFwVersionMajor     = 0;
    constexpr uint8_t       kFwVersionMinor     = 1;
    constexpr char          kDeviceName[]       = "Pellet Dispenser";
    constexpr uint8_t       kTag[]              = "PD";

    constexpr bool          kEnableUartSync     = true;
    constexpr uart_port_t   kSyncUartPort       = UART_NUM_2;
    constexpr gpio_num_t    kSyncUartRxPin      = GPIO_NUM_2;

    constexpr uint32_t      kHarpTaskStackWords = 4096;
    constexpr UBaseType_t   kHarpTaskPriority   = configMAX_PRIORITIES - 1;
    constexpr BaseType_t    kHarpTaskCore       = 0;

    constexpr uint32_t      kAppTaskStackWords  = 4096;
    constexpr UBaseType_t   kAppTaskPriority    = configMAX_PRIORITIES - 2;
    constexpr BaseType_t    kAppTaskCore        = 1;

    // ── Combined register map ──────────────────────────────────────────────────
    #define SPECENTRY(NS, FIELD, TYPE, READ_FN, WRITE_FN, IS_VOLATILE) \
        {reinterpret_cast<volatile uint8_t *>(&NS::FIELD), \
         static_cast<uint8_t>(sizeof(NS::FIELD)), TYPE, IS_VOLATILE},

    static RegSpecs g_app_specs[AppRegisterMap::TotalRegisterCount] = {
        APP_REGISTER_LIST(SPECENTRY)};

    #undef SPECENTRY

    #define FNENTRY(NS, FIELD, TYPE, READ_FN, WRITE_FN, IS_VOLATILE) \
        {NS::READ_FN, NS::WRITE_FN},

    static RegFnPair g_app_fns[AppRegisterMap::TotalRegisterCount] = {
        APP_REGISTER_LIST(FNENTRY)};

    #undef FNENTRY

    void app_update()
    {
        // StatusLedAppRegs::update();
    }

    void app_reset()
    {
        StatusLedAppRegs::reset();
        DispenserAppRegs::reset();
        DetectorAppRegs::reset();
    }

    void harp_task(void *)
    {
        while (true)
        {
            HarpCore::instance().run();
            vTaskDelay(1);
        }
    }

    void app_task(void *)
    {
        while (true)
        {
            app_update();
            vTaskDelay(1);
        }
    }
}

extern "C" void app_main(void)
{
    bt_log_init();
    // Short boot delay — useful for USB enumeration / logging capture
    for (int remaining = 3; remaining > 0; --remaining)
    {
        ESP_LOGI(kMainLogTag, "Starting in %d...", remaining);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGI(kMainLogTag, "Reset reason: %d  Cores: %d",
             static_cast<int>(esp_reset_reason()),
             static_cast<int>(portNUM_PROCESSORS));
    
    app_reset();

    HarpCApp::init(
        kWhoAmI,
        kHwVersionMajor, kHwVersionMinor,
        kFwVersionMajor, kFwVersionMinor,
        kDeviceName,
        kTag,
        nullptr, //app register values owned per-module
        g_app_specs,
        g_app_fns,
        AppRegisterMap::TotalRegisterCount,
        app_update,
        app_reset);

    ESP_LOGI(kMainLogTag, "HarpCApp initialized");

    if (kEnableUartSync)
    {
        auto sync_cfg = HarpSynchronizer::Config{
            .uart_id                = kSyncUartPort,
            .sync_rx_gpio           = kSyncUartRxPin,
            .sync_tx_gpio           = GPIO_NUM_NC,
            .hw_timestamp_enabled   = true,
            .capability_bits        = 0,
            .default_mode_bits      = 0
        };

        auto &sync = HarpSynchronizer::init(sync_cfg);
        HarpCore::set_synchronizer(&sync);
        ESP_LOGI(kMainLogTag, "UART synchronizer enabled on uart=%d rx_pin=%u",
                 static_cast<int>(kSyncUartPort), static_cast<unsigned>(kSyncUartRxPin));
    }

    const BaseType_t harp_task_ok = xTaskCreatePinnedToCore(
        harp_task,
        "harp_task",
        kHarpTaskStackWords,
        nullptr,
        kHarpTaskPriority,
        nullptr,
        kHarpTaskCore);

    const BaseType_t app_task_ok = xTaskCreatePinnedToCore(
        app_task,
        "app_task",
        kAppTaskStackWords,
        nullptr,
        kAppTaskPriority,
        nullptr,
        kAppTaskCore);

    if (harp_task_ok != pdPASS || app_task_ok != pdPASS)
    {
        ESP_LOGE(kMainLogTag, "Failed to create tasks: harp=%d app=%d",
                 static_cast<int>(harp_task_ok), static_cast<int>(app_task_ok));
        while (true)
        {
            vTaskDelay(portMAX_DELAY);
        }
    }

    vTaskDelete(nullptr);
}