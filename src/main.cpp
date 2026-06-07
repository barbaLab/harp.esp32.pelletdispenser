#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <esp_log.h>
#include "bt_log_bridge.h"

#include <core_registers.h>
#include <harp_c_app.h>
#include <harp_core.h>
#include <harp_synchronizer.h>

#include "app_statusLED.h"
#include "bb_statusLED.h"


namespace {

constexpr char kMainLogTag[] = "main";

constexpr uint16_t kWhoAmI = 0x0001;
constexpr uint8_t kHwVersionMajor = 1;
constexpr uint8_t kHwVersionMinor = 0;
constexpr uint8_t kAssemblyVersion = 1;
constexpr uint8_t kFwVersionMajor = 0;
constexpr uint8_t kFwVersionMinor = 1;
constexpr uint16_t kSerialNumber = 1;
constexpr char kDeviceName[] = "harp.esp32.pelletdispenser";
constexpr uint8_t kTag[] = "HARP_ESP_PD";

// Set true to lock Harp time to an external sync pulse source.
constexpr bool kEnableUartSync = false;
constexpr uart_port_t kSyncUartPort = UART_NUM_2;
constexpr uint8_t kSyncUartRxPin = 16;

// Keep this low to preserve USB/Harp responsiveness.
constexpr TickType_t kCoreLoopDelayTicks = 1;

constexpr uint32_t kCoreTaskStackWords = 4096;
constexpr UBaseType_t kCoreTaskPriority = 8;
constexpr BaseType_t kCoreTaskCore = 1;

void core_task(void* /*arg*/)
{
    for (;;)
    {
        HarpCApp::instance().run();
        vTaskDelay(kCoreLoopDelayTicks);
    }
}

} // namespace

extern "C" void app_main(void)
{
    bt_log_init();

    for (int remaining = 10; remaining > 0; --remaining)
    {
        ESP_LOGI("Main", "Starting in %d...", remaining);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGI(kMainLogTag, "app_main start");

    StatusLed::init();
    FlashLed::init();

    HarpCApp::init(
        kWhoAmI,
        kHwVersionMajor, kHwVersionMinor,
        kAssemblyVersion,
        kFwVersionMajor, kFwVersionMinor,
        kSerialNumber,
        kDeviceName,
        kTag,
        (void*)&StatusLedAppRegs::values,
        StatusLedAppRegs::specs,
        StatusLedAppRegs::functions,
        StatusLedAppRegs::REGISTER_COUNT,
        &StatusLedAppRegs::update,
        &StatusLedAppRegs::reset);

    ESP_LOGI(kMainLogTag,
             "HarpCApp initialized (LED state reg=%u, mode reg=%u, flash reg=%u, app_start=%u)",
             static_cast<unsigned>(StatusLedAppRegs::LED_STATE),
             static_cast<unsigned>(StatusLedAppRegs::LED_MODE),
             static_cast<unsigned>(StatusLedAppRegs::FLASH_LED_STATE),
             static_cast<unsigned>(APP_REG_START_ADDRESS));

    if (kEnableUartSync)
    {
        auto& sync = HarpSynchronizer::init(kSyncUartPort, kSyncUartRxPin);
        HarpCore::set_synchronizer(&sync);
        ESP_LOGI(kMainLogTag, "UART synchronizer enabled on uart=%d rx_pin=%u",
                 static_cast<int>(kSyncUartPort), static_cast<unsigned>(kSyncUartRxPin));
    }

    const BaseType_t core_task_ok = xTaskCreatePinnedToCore(
        core_task,
        "core_task",
        kCoreTaskStackWords,
        nullptr,
        kCoreTaskPriority,
        nullptr,
        kCoreTaskCore);

    if (core_task_ok != pdPASS)
    {
        ESP_LOGE(kMainLogTag, "Failed to create core task: %d",
                 static_cast<int>(core_task_ok));
        for (;;)
        {
            vTaskDelay(portMAX_DELAY);
        }
    }

    vTaskDelete(nullptr);
}
