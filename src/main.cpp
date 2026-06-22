#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <esp_system.h>

#include "bt_log_bridge.h"

#include <core_registers.h>
#include <harp_c_app.h>
#include <harp_core.h>
#include <harp_synchronizer.h>

// Hardware drivers
#include "pd_statusLED.h"
#include "pd_dispenser.h"
#include "pd_detector.h"

#include "app_statusLED.h"
#include "app_dispenser.h"
#include "app_detector.h"

// ============================================================================
// Device identity
// ============================================================================
namespace
{

    constexpr char kMainLogTag[] = "main";
    constexpr uint16_t kWhoAmI = 0x4; // TODO: assign final Harp device ID
    constexpr uint8_t kHwVersionMajor = 1;
    constexpr uint8_t kHwVersionMinor = 0;
    constexpr uint8_t kAssemblyVersion = 1;
    constexpr uint8_t kFwVersionMajor = 0;
    constexpr uint8_t kFwVersionMinor = 1;
    constexpr uint16_t kSerialNumber = 1;
    constexpr char kDeviceName[] = "harp esp32 pdispenser";
    constexpr uint8_t kTag[] = "HARP_ESP_PD";

    // UART time-sync
    constexpr bool kEnableUartSync = false;
    constexpr uart_port_t kSyncUartPort = UART_NUM_2;
    constexpr uint8_t kSyncUartRxPin = 16;

    // FreeRTOS tuning
    constexpr TickType_t kDispenserLoopDelayTicks = pdMS_TO_TICKS(5); // 5 ms
    constexpr TickType_t kCoreLoopDelayTicks = 1;
    constexpr uint32_t kCoreTaskStackWords = 8192;
    constexpr UBaseType_t kCoreTaskPriority = 10;
    constexpr BaseType_t kCoreTaskCore = 1;
    constexpr UBaseType_t kAppTaskCore = 0;
    constexpr UBaseType_t kAppTaskPriority = 7;

    // ============================================================================
    // Merged register table
    //
    // Order:  [StatusLed regs] [Dispenser regs] [Detector regs]
    //
    // RegSpecs / RegFnPair arrays must be contiguous and in the same order that
    // HarpCApp will index them: index 0 = APP_REG_START_ADDRESS + 0, etc.
    // ============================================================================
    constexpr size_t kTotalRegCount =
        StatusLedAppRegs::REGISTER_COUNT +
        DispenserAppRegs::REGISTER_COUNT +
        DetectorAppRegs::REGISTER_COUNT;

#define SPEC_ENTRY(NS, FIELD, TYPE, READ_FN, WRITE_FN)   \
    {reinterpret_cast<volatile uint8_t *>(&(NS::FIELD)), \
     static_cast<uint8_t>(sizeof(NS::FIELD)),            \
     TYPE},

    static RegSpecs g_app_specs[kTotalRegCount] = {
        DISPENSER_REGISTER_LIST(SPEC_ENTRY, DispenserAppRegs)
        DETECTOR_REGISTER_LIST(SPEC_ENTRY, DetectorAppRegs)
        STATUS_LED_REGISTER_LIST(SPEC_ENTRY, StatusLedAppRegs)};

#undef SPEC_ENTRY

#define FN_ENTRY(NS, FIELD, TYPE, READ_FN, WRITE_FN) \
    {NS::READ_FN, NS::WRITE_FN},

    static RegFnPair g_app_fns[kTotalRegCount] = {
        DISPENSER_REGISTER_LIST(FN_ENTRY, DispenserAppRegs)
        DETECTOR_REGISTER_LIST(FN_ENTRY, DetectorAppRegs)
        STATUS_LED_REGISTER_LIST(FN_ENTRY, StatusLedAppRegs)};

#undef FN_ENTRY

    // ============================================================================
    // Combined update / reset callbacks passed to HarpCApp
    // ============================================================================
    void app_update()
    {
        StatusLedAppRegs::update();
        DispenserAppRegs::update(); // advances servo + fires on_dispense_complete()
        DetectorAppRegs::update();  // executes any pending detection
    }

    void app_reset()
    {
        StatusLedAppRegs::reset();
        DispenserAppRegs::reset();
        DetectorAppRegs::reset();
    }

    // ============================================================================
    // Core FreeRTOS task
    // ============================================================================
    void core_task(void * /*arg*/)
    {
        for (;;)
        {
            HarpCApp::instance().run();
            vTaskDelay(kCoreLoopDelayTicks);
        }
    }

    void dispenser_task(void * /*arg*/)
    {
        for (;;)
        {
            Dispenser::update();
            vTaskDelay(kDispenserLoopDelayTicks);
        }
    }

    // TODO find a way to handle the detector task 
    // void detector_task(void * /*arg*/)
    // {
    //     for (;;)
    //     {
    //         Detector::update();
    //         vTaskDelay(kCoreLoopDelayTicks);
    //     }
    // }

} // anonymous namespace

// ============================================================================
// app_main
// ============================================================================
extern "C" void app_main(void)
{
    bt_log_init();

    // Short boot delay — useful for USB enumeration / logging capture
    for (int remaining = 10; remaining > 0; --remaining)
    {
        ESP_LOGI(kMainLogTag, "Starting in %d...", remaining);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGI(kMainLogTag, "Reset reason: %d", static_cast<int>(esp_reset_reason()));
    ESP_LOGI("main", "Cores: %d", static_cast<int>(portNUM_PROCESSORS));
    ESP_LOGI(kMainLogTag, "app_main start");

    // ---- Hardware init ----
    StatusLed::init();
    FlashLed::init();
    Dispenser::init();
    Detector::init();

    // ---- Log address map ----
    ESP_LOGI(kMainLogTag,
             "Register map | "
             "LED_STATE=%u LED_MODE=%u FLASH=%u | "
             "DISP_CMD=%u DISP_STATE=%u SPEED=%u | "
             "DET_CMD=%u PELLET=%u CONF=%u BG_CAP=%u AUTO=%u | "
             "app_start=%u total=%u",
             static_cast<unsigned>(StatusLedAppRegs::LED_STATE),
             static_cast<unsigned>(StatusLedAppRegs::LED_MODE),
             static_cast<unsigned>(StatusLedAppRegs::FLASH_LED_STATE),
             static_cast<unsigned>(DispenserAppRegs::MOVE_TO),
             static_cast<unsigned>(DispenserAppRegs::CURRENT_STATE),
             static_cast<unsigned>(DispenserAppRegs::SPEED),
             static_cast<unsigned>(DispenserAppRegs::DISPENSE_DEG),
             static_cast<unsigned>(DispenserAppRegs::RESET_DEG),
             static_cast<unsigned>(DetectorAppRegs::DETECT_CMD),
             static_cast<unsigned>(DetectorAppRegs::PELLET_STATE),
             static_cast<unsigned>(DetectorAppRegs::CONFIDENCE),
             static_cast<unsigned>(DetectorAppRegs::BG_CAPTURE_CMD),
             static_cast<unsigned>(DetectorAppRegs::AUTO_DETECT),
             static_cast<unsigned>(APP_REG_START_ADDRESS),
             static_cast<unsigned>(kTotalRegCount));

    // ---- HarpCApp singleton init ----
    // reg_values is nullptr because each module owns its own RegValues struct;
    // the core never dereferences this pointer directly.
    HarpCApp::init(
        kWhoAmI,
        kHwVersionMajor, kHwVersionMinor,
        kFwVersionMajor, kFwVersionMinor,
        kDeviceName,
        kTag,
        nullptr, // reg_values: owned per-module, not aggregated
        g_app_specs,
        g_app_fns,
        kTotalRegCount,
        &app_update,
        &app_reset);

    // ---- Optional UART time-sync ----
    if (kEnableUartSync)
    {
        auto &sync = HarpSynchronizer::init(kSyncUartPort, kSyncUartRxPin);
        HarpCore::set_synchronizer(&sync);
        ESP_LOGI(kMainLogTag, "UART synchronizer enabled uart=%d rx_pin=%u",
                 static_cast<int>(kSyncUartPort),
                 static_cast<unsigned>(kSyncUartRxPin));
    }

    // ---- Spawn Harp core task ----
    const BaseType_t ok_core_task = xTaskCreatePinnedToCore(
        core_task,
        "core_task",
        kCoreTaskStackWords,
        nullptr,
        kCoreTaskPriority,
        nullptr,
        kCoreTaskCore);

    const BaseType_t ok_dispenser_task = xTaskCreatePinnedToCore(
        dispenser_task,
        "dispenser_task",
        kCoreTaskStackWords,
        nullptr,
        kAppTaskPriority,
        nullptr,
        kAppTaskCore);

    // const BaseType_t ok = xTaskCreatePinnedToCore(
    //     core_task,
    //     "core_task",
    //     kCoreTaskStackWords,
    //     nullptr,
    //     kCoreTaskPriority,
    //     nullptr,
    //     kCoreTaskCore);

    if (ok_core_task != pdPASS)
    {
        ESP_LOGE(kMainLogTag, "Failed to create core task: %d", static_cast<int>(ok_core_task));
        for (;;)
            vTaskDelay(portMAX_DELAY);
    }

    if (ok_dispenser_task != pdPASS)
    {
        ESP_LOGE(kMainLogTag, "Failed to create dispenser task: %d", static_cast<int>(ok_dispenser_task));
        for (;;)
            vTaskDelay(portMAX_DELAY);
    }

    vTaskDelete(nullptr);
}