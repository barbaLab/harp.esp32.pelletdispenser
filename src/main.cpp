#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>

#include "bt_log_bridge.h"

#include <core_registers.h>
#include <harp_c_app.h>
#include <harp_core.h>
#include <harp_synchronizer.h>

// Hardware drivers
#include "pd_statusLED.h"
#include "pd_dispenser.h"
#include "pd_detector.h"

// Harp app register modules
// DETECTOR_REG_BASE_OFFSET must be defined BEFORE including app_detector.h
// so that its register address constants are offset correctly.
#include "app_statusLED.h"
#define DETECTOR_REG_BASE_OFFSET \
    (StatusLedAppRegs::REGISTER_COUNT + DispenserAppRegs::REGISTER_COUNT)
#include "app_dispenser.h"
#include "app_detector.h"

// ============================================================================
// Device identity
// ============================================================================
namespace {

constexpr char     kMainLogTag[]  = "main";
constexpr uint16_t kWhoAmI        = 0x0570;   // TODO: assign final Harp device ID
constexpr uint8_t  kHwVersionMajor = 1;
constexpr uint8_t  kHwVersionMinor = 0;
constexpr uint8_t  kAssemblyVersion = 1;
constexpr uint8_t  kFwVersionMajor  = 0;
constexpr uint8_t  kFwVersionMinor  = 1;
constexpr uint16_t kSerialNumber    = 1;
constexpr char     kDeviceName[]    = "harp.esp32.pelletdispenser";
constexpr uint8_t  kTag[]           = "HARP_ESP_PD";

// UART time-sync
constexpr bool        kEnableUartSync  = false;
constexpr uart_port_t kSyncUartPort    = UART_NUM_2;
constexpr uint8_t     kSyncUartRxPin   = 16;

// FreeRTOS tuning
constexpr TickType_t   kCoreLoopDelayTicks = 1;
constexpr uint32_t     kCoreTaskStackWords = 4096;
constexpr UBaseType_t  kCoreTaskPriority   = 8;
constexpr BaseType_t   kCoreTaskCore       = 1;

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

// Build a flat specs array at file scope (static storage, zero-initialised,
// then filled at run-time in app_main before HarpCApp::init() is called).
static RegSpecs   g_app_specs[kTotalRegCount];
static RegFnPair  g_app_fns  [kTotalRegCount];

void build_register_tables()
{
    size_t idx = 0;

    // --- StatusLed ---
    for (size_t i = 0; i < StatusLedAppRegs::REGISTER_COUNT; ++i, ++idx)
    {
        g_app_specs[idx] = StatusLedAppRegs::specs[i];
        g_app_fns  [idx] = StatusLedAppRegs::functions[i];
    }

    // --- Dispenser ---
    for (size_t i = 0; i < DispenserAppRegs::REGISTER_COUNT; ++i, ++idx)
    {
        g_app_specs[idx] = DispenserAppRegs::specs[i];
        g_app_fns  [idx] = DispenserAppRegs::functions[i];
    }

    // --- Detector ---
    for (size_t i = 0; i < DetectorAppRegs::REGISTER_COUNT; ++i, ++idx)
    {
        g_app_specs[idx] = DetectorAppRegs::specs[i];
        g_app_fns  [idx] = DetectorAppRegs::functions[i];
    }
}

// ============================================================================
// Combined update / reset callbacks passed to HarpCApp
// ============================================================================
void app_update()
{
    StatusLedAppRegs::update();
    DispenserAppRegs::update();   // advances servo + fires on_dispense_complete()
    DetectorAppRegs::update();    // executes any pending detection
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
void core_task(void* /*arg*/)
{
    for (;;)
    {
        HarpCApp::instance().run();
        vTaskDelay(kCoreLoopDelayTicks);
    }
}

} // anonymous namespace

// ============================================================================
// app_main
// ============================================================================
extern "C" void app_main(void)
{
    bt_log_init();

    // Short boot delay — useful for USB enumeration / logging capture
    for (int remaining = 3; remaining > 0; --remaining)
    {
        ESP_LOGI("main", "Starting in %d...", remaining);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGI(kMainLogTag, "app_main start");

    // ---- Hardware init ----
    StatusLed::init();
    FlashLed::init();
    Dispenser::init();
    Detector::init();

    // ---- Build merged register table ----
    build_register_tables();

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
        static_cast<unsigned>(DispenserAppRegs::DISPENSE_CMD),
        static_cast<unsigned>(DispenserAppRegs::DISPENSE_STATE),
        static_cast<unsigned>(DispenserAppRegs::SPEED),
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
        kAssemblyVersion,
        kFwVersionMajor,  kFwVersionMinor,
        kSerialNumber,
        kDeviceName,
        kTag,
        nullptr,          // reg_values: owned per-module, not aggregated
        g_app_specs,
        g_app_fns,
        kTotalRegCount,
        &app_update,
        &app_reset);

    // ---- Optional UART time-sync ----
    if (kEnableUartSync)
    {
        auto& sync = HarpSynchronizer::init(kSyncUartPort, kSyncUartRxPin);
        HarpCore::set_synchronizer(&sync);
        ESP_LOGI(kMainLogTag, "UART synchronizer enabled uart=%d rx_pin=%u",
                 static_cast<int>(kSyncUartPort),
                 static_cast<unsigned>(kSyncUartRxPin));
    }

    // ---- Spawn Harp core task ----
    const BaseType_t ok = xTaskCreatePinnedToCore(
        core_task,
        "core_task",
        kCoreTaskStackWords,
        nullptr,
        kCoreTaskPriority,
        nullptr,
        kCoreTaskCore);

    if (ok != pdPASS)
    {
        ESP_LOGE(kMainLogTag, "Failed to create core task: %d", static_cast<int>(ok));
        for (;;) vTaskDelay(portMAX_DELAY);
    }

    vTaskDelete(nullptr);
}