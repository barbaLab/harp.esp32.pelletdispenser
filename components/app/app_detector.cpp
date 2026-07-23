#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

#include "esp_log.h"
#include "esp_err.h"

#include "app_register_map.h"
#include "app_detector.h"

#include "detector.h"

namespace DetectorAppRegs
{
    using enum reg_type_t;

    constexpr uint8_t DETECTOR_OPERATION_CTRL       = AppRegisterMap::DetectorBaseAddress + DETECTOR_OPERATION_CTRL_REL;
    constexpr uint8_t DETECTOR_OUTPUT_CLASS         = AppRegisterMap::DetectorBaseAddress + DETECTOR_OUTPUT_CLASS_REL;
    constexpr uint8_t DETECTOR_OUTPUT_CONFIDENCE    = AppRegisterMap::DetectorBaseAddress + DETECTOR_OUTPUT_CONFIDENCE_REL;

    namespace
    {
        constexpr char kTag[] = "app:detector";

        enum class WorkerMode : uint8_t
        {
            Idle,
            RunningOneShot,
            Monitoring,
        };

        enum class MonitorStepResult : uint8_t
        {
            Continue,
            Interrupted,
            Stop,
        };

        QueueHandle_t g_cmd_queue = nullptr;
        TaskHandle_t g_worker_handle = nullptr;
        volatile bool g_monitor_stop_requested = false;
        volatile WorkerMode g_worker_mode = WorkerMode::Idle;

        constexpr uint32_t kMonitorTimeoutMs = 500;

        void detector_worker_task(void* arg);

        void process_oneshot_operation(uint8_t op)
        {
            bool ok = false;

            g_worker_mode = WorkerMode::RunningOneShot;

            switch (op)
            {
                case DETECTOR_OPERATION_CTRL_CAPTURE_BG_MASK:
                    ESP_LOGI(kTag, "Worker: capturing background");
                    ok = Detector::capture_background();
                    if (!ok) { ESP_LOGE(kTag, "Failed to capture background"); }
                    break;

                case DETECTOR_OPERATION_CTRL_RUN_DETECTION_MASK:
                    ESP_LOGI(kTag, "Worker: running detection");
                    {
                        float confidence = 0.0f;
                        const Detector::PelletState state   = Detector::run_detection(confidence);
                        values.R_DETECTOR_OUTPUT_CLASS      = static_cast<uint8_t>(state);
                        values.R_DETECTOR_OUTPUT_CONFIDENCE = confidence;
                        ok = true;
                    }
                    if (!ok) { ESP_LOGE(kTag, "Failed to run detection"); }
                    break;

                default:
                    ESP_LOGE(kTag, "Unexpected detector operation outside monitoring: 0x%02X", op);
                    ok = false;
                    break;
            }

            HarpCore::send_harp_reply(EVENT, DETECTOR_OPERATION_CTRL);
            values.R_DETECTOR_OPERATION_CTRL = 0;
            g_worker_mode = WorkerMode::Idle;
        }

        MonitorStepResult monitoring_step(uint8_t& next_op)
        {
            // Priority 1: check for a new command from the queue first.
            // If one arrived, drain it and let the worker loop decide whether
            // to restart monitoring or switch to a one-shot operation.
            if (xQueueReceive(g_cmd_queue, &next_op, 0) == pdPASS)
            {
                return MonitorStepResult::Interrupted;
            }

            uint32_t notify = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(kMonitorTimeoutMs));

            // Priority 2: if a stop was requested while we were waiting on the
            // notification, honour it. The worker will then go idle and wait for
            // a fresh command from the queue rather than re-entering monitoring.
            if (notify != 0 && g_monitor_stop_requested)
            {
                g_monitor_stop_requested = false;
                return MonitorStepResult::Stop;
            }

            // Priority 3: timeout expired — run one more detection cycle and
            // loop again. The worker may have been woken by a stop request or
            // simply by the tick; either way, let this reading complete before
            // stopping.
            ESP_LOGI(kTag, "Worker: running detection (monitoring)");
            float confidence = 0.0f;
            const Detector::PelletState state   = Detector::run_detection(confidence);
            values.R_DETECTOR_OUTPUT_CLASS      = static_cast<uint8_t>(state);
            values.R_DETECTOR_OUTPUT_CONFIDENCE = confidence;
            HarpCore::send_harp_reply(EVENT, DETECTOR_OPERATION_CTRL);
            return MonitorStepResult::Continue;
        }

        void detector_worker_task(void* arg)
        {
            (void)arg;
            uint8_t op = 0;

            while (true)
            {
                // Wait for a command if not already in monitoring mode.
                if (g_worker_mode != WorkerMode::Monitoring)
                {
                    if (xQueueReceive(g_cmd_queue, &op, portMAX_DELAY) == pdFAIL)
                        continue;

                    if (op == DETECTOR_OPERATION_CTRL_MONITOR_PELLET_MASK)
                    {
                        g_worker_mode = WorkerMode::Monitoring;
                        g_monitor_stop_requested = false;
                        values.R_DETECTOR_OPERATION_CTRL = op;
                        ESP_LOGI(kTag, "Worker: starting pellet monitoring");
                        continue;
                    }

                    process_oneshot_operation(op);
                }

                // Run the monitoring loop until interrupted (stop / new command).
                uint8_t next_op = 0;
                while (g_worker_mode == WorkerMode::Monitoring)
                {
                    const MonitorStepResult step = monitoring_step(next_op);
                    if (step != MonitorStepResult::Continue) break;
                }

                g_worker_mode = WorkerMode::Idle;
                values.R_DETECTOR_OPERATION_CTRL = 0;

                if (next_op == DETECTOR_OPERATION_CTRL_MONITOR_PELLET_MASK)
                {
                    ESP_LOGI(kTag, "Worker: restarting pellet monitoring");
                    g_worker_mode = WorkerMode::Monitoring;
                    continue;
                }

                // next_op != 0 means a new command arrived and interrupted monitoring.
                if (next_op != 0)
                {
                    ESP_LOGI(kTag, "Worker: monitoring stopped by command 0x%02X", next_op);
                    process_oneshot_operation(next_op);
                }
            }
        }
    }

    RegValues values
    {
        .R_DETECTOR_OPERATION_CTRL     = 0,
        .R_DETECTOR_OUTPUT_CLASS       = static_cast<uint8_t>(Detector::PelletState::Unknown),
        .R_DETECTOR_OUTPUT_CONFIDENCE  = 0.0f,
    };

    // Queue size is 1: we want to reject (not queue) overlapping commands.
    void reset()
    {
        if (g_cmd_queue != nullptr)
        {
            uint8_t drained;
            while (xQueueReceive(g_cmd_queue, &drained, 0) == pdPASS) { }
        }

        g_monitor_stop_requested = false;
        g_worker_mode = WorkerMode::Idle;

        Detector::release_buffers();
        Detector::init();

        // Stop and delete the previous worker task to prevent a leak.
        if (g_worker_handle != nullptr)
        {
            vTaskDelete(g_worker_handle);
            g_worker_handle = nullptr;
        }

        // Create the command queue and verify it succeeded.
        g_cmd_queue = xQueueCreate(1, sizeof(uint8_t));
        if (g_cmd_queue == nullptr)
        {
            ESP_LOGE(kTag, "Failed to create command queue");
            return;
        }

        if (xTaskCreate(
                detector_worker_task,
                "detector_worker",
                4096,
                nullptr,
                configMAX_PRIORITIES - 3,
                &g_worker_handle) != pdPASS)
        {
            ESP_LOGE(kTag, "Failed to create detector worker task");
            vQueueDelete(g_cmd_queue);
            g_cmd_queue = nullptr;
            return;
        }

        values.R_DETECTOR_OPERATION_CTRL = 0;
    }

    void update()
    {
    }

    void write_detector_operation_ctrl(msg_t& msg)
    {
        if (msg.header.payload_type != reg_type_t::U8 || msg.header.payload_length() != 1)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        const uint8_t cmd = *((uint8_t*)msg.payload);
        // Reject if more than one bit is set (e.g. 0b11 → 3, not a single op).
        if (__builtin_popcount(cmd) > 1)
        {
            ESP_LOGE(kTag, "Multiple operation bits set in DETECTOR_OPERATION_CTRL: 0x%02X", cmd);
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        if (cmd == 0)
        {
            if (g_worker_mode == WorkerMode::Monitoring)
            {
                ESP_LOGI(kTag, "Requesting pellet monitoring stop");
                values.R_DETECTOR_OPERATION_CTRL = 0;
                HarpCore::send_harp_reply(WRITE, msg.header.address);
                g_monitor_stop_requested = true;
                if (g_worker_handle != nullptr)
                {
                    xTaskNotifyGive(g_worker_handle);
                }
            }
            else
            {
                ESP_LOGE(kTag, "DETECTOR_OPERATION_CTRL write of 0x00 while not monitoring");
                // We still acknowledge the write, but we don't change the register value.
                HarpCore::send_harp_reply(WRITE, msg.header.address);
            }

            return;
        }

        if (g_worker_mode == WorkerMode::RunningOneShot)
        {
            ESP_LOGE(kTag, "Detector is busy; ignoring operation request 0x%02X", cmd);
            // HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            HarpCore::send_harp_reply(WRITE, msg.header.address);  // Acknowledge anyway to avoid blocking the host.
            return;
        }

        uint8_t op{};
        switch (cmd)
        {
            case DETECTOR_OPERATION_CTRL_CAPTURE_BG_MASK:
                op = DETECTOR_OPERATION_CTRL_CAPTURE_BG_MASK;
                break;

            case DETECTOR_OPERATION_CTRL_RUN_DETECTION_MASK:
                op = DETECTOR_OPERATION_CTRL_RUN_DETECTION_MASK;
                break;

            case DETECTOR_OPERATION_CTRL_MONITOR_PELLET_MASK:
                op = DETECTOR_OPERATION_CTRL_MONITOR_PELLET_MASK;
                break;

            default:
                ESP_LOGE(kTag, "Unhandled command 0x%02X", cmd);
                HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
                return;
        }

        if (xQueueSend(g_cmd_queue, &op, 0) != pdPASS)
        {
            ESP_LOGE(kTag, "Detector command queue full; ignoring operation request 0x%02X", cmd);
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        values.R_DETECTOR_OPERATION_CTRL = cmd;
        HarpCore::send_harp_reply(WRITE, msg.header.address);

        if (g_worker_mode == WorkerMode::Monitoring && g_worker_handle != nullptr)
        {
            xTaskNotifyGive(g_worker_handle);
        }
    }
}