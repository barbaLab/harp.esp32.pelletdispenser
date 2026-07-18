#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cstdint>

#include "esp_log.h"
#include "esp_err.h"

#include "app_register_map.h"
#include "app_dispenser.h"

#include "servo.h"
#include "controller.h"

namespace DispenserAppRegs
{
    using enum reg_type_t;

    constexpr uint8_t DISPENSER_POSITION = AppRegisterMap::DispenserBaseAddress + DISPENSER_POSITION_REL;
    constexpr uint8_t DISPENSER_CONFIG   = AppRegisterMap::DispenserBaseAddress + DISPENSER_CONFIG_REL;

    namespace
    {
        constexpr char kTag[] = "app:dispenser";

        constexpr float kDefaultPosition        = 0;
        constexpr float kDefaultSpeed           = 90;
        constexpr float kDefaultRestAngle       = 93;
        constexpr float kDefaultDispenseAngle   = 5;

        // esp_camera uses LEDC_CHANNEL_0 and LEDC_TIMER_0!
        Servo kDispenserServo(GPIO_NUM_14, LEDC_CHANNEL_1, LEDC_TIMER_1);
        ServoController kDispenser(kDispenserServo,
                                   kDefaultRestAngle,
                                   kDefaultSpeed);
        
        void on_complete_task(void* arg)
        {
            while (true)
            {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

                ESP_LOGI(kTag, "Dispenser motion complete (%.2f%%)", values.R_DISPENSER_POSITION);
                HarpCore::send_harp_reply(EVENT, DISPENSER_POSITION);
            }
        }
    }

    RegValues values
    {
        .R_DISPENSER_POSITION = kDefaultPosition,
        .R_DISPENSER_CONFIG   = {kDefaultSpeed, kDefaultRestAngle, kDefaultDispenseAngle},
    };

    void reset()
    {
        kDispenserServo.init();
        kDispenserServo.set_angle(kDispenser.current_angle());

        TaskHandle_t onCompleteTaskHandle = nullptr;
        xTaskCreate(
            on_complete_task,
            "dispenser_on_complete_task",
            2048,
            nullptr,
            tskIDLE_PRIORITY + 1,
            &onCompleteTaskHandle
        );

        kDispenser.set_completion_task(onCompleteTaskHandle);
        TimerHandle_t timer = xTimerCreate(
            "dispenser_update",
            pdMS_TO_TICKS(10),
            pdTRUE,
            &kDispenser,
            [](TimerHandle_t timer) {
                auto* controller = static_cast<ServoController*>(pvTimerGetTimerID(timer));
                controller->update();
            }
        );
        xTimerStart(timer, 0);
    }

    void update()
    {
    }

    void write_dispenser_position(msg_t &msg)
    {
        if (msg.header.payload_type != reg_type_t::Float || msg.header.payload_length() != 4)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        float new_position = *((float*)msg.payload);
        if (new_position < 0 || new_position > 100)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        float new_angle = new_position * (values.R_DISPENSER_CONFIG[2] - values.R_DISPENSER_CONFIG[1]) / 100 + values.R_DISPENSER_CONFIG[1]; // Convert to angle in degrees

        esp_err_t err = kDispenser.move_to(new_angle, values.R_DISPENSER_CONFIG[0], false);
        if (err == ESP_OK)
        {
            // ESP_LOGI(kTag,
            //          "Moving dispenser from %.2f%% to %.2f%% open (%.2f mm, %.2f deg)",
            //          values.R_DISPENSER_POSITION,
            //          *((float*)msg.payload),
            //          2 * new_position,
            //          new_angle);
            values.R_DISPENSER_POSITION = new_position;
            HarpCore::send_harp_reply(WRITE, msg.header.address);
        }
        else if (err == ESP_ERR_NOT_FINISHED)
        {
            // The servo is busy, but the command was ignored due to override_target=false.
            // We still want to acknowledge the write, but we don't change the position register.
            HarpCore::send_harp_reply(WRITE, msg.header.address);
        }
        else
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
        }
    }

    void write_dispenser_config(msg_t &msg)
    {
        if (msg.header.payload_type != reg_type_t::Float || msg.header.payload_length() != 3)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        float* config = reinterpret_cast<float*>(msg.payload);
        if (config[0] <= 0 || config[1] < 0 || config[2] > 180)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, msg.header.address);
            return;
        }

        HarpCore::copy_msg_payload_to_register(msg);
        ESP_LOGI(kTag,
                 "Dispenser config updated: speed=%.2f, rest_angle=%.2f, dispense_angle=%.2f",
                 values.R_DISPENSER_CONFIG[0],
                 values.R_DISPENSER_CONFIG[1],
                 values.R_DISPENSER_CONFIG[2]);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }
}