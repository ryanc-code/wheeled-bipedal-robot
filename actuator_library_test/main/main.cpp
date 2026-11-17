#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

extern "C" void app_main(void)
{
    CANbus bus;
    SteadyWinActuator motor1(1);
    SteadyWinActuator motor2(2);
    SteadyWinActuator duplicate1(1);
    SteadyWinActuator invalid64(64);

    ESP_LOGI("TEST", "Register node 1: %s",
             bus.register_motor(motor1) ? "PASS" : "FAIL");

    ESP_LOGI("TEST", "Register node 2: %s",
             bus.register_motor(motor2) ? "PASS" : "FAIL");

    ESP_LOGI("TEST", "Reject duplicate node 1: %s",
             bus.register_motor(duplicate1) ? "FAIL" : "PASS");

    ESP_LOGI("TEST", "Reject invalid node 64: %s",
             bus.register_motor(invalid64) ? "FAIL" : "PASS");

    ESP_LOGI("TEST", "Reject same object again: %s",
             bus.register_motor(motor1) ? "FAIL" : "PASS");

    ESP_LOGI("TEST", "Registration test complete");

    esp_err_t begin_result = bus.begin(GPIO_NUM_21, GPIO_NUM_22, 500000);
    if (begin_result != ESP_OK) {
        ESP_LOGE("APP", "CAN initialization failed: %s", esp_err_to_name(begin_result));
        return;
    }
    bool first_check = true;
    bool previous_health = false;
    while (true) {
        bus.update();
        uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());

        bool healthy = motor1.isHealthy(now_us);

        if (first_check || healthy != previous_health) {
            ESP_LOGI("APP", "Motor 1 heartbeat health: %s", healthy ? "OK" : "NOT OK");
        }
        vTaskDelay(1);
    }
    // TODO: test with live can frames
}