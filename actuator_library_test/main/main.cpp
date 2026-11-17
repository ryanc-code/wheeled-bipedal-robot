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
    // 0 = heartbeat missing/stale, 1 = fresh heartbeat with fault, 2 = healthy.
    int previous_health = -1;
    uint64_t last_telemetry_log_us = 0;
    constexpr uint64_t telemetry_period_us = 500000;
    while (true) {
        bus.update();
        uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());

        int health = !motor1.isHeartbeatFresh(now_us) ? 0 :
                     (motor1.hasFault() ? 1 : 2);
        if (health != previous_health) {
            if (health == 2) {
                ESP_LOGI("HEALTH", "Motor 1: heartbeat healthy");
            } else if (health == 1) {
                ESP_LOGE("HEALTH", "Motor 1: fresh heartbeat reports a fault");
            } else {
                ESP_LOGW("HEALTH", "Motor 1: heartbeat not received or stale");
            }
            previous_health = health;
        }

        if (now_us - last_telemetry_log_us >= telemetry_period_us) {
            last_telemetry_log_us = now_us;

            if (motor1.isEncoderFresh(now_us)) {
                ESP_LOGI("TELEM", "Motor 1 encoder: pos=%.4f rev, vel=%.4f rev/s",
                         static_cast<double>(motor1.getRotorPosRev()),
                         static_cast<double>(motor1.getRotorVelRevPerSec()));
            } else {
                ESP_LOGI("TELEM", "Motor 1 encoder: unavailable (not received or stale)");
            }

            if (motor1.isIqFresh(now_us)) {
                ESP_LOGI("TELEM", "Motor 1 Iq: setpoint=%.3f A, measured=%.3f A",
                         static_cast<double>(motor1.getIqSetpointA()),
                         static_cast<double>(motor1.getIqMeasuredA()));
            } else {
                ESP_LOGI("TELEM", "Motor 1 Iq: unavailable (not received or stale)");
            }

            if (motor1.isTemperatureFresh(now_us)) {
                ESP_LOGI("TELEM", "Motor 1 temperature: motor=%.2f C, FET=%.2f C",
                         static_cast<double>(motor1.getMotorTemp()),
                         static_cast<double>(motor1.getFetTemp()));
            } else {
                ESP_LOGI("TELEM", "Motor 1 temperature: unavailable (not received or stale)");
            }
            ESP_LOGI("TELEM", "Motor 1 axis state: %u", static_cast<unsigned>(motor1.getAxisState()));
        }
        vTaskDelay(1);
    }
    // TODO: test with live can frames
}
