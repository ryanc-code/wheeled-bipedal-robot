#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "esp_log.h"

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

    bus.begin(GPIO_NUM_21, GPIO_NUM_22, 500000);
    bus.update();
}