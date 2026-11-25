#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

struct ReportingOptions {
    bool health = true;
    bool transmit = true;
    bool receive = true;
    bool telemetry = true;
    uint32_t telemetry_frequency_us = 10000000;
    uint32_t diagnostic_frequency_us = 10000000;
};


struct ReportingState {
    uint64_t can_last_report_us = 0;
    uint32_t can_previous_rx_drops = 0;
    uint64_t health_last_report_us = 0;
    uint32_t can_previous_tx_busy_rejections = 0;
    uint32_t can_previous_tx_failed_completions = 0;
};


ReportingOptions options;
ReportingState reporting_state;

// This function is responsible for reporting the health of a specified motor object
void reportHealth(SteadyWinActuator* motor, uint64_t now_us, const ReportingOptions& options) {
    if (!options.health){
        return;
    }
    // compares current health/heartbeat setting with previous
    bool heartbeat_fresh = motor->isHeartbeatFresh(now_us);
    int previous_health = motor->getLastReportedHealth();
    int health = !heartbeat_fresh ? 0 : (motor->hasFault() ? 1 : 2);
    // prints out a log if error is detected
    if (health != previous_health) {
        if (health == 2) {
            ESP_LOGI("HEALTH", "Motor 1: heartbeat healthy");
        } else if (health == 1) {
            ESP_LOGE("HEALTH", "Motor 1: fresh heartbeat reports a fault");
        } else {
            ESP_LOGE("HEALTH", "Motor 1: heartbeat not received or stale");
        }
        motor->setLastReportedHealth(health);
    }
}

// This reports rx and tx function health, including dropped or rejected frames
void reportCanDiagnostics(CANbus* bus, uint64_t now_us, const ReportingOptions& options, ReportingState& state) {
    // this guard checks when a log should be printed
    if ((now_us - state.can_last_report_us) < (options.diagnostic_frequency_us)) {
        return;
    }

    uint32_t current_rx_drops = bus->getRxQueueDrops();
    uint32_t tx_rejections = bus->getTxBusyRejections();
    uint32_t tx_failed_completions = bus->getTxFailedCompletions();

    uint32_t change_in_rx_drops = current_rx_drops - state.can_previous_rx_drops;
    uint32_t change_in_tx_failed_completions =  tx_failed_completions- state.can_previous_tx_failed_completions;
    uint32_t change_in_tx_rejections =  tx_rejections- state.can_previous_tx_busy_rejections;
    if (options.receive && change_in_rx_drops > 0) {
        ESP_LOGI("CAN_DIAGNOSTIC", "Total rx drops %u, Increase in rx drops %u", current_rx_drops, change_in_rx_drops);
    }
    if (options.transmit && change_in_tx_failed_completions > 0) 
        ESP_LOGI("CAN_DIAGNOSTIC", "Total tx failed completions %u, Increase in failed completions %u", tx_failed_completions, change_in_tx_failed_completions);
        
    if (options.transmit && change_in_tx_rejections> 0) {
        ESP_LOGI("CAN_DIAGNOSTIC", "Total tx frame rejections %u, Increase in frame rejections %u", tx_rejections, change_in_tx_rejections);
        
    }
    state.can_previous_rx_drops = current_rx_drops;
    state.can_previous_tx_failed_completions = tx_failed_completions;
    state.can_previous_tx_busy_rejections = tx_rejections;
    state.can_last_report_us = now_us;



    // static uint32_t
    // bus->begin


extern "C" void app_main(void)
{
    CANbus bus;
    SteadyWinActuator motor1(1, bus);
    SteadyWinActuator motor2(2, bus);

    ESP_LOGI("TEST", "Register node 1: %s",
             bus.register_motor(motor1) ? "PASS" : "FAIL");

    // ESP_LOGI("TEST", "Register node 2: %s",
    //          bus.register_motor(motor2) ? "PASS" : "FAIL");

    ESP_LOGI("TEST", "Registration test complete");

    esp_err_t begin_result = bus.begin(GPIO_NUM_21, GPIO_NUM_22, 500000);
    if (begin_result != ESP_OK) {
        ESP_LOGE("APP", "CAN initialization failed: %s", esp_err_to_name(begin_result));
        return;
    }

    esp_err_t request_result = motor1.requestIdle();
    if (request_result == ESP_OK) {
        ESP_LOGI("COMMAND", "Motor 1 idle request accepted for transmission");
    } else {
        ESP_LOGE("COMMAND", "Motor 1 idle request rejected: %s", esp_err_to_name(request_result));
    }


    // 0 = heartbeat missing/stale, 1 = fresh heartbeat with fault, 2 = healthy.
    int previous_health = -1;
    int previous_axis_state = -1;
    uint64_t last_telemetry_log_us = 0;
    constexpr uint64_t telemetry_period_us = 500000;
    const bool log_telemetry = false;
    bool second_idle_test = false;
    const uint64_t first_request_us =
    static_cast<uint64_t>(esp_timer_get_time());
    while (true) {
        bus.update();
        uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());

        bool heartbeat_fresh = motor1.isHeartbeatFresh(now_us);
        int health = !heartbeat_fresh ? 0 :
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
        // Report only received state, and report it again after communication recovers.
        if (heartbeat_fresh) {
            uint8_t state = motor1.getAxisState();
            if (state != previous_axis_state) {
                const char* state_name = state == 1 ? "idle" :
                                         state == 8 ? "closed loop" : "other";
                ESP_LOGI("STATE", "Motor 1 reported axis state: %u (%s)",
                         static_cast<unsigned>(state), state_name);
                previous_axis_state = state;
            }
        } else {
            previous_axis_state = -1;
        }
        if (log_telemetry == true) {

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
            }
        }
        if (!second_idle_test &&
            request_result == ESP_OK &&
            health == 2 &&
            motor1.getAxisState() == 1 &&
            now_us - first_request_us >= 500000) {

            second_idle_test = true;

            esp_err_t second_result = motor1.requestIdle();

            ESP_LOGI("TEST", "Second idle submission: %s",
                    esp_err_to_name(second_result));
        }
        vTaskDelay(1);
    }
    // TODO: test with live can frames
}
