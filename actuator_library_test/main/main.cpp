#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

struct ReportingOptions
{
    bool health = true;
    bool transmit = true;
    bool receive = true;
    bool telemetry = true;
    uint32_t telemetry_frequency_us = 10000000;
    uint32_t diagnostic_frequency_us = 10000000;
};

struct ReportingState
{
    uint64_t can_last_report_us = 0;
    uint32_t can_previous_rx_drops = 0;
    uint64_t health_last_report_us = 0;
    uint32_t can_previous_tx_busy_rejections = 0;
    uint32_t can_previous_tx_failed_completions = 0;
    uint64_t last_telemetry_log_us = 0;
};

// This function is responsible for reporting the health of a specified motor object
void reportTelem(SteadyWinActuator *motor, uint64_t now_us, const ReportingOptions &options, ReportingState &state)
{

    if ((now_us - state.last_telemetry_log_us >= options.telemetry_frequency_us) && options.telemetry)
    {
        state.last_telemetry_log_us = now_us;
        int node_id = motor->getNodeID();
        if (motor->isEncoderFresh(now_us))
        {
            ESP_LOGI("TELEM", "Motor %u encoder: pos=%.4f rev, vel=%.4f rev/s",
                     node_id,
                     static_cast<double>(motor->getRotorPosRev()),
                     static_cast<double>(motor->getRotorVelRevPerSec()));
        }
        else
        {
            ESP_LOGI("TELEM", "Motor %u encoder: unavailable (not received or stale)", node_id);
        }

        if (motor->isIqFresh(now_us))
        {
            ESP_LOGI("TELEM", "Motor %u Iq: setpoint=%.3f A, measured=%.3f A",
                     node_id, static_cast<double>(motor->getIqSetpointA()), static_cast<double>(motor->getIqMeasuredA()));
        }
        else
        {
            ESP_LOGI("TELEM", "Motor %u Iq: unavailable (not received or stale)", node_id);
        }

        if (motor->isTemperatureFresh(now_us))
        {
            ESP_LOGI("TELEM", "Motor %u temperature: motor=%.2f C, FET=%.2f C", node_id, static_cast<double>(motor->getMotorTemp()),
                     static_cast<double>(motor->getFetTemp()));
        }
        else
        {
            ESP_LOGI("TELEM", "Motor %u temperature: unavailable (not received or stale)", node_id);
        }
    }
}
// This function is responsible for reporting the health of a specified motor object
void reportHealth(SteadyWinActuator *motor, uint64_t now_us, const ReportingOptions &options)
{
    if (!options.health)
    {
        return;
    }
    // compares current health/heartbeat setting with previous
    bool heartbeat_fresh = motor->isHeartbeatFresh(now_us);
    int previous_health = motor->getLastReportedHealth();
    int health = !heartbeat_fresh ? 0 : (motor->hasFault() ? 1 : 2);
    // prints out a log if error is detected
    if (health != previous_health)
    {
        if (health == 2)
        {
            ESP_LOGI("HEALTH", "Motor %u: heartbeat healthy", motor->getNodeID());
        }
        else if (health == 1)
        {
            ESP_LOGE("HEALTH", "Motor %u: fresh heartbeat reports a fault", motor->getNodeID());
        }
        else
        {
            ESP_LOGE("HEALTH", "Motor %u: heartbeat not received or stale", motor->getNodeID());
        }
        motor->setLastReportedHealth(health);
    }
}

// This reports rx and tx function health, including dropped or rejected frames
void reportCanDiagnostics(CANbus *bus, uint64_t now_us, const ReportingOptions &options, ReportingState &state)
{
    // this guard checks when a log should be printed
    if ((now_us - state.can_last_report_us) < (options.diagnostic_frequency_us))
    {
        return;
    }

    uint32_t current_rx_drops = bus->getRxQueueDrops();
    uint32_t tx_rejections = bus->getTxBusyRejections();
    uint32_t tx_failed_completions = bus->getTxFailedCompletions();

    uint32_t change_in_rx_drops = current_rx_drops - state.can_previous_rx_drops;
    uint32_t change_in_tx_failed_completions = tx_failed_completions - state.can_previous_tx_failed_completions;
    uint32_t change_in_tx_rejections = tx_rejections - state.can_previous_tx_busy_rejections;
    if (options.receive && change_in_rx_drops > 0)
    {
        ESP_LOGI("CAN_DIAGNOSTIC", "Total rx drops %u, Increase in rx drops %u", current_rx_drops, change_in_rx_drops);
    }
    if (options.transmit && change_in_tx_failed_completions > 0)
        ESP_LOGI("CAN_DIAGNOSTIC", "Total tx failed completions %u, Increase in failed completions %u", tx_failed_completions, change_in_tx_failed_completions);

    if (options.transmit && change_in_tx_rejections > 0)
    {
        ESP_LOGI("CAN_DIAGNOSTIC", "Total tx frame rejections %u, Increase in frame rejections %u", tx_rejections, change_in_tx_rejections);
    }
    state.can_previous_rx_drops = current_rx_drops;
    state.can_previous_tx_failed_completions = tx_failed_completions;
    state.can_previous_tx_busy_rejections = tx_rejections;
    state.can_last_report_us = now_us;
}

enum class TorqueBenchTestState{
    ARM,
    REQUEST_IDLE,
    WAIT_IDLE,
    CONFIRM_IDLE,
    REQUEST_CLOSED_CONTROL,
    WAIT_CLOSED_CONTROL,
    CONFIRM_CLOSED_CONTROL,
    ISSUE_TORQUE_COMMAND,
    CONFIRM_TORQUE_COMMAND,
    DONE,
    LATCHED_FAULT
};

extern "C" void app_main(void)
{
    CANbus bus;
    SteadyWinActuator motor1(1, bus);
    SteadyWinActuator motor2(2, bus);
    ReportingOptions options;
    ReportingState reporting_state;
    TorqueBenchTestState bench_test_state = TorqueBenchTestState::ARM;
    
    

    if (bench_test_state == TorqueBenchTestState::ARM) {
        esp_err_t begin_result = bus.begin(GPIO_NUM_21, GPIO_NUM_22, 500000);
        if (begin_result != ESP_OK)
        {
            ESP_LOGE("APP", "CAN initialization failed: %s", esp_err_to_name(begin_result));
            return;
        }
        ESP_LOGI("TEST", "Register node 1: %s", bus.register_motor(motor1) ? "PASS" : "FAIL");
        esp_err_t request_result = motor1.requestIdle();
        if (request_result == ESP_OK)
        {
            ESP_LOGI("COMMAND", "Motor 1 idle request accepted for transmission");
            // confirm that the tx command for requested state is confirmed, also need to confirm through heartbeat that the axis state has changed
            bench_test_state = TorqueBenchTestState::CONFIRM_IDLE_STATE;
        }
        else
        {
            ESP_LOGE("COMMAND", "Motor 1 idle request rejected: %s", esp_err_to_name(request_result));
            return;
        }
    }

    int previous_axis_state = -1;
    const uint64_t first_request_us = static_cast<uint64_t>(esp_timer_get_time());
    while (true)
    {
        bus.update();
        if (bench_test_state == TorqueBenchTestState::CONFIRM_IDLE_STATE) {
            bool transmit_success = false;
            if (bus.takeTxResult(transmit_success)) {
                // how long should it wait for before either failing or reissuing the command?
                if (transmit_success == true && motor1.getAxisState() == 1) {
                    bench_test_state = TorqueBenchTestState::IDLE;
                }
            } else {
                
            }
        }
        if (bench_test_state == TorqueBenchTestState::CONFIRM_COMMAND) {
            bool transmit_success = false;
            if (bus.takeTxResult(transmit_success)) {
                // how long should it wait for before either failing or reissuing the command?
                if (transmit_success == true) {
                    bench_test_state == TorqueBenchTestState::ISSUE_COMMAND;
                }
            } else {
                
            }
        }

        uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
        // use the logging functions for health, telemetry and can diagnostics
        reportHealth(&motor1, now_us, options);
        reportTelem(&motor1, now_us, options, reporting_state);
        reportCanDiagnostics(&bus, now_us, options, reporting_state);
        //
        if (bench_test_state == TorqueBenchTestState::ISSUE_COMMAND &&
            // use isHealthy to monitor the actual health
            motor1.isHealthy(now_us) &&
            // verify motor starts in idle setting
            motor1.getAxisState() == 1) {
        
            // so if we trace the setTorqueNm function it goes:
            // setTorqueNm calls bus.transmit, which immediately checks if the commanded torque is valid
            // then, bus.transmit can return either STEADYWIN_ERR_TX_SLOT_BUSY, indicating the persistent slot is full
            // or, various other errors if the can id, argument or payload are not valid
            // if it the frame passes those checks, then bus.transmit returns the result of twai_node_transmit, which returns
            // whether or not the frame was accepted

            // SO, for the torque bench tests: 
            // it returns STEADYWIN_ERR_TX_SLOT_BUSY, then we should stay in the same state
            // and keep trying to send within a deadline
            // if it returns invalid argument, we should stop the command
            // if it returns another failure type, record it and stop the test
            // if it returns ESP_OK that means the frame was accepted, continue to monitoring twai_tx_cb
            esp_err_t torque_command_result = motor1.setTorqueNm(0.0);
            // ESP_LOGI("TEST", "Closed control, 0.0 nM setpoint: %s", esp_err_to_name(torque_command_result));
            switch (torque_command_result) {
                case STEADYWIN_ERR_TX_SLOT_BUSY:
                // should start a deadline counter, keep same state
                    break;
                case ESP_ERR_INVALID_ARG:
                // something wrong with the test itself, enter latched fault state
                    ESP_LOGE("TEST", "Invalid setpoint: %s", esp_err_to_name(torque_command_result));
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                case ESP_OK:
                    // should update BenchTestState to CONFIRM_COMMAND
                    bench_test_state = TorqueBenchTestState::CONFIRM_COMMAND;     
                    break;
                default:
                    ESP_LOGE("TEST", "Invalid setpoint: %s", esp_err_to_name(torque_command_result));
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
            }
        }


        
        vTaskDelay(1);
    }
    // TODO: test with live can frames
}
