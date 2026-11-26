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
    REQUEST_IDLE,
    WAIT_IDLE,
    CONFIRM_IDLE,
    REQUEST_CLOSED_CONTROL,
    WAIT_CLOSED_CONTROL,
    CONFIRM_CLOSED_CONTROL,
    ISSUE_TORQUE_COMMAND,
    ISSUE_ZERO_TORQUE_COMMAND,
    CONFIRM_TORQUE_COMMAND,
    CONFIRM_ZERO_TORQUE_COMMAND,
    DONE,
    LATCHED_FAULT
};

uint64_t timeoutForState(TorqueBenchTestState state)
{
    switch (state) {
        case TorqueBenchTestState::REQUEST_IDLE:
            return 300'000;   // 100 ms
        case TorqueBenchTestState::WAIT_IDLE:
            return 300'000;   // 100 ms

        case TorqueBenchTestState::CONFIRM_IDLE:
            return 500'000;   // 500 ms
        case TorqueBenchTestState::REQUEST_CLOSED_CONTROL:
            return 100'000;   // 100 ms

        case TorqueBenchTestState::WAIT_CLOSED_CONTROL:
            return 100'000;   // 100 ms

        case TorqueBenchTestState::CONFIRM_CLOSED_CONTROL:
            return 500'000;   // 500 ms
        case TorqueBenchTestState::ISSUE_TORQUE_COMMAND:
            return 100'000;   // 100 ms
        case TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND:
            return 100'000;   // 100 ms
        case TorqueBenchTestState::CONFIRM_TORQUE_COMMAND:
            return 100'000;   // 100 ms
        case TorqueBenchTestState::CONFIRM_ZERO_TORQUE_COMMAND:
            return 100'000;   // 100 ms
        case TorqueBenchTestState::LATCHED_FAULT:
            return 0;   // 100 ms
        case TorqueBenchTestState::DONE:
            return 0;   // 100 ms


    }

    return 0;
}

extern "C" void app_main(void)
{
    CANbus bus;
    SteadyWinActuator motor1(1, bus);
    SteadyWinActuator motor2(2, bus);
    ReportingOptions options;
    ReportingState reporting_state;
    TorqueBenchTestState bench_test_state = TorqueBenchTestState::REQUEST_IDLE;

    const float torque_setpoint = 0.0f; // First run: verify the complete sequence at zero torque.
    const uint64_t torque_test_time = 5'000'000; //5000 ms
    uint64_t torque_started = 0;
    const uint64_t heartbeat_deadline = 500'000; // Startup allowance; ongoing freshness is checked by isHealthy().
    const uint64_t torque_period_us = 20'000; // 50 Hz; drive watchdog must allow this interval.
    uint64_t last_torque_sent_us = 0;
    bool heartbeat_seen = false;
    bool register_result = bus.register_motor(motor1);
    ESP_LOGI("TEST", "Register node 1: %s", register_result ? "PASS" : "FAIL");
    if (!register_result) {
        return;
    }
    esp_err_t begin_result = bus.begin(GPIO_NUM_21, GPIO_NUM_22, 500000);
    if (begin_result != ESP_OK)
    {
        ESP_LOGE("APP", "CAN initialization failed: %s", esp_err_to_name(begin_result));
        return;
    }
    uint64_t state_started_us = static_cast<uint64_t>(esp_timer_get_time());
    const uint64_t heartbeat_start = state_started_us;
    bool test_done = false;
    bool logged_stop = false;
    bool logged_fault = false;
    while (true)
    {
        bus.update();
        uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
                    // the loop keeps trying this command until the command times out, time out is set in timeoutForState function
        if (timeoutForState(bench_test_state) != 0 && now_us - state_started_us > timeoutForState(bench_test_state)) {
            ESP_LOGE("TEST", "State %u timed out", static_cast<unsigned>(bench_test_state));
            bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
        }
        // if fault is detected, or heartbeat goes stale
        heartbeat_seen = heartbeat_seen || motor1.isHeartbeatFresh(now_us);
        if (bench_test_state != TorqueBenchTestState::LATCHED_FAULT &&
            ((motor1.isHeartbeatFresh(now_us) && motor1.hasFault()) ||
             (!motor1.isHealthy(now_us) &&
              (heartbeat_seen || now_us - heartbeat_start >= heartbeat_deadline)))) {
            ESP_LOGE("TEST", "Heartbeat missing, stale, or reporting a fault");
            bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
        }
        switch (bench_test_state) {
            case TorqueBenchTestState::REQUEST_IDLE: {
        // Handle what happens when the application requests for an idle state
                esp_err_t request_result = motor1.requestIdle();
                if (request_result == STEADYWIN_ERR_TX_SLOT_BUSY) {
                    break;
                }
                if (request_result != ESP_OK)
                {
                    ESP_LOGE("COMMAND", "Motor 1 idle request rejected: %s", esp_err_to_name(request_result));
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }

                ESP_LOGI("COMMAND", "Motor 1 idle request accepted for transmission");
                // confirm that the tx command for requested state is confirmed, also need to confirm through heartbeat that the axis state has changed
                bench_test_state = TorqueBenchTestState::WAIT_IDLE;
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::WAIT_IDLE: {
        // Handle what happens when the application requests for an idle state
                bool transmit_success = false;
                // if transmit has not been confirmed to be successful, skip to the next loop
                if (!bus.takeTxResult(transmit_success)) {
                    break;
                }
                // if transmit failed, set the state to latched_fault
                if (!transmit_success) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // confirm that the tx command for requested state is confirmed, also need to confirm through heartbeat that the axis state has changed
                bench_test_state = TorqueBenchTestState::CONFIRM_IDLE;
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::CONFIRM_IDLE:{
                if (!motor1.isHealthy(now_us)) {
                    break;
                }
                // check fresh axis state
                uint8_t axis_state = motor1.getAxisState();
                // skip if axis state hasn't yet been updtated
                if (axis_state != 1) {
                    break;
                }
                // if axis state is succesfully changed, change state
                state_started_us = now_us;
                if (!test_done) {
                    bench_test_state = TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND;
                } else {
                    bench_test_state = TorqueBenchTestState::DONE;
                }
                break;
            }
            case TorqueBenchTestState::REQUEST_CLOSED_CONTROL:{
                if (!motor1.isHealthy(now_us)) {
                    break;
                }
        // Handle what happens when the application requests for an idle state
                esp_err_t request_result = motor1.requestClosedControl();
                if (request_result == STEADYWIN_ERR_TX_SLOT_BUSY) {
                    break;
                }
                if (request_result != ESP_OK)
                {
                    ESP_LOGE("COMMAND", "Motor 1 closed request rejected: %s", esp_err_to_name(request_result));
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }

                ESP_LOGI("COMMAND", "Motor 1 closed request accepted for transmission");
                // confirm that the tx command for requested state is confirmed, also need to confirm through heartbeat that the axis state has changed
                bench_test_state = TorqueBenchTestState::WAIT_CLOSED_CONTROL;
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::WAIT_CLOSED_CONTROL:{
                bool transmit_success = false;
                // if transmit has not been confirmed to be successful, skip to the next loop
                if (!bus.takeTxResult(transmit_success)) {
                    break;
                }
                // if transmit failed, set the state to latched_fault
                if (!transmit_success) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                bench_test_state = TorqueBenchTestState::CONFIRM_CLOSED_CONTROL;
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::CONFIRM_CLOSED_CONTROL:{
                if (!motor1.isHealthy(now_us)) {
                    break;
                }
                // check fresh axis state
                uint8_t axis_state = motor1.getAxisState();
                // skip if axis state hasn't yet been updtated
                if (axis_state != 8) {
                    break;
                }
                // if axis state is succesfully changed, change state
                state_started_us = now_us;
                // start the torque_test timer, so that the motor only applies torque for a set time
                torque_started = now_us;
                bench_test_state = TorqueBenchTestState::ISSUE_TORQUE_COMMAND;
                break;
            }
            case TorqueBenchTestState::ISSUE_TORQUE_COMMAND:{
                if (!motor1.isHealthy(now_us) || motor1.getAxisState() != 8) {
                    ESP_LOGE("TEST", "Torque requires healthy closed-loop feedback");
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                if (now_us - torque_started >= torque_test_time) {
                    test_done = true;
                    bench_test_state = TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND;
                    state_started_us = now_us;
                    break;
                }
                if (last_torque_sent_us != 0 && now_us - last_torque_sent_us < torque_period_us) {
                    break;
                }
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
                esp_err_t torque_command_result;
                torque_command_result = motor1.setTorqueNm(torque_setpoint);
                // ESP_LOGI("TEST", "Closed control, 0.0 nM setpoint: %s", esp_err_to_name(torque_command_result));
                switch (torque_command_result) {
                    case STEADYWIN_ERR_TX_SLOT_BUSY:
                    // should start a deadline counter, keep same state
                        ESP_LOGI("TEST", "Slot busy: %s", esp_err_to_name(torque_command_result));
                        break;
                    case ESP_ERR_INVALID_ARG:
                        // something wrong with the torque_setpoint itself, enter latched fault state
                        ESP_LOGE("TEST", "Invalid setpoint: %s", esp_err_to_name(torque_command_result));
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        break;
                    case ESP_OK:
                        // should update BenchTestState to CONFIRM_COMMAND
                        state_started_us = now_us;
                        bench_test_state = TorqueBenchTestState::CONFIRM_TORQUE_COMMAND;
                        last_torque_sent_us = now_us;
                        break;
                    default:
                        ESP_LOGE("TEST", "Invalid setting: %s", esp_err_to_name(torque_command_result));
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        break;
                }
                break;
            }
            case TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND:{
                esp_err_t torque_command_result;
                torque_command_result = motor1.setTorqueNm(0.0);
                // ESP_LOGI("TEST", "Closed control, 0.0 nM setpoint: %s", esp_err_to_name(torque_command_result));
                switch (torque_command_result) {
                    case STEADYWIN_ERR_TX_SLOT_BUSY:
                    // should start a deadline counter, keep same state
                        ESP_LOGI("TEST", "Slot busy: %s", esp_err_to_name(torque_command_result));
                        break;
                    case ESP_ERR_INVALID_ARG:
                        // something wrong with the torque_setpoint itself, enter latched fault state
                        ESP_LOGE("TEST", "Invalid setpoint: %s", esp_err_to_name(torque_command_result));
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        break;
                    case ESP_OK:
                        // should update BenchTestState to CONFIRM_COMMAND
                        state_started_us = now_us;
                        bench_test_state = TorqueBenchTestState::CONFIRM_ZERO_TORQUE_COMMAND;
                        break;
                    default:
                        ESP_LOGE("TEST", "Invalid setting: %s", esp_err_to_name(torque_command_result));
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        break;
                }
                break;
            }
            case TorqueBenchTestState::CONFIRM_ZERO_TORQUE_COMMAND:{
                bool transmit_success = false;
                if (!bus.takeTxResult(transmit_success)) {
                    // this means that no tx result has been exposed yet
                    break;
                }
                if (!transmit_success) {
                    ESP_LOGE("TEST", "Torque Transmission failed");
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                state_started_us = now_us;
                // once we have confirmed that torque has been zero, choose to either
                // shut down if test is done, or start up if test is not done
                if (test_done) {
                    bench_test_state = TorqueBenchTestState::REQUEST_IDLE;
                } else {
                    bench_test_state = TorqueBenchTestState::REQUEST_CLOSED_CONTROL;
                }
                break;
            }
            case TorqueBenchTestState::CONFIRM_TORQUE_COMMAND:{
                bool transmit_success = false;
                if (!bus.takeTxResult(transmit_success)) {
                    // this means that no tx result has been exposed yet
                    break;
                }
                if (!transmit_success) {
                    ESP_LOGE("TEST", "Torque Transmission failed");
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                state_started_us = now_us;
                if (!test_done && (now_us - torque_started > torque_test_time)) {
                    // confirm that test is done, than enter the issue_zero_torque branch, which would
                    // then go into shutdown because test_done = true
                    test_done = true;
                    bench_test_state = TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND;
                } else {

                    bench_test_state = TorqueBenchTestState::ISSUE_TORQUE_COMMAND;

                }
                break;
            }
            case TorqueBenchTestState::LATCHED_FAULT:{
               bool success;
                bus.takeTxResult(success);

                if (!logged_fault) {
                    ESP_LOGE("TEST", "LATCHED FAULT ENABLED");
                    logged_fault = true;
                }

                break;  // Remain faulted; send no further commands.
            }
            case TorqueBenchTestState::DONE:{

                // Consume a late completion so its result doesn't remain unread.
                // This only releases storage after the driver reports completion.
                bool success;
                bus.takeTxResult(success);
                if (!logged_stop) {
                    ESP_LOGI("TEST", "TEST COMPLETED: healthy idle confirmed");
                    logged_stop = true;
                }
                // No further commands. No automatic restart.
                break;
            }
            // use the logging functions for health, telemetry and can diagnostics
        }
        reportHealth(&motor1, now_us, options);
        reportTelem(&motor1, now_us, options, reporting_state);
        reportCanDiagnostics(&bus, now_us, options, reporting_state);
        vTaskDelay(1);
    }
}
