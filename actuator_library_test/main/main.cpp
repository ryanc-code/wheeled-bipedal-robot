#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "MotorController.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"


enum class TorqueBenchTestState{
    REQUEST_IDLE,
    WAIT_IDLE,
    CONFIRM_IDLE,
    ISSUE_WATCHDOG,
    REQUEST_WATCHDOG,
    WAIT_WATCHDOG_WRITE_TX,
    WAIT_WATCHDOG_READ_TX,
    READ_WATCHDOG,
    REQUEST_CLOSED_CONTROL,
    WAIT_CLOSED_CONTROL,
    CONFIRM_CLOSED_CONTROL,
    ISSUE_TORQUE_COMMAND,
    ISSUE_ZERO_TORQUE_COMMAND,
    FEED_WATCHDOG,
    WAIT_FEED_TX,
    CONFIRM_TORQUE_COMMAND,
    CONFIRM_ZERO_TORQUE_COMMAND,
    DONE,
    LATCHED_FAULT
};


enum class WatchdogSetting {
    TIMEOUT, // watchdog timeout setting
    ENABLED, // watchdog enable setting
};

// this allows you to change 
struct ReportingOptions
{
    bool health = true;
    bool transmit = true;
    bool receive = true;
    bool telemetry = true;
    uint32_t telemetry_frequency_us = 10000000;
    uint32_t diagnostic_frequency_us = 10000000;
};

// This contains the parameters required for the reporting functions
struct ReportingState
{
    uint64_t can_last_report_us = 0;
    uint32_t can_previous_rx_drops = 0;
    uint64_t health_last_report_us = 0;
    uint32_t can_previous_tx_busy_rejections = 0;
    uint32_t can_previous_tx_failed_completions = 0;
    uint64_t last_telemetry_log_us = 0;
};

// This contains the variables used in the command tracker function,
struct CommandTracker
{
    // timeout_us and max_retries should be set according to what type of command is being sent
    // statechange/watchdog commands should be retried multiple times, and have a longer timout
    // torque commands should be retried max twice, timelimit depends also on watchdog
    uint64_t started_us; // This is when the command was first sent
    uint64_t timeout_us; // This is a constant that is passed in, so the command tracker knows when to stop retrying
    unsigned attempts_accepted; // This is how many attemps have been accepted by the transmit function
    unsigned max_retries; // This is the max amount of retries
    bool active; // This flag allows us to verify if a tracker is inactive (the first issue of the command should set the timeout and max tries)
    //or if it is already being tracked, and the issue command is a retry
    bool start(uint64_t now_us, TorqueBenchTestState state) {
    active = false;

    switch (state) {
        case TorqueBenchTestState::REQUEST_IDLE:
        case TorqueBenchTestState::REQUEST_CLOSED_CONTROL:
        case TorqueBenchTestState::REQUEST_WATCHDOG:
        case TorqueBenchTestState::ISSUE_WATCHDOG:
            timeout_us = 200'000;
            max_retries = 3;
            break;

        case TorqueBenchTestState::ISSUE_TORQUE_COMMAND:
        case TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND:
        case TorqueBenchTestState::FEED_WATCHDOG:
            timeout_us = 50'000;
            max_retries = 1;
            break;

        default:
            return false;
    }

    started_us = now_us;
    attempts_accepted = 0;
    active = true;
    return true;
    }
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



uint64_t timeoutForState(TorqueBenchTestState state)
{
    switch (state) {
        case TorqueBenchTestState::REQUEST_IDLE:
            return 300'000;   // 100 ms
        case TorqueBenchTestState::WAIT_IDLE:
            return 300'000;   // 100 ms

        case TorqueBenchTestState::CONFIRM_IDLE:
            return 500'000;   // 500 ms
        case TorqueBenchTestState::REQUEST_WATCHDOG:
        case TorqueBenchTestState::WAIT_WATCHDOG_WRITE_TX:
        case TorqueBenchTestState::WAIT_WATCHDOG_READ_TX:
        case TorqueBenchTestState::ISSUE_WATCHDOG:
            return 300'000;   // TX tracker also enforces its shared retry deadline.
        case TorqueBenchTestState::READ_WATCHDOG:
            return 200'000;   // Response wait after successful TX.
        case TorqueBenchTestState::REQUEST_CLOSED_CONTROL:
            return 100'000;   // 100 ms
        case TorqueBenchTestState::FEED_WATCHDOG:
        case TorqueBenchTestState::WAIT_FEED_TX:
            return 50'000;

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


// returning false means it's still waiting for a tx result, true means a tx result has been exposed
bool trackCommand(CANbus& bus, CommandTracker& tracker_params, TorqueBenchTestState& torque_test_state, TorqueBenchTestState retry_state, TorqueBenchTestState next_state, uint64_t now_us) {
    // if the current command has exceeded the deadline, enter latched_fault state
    // NOTE, this does not release the slot. This is because in the case where it times out, it goes into the faulted state that keep calling take_tx_result
    if (now_us - tracker_params.started_us >= tracker_params.timeout_us){
        torque_test_state = TorqueBenchTestState::LATCHED_FAULT;
        // Set the active flag to false 
        tracker_params.active = false;
        return true;
    }
    bool transmit_success = false;
    // if transmit has not been confirmed to be successful, skip to the next loop
    if (!bus.takeTxResult(transmit_success)) {
        // return false to report that tx resul has not yet been exposed
        return false;
    }
    // if transmit failed, check if max retries have been reached
    if (!transmit_success) {
        if (tracker_params.attempts_accepted < 1 + tracker_params.max_retries) {
            // if not, then issue the command again (go back to the issue branch)
            // this branch should not reset the commandTracker state, as no NEW state has been issued
            torque_test_state = retry_state;
        }
        else {
            // if transmit failed and max tries reached, enable to fault state
            torque_test_state = TorqueBenchTestState::LATCHED_FAULT;
            tracker_params.active = false;
        }

    } else {
        // if transmit succesful, continue to next state
        torque_test_state = next_state;
        // reset the slot1_tracker to false state, signifying the next issue command branch should initialize it
        tracker_params.active = false;
    }
    
    return true;
}

extern "C" void app_main(void)
{
    CANbus bus;
    SteadyWinActuator motor1(1, bus);
    SteadyWinActuator motor2(2, bus);
    // Skeleton only: the bench state machine still owns CAN transactions.
    [[maybe_unused]] MotorController controller(bus, motor1);
    ReportingOptions options;
    ReportingState reporting_state;
    TorqueBenchTestState bench_test_state = TorqueBenchTestState::REQUEST_IDLE;

    const float torque_setpoint = -0.15f; // First run: verify the complete sequence at zero torque.
    const uint64_t torque_test_time = 5'000'000; //5000 ms
    uint64_t torque_started = 0;
    const uint64_t heartbeat_deadline = 500'000; // Startup allowance; ongoing freshness is checked by isHealthy().
    const uint64_t torque_period_us = 20'000; // 50 Hz; drive watchdog must allow this interval.
    const float WATCHDOG_TIMEOUT = 0.5f;
    const uint64_t watchdog_startup_budget_us = 250'000;
    uint64_t watchdog_enable_started_us = 0;
    bool awaiting_first_torque_tx = false;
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
    // This tracks how long the bench_test itself has been in a certain state
    uint64_t state_started_us = static_cast<uint64_t>(esp_timer_get_time());
    // Initialize variables
    const uint64_t heartbeat_start = state_started_us;
    bool test_done = false;
    bool logged_stop = false;
    bool logged_fault = false;
    uint64_t watchdog_request_started_us = 0;
    WatchdogSetting watchdog_setting = WatchdogSetting::TIMEOUT;

    motor1.setControlConfig(SteadyWinActuator::controlPreset::PosTrajectory);
    motor1.sendEStop();
    motor1.setPosMotorTurns(3.14);
    
    // This is the tracker used by trackCommand for slot 1
    CommandTracker slot1_tracker = {};
    while (true)
    {
        bus.update();
        uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
        // One budget across enable, readback, closed-loop entry and first torque TX.
        // Expiry never releases a pending driver buffer; the fault state drains completion.
        if (awaiting_first_torque_tx &&
            bench_test_state != TorqueBenchTestState::LATCHED_FAULT &&
            now_us - watchdog_enable_started_us >= watchdog_startup_budget_us) {
            ESP_LOGE("TEST", "Watchdog startup deadline expired before first torque TX completed");
            slot1_tracker.active = false;
            bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
        }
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
                // if this the tracker is not yet active, that means the issue branch should call start to initialize the params
                if (!slot1_tracker.active &&
                    !slot1_tracker.start(now_us, bench_test_state)) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // check to see if the dead line has been exceeded before submitting -> not just when waiting for a tx result
                if (now_us - slot1_tracker.started_us >= slot1_tracker.timeout_us) {
                    slot1_tracker.active = false;
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                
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

                ESP_LOGI("COMMAND", "Motor 1 idle request accepted (%s)",
                         test_done ? "shutdown" : "startup");
                // if the request was accepted, increment the slot1_tracker.attempts_accepted
                slot1_tracker.attempts_accepted++;
                // confirm that the tx command for requested state is confirmed, also need to confirm through heartbeat that the axis state has changed
                bench_test_state = TorqueBenchTestState::WAIT_IDLE;
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::WAIT_IDLE: {
                //if trackCommand returns false, that means no tx result has been exposed
                if (!trackCommand(bus, slot1_tracker, bench_test_state, TorqueBenchTestState::REQUEST_IDLE, TorqueBenchTestState::CONFIRM_IDLE, now_us)){
                    break;
                }
                // If trackCommand returns true, that means a state has been changed. in which case, reset the state_started_us timer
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
                    watchdog_setting = WatchdogSetting::TIMEOUT;
                    bench_test_state = TorqueBenchTestState::ISSUE_WATCHDOG;
                } else {
                    bench_test_state = TorqueBenchTestState::DONE;
                }
                break;
            }
            // send sdo write for watchdog params
            case TorqueBenchTestState::ISSUE_WATCHDOG:
            {
                // if this the tracker is not yet active, that means the issue branch should call start to initialize the params
                if (!slot1_tracker.active &&
                    !slot1_tracker.start(now_us, bench_test_state)) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // if deadline has expired
                if (now_us - slot1_tracker.started_us >= slot1_tracker.timeout_us) {
                    slot1_tracker.active = false;
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // decide endpoint based on WatchdogSetting
                uint16_t endpoint = 0;
                esp_err_t request_result;
                // choose the endpoint
                if (watchdog_setting == WatchdogSetting::TIMEOUT) {
                    endpoint = 153;
                    request_result = motor1.setFloatParameter(endpoint, WATCHDOG_TIMEOUT);
                }
                else {
                    endpoint = 154;
                    request_result = motor1.setBoolParameter(endpoint, true);
                }
                // send sdo request with the specific endpoint in the payload
                
                if (request_result == STEADYWIN_ERR_TX_SLOT_BUSY) {
                    break;
                }
                if (request_result != ESP_OK)
                {
                    ESP_LOGE("COMMAND", "Motor 1 watchdog endpoint %u write rejected: %s", static_cast<unsigned>(endpoint), esp_err_to_name(request_result));
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }

                ESP_LOGI("COMMAND", "Motor 1 watchdog endpoint %u request accepted for transmission", static_cast<unsigned>(endpoint));
                // Keep the first accepted request's timestamp across TX retries.
                if (slot1_tracker.attempts_accepted == 0) {
                    watchdog_request_started_us = now_us;
                }
                slot1_tracker.attempts_accepted++;
                bench_test_state = TorqueBenchTestState::WAIT_WATCHDOG_WRITE_TX;
                // Start at acceptance (conservative), not readback. Retries do not reset it.
                if (watchdog_setting == WatchdogSetting::ENABLED &&
                    !awaiting_first_torque_tx) {
                    watchdog_enable_started_us = now_us;
                    awaiting_first_torque_tx = true;
                }
                state_started_us = now_us;
                break;

            }
            case TorqueBenchTestState::WAIT_WATCHDOG_WRITE_TX: {
                // Consume completion and release the slot before waiting for the value.
                if (!trackCommand(bus, slot1_tracker, bench_test_state, TorqueBenchTestState::ISSUE_WATCHDOG, TorqueBenchTestState::REQUEST_WATCHDOG, now_us)){
                    break;
                }
                state_started_us = now_us;
                break;
            }
            
            // send the sdo request for watchdog parameters
            case TorqueBenchTestState::REQUEST_WATCHDOG:
            {
                // if this the tracker is not yet active, that means the issue branch should call start to initialize the params
                if (!slot1_tracker.active &&
                    !slot1_tracker.start(now_us, bench_test_state)) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // if deadline has expired
                if (now_us - slot1_tracker.started_us >= slot1_tracker.timeout_us) {
                    slot1_tracker.active = false;
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // decide endpoint based on WatchdogSetting
                uint16_t endpoint = 0;
                if (watchdog_setting == WatchdogSetting::TIMEOUT) {
                    endpoint = 153;
                }
                else {
                    endpoint = 154;
                }
                // send sdo request with the specific endpoint in the payload
                esp_err_t request_result = motor1.requestParameter(endpoint);
                if (request_result == STEADYWIN_ERR_TX_SLOT_BUSY) {
                    break;
                }
                if (request_result != ESP_OK)
                {
                    ESP_LOGE("COMMAND", "Motor 1 watchdog endpoint %u request rejected: %s", static_cast<unsigned>(endpoint), esp_err_to_name(request_result));
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }

                ESP_LOGI("COMMAND", "Motor 1 watchdog endpoint %u request accepted for transmission", static_cast<unsigned>(endpoint));
                // Keep the first accepted request's timestamp across TX retries.
                if (slot1_tracker.attempts_accepted == 0) {
                    watchdog_request_started_us = now_us;
                }
                slot1_tracker.attempts_accepted++;
                bench_test_state = TorqueBenchTestState::WAIT_WATCHDOG_READ_TX;
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::WAIT_WATCHDOG_READ_TX: {
                // Consume completion and release the slot before waiting for the value.
                if (!trackCommand(bus, slot1_tracker, bench_test_state, TorqueBenchTestState::REQUEST_WATCHDOG, TorqueBenchTestState::READ_WATCHDOG, now_us)){
                    break;
                }
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::READ_WATCHDOG: {
                // A response received during WAIT_WATCHDOG_TX is also valid.
                // timeoutForState handles a missing response without issuing more commands.
                if (watchdog_setting == WatchdogSetting::TIMEOUT) {
                    if (!motor1.getWatchdogTimeoutFeedback().status.receivedSince(watchdog_request_started_us)) {
                        break;
                    }
                    float timeout_val = motor1.getWatchdogTimeout();
                    if (timeout_val != WATCHDOG_TIMEOUT) {
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        ESP_LOGI("COMMAND", "Motor 1 watchdog timeout does not match: %.3f s",
                                 static_cast<double>(motor1.getWatchdogTimeout()));
                        break;
                    }
                    ESP_LOGI("COMMAND", "Motor 1 watchdog timeout read: %.3f s",
                             static_cast<double>(motor1.getWatchdogTimeout()));
                    // watchdog_setting = WatchdogSetting::ENABLED;
                    // TX completion has already been consumed. Start a new command budget.
                    slot1_tracker = {};
                    watchdog_request_started_us = 0;
                    bench_test_state = TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND;
                } 
                else if (watchdog_setting == WatchdogSetting::ENABLED) {
                    if (!motor1.getWatchdogEnabledFeedback().status.receivedSince(watchdog_request_started_us)) {
                        break;
                    }
                    bool enabled_val = motor1.getWatchdogEnabled();
                    if (enabled_val != true) {
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        ESP_LOGI("COMMAND", "Motor 1 watchdog enabled did not update: %s",
                                 motor1.getWatchdogEnabled() ? "true" : "false");
                        break;
                    }
                    ESP_LOGI("COMMAND", "Motor 1 watchdog enabled read: %s",
                             motor1.getWatchdogEnabled() ? "true" : "false");
                    ESP_LOGI("COMMAND", "Motor 1 set to request_closed_control");
                    // This phase only reads settings; false is a valid response.
                    bench_test_state = TorqueBenchTestState::REQUEST_CLOSED_CONTROL;
                }
                state_started_us = now_us;
                break;
            }
            
            case TorqueBenchTestState::FEED_WATCHDOG:
            {
                // if this the tracker is not yet active, that means the issue branch should call start to initialize the params
                if (!slot1_tracker.active &&
                    !slot1_tracker.start(now_us, bench_test_state)) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // if deadline has expired
                if (now_us - slot1_tracker.started_us >= slot1_tracker.timeout_us) {
                    slot1_tracker.active = false;
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                esp_err_t request_result = motor1.feedWatchdog();
                if (request_result == STEADYWIN_ERR_TX_SLOT_BUSY) {
                    break;
                }
                if (request_result != ESP_OK)
                {
                    ESP_LOGE("COMMAND", "Motor 1 watchdog feed rejected: %s", esp_err_to_name(request_result));
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }

                ESP_LOGI("COMMAND", "Motor 1 watchdog feed accepted for transmission");
                // Keep the first accepted request's timestamp across TX retries.
                if (slot1_tracker.attempts_accepted == 0) {
                    watchdog_request_started_us = now_us;
                }
                slot1_tracker.attempts_accepted++;
                bench_test_state = TorqueBenchTestState::WAIT_FEED_TX;
                state_started_us = now_us;
                break;
            }

            case TorqueBenchTestState::WAIT_FEED_TX: {
                // Consume completion and release the slot before waiting for the value.
                watchdog_setting = WatchdogSetting::ENABLED;
                if (!trackCommand(bus, slot1_tracker, bench_test_state, TorqueBenchTestState::FEED_WATCHDOG, TorqueBenchTestState::ISSUE_WATCHDOG, now_us)){
                    break;
                }
                state_started_us = now_us;
                break;
            }

            case TorqueBenchTestState::REQUEST_CLOSED_CONTROL:{
                if (!motor1.isHealthy(now_us)) {
                    break;
                }
                // if this the tracker is not yet active, that means the issue branch should call start to initialize the params
                if (!slot1_tracker.active &&
                    !slot1_tracker.start(now_us, bench_test_state)) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                if (now_us - slot1_tracker.started_us >= slot1_tracker.timeout_us) {
                    slot1_tracker.active = false;
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // Handle what happens when the application requests for an closed state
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
                slot1_tracker.attempts_accepted++;
                // confirm that the tx command for requested state is confirmed, also need to confirm through heartbeat that the axis state has changed
                bench_test_state = TorqueBenchTestState::WAIT_CLOSED_CONTROL;
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::WAIT_CLOSED_CONTROL:{
                //if trackCommand returns false, that means no tx result has been exposed
                if (!trackCommand(bus, slot1_tracker, bench_test_state, TorqueBenchTestState::REQUEST_CLOSED_CONTROL, TorqueBenchTestState::CONFIRM_CLOSED_CONTROL, now_us)){
                    break;
                }
                // If trackCommand returns true, that means a state has been changed. in which case, reset the state_started_us timer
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
                // if the current active torque commands have exceeded the desired length of the torque test, switch to zero torque command
                if (now_us - torque_started >= torque_test_time) {
                    test_done = true;
                    slot1_tracker.active = false; // Abandon the old tracker, issue zero is a new command
                    bench_test_state = TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND;
                    state_started_us = now_us;
                    break;
                }

                // Pace new commands only. An active tracker means this is a retry.
                if (!slot1_tracker.active &&
                    last_torque_sent_us != 0 &&
                    now_us - last_torque_sent_us < torque_period_us) {
                    break;
                }
                // if it passed those guards, then it must be a regular torque issue 
                // Check if slot1_tracker is active, and call start if not
                if (!slot1_tracker.active &&
                    !slot1_tracker.start(now_us, bench_test_state)) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // check the deadline before issuing
                if (now_us - slot1_tracker.started_us >= slot1_tracker.timeout_us) {
                    slot1_tracker.active = false;
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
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
                        if (last_torque_sent_us == 0) {
                            ESP_LOGI("COMMAND", "Motor 1 torque stream starting: %.3f Nm (accepted for TX)",
                                     static_cast<double>(torque_setpoint));
                        }
                        last_torque_sent_us = now_us; // update the last torque sent timestamp, this is for throttling torque commands
                        // should update BenchTestState to CONFIRM_COMMAND
                        slot1_tracker.attempts_accepted++;
                        state_started_us = now_us;
                        bench_test_state = TorqueBenchTestState::CONFIRM_TORQUE_COMMAND;
                        break;
                    default:
                        ESP_LOGE("TEST", "Invalid setting: %s", esp_err_to_name(torque_command_result));
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        break;
                }
                break;
            }
            case TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND:{
                // Check if slot1_tracker is active, and call start if not
                if (!slot1_tracker.active &&
                    !slot1_tracker.start(now_us, bench_test_state)) {
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
                // check the deadline before issuing
                if (now_us - slot1_tracker.started_us >= slot1_tracker.timeout_us) {
                    slot1_tracker.active = false;
                    bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                    break;
                }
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
                        slot1_tracker.attempts_accepted++;
                        ESP_LOGI("COMMAND", "Motor 1 zero torque accepted (%s)",
                                 test_done ? "shutdown" : "before closed-loop");
                        break;
                    default:
                        ESP_LOGE("TEST", "Invalid setting: %s", esp_err_to_name(torque_command_result));
                        bench_test_state = TorqueBenchTestState::LATCHED_FAULT;
                        break;
                }
                break;
            }
            case TorqueBenchTestState::CONFIRM_ZERO_TORQUE_COMMAND:{
                // If we confirm that torque has been zero, choose the next state to either be:
                // shut down if test is done, or start up if test is not done
                TorqueBenchTestState next_state;
                if (test_done) {
                    next_state = TorqueBenchTestState::REQUEST_IDLE;
                } else {
                    next_state = TorqueBenchTestState::FEED_WATCHDOG;
                }
                if (!trackCommand(bus, slot1_tracker, bench_test_state, TorqueBenchTestState::ISSUE_ZERO_TORQUE_COMMAND, next_state, now_us)){
                    break;
                }
                // If trackCommand returns true, that means a state has been changed. in which case, reset the state_started_us timer
                state_started_us = now_us;
                break;
            }
            case TorqueBenchTestState::CONFIRM_TORQUE_COMMAND:{
                // check if test is done to decide what the next command should be
                if (!trackCommand(bus, slot1_tracker, bench_test_state, 
                    TorqueBenchTestState::ISSUE_TORQUE_COMMAND, // Retry
                    TorqueBenchTestState::ISSUE_TORQUE_COMMAND, // Success
                    now_us)){
                    break;
                }
                // Success and retry share a destination; only success clears the tracker.
                if (bench_test_state == TorqueBenchTestState::ISSUE_TORQUE_COMMAND &&
                    !slot1_tracker.active) {
                    awaiting_first_torque_tx = false;
                }
                // If trackCommand returns true, that means a state has been changed. in which case, reset the state_started_us timer
                state_started_us = now_us;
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
