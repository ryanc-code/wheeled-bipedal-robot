#include "MotorController.h"
#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "esp_log.h"

bool MotorController::CommandTracker::start(
    uint64_t now_us, CommandPolicy policy)
{
    active = false;
    switch (policy) {
        case CommandPolicy::CONFIGURATION:
            timeout_us = 200'000;
            max_retries = 3;
            break;
        case CommandPolicy::TIME_CRITICAL:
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

bool MotorController::CommandTracker::expired(uint64_t now_us) const
{
    return active && now_us - started_us >= timeout_us;
}

MotorController::CommandResult MotorController::trackCommand(uint64_t now_us)
{
    if (!command_tracker_.active) {
        return CommandResult::INACTIVE;
    }
    if (command_tracker_.expired(now_us)) {
        command_tracker_.active = false;
        // Do not release storage: the driver may still reference the payload.
        // The fault handler must continue draining eventual TX completion.
        return CommandResult::TIMED_OUT;
    }

    bool success = false;
    if (!bus_.takeTxResult(success)) {
        return CommandResult::WAITING;
    }
    if (success) {
        command_tracker_.active = false;
        return CommandResult::SUCCEEDED;
    }
    // attempts_accepted includes the initial attempt; max_retries does not.
    if (command_tracker_.attempts_accepted <= command_tracker_.max_retries) {
        return CommandResult::RETRY;
    }

    command_tracker_.active = false;
    return CommandResult::FAILED;
}

uint64_t MotorController::timeoutForStep(InitializeStep step)
{
    switch (step) {
    case InitializeStep::CONFIRM_IDLE:
        return 500'000;
    case InitializeStep::VERIFY_WATCHDOG_DISABLED:
        return 200'000;
    default:
        return 300'000; // Command tracker also bounds time across TX retries.
    }
}

void MotorController::enterInitializeStep(InitializeStep step, uint64_t now_us)
{
    initialize_step_ = step;
    step_started_us_ = now_us;
}

void MotorController::enterFault(esp_err_t reason, const char* message, uint64_t now_us)
{
    fault_reason_ = reason;
    state_ = State::FAULT;
    state_started_us_ = now_us;
    command_tracker_.active = false;
    // Only takeTxResult() may release completed driver storage.
    ESP_LOGE("CONTROLLER", "Motor %u: %s (%s)", motor_.getNodeID(),
             message, esp_err_to_name(reason));
}

void MotorController::update(uint64_t now_us)
{
    if (!started_) {
        started_ = true;
        state_started_us_ = now_us;
        step_started_us_ = now_us;
    }
    if (awaiting_first_torque_tx_ && state_ != State::FAULT &&
        now_us - watchdog_enable_started_us_ >= watchdog_startup_budget_us_) {
        enterFault(ESP_ERR_TIMEOUT, "Watchdog startup deadline expired before first torque TX", now_us);
    }
    switch (state_) {
    case State::INITIALIZING:
        updateInitializing(now_us);
        break;
    case State::ARMING:
        updateArming(now_us);
        break;
    case State::DISARMED:
        // No commands or feeds while disarmed. Lost health requires explicit recovery.
        if (!motor_.isHealthy(now_us)) {
            enterFault(ESP_ERR_INVALID_STATE, "Health lost while disarmed", now_us);
        }
        break;
    case State::FAULT: {
        bool success = false;
        bus_.takeTxResult(success); // Drain late completion; never free pending storage.
        break;
    }
    default:
        // No public arm/disarm entry points until these handlers are migrated.
        enterFault(ESP_ERR_INVALID_STATE, "Controller state not implemented", now_us);
        break;
    }
}

void MotorController::updateInitializing(uint64_t now_us)
{
    if (now_us - state_started_us_ >= initialization_timeout_us_ ||
        now_us - step_started_us_ >= timeoutForStep(initialize_step_)) {
        enterFault(ESP_ERR_TIMEOUT, "Initialization deadline expired", now_us);
        return;
    }
    // Allow initial heartbeat arrival; never silently clear a reported motor fault.
    if (motor_.isHeartbeatFresh(now_us) && motor_.hasFault()) {
        enterFault(ESP_ERR_INVALID_STATE, "Motor reports a fault during initialization", now_us);
        return;
    }
    // After confirming idle, require it to remain healthy and idle while disabling protection.
    if (initialize_step_ >= InitializeStep::DISABLE_WATCHDOG &&
        (!motor_.isHealthy(now_us) || motor_.getAxisState() != 1)) {
        enterFault(ESP_ERR_INVALID_STATE, "Idle/health lost during initialization", now_us);
        return;
    }

    switch (initialize_step_) {
    case InitializeStep::REQUEST_IDLE:
    case InitializeStep::DISABLE_WATCHDOG:
    case InitializeStep::REQUEST_WATCHDOG_READ: {
        if (!command_tracker_.active) {
            command_tracker_.start(now_us, CommandPolicy::CONFIGURATION);
        }
        if (command_tracker_.expired(now_us)) {
            enterFault(ESP_ERR_TIMEOUT, "Initialization command deadline expired", now_us);
            return;
        }
        esp_err_t result;
        InitializeStep wait_step;
        if (initialize_step_ == InitializeStep::REQUEST_IDLE) {
            result = motor_.requestIdle();
            wait_step = InitializeStep::WAIT_IDLE_TX;
        } else if (initialize_step_ == InitializeStep::DISABLE_WATCHDOG) {
            result = motor_.setBoolParameter(154, false);
            wait_step = InitializeStep::WAIT_DISABLE_TX;
        } else {
            result = motor_.requestParameter(154);
            wait_step = InitializeStep::WAIT_READ_TX;
        }
        if (result == STEADYWIN_ERR_TX_SLOT_BUSY) {
            return; // Keep the original budget while waiting for storage.
        }
        if (result != ESP_OK) {
            enterFault(result, "Initialization command rejected", now_us);
            return;
        }
        if (command_tracker_.attempts_accepted == 0) {
            if (initialize_step_ == InitializeStep::REQUEST_IDLE) {
                idle_request_started_us_ = now_us;
            } else if (initialize_step_ == InitializeStep::REQUEST_WATCHDOG_READ) {
                watchdog_request_started_us_ = now_us;
            }
        }
        ++command_tracker_.attempts_accepted;
        enterInitializeStep(wait_step, now_us);
        break;
    }
    case InitializeStep::WAIT_IDLE_TX:
    case InitializeStep::WAIT_DISABLE_TX:
    case InitializeStep::WAIT_READ_TX: {
        const CommandResult result = trackCommand(now_us);
        if (result == CommandResult::WAITING) {
            return;
        }
        if (result == CommandResult::TIMED_OUT) {
            enterFault(ESP_ERR_TIMEOUT, "Initialization TX timed out", now_us);
            return;
        }
        if (result == CommandResult::FAILED || result == CommandResult::INACTIVE) {
            enterFault(ESP_FAIL, "Initialization TX failed", now_us);
            return;
        }
        const bool retry = result == CommandResult::RETRY;
        InitializeStep next;
        if (initialize_step_ == InitializeStep::WAIT_IDLE_TX) {
            next = retry ? InitializeStep::REQUEST_IDLE : InitializeStep::CONFIRM_IDLE;
        } else if (initialize_step_ == InitializeStep::WAIT_DISABLE_TX) {
            next = retry ? InitializeStep::DISABLE_WATCHDOG : InitializeStep::REQUEST_WATCHDOG_READ;
        } else {
            next = retry ? InitializeStep::REQUEST_WATCHDOG_READ : InitializeStep::VERIFY_WATCHDOG_DISABLED;
        }
        enterInitializeStep(next, now_us);
        break;
    }
    case InitializeStep::CONFIRM_IDLE:
        if (motor_.isHealthy(now_us) && motor_.hasHeartbeatSince(idle_request_started_us_) &&
            motor_.getAxisState() == 1) {
            enterInitializeStep(InitializeStep::DISABLE_WATCHDOG, now_us);
        }
        break;
    case InitializeStep::VERIFY_WATCHDOG_DISABLED: {
        const auto& feedback = motor_.getWatchdogEnabledFeedback();
        if (!feedback.status.receivedSince(watchdog_request_started_us_)) {
            return;
        }
        if (feedback.value) {
            enterFault(ESP_ERR_INVALID_STATE, "Watchdog disable readback mismatch", now_us);
            return;
        }
        state_ = State::DISARMED;
        state_started_us_ = now_us;
        ESP_LOGI("CONTROLLER", "Motor %u disarmed: idle confirmed, watchdog disabled", motor_.getNodeID());
        break;
    }
    }
}

uint64_t MotorController::timeoutForStep(ArmingStep step)
{
    switch (step) {
    case ArmingStep::VERIFY_TIMEOUT:
    case ArmingStep::VERIFY_ENABLED:
        return 200'000;
    case ArmingStep::CONFIRM_CLOSED_CONTROL:
        return 500'000;
    case ArmingStep::ISSUE_ZERO_TORQUE:
    case ArmingStep::WAIT_ZERO_TORQUE_TX:
    case ArmingStep::FEED_WATCHDOG:
    case ArmingStep::WAIT_FEED_TX:
    case ArmingStep::REQUEST_CLOSED_CONTROL:
    case ArmingStep::WAIT_CLOSED_CONTROL_TX:
        return 100'000;
    default:
        return 300'000;
    }
}

void MotorController::enterArmingStep(ArmingStep step, uint64_t now_us)
{
    arming_step_ = step;
    step_started_us_ = now_us;
}

void MotorController::startArming(uint64_t now_us)
{
    // A new sequence may only start with no transaction owned by the previous one.
    if (state_ != State::DISARMED || command_tracker_.active ||
        !motor_.isHealthy(now_us) || motor_.getAxisState() != 1) {
        enterFault(ESP_ERR_INVALID_STATE, "Cannot arm outside healthy disarmed idle", now_us);
        return;
    }
    command_tracker_ = {};
    watchdog_request_started_us_ = 0;
    closed_request_started_us_ = 0;
    watchdog_enable_started_us_ = 0;
    awaiting_first_torque_tx_ = false;
    armed_started_us_ = 0;
    last_torque_sent_us_ = 0;
    state_ = State::ARMING;
    state_started_us_ = now_us;
    enterArmingStep(ArmingStep::WRITE_TIMEOUT, now_us);
}

void MotorController::updateArming(uint64_t now_us)
{
    if (now_us - step_started_us_ >= timeoutForStep(arming_step_)) {
        enterFault(ESP_ERR_TIMEOUT, "Arming step timed out", now_us);
        return;
    }
    if (!motor_.isHealthy(now_us)) {
        enterFault(ESP_ERR_INVALID_STATE, "Heartbeat missing, stale or faulted while arming", now_us);
        return;
    }
    // Closed-loop entry may change axis state before its TX completion is consumed.
    if (arming_step_ < ArmingStep::REQUEST_CLOSED_CONTROL && motor_.getAxisState() != 1) {
        enterFault(ESP_ERR_INVALID_STATE, "Motor left idle during arming setup", now_us);
        return;
    }
    switch (arming_step_) {
    case ArmingStep::WRITE_TIMEOUT:
    case ArmingStep::REQUEST_TIMEOUT_READ:
    case ArmingStep::ISSUE_ZERO_TORQUE:
    case ArmingStep::FEED_WATCHDOG:
    case ArmingStep::ENABLE_WATCHDOG:
    case ArmingStep::REQUEST_ENABLED_READ:
    case ArmingStep::REQUEST_CLOSED_CONTROL: {
        if (!command_tracker_.active) {
            const bool urgent = arming_step_ == ArmingStep::ISSUE_ZERO_TORQUE ||
                                arming_step_ == ArmingStep::FEED_WATCHDOG;
            command_tracker_.start(now_us, urgent ? CommandPolicy::TIME_CRITICAL : CommandPolicy::CONFIGURATION);
        }
        if (command_tracker_.expired(now_us)) {
            enterFault(ESP_ERR_TIMEOUT, "Arming command deadline expired", now_us);
            return;
        }
        esp_err_t result = ESP_FAIL;
        ArmingStep wait_step = arming_step_;
        switch (arming_step_) {
        case ArmingStep::WRITE_TIMEOUT:
            result = motor_.setFloatParameter(153, watchdog_timeout_seconds_);
            wait_step = ArmingStep::WAIT_TIMEOUT_WRITE_TX;
            break;
        case ArmingStep::REQUEST_TIMEOUT_READ:
            result = motor_.requestParameter(153);
            wait_step = ArmingStep::WAIT_TIMEOUT_READ_TX;
            break;
        case ArmingStep::ISSUE_ZERO_TORQUE:
            result = motor_.setTorqueNm(0.0f);
            wait_step = ArmingStep::WAIT_ZERO_TORQUE_TX;
            break;
        case ArmingStep::FEED_WATCHDOG:
            result = motor_.feedWatchdog();
            wait_step = ArmingStep::WAIT_FEED_TX;
            break;
        case ArmingStep::ENABLE_WATCHDOG:
            result = motor_.setBoolParameter(154, true);
            wait_step = ArmingStep::WAIT_ENABLE_TX;
            break;
        case ArmingStep::REQUEST_ENABLED_READ:
            result = motor_.requestParameter(154);
            wait_step = ArmingStep::WAIT_ENABLED_READ_TX;
            break;
        case ArmingStep::REQUEST_CLOSED_CONTROL:
            result = motor_.requestClosedControl();
            wait_step = ArmingStep::WAIT_CLOSED_CONTROL_TX;
            break;
        default:
            break;
        }
        if (result == STEADYWIN_ERR_TX_SLOT_BUSY) {
            return;
        }
        if (result != ESP_OK) {
            enterFault(result, "Arming command rejected", now_us);
            return;
        }
        if (command_tracker_.attempts_accepted == 0) {
            if (arming_step_ == ArmingStep::REQUEST_TIMEOUT_READ ||
                arming_step_ == ArmingStep::REQUEST_ENABLED_READ) {
                watchdog_request_started_us_ = now_us;
            }
            if (arming_step_ == ArmingStep::REQUEST_CLOSED_CONTROL) {
                closed_request_started_us_ = now_us;
            }
        }
        if (arming_step_ == ArmingStep::ENABLE_WATCHDOG && !awaiting_first_torque_tx_) {
            watchdog_enable_started_us_ = now_us;
            awaiting_first_torque_tx_ = true;
        }
        ++command_tracker_.attempts_accepted;
        ESP_LOGI("CONTROLLER", "Motor %u arming step %u accepted for TX", motor_.getNodeID(),
                 static_cast<unsigned>(arming_step_));
        enterArmingStep(wait_step, now_us);
        break;
    }
    case ArmingStep::WAIT_TIMEOUT_WRITE_TX:
    case ArmingStep::WAIT_TIMEOUT_READ_TX:
    case ArmingStep::WAIT_ZERO_TORQUE_TX:
    case ArmingStep::WAIT_FEED_TX:
    case ArmingStep::WAIT_ENABLE_TX:
    case ArmingStep::WAIT_ENABLED_READ_TX:
    case ArmingStep::WAIT_CLOSED_CONTROL_TX: {
        const CommandResult result = trackCommand(now_us);
        if (result == CommandResult::WAITING) return;
        if (result == CommandResult::TIMED_OUT) {
            enterFault(ESP_ERR_TIMEOUT, "Arming TX timed out", now_us);
            return;
        }
        if (result == CommandResult::FAILED || result == CommandResult::INACTIVE) {
            enterFault(ESP_FAIL, "Arming TX failed", now_us);
            return;
        }
        const bool retry = result == CommandResult::RETRY;
        ArmingStep next = arming_step_;
        switch (arming_step_) {
        case ArmingStep::WAIT_TIMEOUT_WRITE_TX:
            next = retry ? ArmingStep::WRITE_TIMEOUT : ArmingStep::REQUEST_TIMEOUT_READ; break;
        case ArmingStep::WAIT_TIMEOUT_READ_TX:
            next = retry ? ArmingStep::REQUEST_TIMEOUT_READ : ArmingStep::VERIFY_TIMEOUT; break;
        case ArmingStep::WAIT_ZERO_TORQUE_TX:
            next = retry ? ArmingStep::ISSUE_ZERO_TORQUE : ArmingStep::FEED_WATCHDOG; break;
        case ArmingStep::WAIT_FEED_TX:
            next = retry ? ArmingStep::FEED_WATCHDOG : ArmingStep::ENABLE_WATCHDOG; break;
        case ArmingStep::WAIT_ENABLE_TX:
            next = retry ? ArmingStep::ENABLE_WATCHDOG : ArmingStep::REQUEST_ENABLED_READ; break;
        case ArmingStep::WAIT_ENABLED_READ_TX:
            next = retry ? ArmingStep::REQUEST_ENABLED_READ : ArmingStep::VERIFY_ENABLED; break;
        case ArmingStep::WAIT_CLOSED_CONTROL_TX:
            next = retry ? ArmingStep::REQUEST_CLOSED_CONTROL : ArmingStep::CONFIRM_CLOSED_CONTROL; break;
        default: break;
        }
        enterArmingStep(next, now_us);
        break;
    }
    case ArmingStep::VERIFY_TIMEOUT:
        if (!motor_.getWatchdogTimeoutFeedback().status.receivedSince(watchdog_request_started_us_)) return;
        if (motor_.getWatchdogTimeout() != watchdog_timeout_seconds_) {
            enterFault(ESP_ERR_INVALID_STATE, "Watchdog timeout readback mismatch", now_us);
            return;
        }
        ESP_LOGI("CONTROLLER", "Motor %u watchdog timeout verified", motor_.getNodeID());
        enterArmingStep(ArmingStep::ISSUE_ZERO_TORQUE, now_us);
        break;
    case ArmingStep::VERIFY_ENABLED:
        if (!motor_.getWatchdogEnabledFeedback().status.receivedSince(watchdog_request_started_us_)) return;
        if (!motor_.getWatchdogEnabled()) {
            enterFault(ESP_ERR_INVALID_STATE, "Watchdog enable readback mismatch", now_us);
            return;
        }
        ESP_LOGI("CONTROLLER", "Motor %u watchdog enabled verified", motor_.getNodeID());
        enterArmingStep(ArmingStep::REQUEST_CLOSED_CONTROL, now_us);
        break;
    case ArmingStep::CONFIRM_CLOSED_CONTROL:
        if (motor_.getAxisState() != 8 || !motor_.hasHeartbeatSince(closed_request_started_us_)) return;
        armed_started_us_ = now_us;
        state_started_us_ = now_us;
        state_ = State::ARMED;
        // Keep the startup deadline active until the future ARMED handler confirms first torque TX.
        ESP_LOGI("CONTROLLER", "Motor %u closed-loop confirmed; arming complete", motor_.getNodeID());
        break;
    }
}
