#pragma once

#include <cstdint>
#include "esp_err.h"

class CANbus;
class SteadyWinActuator;

// Application-level sequencing. Construction does not send CAN commands.
// The existing bench loop remains in control until its steps are migrated here.
class MotorController {
public:
    enum class State {
        INITIALIZING,
        DISARMED,
        ARMING,
        ARMED,
        DISARMING,
        FAULT
    };

    MotorController(CANbus& bus, SteadyWinActuator& motor)
        : bus_(bus), motor_(motor) {}

    State getState() const { return state_; }
    esp_err_t getFaultReason() const { return fault_reason_; }
    // Call after bus.update(), from the sole owner of this bus's TX results.
    // Do not call alongside the existing bench state machine.
    void update(uint64_t now_us);

private:
    enum class CommandPolicy {
        CONFIGURATION, // Idle, control-state changes and parameter access.
        TIME_CRITICAL  // Torque commands and watchdog feeds.
    };

    struct CommandTracker {
        uint64_t started_us = 0;
        uint64_t timeout_us = 0;
        unsigned attempts_accepted = 0;
        unsigned max_retries = 0;
        bool active = false;

        // Call once for a new command, never when retrying that command.
        bool start(uint64_t now_us, CommandPolicy policy);
        bool expired(uint64_t now_us) const;
    };

    enum class CommandResult {
        INACTIVE,
        WAITING,
        RETRY,
        SUCCEEDED,
        FAILED,
        TIMED_OUT
    };

    // Only the active sequence calls this, after a transmit was accepted.
    CommandResult trackCommand(uint64_t now_us);

    enum class InitializeStep {
        REQUEST_IDLE,
        WAIT_IDLE_TX,
        CONFIRM_IDLE,
        DISABLE_WATCHDOG,
        WAIT_DISABLE_TX,
        REQUEST_WATCHDOG_READ,
        WAIT_READ_TX,
        VERIFY_WATCHDOG_DISABLED
    };

    enum class ArmingStep {
        WRITE_TIMEOUT,
        WAIT_TIMEOUT_WRITE_TX,
        REQUEST_TIMEOUT_READ,
        WAIT_TIMEOUT_READ_TX,
        VERIFY_TIMEOUT,
        ISSUE_ZERO_TORQUE,
        WAIT_ZERO_TORQUE_TX,
        FEED_WATCHDOG,
        WAIT_FEED_TX,
        ENABLE_WATCHDOG,
        WAIT_ENABLE_TX,
        REQUEST_ENABLED_READ,
        WAIT_ENABLED_READ_TX,
        VERIFY_ENABLED,
        REQUEST_CLOSED_CONTROL,
        WAIT_CLOSED_CONTROL_TX,
        CONFIRM_CLOSED_CONTROL
    };

    CANbus& bus_;
    SteadyWinActuator& motor_;
    CommandTracker command_tracker_{};

    // These members persist between future update() calls.
    State state_ = State::INITIALIZING;
    InitializeStep initialize_step_ = InitializeStep::REQUEST_IDLE;
    ArmingStep arming_step_ = ArmingStep::WRITE_TIMEOUT;
    uint64_t state_started_us_ = 0;
    uint64_t step_started_us_ = 0;
    bool started_ = false;
    uint64_t idle_request_started_us_ = 0;
    uint64_t watchdog_request_started_us_ = 0;
    uint64_t closed_request_started_us_ = 0;
    uint64_t watchdog_enable_started_us_ = 0;
    bool awaiting_first_torque_tx_ = false;
    uint64_t armed_started_us_ = 0;
    uint64_t last_torque_sent_us_ = 0;
    static constexpr float watchdog_timeout_seconds_ = 0.5f;
    static constexpr uint64_t watchdog_startup_budget_us_ = 250'000;
    esp_err_t fault_reason_ = ESP_OK;
    static constexpr uint64_t initialization_timeout_us_ = 2'000'000;
    // overloaded function that returns a set deadline for each step
    static uint64_t timeoutForStep(InitializeStep step);
    static uint64_t timeoutForStep(ArmingStep step);
    void enterInitializeStep(InitializeStep step, uint64_t now_us);
    void enterArmingStep(ArmingStep step, uint64_t now_us);
    void enterFault(esp_err_t reason, const char* message, uint64_t now_us);
    void updateInitializing(uint64_t now_us);
    void updateArming(uint64_t now_us);
    // Entry/reset will be called by the future explicit arm-request handler.
    void startArming(uint64_t now_us);
};
