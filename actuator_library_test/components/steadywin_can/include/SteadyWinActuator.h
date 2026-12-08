#pragma once

#include <stdint.h>
#include <esp_err.h>
class CANbus;


class SteadyWinActuator {
    public:
        struct FeedbackStatus {
            bool received = false;
            uint64_t last_received_us = 0;
            bool isFresh(uint64_t current_us, uint64_t timeout_us) const {
                // reject when the frame hasn't been received or impossible circumstances
                if (!received || current_us < last_received_us) {
                    return false;
                }
                // timeout_us is a private member
                return (current_us - last_received_us) <= timeout_us;
            }
            bool receivedSince(uint64_t request_started_us) const {
                return received && last_received_us >= request_started_us;
            }
            void markReceived(uint64_t received_at_us){
                received = true;
                last_received_us = received_at_us;
            }
        };
        // A decoded value and the status of its last valid response.
        template<typename T>
        struct FeedbackValue {
            T value{};
            FeedbackStatus status;
            void update(T new_value, uint64_t received_at_us) {
                value = new_value;
                status.markReceived(received_at_us);
            }
        };

    private:
        const uint8_t nodeID;
        CANbus& bus;
        uint32_t axis_error = 0;
        uint8_t axis_state = 0;
        uint8_t heartbeat_flags = 0;
        uint8_t heartbeat_life = 0;
        uint64_t timeout_us = 300000; // 300 ms
        float rotor_position = 0.0f; // In revolutions
        float rotor_velocity = 0.0f; // In rev/s
        float motor_temp = 0.0f; // deg C
        float fet_temp = 0.0f; // deg C
        float Iq_setpoint = 0.0f; // the target current (amps) the driver is trying to achieve
        float Iq_measured = 0.0f;
        
        FeedbackValue<float> watchdog_timeout;
        FeedbackValue<bool> watchdog_enabled;
        FeedbackValue<uint8_t> control_mode;
        FeedbackValue<uint8_t> input_mode;
        

        int health = 0; // this is the actual health verified with heartbeat
        int last_reported_health = -1;
        FeedbackStatus heartbeat;
        FeedbackStatus encoder;
        FeedbackStatus temperature;
        FeedbackStatus iq;
        // enum class WatchdogSetting {
        //     TIMEOUT, // watchdog timeout setting
        //     ENABLED, // watchdog enable setting
        // };
        // struct ControllerContext {
        //     uint64_t state_started_us; // Outer-state deadline timing
        //     uint64_t step_started_us; // Individual-step deadline timing
        //     WatchdogSetting watchdog_setting; // Timeout or enabled parameter currently being processed
        //     bool watchdog_requested_enabled; // True when arming, false when init/disarm
        //     uint64_t watchdog_request_started_us; 
        //     uint64_t watchdog_enable_started_us; // start of overall enable to first torque deadline
        //     uint64_t awaiting_first_torque_tx; // awaiting_first_torque_tx
        //     uint64_t last_torque_sent_us; // pacing for the command streem, reset for each arming cycle
        //     uint64_t armed_started_us; // torque test duration timing
        //     bool heartbeat_seen; // initial heartbeat tracking
        //     uint64_t heartbeat_start; // initial heartbeat tracking
        //     esp_err_t fault_reason; // why the controller entered fault state
        // };
        // enum class ControllerState {
        //     INITIALIZING, // Establish communication, confirm idle, issue zero torque, enter closed loop to get encoder reading, then enter idle again, disable and verify watchdog setting
        //     DISARMED, // accept target setting (torque or position mode) and wait for arm
        //     ARMING,// prepare safe commands, enable wachdog, enter closed-loop
        //     ARMED, // apply bounded targets to actuator, maintaing command timing and monitor health
        //     DISARMING, // send zero torque, confirm idle, then disable and verify watchdog
        //     FAULT // Stop normal commands, consume pending tx completion and require explicit recovery
        // }

        // // arming sequence tracker
        // enum class IntializeStep {
        //     // Establish communication, confirm idle, issue zero torque, enter closed loop to get encoder reading, then enter idle again, disable and verify watchdog setting
        //     REQUEST_IDLE,
        //     WAIT_IDLE_TX,
        //     CONFIRM_IDLE,
        // };
        // enum class ArmingStep {
        //     ISSUE_WATCHDOG,
        //     WAIT_WATCHDOG_WRITE_TX,
        //     REQUEST_WATCHDOG,
        //     WAIT_WATCHDOG_REQUEST_TX,
        //     READ_WATCHDOG,
        //     ISSUE_ZERO_TORQUE,
        //     CONFIRM_ZERO_TORQUE_COMMAND
        //     REQUEST_CLOSED_CONTROL,
        //     WAIT_CLOSED_CONTROL_TX,
        //     CONFIRM_CLOSED_CONTROL
        // };

        
        // use controlmodeConfig config = validControlConfig::TorqueRamp;
        // namespace validControlConfig {
        //  
        // };
        
        struct controlmodeConfig {
            uint32_t control_mode;
            uint32_t input_mode;
        };


        // approach torque set point at torque ramp rate (set in odrivetool)
        static constexpr controlmodeConfig TorqueRamp {1, 6};
        // directly set Iq setpoint
        static constexpr controlmodeConfig TorquePassthrough {1, 1};
        // ramp toward position, vel limit set in odrivetool
        static constexpr controlmodeConfig PosTrajectory {3, 5};

    public:
        enum class controlPreset {
            TorqueRamp,
            TorquePassthrough,
            PosTrajectory
        };
        

        

        SteadyWinActuator(uint8_t nodeID_, CANbus& bus_);
        int getHealth() const;
        // These are peractuators functions that are used to monitor any changes in health
        int getLastReportedHealth() const;
        void setLastReportedHealth(int value);
        // Getter function for the actuator nodeID
        uint8_t getNodeID() const;
        // Getters for telemetry
        float getRotorPosRev() const;
        float getRotorVelRevPerSec() const;
        float getMotorTemp() const;
        float getFetTemp() const;
        float getIqSetpointA() const;
        float getIqMeasuredA() const;
        // SDO getters
        float getWatchdogTimeout() const;
        bool getWatchdogEnabled() const;
        uint8_t getControlMode() const;
        uint8_t getInputMode() const;
        // container containing the timestamp of arrival and the last received value
        const FeedbackValue<float>& getWatchdogTimeoutFeedback() const;
        const FeedbackValue<bool>& getWatchdogEnabledFeedback() const;
        const FeedbackValue<uint8_t>& getControlModeFeedback() const;
        const FeedbackValue<uint8_t>& getInputModeFeedback() const;

        // getter for the current axis state
        uint8_t getAxisState() const;
        // getter for trajectory done payload for PositionTrajectory commands
        bool trajectoryDone() const;

        // send functions for axis state
        esp_err_t requestIdle() const;
        esp_err_t requestClosedControl() const;

        // send function for control and input mode
        esp_err_t setControlConfig(controlPreset p) const;

        // send function for torque control and motor position
        esp_err_t setTorqueNm(float rotor_torque_nm) const;
        // specifically, setPosMotorTurns sends with trapezoidal setting
        esp_err_t setPosMotorTurns(float motor_turns) const;
        // request SDO parameter 
        esp_err_t requestParameter(uint16_t endpoint_id) const;
        // setter for SDO parameters
        esp_err_t setFloatParameter(uint16_t endpoint_id, float input) const;
        esp_err_t setBoolParameter(uint16_t endpoint_id, bool input) const;

        esp_err_t sendEStop() const;
        esp_err_t clearErrors() const;

        bool isEncoderFresh(uint64_t current_us) const;
        bool isTemperatureFresh(uint64_t current_us) const;
        bool isIqFresh(uint64_t current_us) const;
        bool isHeartbeatFresh(uint64_t current_us) const;
        bool hasHeartbeatSince(uint64_t request_started_us) const {
            return heartbeat.receivedSince(request_started_us);
        }
        bool hasIqSince(uint64_t request_started_us) const {
            return iq.receivedSince(request_started_us);
        }
        bool hasWatchdogTimeoutSince(uint64_t request_started_us) const;
        void handle_frame(uint8_t command, const uint8_t* data, uint8_t length, uint64_t received_at_us);
        bool hasFault() const;
        bool isHealthy(uint64_t now_us) const;
        esp_err_t feedWatchdog() const;
};
