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
        int health; // this is the actual health verified with heartbeat
        int last_reported_health = -1;
        FeedbackStatus heartbeat;
        FeedbackStatus encoder;
        FeedbackStatus temperature;
        FeedbackStatus iq;
    

    public:
        SteadyWinActuator(uint8_t nodeID_, CANbus& bus_);
        int getHealth() const;
        // These are peractuators functions that are used to monitor any changes in health
        int getLastReportedHealth() const;
        void setLastReportedHealth(int value);
        // Getter function for the actuator nodeID
        uint8_t getNodeID() const;
        float getRotorPosRev() const;
        float getRotorVelRevPerSec() const;
        float getMotorTemp() const;
        float getFetTemp() const;
        float getIqSetpointA() const;
        float getIqMeasuredA() const;
        float getWatchdogTimeout() const;
        bool getWatchdogEnabled() const;
        const FeedbackValue<float>& getWatchdogTimeoutFeedback() const;
        const FeedbackValue<bool>& getWatchdogEnabledFeedback() const;
        uint8_t getAxisState() const;
        esp_err_t requestIdle() const;
        esp_err_t requestClosedControl() const;
        esp_err_t setTorqueNm(float rotor_torque_nm) const;
        esp_err_t requestParameter(uint16_t endpoint_id) const;
        esp_err_t setFloatParameter(uint16_t endpoint_id, float input) const;
        esp_err_t setBoolParameter(uint16_t endpoint_id, bool input) const;
        bool isEncoderFresh(uint64_t current_us) const;
        bool isTemperatureFresh(uint64_t current_us) const;
        bool isIqFresh(uint64_t current_us) const;
        bool isHeartbeatFresh(uint64_t current_us) const;
        bool isWatchdogFresh(uint64_t current_us) const;
        bool hasWatchdogTimeoutSince(uint64_t request_started_us) const;
        void handle_frame(uint8_t command, const uint8_t* data, uint8_t length, uint64_t received_at_us);
        bool hasFault() const;
        bool isHealthy(uint64_t now_us) const;
        esp_err_t feedWatchdog() const;
};
