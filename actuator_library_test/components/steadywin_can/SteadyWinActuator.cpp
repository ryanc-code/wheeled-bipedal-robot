#include "SteadyWinActuator.h"
#include <stdint.h>
#include <cstring>
#include <cmath>
#include "esp_log.h"
#include "CANbus.h"
#include "esp_twai.h"

SteadyWinActuator::SteadyWinActuator(uint8_t nodeID_, CANbus& bus_) : nodeID(nodeID_), bus(bus_) {}

uint8_t SteadyWinActuator::getNodeID() const
{
    return nodeID;
}


int SteadyWinActuator::getHealth() const
{
    return health;
}
int SteadyWinActuator::getLastReportedHealth() const {
    return last_reported_health;
}
void SteadyWinActuator::setLastReportedHealth(int value) {
    last_reported_health = value;
}
float SteadyWinActuator::getRotorPosRev() const
{
    return rotor_position;
}
float SteadyWinActuator::getRotorVelRevPerSec() const
{
    return rotor_velocity;
}
float SteadyWinActuator::getMotorTemp() const
{
    return motor_temp;
}
float SteadyWinActuator::getFetTemp() const
{
    return fet_temp;
}

float SteadyWinActuator::getIqSetpointA() const
{
    return Iq_setpoint;
}

float SteadyWinActuator::getIqMeasuredA() const
{
    return Iq_measured;
}

float SteadyWinActuator::getWatchdogTimeout() const
{
    return watchdog_timeout.value;
}

bool SteadyWinActuator::getWatchdogEnabled() const
{
    return watchdog_enabled.value;
}
uint8_t SteadyWinActuator::getControlMode() const
{
    return control_mode.value;
}

uint8_t SteadyWinActuator::getInputMode() const
{
    return input_mode.value;
}



const SteadyWinActuator::FeedbackValue<float>& SteadyWinActuator::getWatchdogTimeoutFeedback() const
{
    return watchdog_timeout;
}

const SteadyWinActuator::FeedbackValue<bool>& SteadyWinActuator::getWatchdogEnabledFeedback() const
{
    return watchdog_enabled;
}

const SteadyWinActuator::FeedbackValue<uint8_t>& SteadyWinActuator::getControlModeFeedback() const
{
    return control_mode;
}

const SteadyWinActuator::FeedbackValue<uint8_t>& SteadyWinActuator::getInputModeFeedback() const
{
    return input_mode;
}

bool SteadyWinActuator::isHeartbeatFresh(uint64_t current_us) const
{
    return heartbeat.isFresh(current_us, timeout_us);
}

// Initial bench thresholds; validate against the configured feedback rates.
bool SteadyWinActuator::isEncoderFresh(uint64_t current_us) const
{
    return encoder.isFresh(current_us, 50000);
}

bool SteadyWinActuator::isTemperatureFresh(uint64_t current_us) const
{
    return temperature.isFresh(current_us, 500000);
}

bool SteadyWinActuator::isIqFresh(uint64_t current_us) const
{
    return iq.isFresh(current_us, 50000);
}


bool SteadyWinActuator::hasWatchdogTimeoutSince(uint64_t request_started_us) const
{
    return watchdog_timeout.status.receivedSince(request_started_us);
}

uint8_t SteadyWinActuator::getAxisState() const
{
    return axis_state;
}
void SteadyWinActuator::handle_frame(uint8_t command, const uint8_t *data, uint8_t length, uint64_t received_at_us)
{
    if (data == nullptr)
    {
        return;
    }
    if (length != 8)
    {
        ESP_LOGE("Actuator", "CAN payload not 8 bytes");
        return;
    }
    switch (command)
    {
    case 0x01:
    {
        axis_error =
            static_cast<uint32_t>(data[0]) |
            (static_cast<uint32_t>(data[1]) << 8) |
            (static_cast<uint32_t>(data[2]) << 16) |
            (static_cast<uint32_t>(data[3]) << 24);
        axis_state = data[4];
        heartbeat_flags = data[5];
        heartbeat_life = data[7];
        heartbeat.markReceived(received_at_us);
        break;
    }
    case 0x09:
    {
        // Pos, Temp and IQ blocks follow the same format.
        // First, store the data payload in temporary floats
        float position;
        float velocity;
        // use memcpy to preserve data
        std::memcpy(&position, data, sizeof(position));
        std::memcpy(&velocity, &data[4], sizeof(velocity));
        // guard against non-finite data
        if (!std::isfinite(position) || !std::isfinite(velocity))
        {
            return;
        }
        // store data in private members
        rotor_position = position;
        rotor_velocity = velocity;
        // from the FeedbackStatus struct, mark data as received with a timestamp
        encoder.markReceived(received_at_us);
        break;
    }
    case 0x15:
    {
        float motor_temp_;
        float fet_temp_;
        std::memcpy(&motor_temp_, data, sizeof(motor_temp_));
        std::memcpy(&fet_temp_, &data[4], sizeof(fet_temp_));
        if (!std::isfinite(motor_temp_) || !std::isfinite(fet_temp_))
        {
            return;
        }
        motor_temp = motor_temp_;
        fet_temp = fet_temp_;
        temperature.markReceived(received_at_us);
        break;
    }
    case 0x14:
    {
        float Iq_setpoint_;
        float Iq_measured_;
        std::memcpy(&Iq_setpoint_, data, sizeof(Iq_setpoint_));
        std::memcpy(&Iq_measured_, &data[4], sizeof(Iq_measured_));
        if (!std::isfinite(Iq_setpoint_) || !std::isfinite(Iq_measured_))
        {
            return;
        }
        Iq_measured = Iq_measured_;
        Iq_setpoint = Iq_setpoint_;
        iq.markReceived(received_at_us);
        break;
    }
    // TxSdo: motor-to-host parameter response (requests use RxSdo, 0x04).
    case 0x05:
    {
        // extract the endpoint, which represents a specific parameter type
        uint16_t endpoint_id = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
        switch (endpoint_id){
            // watchdog timeout
            case 153: {
                float watchdog_timeout_;
                std::memcpy(&watchdog_timeout_, &data[4], sizeof(watchdog_timeout_));
                if (!std::isfinite(watchdog_timeout_) || watchdog_timeout_ < 0.0f)
                {
                    return;
                }
                watchdog_timeout.update(watchdog_timeout_, received_at_us);
                break;
            }
            // watchdog enable
            case 154: {
                // Fibre bool occupies one byte; do not interpret the padding as a float.
                if (data[4] > 1) {
                    return;
                }
                watchdog_enabled.update(data[4] != 0, received_at_us);
                break;
            }
            // controlmode
            case 287:
            {
                // should return a uint8_t with the controlmode
                uint8_t control_mode_;
                std::memcpy(&control_mode_, &data[4], sizeof(control_mode_));
                
                if (!(control_mode_ <= 3 && control_mode_ >= 1) )
                {
                    return;
                }
                control_mode.update(control_mode_, received_at_us);
                break;
        }
            case 288:
            {
                // should return a uint8_t with the controlmode
                uint8_t input_mode_;
                std::memcpy(&input_mode_, &data[4], sizeof(input_mode_));
                if (!(input_mode_ == 0 || input_mode_ == 1 ||input_mode_ == 2 || input_mode_ == 3 || input_mode_ == 5 || input_mode_ == 6 || input_mode_ == 9))
                {
                    return;
                }
                input_mode.update(input_mode_, received_at_us);
                break;
            }
        }
        break;

    }
    default:
        break;
    }
}

// Checks if the heartbeat reported axis has an error, or if any of the flags are flagged
bool SteadyWinActuator::hasFault() const
{
    return axis_error != 0 ||
           (heartbeat_flags & 0x0F) != 0;
}

bool SteadyWinActuator::trajectoryDone() const
{
    return (heartbeat_flags & 0x80) != 0;
}
// Combines isHeartbeatFresh with the fault checking in the actual hearrbeat payload
bool SteadyWinActuator::isHealthy(uint64_t now_us) const
{
    return isHeartbeatFresh(now_us) && !hasFault();
}

esp_err_t SteadyWinActuator::requestIdle() const
{
    uint8_t payload[4] = {0x01, 0x00, 0x0, 0x00};
    uint32_t can_id = (uint32_t(nodeID) << 5) | 0x07;
    return bus.transmit(can_id, payload, sizeof(payload));
}
esp_err_t SteadyWinActuator::requestClosedControl() const
{
    uint8_t payload[4] = {0x08, 0x00, 0x0, 0x00};
    uint32_t can_id = (uint32_t(nodeID) << 5) | 0x07;
    return bus.transmit(can_id, payload, sizeof(payload));
}

esp_err_t SteadyWinActuator::setControlConfig(controlPreset p) const {
    controlmodeConfig config;
    // only allow valid control configs
    switch (p) {
        case controlPreset::TorquePassthrough:
            config = TorquePassthrough;
            break;
        case controlPreset::TorqueRamp:
            config = TorqueRamp;
            break;
        case controlPreset::PosTrajectory:
            config = PosTrajectory;
            break;
        default:
            return ESP_ERR_INVALID_ARG;
    }
    uint8_t payload[8] = {0x00};
    memcpy(&payload[0], &config.control_mode, sizeof(config.control_mode));
    memcpy(&payload[4], &config.input_mode, sizeof(config.input_mode));
    uint32_t  can_id = (uint32_t(nodeID) << 5) | 0x0B;
    return bus.transmit(can_id, payload, sizeof(payload));
}

esp_err_t SteadyWinActuator::setTorqueNm(float rotor_torque_nm) const {
    if (!std::isfinite(rotor_torque_nm)) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t payload[4] = {};
    std::memcpy(&payload, &rotor_torque_nm, sizeof(rotor_torque_nm));
    uint32_t can_id = (nodeID << 5) | 0x0E;
    return bus.transmit(can_id, payload, sizeof(payload));
    
}

esp_err_t SteadyWinActuator::setPosMotorTurns(float motor_turns) const {
    if (!std::isfinite(motor_turns)) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t payload[8] = {};
    std::memcpy(&payload, &motor_turns, sizeof(motor_turns));
     uint32_t can_id = (nodeID << 5) | 0x0C;
    return bus.transmit(can_id, payload, sizeof(payload));
}

esp_err_t SteadyWinActuator::requestParameter(uint16_t endpoint_id) const {
    uint8_t payload[8] = {
        0x00,                                      // Read opcode
        static_cast<uint8_t>(endpoint_id & 0xFF),   // Low byte
        static_cast<uint8_t>(endpoint_id >> 8),     // High byte
        0x00,                                      // Reserved
        0, 0, 0, 0                                 // Unused for read
    };
    uint32_t can_id = (static_cast<uint32_t>(nodeID) << 5) | 0x04;
    return bus.transmit(can_id, payload, sizeof(payload));
}
esp_err_t SteadyWinActuator::setFloatParameter(uint16_t endpoint_id, float input) const {
    if (!std::isfinite(input)) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t payload[8] = {
        0x01,
        static_cast<uint8_t>(endpoint_id & 0xFF),   // Low byte
        static_cast<uint8_t>(endpoint_id >> 8),     // High byte
        0x00,
        0, 0, 0, 0
    };
    // into the last 4 bytes of the payload
    memcpy(&payload[4], &input, sizeof(input));
    uint32_t can_id = (static_cast<uint32_t>(nodeID) << 5) | 0x04;
    return bus.transmit(can_id, payload, sizeof(payload));
}

esp_err_t SteadyWinActuator::setBoolParameter(uint16_t endpoint_id, bool input) const {
    uint8_t payload[8] = {
        0x01,
        static_cast<uint8_t>(endpoint_id & 0xFF),   // Low byte
        static_cast<uint8_t>(endpoint_id >> 8),     // High byte
        0x00,
        0, 0, 0, 0
    };
    // copy the boolean input into the payload buffer 
    payload[4] = input ? 1 : 0;
    uint32_t can_id = (static_cast<uint32_t>(nodeID) << 5) | 0x04;
    return bus.transmit(can_id, payload, sizeof(payload));
}

// this function sends a payload with the watchdog_feed() endpoint
esp_err_t SteadyWinActuator::feedWatchdog() const {
    int16_t endpoint_id = 500;
    // opcode 1, using endpoint 500 to feed
    uint8_t payload[8] = {
        0x01,
        static_cast<uint8_t>(endpoint_id & 0xFF),   // Low byte
        static_cast<uint8_t>(endpoint_id >> 8),  
        0x00,
        0, 0, 0, 0
    };
    uint32_t can_id = (static_cast<uint32_t>(nodeID) << 5) | 0x04;
    return bus.transmit(can_id, payload, sizeof(payload));
}

esp_err_t SteadyWinActuator::sendEStop() const {
    uint32_t can_id = (static_cast<uint32_t>(nodeID) << 5) | 0x02;
    return bus.transmit(can_id, nullptr, 0);
}
esp_err_t SteadyWinActuator::clearErrors() const {
    int16_t endpoint_id = 522;
    // opcode 1 (function command), using endpoint 522 to clear errors
    uint8_t payload[8] = {
        0x01,
        static_cast<uint8_t>(endpoint_id & 0xFF),   // Low byte
        static_cast<uint8_t>(endpoint_id >> 8),  
        0x00,
        0, 0, 0, 0
    };
    // send through SDO 
    uint32_t can_id = (static_cast<uint32_t>(nodeID) << 5) | 0x04;
    return bus.transmit(can_id, payload, sizeof(payload));
}
