#include "SteadyWinActuator.h"
#include <stdint.h>

SteadyWinActuator::SteadyWinActuator(uint8_t nodeID_) : nodeID(nodeID_) {}

uint8_t SteadyWinActuator::getNodeID() const {
    return nodeID;
}
void SteadyWinActuator::handle_frame(uint8_t command, const uint8_t* data, uint8_t length, uint64_t received_at_us) {
    if (data == nullptr) {
        return;
    }
    switch (command) {
        case 0x01: {
            if (length != 8) {
                return;
            }
            axis_error =
                static_cast<uint32_t>(data[0]) |
                (static_cast<uint32_t>(data[1]) << 8) |
                (static_cast<uint32_t>(data[2]) << 16) |
                (static_cast<uint32_t>(data[3]) << 24);
            axis_state = data[4];
            heartbeat_flags = data[5];
            heartbeat_life = data[7];
            heartbeat_received = true;
            last_heartbeat_us = received_at_us;
            break;
        }
        default:
            break;
    }
    
}
// Checks to see if the heartbeat is fresh
bool SteadyWinActuator::isHeartbeatFresh(uint64_t current_us) const {
    // reject when the hearbeat hasn't been received or impossible circumstances
    if (!heartbeat_received || current_us < last_heartbeat_us) {
        return false;
    }
    // timeout_us is a private member
    return (current_us - last_heartbeat_us) <= timeout_us;
}

// Checks if the heartbeat reported axis has an error, or if any of the flags are flagged
bool SteadyWinActuator::hasFault() const
{
    return axis_error != 0 ||
           (heartbeat_flags & 0x0F) != 0;
}
// Combines isHeartbeatFresh with the fault checking in the actual hearrbeat payload
bool SteadyWinActuator::isHealthy(uint64_t now_us) const
{
    return isHeartbeatFresh(now_us) && !hasFault();
}