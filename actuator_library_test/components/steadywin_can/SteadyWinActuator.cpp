#include "SteadyWinActuator.h"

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