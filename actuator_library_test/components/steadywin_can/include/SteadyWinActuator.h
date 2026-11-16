#pragma once

#include <stdint.h>


class SteadyWinActuator {
    private:
        const uint8_t nodeID;
        uint32_t axis_error = 0;
        uint8_t axis_state = 0;
        uint8_t heartbeat_flags = 0;
        uint8_t heartbeat_life = 0;
        bool heartbeat_received = false;
        uint64_t last_heartbeat_us = 0;
    public:
        SteadyWinActuator(uint8_t nodeID_);
        // Getter function for the actuator nodeID
        uint8_t getNodeID() const;

        void handle_frame(uint8_t command, const uint8_t* data, uint8_t length, uint64_t received_at_us);
};