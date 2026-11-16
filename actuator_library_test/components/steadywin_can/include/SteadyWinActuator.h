#pragma once

#include <stdint.h>

class SteadyWinActuator {
    private:
        const uint8_t nodeID;
    public:
        SteadyWinActuator(uint8_t nodeID_);

        uint8_t getNodeID() const;
};