#include "SteadyWinActuator.h"

SteadyWinActuator::SteadyWinActuator(uint8_t nodeID_) : nodeID(nodeID_) {}

uint8_t SteadyWinActuator::getNodeID() const {
    return nodeID;
}