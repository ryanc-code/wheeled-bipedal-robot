class SteadyWinActuator {
    private:
        const uint8_t nodeID;
    public:
        SteadyWinActuator(uint8_t nodeID_) : nodeID(nodeID_) {}

        uint8_t getNodeID() const {
            return nodeID;
        }
};

class CANbus {
    private:
        SteadyWinActuator* motors[64] = {};
    
    public: 

        bool register_motor(SteadyWinActuator& motor) {
            uint8_t motor_nodeID = motor.getNodeID();
            if (motor_nodeID>= 64){
                Serial.println("Out of bounds NodeID");
                return false;
            }
            if (motors[motor_nodeID] != nullptr) {
                Serial.println("NodeID already exists");
                return false;
            }
            motors[motor_nodeID] = &motor;
            return true;
        }
};

