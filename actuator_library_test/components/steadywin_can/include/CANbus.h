#pragma once
#include "esp_err.h"
#include "esp_twai.h"
#include "hal/gpio_types.h"
class SteadyWinActuator;

class CANbus {
    private:
        SteadyWinActuator* motors[64] = {};
        twai_node_handle_t node_handle = nullptr;
    
    public:
        bool register_motor(SteadyWinActuator& motor);
        esp_err_t begin(gpio_num_t TX_GPIO, gpio_num_t RX_GPIO, int BAUDRATE);
};