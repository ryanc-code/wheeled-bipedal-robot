#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "esp_log.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

bool CANbus::register_motor(SteadyWinActuator& motor) {
    uint8_t motor_nodeID = motor.getNodeID();
    if (motor_nodeID>= 64){
        ESP_LOGE("CANbus", "Out of bounds NodeID");
        return false;
    }
    if (motors[motor_nodeID] != nullptr) {
        ESP_LOGE("CANbus", "NodeID already exists");
        return false;
    }
    motors[motor_nodeID] = &motor;
    return true;
}

esp_err_t CANbus::begin(gpio_num_t TX_GPIO, gpio_num_t RX_GPIO, int BAUDRATE) {
    if (node_handle != nullptr) {
        ESP_LOGE("CANbus", "Already configured");
        return ESP_ERR_INVALID_STATE;
    }
    twai_onchip_node_config_t node_config = {};
    node_config.io_cfg.tx = TX_GPIO;             // TWAI TX GPIO pin
    node_config.io_cfg.rx = RX_GPIO;             // TWAI RX GPIO pin
    node_config.bit_timing.bitrate = BAUDRATE;  // 500 kbps
    node_config.tx_queue_depth = 5;        // Transmit queue depth set to 5
    esp_err_t result = twai_new_node_onchip(&node_config, &node_handle);
    if (result != ESP_OK) {
        return result;
    }
    result = twai_node_enable(node_handle);
    if (result != ESP_OK) {
        clean_up_result = twai_node_delete(node_handle);
        if (clean_up_result == ESP_OK){
            node_handle = nullptr;
        } else {
            ESP_LOGE("CANbus", "Cleanup failed: %s",
                 esp_err_to_name(cleanup_result));
        }
        return result;
    }
    return ESP_OK;
}