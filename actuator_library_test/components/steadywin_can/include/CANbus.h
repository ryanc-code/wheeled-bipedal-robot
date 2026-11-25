#pragma once
#include "esp_err.h"
#include "esp_twai.h"
#include "hal/gpio_types.h"
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <cstddef>

// Library-specific error range; keep distinct from ESP-IDF error codes.
constexpr esp_err_t STEADYWIN_ERR_TX_SLOT_BUSY = 0x20001;

class SteadyWinActuator;

class CANbus {
    private:
        // This array stores pointers to all the actuator instances, the index = the node id
        SteadyWinActuator* motors[64] = {};
        // This is the node handle for starting the can bus
        twai_node_handle_t node_handle = nullptr;
        // This is for the callback function(the interrupt function that gets frames)
        static bool twai_rx_cb(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx);
        static bool twai_tx_cb(twai_node_handle_t handle, const twai_tx_done_event_data_t *edata, void *user_ctx);
        // This is the struct format for saved frames
        struct ReceivedFrame {
            twai_frame_header_t header;
            uint8_t data[8];
        };
    
        // persistent payload slot for CAN frame data
        twai_frame_t persistent_frame = {};
        bool persistent_frame_filled = false;
        uint8_t persistent_payload[8] = {};
        // This is the queue handle
        QueueHandle_t rx_queue = nullptr;
        QueueHandle_t transmit_status = nullptr;
        void route_frame(const ReceivedFrame& frame);

        // this is what allows us to have an interrupt safe function
        portMUX_TYPE diagnostics_mux = portMUX_INITIALIZER_UNLOCKED;
        uint32_t rx_queue_drops = 0;
        uint32_t tx_busy_rejections = 0;
        uint32_t tx_failed_completions = 0;
    public:
        bool register_motor(SteadyWinActuator& motor);
        esp_err_t begin(gpio_num_t TX_GPIO, gpio_num_t RX_GPIO, int BAUDRATE);
        void update();
        esp_err_t transmit(uint32_t can_id, const uint8_t* payload, size_t size);
        uint32_t getRxQueueDrops() const;
        uint32_t getTxBusyRejections() const;
        uint32_t getTxFailedCompletions() const;
};