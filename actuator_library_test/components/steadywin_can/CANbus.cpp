#include "CANbus.h"
#include "SteadyWinActuator.h"
#include "esp_log.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include <cstring>
#include <cstddef>
// This function registers a motor in
bool CANbus::register_motor(SteadyWinActuator &motor)
{
    uint8_t motor_nodeID = motor.getNodeID();
    // Node ID can be up to 63
    if (motor_nodeID >= 64)
    {
        ESP_LOGE("CANbus", "Out of bounds NodeID");
        return false;
    }
    // Guard against rewriting an actuator object that has already registered it's nodeID
    if (motors[motor_nodeID] != nullptr)
    {
        ESP_LOGE("CANbus", "NodeID already exists");
        return false;
    }
    motors[motor_nodeID] = &motor;
    return true;
}

// The callback function, which runs when when the frame received event occurs
// It returns whether or not a higher priority task was woken; IT DOES NOT return whether or not the queue was successful
bool CANbus::twai_rx_cb(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx)
{
    // Because we passed in this in the register of the callback function, we can use static_cast to access the CANbus object
    CANbus *bus = static_cast<CANbus *>(user_ctx);
    ReceivedFrame frame = {};
    // This tells the function "twai_node_receive_from_isr" where to write the payload data
    twai_frame_t rx_frame = {};
    rx_frame.buffer = frame.data;
    rx_frame.buffer_len = sizeof(frame.data);
    // receive can frames from the ISR
    if (ESP_OK == twai_node_receive_from_isr(handle, &rx_frame))
    {
        // This writes the header into frame.header
        frame.header = rx_frame.header;
        BaseType_t task_woken = pdFALSE;
        BaseType_t queued = xQueueSendFromISR(bus->rx_queue, &frame, &task_woken);
        if (queued != pdPASS) {
            portENTER_CRITICAL_ISR(&bus->diagnostics_mux);
            bus->rx_queue_drops ++;
            portEXIT_CRITICAL_ISR(&bus->diagnostics_mux);
        }
        return task_woken == pdTRUE;
    }

    return false;
}

// Getter for the rx queue drops, returns a snapshot of the current number of drops
uint32_t CANbus::getRxQueueDrops()
{
    portENTER_CRITICAL(&diagnostics_mux);
    uint32_t snapshot = rx_queue_drops;
    portEXIT_CRITICAL(&diagnostics_mux);

    return snapshot;
}

// Getter for the tx busy rejectionsdrops, returns a snapshot of the current number of drops
uint32_t CANbus::getTxBusyRejections() const
{
    uint32_t snapshot = tx_busy_rejections;
    return snapshot;
}

// Getter for the tx failed completions , returns a snapshot of the current number of drops
uint32_t CANbus::getTxFailedCompletions() const
{
    uint32_t snapshot = tx_failed_completions;
    return snapshot;
}

// Initilize the CAN bus node(driver/twai.h)
esp_err_t CANbus::begin(gpio_num_t TX_GPIO, gpio_num_t RX_GPIO, int BAUDRATE)
{
    // Guard against reconfiguring the node handle
    if (node_handle != nullptr)
    {
        ESP_LOGE("CANbus", "Already configured");
        return ESP_ERR_INVALID_STATE;
    }
    // 32 refers to the length of the queue, ReceivedFrame is the struct type that frames are stored as
    rx_queue = xQueueCreate(32, sizeof(ReceivedFrame));
    // This functions as a live transmit status tracker, that the on_tx_done interrupt can update
    if (rx_queue == nullptr)
    {
        return ESP_ERR_NO_MEM;
    }
    transmit_status = xQueueCreate(1, sizeof(bool));
    if (transmit_status == nullptr)
    {
        vQueueDelete(rx_queue);
        rx_queue = nullptr;
        return ESP_ERR_NO_MEM;
    }
    transmit_error = xQueueCreate(8, sizeof(twai_error_flags_t));
    if (transmit_error == nullptr)
    {
        vQueueDelete(rx_queue);
        vQueueDelete(transmit_status);
        rx_queue = nullptr;
        transmit_status = nullptr;
        return ESP_ERR_NO_MEM;
    }
    twai_onchip_node_config_t node_config = {};
    node_config.io_cfg.tx = TX_GPIO;               // TWAI TX GPIO pin
    node_config.io_cfg.rx = RX_GPIO;               // TWAI RX GPIO pin
    node_config.bit_timing.bitrate = BAUDRATE;     // 500 kbps
    node_config.tx_queue_depth = 5;                // Transmit queue depth set to 5
    node_config.timestamp_resolution_hz = 1000000; // Enables timestamp of message arrival
    esp_err_t result = twai_new_node_onchip(&node_config, &node_handle);
    // Clean up the rx queue 
    if (result != ESP_OK)
    {
        vQueueDelete(rx_queue);
        vQueueDelete(transmit_status);
        vQueueDelete(transmit_error);
        rx_queue = nullptr;
        transmit_status = nullptr;
        transmit_error = nullptr;
        return result;
    }
    // Initializes the callback events in the twai_node
    twai_event_callbacks_t user_callback = {};
    // Register the callbacks I wrote
    user_callback.on_rx_done = twai_rx_cb;
    user_callback.on_tx_done = twai_tx_cb;
    user_callback.on_error = twai_error_cb;
    esp_err_t register_result = twai_node_register_event_callbacks(node_handle, &user_callback, this);
    if (register_result != ESP_OK)
    {
        ESP_LOGE("CANbus", "Callback register failed: %s",
                 esp_err_to_name(register_result));
        vQueueDelete(rx_queue);
        vQueueDelete(transmit_status);
        vQueueDelete(transmit_error);
        rx_queue = nullptr;
        transmit_status = nullptr;
        transmit_error = nullptr;
        // Clean up the node incase something goes wrong
        esp_err_t cleanup_result = twai_node_delete(node_handle);
        if (cleanup_result == ESP_OK)
        {
            node_handle = nullptr;
        }
        else
        {
            ESP_LOGE("CANbus", "Cleanup failed: %s",
                     esp_err_to_name(cleanup_result));
        }
        // Register the result of trying to register the event callback function
        return register_result;
    }
    // Enable the twai node
    result = twai_node_enable(node_handle);
    if (result != ESP_OK)
    {
        vQueueDelete(rx_queue);
        vQueueDelete(transmit_status);
        vQueueDelete(transmit_error);
        rx_queue = nullptr;
        transmit_status = nullptr;
        transmit_error = nullptr;
        // Clean up the node incase something goes wrong
        esp_err_t cleanup_result = twai_node_delete(node_handle);
        if (cleanup_result == ESP_OK)
        {
            // Reset node_handle
            node_handle = nullptr;
        }
        else
        {
            // Log the result of deleting the twai_node
            ESP_LOGE("CANbus", "Cleanup failed: %s",
                     esp_err_to_name(cleanup_result));
        }
        return result;
    }
    return ESP_OK;
}

// decodes the node id and command bits, then checkms if the motor exists and calls the motors own handle_frame function
void CANbus::route_frame(const ReceivedFrame &frame)
{
    // rejects extended id, remote. and payloads greater than 8
    if ((frame.header.ide == true) || (frame.header.rtr == true) || (frame.header.dlc > 8))
    {
        ESP_LOGI("CANbus", "Invalid CAN frame detected");
        return;
    }
    // Check that the full identifier exists
    if (frame.header.id > 0x7FF)
    {
        ESP_LOGI("CANbus", "Invalid NodeID detected");
        return;
    }
    // Decode the node id and command bits, based on GDS68 documentation
    uint8_t node_id = frame.header.id >> 5;
    uint8_t command = frame.header.id & 0x1F;

    // check if motor exists
    SteadyWinActuator *motor = motors[node_id];
    if (motor == nullptr)
    {
        ESP_LOGE("CANbus", "Actuator not initialized");
        return;
    }
    // Directly hands off the frame to the motor for processing and decoding
    motor->handle_frame(command, frame.data, static_cast<uint8_t>(frame.header.dlc), static_cast<uint64_t>(frame.header.timestamp));
    ESP_LOGD("CANbus", "Node: %u Command: 0x%02X",
             static_cast<unsigned>(node_id),
             static_cast<unsigned>(command));
}
// Update function for processing the saved can frames
void CANbus::update()
{
    if (rx_queue == nullptr || transmit_status == nullptr || transmit_error == nullptr) {
        return;
    }
    bool is_transmitted;
    // Only if anything has been transmitted to the transmit status, run the check for what it is
    if (xQueueReceive(transmit_status, &is_transmitted, 0) == pdTRUE){
        // if transmit is succes, and then that means the state should be set to successful,
        // then that means the slot has become available, so when takeTxResult consumes the result it should be set back to available
        if (is_transmitted == true && tx_state == TxState::Pending) {
            tx_state = TxState::Succeeded;
        }
        if (is_transmitted == false && tx_state == TxState::Pending) {
            // if the transmit result failed, and the tx_state was in pending, then that means the overall transmission failed
            tx_state = TxState::Failed;
            ESP_LOGE("CANbus", "Transmit failed: ID=0x%03" PRIX32 " node=%u command=0x%02X",
                     persistent_frame.header.id,
                     static_cast<unsigned>(persistent_frame.header.id >> 5),
                     static_cast<unsigned>(persistent_frame.header.id & 0x1F));
            // increase the counter for failed transmits
            tx_failed_completions++;
        }
    }

    // Error events are independent of TX completion, and may also concern RX.
    // Bound the work so a noisy bus cannot keep update() here indefinitely.
    twai_error_flags_t flags = {};
    for (int i = 0; i < 8 && xQueueReceive(transmit_error, &flags, 0) == pdTRUE; ++i) {
        ESP_LOGW("CANbus", "TWAI error: flags=0x%08" PRIX32
                 " arbitration_lost=%u bit=%u form=%u stuff=%u ack_missing=%u",
                 flags.val, static_cast<unsigned>(flags.arb_lost),
                 static_cast<unsigned>(flags.bit_err), static_cast<unsigned>(flags.form_err),
                 static_cast<unsigned>(flags.stuff_err), static_cast<unsigned>(flags.ack_err));
    }
    portENTER_CRITICAL(&diagnostics_mux);
    uint32_t dropped_errors = error_queue_drops;
    uint32_t dropped_completions = completion_queue_drops;
    error_queue_drops = 0;
    completion_queue_drops = 0;
    portEXIT_CRITICAL(&diagnostics_mux);
    if (dropped_errors != 0 || dropped_completions != 0) {
        ESP_LOGE("CANbus", "Queue overflow: lost error events=%" PRIu32
                 " lost TX completions=%" PRIu32, dropped_errors, dropped_completions);
        // Never release a pending payload based only on a lost notification.
    }

    ReceivedFrame frame = {};
    int i = 0;
    // Process only up to 32 frames at a time (i <32 condition is placed before xQueueReceive())
    while (i < 32 && xQueueReceive(rx_queue, &frame, 0) == pdTRUE)
    {
        i++;
        uint32_t dlc = frame.header.dlc;
        uint32_t id = frame.header.id;
        ESP_LOGD("CANbus", "ID: 0x%03" PRIX32 " DLC: %" PRIu32, id, dlc);
        route_frame(frame);
    }
    return;
}

//this method exposes the cb result from twai_tx_cb to an application {
bool CANbus::takeTxResult(bool &success) {
    // if the txstate is currently available or pending, then there is no result to take, so the function returns false
    if (tx_state != TxState::Succeeded && tx_state != TxState::Failed) {
        return false;
    }
    // only if there actually a result to take, then take the result into success
    if (tx_state == TxState::Succeeded){
        success = true;
    }
    else {
        success = false;
    }
    // if the result has been consumed, reset the state to available (ready for the next frame)
    // so this function should be called AFTER update has updated the tx_state with any new data from the twai_tx_cb
    tx_state = TxState::Available;
    return true; // the function successfully consumed new data

}


// Transmit function, that takes the generated can id and payload from the actuator object, 
// Marks the payload slot as full and calls twai_node_transmit
// ERROR RETURN MEANINGS:
// Result	Meaning
// ESP_OK	Accepted for transmission—not confirmed executed
// STEADYWIN_ERR_TX_SLOT_BUSY	Our persistent slot is occupied
// ESP_ERR_INVALID_ARG	Null payload, invalid ID, or driver argument error
// ESP_ERR_INVALID_SIZE	Payload length outside our supported range
// ESP_ERR_INVALID_STATE	Bus not initialized, or driver state prevents submission
// ESP_ERR_NOT_SUPPORTED	Driver rejects transmission in its configured mode
// ESP_ERR_TIMEOUT	Driver queue-space wait expired
esp_err_t CANbus::transmit(uint32_t can_id, const uint8_t* payload, size_t size)
{
    if (node_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (payload == nullptr && size != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    // Guards against a transmit while a command still hasn't been sent
    if (tx_state != TxState::Available)
    {   
        //increase the tx_busy counter
        tx_busy_rejections++;
        return STEADYWIN_ERR_TX_SLOT_BUSY;
    }
    if (size > 8) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (can_id > 0x7FF) {
        return ESP_ERR_INVALID_ARG;
    }
    // memcpy only if size isn't equal to zero. if it is equal to zero, the driver doesn't read the payload anyways
    if (size != 0) {
        std::memcpy(persistent_payload, payload, size);
    }
    // fills the buffer with the pointer to the persistent payload
    persistent_frame.buffer = persistent_payload;
    persistent_frame.buffer_len = size;
    persistent_frame.header.id = can_id;
    // fills the persistent twai frame with the format and id
    persistent_frame.header.ide = false;
    persistent_frame.header.rtr = false;
    persistent_frame.header.dlc = size;
    ESP_LOG_BUFFER_HEX("TX", persistent_frame.buffer, sizeof(persistent_frame.buffer));
    tx_state = TxState::Pending;
    esp_err_t result = twai_node_transmit(node_handle, &persistent_frame, 0);
    if (result != ESP_OK) {
        // reset slot availability if transmit is not accepted
        tx_state = TxState::Available;
    }
    return result;
}

bool CANbus::twai_tx_cb(twai_node_handle_t handle, const twai_tx_done_event_data_t *edata, void *user_ctx) {
    // Because we passed in this in the register of the callback function, we can use static_cast to access the CANbus object
    CANbus *bus = static_cast<CANbus *>(user_ctx);
    BaseType_t task_woken = pdFALSE;
    bool success = edata->is_tx_success;
    // send the transmit status, NOT THE SLOT AVAILABILITY
    BaseType_t result = xQueueSendFromISR(bus->transmit_status, &success, &task_woken);
    if (result != pdPASS) {
        portENTER_CRITICAL_ISR(&bus->diagnostics_mux);
        bus->completion_queue_drops++;
        portEXIT_CRITICAL_ISR(&bus->diagnostics_mux);
    }
    return task_woken == pdTRUE;
}
bool CANbus::twai_error_cb(twai_node_handle_t handle, const twai_error_event_data_t* edata, void* user_ctx){
    CANbus *bus = static_cast<CANbus *>(user_ctx);
    BaseType_t task_woken = pdFALSE;
    twai_error_flags_t err = edata->err_flags;
    // Copy the error flags; logging happens later in update(), outside the ISR.
    BaseType_t result = xQueueSendFromISR(bus->transmit_error, &err, &task_woken);
    if (result != pdPASS) {
        portENTER_CRITICAL_ISR(&bus->diagnostics_mux);
        bus->error_queue_drops++;
        portEXIT_CRITICAL_ISR(&bus->diagnostics_mux);
    }
    return task_woken == pdTRUE;
}
