#include "components/i2c_target_node.hpp"

namespace {
constexpr char tag[] = "TREKKING_I2C";
constexpr unsigned rx_queue_depth = 8;
constexpr unsigned rx_buffer_size = 64;
constexpr unsigned tx_buffer_size = 32;
constexpr unsigned task_stack_size = 4096;
}

I2cTargetNode::I2cTargetNode(gpio_num_t sda, gpio_num_t scl) : sda_(sda), scl_(scl) {}

esp_err_t I2cTargetNode::start(BaseType_t core) {
    const BaseType_t created = xTaskCreatePinnedToCore(&I2cTargetNode::task_entry, "trekking_i2c",
                                                      task_stack_size, this, configMAX_PRIORITIES - 2,
                                                      nullptr, core);
    return created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t I2cTargetNode::init() {
    queue_ = xQueueCreate(rx_queue_depth, sizeof(RxFrame));
    if (queue_ == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    i2c_slave_config_t config{};
    config.i2c_port = I2C_NUM_0;
    config.clk_source = I2C_CLK_SRC_DEFAULT;
    config.sda_io_num = sda_;
    config.scl_io_num = scl_;
    config.slave_addr = trekking_i2c::address;
    config.addr_bit_len = I2C_ADDR_BIT_LEN_7;
    config.send_buf_depth = tx_buffer_size;
    config.receive_buf_depth = rx_buffer_size;
    config.flags.enable_internal_pullup = false;

    esp_err_t result = i2c_new_slave_device(&config, &device_);
    if (result == ESP_OK) {
        i2c_slave_event_callbacks_t callbacks{};
        callbacks.on_receive = &I2cTargetNode::on_receive;
        result = i2c_slave_register_event_callbacks(device_, &callbacks, this);
    }
    if (result != ESP_OK) {
        if (device_ != nullptr) {
            i2c_del_slave_device(device_);
            device_ = nullptr;
        }
        vQueueDelete(queue_);
        queue_ = nullptr;
    }
    return result;
}

bool IRAM_ATTR I2cTargetNode::on_receive(i2c_slave_dev_handle_t,
                                       const i2c_slave_rx_done_event_data_t* event, void* context) {
    auto* node = static_cast<I2cTargetNode*>(context);
    RxFrame frame{};
    if (event->length == 0 || event->length > sizeof(frame.data)) {
        return false;
    }
    frame.timestamp_us = esp_timer_get_time();
    frame.length = static_cast<uint8_t>(event->length);
    std::memcpy(frame.data, event->buffer, frame.length);
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(node->queue_, &frame, &woken);
    return woken == pdTRUE;
}

void I2cTargetNode::task_entry(void* context) {
    auto* node = static_cast<I2cTargetNode*>(context);
    // A interrupção do periférico é alocada no núcleo que inicializa o driver.
    ESP_ERROR_CHECK(node->init());
    ESP_LOGI(tag, "Core %d | alvo 0x%02x pronto", static_cast<int>(xPortGetCoreID()),
             static_cast<unsigned>(trekking_i2c::address));
    node->receive_loop();
}

void I2cTargetNode::receive_loop() {
    using namespace trekking_i2c;
    RxFrame frame{};
    while (true) {
        if (xQueueReceive(queue_, &frame, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (frame.length == 1 && frame.data[0] == status_register) {
            send_status();
            continue;
        }
        if (frame.data[0] != command_register) {
            continue;
        }
        CommandPacket candidate{};
        const DecodeResult result = decode_command(frame.data, frame.length, candidate);
        taskENTER_CRITICAL(&lock_);
        if (result == DecodeResult::crc_error) {
            crc_error_ = true;
        } else if (result == DecodeResult::valid) {
            crc_error_ = false;
            if (!stop_requested_) {
                command_ = candidate;
                command_timestamp_us_ = frame.timestamp_us;
                command_pending_ = true;
                stop_requested_ = candidate.mode == DriveMode::stop_estop;
            }
        }
        taskEXIT_CRITICAL(&lock_);
    }
}

void I2cTargetNode::send_status() {
    taskENTER_CRITICAL(&lock_);
    const StatusSnapshot snapshot = status_;
    const bool crc_error = crc_error_;
    taskEXIT_CRITICAL(&lock_);

    const uint16_t flags = snapshot.flags | trekking_i2c::three_axis_command
                          | (crc_error ? trekking_i2c::crc_error_last_rx : 0);
    const auto status = trekking_i2c::encode_status(snapshot.sequence, flags, snapshot.left_ticks,
                                                     snapshot.right_ticks);
    uint32_t written = 0;
    const esp_err_t result = i2c_slave_write(device_, reinterpret_cast<const uint8_t*>(&status),
                                              sizeof(status), &written, 0);
    if (result != ESP_OK || written != sizeof(status)) {
        ESP_LOGW(tag, "Resposta I2C incompleta: %u de %u bytes", static_cast<unsigned>(written),
                 static_cast<unsigned>(sizeof(status)));
    }
}

void I2cTargetNode::update_status(int32_t left_ticks, int32_t right_ticks, uint16_t flags) {
    taskENTER_CRITICAL(&lock_);
    ++status_.sequence;
    status_.flags = flags;
    status_.left_ticks = left_ticks;
    status_.right_ticks = right_ticks;
    taskEXIT_CRITICAL(&lock_);
}

bool I2cTargetNode::take_command(trekking_i2c::CommandPacket& command, int64_t& timestamp_us) {
    taskENTER_CRITICAL(&lock_);
    const bool pending = command_pending_;
    if (pending) {
        command = command_;
        timestamp_us = command_timestamp_us_;
        command_pending_ = false;
    }
    taskEXIT_CRITICAL(&lock_);
    return pending;
}
