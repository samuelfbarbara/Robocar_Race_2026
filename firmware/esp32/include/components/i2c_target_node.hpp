#pragma once

#include "define.hpp"
#include "i2c_general.hpp"

class I2cTargetNode {
public:
    I2cTargetNode(gpio_num_t sda, gpio_num_t scl);
    esp_err_t start(BaseType_t core);

    void update_status(int32_t left_ticks, int32_t right_ticks, uint16_t flags);
    bool take_command(trekking_i2c::CommandPacket& command, int64_t& timestamp_us);

private:
    struct RxFrame {
        int64_t timestamp_us;
        uint8_t length;
        uint8_t data[sizeof(trekking_i2c::CommandPacket)];
    };

    struct StatusSnapshot {
        uint8_t sequence = 0;
        uint16_t flags = 0;
        int32_t left_ticks = 0;
        int32_t right_ticks = 0;
    };

    static bool IRAM_ATTR on_receive(i2c_slave_dev_handle_t channel,
                                    const i2c_slave_rx_done_event_data_t* event, void* context);
    static void task_entry(void* context);
    esp_err_t init();
    void receive_loop();
    void send_status();

    gpio_num_t sda_;
    gpio_num_t scl_;
    i2c_slave_dev_handle_t device_ = nullptr;
    QueueHandle_t queue_ = nullptr;
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;

    StatusSnapshot status_{};
    bool crc_error_ = false;
    bool stop_requested_ = false;
    bool command_pending_ = false;
    int64_t command_timestamp_us_ = 0;
    trekking_i2c::CommandPacket command_{};
};
