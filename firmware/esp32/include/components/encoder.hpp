#pragma once

#include "../define.hpp"

namespace EncoderConfig {

    constexpr int PCNT_HIGH_LIMIT = 30000;
    constexpr int PCNT_LOW_LIMIT = -30000;

}

struct EncoderPinout {

    char chan_code;
    gpio_num_t encoder_chan_a;
    gpio_num_t encoder_chan_b;

};

class Encoder {

    public:

        explicit Encoder(const EncoderPinout& pinout);

        pcnt_unit_handle_t init_encoder();

        int get_encoder_vel(pcnt_unit_handle_t handler);
        int get_encoder_position(pcnt_unit_handle_t handler);

    private:

        EncoderPinout pinout_;

};