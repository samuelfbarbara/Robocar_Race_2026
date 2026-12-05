#pragma once

#include "../define.hpp"
#include "h_bridge.hpp"
#include "encoder.hpp"
#include "pid.hpp"

namespace ServoConfig {

    constexpr ledc_timer_bit_t LEDC_DUTY_RES = LEDC_TIMER_14_BIT;
    constexpr uint32_t MAX_DUTY = (1 << LEDC_DUTY_RES) - 1;

    // modo diferente da ponte H (HIGH_SPEED), então não disputa timer/canal com ela
    constexpr ledc_mode_t LEDC_MODE = LEDC_LOW_SPEED_MODE;
    constexpr uint32_t LEDC_FREQUENCY_HZ = 50;
    constexpr float PERIOD_US = 1000000.0f / LEDC_FREQUENCY_HZ;

    // limites absolutos de pulso, independente do que for configurado
    constexpr float ABS_MIN_PULSE_US = 500.0f;
    constexpr float ABS_MAX_PULSE_US = 2500.0f;

}

enum class MotorType {
    DC,
    SERVO
};

struct MotorPinout {

    char motor_code;

    gpio_num_t motor_input_1;
    gpio_num_t motor_input_2;

    gpio_num_t motor_pwm;       // no servo, é o pino de sinal

    gpio_num_t motor_standby;

    ledc_channel_t ledc_channel;
    ledc_timer_t ledc_timer;

    char chan_code;
    gpio_num_t encoder_chan_a;
    gpio_num_t encoder_chan_b;

    MotorType type = MotorType::DC;

};

struct MotorPhysics {

    float max_rad_s;
    float min_pwm_start;

    // apenas servo (ignorados em motor DC)
    float servo_min_angle = 0.0f;       // graus
    float servo_max_angle = 0.0f;
    float servo_min_pulse_us = 0.0f;
    float servo_max_pulse_us = 0.0f;

    // apenas motor DC
    float ticks_per_rev = 0.0f;
    PIDconstants kpid;

};

class Motor {

    public:

        Motor(const MotorPinout& pinout, const MotorPhysics& physics);

        const MotorPinout& get_pinout() const {
            return pinout_;
        }

        const MotorPhysics& get_physics() const {
            return physics_;
        }

        esp_err_t init_motor();     // despacha conforme pinout_.type

        // apenas MotorType::DC
        esp_err_t motor_apply_speed(float rads);
        esp_err_t set_pwm(float pwm);
        int get_position();
        esp_err_t read_position(int32_t& ticks);

        // apenas MotorType::SERVO
        esp_err_t set_angle(float degrees);

        // chamar em período fixo (ex: 20 ms). dt em segundos
        esp_err_t control_step(float target_rads, float dt, int32_t ticks);

    private:

        MotorPinout pinout_;
        MotorPhysics physics_;

        HBridge hbridge_;
        Encoder encoder_;

        pcnt_unit_handle_t encoder_handler_ = NULL;

        esp_err_t init_servo();

        PID pid_;

        float rads_to_pwm(float rads);

};
