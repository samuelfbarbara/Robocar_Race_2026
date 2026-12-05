#pragma once

#include "components/motor.hpp"
#include "vehicle_profile.hpp"

#ifndef TREKKING_ENABLE_ACTUATORS
#define TREKKING_ENABLE_ACTUATORS 0
#endif

namespace board_config {

constexpr bool enable_actuators = TREKKING_ENABLE_ACTUATORS != 0;
constexpr BaseType_t communication_core = 1;
constexpr BaseType_t actuator_core = 0;
static_assert(communication_core != actuator_core);
static_assert(communication_core < configNUMBER_OF_CORES && actuator_core < configNUMBER_OF_CORES,
              "O firmware Trekking requer dois núcleos ativos");
constexpr gpio_num_t motor_standby = GPIO_NUM_26;
constexpr gpio_num_t i2c_sda = GPIO_NUM_21;
constexpr gpio_num_t i2c_scl = GPIO_NUM_22;

// GPIOs do app_main recebido. Confira os sinais no chicote antes de habilitar a atuação.
constexpr MotorPinout left_motor{
    'L', GPIO_NUM_14, GPIO_NUM_27, GPIO_NUM_13, GPIO_NUM_NC, LEDC_CHANNEL_0, LEDC_TIMER_0,
    '1', GPIO_NUM_36, GPIO_NUM_39,
};
constexpr MotorPinout right_motor{
    'R', GPIO_NUM_25, GPIO_NUM_33, GPIO_NUM_32, GPIO_NUM_NC, LEDC_CHANNEL_1, LEDC_TIMER_1,
    '2', GPIO_NUM_35, GPIO_NUM_34,
};
constexpr MotorPinout steering_servo{
    'S', GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_17, GPIO_NUM_NC, LEDC_CHANNEL_0, LEDC_TIMER_0,
    'S', GPIO_NUM_NC, GPIO_NUM_NC, MotorType::SERVO,
};

constexpr int left_encoder_sign = 1;
constexpr int right_encoder_sign = 1;
constexpr float servo_center_deg = 0.0f;
constexpr float servo_degrees_per_steer_degree = 1.0f;
constexpr float left_start_duty = 0.0f;
constexpr float right_start_duty = 0.0f;
constexpr PIDconstants left_pid{};
constexpr PIDconstants right_pid{};

constexpr MotorPhysics left_physics{
    vehicle_profile::drive.max_wheel_rad_s, left_start_duty,
    0.0f, 0.0f, 0.0f, 0.0f, vehicle_profile::ticks_per_rev, left_pid,
};
constexpr MotorPhysics right_physics{
    vehicle_profile::drive.max_wheel_rad_s, right_start_duty,
    0.0f, 0.0f, 0.0f, 0.0f, vehicle_profile::ticks_per_rev, right_pid,
};
constexpr MotorPhysics servo_physics{0.0f, 0.0f, -45.0f, 45.0f, 1000.0f, 2000.0f, 0.0f, {}};

}
