#pragma once

#include "../define.hpp"

#include "../components/h_bridge.hpp"
#include "../components/encoder.hpp"
#include "../components/motor.hpp"

void single_motor_test(Motor motor, float pwm);

void both_motors_test(Motor left_motor, Motor right_motor, float left_pwm, float right_pwm);

void pwm_motor_test(Motor left_motor, Motor right_motor, float max_rads);

void servo_test(Motor servo, float step_deg);

void ticks_per_rev_test(Motor motor, int revolutions, int duration_s);

void max_rads_test(Motor motor);

void min_pwm_test(Motor motor, float pwm_step);

// void complete_motor_test(MotorPinout& left_motor_pinout, MotorPinout& right_motor_pinout,
//                         MotorPhysics& left_motor_physics, MotorPhysics& right_motor_physics,
//                         float pwm, float max_rads);
