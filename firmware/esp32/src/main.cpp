#include "board_config.hpp"
#include "components/i2c_target_node.hpp"

namespace {
constexpr char tag[] = "TREKKING";
constexpr float radians_to_degrees = 57.2957795f;

int32_t signed_ticks(int32_t ticks, int sign) {
    const uint32_t encoded = static_cast<uint32_t>(ticks) * static_cast<uint32_t>(sign);
    int32_t result;
    std::memcpy(&result, &encoded, sizeof(result));
    return result;
}
}

extern "C" void app_main() {
    using namespace board_config;

    // STBY é compartilhado pelos dois canais da ponte H.
    ESP_ERROR_CHECK(gpio_set_level(motor_standby, 0));
    ESP_ERROR_CHECK(gpio_set_direction(motor_standby, GPIO_MODE_OUTPUT));

    Motor left(left_motor, left_physics);
    Motor right(right_motor, right_physics);
    Motor steering(steering_servo, servo_physics);
    trekking_drive::DriveControl control(vehicle_profile::watchdog_timeout_us);

    if (left.init_motor() != ESP_OK || right.init_motor() != ESP_OK) {
        control.fail(trekking_i2c::encoder_fault);
    }
    if (enable_actuators && control.flags() == 0 && steering.init_motor() != ESP_OK) {
        control.fail(trekking_i2c::estop_active);
    }

    I2cTargetNode link(i2c_sda, i2c_scl);
    link.update_status(0, 0, control.flags());
    ESP_ERROR_CHECK(link.init());
    ESP_LOGI(tag, "I2C 0x%02x | atuadores %s", trekking_i2c::address,
             enable_actuators ? "habilitados por compilacao" : "desabilitados");

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(vehicle_profile::control_period_ms);
    int64_t previous_us = esp_timer_get_time();
    while (true) {
        vTaskDelayUntil(&last_wake, period);

        trekking_i2c::CommandPacket command{};
        int64_t command_us = 0;
        if (link.take_command(command, command_us)) {
            control.receive(command, command_us);
        }
        const int64_t now_us = esp_timer_get_time();
        const float dt_s = static_cast<float>(now_us - previous_us) / 1'000'000.0f;
        previous_us = now_us;
        control.expire(now_us);

        int32_t left_ticks = 0;
        int32_t right_ticks = 0;
        if (left.read_position(left_ticks) != ESP_OK || right.read_position(right_ticks) != ESP_OK) {
            control.fail(trekking_i2c::encoder_fault);
        }
        left_ticks = signed_ticks(left_ticks, left_encoder_sign);
        right_ticks = signed_ticks(right_ticks, right_encoder_sign);

        bool powered = false;
        if (enable_actuators && control.ready()) {
            const auto targets = trekking_drive::targets_from_command(control.command(), vehicle_profile::drive);
            powered = targets.left_rad_s != 0.0f || targets.right_rad_s != 0.0f;
            // Baixe STBY antes de atualizar as saídas em um ciclo sem tração.
            if (!powered) {
                gpio_set_level(motor_standby, 0);
            }
            const float servo_deg = servo_center_deg
                                    + radians_to_degrees * servo_degrees_per_steer_degree * targets.steer_rad;
            if (left.control_step(targets.left_rad_s, dt_s, left_ticks) != ESP_OK
                || right.control_step(targets.right_rad_s, dt_s, right_ticks) != ESP_OK
                || steering.set_angle(servo_deg) != ESP_OK
                || gpio_set_level(motor_standby, powered) != ESP_OK) {
                control.fail(trekking_i2c::estop_active);
                powered = false;
            }
        }
        if (!powered) {
            gpio_set_level(motor_standby, 0);
        }
        const uint16_t flags = control.flags() | (powered ? trekking_i2c::motor_enabled : 0);
        link.update_status(left_ticks, right_ticks, flags);
    }
}
