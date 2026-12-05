#include "components/actuator_task.hpp"

#include "board_config.hpp"
#include "components/i2c_target_node.hpp"

namespace {
using namespace board_config;

constexpr char tag[] = "TREKKING_ACTUATORS";
constexpr uint32_t stack_bytes = 4096;
constexpr UBaseType_t task_priority = 5;
constexpr float radians_to_degrees = 57.2957795f;
constexpr TickType_t period_ticks = pdMS_TO_TICKS(vehicle_profile::control_period_ms);
static_assert(period_ticks > 0, "O período de controle deve ser de pelo menos um tick do FreeRTOS");

struct EncoderReadings {
    int32_t left_ticks = 0;
    int32_t right_ticks = 0;
};

int32_t signed_ticks(int32_t ticks, int sign) {
    const uint32_t encoded = static_cast<uint32_t>(ticks) * static_cast<uint32_t>(sign);
    int32_t result;
    std::memcpy(&result, &encoded, sizeof(result));
    return result;
}

EncoderReadings read_encoders(Motor& left, Motor& right, trekking_drive::DriveControl& control) {
    EncoderReadings readings{};
    const esp_err_t left_result = left.read_position(readings.left_ticks);
    const esp_err_t right_result = right.read_position(readings.right_ticks);
    if (left_result != ESP_OK || right_result != ESP_OK) {
        control.fail(trekking_i2c::encoder_fault);
    }
    readings.left_ticks = signed_ticks(readings.left_ticks, left_encoder_sign);
    readings.right_ticks = signed_ticks(readings.right_ticks, right_encoder_sign);
    return readings;
}

void run_actuators(void* context) {
    auto& link = *static_cast<I2cTargetNode*>(context);
    Motor left(left_motor, left_physics);
    Motor right(right_motor, right_physics);
    Motor steering(steering_servo, servo_physics);
    trekking_drive::DriveControl control(vehicle_profile::watchdog_timeout_us);

    const esp_err_t left_init = left.init_motor();
    const esp_err_t right_init = right.init_motor();
    if (left_init != ESP_OK || right_init != ESP_OK) {
        control.fail(trekking_i2c::encoder_fault);
    }
    if (enable_actuators && control.flags() == 0 && steering.init_motor() != ESP_OK) {
        control.fail(trekking_i2c::estop_active);
    }

    const auto initial = read_encoders(left, right, control);
    link.update_status(initial.left_ticks, initial.right_ticks, control.flags());
    ESP_LOGI(tag, "Core %d | período %d ms | atuação %s", static_cast<int>(xPortGetCoreID()),
             vehicle_profile::control_period_ms, enable_actuators ? "habilitada" : "desabilitada");
    ESP_ERROR_CHECK(link.start(communication_core));

    TickType_t last_wake = xTaskGetTickCount();
    int64_t previous_us = esp_timer_get_time();
    while (true) {
        if (xTaskDelayUntil(&last_wake, period_ticks) == pdFALSE) {
            last_wake = xTaskGetTickCount();
        }

        trekking_i2c::CommandPacket command{};
        int64_t command_us = 0;
        if (link.take_command(command, command_us)) {
            control.receive(command, command_us);
        }

        const int64_t now_us = esp_timer_get_time();
        const float dt_s = static_cast<float>(now_us - previous_us) / 1'000'000.0f;
        previous_us = now_us;
        control.expire(now_us);
        const auto readings = read_encoders(left, right, control);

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
            if (left.control_step(targets.left_rad_s, dt_s, readings.left_ticks) != ESP_OK
                || right.control_step(targets.right_rad_s, dt_s, readings.right_ticks) != ESP_OK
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
        link.update_status(readings.left_ticks, readings.right_ticks, flags);
    }
}
}

esp_err_t start_actuator_task(I2cTargetNode& link) {
    const BaseType_t created = xTaskCreatePinnedToCore(run_actuators, "trekking_actuators", stack_bytes, &link,
                                                      task_priority, nullptr, actuator_core);
    return created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
