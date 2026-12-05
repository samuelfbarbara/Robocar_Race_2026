#include "board_config.hpp"
#include "components/actuator_task.hpp"
#include "components/i2c_target_node.hpp"

extern "C" void app_main() {
    using namespace board_config;

    // STBY é compartilhado pelos dois canais da ponte H.
    ESP_ERROR_CHECK(gpio_set_level(motor_standby, 0));
    ESP_ERROR_CHECK(gpio_set_direction(motor_standby, GPIO_MODE_OUTPUT));

    static I2cTargetNode link(i2c_sda, i2c_scl);
    ESP_ERROR_CHECK(start_actuator_task(link));
}
