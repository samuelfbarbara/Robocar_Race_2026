#include "../../include/components/h_bridge.hpp"

static const char *H_BRIDGE_TAG = "H_BRIDGE";

HBridge::HBridge(const HBridgePinout& pinout) : pinout_(pinout) {}

esp_err_t HBridge::init_hbridge() {

    ESP_LOGI(H_BRIDGE_TAG, "Inicializando pinout da Ponte H...");

    gpio_set_direction(pinout_.motor_input_1, GPIO_MODE_OUTPUT);
    gpio_set_direction(pinout_.motor_input_2, GPIO_MODE_OUTPUT);
    gpio_set_direction(pinout_.motor_pwm, GPIO_MODE_OUTPUT);
    if (pinout_.motor_standby != GPIO_NUM_NC)
        gpio_set_direction(pinout_.motor_standby, GPIO_MODE_OUTPUT);

    ledc_timer_config_t ledc_timer{};
    ledc_timer.speed_mode = HBridgeConfig::LEDC_MODE;
    ledc_timer.duty_resolution = HBridgeConfig::LEDC_DUTY_RES;
    ledc_timer.timer_num = pinout_.ledc_timer;
    ledc_timer.freq_hz = HBridgeConfig::LEDC_FREQUENCY_HZ;
    ledc_timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    ledc_channel_config_t ledc_channel{};
    ledc_channel.gpio_num = pinout_.motor_pwm;
    ledc_channel.speed_mode = HBridgeConfig::LEDC_MODE;
    ledc_channel.channel = pinout_.ledc_channel;
    ledc_channel.intr_type = LEDC_INTR_DISABLE;
    ledc_channel.timer_sel = pinout_.ledc_timer;
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

    ESP_LOGI(H_BRIDGE_TAG, "Sucesso!");

    //adicionei o pino standby aqui
    if (pinout_.motor_standby != GPIO_NUM_NC)
        gpio_set_level(pinout_.motor_standby, 1);

    return ESP_OK;
}

esp_err_t HBridge::_set_forward(){

    gpio_set_level(pinout_.motor_input_1, 1);
    gpio_set_level(pinout_.motor_input_2, 0);

    return ESP_OK;
}

esp_err_t HBridge::_set_backward(){

    gpio_set_level(pinout_.motor_input_1, 0);
    gpio_set_level(pinout_.motor_input_2, 1);

    return ESP_OK;
}

esp_err_t HBridge::update_motor(float pwm_f) {

    if(isnanf(pwm_f) || isinff(pwm_f)) {

        pwm_f = 0.0f;
        ESP_LOGE(H_BRIDGE_TAG, "PWM recebido como NAN ou Infinito");
    }

    if(pwm_f >= 0) {
        _set_forward();

    } else {
        _set_backward();
        pwm_f = -pwm_f;
    }

    if(pwm_f > HBridgeConfig::MAX_DUTY) {

        pwm_f = HBridgeConfig::MAX_DUTY;
        ESP_LOGI(H_BRIDGE_TAG, "PWM acima do limite recebido");
    }

    else  if(pwm_f < HBridgeConfig::MIN_DUTY)
            pwm_f = HBridgeConfig::MIN_DUTY;

    uint32_t pwm = (uint32_t)(ceilf(pwm_f));

    esp_err_t ret;

    ret = ledc_set_duty(HBridgeConfig::LEDC_MODE, pinout_.ledc_channel, pwm);

    if(ret != ESP_OK) {
        ESP_LOGE(H_BRIDGE_TAG, "Erro em aplicar o pwm (set)");
        return ret;
    }

    ret = ledc_update_duty(HBridgeConfig::LEDC_MODE, pinout_.ledc_channel);

    if(ret != ESP_OK) {
        ESP_LOGE(H_BRIDGE_TAG, "Erro em aplicar o pwm (update)");
        return ret;
    }

    return ret;
}
