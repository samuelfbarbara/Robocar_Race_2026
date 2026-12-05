#include "../../include/components/motor.hpp"

static const char *MOTOR_TAG = "MOTOR";


Motor::Motor(const MotorPinout& pinout, const MotorPhysics& physics)
            : pinout_(pinout),

              physics_(physics),

              hbridge_({pinout.motor_input_1,
                        pinout.motor_input_2,
                        pinout.motor_pwm,
                        pinout.motor_standby,
                        pinout.ledc_channel,
                        pinout.ledc_timer}),

              encoder_({pinout.chan_code,
                        pinout.encoder_chan_a,
                        pinout.encoder_chan_b}),

              pid_(physics.kpid,
                   physics.ticks_per_rev,
                   (float)HBridgeConfig::MAX_DUTY)  {}


esp_err_t Motor::init_motor() {

    if (pinout_.type == MotorType::SERVO)
        return init_servo();

    esp_err_t ret = hbridge_.init_hbridge();
    if(ret != ESP_OK) {
        ESP_LOGW(MOTOR_TAG, "Erro na inicialização da Ponte H");
        return ret;
    }

    encoder_handler_ = encoder_.init_encoder();
    if (encoder_handler_ == NULL) {
        ESP_LOGE(MOTOR_TAG, "Erro ao inicializar o handler do encoder");
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t Motor::set_pwm(float pwm) {

    if (pinout_.type != MotorType::DC)
        return ESP_ERR_INVALID_STATE;

    return hbridge_.update_motor(pwm);
}

int Motor::get_position() {
    int32_t ticks = 0;
    read_position(ticks);
    return ticks;
}

esp_err_t Motor::read_position(int32_t& ticks) {
    if (pinout_.type != MotorType::DC || encoder_handler_ == nullptr)
        return ESP_ERR_INVALID_STATE;
    int count = 0;
    const esp_err_t result = pcnt_unit_get_count(encoder_handler_, &count);
    if (result == ESP_OK)
        ticks = count;
    return result;
}

//velocidade em radianos / segundo
esp_err_t Motor::motor_apply_speed(float rads) {

    if (pinout_.type != MotorType::DC)
        return ESP_ERR_INVALID_STATE;

    //teste de consistência
    if (isnan(rads) || isinf(rads)) {

        ESP_LOGW(MOTOR_TAG, "Velocidade inválida (NAN ou infinita)");
        rads = 0.0f;
    }

    return hbridge_.update_motor(rads_to_pwm(rads));
}

float Motor::rads_to_pwm(float rads) {
    if (physics_.max_rad_s <= 0.0f || std::abs(rads) <= 0.01f)
        return 0.0f;
    const float max_duty = static_cast<float>(HBridgeConfig::MAX_DUTY);
    const float start_duty = std::clamp(physics_.min_pwm_start, 0.0f, max_duty);
    const float ratio = std::min(std::abs(rads) / physics_.max_rad_s, 1.0f);
    return std::copysign(start_duty + ratio * (max_duty - start_duty), rads);
}

//velocidade alvo em radianos / segundo, dt em segundos
esp_err_t Motor::control_step(float target_rads, float dt, int32_t ticks) {

    if (pinout_.type != MotorType::DC) return ESP_ERR_INVALID_STATE;

    if (physics_.ticks_per_rev <= 0.0f || dt <= 0.0f) {

        ESP_LOGE(MOTOR_TAG, "ticks_per_rev ou dt inválido");
        return ESP_ERR_INVALID_ARG;
    }

    //teste de consistência
    if (isnan(target_rads) || isinf(target_rads)) {

        ESP_LOGW(MOTOR_TAG, "Velocidade inválida (NAN ou infinita)");
        target_rads = 0.0f;
    }

    target_rads = std::clamp(target_rads, -physics_.max_rad_s, physics_.max_rad_s);

    // parado: zera o integrador para não acumular erro
    if (fabs(target_rads) <= 0.01f) {

        pid_.reset();
        return hbridge_.update_motor(0.0f);
    }

    float max_duty = (float)HBridgeConfig::MAX_DUTY;
    float pwm = rads_to_pwm(target_rads) + pid_.compute(target_rads, ticks, dt);
    pwm = std::clamp(pwm, -max_duty, max_duty);

    return hbridge_.update_motor(pwm);
}

// ====================== COISAS DO SERVO ==========================

esp_err_t Motor::init_servo() {

    // teste de consistência: limites mal configurados podem danificar o servo
    if (physics_.servo_max_angle <= physics_.servo_min_angle ||
        physics_.servo_max_pulse_us <= physics_.servo_min_pulse_us ||
        physics_.servo_min_pulse_us < ServoConfig::ABS_MIN_PULSE_US ||
        physics_.servo_max_pulse_us > ServoConfig::ABS_MAX_PULSE_US) {

        ESP_LOGE(MOTOR_TAG, "Limites do servo inválidos ou não configurados");
        return ESP_ERR_INVALID_ARG;
    }

    ledc_timer_config_t timer{};
    timer.speed_mode = ServoConfig::LEDC_MODE;
    timer.duty_resolution = ServoConfig::LEDC_DUTY_RES;
    timer.timer_num = pinout_.ledc_timer;
    timer.freq_hz = ServoConfig::LEDC_FREQUENCY_HZ;
    timer.clk_cfg = LEDC_AUTO_CLK;

    esp_err_t ret = ledc_timer_config(&timer);
    if (ret != ESP_OK) {
        ESP_LOGW(MOTOR_TAG, "Erro na configuração do timer do servo");
        return ret;
    }

    ledc_channel_config_t channel{};
    channel.gpio_num = pinout_.motor_pwm;
    channel.speed_mode = ServoConfig::LEDC_MODE;
    channel.channel = pinout_.ledc_channel;
    channel.intr_type = LEDC_INTR_DISABLE;
    channel.timer_sel = pinout_.ledc_timer;

    ret = ledc_channel_config(&channel);
    if (ret != ESP_OK) {
        ESP_LOGW(MOTOR_TAG, "Erro na configuração do canal do servo");
        return ret;
    }

    // 0 graus = direção reta (já limitado pelo clamp do set_angle)
    return set_angle(0.0f);
}

//ângulo em graus
esp_err_t Motor::set_angle(float degrees) {

    if (pinout_.type != MotorType::SERVO) return ESP_ERR_INVALID_STATE;

    //teste de consistência
    if (isnan(degrees) || isinf(degrees)) {

        ESP_LOGW(MOTOR_TAG, "Ângulo inválido (NAN ou infinito)");
        degrees = 0.0f;
    }

    // limite de software: protege o servo e a mecânica
    if (degrees > physics_.servo_max_angle)
        degrees = physics_.servo_max_angle;

    if (degrees < physics_.servo_min_angle)
        degrees = physics_.servo_min_angle;

    float ratio = (degrees - physics_.servo_min_angle) /
                  (physics_.servo_max_angle - physics_.servo_min_angle);

    float pulse_us = physics_.servo_min_pulse_us +
                     ratio * (physics_.servo_max_pulse_us - physics_.servo_min_pulse_us);

    uint32_t duty = (uint32_t)roundf(pulse_us / ServoConfig::PERIOD_US * ServoConfig::MAX_DUTY);

    esp_err_t ret = ledc_set_duty(ServoConfig::LEDC_MODE, pinout_.ledc_channel, duty);
    if (ret != ESP_OK) return ret;

    return ledc_update_duty(ServoConfig::LEDC_MODE, pinout_.ledc_channel);
}
