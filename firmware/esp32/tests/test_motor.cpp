#include "../include/tests/test_motor.hpp"

static const char *SINGLE_MOTOR_TAG = "SINGLE MOTOR TEST";
static const char *BOTH_MOTORS_TAG = "BOTH MOTORS TEST";
static const char *PWM_MOTOR_TAG = "PWM_MOTOR_TEST";
static const char *SERVO_TAG = "SERVO_TEST";
static const char *TICKS_REV_TAG = "TICKS_REV_TEST";
static const char *MAX_RADS_TAG = "MAX_RADS_TEST";
static const char *MIN_PWM_TAG = "MIN_PWM_TEST";

static constexpr float ROTATION_RAD = 6.28318531f;

// ticks mínimos numa janela de 500 ms para considerar que o motor realmente girou
const int MOVE_TICKS = 5;

// Tolerância para ignorar ruídos/vibração do encoder (mínimo de ticks para considerar movimento)
const int TICK_TOLERANCE = 10;

void single_motor_test(Motor motor, float pwm) {

    if (motor.init_motor() != ESP_OK) {

        ESP_LOGE(SINGLE_MOTOR_TAG, "Falha no init do motor %c.", motor.get_pinout().motor_code);
        return;
    }

    int initial_ticks, final_ticks;

    // ================================ TESTES COM FUNÇÕES BASE ================================
    ESP_LOGI(SINGLE_MOTOR_TAG, "--- Teste PWM Positivo do motor %c ---", motor.get_pinout().motor_code);

    initial_ticks = motor.get_position();
    motor.set_pwm(pwm);

    vTaskDelay(pdMS_TO_TICKS(3000));

    final_ticks = motor.get_position();
    motor.set_pwm(0);

    if (final_ticks > initial_ticks + TICK_TOLERANCE) {

        ESP_LOGI(SINGLE_MOTOR_TAG, "SUCESSO: Motor avançou (Delta: +%d ticks)", final_ticks - initial_ticks);
    }
    else {

        ESP_LOGE(SINGLE_MOTOR_TAG, "FALHA: Motor não avançou ou encoder invertido! (Delta: %d)", final_ticks - initial_ticks);
    }
    vTaskDelay(pdMS_TO_TICKS(2000)); // Pausa antes de inverter

    ESP_LOGI(SINGLE_MOTOR_TAG, "--- Teste PWM Negativo do motor %c ---", motor.get_pinout().motor_code);

    initial_ticks = motor.get_position();
    motor.set_pwm(-pwm);

    vTaskDelay(pdMS_TO_TICKS(3000));

    final_ticks = motor.get_position();
    motor.set_pwm(0);

    if (final_ticks < initial_ticks - TICK_TOLERANCE) {

        ESP_LOGI(SINGLE_MOTOR_TAG, "SUCESSO: Motor recuou (Delta: %d ticks)", final_ticks - initial_ticks);
    }
    else {

        ESP_LOGE(SINGLE_MOTOR_TAG, "FALHA: Motor não recuou ou encoder invertido! (Delta: %d)", final_ticks - initial_ticks);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));

    // ================================ TESTES COM FUNÇÕES DA CLASSE ================================
    ESP_LOGI(SINGLE_MOTOR_TAG, "--- Teste Cinemático Positivo do motor %c ---", motor.get_pinout().motor_code);

    initial_ticks = motor.get_position();

    for(int i = 0; i < 40; i++) { // 40 * 50ms = 2 segundos

        motor.motor_apply_speed(motor.get_physics().max_rad_s * 0.5f);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    final_ticks = motor.get_position();
    motor.motor_apply_speed(0);

    if (final_ticks > initial_ticks + TICK_TOLERANCE) {

        ESP_LOGI(SINGLE_MOTOR_TAG, "SUCESSO: Cinemática avançou (Delta: +%d ticks)", final_ticks - initial_ticks);
    }
    else {

        ESP_LOGE(SINGLE_MOTOR_TAG, "FALHA: Cinemática não avançou! (Delta: %d)", final_ticks - initial_ticks);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(SINGLE_MOTOR_TAG, "--- Teste Cinemático Negativo do motor %c ---", motor.get_pinout().motor_code);

    initial_ticks = motor.get_position();

    for(int i = 0; i < 40; i++) {

        motor.motor_apply_speed(-motor.get_physics().max_rad_s * 0.5f);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    final_ticks = motor.get_position();
    motor.motor_apply_speed(0);

    if (final_ticks < initial_ticks - TICK_TOLERANCE) {

        ESP_LOGI(SINGLE_MOTOR_TAG, "SUCESSO: Cinemática recuou (Delta: %d ticks)", final_ticks - initial_ticks);
    }
    else {

        ESP_LOGE(SINGLE_MOTOR_TAG, "FALHA: Cinemática não recuou! (Delta: %d)", final_ticks - initial_ticks);
    }
}

void both_motors_test(Motor left_motor, Motor right_motor, float left_pwm, float right_pwm) {

    if (left_motor.init_motor() != ESP_OK || right_motor.init_motor() != ESP_OK) {

        ESP_LOGE(BOTH_MOTORS_TAG, "Falha no init de um ou ambos os motores.");
        return;
    }

    int l_init, r_init, l_final, r_final;

    // ================================ TESTES DE AVANÇO MÚLTIPLO ================================
    ESP_LOGI(BOTH_MOTORS_TAG, "--- Teste de Avanço Sincronizado (PWM) ---");

    l_init = left_motor.get_position();
    r_init = right_motor.get_position();

    left_motor.set_pwm(left_pwm);
    right_motor.set_pwm(right_pwm);
    vTaskDelay(pdMS_TO_TICKS(2500));

    l_final = left_motor.get_position();
    r_final = right_motor.get_position();

    left_motor.set_pwm(0);
    right_motor.set_pwm(0);

    if (l_final > l_init + TICK_TOLERANCE && r_final > r_init + TICK_TOLERANCE) {

        ESP_LOGI(BOTH_MOTORS_TAG, "SUCESSO: Ambos avançaram. (L: +%d, R: +%d)", l_final - l_init, r_final - r_init);
    }
    else {

        ESP_LOGE(BOTH_MOTORS_TAG, "FALHA: Inconsistência no avanço. (L: %d, R: %d)", l_final - l_init, r_final - r_init);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));

    // ================================ TESTES DE RECUO MÚLTIPLO ================================
    ESP_LOGI(BOTH_MOTORS_TAG, "--- Teste de Recuo Sincronizado (Cinemática) ---");

    l_init = left_motor.get_position();
    r_init = right_motor.get_position();

    for(int i = 0; i < 50; i++) { // 2.5 segundos

        left_motor.motor_apply_speed(-left_motor.get_physics().max_rad_s * 0.5f);
        right_motor.motor_apply_speed(-right_motor.get_physics().max_rad_s * 0.5f);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    l_final = left_motor.get_position();
    r_final = right_motor.get_position();

    left_motor.motor_apply_speed(0);
    right_motor.motor_apply_speed(0);

    if (l_final < l_init - TICK_TOLERANCE && r_final < r_init - TICK_TOLERANCE) {

        ESP_LOGI(BOTH_MOTORS_TAG, "SUCESSO: Ambos recuaram. (L: %d, R: %d)", l_final - l_init, r_final - r_init);
    }
    else {

        ESP_LOGE(BOTH_MOTORS_TAG, "FALHA: Inconsistência no recuo. (L: %d, R: %d)", l_final - l_init, r_final - r_init);
    }
}

void pwm_motor_test(Motor left_motor, Motor right_motor, float max_rads) {

    if (left_motor.init_motor() != ESP_OK || right_motor.init_motor() != ESP_OK) return;

    int l_init, r_init, l_final, r_final;

    ESP_LOGI(PWM_MOTOR_TAG, "--- Varredura Cinemática Positiva (Frente) ---");

    l_init = left_motor.get_position();
    r_init = right_motor.get_position();

    // Acelera frente
    for(int i = 0; i < max_rads; i++) {

        left_motor.motor_apply_speed(i);
        right_motor.motor_apply_speed(i);

        ESP_LOGI(PWM_MOTOR_TAG, "Encoders L/R: %d / %d ticks", left_motor.get_position(), right_motor.get_position());
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    // Desacelera frente
    for(int i = max_rads; i > 0; i--) {

        left_motor.motor_apply_speed(i);
        right_motor.motor_apply_speed(i);

        ESP_LOGI(PWM_MOTOR_TAG, "Encoders L/R: %d / %d ticks", left_motor.get_position(), right_motor.get_position());
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    l_final = left_motor.get_position();
    r_final = right_motor.get_position();

    if (l_final > l_init + TICK_TOLERANCE && r_final > r_init + TICK_TOLERANCE) {

        ESP_LOGI(PWM_MOTOR_TAG, "SUCESSO: Varredura Positiva. (Delta L: +%d, R: +%d)", l_final - l_init, r_final - r_init);
    }
    else {

        ESP_LOGE(PWM_MOTOR_TAG, "FALHA: Varredura Positiva. (Delta L: %d, R: %d)", l_final - l_init, r_final - r_init);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(PWM_MOTOR_TAG, "--- Varredura Cinemática Negativa (Trás) ---");

    l_init = left_motor.get_position();
    r_init = right_motor.get_position();

    // Acelera trás
    for(int i = 0; i > -max_rads; i--) {

        left_motor.motor_apply_speed(i);
        right_motor.motor_apply_speed(i);

        ESP_LOGI(PWM_MOTOR_TAG, "Encoders L/R: %d / %d ticks", left_motor.get_position(), right_motor.get_position());
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    // Desacelera trás
    for(int i = -max_rads; i < 0; i++) {

        left_motor.motor_apply_speed(i);
        right_motor.motor_apply_speed(i);

        ESP_LOGI(PWM_MOTOR_TAG, "Encoders L/R: %d / %d ticks", left_motor.get_position(), right_motor.get_position());
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    l_final = left_motor.get_position();
    r_final = right_motor.get_position();

    if (l_final < l_init - TICK_TOLERANCE && r_final < r_init - TICK_TOLERANCE) {

        ESP_LOGI(PWM_MOTOR_TAG, "SUCESSO: Varredura Negativa. (Delta L: %d, R: %d)", l_final - l_init, r_final - r_init);
    }
    else {

        ESP_LOGE(PWM_MOTOR_TAG, "FALHA: Varredura Negativa. (Delta L: %d, R: %d)", l_final - l_init, r_final - r_init);
    }

    left_motor.set_pwm(0);
    right_motor.set_pwm(0);

    return;
}

void servo_test(Motor servo, float step_deg) {


    if (servo.init_motor() != ESP_OK) {

        ESP_LOGE(SERVO_TAG, "Falha no init do servo %c.", servo.get_pinout().motor_code);
        return;
    }

    // passo inválido causaria loop infinito
    if (step_deg <= 0.0f) {

        ESP_LOGE(SERVO_TAG, "Passo inválido (%.1f). Deve ser maior que zero.", step_deg);
        return;
    }

    const float min_angle = servo.get_physics().servo_min_angle;
    const float max_angle = servo.get_physics().servo_max_angle;

    // ================================ TESTE DE GUARDAS ================================
    ESP_LOGI(SERVO_TAG, "--- Teste de Guardas do servo %c ---", servo.get_pinout().motor_code);

    if (servo.set_pwm(1000) == ESP_ERR_INVALID_STATE &&
        servo.motor_apply_speed(1.0f) == ESP_ERR_INVALID_STATE &&
        servo.get_position() == 0) {

        ESP_LOGI(SERVO_TAG, "SUCESSO: Funções de motor DC rejeitadas no servo");
    }
    else {

        ESP_LOGE(SERVO_TAG, "FALHA: Servo aceitou funções de motor DC!");
    }
    vTaskDelay(pdMS_TO_TICKS(1000));

    // ================================ VARREDURA DENTRO DOS LIMITES ================================
    ESP_LOGI(SERVO_TAG, "--- Varredura Positiva (0 -> %.1f graus) ---", max_angle);

    bool sweep_ok = true;

    for (float angle = 0.0f; angle < max_angle; angle += step_deg) {

        sweep_ok &= (servo.set_angle(angle) == ESP_OK);
        ESP_LOGI(SERVO_TAG, "Angulo: %.1f", angle);
        vTaskDelay(pdMS_TO_TICKS(100)); // passo lento evita pico de corrente
    }
    sweep_ok &= (servo.set_angle(max_angle) == ESP_OK);
    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(SERVO_TAG, "--- Varredura Negativa (%.1f -> %.1f graus) ---", max_angle, min_angle);

    for (float angle = max_angle; angle > min_angle; angle -= step_deg) {

        sweep_ok &= (servo.set_angle(angle) == ESP_OK);
        ESP_LOGI(SERVO_TAG, "Angulo: %.1f", angle);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    sweep_ok &= (servo.set_angle(min_angle) == ESP_OK);
    vTaskDelay(pdMS_TO_TICKS(1000));

    if (sweep_ok) {

        ESP_LOGI(SERVO_TAG, "SUCESSO: Varredura completa sem erros");
    }
    else {

        ESP_LOGE(SERVO_TAG, "FALHA: Erro em algum set_angle durante a varredura");
    }

    // ================================ TESTE DE LIMITES (CONFERIR VISUALMENTE) ================================
    ESP_LOGI(SERVO_TAG, "--- Teste de Saturação: comandando %.1f e %.1f ---", max_angle + 30.0f, min_angle - 30.0f);
    ESP_LOGI(SERVO_TAG, "OBSERVE: o servo deve parar em %.1f / %.1f, sem zumbido no batente", max_angle, min_angle);

    esp_err_t sat_max = servo.set_angle(max_angle + 30.0f);
    vTaskDelay(pdMS_TO_TICKS(1500));

    esp_err_t sat_min = servo.set_angle(min_angle - 30.0f);
    vTaskDelay(pdMS_TO_TICKS(1500));

    if (sat_max == ESP_OK && sat_min == ESP_OK) {

        ESP_LOGI(SERVO_TAG, "SUCESSO: Comandos fora do limite aceitos (saturados por software)");
    }
    else {

        ESP_LOGE(SERVO_TAG, "FALHA: Comando fora do limite retornou erro");
    }

    // ================================ TESTE DE VALOR INVÁLIDO ================================
    ESP_LOGI(SERVO_TAG, "--- Teste de NAN: servo deve ir para 0 graus ---");

    if (servo.set_angle(NAN) == ESP_OK) {

        ESP_LOGI(SERVO_TAG, "SUCESSO: NAN tratado");
    }
    else {

        ESP_LOGE(SERVO_TAG, "FALHA: NAN retornou erro");
    }
    vTaskDelay(pdMS_TO_TICKS(1500));

    // volta à direção reta
    servo.set_angle(0.0f);

    return;
}

// motor desligado: você gira a roda com a mão, o teste só conta os ticks
void ticks_per_rev_test(Motor motor, int revolutions, int duration_s) {

    if (revolutions <= 0 || duration_s <= 0) {

        ESP_LOGE(TICKS_REV_TAG, "Voltas e duração devem ser maiores que zero.");
        return;
    }

    if (motor.init_motor() != ESP_OK) {

        ESP_LOGE(TICKS_REV_TAG, "Falha no init do motor %c.", motor.get_pinout().motor_code);
        return;
    }

    motor.set_pwm(0);

    ESP_LOGI(TICKS_REV_TAG, "--- Contagem de ticks por volta do motor %c ---", motor.get_pinout().motor_code);
    ESP_LOGI(TICKS_REV_TAG, "Marque a roda com fita. Ao fim da contagem regressiva, gire %d voltas completas no sentido positivo em %d s.", revolutions, duration_s);

    for (int i = 5; i > 0; i--) {

        ESP_LOGI(TICKS_REV_TAG, "Começando em %d...", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGI(TICKS_REV_TAG, "GIRE AGORA!");

    int initial_ticks = motor.get_position();
    int current_ticks = initial_ticks;

    for (int i = 0; i < duration_s * 2; i++) {    // log a cada 500 ms

        vTaskDelay(pdMS_TO_TICKS(500));
        current_ticks = motor.get_position();
        ESP_LOGI(TICKS_REV_TAG, "Ticks: %d", current_ticks - initial_ticks);
    }

    int delta = current_ticks - initial_ticks;

    if (delta <= TICK_TOLERANCE) {

        ESP_LOGE(TICKS_REV_TAG, "FALHA: Quase nenhum tick contado (Delta: %d). Roda parada ou sentido invertido?", delta);
        return;
    }

    ESP_LOGI(TICKS_REV_TAG, "SUCESSO: %d ticks em %d voltas", delta, revolutions);
    ESP_LOGI(TICKS_REV_TAG, "ticks_per_rev = %.1f", (float)delta / revolutions);
}

// roda no ar, bateria carregada (a mesma que será usada no robô)
void max_rads_test(Motor motor) {

    if (motor.init_motor() != ESP_OK) {

        ESP_LOGE(MAX_RADS_TAG, "Falha no init do motor %c.", motor.get_pinout().motor_code);
        return;
    }

    const float ticks_per_rev = motor.get_physics().ticks_per_rev;

    if (ticks_per_rev <= 0.0f) {

        ESP_LOGE(MAX_RADS_TAG, "ticks_per_rev não configurado. Rode ticks_per_rev_test primeiro.");
        return;
    }

    const float max_duty = (float)HBridgeConfig::MAX_DUTY;
    const int window_ms = 1000;

    float lowest_rads = 0.0f;

    // dir = 1 (frente) e dir = -1 (trás)
    for (int dir = 1; dir >= -1; dir -= 2) {

        ESP_LOGI(MAX_RADS_TAG, "--- Velocidade máxima %s do motor %c ---", dir > 0 ? "positiva" : "negativa", motor.get_pinout().motor_code);

        motor.set_pwm(dir * max_duty);
        vTaskDelay(pdMS_TO_TICKS(3000));    // espera estabilizar

        int initial_ticks = motor.get_position();
        vTaskDelay(pdMS_TO_TICKS(window_ms));
        int final_ticks = motor.get_position();

        motor.set_pwm(0);

        int delta = final_ticks - initial_ticks;
        float rads = fabsf((float)delta) * (ROTATION_RAD / ticks_per_rev) / (window_ms / 1000.0f);

        ESP_LOGI(MAX_RADS_TAG, "Delta: %d ticks -> %.2f rad/s", delta, rads);

        if (lowest_rads == 0.0f || rads < lowest_rads)
            lowest_rads = rads;

        vTaskDelay(pdMS_TO_TICKS(2000));    // espera parar antes de inverter
    }

    if (lowest_rads <= 0.0f) {

        ESP_LOGE(MAX_RADS_TAG, "FALHA: Motor não girou.");
        return;
    }

    ESP_LOGI(MAX_RADS_TAG, "SUCESSO: Menor velocidade entre os sentidos: %.2f rad/s", lowest_rads);
    ESP_LOGI(MAX_RADS_TAG, "Sugestão de max_rad_s (85%% para sobrar margem ao PID): %.2f", lowest_rads * 0.85f);
}

// sobe o duty aos poucos até o encoder detectar movimento
void min_pwm_test(Motor motor, float pwm_step) {

    if (pwm_step <= 0.0f) {

        ESP_LOGE(MIN_PWM_TAG, "Passo inválido (%.1f). Deve ser maior que zero.", pwm_step);
        return;
    }

    if (motor.init_motor() != ESP_OK) {

        ESP_LOGE(MIN_PWM_TAG, "Falha no init do motor %c.", motor.get_pinout().motor_code);
        return;
    }

    const float max_duty = (float)HBridgeConfig::MAX_DUTY;

    float highest_found = 0.0f;

    for (int dir = 1; dir >= -1; dir -= 2) {

        ESP_LOGI(MIN_PWM_TAG, "--- PWM mínimo %s do motor %c ---", dir > 0 ? "positivo" : "negativo", motor.get_pinout().motor_code);

        float found = -1.0f;

        for (float pwm = pwm_step; pwm <= max_duty; pwm += pwm_step) {

            int initial_ticks = motor.get_position();
            motor.set_pwm(dir * pwm);

            vTaskDelay(pdMS_TO_TICKS(500));

            int delta = motor.get_position() - initial_ticks;
            ESP_LOGI(MIN_PWM_TAG, "PWM: %.0f | Delta: %d ticks", pwm, delta);

            if (fabsf((float)delta) > MOVE_TICKS) {

                found = pwm;
                break;
            }
        }

        motor.set_pwm(0);

        if (found < 0.0f) {

            ESP_LOGE(MIN_PWM_TAG, "FALHA: Motor não girou até o duty máximo. Fiação, STBY ou encoder?");
            return;
        }

        ESP_LOGI(MIN_PWM_TAG, "SUCESSO: Motor começou a girar em PWM %.0f", found);

        if (found > highest_found)
            highest_found = found;

        vTaskDelay(pdMS_TO_TICKS(2000));    // espera parar antes de inverter
    }

    ESP_LOGI(MIN_PWM_TAG, "Sugestão de min_pwm_start (maior dos sentidos + 10%%): %.0f", highest_found * 1.1f);
}