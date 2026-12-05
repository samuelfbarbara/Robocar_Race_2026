#include "../../include/components/encoder.hpp"

static const char *ENCODER_TAG = "ENCODER";

Encoder::Encoder(const EncoderPinout& pinout) : pinout_(pinout) {}

pcnt_unit_handle_t Encoder::init_encoder() {

    ESP_LOGI(ENCODER_TAG, "Inicializando encoder para os pinos %d e %d...", pinout_.encoder_chan_a, pinout_.encoder_chan_b);

    pcnt_unit_handle_t side_handler = NULL;

    // Define o planejamento do gerente da contagem do PCNT
    pcnt_unit_config_t unit_config{};
    unit_config.low_limit = EncoderConfig::PCNT_LOW_LIMIT;
    unit_config.high_limit = EncoderConfig::PCNT_HIGH_LIMIT;
    unit_config.flags.accum_count = 1;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &side_handler));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(side_handler, EncoderConfig::PCNT_LOW_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(side_handler, EncoderConfig::PCNT_HIGH_LIMIT));

    // Filtro de ruído
    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000, // Filtra qualquer pulso menor que 1000 nanosegundos (1us)
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(side_handler, &filter_config));

    // Definindo ambos os canais para implementar uma decodificação de quadratura x4
    // Configuração do canal A
    pcnt_chan_config_t chan_a_config{};
    chan_a_config.edge_gpio_num = pinout_.encoder_chan_a;
    chan_a_config.level_gpio_num = pinout_.encoder_chan_b;
    pcnt_channel_handle_t encoder_chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(side_handler, &chan_a_config, &encoder_chan_a)); // Cria o Canal A

    // Configuração do canal B
    pcnt_chan_config_t chan_b_config{};
    chan_b_config.edge_gpio_num = pinout_.encoder_chan_b;
    chan_b_config.level_gpio_num = pinout_.encoder_chan_a;
    pcnt_channel_handle_t encoder_chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(side_handler, &chan_b_config, &encoder_chan_b)); // Cria o Canal B

    // Define a lógica de contagem
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(encoder_chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(encoder_chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(encoder_chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(encoder_chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // Inicia o hardware do PCNT
    ESP_ERROR_CHECK(pcnt_unit_enable(side_handler));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(side_handler));
    ESP_ERROR_CHECK(pcnt_unit_start(side_handler));

    ESP_LOGI(ENCODER_TAG, "Sucesso!");

    return side_handler;
}

// Função para obter a variação de contagem atual (velocidade)
int Encoder::get_encoder_vel(pcnt_unit_handle_t handler) {

    if(handler == NULL) {

        ESP_LOGE(ENCODER_TAG, "Handler do encoder nulo!");
        return 0;
    }

    int count = 0; // Definindo variável temporária para armazenar a contagem

    esp_err_t ret = pcnt_unit_get_count(handler, &count);

    if(ret != ESP_OK)
        ESP_LOGE(ENCODER_TAG, "Falha ao ler o encoder %c", pinout_.chan_code);

    return count;
}

// Função para obter a contagem atual (posição)
int Encoder::get_encoder_position(pcnt_unit_handle_t handler) {

    if(handler == NULL) {

        ESP_LOGE(ENCODER_TAG, "Handler do encoder nulo!");
        return 0;
    }

    int count = 0; // Definindo variável temporária para armazenar a contagem

    esp_err_t ret = pcnt_unit_get_count(handler, &count);

    if(ret != ESP_OK)
        ESP_LOGE(ENCODER_TAG, "Falha ao ler o encoder %c", pinout_.chan_code);


    return count;
}
