#include "driver/pulse_cnt.h"
#include "esp_check.h"
#include "esp_log.h"
#include "config.h"
#include "encoder.h"

#define LIMITE_PCNT 30000

static const char *TAG = "encoder";
static pcnt_unit_handle_t s_unidad[N_EJES];
static int s_sentido[N_EJES];

static esp_err_t iniciar_uno(int eje, gpio_num_t pin_a, gpio_num_t pin_b)
{
    pcnt_unit_config_t cfg = {
        .low_limit  = -LIMITE_PCNT,
        .high_limit =  LIMITE_PCNT,
        .flags.accum_count = 1,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&cfg, &s_unidad[eje]), TAG, "unidad");

    pcnt_glitch_filter_config_t filtro = { .max_glitch_ns = 10000 };
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(s_unidad[eje], &filtro), TAG, "filtro");

    pcnt_chan_config_t cfg_a = { .edge_gpio_num = pin_a, .level_gpio_num = pin_b };
    pcnt_chan_config_t cfg_b = { .edge_gpio_num = pin_b, .level_gpio_num = pin_a };
    pcnt_channel_handle_t ch_a, ch_b;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_unidad[eje], &cfg_a, &ch_a), TAG, "canal A");
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_unidad[eje], &cfg_b, &ch_b), TAG, "canal B");

    pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    gpio_pullup_en(pin_a);
    gpio_pullup_en(pin_b);

    pcnt_unit_add_watch_point(s_unidad[eje],  LIMITE_PCNT);
    pcnt_unit_add_watch_point(s_unidad[eje], -LIMITE_PCNT);

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(s_unidad[eje]), TAG, "enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(s_unidad[eje]), TAG, "clear");
    return pcnt_unit_start(s_unidad[eje]);
}

esp_err_t encoder_init(void)
{
    static const gpio_num_t pines[3][2] = PINES_ENC;
    static const int canal[N_EJES] = CANAL_DE_JUNTA;
    static const int sentido_canal[3] = ENC_SENTIDO_CANAL;
    for (int j = 0; j < N_EJES; j++) {
        int c = canal[j] - 1;
        s_sentido[j] = sentido_canal[c];
        ESP_RETURN_ON_ERROR(iniciar_uno(j, pines[c][0], pines[c][1]), TAG, "encoder de J%d", j + 1);
        ESP_LOGI(TAG, "J%d -> encoder ENC%d (GPIO%d/%d)", j + 1, c + 1, pines[c][0], pines[c][1]);
    }
    return ESP_OK;
}

int32_t encoder_cuentas(int eje)
{
    int valor = 0;
    pcnt_unit_get_count(s_unidad[eje], &valor);
    return s_sentido[eje] * valor;
}
