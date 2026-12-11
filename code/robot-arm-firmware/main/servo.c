#include "driver/ledc.h"
#include "esp_check.h"
#include "config.h"
#include "servo.h"

#define SERVO_HZ       50
#define SERVO_BITS     LEDC_TIMER_14_BIT
#define SERVO_PERIODO_US (1000000 / SERVO_HZ)

static const char *TAG = "servo";

esp_err_t servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = SERVO_BITS,
        .freq_hz         = SERVO_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "timer");

    ledc_channel_config_t canal = {
        .gpio_num   = PIN_SERVO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&canal), TAG, "canal");
    servo_grados(SERVO_INICIO);
    return ESP_OK;
}

void servo_grados(float grados)
{
    if (grados < 0.f) grados = 0.f;
    if (grados > SERVO_GRADOS_MAX) grados = SERVO_GRADOS_MAX;

    float us = SERVO_US_MIN + (SERVO_US_MAX - SERVO_US_MIN) * grados / SERVO_GRADOS_MAX;
    uint32_t duty = (uint32_t)(us * (1u << SERVO_BITS) / SERVO_PERIODO_US);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
