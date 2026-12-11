#include <math.h>
#include "driver/mcpwm_prelude.h"
#include "esp_check.h"
#include "esp_log.h"
#include "config.h"
#include "motor.h"

static const char *TAG = "motor";
#define TICKS_PERIODO (MOTOR_PWM_RES_HZ / MOTOR_PWM_HZ)

#define SAL_PWM   (-1)
#define SAL_BAJO    0
#define SAL_ALTO    1

typedef struct {
    mcpwm_cmpr_handle_t cmp_in1, cmp_in2;
    mcpwm_gen_handle_t  gen_in1, gen_in2;
    int estado_in1, estado_in2;
} motor_t;

static motor_t s_motor[N_EJES];
static int       s_sentido[N_EJES];

static void config_generador(mcpwm_gen_handle_t gen, mcpwm_cmpr_handle_t cmp)
{
    mcpwm_generator_set_action_on_timer_event(gen,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(gen,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmp, MCPWM_GEN_ACTION_LOW));
}

static esp_err_t iniciar_uno(int eje, mcpwm_timer_handle_t timer, gpio_num_t in1, gpio_num_t in2)
{
    motor_t *m = &s_motor[eje];

    mcpwm_oper_handle_t oper;
    mcpwm_operator_config_t cfg_op = { .group_id = 0 };
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&cfg_op, &oper), TAG, "operador");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper, timer), TAG, "conectar timer");

    mcpwm_comparator_config_t cfg_cmp = { .flags.update_cmp_on_tez = true };
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper, &cfg_cmp, &m->cmp_in1), TAG, "cmp IN1");
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper, &cfg_cmp, &m->cmp_in2), TAG, "cmp IN2");

    mcpwm_generator_config_t g1 = { .gen_gpio_num = in1 };
    mcpwm_generator_config_t g2 = { .gen_gpio_num = in2 };
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper, &g1, &m->gen_in1), TAG, "gen IN1");
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper, &g2, &m->gen_in2), TAG, "gen IN2");
    config_generador(m->gen_in1, m->cmp_in1);
    config_generador(m->gen_in2, m->cmp_in2);

    mcpwm_generator_set_force_level(m->gen_in1, 0, true);
    mcpwm_generator_set_force_level(m->gen_in2, 0, true);
    m->estado_in1 = m->estado_in2 = SAL_BAJO;
    return ESP_OK;
}

esp_err_t motor_init(void)
{
    mcpwm_timer_handle_t timer;
    mcpwm_timer_config_t cfg = {
        .group_id      = 0,
        .clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = MOTOR_PWM_RES_HZ,
        .period_ticks  = TICKS_PERIODO,
        .count_mode    = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&cfg, &timer), TAG, "timer");
    static const gpio_num_t pines[3][2] = PINES_MOTOR;
    static const int canal[N_EJES] = CANAL_DE_JUNTA;
    static const int sentido_canal[3] = MOTOR_SENTIDO_CANAL;
    for (int j = 0; j < N_EJES; j++) {
        int c = canal[j] - 1;
        s_sentido[j] = sentido_canal[c];
        ESP_RETURN_ON_ERROR(iniciar_uno(j, timer, pines[c][0], pines[c][1]), TAG, "motor de J%d", j + 1);
        ESP_LOGI(TAG, "J%d -> motor M%d (GPIO%d/%d)", j + 1, c + 1, pines[c][0], pines[c][1]);
    }
    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer), TAG, "enable");
    return mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP);
}

static void salida(mcpwm_gen_handle_t gen, mcpwm_cmpr_handle_t cmp, int *estado, int ticks_alto)
{
    if (ticks_alto <= 0) {
        if (*estado != SAL_BAJO) { mcpwm_generator_set_force_level(gen, 0, true); *estado = SAL_BAJO; }
    } else if (ticks_alto >= TICKS_PERIODO) {
        if (*estado != SAL_ALTO) { mcpwm_generator_set_force_level(gen, 1, true); *estado = SAL_ALTO; }
    } else {
        mcpwm_comparator_set_compare_value(cmp, ticks_alto);
        if (*estado != SAL_PWM) { mcpwm_generator_set_force_level(gen, -1, true); *estado = SAL_PWM; }
    }
}

void motor_duty(int eje, float duty)
{
    motor_t *m = &s_motor[eje];
    duty *= s_sentido[eje];
    if (duty >  1.f) duty =  1.f;
    if (duty < -1.f) duty = -1.f;

    int ticks_pwm = (int)((1.f - fabsf(duty)) * TICKS_PERIODO + 0.5f);
    if (duty >= 0.f) {
        salida(m->gen_in1, m->cmp_in1, &m->estado_in1, TICKS_PERIODO);
        salida(m->gen_in2, m->cmp_in2, &m->estado_in2, ticks_pwm);
    } else {
        salida(m->gen_in1, m->cmp_in1, &m->estado_in1, ticks_pwm);
        salida(m->gen_in2, m->cmp_in2, &m->estado_in2, TICKS_PERIODO);
    }
}

void motor_frenar_todos(void)
{
    for (int i = 0; i < N_EJES; i++) motor_duty(i, 0.f);
}
