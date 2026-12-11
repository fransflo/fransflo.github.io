#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "encoder.h"
#include "motor.h"
#include "servo.h"
#include "control.h"

static const char *TAG = "control";

#define SERVO_CADA      20
#define VENTANA_STATS   5000

static const float s_trans[N_EJES]    = TRANSMISION;
static const float s_n_caja[N_EJES]   = N_CAJA_MOTOR;
static const int   s_activa_i[N_EJES] = JUNTA_ACTIVA;
static const int   s_sentido[N_EJES]  = SENTIDO_JUNTA;
static const float s_lim_min[N_EJES]  = LIM_MIN;
static const float s_lim_max[N_EJES]  = LIM_MAX;

typedef struct {
    bool          habilitar;
    bool          pedir_cero, pedir_reset, pedir_parar;
    float         pose_cero[N_EJES];
    uint32_t      id_mov;
    trayectoria_t tray;
    modo_t        modo[N_EJES];
    float         duty[N_EJES];
    float         servo;
    ganancias_t   gan[N_EJES];
    float         vmax[N_EJES], amax[N_EJES];
} pedidos_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static pedidos_t    s_ped;
static estado_t     s_est;

typedef struct {
    int32_t c_cero;
    float   q_cero;
    int32_t hist[VENTANA_VEL];
    float   pos, vel;
    float   vel_motor;
    float   ref_pos, ref_vel;
    float   integ;
    float   duty;
    modo_t  modo_ant;
} eje_t;

static TaskHandle_t s_tarea;
static eje_t        s_eje[N_EJES];

static inline float limitar(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float rampa(float x, float objetivo, float paso)
{
    return x + limitar(objetivo - x, -paso, paso);
}

static void eje_reiniciar(eje_t *e)
{
    e->ref_pos = e->pos;
    e->ref_vel = 0.f;
    e->integ   = 0.f;
    e->duty    = 0.f;
}

static float pi_velocidad(eje_t *e, const ganancias_t *g, float v_ref_motor)
{
    float err = v_ref_motor - e->vel_motor;
    float u   = g->kff_vel * v_ref_motor + g->kp_vel * err + e->integ;
    bool saturado = fabsf(u) >= DUTY_MAX;
    if (!saturado || (err * u) < 0.f)
        e->integ = limitar(e->integ + g->ki_vel * err * DT, -DUTY_MAX, DUTY_MAX);
    return limitar(u, -DUTY_MAX, DUTY_MAX);
}

static bool IRAM_ATTR al_tick(gptimer_handle_t t, const gptimer_alarm_event_data_t *ev, void *ctx)
{
    BaseType_t despertar = pdFALSE;
    vTaskNotifyGiveFromISR(s_tarea, &despertar);
    return despertar == pdTRUE;
}

static void tarea_control(void *arg)
{
    s_tarea = xTaskGetCurrentTaskHandle();

    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(encoder_init());
    ESP_ERROR_CHECK(servo_init());
    motor_frenar_todos();

    gpio_config_t dbg = { .pin_bit_mask = 1ULL << PIN_DEBUG, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&dbg);

    gptimer_handle_t timer;
    gptimer_config_t cfg_t = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
                               .resolution_hz = 1000000 };
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg_t, &timer));
    gptimer_alarm_config_t alarma = { .alarm_count = PERIODO_US, .reload_count = 0,
                                      .flags.auto_reload_on_alarm = true };
    gptimer_event_callbacks_t cb = { .on_alarm = al_tick };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cb, NULL));
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarma));
    ESP_ERROR_CHECK(gptimer_enable(timer));

    esp_task_wdt_add(NULL);
    ESP_LOGI(TAG, "lazo a %d Hz en el nucleo %d", 1000000 / PERIODO_US, xPortGetCoreID());
    ESP_ERROR_CHECK(gptimer_start(timer));

    pedidos_t ped;
    estado_t  est;
    memset(&est, 0, sizeof est);
    trayectoria_t tray;
    memset(&tray, 0, sizeof tray);
    uint32_t id_actual = 0;
    float    t_mov = 0.f;
    bool     habilitado_ant = false;
    float    servo_actual = SERVO_INICIO;
    int      sobrecargas = 0, i_hist = 0;
    int64_t  t_ant = esp_timer_get_time();
    const float alfa_vel = 1.f - expf(-2.f * (float)M_PI * FILTRO_VEL_HZ * DT);

    for (;;) {
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        int64_t t0 = esp_timer_get_time();
        gpio_set_level(PIN_DEBUG, 1);

        uint32_t jitter = (uint32_t)llabs((t0 - t_ant) - PERIODO_US);
        t_ant = t0;
        if (jitter > est.jitter_max_us) est.jitter_max_us = jitter;
        sobrecargas = (ticks == 1) ? 0 : sobrecargas + 1;

        taskENTER_CRITICAL(&s_lock);
        ped = s_ped;
        s_ped.pedir_cero = s_ped.pedir_reset = s_ped.pedir_parar = false;
        taskEXIT_CRITICAL(&s_lock);

        for (int i = 0; i < N_EJES; i++) {
            eje_t *e = &s_eje[i];
            int32_t c = s_sentido[i] * encoder_cuentas(i);
            int32_t c_vieja = e->hist[i_hist];
            e->hist[i_hist] = c;
            const float grados_cuenta = 360.0f / (PULSOS_X_FLANCOS * s_n_caja[i]);
            float v_cruda = (c - c_vieja) * grados_cuenta / (VENTANA_VEL * DT);
            e->vel_motor += alfa_vel * (v_cruda - e->vel_motor);
            e->vel = e->vel_motor / s_trans[i];
            e->pos = e->q_cero + (c - e->c_cero) * grados_cuenta / s_trans[i];
            est.cuentas[i] = c;
        }
        i_hist = (i_hist + 1) % VENTANA_VEL;

        if (ped.pedir_cero) {
            for (int i = 0; i < N_EJES; i++) {
                s_eje[i].c_cero = est.cuentas[i];
                s_eje[i].q_cero = ped.pose_cero[i];
                s_eje[i].pos    = ped.pose_cero[i];
                eje_reiniciar(&s_eje[i]);
            }
            est.con_cero = true;
            est.mov = MOV_QUIETO;
            for (int i = 0; i < N_EJES; i++) { tray.q0[i] = ped.pose_cero[i]; tray.d[i] = 0.f; }
        }
        if (ped.pedir_reset) { est.falla = FALLA_NINGUNA; sobrecargas = 0; }
        if (sobrecargas > 5) est.falla = FALLA_SOBRECARGA;

        if (est.con_cero && ped.habilitar && est.falla == FALLA_NINGUNA) {
            for (int i = 0; i < N_EJES; i++) {
                if (!s_activa_i[i] || ped.modo[i] != MODO_POS) continue;
                if (s_eje[i].pos > s_lim_max[i] + MARGEN_LIMITE ||
                    s_eje[i].pos < s_lim_min[i] - MARGEN_LIMITE) {
                    est.falla = (falla_t)(FALLA_LIMITE_1 + i);
                    break;
                }
            }
        }

        bool habilitado = ped.habilitar && est.falla == FALLA_NINGUNA;
        if (habilitado && !habilitado_ant)
            for (int i = 0; i < N_EJES; i++) eje_reiniciar(&s_eje[i]);
        if (!habilitado) {
            est.mov = MOV_QUIETO;
            for (int i = 0; i < N_EJES; i++) { tray.q0[i] = s_eje[i].pos; tray.d[i] = 0.f; }
        }

        for (int i = 0; i < N_EJES; i++) {
            eje_t *e = &s_eje[i];
            modo_t modo = (habilitado && s_activa_i[i]) ? ped.modo[i] : MODO_LIBRE;
            if (modo != e->modo_ant) {
                eje_reiniciar(e);
                tray.q0[i] = e->pos;
                tray.d[i]  = 0.f;
                tray.v[i]  = 0.f;
                tray.a[i]  = 0.f;
            }
            e->modo_ant = modo;
        }

        if (habilitado && ped.id_mov != id_actual) {
            id_actual = ped.id_mov;
            if (est.mov == MOV_QUIETO && est.con_cero) {
                tray = ped.tray;
                for (int i = 0; i < N_EJES; i++) {
                    tray.q0[i] = s_eje[i].ref_pos;
                    est.err_max[i] = 0.f;
                }
                t_mov = 0.f;
                est.T_mov = tray.T;
                est.mov = MOV_TRAY;
            } else {
                est.id_hecho = id_actual;
            }
        }
        if (ped.pedir_parar && est.mov == MOV_TRAY) est.mov = MOV_FRENANDO;

        if (est.mov == MOV_TRAY) {
            t_mov += DT;
            float p[N_EJES], v[N_EJES];
            tray_evaluar(&tray, t_mov, p, v);
            for (int i = 0; i < N_EJES; i++) {
                if (!s_activa_i[i]) continue;
                s_eje[i].ref_pos = p[i];
                s_eje[i].ref_vel = v[i];
            }
            if (t_mov >= tray.T) {
                for (int i = 0; i < N_EJES; i++) s_eje[i].ref_vel = 0.f;
                est.mov = MOV_QUIETO;
                est.id_hecho = id_actual;
            }
        } else if (est.mov == MOV_FRENANDO) {
            bool quieto = true;
            for (int i = 0; i < N_EJES; i++) {
                eje_t *e = &s_eje[i];
                e->ref_vel = rampa(e->ref_vel, 0.f, ped.amax[i] * DT);
                e->ref_pos = limitar(e->ref_pos + e->ref_vel * DT, s_lim_min[i], s_lim_max[i]);
                if (e->ref_vel != 0.f) quieto = false;
            }
            if (quieto) {
                est.mov = MOV_QUIETO;
                for (int i = 0; i < N_EJES; i++) { tray.q0[i] = s_eje[i].ref_pos; tray.d[i] = 0.f; }
            }
        }
        est.t_mov = t_mov;

        for (int i = 0; i < N_EJES; i++) {
            eje_t *e = &s_eje[i];
            const ganancias_t *g = &ped.gan[i];
            modo_t modo = e->modo_ant;

            const float integ_ant = e->integ;
            switch (modo) {
            case MODO_POS: {
                float err = e->ref_pos - e->pos;
                float v_ref_junta = e->ref_vel + g->kp_pos * err;
                e->duty = pi_velocidad(e, g, v_ref_junta * s_trans[i]);
                if (fabsf(err) > est.err_max[i]) est.err_max[i] = fabsf(err);
                if (ERROR_SEGUIM_MAX > 0.f && fabsf(err) > ERROR_SEGUIM_MAX &&
                    est.falla == FALLA_NINGUNA)
                    est.falla = (falla_t)(FALLA_SEGUIM_1 + i);
                break;
            }
            case MODO_DUTY: {
                e->duty = limitar(ped.duty[i], -DUTY_MAX, DUTY_MAX);
                e->ref_pos = e->pos;
                e->ref_vel = 0.f;
                break;
            }
            case MODO_LIBRE:
            default:
                eje_reiniciar(e);
                break;
            }

            est.en_limite[i] = est.con_cero &&
                               ((e->pos >= s_lim_max[i] && e->duty > 0.f) ||
                                (e->pos <= s_lim_min[i] && e->duty < 0.f));
            if (est.en_limite[i]) {
                e->duty  = 0.f;
                e->integ = integ_ant;
            }
        }

        bool ok = est.falla == FALLA_NINGUNA;
        for (int i = 0; i < N_EJES; i++)
            motor_duty(i, ok ? s_sentido[i] * s_eje[i].duty : 0.f);

        if ((est.ciclos % SERVO_CADA) == 0 && ok) {
            servo_actual = rampa(servo_actual, ped.servo, SERVO_VEL_MAX * DT * SERVO_CADA);
            servo_grados(servo_actual);
        }
        habilitado_ant = habilitado;

        est.habilitado = habilitado;
        est.servo = servo_actual;
        for (int i = 0; i < N_EJES; i++) {
            est.modo[i]     = (habilitado && s_activa_i[i]) ? ped.modo[i] : MODO_LIBRE;
            est.objetivo[i] = tray.q0[i] + tray.d[i];
            est.ref_pos[i]  = s_eje[i].ref_pos;
            est.ref_vel[i]  = s_eje[i].ref_vel;
            est.pos[i]      = s_eje[i].pos;
            est.vel[i]      = s_eje[i].vel;
            est.duty[i]     = ok ? s_eje[i].duty : 0.f;
        }
        est.ciclos++;
        uint32_t calc = (uint32_t)(esp_timer_get_time() - t0);
        if (calc > est.calc_max_us) est.calc_max_us = calc;

        taskENTER_CRITICAL(&s_lock);
        s_est = est;
        taskEXIT_CRITICAL(&s_lock);

        if ((est.ciclos % VENTANA_STATS) == 0) { est.calc_max_us = 0; est.jitter_max_us = 0; }

        esp_task_wdt_reset();
        gpio_set_level(PIN_DEBUG, 0);
    }
}

void control_iniciar(void)
{
    static const ganancias_t g0[N_EJES] = GAN_INICIALES;
    static const float vmax[N_EJES] = VMAX_JUNTA, amax[N_EJES] = AMAX_JUNTA;
    memset(&s_ped, 0, sizeof s_ped);
    memcpy(s_ped.gan, g0, sizeof g0);
    memcpy(s_ped.vmax, vmax, sizeof vmax);
    memcpy(s_ped.amax, amax, sizeof amax);
    for (int i = 0; i < N_EJES; i++) s_ped.modo[i] = MODO_POS;
    s_ped.servo = SERVO_INICIO;
    xTaskCreatePinnedToCore(tarea_control, "control", 4096, NULL, PRIO_CONTROL, NULL, NUCLEO_CONTROL);
}

void control_habilitar(bool si)
{
    taskENTER_CRITICAL(&s_lock);
    s_ped.habilitar = si;
    for (int i = 0; i < N_EJES; i++) { s_ped.modo[i] = MODO_POS; s_ped.duty[i] = 0.f; }
    taskEXIT_CRITICAL(&s_lock);
}

ir_res_t control_ir(const float q[N_EJES], float *T, uint32_t *id)
{
    estado_t e;
    control_get_estado(&e);
    if (!e.habilitado) return e.falla != FALLA_NINGUNA ? IR_FALLA : IR_APAGADO;
    if (!e.con_cero)   return IR_SIN_CERO;
    if (e.mov != MOV_QUIETO) return IR_OCUPADO;

    float q1[N_EJES], vmax[N_EJES], amax[N_EJES];
    bool  activa[N_EJES];
    taskENTER_CRITICAL(&s_lock);
    memcpy(vmax, s_ped.vmax, sizeof vmax);
    memcpy(amax, s_ped.amax, sizeof amax);
    taskEXIT_CRITICAL(&s_lock);
    for (int i = 0; i < N_EJES; i++) {
        q1[i] = limitar(q[i], s_lim_min[i], s_lim_max[i]);
        activa[i] = s_activa_i[i] != 0;
    }

    trayectoria_t tr;
    float dur = tray_planear(&tr, e.ref_pos, q1, vmax, amax, activa);
    if (T) *T = dur;
    if (dur <= 0.f) return IR_YA_ESTA;

    taskENTER_CRITICAL(&s_lock);
    s_ped.tray = tr;
    for (int i = 0; i < N_EJES; i++) s_ped.modo[i] = MODO_POS;
    uint32_t nuevo = ++s_ped.id_mov;
    taskEXIT_CRITICAL(&s_lock);
    if (id) *id = nuevo;
    return IR_OK;
}

void control_parar(void)
{
    taskENTER_CRITICAL(&s_lock); s_ped.pedir_parar = true; taskEXIT_CRITICAL(&s_lock);
}

void control_duty(int junta, float duty)
{
    if (junta < 0 || junta >= N_EJES) return;
    taskENTER_CRITICAL(&s_lock);
    if (!s_ped.habilitar) {
        s_ped.habilitar = true;
        for (int i = 0; i < N_EJES; i++) s_ped.modo[i] = MODO_LIBRE;
    }
    s_ped.modo[junta] = MODO_DUTY;
    s_ped.duty[junta] = duty;
    taskEXIT_CRITICAL(&s_lock);
}

void control_servo(float grados)
{
    taskENTER_CRITICAL(&s_lock); s_ped.servo = grados; taskEXIT_CRITICAL(&s_lock);
}

void control_poner_cero(const float pose[N_EJES])
{
    taskENTER_CRITICAL(&s_lock);
    memcpy(s_ped.pose_cero, pose, sizeof s_ped.pose_cero);
    s_ped.pedir_cero = true;
    taskEXIT_CRITICAL(&s_lock);
}

void control_reset_falla(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_ped.pedir_reset = true;
    s_ped.habilitar   = false;
    taskEXIT_CRITICAL(&s_lock);
}

void control_set_ganancias(int j, const ganancias_t *g)
{
    if (j < 0 || j >= N_EJES) return;
    taskENTER_CRITICAL(&s_lock); s_ped.gan[j] = *g; taskEXIT_CRITICAL(&s_lock);
}

void control_get_ganancias(int j, ganancias_t *g)
{
    if (j < 0 || j >= N_EJES) return;
    taskENTER_CRITICAL(&s_lock); *g = s_ped.gan[j]; taskEXIT_CRITICAL(&s_lock);
}

void control_set_limites(int j, float vmax, float amax)
{
    if (j < 0 || j >= N_EJES) return;
    taskENTER_CRITICAL(&s_lock); s_ped.vmax[j] = vmax; s_ped.amax[j] = amax; taskEXIT_CRITICAL(&s_lock);
}

void control_get_limites(int j, float *vmax, float *amax)
{
    if (j < 0 || j >= N_EJES) return;
    taskENTER_CRITICAL(&s_lock); *vmax = s_ped.vmax[j]; *amax = s_ped.amax[j]; taskEXIT_CRITICAL(&s_lock);
}

void control_get_estado(estado_t *e)
{
    taskENTER_CRITICAL(&s_lock); *e = s_est; taskEXIT_CRITICAL(&s_lock);
}

bool  control_junta_activa(int j) { return j >= 0 && j < N_EJES && s_activa_i[j]; }
float control_lim_min(int j)      { return s_lim_min[j]; }
float control_lim_max(int j)      { return s_lim_max[j]; }

const char *control_texto_falla(falla_t f)
{
    switch (f) {
    case FALLA_NINGUNA:    return "ninguna";
    case FALLA_SEGUIM_1:   return "error de seguimiento en J1 (base)";
    case FALLA_SEGUIM_2:   return "error de seguimiento en J2 (hombro)";
    case FALLA_SEGUIM_3:   return "error de seguimiento en J3 (codo)";
    case FALLA_LIMITE_1:   return "J1 (base) se paso del limite";
    case FALLA_LIMITE_2:   return "J2 (hombro) se paso del limite";
    case FALLA_LIMITE_3:   return "J3 (codo) se paso del limite";
    case FALLA_SOBRECARGA: return "el lazo no cumple su periodo";
    default:               return "?";
    }
}
