#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "registros.h"

static const char *TAG = "registros";

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint16_t s_hr[N_HOLDING];
static uint16_t s_ir[N_INPUT];
static int64_t  s_t_ultimo_hb;

bool reg_leer_holding(uint16_t dir, uint16_t *valor)
{
    if (dir >= N_HOLDING) return false;
    taskENTER_CRITICAL(&s_lock); *valor = s_hr[dir]; taskEXIT_CRITICAL(&s_lock);
    return true;
}

bool reg_leer_input(uint16_t dir, uint16_t *valor)
{
    if (dir >= N_INPUT) return false;
    taskENTER_CRITICAL(&s_lock); *valor = s_ir[dir]; taskEXIT_CRITICAL(&s_lock);
    return true;
}

bool reg_escribir_holding(uint16_t dir, uint16_t valor)
{
    if (dir >= N_HOLDING) return false;
    taskENTER_CRITICAL(&s_lock);
    uint16_t anterior = s_hr[dir];
    s_hr[dir] = valor;
    s_ir[IR_ESCRITURAS]++;
    if (dir == HR_HEARTBEAT && valor != anterior) {
        s_t_ultimo_hb = esp_timer_get_time();
        s_ir[IR_HEARTBEAT] = valor;
    }
    if (dir == HR_ECO) s_ir[IR_ECO] = valor;
    taskEXIT_CRITICAL(&s_lock);

    if (valor == anterior || dir == HR_HEARTBEAT) return true;

    if (dir == HR_PLC_ENTRADAS) return true;

    if (dir == HR_SALIDAS_PLC) {
        for (int b = 0; b < N_MOTORES; b++) {
            bool ahora = (valor >> b) & 1, antes = (anterior >> b) & 1;
            if (ahora != antes)
                ESP_LOGI(TAG, "PLC confirma: motor %d %s", b + 1, ahora ? "ENCENDIDO" : "APAGADO");
        }
    } else {
        ESP_LOGI(TAG, "HR%u = %u  (antes %u)", dir, valor, anterior);
    }
    return true;
}

void reg_orden_motor(int motor, bool encender)
{
    if (motor < 1 || motor > N_MOTORES) return;
    uint16_t bit = 1u << (motor - 1);
    taskENTER_CRITICAL(&s_lock);
    if (encender) s_ir[IR_ORDENES] |= bit;
    else          s_ir[IR_ORDENES] &= ~bit;
    taskEXIT_CRITICAL(&s_lock);
}

void reg_ordenes_todas(bool encender)
{
    reg_set_input(IR_ORDENES, encender ? (1u << N_MOTORES) - 1 : 0);
}

uint16_t reg_ordenes(void)     { uint16_t v; reg_leer_input(IR_ORDENES, &v); return v; }
uint16_t reg_salidas_plc(void) { uint16_t v; reg_leer_holding(HR_SALIDAS_PLC, &v); return v; }

void reg_set_input(uint16_t dir, uint16_t valor)
{
    if (dir >= N_INPUT) return;
    taskENTER_CRITICAL(&s_lock); s_ir[dir] = valor; taskEXIT_CRITICAL(&s_lock);
}

void reg_contar_peticion(void)
{
    taskENTER_CRITICAL(&s_lock); s_ir[IR_PETICIONES]++; taskEXIT_CRITICAL(&s_lock);
}

void reg_set_clientes(int n) { reg_set_input(IR_CLIENTES, (uint16_t)n); }

void reg_actualizar_100ms(void)
{
    int64_t ahora = esp_timer_get_time();
    static bool com_anterior = false;

    taskENTER_CRITICAL(&s_lock);
    s_ir[IR_CONTADOR]++;
    s_ir[IR_UPTIME] = (uint16_t)(ahora / 1000000);
    bool com = s_t_ultimo_hb != 0 && (ahora - s_t_ultimo_hb) < (int64_t)HEARTBEAT_MS * 1000;
    s_ir[IR_COMUNICACION] = com;
    taskEXIT_CRITICAL(&s_lock);

    if (com && !com_anterior)  ESP_LOGI(TAG, "heartbeat OK: el cliente esta comunicando");
    if (!com && com_anterior)  ESP_LOGW(TAG, "heartbeat PERDIDO: el cliente no escribe HR0 hace mas de %d ms", HEARTBEAT_MS);
    com_anterior = com;
}
