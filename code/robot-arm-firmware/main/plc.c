#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "config.h"
#include "control.h"
#include "registros.h"
#include "red.h"
#include "plc.h"

static const char *TAG = "plc";

static volatile bool s_modo, s_recolectando;
static bool s_obj_anterior, s_com_anterior;
static bool s_primera = true;

void plc_set_modo(bool activo)
{
    if (activo != s_modo) {
        s_primera = true;
        if (!activo) s_recolectando = false;
        ESP_LOGI(TAG, "modo PLC %s", activo ? "ACTIVADO: la faja manda los objetos" : "desactivado: robot independiente");
    }
    s_modo = activo;
}

bool plc_modo(void)                  { return s_modo; }
void plc_set_recolectando(bool si)   { s_recolectando = si && s_modo; }

bool plc_comunicacion_ok(void)
{
    uint16_t v = 0;
    reg_leer_input(IR_COMUNICACION, &v);
    return v != 0;
}

bool plc_objeto_detectado(void)
{
    if (!s_modo || !plc_comunicacion_ok()) return false;
    uint16_t v = 0;
    reg_leer_holding(HR_PLC_ENTRADAS, &v);
    return (v & PLC_IN_OBJETO) != 0;
}

void plc_actualizar_100ms(void)
{
    uint16_t bits = 0;
    if (s_modo) {
        estado_t e;
        control_get_estado(&e);
        if (e.habilitado)                bits |= ROBOT_MOTORES_ON;
        if (e.con_cero)                  bits |= ROBOT_POS_INICIAL;
        if (s_recolectando)              bits |= ROBOT_RECOLECTANDO;
        bits |= ROBOT_MODO_PLC;
        if (e.falla != FALLA_NINGUNA)    bits |= ROBOT_FALLA;
        if (e.mov != MOV_QUIETO)         bits |= ROBOT_MOVIENDO;
    }
    reg_set_input(IR_ESTADO_ROBOT, bits);

    bool com = plc_comunicacion_ok();
    if (s_modo && com != s_com_anterior)
        red_printf("# PLC %s\n", com ? "comunicando" : "SIN COMUNICACION: no llegan objetos de la faja");
    s_com_anterior = com;

    bool obj = plc_objeto_detectado();
    if (s_primera) { s_primera = false; s_obj_anterior = obj; return; }
    if (obj && !s_obj_anterior) {
        ESP_LOGI(TAG, "objeto detectado en la faja");
        red_json("{\"t\":\"ev\",\"tipo\":\"objeto\"}");
        red_texto("# PLC: objeto detectado en la faja\n");
    }
    s_obj_anterior = obj;
}

void plc_imprimir_estado(void)
{
    uint16_t ir9 = 0, hr3 = 0;
    reg_leer_input(IR_ESTADO_ROBOT, &ir9);
    reg_leer_holding(HR_PLC_ENTRADAS, &hr3);
    red_printf(" Modo PLC: %s   PLC: %s   objeto: %s   recolectando: %s   (IR9 = 0x%02X, HR3 = 0x%02X)\n",
               s_modo ? "SI" : "no (robot independiente)",
               plc_comunicacion_ok() ? "comunicando" : "sin comunicacion",
               (hr3 & PLC_IN_OBJETO) ? "SI" : "no", s_recolectando ? "SI" : "no", ir9, hr3);
}
