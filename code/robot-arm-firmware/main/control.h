#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "trayectoria.h"

typedef enum {
    MODO_LIBRE = 0,
    MODO_POS   = 1,
    MODO_DUTY  = 2,
} modo_t;

typedef enum {
    MOV_QUIETO = 0,
    MOV_TRAY,
    MOV_FRENANDO,
} mov_t;

typedef enum {
    FALLA_NINGUNA = 0,
    FALLA_SEGUIM_1 = 1, FALLA_SEGUIM_2, FALLA_SEGUIM_3,
    FALLA_SOBRECARGA = 4,
    FALLA_LIMITE_1 = 5, FALLA_LIMITE_2, FALLA_LIMITE_3,
} falla_t;

typedef enum {
    IR_OK = 0,
    IR_APAGADO,
    IR_SIN_CERO,
    IR_FALLA,
    IR_OCUPADO,
    IR_YA_ESTA,
} ir_res_t;

typedef struct {
    float kp_pos, kp_vel, ki_vel, kff_vel;
} ganancias_t;

typedef struct {
    bool     habilitado, con_cero;
    falla_t  falla;
    mov_t    mov;
    uint32_t id_hecho;
    float    t_mov, T_mov;
    modo_t   modo[N_EJES];
    float    objetivo[N_EJES];
    float    ref_pos[N_EJES];
    float    ref_vel[N_EJES];
    float    pos[N_EJES];
    float    vel[N_EJES];
    float    duty[N_EJES];
    float    err_max[N_EJES];
    int32_t  cuentas[N_EJES];
    bool     en_limite[N_EJES];
    float    servo;
    uint32_t ciclos;
    uint32_t calc_max_us, jitter_max_us;
} estado_t;

void control_iniciar(void);

void     control_habilitar(bool si);
ir_res_t control_ir(const float q[N_EJES], float *T, uint32_t *id);
void     control_parar(void);
void     control_duty(int junta, float duty);
void     control_servo(float grados);
void     control_poner_cero(const float pose[N_EJES]);
void     control_reset_falla(void);
void     control_set_ganancias(int junta, const ganancias_t *g);
void     control_get_ganancias(int junta, ganancias_t *g);
void     control_set_limites(int junta, float vmax, float amax);
void     control_get_limites(int junta, float *vmax, float *amax);

void        control_get_estado(estado_t *e);
const char *control_texto_falla(falla_t f);
bool        control_junta_activa(int junta);
float       control_lim_min(int junta);
float       control_lim_max(int junta);
