#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "config.h"

enum { HR_HEARTBEAT = 0, HR_ECO = 1, HR_SALIDAS_PLC = 2, HR_PLC_ENTRADAS = 3 };
enum { IR_CONTADOR = 0, IR_ECO, IR_HEARTBEAT, IR_COMUNICACION, IR_ESCRITURAS,
       IR_PETICIONES, IR_CLIENTES, IR_UPTIME, IR_ORDENES, IR_ESTADO_ROBOT };

#define PLC_IN_OBJETO        (1u << 0)
#define PLC_IN_FAJA          (1u << 1)
#define ROBOT_MOTORES_ON     (1u << 0)
#define ROBOT_POS_INICIAL    (1u << 1)
#define ROBOT_RECOLECTANDO   (1u << 2)
#define ROBOT_MODO_PLC       (1u << 3)
#define ROBOT_FALLA          (1u << 4)
#define ROBOT_MOVIENDO       (1u << 5)

#define N_MOTORES 8

bool reg_leer_holding(uint16_t dir, uint16_t *valor);
bool reg_escribir_holding(uint16_t dir, uint16_t valor);
bool reg_leer_input(uint16_t dir, uint16_t *valor);

void reg_set_input(uint16_t dir, uint16_t valor);
void reg_contar_peticion(void);
void reg_set_clientes(int n);

void     reg_orden_motor(int motor, bool encender);
void     reg_ordenes_todas(bool encender);
uint16_t reg_ordenes(void);
uint16_t reg_salidas_plc(void);

void reg_actualizar_100ms(void);
