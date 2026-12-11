#pragma once
#include <stdbool.h>

void plc_set_modo(bool activo);
bool plc_modo(void);
void plc_set_recolectando(bool si);
bool plc_objeto_detectado(void);
bool plc_comunicacion_ok(void);

void plc_actualizar_100ms(void);
void plc_imprimir_estado(void);
