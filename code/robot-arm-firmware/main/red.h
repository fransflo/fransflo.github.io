#pragma once
#include <stdbool.h>

void red_wifi_iniciar(void);
void red_iniciar(void);

bool red_conectado(void);
void red_imprimir_estado(void);

void red_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void red_texto(const char *s);

void red_json(const char *json);
void red_enviar_cfg(void);
