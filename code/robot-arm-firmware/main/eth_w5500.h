#pragma once
#include <stdbool.h>
#include "esp_err.h"

esp_err_t eth_iniciar(void);

bool eth_cable_conectado(void);
bool eth_con_ip(void);
void eth_imprimir_info(void);
