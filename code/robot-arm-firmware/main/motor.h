#pragma once
#include "esp_err.h"

esp_err_t motor_init(void);
void      motor_duty(int junta, float duty);
void      motor_frenar_todos(void);
