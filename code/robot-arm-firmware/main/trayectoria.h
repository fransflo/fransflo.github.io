#pragma once
#include <stdbool.h>

#ifndef N_EJES
#include "config.h"
#endif

typedef struct {
    float q0[N_EJES];
    float d[N_EJES];
    float v[N_EJES];
    float a[N_EJES];
    float T;
    float ta;
} trayectoria_t;

float tray_planear(trayectoria_t *tr, const float q0[N_EJES], const float q1[N_EJES],
                   const float vmax[N_EJES], const float amax[N_EJES], const bool activa[N_EJES]);

void tray_evaluar(const trayectoria_t *tr, float t, float pos[N_EJES], float vel[N_EJES]);
