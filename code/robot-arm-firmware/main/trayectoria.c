#include <math.h>
#include <string.h>
#include "trayectoria.h"

float tray_planear(trayectoria_t *tr, const float q0[N_EJES], const float q1[N_EJES],
                   const float vmax[N_EJES], const float amax[N_EJES], const bool activa[N_EJES])
{
    memset(tr, 0, sizeof *tr);
    float T = 0.f, ta = 0.f;

    for (int i = 0; i < N_EJES; i++) {
        tr->q0[i] = q0[i];
        tr->d[i]  = activa[i] ? q1[i] - q0[i] : 0.f;
        float D = fabsf(tr->d[i]);
        if (D < 1e-4f) { tr->d[i] = 0.f; continue; }
        float ta_i, T_i;
        if (D >= vmax[i] * vmax[i] / amax[i]) {
            ta_i = vmax[i] / amax[i];
            T_i  = D / vmax[i] + ta_i;
        } else {
            ta_i = sqrtf(D / amax[i]);
            T_i  = 2.f * ta_i;
        }
        if (T_i  > T)  T  = T_i;
        if (ta_i > ta) ta = ta_i;
    }
    if (T <= 0.f) return 0.f;
    if (T < 2.f * ta) T = 2.f * ta;

    float k = 1.f;
    for (int i = 0; i < N_EJES; i++) {
        float D = fabsf(tr->d[i]);
        if (D == 0.f) continue;
        float v = D / (T - ta);
        float a = v / ta;
        float kv = v / vmax[i];
        float ka = sqrtf(a / amax[i]);
        if (kv > k) k = kv;
        if (ka > k) k = ka;
    }
    if (T * k < T_MIN_MOV) k = T_MIN_MOV / T;
    T *= k;
    ta *= k;

    for (int i = 0; i < N_EJES; i++) {
        float D = fabsf(tr->d[i]);
        tr->v[i] = (D > 0.f) ? D / (T - ta) : 0.f;
        tr->a[i] = (D > 0.f) ? tr->v[i] / ta : 0.f;
    }
    tr->T  = T;
    tr->ta = ta;
    return T;
}

void tray_evaluar(const trayectoria_t *tr, float t, float pos[N_EJES], float vel[N_EJES])
{
    const float T = tr->T, ta = tr->ta;
    if (t < 0.f) t = 0.f;
    if (t > T)   t = T;

    for (int i = 0; i < N_EJES; i++) {
        float s, sv;
        const float a = tr->a[i], v = tr->v[i];
        if (t < ta) {
            s  = 0.5f * a * t * t;
            sv = a * t;
        } else if (t < T - ta) {
            s  = 0.5f * a * ta * ta + v * (t - ta);
            sv = v;
        } else {
            float r = T - t;
            s  = fabsf(tr->d[i]) - 0.5f * a * r * r;
            sv = a * r;
        }
        float signo = (tr->d[i] >= 0.f) ? 1.f : -1.f;
        pos[i] = tr->q0[i] + signo * s;
        vel[i] = signo * sv;
    }
}
