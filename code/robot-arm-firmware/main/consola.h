#pragma once
#include <stdbool.h>

void consola_iniciar(void);

void consola_ejecutar(char *linea);

bool        consola_rutina_activa(void);
void        consola_red_perdida(void);
int         consola_n_poses(void);
const char *consola_nombre_pose(int k);
