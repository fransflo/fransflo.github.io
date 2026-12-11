#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "config.h"
#include "control.h"
#include "registros.h"
#include "plc.h"
#include "eth_w5500.h"
#include "red.h"
#include "consola.h"

typedef struct { const char *nombre; float q[N_EJES]; float garra; } pose_t;
static const pose_t POSES_GUARDADAS[] = POSES;
#define N_POSES ((int)(sizeof POSES_GUARDADAS / sizeof POSES_GUARDADAS[0]))

static const float TRAY_PUNTOS[][N_EJES] = TRAYECTORIA;
static const float TRAY_FIN[N_EJES]      = TRAY_REGRESO;
#define N_TRAY ((int)(sizeof TRAY_PUNTOS / sizeof TRAY_PUNTOS[0]))

static const char *NOMBRE_JUNTA[] = { "J1 base  ", "J2 hombro", "J3 codo  " };
static const char *NOMBRE_MODO[]  = { "libre", "pos", "duty" };
static const char *NOMBRE_MOV[]   = { "quieto", "moviendo", "frenando" };

static SemaphoreHandle_t s_mutex;

static volatile int  s_tel_hz  = 0;
static volatile int  s_tel_eje = 2;
static volatile bool s_rutina  = false;
static volatile bool s_rutina_corriendo = false;
static volatile int  s_rutina_veces = 0;
static volatile int  s_rutina_ini = 0, s_rutina_fin = 0;
static volatile bool s_es_tray = false;

static volatile uint32_t s_id_visto = 0;
static volatile bool     s_vigilando = false;

static const char *AYUDA =
"\n"
"================= Brazo robotico - comandos =================\n"
" Angulos en GRADOS DE LA ARTICULACION (convencion DH)\n"
"   J1 = base   J2 = hombro (90 = vertical)   J3 = codo\n"
"\n"
""
"=============================================================\n";

static int leer_linea(char *buf, int max)
{
    int n = 0;
    for (;;) {
        int c = getchar();
        if (c == EOF) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        if (c == '\r' || c == '\n') {
            if (n == 0) continue;
            putchar('\n');
            buf[n] = '\0';
            return n;
        }
        if ((c == 0x08 || c == 0x7F) && n > 0) { n--; fputs("\b \b", stdout); fflush(stdout); continue; }
        if (c >= 0x20 && n < max - 1) { buf[n++] = (char)c; putchar(c); fflush(stdout); }
    }
}

static bool leer_num(const char *s, float *v)
{
    char *fin;
    if (!s) return false;
    float x = strtof(s, &fin);
    if (fin == s || *fin != '\0' || !isfinite(x)) {
        red_printf("numero invalido: '%s'\n", s);
        return false;
    }
    *v = x;
    return true;
}

static int leer_junta(const char *s)
{
    int j = s ? atoi(s) : 0;
    if (j < 1 || j > N_EJES) { red_printf("junta invalida (1..%d)\n", N_EJES); return -1; }
    return j - 1;
}

static void mostrar_ganancias(int j)
{
    ganancias_t g;
    float vmax, amax;
    control_get_ganancias(j, &g);
    control_get_limites(j, &vmax, &amax);
    red_printf("%s: kp=%.4g kv=%.4g ki=%.4g kff=%.4g | vmax=%.4g gr/s amax=%.4g gr/s2\n",
               NOMBRE_JUNTA[j], g.kp_pos, g.kp_vel, g.ki_vel, g.kff_vel, vmax, amax);
}

static void mostrar_estado(void)
{
    estado_t e;
    control_get_estado(&e);
    red_printf("habilitado=%s  cero=%s  mov=%s  falla=%s\n", e.habilitado ? "SI" : "no",
               e.con_cero ? "si" : "NO (usa 'cero')", NOMBRE_MOV[e.mov], control_texto_falla(e.falla));
    for (int i = 0; i < N_EJES; i++) {
        if (!control_junta_activa(i)) { red_printf(" %s (no montada)\n", NOMBRE_JUNTA[i]); continue; }
        red_printf(" %s [%-5s] objetivo=%7.2f ref=%7.2f pos=%7.2f gr  vel=%6.1f gr/s  duty=%5.1f %%  errmax=%.2f  rango=[%.0f, %.0f]%s\n",
                   NOMBRE_JUNTA[i], NOMBRE_MODO[e.modo[i]], e.objetivo[i], e.ref_pos[i], e.pos[i],
                   e.vel[i], e.duty[i] * 100.f, e.err_max[i], control_lim_min(i), control_lim_max(i),
                   e.en_limite[i] ? "  EN LIMITE: duty bloqueado" : "");
    }
    red_printf(" servo=%.1f gr   calculo max=%lu us   jitter max=%lu us\n", e.servo,
               (unsigned long)e.calc_max_us, (unsigned long)e.jitter_max_us);

    red_imprimir_estado();
#if USAR_ETHERNET
    uint16_t cli, com;
    reg_leer_input(IR_CLIENTES, &cli);
    reg_leer_input(IR_COMUNICACION, &com);
    red_printf(" Ethernet: cable=%s  ip=%s  clientes Modbus=%u  PLC=%s  ordenes=0x%02X  salidas=0x%02X\n",
               eth_cable_conectado() ? "SI" : "NO", eth_con_ip() ? NET_IP : "-", cli,
               com ? "comunicando" : "sin heartbeat", reg_ordenes(), reg_salidas_plc());
    plc_imprimir_estado();
#endif
}

static void explicar(ir_res_t r)
{
    switch (r) {
    case IR_APAGADO:  red_texto("no se mueve: primero 'on'\n"); break;
    case IR_SIN_CERO: red_texto("no se mueve: primero pon el brazo en la pose de referencia y escribe 'cero'\n"); break;
    case IR_FALLA:    red_texto("no se mueve: hay una falla, revisa y escribe 'reset' y 'on'\n"); break;
    case IR_OCUPADO:  red_texto("no se mueve: todavia esta en movimiento (espera o 'parar')\n"); break;
    case IR_YA_ESTA:  red_texto("ya esta en esa posicion\n"); break;
    default: break;
    }
}

static ir_res_t mover(const float q[N_EJES])
{
    float q_lim[N_EJES];
    for (int i = 0; i < N_EJES; i++) {
        float lo = control_lim_min(i), hi = control_lim_max(i);
        q_lim[i] = q[i] < lo ? lo : (q[i] > hi ? hi : q[i]);
        if (control_junta_activa(i) && q_lim[i] != q[i])
            red_printf("# J%d: %.1f esta fuera del rango [%.0f, %.0f], se limita a %.1f\n",
                       i + 1, q[i], lo, hi, q_lim[i]);
    }

    float T = 0.f;
    ir_res_t r = control_ir(q_lim, &T, NULL);
    if (r == IR_OK) red_printf("moviendo a ( %.1f %.1f %.1f ) en %.2f s\n", q_lim[0], q_lim[1], q_lim[2], T);
    else            explicar(r);
    return r;
}

static void objetivo_actual(float q[N_EJES])
{
    estado_t e;
    control_get_estado(&e);
    memcpy(q, e.ref_pos, sizeof e.ref_pos);
}

static void poner_garra(float grados)
{
    control_servo(grados < GARRA_MIN ? GARRA_MIN : (grados > GARRA_MAX ? GARRA_MAX : grados));
}

static bool esperar_llegada(void)
{
    estado_t e;
    vTaskDelay(pdMS_TO_TICKS(20));
    for (;;) {
        control_get_estado(&e);
        if (!s_rutina || !e.habilitado || e.falla != FALLA_NINGUNA) return false;
        if (e.mov == MOV_QUIETO && e.id_hecho == s_id_visto && !s_vigilando) return true;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static bool pausa(int ms)
{
    for (; ms > 0 && s_rutina; ms -= 20) vTaskDelay(pdMS_TO_TICKS(20));
    return s_rutina;
}

static bool tray_paso(const float q[N_EJES], const char *nombre)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    red_printf("# trayectoria: -> %s\n", nombre);
    ir_res_t r = mover(q);
    xSemaphoreGive(s_mutex);
    return (r == IR_OK || r == IR_YA_ESTA) && esperar_llegada();
}

static void correr_trayectoria(void)
{
    char nombre[24];
    estado_t e;
    for (int t = 0; t < 10; t++) {
        control_get_estado(&e);
        if (e.habilitado) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    for (int k = 0; k < N_TRAY; k++) {
        snprintf(nombre, sizeof nombre, "punto %d de %d", k + 1, N_TRAY);
        if (!tray_paso(TRAY_PUNTOS[k], nombre)) { s_rutina = false; return; }
        if (k < N_TRAY - 1 && !pausa(PAUSA_PUNTO_MS)) return;
    }
    red_printf("# trayectoria: esperando %d s antes de regresar\n", ESPERA_REGRESO_MS / 1000);
    if (!pausa(ESPERA_REGRESO_MS)) return;
    if (!tray_paso(TRAY_FIN, "regreso a la pose inicial")) s_rutina = false;
}

static void tarea_rutina(void *arg)
{
    for (;;) {
        if (!s_rutina) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        s_rutina_corriendo = true;
        if (s_es_tray) {
            correr_trayectoria();
            red_texto(s_rutina ? "# trayectoria terminada\n" : "# trayectoria detenida\n");
            s_rutina = false;
            s_es_tray = false;
            s_rutina_corriendo = false;
            continue;
        }
        const int veces = s_rutina_veces, ini = s_rutina_ini, fin = s_rutina_fin;
        const bool varias = (fin - ini) > 1;

        for (int v = 0; s_rutina && (veces == 0 || v < veces); v++) {
            TickType_t t0 = xTaskGetTickCount();
            for (int k = ini; k < fin && s_rutina; k++) {
                const pose_t *p = &POSES_GUARDADAS[k];
                xSemaphoreTake(s_mutex, portMAX_DELAY);
                if (varias) red_printf("# rutina %d: -> %s\n", v + 1, p->nombre);
                ir_res_t r = mover(p->q);
                xSemaphoreGive(s_mutex);
                if ((r != IR_OK && r != IR_YA_ESTA) || !esperar_llegada()) { s_rutina = false; break; }
                if (!pausa(PAUSA_POSE_MS)) break;
                red_printf("# garra -> %.0f gr\n", p->garra);
                poner_garra(p->garra);
                if (!pausa(PAUSA_GARRA_MS)) break;
            }
            if (s_rutina && varias) {
                char b[64];
                snprintf(b, sizeof b, "{\"t\":\"ev\",\"tipo\":\"ciclo\",\"n\":%d,\"ms\":%lu}", v + 1,
                         (unsigned long)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS));
                red_json(b);
            }
        }
        red_texto(s_rutina ? "# rutina terminada\n" : "# rutina detenida\n");
        s_rutina = false;
        s_rutina_corriendo = false;
    }
}

static void lanzar_rutina(int ini, int fin, int veces)
{
    if (s_rutina || s_rutina_corriendo) { red_texto("la rutina ya esta corriendo ('parar' para detenerla)\n"); return; }
    s_rutina_ini = ini;
    s_rutina_fin = fin;
    s_rutina_veces = veces;
    s_es_tray = false;
    s_rutina = true;
}

static void lanzar_trayectoria(void)
{
    if (s_rutina || s_rutina_corriendo) { red_texto("ya hay una rutina corriendo ('parar' para detenerla)\n"); return; }
    estado_t e;
    control_get_estado(&e);
    if (e.falla != FALLA_NINGUNA) { red_printf("hay una falla: %s. Primero 'reset'\n", control_texto_falla(e.falla)); return; }
    if (!e.con_cero) { red_texto("primero pon el brazo vertical y escribe 'cero' (sin el no hay limites)\n"); return; }
    if (e.mov != MOV_QUIETO) { red_texto("el brazo se esta moviendo: espera o 'parar'\n"); return; }
    if (!e.habilitado) {
        control_habilitar(true);
        red_texto("motores habilitados\n");
    }
    red_printf("# trayectoria de %d puntos ('parar' o 'x' para detenerla)\n", N_TRAY);
    s_es_tray = true;
    s_rutina = true;
}

static int leer_on_off(const char *s)
{
    if (!s) return -1;
    if (!strcasecmp(s, "on") || !strcmp(s, "1") || !strcasecmp(s, "activar") || !strcasecmp(s, "encender")) return 1;
    if (!strcasecmp(s, "off") || !strcmp(s, "0") || !strcasecmp(s, "apagar") || !strcasecmp(s, "desactivar")) return 0;
    return -1;
}

static void ejecutar(char *linea)
{
    char *guarda;
    char *arg[5] = { 0 };
    char *cmd = strtok_r(linea, " \t", &guarda);
    if (!cmd) return;
    for (int k = 0; k < 5; k++) arg[k] = strtok_r(NULL, " \t", &guarda);
    int j;

    if (!strcasecmp(cmd, "ayuda") || !strcmp(cmd, "?") || !strcasecmp(cmd, "help")) {
        red_texto(AYUDA);
    } else if (!strcasecmp(cmd, "on")) {
        estado_t e;
        control_get_estado(&e);
        if (e.falla != FALLA_NINGUNA) { red_printf("hay una falla: %s. Primero 'reset'\n", control_texto_falla(e.falla)); return; }
        if (!e.con_cero) { red_texto("primero pon el brazo en la pose de referencia y escribe 'cero' (sin el no hay limites)\n"); return; }
        control_habilitar(true);
        red_texto("motores habilitados (mantienen la posicion actual)\n");
    } else if (!strcasecmp(cmd, "x") || !strcasecmp(cmd, "stop") || !strcasecmp(cmd, "off")) {
        s_rutina = false;
        control_habilitar(false);
        red_texto("APAGADO: motores frenados\n");
    } else if (!strcasecmp(cmd, "cero")) {
        float pose[N_EJES] = POSE_CERO;
        for (int i = 0; i < N_EJES && arg[i]; i++) if (!leer_num(arg[i], &pose[i])) return;
        for (int i = 0; i < N_EJES; i++) {
            if (control_junta_activa(i) && (pose[i] < control_lim_min(i) || pose[i] > control_lim_max(i))) {
                red_printf("J%d: %.1f esta fuera del rango [%.0f, %.0f]; no se cambio el cero\n",
                           i + 1, pose[i], control_lim_min(i), control_lim_max(i));
                return;
            }
        }
        control_poner_cero(pose);
        red_printf("referencia: el brazo esta en (%.1f, %.1f, %.1f)\n", pose[0], pose[1], pose[2]);
    } else if (!strcasecmp(cmd, "ir")) {
        if (!arg[0] || !arg[1] || !arg[2]) { red_texto("uso: ir <q1> <q2> <q3>\n"); return; }
        float q[N_EJES];
        for (int i = 0; i < N_EJES; i++) if (!leer_num(arg[i], &q[i])) return;
        mover(q);
    } else if (!strcasecmp(cmd, "j") || !strcasecmp(cmd, "jr")) {
        if ((j = leer_junta(arg[0])) < 0 || !arg[1]) { red_printf("uso: %s <junta> <grados>\n", cmd); return; }
        float q[N_EJES], v;
        if (!leer_num(arg[1], &v)) return;
        objetivo_actual(q);
        q[j] = strcasecmp(cmd, "jr") ? v : q[j] + v;
        mover(q);
    } else if (!strcasecmp(cmd, "poses")) {
        for (int k = 0; k < N_POSES; k++)
            red_printf(" %-10s (%.1f, %.1f, %.1f)  garra %.0f\n", POSES_GUARDADAS[k].nombre,
                       POSES_GUARDADAS[k].q[0], POSES_GUARDADAS[k].q[1], POSES_GUARDADAS[k].q[2],
                       POSES_GUARDADAS[k].garra);
    } else if (!strcasecmp(cmd, "pose")) {
        if (!arg[0]) { red_texto("uso: pose <nombre>   (lista: 'poses')\n"); return; }
        for (int k = 0; k < N_POSES; k++)
            if (!strcasecmp(arg[0], POSES_GUARDADAS[k].nombre)) { lanzar_rutina(k, k + 1, 1); return; }
        red_printf("no existe la pose '%s' (lista: 'poses')\n", arg[0]);
    } else if (!strcasecmp(cmd, "rutina")) {
        int veces = arg[0] ? atoi(arg[0]) : 1;
        lanzar_rutina(0, N_POSES, veces < 0 ? 0 : veces);
    } else if (!strcasecmp(cmd, "trayectoria") || !strcasecmp(cmd, "tray") || !strcasecmp(cmd, "iniciar")) {
        lanzar_trayectoria();
    } else if (!strcasecmp(cmd, "parar") || !strcasecmp(cmd, "p")) {
        s_rutina = false;
        control_parar();
        red_texto("parando...\n");
    } else if (!strcasecmp(cmd, "abrir")) {
        poner_garra(GARRA_ABIERTA);
        red_printf("garra abierta (%.0f gr)\n", GARRA_ABIERTA);
    } else if (!strcasecmp(cmd, "cerrar")) {
        poner_garra(GARRA_CERRADA);
        red_printf("garra cerrada (%.0f gr)\n", GARRA_CERRADA);
    } else if (!strcasecmp(cmd, "servo") || !strcasecmp(cmd, "garra")) {
        float v;
        if (!arg[0]) { red_printf("uso: %s <grados>\n", cmd); return; }
        if (!leer_num(arg[0], &v)) return;
        poner_garra(v);
        red_printf("garra -> %.1f gr\n", v);
    } else if (!strcasecmp(cmd, "duty")) {
        if ((j = leer_junta(arg[0])) < 0 || !arg[1]) { red_texto("uso: duty <junta> <%>\n"); return; }
        estado_t e;
        control_get_estado(&e);
        if (e.falla != FALLA_NINGUNA) { red_printf("hay una falla: %s. Primero 'reset'\n", control_texto_falla(e.falla)); return; }
        float d;
        if (!leer_num(arg[1], &d)) return;
        control_duty(j, d / 100.f);
        if (!e.con_cero) red_texto("OJO: sin 'cero' los limites no protegen\n");
        red_printf("%s en lazo abierto: %.0f %%  ('duty %d 0' para detener, 'x' apaga, 'on' pasa a posicion)\n",
                   NOMBRE_JUNTA[j], d, j + 1);
    } else if (!strcasecmp(cmd, "reset")) {
        control_reset_falla();
        red_texto("falla borrada (escribe 'on' para habilitar)\n");
    } else if (!strcasecmp(cmd, "estado")) {
        mostrar_estado();
    } else if (!strcasecmp(cmd, "cuentas")) {
        estado_t e; control_get_estado(&e);
        red_printf("cuentas: J1=%ld  J2=%ld  J3=%ld\n", (long)e.cuentas[0], (long)e.cuentas[1], (long)e.cuentas[2]);
    } else if (!strcasecmp(cmd, "lim")) {
        if ((j = leer_junta(arg[0])) < 0 || !arg[1] || !arg[2]) { red_texto("uso: lim <junta> <vmax> <amax>\n"); return; }
        float v, a;
        if (!leer_num(arg[1], &v) || !leer_num(arg[2], &a)) return;
        if (v < 1.f) v = 1.f;
        if (a < 1.f) a = 1.f;
        control_set_limites(j, v, a);
        mostrar_ganancias(j);
        red_enviar_cfg();
    } else if (!strcasecmp(cmd, "gan")) {
        if ((j = leer_junta(arg[0])) >= 0) mostrar_ganancias(j);
    } else if (!strcasecmp(cmd, "set")) {
        if ((j = leer_junta(arg[0])) < 0 || !arg[1] || !arg[2]) { red_texto("uso: set <junta> <kp|kv|ki|kff> <valor>\n"); return; }
        ganancias_t g;
        control_get_ganancias(j, &g);
        float v;
        if (!leer_num(arg[2], &v)) return;
        if      (!strcasecmp(arg[1], "kp"))  g.kp_pos  = v;
        else if (!strcasecmp(arg[1], "kv"))  g.kp_vel  = v;
        else if (!strcasecmp(arg[1], "ki"))  g.ki_vel  = v;
        else if (!strcasecmp(arg[1], "kff")) g.kff_vel = v;
        else { red_printf("parametro desconocido: %s\n", arg[1]); return; }
        control_set_ganancias(j, &g);
        mostrar_ganancias(j);
        red_enviar_cfg();
    } else if (!strcasecmp(cmd, "cfg")) {
        red_enviar_cfg();
    } else if (!strcasecmp(cmd, "tel")) {
        int hz = arg[0] ? atoi(arg[0]) : 0;
        s_tel_hz = hz < 0 ? 0 : (hz > 200 ? 200 : hz);
        if (s_tel_hz) {
            if (s_tel_eje == 0) printf("# t_ms,pos1,pos2,pos3,servo\n");
            else printf("# t_ms,objetivo,ref_pos,pos,ref_vel,vel,duty   (J%d)\n", s_tel_eje);
        }
    } else if (!strcasecmp(cmd, "ver")) {
        int e = arg[0] ? atoi(arg[0]) : -1;
        if (e < 0 || e > N_EJES) { red_printf("uso: ver <0..%d>\n", N_EJES); return; }
        s_tel_eje = e;
    } else if (!strcasecmp(cmd, "todo") || !strcasecmp(cmd, "todos")) {
        int v = leer_on_off(arg[0]);
        if (v < 0) { red_texto("uso: todo off  (o todo on)\n"); return; }
        reg_ordenes_todas(v);
        red_printf("orden al PLC: todas las salidas %s\n", v ? "ON" : "OFF");
    } else if (!strcasecmp(cmd, "plc")) {
        int v = leer_on_off(arg[0]);
        if (v < 0) { plc_imprimir_estado(); return; }
        if (v != plc_modo()) {
            plc_set_modo(v);
            red_printf("modo PLC %s\n", v ? "ACTIVADO: los objetos de la faja inician la recoleccion" : "desactivado: robot independiente");
        }
    } else if (!strcasecmp(cmd, "plc_rec")) {
        int v = leer_on_off(arg[0]);
        if (v < 0) { red_texto("uso: plc_rec 1|0\n"); return; }
        plc_set_recolectando(v);
    } else if (!strncasecmp(cmd, "motor", 5)) {
        int motor; const char *accion;
        if (isdigit((unsigned char)cmd[5])) { motor = atoi(cmd + 5); accion = arg[0]; }
        else                                { motor = arg[0] ? atoi(arg[0]) : 0; accion = arg[1]; }
        int v = leer_on_off(accion);
        if (motor < 1 || motor > N_MOTORES || v < 0) {
            red_printf("uso: motor <1..%d> on|off   ejemplo: motor 1 on\n", N_MOTORES);
            return;
        }
        reg_orden_motor(motor, v);
        red_printf("orden al PLC: motor %d %s  (IR8 = 0x%02X) -> esperando confirmacion...\n",
                   motor, v ? "ON" : "OFF", reg_ordenes());
    } else {
        red_printf("comando desconocido: '%s' (escribe 'ayuda')\n", cmd);
    }
}

void consola_ejecutar(char *linea)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    ejecutar(linea);
    xSemaphoreGive(s_mutex);
}

bool        consola_rutina_activa(void) { return s_rutina; }
int         consola_n_poses(void)       { return N_POSES; }
const char *consola_nombre_pose(int k)  { return POSES_GUARDADAS[k].nombre; }

void consola_red_perdida(void)
{
    estado_t e;
    control_get_estado(&e);
    if (!s_rutina && e.mov == MOV_QUIETO) return;
    s_rutina = false;
    control_parar();
    red_texto("# se perdio Node-RED: parando suave\n");
}

static void tarea_consola(void *arg)
{
    char linea[96];
    fputs(AYUDA, stdout);
    for (;;) {
        fputs("> ", stdout); fflush(stdout);
        leer_linea(linea, sizeof linea);
        consola_ejecutar(linea);
    }
}

static void revisar_avisos(const estado_t *e, falla_t *falla_ant, uint32_t *t_fin)
{
    char b[220];
    if (e->falla != *falla_ant) {
        if (e->falla != FALLA_NINGUNA) {
            s_rutina = false;
            red_printf("\n# FALLA: %s -> motores frenados. Revisa, luego 'reset' y 'on'\n",
                       control_texto_falla(e->falla));
            snprintf(b, sizeof b, "{\"t\":\"ev\",\"tipo\":\"falla\",\"falla\":%d,\"texto\":\"%s\"}",
                     (int)e->falla, control_texto_falla(e->falla));
            red_json(b);
        }
        if (e->falla >= FALLA_LIMITE_1 && e->falla <= FALLA_LIMITE_3)
            red_printf("# Para volver: 'reset', 'duty %d <%%>' hacia adentro del rango, 'duty %d 0' y 'on'\n",
                       (int)(e->falla - FALLA_LIMITE_1) + 1, (int)(e->falla - FALLA_LIMITE_1) + 1);
        *falla_ant = e->falla;
    }

    if (e->id_hecho != s_id_visto && e->mov == MOV_QUIETO) {
        s_vigilando = true;
        s_id_visto = e->id_hecho;
        *t_fin = e->ciclos;
    }
    if (!s_vigilando) return;

    uint32_t espera = e->ciclos - *t_fin;
    bool en_pos = true;
    for (int i = 0; i < N_EJES; i++)
        if (control_junta_activa(i) && fabsf(e->objetivo[i] - e->pos[i]) > TOL_LLEGADA)
            en_pos = false;
    if (e->mov != MOV_QUIETO || !e->habilitado) {
        s_vigilando = false;
    } else if (en_pos || espera >= ESPERA_LLEGADA_MS) {
        snprintf(b, sizeof b,
                 "{\"t\":\"ev\",\"tipo\":\"llegada\",\"ok\":%d,\"espera\":%lu,\"T\":%.2f,"
                 "\"o\":[%.2f,%.2f,%.2f],\"q\":[%.2f,%.2f,%.2f],\"e\":[%.2f,%.2f,%.2f]}",
                 en_pos, (unsigned long)espera, e->T_mov,
                 e->objetivo[0], e->objetivo[1], e->objetivo[2],
                 e->pos[0], e->pos[1], e->pos[2],
                 e->err_max[0], e->err_max[1], e->err_max[2]);
        red_json(b);
        if (en_pos) red_printf("# EN POSICION (%lu ms despues de la trayectoria)\n", (unsigned long)espera);
        else        red_printf("# NO LLEGO en %d ms (tolerancia %.2f gr)\n", ESPERA_LLEGADA_MS, TOL_LLEGADA);
        for (int i = 0; i < N_EJES; i++)
            if (control_junta_activa(i))
                red_printf("#   J%d: objetivo=%7.2f  pos=%7.2f  error=%+6.2f  err max en el camino=%5.2f  duty=%5.1f %%\n",
                           i + 1, e->objetivo[i], e->pos[i], e->objetivo[i] - e->pos[i],
                           e->err_max[i], e->duty[i] * 100.f);
        s_vigilando = false;
    }
}

static void tarea_telemetria(void *arg)
{
    estado_t e;
    control_get_estado(&e);
    s_id_visto = e.id_hecho;
    falla_t  falla_ant = e.falla;
    uint32_t t_fin = 0;
    int      saltos = 0;
    TickType_t t_desp = xTaskGetTickCount();

    for (;;) {
        int hz = s_tel_hz;
        TickType_t paso = hz >= 20 ? pdMS_TO_TICKS(1000 / hz) : pdMS_TO_TICKS(50);
        vTaskDelayUntil(&t_desp, paso > 0 ? paso : 1);
        control_get_estado(&e);
        revisar_avisos(&e, &falla_ant, &t_fin);

        if (hz <= 0) continue;
        if (hz < 20 && ++saltos < 20 / hz) continue;
        saltos = 0;
        int k = s_tel_eje - 1;
        if (k < 0)
            printf("%lu,%.2f,%.2f,%.2f,%.1f\n", (unsigned long)e.ciclos,
                   e.pos[0], e.pos[1], e.pos[2], e.servo);
        else
            printf("%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f\n", (unsigned long)e.ciclos,
                   e.objetivo[k], e.ref_pos[k], e.pos[k], e.ref_vel[k], e.vel[k], e.duty[k]);
    }
}

void consola_iniciar(void)
{
    s_mutex = xSemaphoreCreateMutex();

    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    usb_serial_jtag_vfs_use_driver();
    setvbuf(stdin, NULL, _IONBF, 0);

    xTaskCreatePinnedToCore(tarea_consola, "consola", 4096, NULL, PRIO_CONSOLA, NULL, NUCLEO_CONSOLA);
    xTaskCreatePinnedToCore(tarea_telemetria, "telemetria", 4096, NULL, PRIO_TELEMETRIA, NULL, NUCLEO_CONSOLA);
    xTaskCreatePinnedToCore(tarea_rutina, "rutina", 4096, NULL, PRIO_RUTINA, NULL, NUCLEO_CONSOLA);
}
