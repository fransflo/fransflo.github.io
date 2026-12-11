#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "driver/usb_serial_jtag.h"
#include "config.h"
#include "control.h"
#include "consola.h"
#include "eth_w5500.h"
#include "red.h"
#include "plc.h"

static const char *TAG = "red";

#define MAX_DATAGRAMA 1200

static int               s_sock = -1;
static volatile uint32_t s_ip_host;
static volatile uint32_t s_t_host;
static volatile bool     s_wifi_ok;
static volatile int      s_rssi;
static bool              s_wifi_usado;

static void al_evento_wifi(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_wifi_ok) ESP_LOGW(TAG, "WiFi desconectado, reintentando...");
        s_wifi_ok = false;
        s_rssi = 0;
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "WiFi conectado. IP del ESP32: " IPSTR, IP2STR(&e->ip_info.ip));
        s_wifi_ok = true;
    }
}

void red_wifi_iniciar(void)
{
    if (!strcmp(WIFI_SSID, "NOMBRE_DE_TU_WIFI")) {
        ESP_LOGW(TAG, "WiFi apagado: escribe tu red en config.h (seccion 6) y vuelve a compilar");
        return;
    }
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, al_evento_wifi, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, al_evento_wifi, NULL);

    wifi_config_t wc = { 0 };
    strlcpy((char *)wc.sta.ssid, WIFI_SSID, sizeof wc.sta.ssid);
    strlcpy((char *)wc.sta.password, WIFI_PASS, sizeof wc.sta.password);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
    s_wifi_usado = true;
    ESP_LOGI(TAG, "conectando a la red WiFi '%s' (solo 2.4 GHz)...", WIFI_SSID);
}

bool red_conectado(void)
{
    return s_ip_host != 0 &&
           (xTaskGetTickCount() - s_t_host) < pdMS_TO_TICKS(RED_TIMEOUT_MS);
}

static void enviar_a(uint32_t ip, const char *datos, size_t n)
{
    struct sockaddr_in d = { .sin_family = AF_INET, .sin_port = htons(UDP_PUERTO_NODERED),
                             .sin_addr.s_addr = ip };
    sendto(s_sock, datos, n, MSG_DONTWAIT, (struct sockaddr *)&d, sizeof d);
}

void red_json(const char *json)
{
    if (s_sock >= 0 && red_conectado()) enviar_a(s_ip_host, json, strlen(json));
}

static void a_usb(const char *s)
{
    if (usb_serial_jtag_is_connected()) { fputs(s, stdout); fflush(stdout); }
}

void red_texto(const char *s)
{
    if (s_sock >= 0 && red_conectado()) {
        const char *p = s;
        size_t resto = strlen(s);
        while (resto > 0) {
            size_t n = resto;
            if (n > MAX_DATAGRAMA) {
                n = MAX_DATAGRAMA;
                while (n > 1 && p[n - 1] != '\n') n--;
                if (n <= 1) n = MAX_DATAGRAMA;
            }
            enviar_a(s_ip_host, p, n);
            p += n;
            resto -= n;
        }
    }
    a_usb(s);
}

void red_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    red_texto(buf);
}

static int lista_f(char *b, size_t tam, const char *nombre, const char *fmt, const float *v)
{
    int n = snprintf(b, tam, "\"%s\":[", nombre);
    for (int i = 0; i < N_EJES; i++) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
        n += snprintf(b + n, tam - n, fmt, v[i]);
#pragma GCC diagnostic pop
        if (i < N_EJES - 1) b[n++] = ',';
    }
    n += snprintf(b + n, tam - n, "],");
    return n;
}

void red_enviar_cfg(void)
{
    char b[1000];
    float lmin[N_EJES], lmax[N_EJES], vmax[N_EJES], amax[N_EJES];
    float kp[N_EJES], kv[N_EJES], ki[N_EJES], kff[N_EJES];
    const float tr[N_EJES] = TRANSMISION;
    for (int i = 0; i < N_EJES; i++) {
        ganancias_t g;
        control_get_ganancias(i, &g);
        control_get_limites(i, &vmax[i], &amax[i]);
        lmin[i] = control_lim_min(i);
        lmax[i] = control_lim_max(i);
        kp[i] = g.kp_pos; kv[i] = g.kp_vel; ki[i] = g.ki_vel; kff[i] = g.kff_vel;
    }
    int n = snprintf(b, sizeof b, "{\"t\":\"cfg\",\"act\":[%d,%d,%d],",
                     control_junta_activa(0), control_junta_activa(1), control_junta_activa(2));
    n += lista_f(b + n, sizeof b - n, "lmin", "%.1f", lmin);
    n += lista_f(b + n, sizeof b - n, "lmax", "%.1f", lmax);
    n += lista_f(b + n, sizeof b - n, "vmax", "%.4g", vmax);
    n += lista_f(b + n, sizeof b - n, "amax", "%.4g", amax);
    n += lista_f(b + n, sizeof b - n, "kp", "%.4g", kp);
    n += lista_f(b + n, sizeof b - n, "kv", "%.4g", kv);
    n += lista_f(b + n, sizeof b - n, "ki", "%.4g", ki);
    n += lista_f(b + n, sizeof b - n, "kff", "%.4g", kff);
    n += lista_f(b + n, sizeof b - n, "tr", "%.4g", tr);
    n += snprintf(b + n, sizeof b - n,
                  "\"ga\":%.1f,\"gc\":%.1f,\"gmin\":%.1f,\"gmax\":%.1f,\"dh\":[%.2f,%.2f,%.2f],\"poses\":[",
                  GARRA_ABIERTA, GARRA_CERRADA, GARRA_MIN, GARRA_MAX, DH_D1, DH_A2, DH_A3);
    for (int k = 0; k < consola_n_poses(); k++)
        n += snprintf(b + n, sizeof b - n, "%s\"%s\"", k ? "," : "", consola_nombre_pose(k));
    snprintf(b + n, sizeof b - n, "]}");
    red_json(b);
}

static void enviar_telemetria(void)
{
    static char b[800];
    estado_t e;
    control_get_estado(&e);

    const float r = (float)M_PI / 180.f;
    const float s2 = e.pos[1] * r, s23 = (e.pos[1] + e.pos[2]) * r;
    const float rr = DH_A2 * cosf(s2) + DH_A3 * cosf(s23);
    const float x = rr * cosf(e.pos[0] * r), y = rr * sinf(e.pos[0] * r);
    const float z = DH_D1 + DH_A2 * sinf(s2) + DH_A3 * sinf(s23);

    float duty[N_EJES];
    for (int i = 0; i < N_EJES; i++) duty[i] = e.duty[i] * 100.f;

    int n = snprintf(b, sizeof b,
        "{\"t\":\"tel\",\"ms\":%lu,\"en\":%d,\"cero\":%d,\"mov\":%d,\"falla\":%d,\"id\":%lu,\"rut\":%d,"
        "\"g\":%.1f,\"x\":%.1f,\"y\":%.1f,\"z\":%.1f,\"rssi\":%d,\"tm\":%.2f,\"T\":%.2f,\"calc\":%lu,"
        "\"m\":[%d,%d,%d],\"plc\":%d,\"plcok\":%d,\"obj\":%d,",
        (unsigned long)e.ciclos, e.habilitado, e.con_cero, (int)e.mov, (int)e.falla,
        (unsigned long)e.id_hecho, consola_rutina_activa(), e.servo, x, y, z, s_rssi,
        e.t_mov, e.T_mov, (unsigned long)e.calc_max_us,
        e.modo[0] != MODO_LIBRE, e.modo[1] != MODO_LIBRE, e.modo[2] != MODO_LIBRE,
        plc_modo(), plc_modo() && plc_comunicacion_ok(), plc_objeto_detectado());
    n += lista_f(b + n, sizeof b - n, "q", "%.2f", e.pos);
    n += lista_f(b + n, sizeof b - n, "r", "%.2f", e.ref_pos);
    n += lista_f(b + n, sizeof b - n, "o", "%.2f", e.objetivo);
    n += lista_f(b + n, sizeof b - n, "v", "%.1f", e.vel);
    n += lista_f(b + n, sizeof b - n, "e", "%.2f", e.err_max);
    n += lista_f(b + n, sizeof b - n, "d", "%.1f", duty);
    b[n - 1] = '}';
    red_json(b);
}

static void enviar_hola(void)
{
    char b[64];
    int n = snprintf(b, sizeof b, "{\"t\":\"hola\",\"puerto\":%d,\"rssi\":%d}", UDP_PUERTO_ESP, s_rssi);
    if (NODERED_IP[0]) {
        enviar_a(inet_addr(NODERED_IP), b, n);
        return;
    }
    if (s_wifi_ok) enviar_a(htonl(INADDR_BROADCAST), b, n);
#if USAR_ETHERNET
    if (eth_con_ip()) enviar_a(inet_addr(NET_IP) | ~inet_addr(NET_MASK), b, n);
#endif
}

static void tarea_tx(void *arg)
{
    bool estaba = false;
    int  cuenta = 0;
    TickType_t t = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&t, pdMS_TO_TICKS(1000 / TEL_HZ));
        bool ahora = red_conectado();
        bool cada_1s = (++cuenta >= TEL_HZ);
        if (cada_1s) cuenta = 0;

        if (cada_1s && s_wifi_ok) {
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) s_rssi = ap.rssi;
        }
        if (estaba && !ahora) {
            ESP_LOGW(TAG, "se perdio Node-RED (%d ms sin mensajes)", RED_TIMEOUT_MS);
#if PARAR_SI_SE_PIERDE_RED
            consola_red_perdida();
#endif
        }
        estaba = ahora;

        if (ahora)        enviar_telemetria();
        else if (cada_1s) enviar_hola();
    }
}

static void tarea_rx(void *arg)
{
    char buf[128];
    for (;;) {
        struct sockaddr_in de;
        socklen_t tam = sizeof de;
        int n = recvfrom(s_sock, buf, sizeof buf - 1, 0, (struct sockaddr *)&de, &tam);
        if (n <= 0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        while (n > 0 && (buf[n - 1] == '\r' || buf[n - 1] == '\n' || buf[n - 1] == ' ')) n--;
        buf[n] = '\0';

        uint32_t ip = de.sin_addr.s_addr;
        bool nuevo = !red_conectado() || ip != s_ip_host;
        s_ip_host = ip;
        s_t_host  = xTaskGetTickCount();
        if (nuevo) {
            char txt[16];
            inet_ntoa_r(de.sin_addr, txt, sizeof txt);
            ESP_LOGI(TAG, "Node-RED conectado desde %s", txt);
            red_enviar_cfg();
        }
        if (n == 0 || !strcmp(buf, "hb")) continue;
        if (!strcmp(buf, "cfg")) { red_enviar_cfg(); continue; }
        consola_ejecutar(buf);
    }
}

void red_iniciar(void)
{
    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    int si = 1;
    setsockopt(s_sock, SOL_SOCKET, SO_BROADCAST, &si, sizeof si);
    struct sockaddr_in dir = { .sin_family = AF_INET, .sin_port = htons(UDP_PUERTO_ESP),
                               .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (s_sock < 0 || bind(s_sock, (struct sockaddr *)&dir, sizeof dir) < 0) {
        ESP_LOGE(TAG, "no se pudo abrir el puerto UDP %d", UDP_PUERTO_ESP);
        s_sock = -1;
        return;
    }
    ESP_LOGI(TAG, "UDP: comandos en el puerto %d, telemetria al %d", UDP_PUERTO_ESP, UDP_PUERTO_NODERED);
    xTaskCreatePinnedToCore(tarea_rx, "red_rx", 5120, NULL, PRIO_RED, NULL, NUCLEO_RED);
    xTaskCreatePinnedToCore(tarea_tx, "red_tx", 4096, NULL, PRIO_TELEMETRIA, NULL, NUCLEO_RED);
}

void red_imprimir_estado(void)
{
    char ip[16] = "-";
    if (red_conectado()) {
        struct in_addr a = { .s_addr = s_ip_host };
        inet_ntoa_r(a, ip, sizeof ip);
    }
    red_printf(" WiFi: %s  (%d dBm)   Node-RED: %s\n",
               !s_wifi_usado ? "apagado (ver config.h)" : (s_wifi_ok ? "conectado" : "sin conexion"),
               s_rssi, ip);
}
