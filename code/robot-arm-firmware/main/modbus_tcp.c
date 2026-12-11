#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "esp_log.h"
#include "config.h"
#include "registros.h"
#include "modbus_tcp.h"

static const char *TAG = "modbus";
#define BUF_TAM 260

typedef struct {
    int     fd;
    uint8_t buf[BUF_TAM];
    int     len;
    char    ip[16];
} cliente_t;

static cliente_t s_cli[MODBUS_CLIENTES];

static inline uint16_t leer16(const uint8_t *p)        { return (p[0] << 8) | p[1]; }
static inline void     poner16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xFF; }

static int contar_clientes(void)
{
    int n = 0;
    for (int i = 0; i < MODBUS_CLIENTES; i++) if (s_cli[i].fd >= 0) n++;
    return n;
}

static bool leer_registro(uint8_t fc, uint16_t dir, uint16_t *v)
{
    if (fc == 0x04) return reg_leer_input(dir, v);
    if (reg_leer_holding(dir, v)) return true;
    if (dir >= IR_EN_FC03) return reg_leer_input(dir - IR_EN_FC03, v);
    return false;
}

static int atender_pdu(const uint8_t *pdu, int len, uint8_t *out)
{
    uint8_t fc = pdu[0];
    uint8_t ex = 0;
    out[0] = fc;

    switch (fc) {
    case 0x03:
    case 0x04: {
        if (len < 5) { ex = 3; break; }
        uint16_t dir = leer16(pdu + 1), n = leer16(pdu + 3);
        if (n == 0 || n > 125) { ex = 3; break; }
        out[1] = n * 2;
        for (int i = 0; i < n && !ex; i++) {
            uint16_t v;
            if (!leer_registro(fc, dir + i, &v)) ex = 2;
            else poner16(out + 2 + i * 2, v);
        }
        if (!ex) return 2 + n * 2;
        break;
    }
    case 0x06: {
        if (len < 5) { ex = 3; break; }
        if (!reg_escribir_holding(leer16(pdu + 1), leer16(pdu + 3))) { ex = 2; break; }
        memcpy(out, pdu, 5);
        return 5;
    }
    case 0x10: {
        if (len < 6) { ex = 3; break; }
        uint16_t dir = leer16(pdu + 1), n = leer16(pdu + 3);
        if (n == 0 || n > 123 || pdu[5] != n * 2 || len < 6 + n * 2) { ex = 3; break; }
        if (dir + n > N_HOLDING) { ex = 2; break; }
        for (int i = 0; i < n; i++) reg_escribir_holding(dir + i, leer16(pdu + 6 + i * 2));
        memcpy(out, pdu, 5);
        return 5;
    }
    default:
        ex = 1;
    }
    ESP_LOGW(TAG, "excepcion %d en funcion 0x%02X", ex, fc);
    out[0] = fc | 0x80;
    out[1] = ex;
    return 2;
}

static bool procesar(cliente_t *c)
{
    while (c->len >= 8) {
        uint16_t lon = leer16(c->buf + 4);
        if (leer16(c->buf + 2) != 0 || lon < 2 || lon > BUF_TAM - 6) {
            ESP_LOGW(TAG, "trama invalida de %s", c->ip);
            return false;
        }
        int trama = 6 + lon;
        if (c->len < trama) break;

        uint8_t resp[BUF_TAM];
        memcpy(resp, c->buf, 4);
        resp[6] = c->buf[6];
        int lp = atender_pdu(c->buf + 7, lon - 1, resp + 7);
        poner16(resp + 4, lp + 1);
        if (send(c->fd, resp, 7 + lp, 0) < 0) return false;
        reg_contar_peticion();

        memmove(c->buf, c->buf + trama, c->len - trama);
        c->len -= trama;
    }
    return true;
}

static void desconectar(cliente_t *c)
{
    close(c->fd);
    c->fd = -1; c->len = 0;
    ESP_LOGI(TAG, "cliente %s desconectado (quedan %d)", c->ip, contar_clientes());
    reg_set_clientes(contar_clientes());
}

static void aceptar(int ls)
{
    struct sockaddr_in de; socklen_t tam = sizeof de;
    int fd = accept(ls, (struct sockaddr *)&de, &tam);
    if (fd < 0) return;

    int libre = -1;
    for (int i = 0; i < MODBUS_CLIENTES; i++) if (s_cli[i].fd < 0) { libre = i; break; }
    if (libre < 0) { ESP_LOGW(TAG, "demasiados clientes, rechazado"); close(fd); return; }

    int si = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &si, sizeof si);
    int idle = 5, intervalo = 2, intentos = 3;
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &si, sizeof si);
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intervalo, sizeof intervalo);
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &intentos, sizeof intentos);

    cliente_t *c = &s_cli[libre];
    c->fd = fd; c->len = 0;
    inet_ntoa_r(de.sin_addr, c->ip, sizeof c->ip);
    ESP_LOGI(TAG, "cliente conectado desde %s (total %d)", c->ip, contar_clientes());
    reg_set_clientes(contar_clientes());
}

static void tarea_modbus(void *arg)
{
    for (int i = 0; i < MODBUS_CLIENTES; i++) s_cli[i].fd = -1;

    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    int si = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &si, sizeof si);
    struct sockaddr_in dir = { .sin_family = AF_INET, .sin_port = htons(MODBUS_PUERTO),
                               .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (bind(ls, (struct sockaddr *)&dir, sizeof dir) < 0 || listen(ls, 2) < 0) {
        ESP_LOGE(TAG, "no se pudo abrir el puerto %d", MODBUS_PUERTO);
        vTaskDelete(NULL);
    }
    ESP_LOGI(TAG, "servidor Modbus TCP escuchando en el puerto %d", MODBUS_PUERTO);

    for (;;) {
        fd_set lect; FD_ZERO(&lect); FD_SET(ls, &lect);
        int maxfd = ls;
        for (int i = 0; i < MODBUS_CLIENTES; i++)
            if (s_cli[i].fd >= 0) {
                FD_SET(s_cli[i].fd, &lect);
                if (s_cli[i].fd > maxfd) maxfd = s_cli[i].fd;
            }

        struct timeval espera = { .tv_sec = 1 };
        if (select(maxfd + 1, &lect, NULL, NULL, &espera) <= 0) continue;

        if (FD_ISSET(ls, &lect)) aceptar(ls);

        for (int i = 0; i < MODBUS_CLIENTES; i++) {
            cliente_t *c = &s_cli[i];
            if (c->fd < 0 || !FD_ISSET(c->fd, &lect)) continue;
            int n = recv(c->fd, c->buf + c->len, BUF_TAM - c->len, 0);
            if (n <= 0) { desconectar(c); continue; }
            c->len += n;
            if (!procesar(c)) desconectar(c);
        }
    }
}

void modbus_iniciar(void)
{
    xTaskCreatePinnedToCore(tarea_modbus, "modbus", 4096, NULL, PRIO_MODBUS, NULL, NUCLEO_RED);
}
