#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "config.h"
#include "control.h"
#include "consola.h"
#include "eth_w5500.h"
#include "modbus_tcp.h"
#include "registros.h"
#include "red.h"
#include "plc.h"

static const char *TAG = "main";

static void tarea_monitor(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        reg_actualizar_100ms();
        plc_actualizar_100ms();
    }
}

void app_main(void)
{
    control_iniciar();
    vTaskDelay(pdMS_TO_TICKS(100));

    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    red_wifi_iniciar();

#if USAR_ETHERNET
    if (eth_iniciar() == ESP_OK) {
        eth_imprimir_info();
        modbus_iniciar();
        xTaskCreatePinnedToCore(tarea_monitor, "monitor", 3072, NULL, PRIO_MONITOR, NULL, NUCLEO_RED);
    } else {
        ESP_LOGW(TAG, "sin Ethernet ni Modbus: el resto sigue funcionando");
    }
#else
    (void)tarea_monitor;
#endif

    consola_iniciar();
    red_iniciar();
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_LOGI(TAG, "listo. Escribe 'ayuda' y Enter");
}
