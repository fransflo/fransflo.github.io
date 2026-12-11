#include <string.h>
#include "freertos/FreeRTOS.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_eth.h"
#if __has_include("esp_eth_mac_w5500.h")
#include "esp_eth_mac_w5500.h"
#include "esp_eth_phy_w5500.h"
#endif
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_check.h"
#include "lwip/ip4_addr.h"
#include "config.h"
#include "eth_w5500.h"

static const char *TAG = "eth";
static esp_netif_t      *s_netif;
static esp_eth_handle_t  s_eth;
static volatile bool     s_cable, s_ip;

static void al_evento_eth(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch (id) {
    case ETHERNET_EVENT_CONNECTED: {
        eth_speed_t vel; eth_duplex_t dup;
        esp_eth_ioctl(s_eth, ETH_CMD_G_SPEED, &vel);
        esp_eth_ioctl(s_eth, ETH_CMD_G_DUPLEX_MODE, &dup);
        ESP_LOGI(TAG, "CABLE CONECTADO  %s Mbps, %s",
                 vel == ETH_SPEED_100M ? "100" : "10",
                 dup == ETH_DUPLEX_FULL ? "full duplex" : "half duplex");
        s_cable = true;
        break;
    }
    case ETHERNET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "CABLE DESCONECTADO");
        s_cable = false;
        s_ip = false;
        break;
    case ETHERNET_EVENT_START:
        ESP_LOGI(TAG, "driver Ethernet iniciado, esperando cable...");
        break;
    default:
        break;
    }
}

static void al_evento_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    ip_event_got_ip_t *e = data;
    ESP_LOGI(TAG, "IP lista: " IPSTR "  -> prueba 'ping " IPSTR "' desde tu PC",
             IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.ip));
    s_ip = true;
}

esp_err_t eth_iniciar(void)
{
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
    esp_netif_config_t nc = ESP_NETIF_DEFAULT_ETH();
    s_netif = esp_netif_new(&nc);
    esp_netif_dhcpc_stop(s_netif);
    esp_netif_ip_info_t ip = { 0 };
    ip.ip.addr      = ipaddr_addr(NET_IP);
    ip.netmask.addr = ipaddr_addr(NET_MASK);
    ip.gw.addr      = ipaddr_addr(NET_GW);
    ESP_RETURN_ON_ERROR(esp_netif_set_ip_info(s_netif, &ip), TAG, "ip fija");

    gpio_config_t sd = { .pin_bit_mask = 1ULL << PIN_SD_CS, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&sd);
    gpio_set_level(PIN_SD_CS, 1);

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_SPI_MOSI, .miso_io_num = PIN_SPI_MISO, .sclk_io_num = PIN_SPI_SCK,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI_HOST_ID, &bus, SPI_DMA_CH_AUTO), TAG, "bus SPI");

    spi_device_interface_config_t dev = {
        .mode = 0,
        .clock_speed_hz = ETH_SPI_MHZ * 1000 * 1000,
        .queue_size = 20,
        .spics_io_num = PIN_ETH_CS,
    };
    eth_w5500_config_t wc = ETH_W5500_DEFAULT_CONFIG(SPI_HOST_ID, &dev);
#if __has_include("wiznet_mac_common.h")
    wc.base.int_gpio_num   = PIN_ETH_INT;
    wc.base.poll_period_ms = ETH_POLL_MS;
#else
    wc.int_gpio_num   = PIN_ETH_INT;
    wc.poll_period_ms = ETH_POLL_MS;
#endif

    eth_mac_config_t mc = ETH_MAC_DEFAULT_CONFIG();
    mc.flags |= ETH_MAC_FLAG_PIN_TO_CORE;
    mc.rx_task_prio = 15;
    eth_phy_config_t pc = ETH_PHY_DEFAULT_CONFIG();
    pc.reset_gpio_num = PIN_ETH_RST;

    esp_eth_mac_t *mac = esp_eth_mac_new_w5500(&wc, &mc);
    esp_eth_phy_t *phy = esp_eth_phy_new_w5500(&pc);
    esp_eth_config_t ec = ETH_DEFAULT_CONFIG(mac, phy);

    esp_err_t r = esp_eth_driver_install(&ec, &s_eth);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "EL W5500 NO RESPONDE (%s). Revisa:", esp_err_to_name(r));
        ESP_LOGE(TAG, "  - 5 V y GND del modulo W5500 (U401)");
        ESP_LOGE(TAG, "  - que el modulo este bien insertado (pines SCK, MOSI, MISO, CS)");
        ESP_LOGE(TAG, "  - prueba bajar ETH_SPI_MHZ a 10 en config.h");
        return r;
    }
    ESP_LOGI(TAG, "W5500 detectado por SPI a %d MHz", ETH_SPI_MHZ);

    uint8_t m[6];
    esp_read_mac(m, ESP_MAC_ETH);
    esp_eth_ioctl(s_eth, ETH_CMD_S_MAC_ADDR, m);

    esp_netif_attach(s_netif, esp_eth_new_netif_glue(s_eth));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, al_evento_eth, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, al_evento_ip, NULL);
    return esp_eth_start(s_eth);
}

bool eth_cable_conectado(void) { return s_cable; }
bool eth_con_ip(void)          { return s_ip; }

void eth_imprimir_info(void)
{
    uint8_t m[6] = { 0 };
    if (s_eth) esp_eth_ioctl(s_eth, ETH_CMD_G_MAC_ADDR, m);
    ESP_LOGI(TAG, "MAC %02X:%02X:%02X:%02X:%02X:%02X  IP %s  mascara %s  puerta %s",
             m[0], m[1], m[2], m[3], m[4], m[5], NET_IP, NET_MASK, NET_GW);
}
