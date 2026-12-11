# ---------------------------------------------------------------------
# Este proyecto SOLO funciona en ESP32-S3 (usa los GPIO 39-47, que el
# ESP32 normal no tiene). Si sale este error: en la barra inferior de
# VS Code elige el chip "esp32s3" y luego haz "Full Clean".
# ---------------------------------------------------------------------
if(NOT IDF_TARGET STREQUAL "esp32s3")
    message(FATAL_ERROR
        "\n  Chip equivocado: '${IDF_TARGET}'. Este proyecto es para esp32s3.\n"
        "  VS Code -> barra inferior -> chip -> esp32s3, despues Full Clean y Build.\n")
endif()

# Archivos del programa y componentes de ESP-IDF que usa
idf_component_register(
    SRCS "app_main.c" "encoder.c" "motor.c" "servo.c" "trayectoria.c" "control.c" "consola.c"
         "red.c" "eth_w5500.c" "modbus_tcp.c" "registros.c" "plc.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gptimer   # timer de hardware que marca el periodo de 1 ms
             esp_driver_pcnt      # contador de pulsos para los encoders
             esp_driver_mcpwm     # PWM de los motores
             esp_driver_ledc      # PWM del servo
             esp_driver_spi       # bus SPI hacia el W5500
             esp_driver_gpio
             esp_driver_usb_serial_jtag   # consola por USB
             vfs                  # necesario para usar el USB como stdin/stdout
             esp_wifi             # WiFi hacia Node-RED
             nvs_flash            # lo necesita el driver de WiFi
             esp_eth              # driver de Ethernet
             esp_netif            # interfaz de red (IP, mascara, puerta de enlace)
             esp_event            # eventos: cable o WiFi conectado / desconectado
             esp_timer
             lwip)                # pila TCP/IP (sockets)
# En ESP-IDF 6.x el driver del W5500 viene del componente espressif/w5500
# (ver idf_component.yml); se descarga solo al compilar.
