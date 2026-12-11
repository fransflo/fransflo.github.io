#pragma once
#include "driver/gpio.h"
#include "driver/spi_master.h"

#define N_EJES  3

#define CANAL_DE_JUNTA      {  2,       1,         3 }

#define JUNTA_ACTIVA        {  1,       1,         1 }

#define PINES_MOTOR  { {GPIO_NUM_41, GPIO_NUM_42}, {GPIO_NUM_39, GPIO_NUM_40}, {GPIO_NUM_21, GPIO_NUM_47} }
#define PINES_ENC    { {GPIO_NUM_4,  GPIO_NUM_5 }, {GPIO_NUM_1,  GPIO_NUM_2 }, {GPIO_NUM_15, GPIO_NUM_16} }

#define MOTOR_PWM_HZ       20000
#define MOTOR_PWM_RES_HZ   10000000

#define MOTOR_SENTIDO_CANAL  { +1, +1, +1 }
#define ENC_SENTIDO_CANAL    { +1, +1, +1 }

#define SENTIDO_JUNTA        { +1, +1, +1 }

#define N_CAJA_MOTOR         { 17.14f, 16.0f, 16.0f }
#define PULSOS_X_FLANCOS     (11.0f * 4.0f)

#define REDUC_EXTRA_HOMBRO   (350.0f / 130.0f)
#define TRANSMISION          { 157.0f / 20.0f, 30.0f * REDUC_EXTRA_HOMBRO, 30.0f }

#define DH_D1   50.75f
#define DH_A2   282.46f
#define DH_A3   279.09f

#define PIN_SERVO        GPIO_NUM_9
#define SERVO_US_MIN     500
#define SERVO_US_MAX     2500
#define SERVO_GRADOS_MAX 180.0f
#define SERVO_VEL_MAX    180.0f
#define SERVO_INICIO     90.0f

#define GARRA_ABIERTA    30.0f
#define GARRA_CERRADA    65.0f
#define GARRA_MIN        0.0f
#define GARRA_MAX        180.0f

#define PERIODO_US   1000
#define DT           (PERIODO_US * 1e-6f)

#define VEL_MOTOR_MAX  2050.0f

#define GAN_INICIALES {                                             \
                  \
    {   8.0f,   0.001f,  0.01f,  1.0f/VEL_MOTOR_MAX },    \
    {   8.0f,   0.001f,  0.01f,  1.0f/VEL_MOTOR_MAX },    \
    {   8.0f,   0.001f,  0.01f,  1.0f/VEL_MOTOR_MAX },    \
}

#define VMAX_JUNTA      {  20.0f,  10.0f,  25.0f }
#define AMAX_JUNTA      {  40.0f,  20.0f,  50.0f }

#define T_MIN_MOV        6.0f

#define DUTY_MAX         0.95f
#define FILTRO_VEL_HZ    40.0f
#define VENTANA_VEL      10

#define LIM_MIN          { -180.f,  24.f,  -86.f }
#define LIM_MAX          { +180.f, 156.f,  +86.f }

#define MARGEN_LIMITE    2.0f

#define POSE_CERO        {   0.f,  90.f,   0.f }

#define ERROR_SEGUIM_MAX 0.0f

#define TOL_LLEGADA      0.5f
#define ESPERA_LLEGADA_MS 3000

#define POSES {                                                     \
    { "inicio",    {   0.f,  90.f,   0.f }, GARRA_ABIERTA },        \
    { "recoger",   {  45.f,  50.f, -60.f }, GARRA_CERRADA },        \
    { "medio",     {   0.f,  80.f, -40.f }, GARRA_CERRADA },        \
    { "depositar", { -60.f,  60.f, -50.f }, GARRA_ABIERTA },        \
    { "inicio",    {   0.f,  90.f,   0.f }, GARRA_ABIERTA },        \
}
#define PAUSA_POSE_MS    600
#define PAUSA_GARRA_MS   900

#define TRAYECTORIA {                \
    {  30.f,  75.f, -30.f },         \
    {  45.f,  60.f, -45.f },         \
    { -30.f, 100.f,  30.f },         \
    { -15.f,  80.f,  20.f },         \
}
#define TRAY_REGRESO       {   0.f,  90.f,   0.f }
#define PAUSA_PUNTO_MS     1000
#define ESPERA_REGRESO_MS  5000

#define WIFI_SSID   "NOMBRE_DE_TU_WIFI"
#define WIFI_PASS   "CLAVE_DE_TU_WIFI"

#define UDP_PUERTO_ESP      5005
#define UDP_PUERTO_NODERED  5006
#define TEL_HZ              20

#define NODERED_IP          ""

#define RED_TIMEOUT_MS          3000
#define PARAR_SI_SE_PIERDE_RED  1

#define USAR_ETHERNET   1

#define SPI_HOST_ID     SPI2_HOST
#define PIN_SPI_SCK     GPIO_NUM_11
#define PIN_SPI_MOSI    GPIO_NUM_13
#define PIN_SPI_MISO    GPIO_NUM_14
#define PIN_ETH_CS      GPIO_NUM_12
#define PIN_SD_CS       GPIO_NUM_10

#define ETH_SPI_MHZ     20

#define PIN_ETH_INT     (-1)
#define ETH_POLL_MS     2
#define PIN_ETH_RST     (-1)

#define NET_IP          "192.168.0.50"
#define NET_MASK        "255.255.255.0"
#define NET_GW          "192.168.0.1"

#define MODBUS_PUERTO   502
#define MODBUS_CLIENTES 4
#define N_HOLDING       20
#define N_INPUT         20
#define IR_EN_FC03      100

#define HEARTBEAT_MS    1000

#define NUCLEO_CONTROL   1
#define NUCLEO_CONSOLA   0
#define NUCLEO_RED       0
#define PRIO_CONTROL     (configMAX_PRIORITIES - 2)
#define PRIO_MODBUS      12
#define PRIO_RED         6
#define PRIO_TELEMETRIA  5
#define PRIO_CONSOLA     4
#define PRIO_RUTINA      3
#define PRIO_MONITOR     3

#define PIN_DEBUG        GPIO_NUM_38
