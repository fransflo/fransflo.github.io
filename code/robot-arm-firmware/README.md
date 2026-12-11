# robot_eth_test – firmware del brazo para el SCADA de Node-RED

Une en un solo programa, para la placa Robot_Modular rev 0.7 (ESP32-S3 N16R8):

- **Control del brazo** de `robot_brazo_trayectoria_v8`: J1 base, J2 hombro, J3 codo y garra, con trayectoria trapezoidal sincronizada.
- **WiFi + UDP** para el flujo `robot_scada_v3.json` (lo nuevo: `main/red.c`).
- **Ethernet W5500 + Modbus TCP** para el PLC, igual que antes.

```
 ESP32-S3  ──WiFi o cable, UDP──►  Node-RED (laptop)
   telemetria 20/s (al puerto 5006)     Dashboard 2.0, 7 pantallas
   ◄── comandos (puerto 5005)

 ESP32-S3  ◄──Ethernet, Modbus TCP──►  PLC S7-1200 (puerto 502)
```

## Archivos

| Archivo | Que hace |
|---|---|
| `main/config.h` | **Toda la configuracion**: WiFi, juntas, limites, ganancias, poses, garra, red |
| `main/control.c` | Lazo de 1 kHz en el nucleo 1 |
| `main/trayectoria.c` | Perfil trapezoidal sincronizado |
| `main/consola.c` | Comandos (USB y red), rutina de poses, verificacion de llegada y fallas |
| `main/red.c` | WiFi, telemetria, eventos y comandos por UDP |
| `main/motor.c`, `encoder.c`, `servo.c` | MCPWM 20 kHz, PCNT x4, LEDC 50 Hz |
| `main/eth_w5500.c`, `modbus_tcp.c`, `registros.c` | Ethernet y servidor Modbus |
| `herramientas/probar_modbus.py` | Cliente Modbus de prueba para la PC |

## Puesta en marcha

**1. Tu red.** En `main/config.h`, seccion **6. WIFI**:
```c
#define WIFI_SSID   "NOMBRE_DE_TU_WIFI"
#define WIFI_PASS   "CLAVE_DE_TU_WIFI"
```
La laptop debe estar en la misma red, y el ESP32-S3 solo usa **2.4 GHz**. Mientras diga `NOMBRE_DE_TU_WIFI`, el WiFi queda apagado.

**2. Compilar y cargar.** Chip **esp32s3**, Build → Flash → Monitor, por el conector **USB**. Debe salir:
```
red: WiFi conectado. IP del ESP32: 192.168.x.x
red: Node-RED conectado desde 192.168.x.y      <- cuando Node-RED ya esta corriendo
```
Si no hay W5500 solo sale un aviso: el brazo y el WiFi siguen funcionando.

**3. Node-RED.** Abre `http://localhost:1880/dashboard`. Cierra `simulador_esp32_v1.py` si lo tienes abierto, porque usa el mismo puerto 5005. La guia completa del SCADA esta en `Downloads/scada_robot/LEEME.md`.

**4. Primera prueba, con el brazo libre de obstaculos y a mano el corte de los 12 V.**

1. **Sentido de cada junta**, antes de `on`: `duty 1 15`, mira que J1 suba en `estado`, `duty 1 0`. Repite con las juntas 2 y 3 y termina con `x`.
   - Si el brazo gira al reves pero el numero sube: `SENTIDO_JUNTA`.
   - Si gira bien pero el numero baja: `ENC_SENTIDO_CANAL`.
2. **Referencia**: base al frente y brazo vertical, y pulsa *Fijar referencia* (`cero`).
3. **Encender** (`on`): los motores mantienen la posicion.
4. **Mover** poco a poco: `ir 10 80 0`. Debe salir `# EN POSICION`.
5. **Prueba cada pose sola y despacio** antes de `rutina`: baja la velocidad con `lim 1 15 30`, `lim 2 10 20`, `lim 3 10 20` y usa `pose recoger`, `pose medio`, `pose depositar`. Ten el dedo en PARO. Las poses se calcularon con la tabla DH y los modelos 3D, pero el calculo no conoce mesas ni objetos alrededor del brazo.
6. **Ajusta la garra** en `GARRA_ABIERTA` / `GARRA_CERRADA`: siguen siendo valores de prueba, y `pose` y `rutina` la mueven.

## Comandos (iguales por USB y en la consola del SCADA)

| Comando | Accion |
|---|---|
| `cero [q1 q2 q3]` | El brazo **esta** en esa pose (por defecto 0, 90, 0) |
| `on` / `x` | Habilitar (requiere `cero`) / apagar y frenar |
| `ir <q1> <q2> <q3>` | Mover las tres juntas, sincronizadas |
| `j <junta> <grados>` / `jr <junta> <+-grados>` | Mover una junta, a un angulo o relativo |
| `pose <nombre>` / `poses` | Ir a una pose y mover la garra / ver la lista |
| `rutina [veces]` / `parar` | Recorrer las poses (0 = sin fin) / frenar suave |
| `abrir`, `cerrar`, `servo <grados>` | Garra |
| `lim <junta> <vmax> <amax>`, `set <junta> <kp\|kv\|ki\|kff> <valor>`, `gan <junta>` | Ajustes en vivo (se pierden al reiniciar) |
| `reset` | Borra la falla; los motores quedan apagados hasta `on` |
| `duty <junta> <%>` | Prueba en lazo abierto |
| `estado`, `cuentas`, `cfg`, `tel <hz>`, `ver <junta>`, `ayuda` | Diagnostico |
| `motor <n> on\|off`, `todo off` | Salidas del **PLC** por Modbus (no mueven el brazo) |

Un numero mal escrito (`ir a 90 0`) se rechaza: nunca se interpreta como 0.

## Protocolo con Node-RED

- **Node-RED → ESP32 (UDP 5005):** `hb` cada segundo, mas los comandos de la tabla.
- **ESP32 → Node-RED (UDP 5006):**
  - `{"t":"hola",...}` por broadcast mientras nadie le habla. No hay que escribir ninguna IP.
  - `{"t":"tel",...}` 20 veces por segundo: `q r o v d e` (arreglos por junta), `x y z g en cero mov falla rut rssi calc ms id tm T m`.
  - `{"t":"ev","tipo":"llegada"|"falla"|"ciclo",...}` al terminar un movimiento, al ocurrir una falla y en cada ciclo de rutina.
  - `{"t":"cfg",...}` limites, ganancias y poses: al conectarse, con `cfg` y tras `set` o `lim`.
  - Texto: las respuestas de los comandos.

Si tu red bloquea los broadcast (WiFi de universidad, por ejemplo), escribe la IP de la laptop en `NODERED_IP`.

**Codigos de falla** (`falla` en la telemetria):

| Codigo | Significado |
|---|---|
| 1 a 3 | Error de seguimiento en J1 a J3 (solo si `ERROR_SEGUIM_MAX` > 0) |
| 4 | El lazo no cumple 1 ms |
| 5 a 7 | J1 a J3 pasaron el limite + `MARGEN_LIMITE`. El SCADA muestra "Codigo 5..7"; el texto completo sale en su consola |

## Protecciones

- Al encender los motores estan frenados; `on` no se acepta sin `cero`.
- Rango de cada junta en `LIM_MIN` / `LIM_MAX`: base ±180°, hombro 24° a 156° (90 = vertical), codo ±86° (los mismos del nodo "Rango de operacion" de Node-RED). Una orden fuera de rango se limita y se avisa. En el limite, el duty hacia afuera es 0.
- **Falla por salirse del rango:** en control de posicion, si una junta pasa 2° (`MARGEN_LIMITE`) mas alla de su rango, frena todos los motores. Para volver: `reset`, `duty <junta> <%>` hacia adentro, `duty <junta> 0` y `on`.
- **Si se pierde Node-RED mas de 3 s** (`PARAR_SI_SE_PIERDE_RED`): frena suave, detiene la rutina y **mantiene la posicion con los motores activos**, para que el brazo no caiga. Sin Node-RED conectado desde el arranque, el USB funciona normal.
- **La falla por error de seguimiento esta desactivada** (`ERROR_SEGUIM_MAX 0`): el brazo no se frena si se atrasa, y un encoder desconectado no se detecta, porque la posicion medida deja de cambiar y nunca sale del rango.
- **El puerto UDP no tiene clave**: cualquier equipo de la misma red puede enviar comandos al brazo. Usa una red tuya, no una compartida.
- Ten a mano un corte fisico de los 12 V.

## Ethernet y Modbus

IP fija `192.168.0.50`, puerto 502. El WiFi debe estar en una red **distinta** de `192.168.0.x`, o el ESP32 no sabra por cual interfaz responder. El SCADA tambien funciona por el cable: pon la PC en `192.168.0.10` y deja el WiFi apagado o en otra red.

**Holding** (el cliente escribe; S7-1200: 40001 = HR0)

| Reg | Uso |
|---|---|
| HR0 | Heartbeat: el cliente lo cambia cada ciclo; si no cambia en 1 s → "sin comunicacion" |
| HR1 | Eco: el ESP32 lo devuelve en IR1 |
| HR2 | El PLC devuelve el estado real de sus salidas (bit0 = motor 1...) |
| HR3 | **Modo PLC**: bit0 = objeto detectado (sensor IR), bit1 = faja en marcha |
| HR4–HR19 | Libres |

**Input** (el cliente lee con FC04; S7-1200: 30001 = IR0. Tambien con FC03 desde la direccion 100)

| Reg | Uso |
|---|---|
| IR0 | Contador, +1 cada 100 ms |
| IR1 / IR2 | Copia de HR1 / de HR0 |
| IR3 | 1 = heartbeat OK |
| IR4 / IR5 / IR6 | Escrituras / peticiones / clientes conectados |
| IR7 | Segundos desde el arranque |
| IR8 | Ordenes de la consola (`motor 1 on`): bit0 = motor 1... |
| IR9 | **Modo PLC**: estado del robot. bit0 motores ON, bit1 posicion inicial, bit2 recolectando, bit3 modo PLC, bit4 falla, bit5 moviendo. Fuera del modo PLC = 0 |

Prueba desde la PC, en `herramientas`: `python probar_modbus.py --seg 20` (debe mostrar 0 errores).

PLC: `MB_CLIENT` con IP 192.168.0.50 y puerto 502. Leer: `MB_MODE = 0`, `MB_DATA_ADDR = 30001`, `MB_DATA_LEN = 10`. Escribir: `MB_MODE = 1`, `MB_DATA_ADDR = 40001`, `MB_DATA_LEN = 4`.

### Modo PLC (faja + sensor IR) - `main/plc.c`

- **Apagado (al encender el ESP32):** el robot es independiente. HR3 se ignora e IR9 = 0.
- **Encendido** con `plc 1` (lo envia Node-RED desde el switch *Trabajar con PLC*, pagina PLC):
  - IR9 publica el estado real del robot (motores ON, posicion inicial...).
  - Cuando el bit0 de HR3 (objeto detectado) pasa de 0 a 1 y el PLC esta comunicando (heartbeat en HR0), el ESP32 envia `{"t":"ev","tipo":"objeto"}` y Node-RED arranca el ciclo de recoleccion.
  - Node-RED envia `plc_rec 1|0` mientras dura el ciclo: sale en el bit2 de IR9.
- Si el PLC deja de comunicar el robot no se detiene: solo deja de recibir objetos.
- `plc` sin argumento muestra el estado; tambien sale en `estado`. La telemetria trae `plc`, `plcok` y `obj`.

## Si algo no va bien

| Sintoma | Que hacer |
|---|---|
| El dashboard dice "Buscando..." | Misma red y 2.4 GHz; firewall: permitir UDP 5006 a Node.js; o usa `NODERED_IP` |
| No conecta al WiFi | Revisa nombre y clave, respetando mayusculas |
| "EL W5500 NO RESPONDE" | 5 V y GND del modulo, que este bien insertado, o baja `ETH_SPI_MHZ` a 10 |
| El motor empuja sin parar al dar `on` | Sentido invertido: `x` y repite la prueba de sentido |
| `# NO LLEGO` | Sube `ki` un poco (friccion) o baja `lim` (falta torque) |
| Vibra quieto | `set <j> kv 0.0007` |
| Cambie `sdkconfig.defaults` y no hizo efecto | Borra `sdkconfig` y haz Full Clean |
