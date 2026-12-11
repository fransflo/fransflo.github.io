"""
probar_modbus.py - Prueba el servidor Modbus TCP del ESP32 desde la PC.

No necesita instalar nada (solo Python 3).

Ejemplo:
    python probar_modbus.py                      (IP por defecto 192.168.0.50)
    python probar_modbus.py --ip 192.168.0.50 --seg 20 --periodo 0.05

Que hace, en cada ciclo (como lo haria el PLC):
  1. Escribe HR0 = heartbeat (+1 cada ciclo)            -> FC06
  2. Escribe HR1 = numero al azar                       -> FC06
  3. Lee IR0..IR7                                       -> FC04
  4. Comprueba que IR1 (eco) sea igual a lo escrito en HR1
  5. Mide cuanto tarda cada peticion (ida y vuelta)
Al final muestra errores y tiempos minimo / promedio / maximo.
"""
import argparse
import random
import socket
import struct
import time

ap = argparse.ArgumentParser()
ap.add_argument("--ip", default="192.168.0.50")
ap.add_argument("--puerto", type=int, default=502)
ap.add_argument("--seg", type=float, default=10.0, help="duracion de la prueba")
ap.add_argument("--periodo", type=float, default=0.1, help="segundos entre ciclos")
a = ap.parse_args()

NOMBRES = ["contador", "eco", "heartbeat", "comunicacion",
           "escrituras", "peticiones", "clientes", "uptime_s"]


class ClienteModbus:
    """Cliente Modbus TCP minimo: arma la trama MBAP y espera la respuesta."""

    def __init__(self, ip, puerto):
        self.s = socket.create_connection((ip, puerto), timeout=2)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.tid = 0

    def _pedir(self, pdu):
        self.tid = (self.tid + 1) & 0xFFFF
        # MBAP: transaccion, protocolo 0, longitud (unidad + pdu), unidad 1
        self.s.sendall(struct.pack(">HHHB", self.tid, 0, len(pdu) + 1, 1) + pdu)
        cab = self._recibir(7)
        tid, _, lon, _ = struct.unpack(">HHHB", cab)
        resp = self._recibir(lon - 1)
        if tid != self.tid:
            raise RuntimeError("respuesta de otra transaccion")
        if resp[0] & 0x80:
            raise RuntimeError(f"excepcion Modbus {resp[1]} en funcion {resp[0] & 0x7F}")
        return resp

    def _recibir(self, n):
        datos = b""
        while len(datos) < n:
            parte = self.s.recv(n - len(datos))
            if not parte:
                raise ConnectionError("el ESP32 cerro la conexion")
            datos += parte
        return datos

    def escribir(self, dir_, valor):                       # FC06
        self._pedir(struct.pack(">BHH", 6, dir_, valor))

    def leer_input(self, dir_, n):                         # FC04
        r = self._pedir(struct.pack(">BHH", 4, dir_, n))
        return list(struct.unpack(f">{n}H", r[2:2 + 2 * n]))


print(f"Conectando a {a.ip}:{a.puerto} ...")
try:
    cli = ClienteModbus(a.ip, a.puerto)
except OSError as e:
    raise SystemExit(f"No se pudo conectar ({e}).\n"
                     "Revisa: cable, IP de tu PC en 192.168.0.x, 'ping " + a.ip + "'.")
print("Conectado. Probando... (Ctrl+C para parar)\n")

tiempos, errores, ciclos, hb = [], 0, 0, 0
ir = [0] * 8
fin = time.time() + a.seg
ultimo_print = 0
try:
    while time.time() < fin:
        ciclos += 1
        hb = (hb + 1) & 0xFFFF
        valor = random.randint(0, 65535)
        try:
            t0 = time.perf_counter()
            cli.escribir(0, hb)
            cli.escribir(1, valor)
            ir = cli.leer_input(0, 8)
            dt = (time.perf_counter() - t0) * 1000 / 3        # ms por peticion
            tiempos.append(dt)
            if ir[1] != valor:
                errores += 1
                print(f"  ERROR eco: escribi {valor}, el ESP32 devolvio {ir[1]}")
        except (RuntimeError, OSError) as e:
            errores += 1
            print("  ERROR:", e)
            if isinstance(e, OSError):
                break
        if time.time() - ultimo_print > 1:
            ultimo_print = time.time()
            print("  " + "  ".join(f"{n}={v}" for n, v in zip(NOMBRES, ir)))
        time.sleep(a.periodo)
except KeyboardInterrupt:
    pass

print("\n===== resultado =====")
print(f"ciclos: {ciclos}   errores: {errores}")
if tiempos:
    tiempos.sort()
    print(f"tiempo por peticion: min {tiempos[0]:.2f} ms   "
          f"promedio {sum(tiempos) / len(tiempos):.2f} ms   "
          f"max {tiempos[-1]:.2f} ms")
print("Al cerrar el programa, el ESP32 debe avisar 'heartbeat PERDIDO' en ~1 s.")
