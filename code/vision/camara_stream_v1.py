"""
Transmite la webcam como video MJPEG por HTTP para verlo en el dashboard
de Node-RED (en la laptop o en el celular) y DETECTA MANDARINAS, dando su
posicion.

Direcciones que publica:
    http://<IP-de-la-laptop>:8000/            pagina de prueba (video + datos)
    http://<IP-de-la-laptop>:8000/video       video en vivo (MJPEG) con las detecciones dibujadas
    http://<IP-de-la-laptop>:8000/foto.jpg    una sola foto
    http://<IP-de-la-laptop>:8000/mandarinas  posiciones en JSON (consulta manual)

Y ENVIA las detecciones a Node-RED (pantalla Vision -> "Mandarina objetivo" y
"Mapa de detecciones") con POST a http://localhost:1880/api/vision/pos, unas
--envios veces por segundo (aunque no haya mandarinas: asi la pantalla sabe
que el script esta vivo). Formato:
    {"w": 640, "h": 480, "fps": 14.8, "marco": "camara", "unidad": "mm",
     "detecciones": [{"clase": "mandarina", "conf": 0.91, "bbox": [x1, y1, x2, y2],
                      "u": 320, "v": 240, "x": 12.3, "y": -4.5, "z": 230.0, "objetivo": true}]}
    x, y, z en MILIMETROS respecto a la camara. "objetivo" = la mas cercana.
    --nodered http://IP:1880 si Node-RED esta en otra PC; --nodered no para no enviar.

Uso (en CMD o en la terminal de VS Code):
    pip install opencv-python
    python camara_stream_v1.py                  -> camara 0 (la USB cuando esta conectada)
    python camara_stream_v1.py --camara 1       -> otra camara
    python camara_stream_v1.py --demo           -> sin camara, imagen de prueba
    python camara_stream_v1.py --detector color -> mandarinas por COLOR naranja (no necesita YOLO)
    python camara_stream_v1.py --detector yolo  -> mandarinas con YOLO (pip install ultralytics)
    python camara_stream_v1.py --detector yolo --modelo best.pt   -> con tu modelo entrenado
    python camara_stream_v1.py --detector no    -> solo video

Detener con Ctrl + C.

---------------------------------------------------------------------------
 COMO SE CALCULA LA POSICION
---------------------------------------------------------------------------
 1. En PIXELES: centro (u, v) del recuadro de la mandarina. (0,0) es la
    esquina superior izquierda de la imagen.
 2. En CENTIMETROS respecto a la camara (modelo de camara "pinhole"):
        f  = (ancho/2) / tan(FOV/2)          distancia focal en pixeles
        Z  = f * D_real / d_pixeles          distancia camara -> mandarina
        X  = (u - cx) * Z / f                + a la derecha de la imagen
        Y  = (v - cy) * Z / f                + hacia abajo de la imagen
    D_real = diametro de una mandarina (--diametro, 6 cm por defecto).
    Es una ESTIMACION: el error depende de que tan parecido sea el tamano
    real al de --diametro y de que --fov sea el de tu camara. Para afinar
    --fov: pon una mandarina a una distancia medida (ej. 30 cm) y ajusta
    --fov hasta que "z_cm" marque esa distancia.
 3. Para pasar a coordenadas del ROBOT hace falta saber donde esta montada
    la camara respecto a la base (traslacion + rotacion). Eso no se hace aqui.
"""

import argparse
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("--camara", type=int, default=0, help="indice de la camara (con la USB conectada, la USB suele ser la 0)")
parser.add_argument("--puerto", type=int, default=8000)
parser.add_argument("--ancho", type=int, default=640)
parser.add_argument("--alto", type=int, default=480)
parser.add_argument("--fps", type=float, default=15)
parser.add_argument("--calidad", type=int, default=75, help="calidad JPEG 1-100")
parser.add_argument("--demo", action="store_true", help="usar imagen de prueba en vez de camara")
# --- deteccion ---
parser.add_argument("--detector", choices=["auto", "color", "yolo", "no"], default="auto",
                    help="auto = YOLO si esta instalado, si no por color")
parser.add_argument("--modelo", default=None,
                    help="modelo YOLO .pt (por defecto yolov8n.pt, que detecta 'orange')")
parser.add_argument("--confianza", type=float, default=0.35, help="confianza minima de YOLO (0-1)")
parser.add_argument("--area-min", type=int, default=600, help="area minima en pixeles (detector por color)")
# --- posicion en cm ---
parser.add_argument("--diametro", type=float, default=6.0, help="diametro real de la mandarina en cm")
parser.add_argument("--fov", type=float, default=60.0, help="campo de vision HORIZONTAL de la camara en grados")
# --- envio a Node-RED ---
parser.add_argument("--nodered", default="http://localhost:1880",
                    help="direccion de Node-RED para el POST /api/vision/pos ('no' = no enviar)")
parser.add_argument("--envios", type=float, default=8, help="envios por segundo a Node-RED")
args = parser.parse_args()

ultimo_jpeg = None
ultimo_envio = None          # ultimo paquete para Node-RED (lo toma hilo_nodered)
fps_medido = 0.0
ultimo_json = b'{"mandarinas": [], "n": 0}'
candado = threading.Condition()
corriendo = True

# Rango de color naranja en HSV (OpenCV: H 0-179). Ajustar si la luz cambia.
NARANJA_BAJO = np.array([5, 110, 90])
NARANJA_ALTO = np.array([25, 255, 255])


# ---------------------------------------------------------------------------
#  Camara
# ---------------------------------------------------------------------------
def abrir_camara():
    if sys.platform.startswith("win"):
        cap = cv2.VideoCapture(args.camara, cv2.CAP_DSHOW)  # abre mas rapido en Windows
    else:
        cap = cv2.VideoCapture(args.camara)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.ancho)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.alto)
    if not cap.isOpened():
        print(f"No se pudo abrir la camara {args.camara}. Prueba con --camara 1 o --camara 2")
        sys.exit(1)
    return cap


def cuadro_demo(n):
    img = np.full((args.alto, args.ancho, 3), 40, dtype=np.uint8)
    x = int((n * 8) % args.ancho)
    cv2.circle(img, (x, args.alto // 2), 40, (0, 140, 255), -1)  # "mandarina" naranja
    cv2.putText(img, "DEMO " + time.strftime("%H:%M:%S"), (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
    return img


# ---------------------------------------------------------------------------
#  Detectores: cada uno devuelve una lista de (x1, y1, x2, y2, confianza, clase)
#  Node-RED pinta "buena" en verde y "mala" en rojo si la clase contiene
#  buen/good o mal/bad (modelo propio); cualquier otra clase sale neutra.
# ---------------------------------------------------------------------------
def detector_color(frame):
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
    mascara = cv2.inRange(hsv, NARANJA_BAJO, NARANJA_ALTO)
    nucleo = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, nucleo)   # quita puntitos
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, nucleo)  # rellena huecos
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cajas = []
    for c in contornos:
        area = cv2.contourArea(c)
        if area < args.area_min:
            continue
        perimetro = cv2.arcLength(c, True)
        circularidad = 4 * math.pi * area / (perimetro * perimetro) if perimetro else 0
        if circularidad < 0.55:          # una mandarina es casi redonda
            continue
        x, y, w, h = cv2.boundingRect(c)
        if not 0.6 < w / h < 1.6:
            continue
        cajas.append((x, y, x + w, y + h, round(min(circularidad, 1.0), 2), "mandarina"))
    return cajas


def crear_detector_yolo():
    from ultralytics import YOLO
    ruta = args.modelo or "yolov8n.pt"
    modelo = YOLO(ruta)
    nombres = {int(k): str(v).lower() for k, v in modelo.names.items()}
    # Modelo propio: clase "mandarina"/"mandarin"/"tangerine" o "buena"/"mala".
    # Modelo COCO: "orange".
    clases = [k for k, v in nombres.items()
              if v in ("mandarina", "mandarinas", "mandarin", "tangerine")
              or any(p in v for p in ("buen", "good", "mal", "bad"))]
    if not clases:
        clases = [k for k, v in nombres.items() if v == "orange"]
    if not clases:
        print(f"Aviso: el modelo {ruta} no tiene clase mandarina/orange; se usan todas: {nombres}")
        clases = None
    print(f"YOLO cargado: {ruta}  clases usadas: {[nombres[k] for k in clases] if clases else 'todas'}")

    def detectar(frame):
        r = modelo.predict(frame, classes=clases, conf=args.confianza, verbose=False)[0]
        return [(*map(int, b.xyxy[0].tolist()), round(float(b.conf[0]), 2), nombres.get(int(b.cls[0]), "?"))
                for b in r.boxes]
    return detectar


def elegir_detector():
    if args.detector == "no":
        return None, "no"
    if args.detector in ("yolo", "auto"):
        try:
            return crear_detector_yolo(), "yolo"
        except ImportError:
            if args.detector == "yolo":
                print("No esta instalado ultralytics:  pip install ultralytics")
                sys.exit(1)
            print("ultralytics no instalado -> detector por COLOR")
    return detector_color, "color"


# ---------------------------------------------------------------------------
#  Posicion
# ---------------------------------------------------------------------------
def a_posicion(caja, ancho, alto):
    x1, y1, x2, y2, conf, clase = caja
    u, v = (x1 + x2) / 2, (y1 + y2) / 2
    d_px = max((x2 - x1 + y2 - y1) / 2, 1)                    # diametro aparente
    f = (ancho / 2) / math.tan(math.radians(args.fov) / 2)    # focal en pixeles
    z = f * args.diametro / d_px
    x = (u - ancho / 2) * z / f
    y = (v - alto / 2) * z / f
    return {
        "u": int(u), "v": int(v),                             # centro en pixeles
        "caja": [int(x1), int(y1), int(x2), int(y2)],
        "diametro_px": round(d_px, 1),
        "x_cm": round(x, 1), "y_cm": round(y, 1), "z_cm": round(z, 1),
        "confianza": conf,
        "clase": clase,
    }


def paquete_nodered(mandarinas, ancho, alto):
    """Formato de POST /api/vision/pos (nodo 'Normalizar posicion' de Node-RED)."""
    dets = []
    for i, m in enumerate(mandarinas):
        dets.append({
            "clase": m["clase"], "conf": m["confianza"], "bbox": m["caja"],
            "u": m["u"], "v": m["v"],
            "x": round(m["x_cm"] * 10, 1), "y": round(m["y_cm"] * 10, 1), "z": round(m["z_cm"] * 10, 1),
            "objetivo": i == 0,                               # la mas cercana (lista ordenada por z)
        })
    return {"w": ancho, "h": alto, "fps": round(fps_medido, 1), "marco": "camara",
            "unidad": "mm", "detecciones": dets}


def hilo_nodered():
    """Envia a Node-RED el ultimo paquete, --envios veces por segundo.
    Va en su propio hilo: si Node-RED no responde, la camara no se traba."""
    import urllib.request
    url = args.nodered.rstrip("/") + "/api/vision/pos"
    periodo = 1.0 / max(args.envios, 0.5)
    conectado = None
    while corriendo:
        t0 = time.time()
        with candado:
            datos = ultimo_envio
        if datos is not None:
            try:
                req = urllib.request.Request(url, data=datos, method="POST",
                                             headers={"Content-Type": "application/json"})
                with urllib.request.urlopen(req, timeout=2) as r:
                    r.read()
                if conectado is not True:
                    print(f"Node-RED: enviando posiciones a {url}")
                conectado = True
            except Exception as e:
                if conectado is not False:
                    print(f"Node-RED no responde en {url} ({e}); sigo intentando...")
                conectado = False
        espera = periodo - (time.time() - t0)
        time.sleep(espera if espera > 0 else 0.05)


def dibujar(frame, mandarinas):
    alto, ancho = frame.shape[:2]
    cv2.drawMarker(frame, (ancho // 2, alto // 2), (200, 200, 200), cv2.MARKER_CROSS, 20, 1)
    for i, m in enumerate(mandarinas):
        x1, y1, x2, y2 = m["caja"]
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.drawMarker(frame, (m["u"], m["v"]), (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
        t1 = f"#{i} ({m['u']},{m['v']})px {m['confianza']:.2f}"
        t2 = f"X{m['x_cm']:+.1f} Y{m['y_cm']:+.1f} Z{m['z_cm']:.1f} cm"
        for k, t in enumerate((t1, t2)):
            pos = (x1, max(y1 - 24 + 14 * k, 12))
            cv2.putText(frame, t, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
            cv2.putText(frame, t, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    cv2.putText(frame, f"mandarinas: {len(mandarinas)}", (10, alto - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)


# ---------------------------------------------------------------------------
#  Bucle principal
# ---------------------------------------------------------------------------
def bucle_captura():
    global ultimo_jpeg, ultimo_json, ultimo_envio, fps_medido
    detectar, tipo = elegir_detector()
    print("Detector:", tipo)

    cap = None if args.demo else abrir_camara()
    n = 0
    periodo = 1.0 / args.fps
    t_ant = time.time()
    while corriendo:
        t0 = time.time()
        if args.demo:
            frame = cuadro_demo(n)
        else:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.1)
                continue

        mandarinas = []
        if detectar is not None:
            alto, ancho = frame.shape[:2]
            mandarinas = [a_posicion(c, ancho, alto) for c in detectar(frame)]
            mandarinas.sort(key=lambda m: m["z_cm"])          # la mas cercana primero
            dibujar(frame, mandarinas)

        datos_json = json.dumps({
            "t": round(time.time(), 3),
            "detector": tipo,
            "imagen": [frame.shape[1], frame.shape[0]],
            "n": len(mandarinas),
            "mandarinas": mandarinas,
        }).encode()

        envio = json.dumps(paquete_nodered(mandarinas, frame.shape[1], frame.shape[0])).encode()

        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, args.calidad])
        if ok:
            with candado:
                ultimo_jpeg = buf.tobytes()
                ultimo_json = datos_json
                if detectar is not None:
                    ultimo_envio = envio
                candado.notify_all()
        n += 1
        dt = time.time() - t_ant
        t_ant = time.time()
        if dt > 0:
            fps_medido = 1 / dt if fps_medido == 0 else 0.9 * fps_medido + 0.1 / dt
        espera = periodo - (time.time() - t0)
        if espera > 0:
            time.sleep(espera)
    if cap is not None:
        cap.release()


PAGINA = b"""<!doctype html><html><head><meta name="viewport" content="width=device-width">
<title>Camara</title></head><body style="margin:0;background:#111;color:#0f0;font-family:monospace">
<img src="/video" style="width:100%;height:auto;display:block">
<pre id="d" style="padding:8px;white-space:pre-wrap"></pre>
<script>
setInterval(async()=>{try{const r=await fetch('/mandarinas');
document.getElementById('d').textContent=JSON.stringify(await r.json(),null,1)}catch(e){}},500);
</script></body></html>"""


class Manejador(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass  # no llenar la consola

    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(PAGINA)
        elif self.path.startswith("/mandarinas"):
            with candado:
                datos = ultimo_json
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(datos)))
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(datos)
        elif self.path.startswith("/foto.jpg"):
            with candado:
                candado.wait(timeout=2)
                datos = ultimo_jpeg
            if datos is None:
                self.send_error(503, "Aun no hay imagen")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(datos)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(datos)
        elif self.path.startswith("/video"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            try:
                while corriendo:
                    with candado:
                        candado.wait(timeout=2)
                        datos = ultimo_jpeg
                    if datos is None:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(datos)).encode() + b"\r\n\r\n" + datos + b"\r\n")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass  # el navegador cerro la conexion
        else:
            self.send_error(404)


if __name__ == "__main__":
    hilo = threading.Thread(target=bucle_captura, daemon=True)
    hilo.start()
    if args.nodered.lower() != "no" and args.detector != "no":
        threading.Thread(target=hilo_nodered, daemon=True).start()
    servidor = ThreadingHTTPServer(("0.0.0.0", args.puerto), Manejador)
    servidor.daemon_threads = True
    print(f"Video en:       http://localhost:{args.puerto}/video")
    print(f"Mandarinas en:  http://localhost:{args.puerto}/mandarinas")
    print(f"Prueba en:      http://localhost:{args.puerto}/")
    print("Ctrl + C para detener")
    try:
        servidor.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        corriendo = False
        servidor.server_close()
        print("Detenido.")
