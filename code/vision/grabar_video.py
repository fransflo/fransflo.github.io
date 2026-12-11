"""
Graba videos con la webcam para el dataset de mandarinas.

Teclas (con la ventana de video seleccionada):
  r  -> empezar / detener la grabación
  q  -> salir

Los videos se guardan en la carpeta "videos/".
"""
import cv2
import os
import time
from datetime import datetime

# ---------------- CONFIGURACIÓN ----------------
CAMARA = 0            # 0 = primera cámara. Si sale la cámara de la laptop, prueba 1 o 2
ANCHO, ALTO = 1280, 720
CARPETA = "videos"
ETIQUETA = "mandarinas"   # prefijo del nombre del archivo (ej. "brazo", "faja")
# -----------------------------------------------

os.makedirs(CARPETA, exist_ok=True)

# En Windows CAP_DSHOW abre la cámara más rápido
cap = cv2.VideoCapture(CAMARA, cv2.CAP_DSHOW) if os.name == "nt" else cv2.VideoCapture(CAMARA)
# MJPG permite a la mayoría de webcams USB dar más fps a 720p
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, ANCHO)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, ALTO)

if not cap.isOpened():
    raise SystemExit(f"No se pudo abrir la cámara {CAMARA}. Prueba otro número en CAMARA.")

ancho = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
alto = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
print(f"Cámara abierta: {ancho}x{alto}")
print("Espera 2-3 segundos a que se estabilicen los FPS antes de grabar.")
print("Pulsa 'r' para grabar/detener y 'q' para salir.")

grabando = False
writer = None
inicio = 0
frames_grabados = 0

# Medición de los FPS REALES de la cámara (la cámara suele "mentir" sobre sus fps)
fps_real = None
t_anterior = time.time()

while True:
    ok, frame = cap.read()
    if not ok:
        print("No se pudo leer de la cámara.")
        break

    ahora = time.time()
    dt = ahora - t_anterior
    t_anterior = ahora
    if dt > 0:
        inst = 1.0 / dt
        fps_real = inst if fps_real is None else 0.9 * fps_real + 0.1 * inst

    if grabando:
        writer.write(frame)  # se guarda el frame limpio, sin textos
        frames_grabados += 1

    # Vista previa con indicadores (esto NO se guarda)
    vista = frame.copy()
    nitidez = cv2.Laplacian(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()
    cv2.putText(vista, f"Nitidez: {nitidez:.0f}   FPS: {fps_real or 0:.1f}", (10, alto - 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    if grabando:
        seg = time.time() - inicio
        cv2.circle(vista, (25, 25), 10, (0, 0, 255), -1)
        cv2.putText(vista, f"REC {seg:.0f}s", (45, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imshow("Grabador de mandarinas", vista)

    tecla = cv2.waitKey(1) & 0xFF
    if tecla == ord("r"):
        if not grabando:
            nombre = f"{ETIQUETA}_{datetime.now():%Y%m%d_%H%M%S}.mp4"
            ruta = os.path.join(CARPETA, nombre)
            fps_video = max(1.0, round(fps_real or 15.0, 1))  # se graba con los fps medidos
            writer = cv2.VideoWriter(ruta, cv2.VideoWriter_fourcc(*"mp4v"), fps_video, (ancho, alto))
            grabando, inicio, frames_grabados = True, time.time(), 0
            print(f"Grabando: {ruta}  (a {fps_video} fps)")
        else:
            grabando = False
            writer.release()
            duracion = time.time() - inicio
            print(f"Guardado: {duracion:.0f} s, {frames_grabados} frames "
                  f"(~{frames_grabados / max(duracion, 0.1):.1f} fps reales)")
    elif tecla == ord("q"):
        break

if writer is not None and grabando:
    writer.release()
cap.release()
cv2.destroyAllWindows()