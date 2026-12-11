"""
Extrae fotos de todos los videos de la carpeta "videos/".
Guarda 1 foto cada CADA_SEG segundos y descarta las borrosas.
Las fotos quedan en "frames/<nombre_del_video>/".
"""
import cv2
import os
import glob

# ---------------- CONFIGURACIÓN ----------------
CARPETA_VIDEOS = "videos"
CARPETA_SALIDA = "frames"
CADA_SEG = 0.3           # 0.5 = 2 fotos por segundo
UMBRAL_NITIDEZ = 20   # súbelo si pasan fotos borrosas, bájalo si descarta demasiadas
# -----------------------------------------------

videos = glob.glob(os.path.join(CARPETA_VIDEOS, "*.mp4"))
if not videos:
    raise SystemExit("No hay videos .mp4 en la carpeta 'videos/'.")

total = 0
for video in videos:
    nombre = os.path.splitext(os.path.basename(video))[0]
    salida = os.path.join(CARPETA_SALIDA, nombre)
    os.makedirs(salida, exist_ok=True)

    cap = cv2.VideoCapture(video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    paso = max(1, int(fps * CADA_SEG))

    i = guardadas = borrosas = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if i % paso == 0:
            gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if cv2.Laplacian(gris, cv2.CV_64F).var() >= UMBRAL_NITIDEZ:
                cv2.imwrite(os.path.join(salida, f"{nombre}_{i:05d}.jpg"), frame)
                guardadas += 1
            else:
                borrosas += 1
        i += 1
    cap.release()
    total += guardadas
    print(f"{nombre}: {guardadas} fotos guardadas, {borrosas} borrosas descartadas")

print(f"\nTotal: {total} fotos en '{CARPETA_SALIDA}/'")