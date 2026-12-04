"""
=====================================================================
 MONITOR DE CURL DE BÍCEPS CON ESP32-CAM + MEDIAPIPE POSE  (v3)
=====================================================================
 Qué hace este programa:
  1. Recibe el video del ESP32-CAM por WiFi con un lector propio
     (más estable que el de OpenCV: no se cuelga y se reconecta solo).
  2. Corrige la orientación (cámara de cabeza / espejo).
  3. Detecta con MediaPipe el hombro, codo, muñeca y cadera.
  4. Dibuja guías punteadas de INICIO y META.
  5. Avisa EN VIVO si te balanceas o despegas el codo.
  6. CADA repetición mal hecha (por cualquier motivo) enciende el LED
     rojo y hace sonar el buzzer. Las correctas, LED verde + bip.
  7. Todas las opciones se manejan con BOTONES en pantalla (clic).

 Uso:
    python monitor_curl.py --ip 192.168.1.50 --reps 10
=====================================================================
"""
import argparse    # Leer opciones de la línea de comandos (--ip, --reps, --brazo)
import math        # Funciones matemáticas
import queue       # Cola de órdenes para el ESP32
import threading   # Hilos: tareas en paralelo
import time        # Medir tiempos

import cv2                 # OpenCV: decodificar imágenes, dibujar y mostrar la ventana
import mediapipe as mp     # MediaPipe: detección de la pose del cuerpo
import numpy as np         # Cálculos con vectores
import requests            # Peticiones HTTP (video y órdenes al ESP32)

# =====================================================================
#  ORIENTACIÓN DE LA CÁMARA (también se cambia con los botones)
# =====================================================================
ROTAR_180 = True         # True = el ESP32-CAM está montado de cabeza
CORREGIR_ESPEJO = True   # True = la imagen llega en espejo; la corrige

# =====================================================================
#  RANGO DEL MOVIMIENTO (ángulo del codo en grados: 180 = recto)
# =====================================================================
ANG_ABAJO = 140          # INICIO: el brazo cuenta como "abajo" por encima de esto
ANG_INICIO_REP = 120     # Al bajar de esto se considera que empezó a subir
ANG_ARRIBA = 65          # META: hay que llegar por debajo de esto
REBOTE = 20              # Grados de cambio de dirección para detectar medias repeticiones

# =====================================================================
#  TÉCNICA
# =====================================================================
UMBRAL_TORSO = 10        # Grados máximos de inclinación del torso (balanceo)
UMBRAL_CODO = 25         # Grados máximos que el codo se separa del torso
MIN_DURACION_REP = 1.0   # Segundos mínimos por repetición (menos = impulso)
MAX_DURACION_REP = 8.0   # Segundos máximos por repetición

# =====================================================================
#  AJUSTES GENERALES
# =====================================================================
MODELO_COMPLEJIDAD = 1   # 0 = más rápido (menos lag), 1 = equilibrado, 2 = más preciso pero lento
VIS_MIN = 0.5            # Confianza mínima de cada punto
SUAVIZADO = 0.5          # 0 a 1: más alto = más rápido pero tiembla
TIEMPO_MENSAJE = 2.0     # Segundos que se muestra cada mensaje
TIEMPO_PERDIDO = 1.0     # Segundos sin ver el brazo para dar la rep por perdida
TIEMPO_SIN_VIDEO = 1.5   # Segundos sin imágenes para mostrar "SIN VIDEO"
VENTANA = "Curl Monitor - ESP32-CAM"   # Título de la ventana

LM = mp.solutions.pose.PoseLandmark
# Puntos de cada brazo: hombro, codo, muñeca, cadera ("izq"/"der" = brazos de la persona)
LADOS = {
    "izq": (LM.LEFT_SHOULDER, LM.LEFT_ELBOW, LM.LEFT_WRIST, LM.LEFT_HIP),
    "der": (LM.RIGHT_SHOULDER, LM.RIGHT_ELBOW, LM.RIGHT_WRIST, LM.RIGHT_HIP),
}
FONT = cv2.FONT_HERSHEY_SIMPLEX
VERDE, ROJO, BLANCO = (0, 200, 0), (0, 0, 255), (255, 255, 255)   # Colores BGR
AMARILLO, GRIS, NARANJA = (0, 220, 255), (170, 170, 170), (0, 140, 255)


# =====================================================================
#  GEOMETRÍA
# =====================================================================
def angulo_entre(v1, v2):
    """Ángulo (0 a 180 grados) entre dos vectores."""
    cos = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-6)
    return math.degrees(math.acos(np.clip(cos, -1.0, 1.0)))


def angulo_codo(hombro, codo, muneca):
    """Ángulo del codo: 180 = recto, ~40 = totalmente doblado."""
    return angulo_entre(hombro - codo, muneca - codo)


def inclinacion_torso(hombro, cadera):
    """Inclinación del torso respecto a la vertical, con signo."""
    v = hombro - cadera
    return math.degrees(math.atan2(v[0], -v[1]))


def rotar(v, grados):
    """Gira un vector 2D."""
    a = math.radians(grados)
    c, s = math.cos(a), math.sin(a)
    return np.array([v[0] * c - v[1] * s, v[0] * s + v[1] * c])


def punto_antebrazo(hombro, codo, largo, angulo, giro):
    """Dónde quedaría la muñeca si el codo tuviera 'angulo' grados."""
    u = hombro - codo
    u = u / (np.linalg.norm(u) + 1e-6)
    return codo + rotar(u, giro * angulo) * largo


def ema(anterior, nuevo):
    """Suavizado exponencial."""
    return nuevo if anterior is None else SUAVIZADO * nuevo + (1 - SUAVIZADO) * anterior


def corregir_imagen(frame, rotar_180, espejo):
    """Aplica la orientación elegida."""
    if rotar_180:
        frame = cv2.flip(frame, -1)    # Giro de 180°
    if espejo:
        frame = cv2.flip(frame, 1)     # Quita el espejo
    return frame


# =====================================================================
#  COMUNICACIÓN CON EL ESP32 (órdenes de LEDs y buzzer)
# =====================================================================
class ESP32:
    """Envía órdenes en un hilo aparte. Reintenta si falla, para que ningún aviso se pierda."""

    def __init__(self, ip):
        self.base = f"http://{ip}"
        self.cola = queue.Queue()
        self.sesion = requests.Session()               # Reutiliza la conexión (más rápido)
        threading.Thread(target=self._worker, daemon=True).start()

    def enviar(self, evento):
        self.cola.put(evento)

    def _worker(self):
        while True:
            ev = self.cola.get()
            for intento in range(3):                   # Hasta 3 intentos
                try:
                    self.sesion.get(f"{self.base}/{ev}", timeout=3)
                    print(f"[ESP32] {ev} -> enviado")
                    break
                except requests.RequestException:
                    time.sleep(0.3)
            else:                                      # Los 3 intentos fallaron
                print(f"[ESP32] {ev} -> NO se pudo enviar (revisa WiFi/alimentacion)")

    def ping(self):
        try:
            return requests.get(f"{self.base}/ping", timeout=3).ok
        except requests.RequestException:
            return False


# =====================================================================
#  LECTOR DE VIDEO MJPEG PROPIO
#  OpenCV a veces acumula retraso o se queda colgado leyendo streams
#  por WiFi. Este lector busca cada JPEG en los datos que llegan, guarda
#  solo el último y, si pasan 3 s sin datos, se reconecta solo.
# =====================================================================
class Camara:
    def __init__(self, url):
        self.url = url
        self.jpg, self.id = None, 0                    # Último JPEG recibido (sin decodificar) y su número
        self.lock = threading.Lock()
        self.activa = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.activa:
            try:
                # timeout=(conexión, lectura): si en 10 s no llegan datos, reconecta
                # (el ESP32 tolera pausas de 6 s, así que esperamos un poco más que él)
                with requests.get(self.url, stream=True, timeout=(5, 10)) as r:
                    print("[CAM] Video conectado")
                    buf = b""
                    for trozo in r.iter_content(chunk_size=8192):
                        if not self.activa:
                            return
                        buf += trozo
                        while True:
                            ini = buf.find(b"\xff\xd8")            # Marca de inicio de JPEG
                            fin = buf.find(b"\xff\xd9", ini + 2)   # Marca de fin de JPEG
                            if ini == -1 or fin == -1:
                                break
                            with self.lock:
                                self.jpg, self.id = buf[ini:fin + 2], self.id + 1
                            buf = buf[fin + 2:]                    # Descarta lo ya usado
                        if len(buf) > 1_000_000:                   # Seguridad: datos basura
                            buf = b""
            except requests.RequestException as e:
                print(f"[CAM] Sin video ({type(e).__name__}), reconectando...")
                self._diagnosticar()
            time.sleep(0.5)

    def _diagnosticar(self):
        """Distingue si se perdió la red o si solo falla el video."""
        base = self.url.split(":81")[0]                # http://192.168.4.1
        try:
            requests.get(f"{base}/ping", timeout=2)
            print("      El ESP32 SI responde: falla solo la camara -> revisa la alimentacion (cargador/cable).")
        except requests.RequestException:
            print("      El ESP32 NO responde: revisa que sigas conectado a 'CurlMonitor' o si el ESP32 se reinicio.")

    def leer(self, ultimo_id):
        """Devuelve (id, imagen) si hay una imagen nueva; si no, (id, None)."""
        with self.lock:
            if self.jpg is None or self.id == ultimo_id:
                return ultimo_id, None
            jpg, fid = self.jpg, self.id
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)  # Decodifica solo la que se usa
        return fid, img

    def cerrar(self):
        self.activa = False


# =====================================================================
#  LÓGICA DEL EJERCICIO
#   ABAJO  -> esperando en la posición de INICIO
#   EN_REP -> repetición en curso; se vigila la técnica en vivo
#  Una repetición termina al volver a INICIO o al detectar que
#  empezaste a subir de nuevo sin haber bajado (media repetición).
# =====================================================================
class MonitorCurl:
    def __init__(self, objetivo, brazo):
        self.objetivo = objetivo
        self.brazo_cfg = brazo
        self.reiniciar()

    def reiniciar(self):
        self.reps = 0
        self.malas = 0
        self.terminado = False
        self.flash_color, self.flash_hasta = None, 0   # Borde de color al acertar/fallar
        self.lado = "der" if self.brazo_cfg == "auto" else self.brazo_cfg
        self._reset_tracking()
        self.mensaje("Baja el brazo a la linea de INICIO", BLANCO, duracion=999)

    def _reset_tracking(self):
        self.estado = "ABAJO"
        self.listo = False                             # True si el brazo estuvo en INICIO
        self.ang_s = self.torso_s = self.brazo_s = self.largo_s = None
        self.torso_base = self.brazo_base = None
        self.t_perdido = None
        self.giro = 1
        self.fallo = False

    def mensaje(self, texto, color, duracion=TIEMPO_MENSAJE):
        self.msg, self.msg_color, self.msg_hasta = texto, color, time.time() + duracion
        if color in (ROJO, VERDE):                     # Destello del borde de la pantalla
            self.flash_color, self.flash_hasta = color, time.time() + 0.6

    def _elegir_lado(self, lms):
        if self.brazo_cfg != "auto" or self.estado != "ABAJO":
            return
        vis = {l: sum(lms[i].visibility for i in idx[:3]) for l, idx in LADOS.items()}
        mejor = max(vis, key=vis.get)
        if mejor != self.lado and vis[mejor] > vis[self.lado] + 0.3:
            self.lado = mejor
            self._reset_tracking()

    def _iniciar_rep(self, ahora, ang, desde_abajo):
        """Arranca el seguimiento de una repetición nueva."""
        self.estado = "EN_REP"
        self.t_ini = ahora
        self.min_ang = ang                             # Punto más alto alcanzado
        self.max_local = ang                           # Punto más bajo al volver a bajar
        self.fase = "sube"                             # "sube" o "baja"
        self.max_dev_torso = 0.0
        self.max_dev_brazo = 0.0
        self.fallo = False
        self.desde_abajo = desde_abajo                 # ¿Empezó desde INICIO?
        if self.torso_base is None:                    # Si nunca estuvo abajo, usa la postura actual
            self.torso_base, self.brazo_base = self.torso_s, self.brazo_s

    def _marcar_fallo(self, motivo):
        """Marca la rep actual como incorrecta EN VIVO (una vez por rep)."""
        if self.fallo:
            return []
        self.fallo = True
        self.malas += 1
        self.mensaje("INCORRECTA: " + motivo, ROJO)
        return ["error"]                               # LED rojo + pitidos

    def procesar(self, landmarks, w, h):
        """Analiza un cuadro. Devuelve (datos_para_dibujar, órdenes_para_el_ESP32)."""
        eventos = []
        ahora = time.time()
        if self.terminado:
            return None, eventos

        lms = landmarks.landmark if landmarks else None
        if lms is not None:
            self._elegir_lado(lms)
        visible = lms is not None and all(lms[i].visibility > VIS_MIN for i in LADOS[self.lado])

        # ---------- Brazo no visible ----------
        if not visible:
            if self.estado == "EN_REP":
                self.t_perdido = self.t_perdido or ahora
                if ahora - self.t_perdido > TIEMPO_PERDIDO:
                    eventos += self._marcar_fallo("brazo fuera de camara")  # También avisa
                    self._reset_tracking()
            return None, eventos
        self.t_perdido = None

        hombro, codo, muneca, cadera = [np.array([lms[i].x * w, lms[i].y * h]) for i in LADOS[self.lado]]
        self.ang_s = ema(self.ang_s, angulo_codo(hombro, codo, muneca))
        self.torso_s = ema(self.torso_s, inclinacion_torso(hombro, cadera))
        self.brazo_s = ema(self.brazo_s, angulo_entre(codo - hombro, cadera - hombro))
        self.largo_s = ema(self.largo_s, float(np.linalg.norm(muneca - codo)))
        ang = self.ang_s

        u, f = hombro - codo, muneca - codo            # Lado hacia el que se dobla el brazo
        cruz = u[0] * f[1] - u[1] * f[0]
        if ang < 165 and abs(cruz) > 1e-3:
            self.giro = 1 if cruz > 0 else -1

        dev_torso = 0.0

        # ---------- Máquina de estados ----------
        if self.estado == "ABAJO":
            if ang > ANG_ABAJO:
                self.listo = True
                self.torso_base, self.brazo_base = self.torso_s, self.brazo_s
            elif ang < ANG_INICIO_REP:
                self._iniciar_rep(ahora, ang, desde_abajo=self.listo)

        elif self.estado == "EN_REP":
            dev_torso = abs(self.torso_s - self.torso_base)
            dev_brazo = self.brazo_s - self.brazo_base
            self.max_dev_torso = max(self.max_dev_torso, dev_torso)
            self.max_dev_brazo = max(self.max_dev_brazo, dev_brazo)
            self.min_ang = min(self.min_ang, ang)

            # Avisos EN VIVO
            if dev_torso > UMBRAL_TORSO:
                eventos += self._marcar_fallo("te estas balanceando")
            elif dev_brazo > UMBRAL_CODO:
                eventos += self._marcar_fallo("codo pegado al cuerpo")

            # Detecta el cambio de dirección (subir -> bajar)
            if self.fase == "sube" and ang > self.min_ang + REBOTE:
                self.fase, self.max_local = "baja", ang
            elif self.fase == "baja":
                self.max_local = max(self.max_local, ang)

            if ang > ANG_ABAJO:                                    # Volvió a INICIO: rep completa
                eventos += self._evaluar(ahora - self.t_ini, bajo_completo=True)
                self.estado, self.listo = "ABAJO", True
                self.torso_base, self.brazo_base = self.torso_s, self.brazo_s
            elif self.fase == "baja" and ang < self.max_local - REBOTE:  # Volvió a subir sin bajar del todo
                eventos += self._evaluar(ahora - self.t_ini, bajo_completo=False)
                self._iniciar_rep(ahora, ang, desde_abajo=False)   # La siguiente empezó a medias
            elif ahora - self.t_ini > MAX_DURACION_REP:            # Demasiado lenta / se quedó a medias
                eventos += self._marcar_fallo("baja hasta la linea de INICIO")
                self.estado, self.listo = "ABAJO", False

        largo = self.largo_s
        info = {
            "puntos": (hombro, codo, muneca, cadera),
            "ang": ang,
            "progreso": float(np.clip((ANG_ABAJO - ang) / (ANG_ABAJO - ANG_ARRIBA), 0, 1)),
            "guia_inicio": punto_antebrazo(hombro, codo, largo, ANG_ABAJO, self.giro),
            "guia_meta": punto_antebrazo(hombro, codo, largo, ANG_ARRIBA, self.giro),
            "arco": [punto_antebrazo(hombro, codo, largo, a, self.giro)
                     for a in range(ANG_ABAJO, ANG_ARRIBA - 1, -6)],
            "en_rep": self.estado == "EN_REP",
            "dev_torso": dev_torso,
            "balanceo": dev_torso > UMBRAL_TORSO,
        }
        return info, eventos

    def _evaluar(self, duracion, bajo_completo):
        """Evalúa la rep terminada. Toda rep mala devuelve 'error' (salvo que ya se avisó en vivo)."""
        errores = []
        if not self.desde_abajo:
            errores.append("empieza desde INICIO")
        if self.min_ang > ANG_ARRIBA:
            errores.append("sube hasta la META")
        if not bajo_completo:
            errores.append("baja hasta INICIO")
        if duracion < MIN_DURACION_REP:
            errores.append("mas lento")

        print(f"Rep: arriba={self.min_ang:.0f} deg  codo={self.max_dev_brazo:.0f}  "
              f"torso={self.max_dev_torso:.0f}  t={duracion:.1f}s  "
              f"-> {'YA AVISADA (mal)' if self.fallo else (errores or 'OK')}")

        if self.fallo:                                 # Ya sonó el error en vivo
            return []
        if errores:
            self.malas += 1
            self.mensaje("INCORRECTA: " + ", ".join(errores), ROJO)
            return ["error"]

        self.reps += 1
        if self.reps >= self.objetivo:
            self.terminado = True
            self.mensaje(f"SERIE COMPLETA! {self.reps} reps", VERDE, duracion=999)
            return ["ok", "done"]
        self.mensaje(f"BIEN! rep {self.reps}", VERDE)
        return ["ok"]


# =====================================================================
#  BOTONES EN PANTALLA
# =====================================================================
ALTO_FILA, MARGEN = 44, 6
ALTO_BARRA = 2 * ALTO_FILA + 3 * MARGEN        # Alto de la barra de botones bajo el video


def calcular_botones(w, h, monitor, rotar_180, espejo):
    """Devuelve la lista de botones: (acción, texto, (x1, y1, x2, y2))."""
    filas = [
        [("reiniciar", "Reiniciar"), ("menos", "Reps -"), ("mas", "Reps +"), ("salir", "Salir")],
        [("brazo", f"Brazo: {monitor.brazo_cfg.upper()}"),
         ("girar", f"Girar 180: {'SI' if rotar_180 else 'NO'}"),
         ("espejo", f"Espejo: {'SI' if espejo else 'NO'}")],
    ]
    botones = []
    for i, fila in enumerate(filas):
        y1 = h + MARGEN + i * (ALTO_FILA + MARGEN)
        ancho = (w - MARGEN * (len(fila) + 1)) / len(fila)
        for j, (accion, texto) in enumerate(fila):
            x1 = int(MARGEN + j * (ancho + MARGEN))
            botones.append((accion, texto, (x1, y1, int(x1 + ancho), y1 + ALTO_FILA)))
    return botones


def dibujar_botones(lienzo, botones, presionado, t_presion):
    for accion, texto, (x1, y1, x2, y2) in botones:
        activo = accion == presionado and time.time() - t_presion < 0.2   # Resalta al hacer clic
        fondo = (110, 110, 110) if activo else ((40, 40, 120) if accion == "salir" else (60, 60, 60))
        cv2.rectangle(lienzo, (x1, y1), (x2, y2), fondo, -1)
        cv2.rectangle(lienzo, (x1, y1), (x2, y2), BLANCO, 1)
        escala = 0.5
        (tw, th), _ = cv2.getTextSize(texto, FONT, escala, 1)
        while tw > (x2 - x1 - 8) and escala > 0.3:     # Achica el texto si no cabe
            escala -= 0.05
            (tw, th), _ = cv2.getTextSize(texto, FONT, escala, 1)
        cv2.putText(lienzo, texto, (x1 + (x2 - x1 - tw) // 2, y1 + (y2 - y1 + th) // 2),
                    FONT, escala, BLANCO, 1, cv2.LINE_AA)


# =====================================================================
#  DIBUJO SOBRE EL VIDEO
# =====================================================================
def a_int(p):
    return (int(p[0]), int(p[1]))


def linea_punteada(img, p1, p2, color, grosor=2, trazo=10, espacio=7):
    p1, p2 = np.array(p1, float), np.array(p2, float)
    dist = np.linalg.norm(p2 - p1)
    if dist < 1:
        return
    for d in np.arange(0, dist, trazo + espacio):
        a = p1 + (p2 - p1) * (d / dist)
        b = p1 + (p2 - p1) * (min(d + trazo, dist) / dist)
        cv2.line(img, a_int(a), a_int(b), color, grosor)


def dibujar(frame, m, info, fps):
    h, w = frame.shape[:2]

    if info:
        hombro, codo, muneca, cadera = info["puntos"]
        # Guías punteadas
        for p in info["arco"]:
            cv2.circle(frame, a_int(p), 3, AMARILLO, -1)
        linea_punteada(frame, codo, info["guia_inicio"], BLANCO)
        linea_punteada(frame, codo, info["guia_meta"], VERDE)
        cv2.putText(frame, "INICIO", a_int(info["guia_inicio"] + [8, 5]), FONT, 0.5, BLANCO, 2)
        cv2.putText(frame, "META", a_int(info["guia_meta"] + [8, -5]), FONT, 0.5, VERDE, 2)
        y_meta = int(info["guia_meta"][1])
        linea_punteada(frame, (0, y_meta), (w - 50, y_meta), VERDE, grosor=1, trazo=14, espacio=10)

        # Brazo
        color_brazo = ROJO if info["balanceo"] else NARANJA
        cv2.line(frame, a_int(hombro), a_int(cadera), GRIS, 2)
        cv2.line(frame, a_int(hombro), a_int(codo), color_brazo, 3)
        cv2.line(frame, a_int(codo), a_int(muneca), color_brazo, 3)
        for p in (hombro, codo, muneca):
            cv2.circle(frame, a_int(p), 7, color_brazo, -1)
            cv2.circle(frame, a_int(p), 9, BLANCO, 2)
        cv2.putText(frame, f"{int(info['ang'])} deg", a_int(codo + [14, 5]), FONT, 0.6, BLANCO, 2)

        # Barra de progreso
        prog = info["progreso"]
        x1, y1, x2, y2 = w - 40, 50, w - 15, h - 70
        cv2.rectangle(frame, (x1, y1), (x2, y2), BLANCO, 2)
        if prog > 0.01:
            y_fill = int(y2 - (y2 - y1) * prog)
            cv2.rectangle(frame, (x1 + 3, y_fill), (x2 - 3, y2 - 3), VERDE if prog >= 1 else (0, 90, 255), -1)
        cv2.putText(frame, f"{int(prog * 100)}%", (x1 - 12, y1 - 10), FONT, 0.5, BLANCO, 1)

        # Aviso grande de balanceo
        if info["balanceo"]:
            texto = "BALANCEO!"
            (tw, th), _ = cv2.getTextSize(texto, FONT, 1.2, 3)
            x = (w - tw) // 2
            cv2.rectangle(frame, (x - 12, 105), (x + tw + 12, 115 + th + 10), ROJO, -1)
            cv2.putText(frame, texto, (x, 115 + th), FONT, 1.2, BLANCO, 3)

    # Panel superior izquierdo
    panel = frame.copy()
    cv2.rectangle(panel, (0, 0), (250, 108), (0, 0, 0), -1)
    cv2.addWeighted(panel, 0.55, frame, 0.45, 0, frame)
    cv2.putText(frame, f"REPS {m.reps}/{m.objetivo}", (10, 32), FONT, 0.9, BLANCO, 2)
    cv2.putText(frame, f"Malas: {m.malas}", (10, 58), FONT, 0.6, ROJO, 2)
    nombre = "DERECHO" if m.lado == "der" else "IZQUIERDO"
    cv2.putText(frame, f"Brazo {nombre}   FPS {fps:.0f}", (10, 80), FONT, 0.5, BLANCO, 1)
    if info and info["en_rep"]:
        color = ROJO if info["balanceo"] else VERDE
        cv2.putText(frame, f"Balanceo: {info['dev_torso']:.0f}/{UMBRAL_TORSO} deg", (10, 100), FONT, 0.5, color, 1)
    else:
        cv2.putText(frame, "Balanceo: --", (10, 100), FONT, 0.5, GRIS, 1)

    # Destello del borde (verde = bien, rojo = mal)
    if m.flash_color and time.time() < m.flash_hasta:
        cv2.rectangle(frame, (0, 0), (w - 1, h - 1), m.flash_color, 12)

    # Mensaje inferior
    if time.time() < m.msg_hasta:
        (tw, th), _ = cv2.getTextSize(m.msg, FONT, 0.6, 2)
        x = max(5, (w - tw) // 2)
        cv2.rectangle(frame, (x - 8, h - 40), (x + tw + 8, h - 40 + th + 16), (0, 0, 0), -1)
        cv2.putText(frame, m.msg, (x, h - 40 + th + 6), FONT, 0.6, m.msg_color, 2)


def aviso_central(img, texto, color):
    """Escribe un aviso grande en el centro de la imagen."""
    h, w = img.shape[:2]
    (tw, th), _ = cv2.getTextSize(texto, FONT, 0.8, 2)
    x, y = (w - tw) // 2, (h + th) // 2
    cv2.rectangle(img, (x - 10, y - th - 12), (x + tw + 10, y + 12), (0, 0, 0), -1)
    cv2.putText(img, texto, (x, y), FONT, 0.8, color, 2)


# =====================================================================
#  PROGRAMA PRINCIPAL
# =====================================================================
def main():
    ap = argparse.ArgumentParser(description="Monitor de curl de biceps con ESP32-CAM")
    # El ESP32-CAM crea su propia red "CurlMonitor" y su IP es SIEMPRE 192.168.4.1,
    # así que ya no hay que escribirla: basta con presionar F5 en IDLE.
    ap.add_argument("--ip", default="192.168.4.1", help="IP del ESP32-CAM (por defecto 192.168.4.1)")
    ap.add_argument("--reps", type=int, help="repeticiones objetivo")
    ap.add_argument("--brazo", choices=["auto", "izq", "der"], default="auto")
    args = ap.parse_args()

    objetivo = args.reps
    while not objetivo or objetivo <= 0:
        try:
            objetivo = int(input("¿Cuántas repeticiones vas a hacer? "))
        except ValueError:
            pass

    esp = ESP32(args.ip)
    while not esp.ping():                              # Espera hasta que el ESP32 responda
        print("No encuentro el ESP32-CAM. Revisa que:")
        print("  1) El ESP32-CAM este encendido (los LEDs parpadean al conectarlo).")
        print("  2) Tu computadora este conectada a la red WiFi 'CurlMonitor' (clave: curl12345).")
        print("Reintentando en 3 segundos... (cierra esta ventana para cancelar)")
        time.sleep(3)
    print("ESP32 conectado.")
    cam = Camara(f"http://{args.ip}:81/stream")
    monitor = MonitorCurl(objetivo, args.brazo)
    esp.enviar("start")

    estado = {"rotar": ROTAR_180, "espejo": CORREGIR_ESPEJO, "salir": False,
              "clic": None, "presionado": None, "t_presion": 0.0}

    def al_hacer_clic(evento, x, y, flags, param):     # OpenCV llama a esto al usar el ratón
        if evento == cv2.EVENT_LBUTTONDOWN:
            estado["clic"] = (x, y)

    def ejecutar(accion):
        """Hace lo que corresponde a cada botón."""
        estado["presionado"], estado["t_presion"] = accion, time.time()
        if accion == "salir":
            estado["salir"] = True
        elif accion == "reiniciar":
            monitor.reiniciar()
            esp.enviar("start")
        elif accion == "mas":
            monitor.objetivo += 1
            if monitor.terminado:                      # Permite seguir después de terminar
                monitor.terminado = False
                monitor.mensaje(f"Objetivo ampliado a {monitor.objetivo}", BLANCO)
        elif accion == "menos":
            if not monitor.terminado:
                monitor.objetivo = max(monitor.reps + 1, monitor.objetivo - 1)
        elif accion == "brazo":
            orden = ["auto", "der", "izq"]
            monitor.brazo_cfg = orden[(orden.index(monitor.brazo_cfg) + 1) % 3]
            monitor.lado = "der" if monitor.brazo_cfg == "auto" else monitor.brazo_cfg
            monitor._reset_tracking()
        elif accion == "girar":
            estado["rotar"] = not estado["rotar"]
            monitor._reset_tracking()
        elif accion == "espejo":
            estado["espejo"] = not estado["espejo"]
            monitor._reset_tracking()

    cv2.namedWindow(VENTANA, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(VENTANA, al_hacer_clic)

    ultimo_id, ultimo_video = 0, None
    t_ultimo, t_prev, fps = time.time(), time.time(), 0.0

    with mp.solutions.pose.Pose(model_complexity=MODELO_COMPLEJIDAD,
                                min_detection_confidence=0.5,
                                min_tracking_confidence=0.5) as pose:
        while not estado["salir"]:
            fid, frame = cam.leer(ultimo_id)
            if frame is not None:                      # Hay imagen nueva: analizar
                ultimo_id = fid
                ahora = time.time()
                fps = 0.8 * fps + 0.2 * (1.0 / max(ahora - t_prev, 1e-3))
                t_prev = t_ultimo = ahora

                frame = corregir_imagen(frame, estado["rotar"], estado["espejo"])
                h, w = frame.shape[:2]
                res = pose.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                info, eventos = monitor.procesar(res.pose_landmarks, w, h)
                for ev in eventos:
                    esp.enviar(ev)
                dibujar(frame, monitor, info, fps)
                ultimo_video = frame

            # Arma la pantalla: video arriba + barra de botones abajo
            if ultimo_video is None:
                video = np.zeros((480, 640, 3), np.uint8)
                aviso_central(video, "Esperando video del ESP32-CAM...", BLANCO)
            else:
                video = ultimo_video.copy()
                if time.time() - t_ultimo > TIEMPO_SIN_VIDEO:
                    aviso_central(video, "SIN VIDEO - reconectando...", AMARILLO)
            h, w = video.shape[:2]
            lienzo = np.vstack([video, np.full((ALTO_BARRA, w, 3), 25, np.uint8)])
            botones = calcular_botones(w, h, monitor, estado["rotar"], estado["espejo"])

            # ¿Se hizo clic en algún botón?
            if estado["clic"]:
                cx, cy = estado["clic"]
                estado["clic"] = None
                for accion, _, (x1, y1, x2, y2) in botones:
                    if x1 <= cx <= x2 and y1 <= cy <= y2:
                        ejecutar(accion)
                        break

            dibujar_botones(lienzo, botones, estado["presionado"], estado["t_presion"])
            cv2.imshow(VENTANA, lienzo)

            k = cv2.waitKey(10) & 0xFF                 # Las teclas siguen funcionando como respaldo
            atajos = {ord("q"): "salir", ord("r"): "reiniciar", ord("+"): "mas", ord("-"): "menos",
                      ord("b"): "brazo", ord("v"): "girar", ord("h"): "espejo"}
            if k in atajos:
                ejecutar(atajos[k])
            if cv2.getWindowProperty(VENTANA, cv2.WND_PROP_VISIBLE) < 1:   # Se cerró con la X
                break

    cam.cerrar()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
