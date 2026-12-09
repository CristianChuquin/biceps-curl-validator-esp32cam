"""
=====================================================================
 MONITOR DE CURL DE BÍCEPS CON ESP32-CAM + MEDIAPIPE POSE  (v4.5)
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
  8. (v4) GUARDA LOS DATOS para la validación, en la carpeta
     datos_validacion/ junto a este archivo, tres CSV por sesión:
       reps_*.csv     una fila por repetición (serie, etiqueta real,
                      ángulos, duración, veredicto, motivo, cortes de video)
       frames_*.csv   una fila por imagen (ángulo del codo, balanceo,
                      separación del codo, latencia de procesamiento)
       comandos_*.csv cada orden enviada al ESP32 y su tiempo de ida y vuelta
     La etiqueta real (lo que el participante VA a hacer) se elige antes
     de cada serie; cambiarla abre una serie nueva.
  9. (v4) Pantalla al doble de tamaño y letras grandes (accesibilidad).
 10. (v4.2) CALIBRACIÓN POR USUARIO (botón o tecla C, o --calibrar):
     durante 15 s la persona hace curls lentos y completos; se mide su
     rango (percentiles 5 y 95 del ángulo) y se guarda en
     calibraciones/<usuario>.json, que se vuelve a cargar al abrir el
     programa con el mismo --usuario. Las líneas de INICIO y META solo se
     RELAJAN si la persona no llega a las de fábrica (140 y 65 grados);
     nunca se vuelven más exigentes.
 11. (v4.2) SERIE "ÁNGULO FIJO" (botón o tecla G): no juzga repeticiones;
     la persona mantiene posiciones fijas mientras un ayudante mide el
     codo con un goniómetro, para comparar el ángulo del sistema.

 v1-v3: Luis Tobar (Laboratorio de Bioelectrónica, Yachay Tech).
 v4: registro de datos y pantalla grande, Cristian Chuquín. Los criterios
     de clasificación y los umbrales NO cambian respecto a v3.
 v4.2: calibración por usuario y serie de ángulo fijo (goniómetro).
 v4.3: opción --escala 1 para pantallas pequeñas (ventana de 480x320).
 v4.4: MODO NORMAL por defecto: no pregunta el tipo de serie, no muestra la etiqueta
       ni los botones de validación. Las etiquetas (correcta, balanceo, ...) solo
       aparecen en MODO VALIDACIÓN (--validacion o --etiqueta). La etiqueta nunca
       cambia el veredicto: solo se anota en los CSV para comparar después.
       En modo normal no se guardan CSV (la demo no se mezcla con los datos de validación).
 v4.5: la pantalla muestra también los INTENTOS (buenas + malas) y el mensaje final
       los resume. Solo es pantalla: el conteo y los veredictos no cambian.

 Uso:
    python monitor_curl.py --reps 7 --brazo der --etiqueta correcta --usuario cristian --calibrar
=====================================================================
"""
import argparse    # Leer opciones de la línea de comandos (--ip, --reps, --brazo)
import sys         # (v4.3) Leer --escala antes de calcular los tamaños de la pantalla
import csv         # (v4) Guardar los datos en archivos CSV
import json        # (v4.2) Guardar la calibración de cada usuario
import math        # Funciones matemáticas
import os          # (v4) Carpeta de datos
import queue       # Cola de órdenes para el ESP32
import threading   # Hilos: tareas en paralelo
import time        # Medir tiempos
from datetime import datetime   # (v4) Hora legible en los CSV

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
# (v4.2) Calibración por usuario: solo puede RELAJAR las líneas de fábrica de arriba
TIEMPO_CALIBRACION = 15.0   # Segundos de curls lentos y completos
MARGEN_CALIBRACION = 10     # La META queda 10 grados por encima de la flexión máxima medida
                            # y el INICIO 10 grados por debajo de la extensión máxima medida
ARCO_MINIMO = 40            # Si INICIO - META queda por debajo de esto, la calibración no vale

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

# =====================================================================
#  (v4) PANTALLA GRANDE Y DATOS DE VALIDACIÓN
# =====================================================================
ESCALA_PANTALLA = 2      # La imagen de 480x320 se muestra al doble (960x640)
LETRA = 1.0              # Multiplicador extra del tamaño de letra (sube a 1.2 si aún se ve pequeña)
# (v4.3) --escala 1 muestra la ventana al tamaño original (unos 480x440), para pantallas de 1366x768.
#        Se lee aquí porque los tamaños de los botones se calculan al cargar el programa.
if "--escala" in sys.argv:
    try:
        ESCALA_PANTALLA = 1 if int(sys.argv[sys.argv.index("--escala") + 1]) <= 1 else 2
    except (IndexError, ValueError):
        pass
# (v4.4) Modo validación: solo entonces se piden y se muestran las etiquetas de serie.
MODO_VALIDACION = "--validacion" in sys.argv or any(a == "--etiqueta" or a.startswith("--etiqueta=") for a in sys.argv)
CARPETA_DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos_validacion")
CARPETA_CALIBRACION = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibraciones")
# Etiqueta real de cada serie: lo que el participante VA a hacer (se anota ANTES)
ETIQUETAS = ["correcta", "balanceo", "codo_separado", "rapida", "media_rep"]
NOMBRE_ETIQUETA = {"correcta": "CORRECTA", "balanceo": "BALANCEO", "codo_separado": "CODO SEPARADO",
                   "rapida": "RAPIDA", "media_rep": "MEDIA REP",
                   "angulo_fijo": "ANGULO FIJO"}   # (v4.2) Serie sin juicio, para el goniómetro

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
#  (v4) REGISTRO DE DATOS EN CSV
#  Cada sesión crea sus propios archivos (nunca sobrescribe otros).
#  Se escribe y se vacía a disco en cada fila: si el programa se cierra
#  de golpe, lo grabado hasta ese momento queda guardado.
# =====================================================================
class Registro:
    CAMPOS_REP = ["hora", "t_s", "serie", "etiqueta_real", "n_rep_serie", "brazo",
                  "ang_min_deg", "max_balanceo_deg", "max_sep_codo_deg", "duracion_s",
                  "desde_inicio", "bajo_completo", "veredicto", "motivo",
                  "aviso_en_vivo", "corte_video", "fin", "umbral_inicio_deg", "umbral_meta_deg"]
    CAMPOS_FRAME = ["hora", "t_s", "frame_id", "serie", "etiqueta_real", "visible", "estado",
                    "ang_codo_deg", "balanceo_deg", "sep_codo_deg", "latencia_proc_ms", "eventos"]
    CAMPOS_CMD = ["hora", "t_s", "evento", "ida_vuelta_ms", "enviado"]

    def __init__(self, carpeta):
        os.makedirs(carpeta, exist_ok=True)
        sello = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.t0 = time.time()
        self.lock = threading.Lock()                   # El hilo del ESP32 también escribe
        self.archivos, self.escritores = {}, {}
        for nombre, campos in (("reps", self.CAMPOS_REP), ("frames", self.CAMPOS_FRAME),
                               ("comandos", self.CAMPOS_CMD)):
            ruta = os.path.join(carpeta, f"{nombre}_{sello}.csv")
            f = open(ruta, "w", newline="", encoding="utf-8")
            w = csv.DictWriter(f, fieldnames=campos)
            w.writeheader()
            self.archivos[nombre], self.escritores[nombre] = f, w
        self.ruta_reps = self.archivos["reps"].name
        print(f"[DATOS] Guardando en: {carpeta}")

    def _fila(self, nombre, datos, ahora=None):
        ahora = ahora or time.time()
        datos["hora"] = datetime.fromtimestamp(ahora).strftime("%H:%M:%S.%f")[:-3]
        datos["t_s"] = f"{ahora - self.t0:.3f}"
        with self.lock:
            self.escritores[nombre].writerow(datos)
            self.archivos[nombre].flush()

    def rep(self, **datos):
        self._fila("reps", datos)

    def frame(self, **datos):
        self._fila("frames", datos)

    def comando(self, **datos):
        self._fila("comandos", datos)

    def cerrar(self):
        with self.lock:
            for f in self.archivos.values():
                f.close()


def num(x, dec=1):
    """Número con decimales fijos para el CSV (vacío si no hay dato)."""
    return "" if x is None else f"{x:.{dec}f}"


# =====================================================================
#  COMUNICACIÓN CON EL ESP32 (órdenes de LEDs y buzzer)
# =====================================================================
class ESP32:
    """Envía órdenes en un hilo aparte. Reintenta si falla, para que ningún aviso se pierda."""

    def __init__(self, ip, registro=None):
        self.base = f"http://{ip}"
        self.registro = registro                       # (v4) Guarda el tiempo de ida y vuelta
        self.cola = queue.Queue()
        self.sesion = requests.Session()               # Reutiliza la conexión (más rápido)
        threading.Thread(target=self._worker, daemon=True).start()

    def enviar(self, evento):
        self.cola.put((evento, time.time()))       # (v4.1) Guarda la hora del veredicto

    def _worker(self):
        while True:
            ev, t_cola = self.cola.get()               # (v4.1) t_cola = hora del veredicto (incluye la espera en la cola)
            for intento in range(3):                   # Hasta 3 intentos
                try:
                    self.sesion.get(f"{self.base}/{ev}", timeout=3)
                    print(f"[ESP32] {ev} -> enviado")
                    if self.registro:
                        self.registro.comando(evento=ev, ida_vuelta_ms=num((time.time() - t_cola) * 1000, 0),
                                              enviado="si")
                    break
                except requests.RequestException:
                    time.sleep(0.3)
            else:                                      # Los 3 intentos fallaron
                print(f"[ESP32] {ev} -> NO se pudo enviar (revisa WiFi/alimentacion)")
                if self.registro:
                    self.registro.comando(evento=ev, ida_vuelta_ms="", enviado="no")

    def ping(self):
        try:
            return requests.get(f"{self.base}/ping", timeout=3).ok
        except requests.RequestException:
            return False


# =====================================================================
#  LECTOR DE VIDEO MJPEG PROPIO
#  OpenCV a veces acumula retraso o se queda colgado leyendo streams
#  por WiFi. Este lector busca cada JPEG en los datos que llegan, guarda
#  solo el último y se reconecta solo: de inmediato si se cae la conexión
#  y a los 10 s si la conexión sigue abierta pero no llegan datos.
# =====================================================================
class Camara:
    def __init__(self, url):
        self.url = url
        self.jpg, self.id = None, 0                    # Último JPEG recibido (sin decodificar) y su número
        self.t_llegada = 0.0                           # (v4) Hora de llegada del último JPEG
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
                                self.t_llegada = time.time()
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
        """Devuelve (id, imagen, hora de llegada) si hay una imagen nueva; si no, (id, None, None)."""
        with self.lock:
            if self.jpg is None or self.id == ultimo_id:
                return ultimo_id, None, None
            jpg, fid, t_llegada = self.jpg, self.id, self.t_llegada
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)  # Decodifica solo la que se usa
        return fid, img, t_llegada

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
    def __init__(self, objetivo, brazo, etiqueta="correcta", registro=None, usuario="participante"):
        self.objetivo = objetivo
        self.usuario = usuario                         # (v4.2) Nombre con el que se guarda su calibración
        self.ang_abajo, self.ang_inicio_rep, self.ang_arriba = ANG_ABAJO, ANG_INICIO_REP, ANG_ARRIBA
        self.calibrando, self.calib_angs, self.calib_fin = False, [], 0.0
        self.brazo_cfg = brazo
        self.etiqueta = etiqueta                       # (v4) Lo que el participante VA a hacer
        self.registro = registro
        self.serie = 0
        self.t_ultimo_frame = None
        self.reiniciar()

    def reiniciar(self):
        self.serie += 1                                # (v4) Cada reinicio abre una serie nueva
        self.n_rep_serie = 0                           # Repeticiones registradas en la serie
        self.reps = 0
        self.malas = 0
        self.terminado = False
        self.flash_color, self.flash_hasta = None, 0   # Borde de color al acertar/fallar
        self.lado = "der" if self.brazo_cfg == "auto" else self.brazo_cfg
        self._reset_tracking()
        if self.etiqueta == "angulo_fijo":
            self.mensaje("ANGULO FIJO: manten cada posicion 5 s", BLANCO, duracion=999)
        else:
            self.mensaje("Baja el brazo a la linea de INICIO", BLANCO, duracion=999)

    # ---------- (v4.2) Calibración por usuario ----------
    def ruta_calibracion(self):
        return os.path.join(CARPETA_CALIBRACION, f"{self.usuario}.json")

    def aplicar_calibracion(self, datos):
        self.ang_abajo = int(datos["umbral_inicio_deg"])
        self.ang_arriba = int(datos["umbral_meta_deg"])
        self.ang_inicio_rep = self.ang_abajo - (ANG_ABAJO - ANG_INICIO_REP)

    def cargar_calibracion(self):
        """Carga la calibración guardada de este usuario, si existe."""
        try:
            with open(self.ruta_calibracion(), encoding="utf-8") as f:
                datos = json.load(f)
        except (OSError, ValueError, KeyError):
            return None
        self.aplicar_calibracion(datos)
        return datos

    def iniciar_calibracion(self):
        self.calibrando, self.calib_angs = True, []
        self.calib_fin = time.time() + TIEMPO_CALIBRACION
        self._reset_tracking()

    def _paso_calibracion(self, ang, ahora):
        """Guarda el ángulo; al terminar el tiempo calcula y guarda los umbrales de este usuario."""
        self.calib_angs.append(ang)
        faltan = self.calib_fin - ahora
        if faltan > 0:
            self.mensaje(f"CALIBRANDO: curls lentos y completos  {faltan:.0f} s", AMARILLO, duracion=1)
            return
        self.calibrando = False
        if len(self.calib_angs) < 30:
            self.mensaje("Calibracion no valida: no se vio el brazo. Repite (C)", ROJO, duracion=4)
            return
        a = np.array(self.calib_angs)
        ext, flex = float(np.percentile(a, 95)), float(np.percentile(a, 5))
        inicio = min(ANG_ABAJO, round(ext - MARGEN_CALIBRACION))
        meta = max(ANG_ARRIBA, round(flex + MARGEN_CALIBRACION))
        if inicio - meta < ARCO_MINIMO:
            self.mensaje("Calibracion no valida: haz curls completos. Repite (C)", ROJO, duracion=4)
            return
        datos = {"usuario": self.usuario, "fecha": datetime.now().isoformat(timespec="seconds"),
                 "extension_max_deg": round(ext, 1), "flexion_max_deg": round(flex, 1),
                 "imagenes": len(self.calib_angs),
                 "umbral_inicio_deg": inicio, "umbral_meta_deg": meta}
        os.makedirs(CARPETA_CALIBRACION, exist_ok=True)
        with open(self.ruta_calibracion(), "w", encoding="utf-8") as f:
            json.dump(datos, f, indent=2, ensure_ascii=False)
        self.aplicar_calibracion(datos)
        print(f"[CALIBRACION] {datos}")
        self.mensaje(f"Calibrado: INICIO {inicio}, META {meta} (rango {flex:.0f}-{ext:.0f})", VERDE, duracion=4)
        self.estado, self.listo = "ABAJO", False
        self.esperar_inicio = True                     # No juzga nada hasta que el brazo vuelva a INICIO

    def _reset_tracking(self):
        self.estado = "ABAJO"
        self.listo = False                             # True si el brazo estuvo en INICIO
        self.ang_s = self.torso_s = self.brazo_s = self.largo_s = None
        self.torso_base = self.brazo_base = None
        self.t_perdido = None
        self.giro = 1
        self.fallo = False
        self.motivo_vivo = ""                          # (v4) Motivo del aviso en vivo, para el CSV
        self.esperar_inicio = False                    # (v4.2) True justo después de calibrar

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
        self.motivo_vivo = ""
        self.corte_video = False                       # (v4) ¿Hubo un corte de video durante la rep?
        self.desde_abajo = desde_abajo                 # ¿Empezó desde INICIO?
        if self.torso_base is None:                    # Si nunca estuvo abajo, usa la postura actual
            self.torso_base, self.brazo_base = self.torso_s, self.brazo_s

    def _marcar_fallo(self, motivo):
        """Marca la rep actual como incorrecta EN VIVO (una vez por rep)."""
        if self.fallo:
            return []
        self.fallo = True
        self.motivo_vivo = motivo
        self.malas += 1
        self.mensaje("INCORRECTA: " + motivo, ROJO)
        return ["error"]                               # LED rojo + pitidos

    def _registrar(self, duracion, bajo_completo, errores, fin):
        """(v4) Escribe una fila en reps_*.csv. 'fin' dice cómo terminó la repetición."""
        self.n_rep_serie += 1
        if self.registro is None:
            return
        motivos = ([self.motivo_vivo] if self.motivo_vivo else []) + list(errores)
        self.registro.rep(serie=self.serie, etiqueta_real=self.etiqueta, n_rep_serie=self.n_rep_serie,
                          brazo=self.lado, ang_min_deg=num(self.min_ang), max_balanceo_deg=num(self.max_dev_torso),
                          max_sep_codo_deg=num(self.max_dev_brazo), duracion_s=num(duracion, 2),
                          desde_inicio="si" if self.desde_abajo else "no",
                          bajo_completo="si" if bajo_completo else "no",
                          veredicto="incorrecta" if (self.fallo or errores) else "correcta",
                          motivo="; ".join(motivos), aviso_en_vivo="si" if self.fallo else "no",
                          corte_video="si" if self.corte_video else "no", fin=fin,
                          umbral_inicio_deg=self.ang_abajo, umbral_meta_deg=self.ang_arriba)

    def procesar(self, landmarks, w, h):
        """Analiza un cuadro. Devuelve (datos_para_dibujar, órdenes_para_el_ESP32)."""
        eventos = []
        ahora = time.time()
        # (v4) Un hueco largo entre imágenes durante una rep = corte de video (criterio de exclusión)
        if (self.estado == "EN_REP" and self.t_ultimo_frame is not None
                and ahora - self.t_ultimo_frame > TIEMPO_SIN_VIDEO):
            self.corte_video = True
        self.t_ultimo_frame = ahora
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
                    self._registrar(ahora - self.t_ini, False, [], fin="brazo_perdido")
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
        dev_brazo = 0.0

        # (v4.2) Calibración y serie de ángulo fijo: se mide, pero no se juzga ninguna repetición
        sin_juicio = self.calibrando or self.etiqueta == "angulo_fijo"
        if self.calibrando:
            self._paso_calibracion(ang, ahora)

        # ---------- Máquina de estados ----------
        if sin_juicio:
            pass
        elif self.estado == "ABAJO":
            if ang > self.ang_abajo:
                self.listo = True
                self.esperar_inicio = False
                self.torso_base, self.brazo_base = self.torso_s, self.brazo_s
            elif ang < self.ang_inicio_rep and not self.esperar_inicio:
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
                eventos += self._marcar_fallo("pega el codo al cuerpo")   # v3 decía "codo pegado al cuerpo"

            # Detecta el cambio de dirección (subir -> bajar)
            if self.fase == "sube" and ang > self.min_ang + REBOTE:
                self.fase, self.max_local = "baja", ang
            elif self.fase == "baja":
                self.max_local = max(self.max_local, ang)

            if ang > self.ang_abajo:                                    # Volvió a INICIO: rep completa
                eventos += self._evaluar(ahora - self.t_ini, bajo_completo=True)
                self.estado, self.listo = "ABAJO", True
                self.torso_base, self.brazo_base = self.torso_s, self.brazo_s
            elif self.fase == "baja" and ang < self.max_local - REBOTE:  # Volvió a subir sin bajar del todo
                eventos += self._evaluar(ahora - self.t_ini, bajo_completo=False)
                self._iniciar_rep(ahora, ang, desde_abajo=False)   # La siguiente empezó a medias
            elif ahora - self.t_ini > MAX_DURACION_REP:            # Demasiado lenta / se quedó a medias
                eventos += self._marcar_fallo("baja hasta la linea de INICIO")
                self._registrar(ahora - self.t_ini, False, [], fin="tiempo_maximo")
                self.estado, self.listo = "ABAJO", False

        largo = self.largo_s
        info = {
            "puntos": (hombro, codo, muneca, cadera),
            "ang": ang,
            "progreso": float(np.clip((self.ang_abajo - ang) / (self.ang_abajo - self.ang_arriba), 0, 1)),
            "guia_inicio": punto_antebrazo(hombro, codo, largo, self.ang_abajo, self.giro),
            "guia_meta": punto_antebrazo(hombro, codo, largo, self.ang_arriba, self.giro),
            "arco": [punto_antebrazo(hombro, codo, largo, a, self.giro)
                     for a in range(self.ang_abajo, self.ang_arriba - 1, -6)],
            "en_rep": self.estado == "EN_REP",
            "dev_torso": dev_torso,
            "dev_brazo": dev_brazo,
            "balanceo": dev_torso > UMBRAL_TORSO,
        }
        return info, eventos

    def _evaluar(self, duracion, bajo_completo):
        """Evalúa la rep terminada. Toda rep mala devuelve 'error' (salvo que ya se avisó en vivo)."""
        errores = []
        if not self.desde_abajo:
            errores.append("empieza desde INICIO")
        if self.min_ang > self.ang_arriba:
            errores.append("sube hasta la META")
        if not bajo_completo:
            errores.append("baja hasta INICIO")
        if duracion < MIN_DURACION_REP:
            errores.append("mas lento")

        print(f"Rep: arriba={self.min_ang:.0f} deg  codo={self.max_dev_brazo:.0f}  "
              f"torso={self.max_dev_torso:.0f}  t={duracion:.1f}s  "
              f"-> {'YA AVISADA (mal)' if self.fallo else (errores or 'OK')}")
        self._registrar(duracion, bajo_completo, errores, fin="completa" if bajo_completo else "media_rep")

        if self.fallo:                                 # Ya sonó el error en vivo
            return []
        if errores:
            self.malas += 1
            self.mensaje("INCORRECTA: " + ", ".join(errores), ROJO)
            return ["error"]

        self.reps += 1
        if self.reps >= self.objetivo:
            self.terminado = True
            self.mensaje(f"SERIE COMPLETA! {self.reps} buenas, {self.malas} malas, {self.reps + self.malas} intentos",
                         VERDE, duracion=999)
            print(f"[RESUMEN] Buenas {self.reps}/{self.objetivo} | Malas {self.malas} | Intentos {self.reps + self.malas}")
            return ["ok", "done"]
        self.mensaje(f"BIEN! rep {self.reps}", VERDE)
        return ["ok"]



# =====================================================================
#  BOTONES EN PANTALLA
#  (v4) Todo el dibujo se escala con ESCALA_PANTALLA y LETRA.
# =====================================================================
S = ESCALA_PANTALLA
ALTO_FILA, MARGEN = 34 * S, 5 * S
FILAS_BOTONES = 3 if MODO_VALIDACION else 2   # (v4.4) La 3.ª fila (etiqueta, ángulo fijo) es solo de validación
ALTO_BARRA = FILAS_BOTONES * ALTO_FILA + (FILAS_BOTONES + 1) * MARGEN   # Alto de la barra bajo el video


def tam_texto(texto, escala, grosor=1):
    """Tamaño (ancho, alto) del texto ya escalado."""
    (tw, th), _ = cv2.getTextSize(texto, FONT, escala * S * LETRA, max(1, round(grosor * S)))
    return tw, th


def poner(img, texto, org, escala, color, grosor=1, ancho_max=None):
    """putText escalado; si se da ancho_max, achica la letra hasta que quepa."""
    if ancho_max:
        while tam_texto(texto, escala, grosor)[0] > ancho_max and escala > 0.25:
            escala -= 0.05
    cv2.putText(img, texto, (int(org[0]), int(org[1])), FONT, escala * S * LETRA, color,
                max(1, round(grosor * S)), cv2.LINE_AA)
    return escala


def calcular_botones(w, h, monitor, rotar_180, espejo):
    """Devuelve la lista de botones: (acción, texto, (x1, y1, x2, y2))."""
    filas = [
        [("reiniciar", "Nueva serie"), ("menos", "Reps -"), ("mas", "Reps +"), ("salir", "Salir")],
        [("brazo", f"Brazo: {monitor.brazo_cfg.upper()}"),
         ("girar", f"Girar 180: {'SI' if rotar_180 else 'NO'}"),
         ("espejo", f"Espejo: {'SI' if espejo else 'NO'}"),
         ("calibrar", "Calibrar (C)")],
    ]
    if MODO_VALIDACION:                                # (v4.4) Solo al validar
        filas.append([("etiqueta", f"Etiqueta (tecla E): {NOMBRE_ETIQUETA[monitor.etiqueta]}"),
                      ("angulo", "Angulo fijo (G)")])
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
        fondo = (110, 110, 110) if activo else ((40, 40, 120) if accion == "salir" else
                                                 ((90, 60, 20) if accion == "etiqueta" else (60, 60, 60)))
        cv2.rectangle(lienzo, (x1, y1), (x2, y2), fondo, -1)
        cv2.rectangle(lienzo, (x1, y1), (x2, y2), BLANCO, 1)
        escala = 0.55
        while tam_texto(texto, escala)[0] > (x2 - x1 - 8 * S) and escala > 0.3:   # Achica si no cabe
            escala -= 0.05
        tw, th = tam_texto(texto, escala)
        poner(lienzo, texto, (x1 + (x2 - x1 - tw) // 2, y1 + (y2 - y1 + th) // 2), escala, BLANCO)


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
    trazo, espacio = trazo * S, espacio * S
    for d in np.arange(0, dist, trazo + espacio):
        a = p1 + (p2 - p1) * (d / dist)
        b = p1 + (p2 - p1) * (min(d + trazo, dist) / dist)
        cv2.line(img, a_int(a), a_int(b), color, grosor * S)


def dibujar(frame, m, info, fps):
    h, w = frame.shape[:2]

    if info:
        hombro, codo, muneca, cadera = info["puntos"]
        # Guías punteadas
        for p in info["arco"]:
            cv2.circle(frame, a_int(p), 3 * S, AMARILLO, -1)
        linea_punteada(frame, codo, info["guia_inicio"], BLANCO)
        linea_punteada(frame, codo, info["guia_meta"], VERDE)
        poner(frame, "INICIO", info["guia_inicio"] + [8 * S, 5 * S], 0.5, BLANCO, 2)
        poner(frame, "META", info["guia_meta"] + [8 * S, -5 * S], 0.5, VERDE, 2)
        y_meta = int(info["guia_meta"][1])
        linea_punteada(frame, (0, y_meta), (w - 50 * S, y_meta), VERDE, grosor=1, trazo=14, espacio=10)

        # Brazo
        color_brazo = ROJO if info["balanceo"] else NARANJA
        cv2.line(frame, a_int(hombro), a_int(cadera), GRIS, 2 * S)
        cv2.line(frame, a_int(hombro), a_int(codo), color_brazo, 3 * S)
        cv2.line(frame, a_int(codo), a_int(muneca), color_brazo, 3 * S)
        for p in (hombro, codo, muneca):
            cv2.circle(frame, a_int(p), 7 * S, color_brazo, -1)
            cv2.circle(frame, a_int(p), 9 * S, BLANCO, 2 * S)
        poner(frame, f"{int(info['ang'])} deg", codo + [14 * S, 5 * S], 0.6, BLANCO, 2)

        # Barra de progreso
        prog = info["progreso"]
        x1, y1, x2, y2 = w - 40 * S, 50 * S, w - 15 * S, h - 70 * S
        cv2.rectangle(frame, (x1, y1), (x2, y2), BLANCO, 2 * S)
        if prog > 0.01:
            y_fill = int(y2 - (y2 - y1) * prog)
            cv2.rectangle(frame, (x1 + 3 * S, y_fill), (x2 - 3 * S, y2 - 3 * S),
                          VERDE if prog >= 1 else (0, 90, 255), -1)
        poner(frame, f"{int(prog * 100)}%", (x1 - 12 * S, y1 - 10 * S), 0.5, BLANCO, 1)

        # Aviso grande de balanceo
        if info["balanceo"]:
            texto = "BALANCEO!"
            tw, th = tam_texto(texto, 1.2, 3)
            x = (w - tw) // 2
            cv2.rectangle(frame, (x - 12 * S, 105 * S), (x + tw + 12 * S, 115 * S + th + 10 * S), ROJO, -1)
            poner(frame, texto, (x, 115 * S + th), 1.2, BLANCO, 3)

    # Panel superior izquierdo
    panel = frame.copy()
    cv2.rectangle(panel, (0, 0), (int(250 * S * LETRA), int(108 * S * LETRA)), (0, 0, 0), -1)
    cv2.addWeighted(panel, 0.55, frame, 0.45, 0, frame)
    L = S * LETRA
    poner(frame, f"REPS {m.reps}/{m.objetivo}", (10 * S, 32 * L), 0.9, BLANCO, 2)
    poner(frame, f"Malas: {m.malas}", (10 * S, 58 * L), 0.6, ROJO, 2)
    # (v4.5) Intentos = buenas + malas, a la derecha de "Malas" (solo se muestra; no cambia nada del conteo)
    x_int = 10 * S + tam_texto(f"Malas: {m.malas}", 0.6, 2)[0] + 14 * S
    poner(frame, f"Intentos: {m.reps + m.malas}", (x_int, 58 * L), 0.6, BLANCO, 2,
          ancho_max=max(40 * S, int(250 * S * LETRA) - x_int - 6 * S))
    nombre = "DERECHO" if m.lado == "der" else "IZQUIERDO"
    poner(frame, f"Brazo {nombre}   FPS {fps:.0f}", (10 * S, 80 * L), 0.5, BLANCO, 1)
    if info and info["en_rep"]:
        color = ROJO if info["balanceo"] else VERDE
        poner(frame, f"Balanceo: {info['dev_torso']:.0f}/{UMBRAL_TORSO} deg", (10 * S, 100 * L), 0.5, color, 1)
    else:
        poner(frame, "Balanceo: --", (10 * S, 100 * L), 0.5, GRIS, 1)

    # (v4) Serie y etiqueta real, arriba a la derecha (para que se vean en el video del celular)
    if MODO_VALIDACION:                                # (v4.4) En modo normal no se muestra
        texto = f"SERIE {m.serie}: {NOMBRE_ETIQUETA[m.etiqueta]}"
        tw, th = tam_texto(texto, 0.6, 2)
        x2 = w - 50 * S
        cv2.rectangle(frame, (x2 - tw - 16 * S, 6 * S), (x2, 6 * S + th + 14 * S), (90, 60, 20), -1)
        poner(frame, texto, (x2 - tw - 8 * S, 6 * S + th + 7 * S), 0.6, BLANCO, 2)

    # Destello del borde (verde = bien, rojo = mal)
    if m.flash_color and time.time() < m.flash_hasta:
        cv2.rectangle(frame, (0, 0), (w - 1, h - 1), m.flash_color, 12 * S)

    # Mensaje inferior (se achica si no cabe en el ancho)
    if time.time() < m.msg_hasta:
        escala = 0.6
        while tam_texto(m.msg, escala, 2)[0] > w - 30 * S and escala > 0.3:
            escala -= 0.05
        tw, th = tam_texto(m.msg, escala, 2)
        x = max(5 * S, (w - tw) // 2)
        y = h - 40 * S
        cv2.rectangle(frame, (x - 8 * S, y), (x + tw + 8 * S, y + th + 16 * S), (0, 0, 0), -1)
        poner(frame, m.msg, (x, y + th + 6 * S), escala, m.msg_color, 2)


def aviso_central(img, texto, color):
    """Escribe un aviso grande en el centro de la imagen."""
    h, w = img.shape[:2]
    escala = 0.8
    while tam_texto(texto, escala, 2)[0] > w - 40 * S and escala > 0.3:
        escala -= 0.05
    tw, th = tam_texto(texto, escala, 2)
    x, y = (w - tw) // 2, (h + th) // 2
    cv2.rectangle(img, (x - 10 * S, y - th - 12 * S), (x + tw + 10 * S, y + 12 * S), (0, 0, 0), -1)
    poner(img, texto, (x, y), escala, color, 2)


def pedir_etiqueta():
    """(v4) Pregunta en la consola qué va a hacer el participante en la primera serie."""
    print("\n¿Qué tipo de repeticiones vas a hacer en esta serie?")
    for i, e in enumerate(ETIQUETAS, 1):
        print(f"  {i}) {NOMBRE_ETIQUETA[e]}")
    while True:
        r = input("Número (1-5): ").strip()
        if r.isdigit() and 1 <= int(r) <= len(ETIQUETAS):
            return ETIQUETAS[int(r) - 1]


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
    ap.add_argument("--etiqueta", choices=ETIQUETAS + ["angulo_fijo"],
                    help="(v4) qué va a hacer el participante en la primera serie")
    ap.add_argument("--datos", default=CARPETA_DATOS, help="(v4) carpeta donde se guardan los CSV")
    ap.add_argument("--sin-datos", action="store_true", help="(v4) no guardar CSV (uso normal, sin validación)")
    ap.add_argument("--usuario", default="participante", help="(v4.2) nombre para guardar y cargar su calibración")
    ap.add_argument("--calibrar", action="store_true", help="(v4.2) calibrar al empezar (15 s de curls completos)")
    ap.add_argument("--escala", type=int, choices=[1, 2], default=2, help="(v4.3) 1 = ventana pequeña (480x320), 2 = doble")
    ap.add_argument("--validacion", action="store_true",
                    help="(v4.4) modo validación: pregunta y muestra la etiqueta de cada serie (también se activa con --etiqueta)")
    args = ap.parse_args()

    objetivo = args.reps
    while not objetivo or objetivo <= 0:
        try:
            objetivo = int(input("¿Cuántas repeticiones vas a hacer? "))
        except ValueError:
            pass
    etiqueta = args.etiqueta or (pedir_etiqueta() if MODO_VALIDACION else "correcta")   # (v4.4)

    # (v4.4) Los CSV solo se guardan en modo validación: así la demo no mezcla datos con la validación.
    registro = Registro(args.datos) if (MODO_VALIDACION and not args.sin_datos) else None
    esp = ESP32(args.ip, registro)
    while not esp.ping():                              # Espera hasta que el ESP32 responda
        print("No encuentro el ESP32-CAM. Revisa que:")
        print("  1) El ESP32-CAM este encendido (los LEDs parpadean al conectarlo).")
        print("  2) Tu computadora este conectada a la red WiFi 'CurlMonitor' (clave: curl12345).")
        print("Reintentando en 3 segundos... (cierra esta ventana para cancelar)")
        time.sleep(3)
    print("ESP32 conectado.")
    cam = Camara(f"http://{args.ip}:81/stream")
    monitor = MonitorCurl(objetivo, args.brazo, etiqueta, registro, usuario=args.usuario)
    cal = monitor.cargar_calibracion()                 # (v4.2) Calibración guardada de este usuario
    if cal:
        print(f"[CALIBRACION] {args.usuario}: INICIO {cal['umbral_inicio_deg']}, META {cal['umbral_meta_deg']}")
    else:
        print(f"[CALIBRACION] {args.usuario}: sin calibrar, umbrales de fabrica ({ANG_ABAJO} y {ANG_ARRIBA})")
    if args.calibrar:
        monitor.iniciar_calibracion()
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
            print(f"[SERIE {monitor.serie}] {NOMBRE_ETIQUETA[monitor.etiqueta]}")
        elif accion == "etiqueta":                     # (v4) Cambiar la etiqueta abre una serie nueva
            if monitor.etiqueta in ETIQUETAS:
                monitor.etiqueta = ETIQUETAS[(ETIQUETAS.index(monitor.etiqueta) + 1) % len(ETIQUETAS)]
            else:                                      # Desde "ángulo fijo" vuelve a la primera
                monitor.etiqueta = ETIQUETAS[0]
            monitor.reiniciar()
            esp.enviar("start")
            print(f"[SERIE {monitor.serie}] {NOMBRE_ETIQUETA[monitor.etiqueta]}")
        elif accion == "calibrar":                     # (v4.2)
            monitor.iniciar_calibracion()
        elif accion == "angulo":                       # (v4.2) Serie de ángulo fijo (goniómetro)
            monitor.etiqueta = "angulo_fijo"
            monitor.reiniciar()
            esp.enviar("start")
            print(f"[SERIE {monitor.serie}] {NOMBRE_ETIQUETA[monitor.etiqueta]}")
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
    print(f"[SERIE {monitor.serie}] {NOMBRE_ETIQUETA[monitor.etiqueta]}")

    ultimo_id, ultimo_video = 0, None
    t_ultimo, t_prev, fps = time.time(), time.time(), 0.0

    with mp.solutions.pose.Pose(model_complexity=MODELO_COMPLEJIDAD,
                                min_detection_confidence=0.5,
                                min_tracking_confidence=0.5) as pose:
        while not estado["salir"]:
            fid, frame, t_llegada = cam.leer(ultimo_id)
            if frame is not None:                      # Hay imagen nueva: analizar
                ultimo_id = fid
                ahora = time.time()
                fps = 0.8 * fps + 0.2 * (1.0 / max(ahora - t_prev, 1e-3))
                t_prev = t_ultimo = ahora

                frame = corregir_imagen(frame, estado["rotar"], estado["espejo"])
                res = pose.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))   # Pose sobre la imagen original
                if ESCALA_PANTALLA != 1:               # (v4) Se agranda SOLO para mostrarla; los puntos de
                    frame = cv2.resize(frame, None, fx=ESCALA_PANTALLA, fy=ESCALA_PANTALLA,   # MediaPipe son
                                       interpolation=cv2.INTER_LINEAR)                      # relativos (0-1)
                h, w = frame.shape[:2]
                info, eventos = monitor.procesar(res.pose_landmarks, w, h)
                for ev in eventos:
                    esp.enviar(ev)
                if registro:                           # (v4) Una fila por imagen
                    registro.frame(frame_id=fid, serie=monitor.serie, etiqueta_real=monitor.etiqueta,
                                   visible="si" if info else "no",
                                   estado=("CALIBRACION" if monitor.calibrando else
                                           "TERMINADO" if monitor.terminado else monitor.estado),
                                   ang_codo_deg=num(info["ang"]) if info else "",
                                   balanceo_deg=num(info["dev_torso"]) if info else "",
                                   sep_codo_deg=num(info["dev_brazo"]) if info else "",
                                   latencia_proc_ms=num((time.time() - t_llegada) * 1000, 0),
                                   eventos="+".join(eventos))
                dibujar(frame, monitor, info, fps)
                ultimo_video = frame

            # Arma la pantalla: video arriba + barra de botones abajo
            if ultimo_video is None:
                video = np.zeros((320 * S, 480 * S, 3), np.uint8)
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
                      ord("b"): "brazo", ord("v"): "girar", ord("h"): "espejo", ord("e"): "etiqueta",
                      ord("c"): "calibrar", ord("g"): "angulo"}
            if not MODO_VALIDACION:                    # (v4.4) Sin etiquetas fuera de la validación
                atajos.pop(ord("e")); atajos.pop(ord("g"))
            if k in atajos:
                ejecutar(atajos[k])
            if cv2.getWindowProperty(VENTANA, cv2.WND_PROP_VISIBLE) < 1:   # Se cerró con la X
                break

    cam.cerrar()
    cv2.destroyAllWindows()
    if registro:
        registro.cerrar()
        print(f"[DATOS] Repeticiones guardadas en: {registro.ruta_reps}")


if __name__ == "__main__":
    main()
