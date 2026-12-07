"""
=====================================================================
 ANÁLISIS DE LA VALIDACIÓN - CURL DE BÍCEPS CON ESP32-CAM
=====================================================================
 Lee los CSV que guarda monitor_curl.py (v4) en datos_validacion/ y
 calcula todo lo que pide la sección 5.3 del informe:

   - Matriz de confusión (Tabla 4) y métricas: sensibilidad,
     especificidad, exactitud y F1 (clase positiva = repetición
     INCORRECTA, la que el sistema debe detectar).
   - Resultados por etiqueta (Tabla 5) y sensibilidad por tipo de error.
   - Exclusiones (solo repeticiones con corte_video = si) y la
     comprobación con esas repeticiones contadas como errores.
   - Repeticiones no detectadas y detecciones extra (falsas alarmas),
     según la revisión del video del celular.
   - fps por serie, latencia de procesamiento e ida y vuelta de las
     órdenes al ESP32 (mediana y rango).
   - Gráfica de ángulo del codo vs tiempo, una serie de cada etiqueta.
   - (v2) Intervalos de confianza del 95 % (Wilson) de cada proporción.
   - (v2) Comparación con el goniómetro: en la serie "angulo_fijo" busca
     los tramos quietos (el ángulo varía menos de 4 grados durante al
     menos 2 s), toma la mediana de cada uno y la compara con la lectura
     del goniómetro anotada en goniometro.csv (flexión: 0 = extensión).
     Ángulo del sistema esperado = 180 - flexión del goniómetro.
   - (v2) Rango de movimiento medido: percentiles 5 y 95 del ángulo del
     codo en las series correctas, y la calibración guardada.

 REVISIÓN DEL VIDEO (revision_series.csv)
   El CSV solo sabe lo que el sistema DETECTÓ. Lo que el participante
   REALMENTE hizo se cuenta en el video del celular. La primera vez que
   se corre el script crea revision_series.csv con una fila por serie:
     realizadas     repeticiones hechas en el video (por defecto 7)
     falsas_alarmas números de repetición del CSV (n_rep_serie) que NO
                    corresponden a una repetición real, separados por
                    espacios (vacío si no hubo)
   Se llena mirando el video y se vuelve a correr el script.
   No detectadas = realizadas - (detectadas - falsas alarmas).
   Reglas fijadas antes de grabar (informe, sección 5.2):
     - No detectada: cuenta contra el sistema (FN si la etiqueta es
       incorrecta, FP si es correcta).
     - Falsa alarma: se reporta aparte, fuera de la matriz.

 USO
   python analizar_validacion.py                       (datos_validacion/)
   python analizar_validacion.py --datos CARPETA --salida resultados
=====================================================================
"""

import argparse
import csv
import glob
import json
import os
import statistics
from collections import Counter, OrderedDict

import matplotlib
matplotlib.use("Agg")                       # Sin ventana: solo guarda archivos
import matplotlib.pyplot as plt

# Umbrales del monitor (mismos valores que monitor_curl.py; solo para la gráfica)
ANG_ABAJO, ANG_INICIO_REP, ANG_ARRIBA = 140, 120, 65

ETIQUETAS = ["correcta", "balanceo", "codo_separado", "rapida", "media_rep"]
VENTANA_QUIETO, RANGO_QUIETO, DURACION_QUIETO = 1.0, 4.0, 2.0   # s, grados, s (goniómetro)
NOMBRE_EN = {"correcta": "Correct", "balanceo": "Trunk sway", "codo_separado": "Elbow drift",
             "rapida": "Too fast", "media_rep": "Half repetition"}
# Motivos del monitor (en español en pantalla) traducidos para el informe
MOTIVO_EN = {
    "empieza desde INICIO": "did not start from extension",
    "sube hasta la META": "target not reached",
    "baja hasta INICIO": "extension not reached",
    "mas lento": "too fast",
    "baja hasta la linea de INICIO": "too slow",
    "te estas balanceando": "trunk sway",
    "pega el codo al cuerpo": "elbow drift",
    "brazo fuera de camara": "arm out of frame",
}


# ---------------------------------------------------------------------
#  LECTURA
# ---------------------------------------------------------------------
def leer_csv(patron):
    """Lee todos los CSV que cumplen el patrón, en orden de sesión.
    Agrega 'sesion' (sello del nombre) para separar series de sesiones distintas."""
    filas = []
    for ruta in sorted(glob.glob(patron)):
        sesion = os.path.basename(ruta).split("_", 1)[1].rsplit(".", 1)[0]
        with open(ruta, encoding="utf-8") as f:
            for fila in csv.DictReader(f):
                fila["sesion"] = sesion
                filas.append(fila)
    return filas


def flt(x):
    """Texto del CSV a número (None si está vacío)."""
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def clave_serie(fila):
    return (fila["sesion"], int(fila["serie"]))


# ---------------------------------------------------------------------
#  REVISIÓN DEL VIDEO
# ---------------------------------------------------------------------
def leer_o_crear_revision(ruta, series):
    """series: {clave: etiqueta}. Devuelve {clave: (realizadas, set_falsas_alarmas)} y si se creó."""
    if not os.path.exists(ruta):
        with open(ruta, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["sesion", "serie", "etiqueta_real", "realizadas", "falsas_alarmas"])
            for (ses, ser), et in series.items():
                w.writerow([ses, ser, et, 7, ""])
        creado = True
    else:
        creado = False
    rev = {}
    with open(ruta, encoding="utf-8") as f:
        for fila in csv.DictReader(f):
            falsas = {int(x) for x in fila["falsas_alarmas"].replace(",", " ").split() if x.strip()}
            rev[(fila["sesion"], int(fila["serie"]))] = (int(fila["realizadas"]), falsas)
    return rev, creado


# ---------------------------------------------------------------------
#  MÉTRICAS
# ---------------------------------------------------------------------
def metricas(tp, fn, tn, fp):
    div = lambda a, b: a / b if b else None
    return OrderedDict(
        sensitivity=div(tp, tp + fn),
        specificity=div(tn, tn + fp),
        accuracy=div(tp + tn, tp + tn + fp + fn),
        f1=div(2 * tp, 2 * tp + fp + fn),
    )


def wilson(aciertos, total, z=1.96):
    """Intervalo de confianza del 95 % de una proporción (Wilson). None si no hay datos."""
    if not total:
        return None
    p = aciertos / total
    centro = (p + z * z / (2 * total)) / (1 + z * z / total)
    margen = z * ((p * (1 - p) / total + z * z / (4 * total * total)) ** 0.5) / (1 + z * z / total)
    return (max(0.0, centro - margen), min(1.0, centro + margen))


def metricas_ic(tp, fn, tn, fp):
    """Intervalos de Wilson de sensibilidad, especificidad y exactitud."""
    return OrderedDict(sensitivity=wilson(tp, tp + fn), specificity=wilson(tn, tn + fp),
                       accuracy=wilson(tp + tn, tp + tn + fp + fn))


def ic_txt(ic):
    return "---" if not ic else f"{100 * ic[0]:.0f}--{100 * ic[1]:.0f}\\,\\%"


def tramos_quietos(fs):
    """Tramos en los que el ángulo cambia menos de RANGO_QUIETO durante al menos DURACION_QUIETO s."""
    pts = [(flt(f["t_s"]), flt(f["ang_codo_deg"])) for f in fs if flt(f["ang_codo_deg"]) is not None]
    tramos, ini = [], 0
    for i in range(len(pts)):
        while pts[i][0] - pts[ini][0] > VENTANA_QUIETO:
            ini += 1
        ventana = [a for _, a in pts[ini:i + 1]]
        quieto = max(ventana) - min(ventana) < RANGO_QUIETO and pts[i][0] - pts[ini][0] >= VENTANA_QUIETO * 0.8
        if quieto and tramos and pts[ini][0] <= tramos[-1][1] + 0.2:
            tramos[-1][1] = pts[i][0]
        elif quieto:
            tramos.append([pts[ini][0], pts[i][0]])
    salida = []
    for t0, t1 in tramos:
        if t1 - t0 >= DURACION_QUIETO:
            salida.append((t0, t1, statistics.median(a for t, a in pts if t0 <= t <= t1)))
    return salida


def comparar_goniometro(frames, ruta):
    """Compara el ángulo del sistema con el goniómetro. Crea goniometro.csv si no existe."""
    fs = [f for f in frames if f["etiqueta_real"] == "angulo_fijo" and f.get("estado") != "CALIBRACION"]
    if not fs:
        return None
    if not os.path.exists(ruta):
        with open(ruta, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["posicion", "flexion_goniometro_deg"])
            for nombre in ("extension", "noventa", "flexion_maxima"):
                w.writerow([nombre, ""])
        print("[AVISO] Se creó goniometro.csv: anota la flexión que leyó el goniómetro en cada posición.")
        return None
    with open(ruta, encoding="utf-8") as f:
        lecturas = [(r["posicion"], flt(r["flexion_goniometro_deg"])) for r in csv.DictReader(f)]
    lecturas = [(n, g) for n, g in lecturas if g is not None]
    tramos = tramos_quietos(fs)
    if len(tramos) < len(lecturas):
        print(f"[AVISO] Goniómetro: {len(lecturas)} lecturas pero solo {len(tramos)} tramos quietos de "
              f"{DURACION_QUIETO:.0f} s o más.")
        return None
    tramos = sorted(sorted(tramos, key=lambda t: t[1] - t[0], reverse=True)[:len(lecturas)])
    filas = []
    for (nombre, flexion), (t0, t1, mediana) in zip(lecturas, tramos):
        esperado = 180 - flexion
        filas.append(OrderedDict(position=nombre, goniometer_flexion_deg=flexion, expected_theta_deg=esperado,
                                 system_theta_deg=round(mediana, 1), error_deg=round(mediana - esperado, 1),
                                 hold_s=round(t1 - t0, 1)))
    errores = [abs(r["error_deg"]) for r in filas]
    return OrderedDict(rows=filas, mean_absolute_error_deg=round(sum(errores) / len(errores), 1),
                       max_absolute_error_deg=max(errores))


def pct(x):
    return "---" if x is None else f"{100 * x:.1f}\\,\\%"


def mediana_rango(valores):
    v = [x for x in valores if x is not None]
    if not v:
        return None
    return OrderedDict(n=len(v), median=statistics.median(v), min=min(v), max=max(v))


def motivo_principal(motivos):
    """Motivo más frecuente (traducido) entre las repeticiones juzgadas incorrectas."""
    c = Counter()
    for m in motivos:
        for parte in m.split(";"):
            parte = parte.strip()
            if parte:
                c[MOTIVO_EN.get(parte, parte)] += 1
    return c.most_common(1)[0][0] if c else "---"


# ---------------------------------------------------------------------
#  PROGRAMA PRINCIPAL
# ---------------------------------------------------------------------
def main():
    aqui = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description="Análisis de la validación del monitor de curl")
    ap.add_argument("--datos", default=os.path.join(aqui, "datos_validacion"), help="carpeta con los CSV del monitor")
    ap.add_argument("--salida", default=None, help="carpeta de resultados (por defecto <datos>/resultados)")
    args = ap.parse_args()
    salida = args.salida or os.path.join(args.datos, "resultados")
    os.makedirs(salida, exist_ok=True)

    reps = leer_csv(os.path.join(args.datos, "reps_*.csv"))
    frames = leer_csv(os.path.join(args.datos, "frames_*.csv"))
    cmds = leer_csv(os.path.join(args.datos, "comandos_*.csv"))
    if not reps:
        raise SystemExit(f"No hay archivos reps_*.csv en {args.datos}")

    # Series vistas (en reps o en frames) con su etiqueta real
    series = OrderedDict()
    for fila in frames + reps:
        if fila["etiqueta_real"] in ETIQUETAS and fila.get("estado") != "CALIBRACION":   # Ni ángulo fijo ni calibración
            series.setdefault(clave_serie(fila), fila["etiqueta_real"])
    series = OrderedDict(sorted(series.items()))
    reps = [f for f in reps if f["etiqueta_real"] in ETIQUETAS]

    rev, creado = leer_o_crear_revision(os.path.join(args.datos, "revision_series.csv"), series)
    if creado:
        print("[AVISO] Se creó revision_series.csv con 7 realizadas y sin falsas alarmas por serie.")
        print("        Revísalo con el video del celular y vuelve a correr el script.")

    # ---------- Repeticiones juzgadas (sin falsas alarmas) ----------
    por_serie = OrderedDict((k, []) for k in series)
    for fila in reps:
        por_serie.setdefault(clave_serie(fila), []).append(fila)

    juzgadas, falsas_alarmas, no_detectadas = [], [], []   # no_detectadas: lista de etiquetas
    for k, filas in por_serie.items():
        realizadas, falsas = rev.get(k, (7, set()))
        validas = [f for f in filas if int(f["n_rep_serie"]) not in falsas]
        falsas_alarmas += [f for f in filas if int(f["n_rep_serie"]) in falsas]
        faltan = realizadas - len(validas)
        if faltan < 0:
            print(f"[AVISO] Serie {k}: el CSV tiene {len(validas)} reps válidas y el video {realizadas}. "
                  "Marca las detecciones extra en falsas_alarmas.")
            faltan = 0
        no_detectadas += [series[k]] * faltan
        juzgadas += validas

    def matriz(contar_excluidas_como_error):
        tp = fn = tn = fp = 0
        for f in juzgadas:
            positiva = f["etiqueta_real"] != "correcta"
            dice_incorrecta = f["veredicto"] == "incorrecta"
            if f["corte_video"] == "si":
                if not contar_excluidas_como_error:
                    continue
                dice_incorrecta = not positiva          # Cuenta como error del sistema
            if positiva and dice_incorrecta:
                tp += 1
            elif positiva:
                fn += 1
            elif dice_incorrecta:
                fp += 1
            else:
                tn += 1
        for et in no_detectadas:                        # No detectada = no aceptada
            if et != "correcta":
                fn += 1
            else:
                fp += 1
        return OrderedDict(TP=tp, FN=fn, TN=tn, FP=fp)

    m_principal = matriz(False)
    m_check = matriz(True)
    met = metricas(m_principal["TP"], m_principal["FN"], m_principal["TN"], m_principal["FP"])
    met_check = metricas(m_check["TP"], m_check["FN"], m_check["TN"], m_check["FP"])
    ic = metricas_ic(m_principal["TP"], m_principal["FN"], m_principal["TN"], m_principal["FP"])

    # ---------- Por etiqueta (Tabla 5) ----------
    tabla5 = OrderedDict()
    for et in ETIQUETAS:
        claves = [k for k, e in series.items() if e == et]
        if not claves:
            continue
        realizadas = sum(rev.get(k, (7, set()))[0] for k in claves)
        jz = [f for f in juzgadas if f["etiqueta_real"] == et]
        excl = [f for f in jz if f["corte_video"] == "si"]
        jz_ok = [f for f in jz if f["corte_video"] != "si"]
        perdidas = no_detectadas.count(et)
        incorrectas = [f for f in jz_ok if f["veredicto"] == "incorrecta"]
        # Sensibilidad por tipo de error (o especificidad si la etiqueta es correcta)
        if et == "correcta":
            aciertos, total = len(jz_ok) - len(incorrectas), len(jz_ok) + perdidas
        else:
            aciertos, total = len(incorrectas), len(jz_ok) + perdidas
        tabla5[et] = OrderedDict(
            performed=realizadas, excluded=len(excl), missed=perdidas,
            judged_incorrect=len(incorrectas),
            main_reason=motivo_principal(f["motivo"] for f in incorrectas),
            rate=(aciertos / total) if total else None,
            rate_ci95=wilson(aciertos, total),
        )

    # ---------- Tiempos: fps, latencia, ida y vuelta ----------
    fps_series, lat = [], []
    fr_por_serie = OrderedDict()
    for f in frames:
        if f.get("estado") == "CALIBRACION":            # (v2) La calibración no forma parte de ninguna serie
            continue
        fr_por_serie.setdefault(clave_serie(f), []).append(f)
        lat.append(flt(f["latencia_proc_ms"]))
    for k, fs in fr_por_serie.items():
        t = [flt(f["t_s"]) for f in fs]
        if len(t) > 1 and max(t) > min(t):
            fps_series.append((len(t) - 1) / (max(t) - min(t)))
    ida_vuelta = [flt(c["ida_vuelta_ms"]) for c in cmds if c.get("enviado") == "si"]
    no_enviados = sum(1 for c in cmds if c.get("enviado") == "no")
    tiempos = OrderedDict(fps=mediana_rango(fps_series), processing_latency_ms=mediana_rango(lat),
                          command_round_trip_ms=mediana_rango(ida_vuelta), commands_not_delivered=no_enviados)

    # ---------- Gráfica: ángulo del codo vs tiempo, primera serie de cada etiqueta ----------
    figura = os.path.join(salida, "fig_08_elbow_angle_time.png")
    etiquetas_con_serie = [et for et in ETIQUETAS if any(e == et for e in series.values())]
    if etiquetas_con_serie and frames:
        fig, ejes = plt.subplots(len(etiquetas_con_serie), 1, figsize=(7.2, 1.75 * len(etiquetas_con_serie)),
                                 sharex=False, squeeze=False)
        for eje, et in zip(ejes[:, 0], etiquetas_con_serie):
            k = next(k for k, e in series.items() if e == et)
            fs = fr_por_serie.get(k, [])
            t0 = flt(fs[0]["t_s"]) if fs else 0
            t = [flt(f["t_s"]) - t0 for f in fs if flt(f["ang_codo_deg"]) is not None]
            a = [flt(f["ang_codo_deg"]) for f in fs if flt(f["ang_codo_deg"]) is not None]
            eje.plot(t, a, color="#1f4e79", lw=1.1)
            for y, c in ((ANG_ABAJO, "#2e7d32"), (ANG_INICIO_REP, "#9e9e9e"), (ANG_ARRIBA, "#c62828")):
                eje.axhline(y, color=c, lw=0.8, ls="--")
            # Veredicto de cada repetición, marcado en el instante en que terminó
            falsas_k = rev.get(k, (7, set()))[1]
            for f in por_serie.get(k, []):
                tf = flt(f["t_s"]) - t0
                if int(f["n_rep_serie"]) in falsas_k:          # Falsa alarma: gris
                    eje.plot(tf, 172, marker="+", ms=6, color="#9e9e9e")
                    continue
                ok = f["veredicto"] == "correcta"
                eje.plot(tf, 172, marker="o" if ok else "x", ms=5, color="#2e7d32" if ok else "#c62828")
            eje.set_ylim(30, 185)
            eje.set_ylabel("θ (°)")
            eje.set_title(f"{NOMBRE_EN[et]} (set {k[1]})", fontsize=9, loc="left")
            eje.grid(alpha=0.25)
        ejes[-1, 0].set_xlabel("Time from start of set (s)")
        fig.tight_layout()
        fig.savefig(figura, dpi=200)
        plt.close(fig)

    # ---------- (v2) Rango de movimiento medido y goniómetro ----------
    angs = [flt(f["ang_codo_deg"]) for f in frames
            if f["etiqueta_real"] == "correcta" and f.get("estado") != "CALIBRACION" and flt(f["ang_codo_deg"]) is not None]
    rom = None
    if angs:
        angs.sort()
        q = lambda p: angs[min(len(angs) - 1, int(round(p * (len(angs) - 1))))]
        rom = OrderedDict(theta_p5_deg=round(q(0.05), 1), theta_p95_deg=round(q(0.95), 1),
                          flexion_arc_deg=round(q(0.95) - q(0.05), 1),
                          flexion_from_deg=round(180 - q(0.95), 1), flexion_to_deg=round(180 - q(0.05), 1))
    calibraciones = []
    for ruta in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(args.datos)), "calibraciones", "*.json"))):
        with open(ruta, encoding="utf-8") as f:
            calibraciones.append(json.load(f))
    gonio = comparar_goniometro(frames, os.path.join(args.datos, "goniometro.csv"))

    # ---------- Salida: JSON, LaTeX y resumen ----------
    resultado = OrderedDict(
        confusion_matrix=m_principal, metrics=met, metrics_ci95_wilson=ic,
        check_with_excluded_as_errors=OrderedDict(confusion_matrix=m_check, metrics=met_check),
        excluded=sum(1 for f in juzgadas if f["corte_video"] == "si"),
        missed=len(no_detectadas), extra_detections=len(falsas_alarmas),
        by_label=tabla5, timing=tiempos, review_file_created=creado,
        measured_range_of_motion=rom, calibration=calibraciones, goniometer=gonio,
    )
    with open(os.path.join(salida, "resultados.json"), "w", encoding="utf-8") as f:
        json.dump(resultado, f, indent=2, ensure_ascii=False)

    m = m_principal
    tex = [
        "% Tabla 4: celdas de la matriz de confusión",
        f"% TP = {m['TP']}, FN = {m['FN']}, FP = {m['FP']}, TN = {m['TN']}",
        f"Label: incorrect & TP = {m['TP']} & FN = {m['FN']} \\\\",
        f"Label: correct & FP = {m['FP']} & TN = {m['TN']} \\\\",
        "",
        "% Tabla 5: filas por etiqueta",
    ]
    for et, r in tabla5.items():
        tex.append(f"{NOMBRE_EN[et]} & {r['performed']} & {r['excluded']} & {r['missed']} & "
                   f"{r['judged_incorrect']} & {r['main_reason']} \\\\")
    tex += ["", "% Métricas (sin excluidas | con excluidas contadas como error)"]
    for nombre in met:
        tex.append(f"% {nombre}: {pct(met[nombre])} (95 % CI {ic_txt(ic.get(nombre))}) | {pct(met_check[nombre])}")
    tex.append("% Sensibilidad por tipo de error (especificidad para 'correcta'), con IC 95 % de Wilson")
    for et, r in tabla5.items():
        tex.append(f"% {NOMBRE_EN[et]}: {pct(r['rate'])} (95 % CI {ic_txt(r['rate_ci95'])})")
    if rom:
        tex.append(f"% Rango medido (series correctas, p5-p95): flexion {rom['flexion_from_deg']}-{rom['flexion_to_deg']} deg")
    if gonio:
        tex += ["", "% Tabla del goniómetro: posición & goniómetro (flexión) & esperado θ & sistema θ & error"]
        for r in gonio["rows"]:
            tex.append(f"{r['position']} & {r['goniometer_flexion_deg']:.0f} & {r['expected_theta_deg']:.0f} & "
                       f"{r['system_theta_deg']:.1f} & {r['error_deg']:+.1f} \\\\")
        tex.append(f"% Error absoluto medio {gonio['mean_absolute_error_deg']} deg, máximo {gonio['max_absolute_error_deg']} deg")
    with open(os.path.join(salida, "tablas_latex.tex"), "w", encoding="utf-8") as f:
        f.write("\n".join(tex) + "\n")

    def mr(d, unidad, dec=0):
        if not d:
            return "sin datos"
        return f"mediana {d['median']:.{dec}f} {unidad} (rango {d['min']:.{dec}f}-{d['max']:.{dec}f}, n = {d['n']})"

    resumen = [
        "RESULTADOS DE LA VALIDACIÓN",
        f"Series: {len(series)} | repeticiones juzgadas: {len(juzgadas)} | excluidas (corte de video): "
        f"{resultado['excluded']} | no detectadas: {len(no_detectadas)} | falsas alarmas: {len(falsas_alarmas)}",
        f"Matriz: TP={m['TP']} FN={m['FN']} TN={m['TN']} FP={m['FP']}",
        "Métricas: " + ", ".join(f"{k} {pct(v).replace(chr(92) + ',', ' ').replace(chr(92), '')}"
                                 for k, v in met.items()),
        "Con excluidas como error: " + ", ".join(
            f"{k} {pct(v).replace(chr(92) + ',', ' ').replace(chr(92), '')}" for k, v in met_check.items()),
        f"fps por serie: {mr(tiempos['fps'], 'fps', 1)}",
        f"Latencia de procesamiento: {mr(tiempos['processing_latency_ms'], 'ms')}",
        f"Ida y vuelta de órdenes: {mr(tiempos['command_round_trip_ms'], 'ms')} | no entregadas: {no_enviados}",
        "IC 95 % (Wilson): " + ", ".join(f"{k} {ic_txt(v).replace(chr(92) + ',', ' ').replace(chr(92), '')}"
                                         for k, v in ic.items()),
    ]
    if rom:
        resumen.append(f"Rango medido (series correctas, p5-p95): flexión {rom['flexion_from_deg']}-"
                       f"{rom['flexion_to_deg']} grados (arco {rom['flexion_arc_deg']})")
    for c in calibraciones:
        resumen.append(f"Calibración {c['usuario']}: rango {c['flexion_max_deg']}-{c['extension_max_deg']} grados de θ, "
                       f"INICIO {c['umbral_inicio_deg']}, META {c['umbral_meta_deg']}")
    if gonio:
        resumen.append(f"Goniómetro: error absoluto medio {gonio['mean_absolute_error_deg']} grados "
                       f"(máximo {gonio['max_absolute_error_deg']})")
    if creado:
        resumen.append("PROVISIONAL: revision_series.csv recién creado; falta revisarlo con el video.")
    with open(os.path.join(salida, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(resumen) + "\n")
    print("\n".join(resumen))
    print(f"\nArchivos en: {salida}")


if __name__ == "__main__":
    main()
