# Biceps Curl Validator — ESP32-CAM + MediaPipe Pose

Low-cost system that classifies each repetition of a unilateral dumbbell biceps curl as **correct** or **incorrect** and gives immediate light and sound feedback.

- **Course:** Biomechanics of Gait (ECBI1020), Yachay Tech University, semester II-2026
- **Student:** Cristian Chuquin Meneses
- **Instructor:** MSc. Kevin Landázuri Cortez
- **System design and source code:** Luis Tobar, Bioelectronics Laboratory, Yachay Tech

> The firmware (`firmware/`) and the pose monitor (`pc/`) were written by **Luis Tobar** and are published here with attribution, as part of the final course project. Documentation, figures and the report are by Cristian Chuquin.

---

## How it works

```
 ESP32-CAM (AI Thinker, OV3660)                         Laptop (Python)
 ┌───────────────────────────────┐   Wi-Fi AP          ┌────────────────────────────────────┐
 │ Soft-AP "CurlMonitor"         │   192.168.4.1       │ 1. MJPEG reader (auto-reconnect)    │
 │ :81 /stream  MJPEG 480x320 ───┼────────────────────▶│ 2. Rotate 180° + mirror correction  │
 │ :80 /ok /error /done /start ◀─┼─────────────────────│ 3. MediaPipe Pose: shoulder, elbow, │
 │ FreeRTOS queue (8 events)     │   HTTP GET          │    wrist, hip                       │
 │ GPIO14 green LED              │                     │ 4. Angles + EMA smoothing (α = 0.5) │
 │ GPIO15 red LED                │                     │ 5. State machine DOWN ↔ IN_REP      │
 │ GPIO13 buzzer                 │                     │ 6. Verdict → /ok or /error          │
 └───────────────────────────────┘                     └────────────────────────────────────┘
```

![Data flow](docs/architecture.svg)

## Classification criteria (exact thresholds in `pc/monitor_curl.py`)

| Variable | Definition | Correct repetition |
|---|---|---|
| Elbow angle θ | ∠(shoulder − elbow, wrist − elbow); 180° = full extension | starts above **140°**, goes below **65°**, returns above **140°** |
| Duration | time from θ < 120° until θ > 140° again | **1.0 s ≤ t ≤ 8.0 s** |
| Trunk sway | absolute change of the hip→shoulder angle from the vertical, relative to the start posture (leaning forward or back) | **≤ 10°** |
| Elbow drift | increase of the elbow–shoulder–hip angle, relative to the start posture (only the elbow moving *away* from the trunk is penalised) | **≤ 25°** |
| Visibility | landmark confidence ≥ 0.5 | arm never lost for more than **1.0 s** |

![Elbow angle thresholds](docs/elbow_flexion_thresholds.svg)

A repetition is **correct only if every criterion is met**. Half repetitions are detected with `REBOTE` = 20°: if, while lowering, θ closes again by more than 20° before reaching 140°, the repetition is judged incomplete.

| Event | LEDs | Buzzer |
|---|---|---|
| Ready / start (`/start`) | 2 blinks | 2 short beeps (80 ms) |
| Correct repetition (`/ok`) | green | 1 beep (150 ms) |
| Incorrect repetition (`/error`) | red | 3 beeps (220 ms each) |
| Set complete (`/done`) | alternating | 3 beeps, the last one longer (180, 180, 400 ms) |

The buzzer used here is **active**, so every beep has the buzzer's own fixed pitch and the patterns differ in the number and length of the beeps. The frequencies written in the firmware (high beep, low beeps, rising 3-note melody) are only played with a passive buzzer (`#define BUZZER_PASIVO 1`).

The firmware plays each pattern in `loop()` with fixed `delay()` calls. Commands that arrive while a pattern plays wait in the FreeRTOS queue (8 events) and play in order, so none is lost. Pattern durations: start 640 ms, correct 800 ms, incorrect 1260 ms, set complete 2080 ms.

## Hardware

| Part | Role | Cost (USD) |
|---|---|---:|
| ESP32-CAM AI Thinker (camera module marked OV3660; the firmware auto-detects the sensor) | Video capture, Wi-Fi access point, LED/buzzer control | 15.00 (L) |
| NodeMCU ESP-32S (ESP32-WROOM-32) | USB-to-serial bridge to program the ESP32-CAM; its 5V pin powers the ESP32-CAM | 7.00 |
| Green LED + 220 Ω (GPIO 14), red LED + 220 Ω (GPIO 15) | Visual verdict | 1.00 (L) |
| Active buzzer (GPIO 13) | Sound verdict | 0.52 |
| Breadboard | Assembly | 5.00 (L) |
| Dupont wires, 4 alligator clips, USB-C cable | Connections and power | 7.97 |
| **Total** | | **36.49** |

(L) = price given by the Bioelectronics Laboratory of Yachay Tech (December 2026). The other values are reference prices from online stores in the United States (December 2026), counting only the share of each multi-pack that is used, without shipping. The 3 kg dumbbell was already owned; the laptop that runs the monitor belongs to the Bioelectronics Laboratory.

Power and pin notes:
- The ESP32-CAM is fed at 5 V from the 5V pin of the NodeMCU ESP-32S, which is powered through its USB-C cable; red and black alligator clips carry 5 V and GND (common ground). The firmware disables the brownout reset because the Wi-Fi transmit peaks can briefly pull the supply down; a weak supply therefore shows up as a frozen or missing video stream rather than a reset.
- GPIO 13, 14 and 15 are shared with the microSD slot of the ESP32-CAM: **leave the microSD slot empty**.

![Operating circuit](docs/wiring_operating_circuit.svg)

### Programming the ESP32-CAM through a regular ESP32

![Programming bridge](docs/wiring_programming_bridge.svg)

| ESP32 (bridge) | ESP32-CAM |
|---|---|
| 5V | 5V |
| GND | GND |
| RX | U0R |
| TX | U0T |
| — | IO0 → GND (flash mode; remove after uploading) |

## Setup

### Firmware
1. Arduino IDE 2.3.x → *Preferences* → *Additional boards manager URLs*: `https://dl.espressif.com/dl/package_esp32_index.json`
2. *Boards Manager* → install **esp32 by Espressif Systems** (tested with 3.3.12).
3. Board **AI Thinker ESP32-CAM**, **PSRAM: Enabled**, **Partition scheme: Huge APP**.
4. Open `firmware/curl_esp32cam/curl_esp32cam.ino` and upload. Serial monitor at 115200 baud.

### PC monitor
```bash
pip install -r pc/requirements.txt   # Python 3.11 or 3.12; mediapipe is pinned to 0.10.21
# connect the laptop to the Wi-Fi network "CurlMonitor" (password set in the firmware)
python pc/monitor_curl.py --reps 7 --brazo der                       # normal mode
python pc/monitor_curl.py --reps 7 --brazo der --etiqueta correcta   # validation mode
```
Options: `--ip` (default 192.168.4.1), `--reps` (target of correct repetitions; asked in the console if omitted), `--brazo auto|izq|der` (arm to track), `--escala 1` (smaller window for small screens), `--etiqueta correcta|balanceo|codo_separado|rapida|media_rep` (validation mode: label of the first set), `--validacion` (validation mode, label asked in the console), `--datos` (folder for the CSV files), `--sin-datos` (do not save data).
Keyboard: `q` quit · `r` new set · `+`/`−` target reps · `b` arm · `v` rotate 180° · `h` mirror · in validation mode, `e` next label (also opens a new set).

### Normal and validation modes (v4.4)
- **Normal mode** (default): no set label is asked or shown and no data are saved. This is the mode for demonstrations.
- **Validation mode** (`--etiqueta …` or `--validacion`): each set carries the label of the error performed on purpose, the label is shown on screen and the CSV files below are written.

### On-screen counters (v4.5)
The screen shows three counters: **REPS** (correct repetitions / target), **Malas** (incorrect repetitions) and **Intentos** (attempts = correct + incorrect). Only a correct repetition advances the target, so a set ends, with *SERIE COMPLETA!* and the `/done` pattern, when the target number of correct repetitions is reached; for example, a target of 100 can close with 100 correct, 47 incorrect and 147 attempts. The final message and the console summarise the three numbers.

The code still contains two optional tools from v4.2 that were not used in the validation: a per-user calibration (`--usuario`, `--calibrar`, key `c`) and a fixed-angle set (key `g`). They are described in the header of `pc/monitor_curl.py`.

### Data logging for validation (v4)
In validation mode, each session writes three CSV files to `pc/datos_validacion/` (never overwritten; every row is flushed to disk at once):

| File | One row per | Main columns |
|---|---|---|
| `reps_*.csv` | repetition | set, true label (chosen **before** the set), minimum elbow angle, maximum trunk sway, maximum elbow drift, duration, verdict, reason, live warning, video gap during the repetition, how it ended, START and TARGET lines in force |
| `frames_*.csv` | processed image | elbow angle, trunk sway, elbow drift, state, processing latency (JPEG arrival → verdict) |
| `comandos_*.csv` | command to the ESP32 | event, round-trip time from the verdict to the ESP32 reply (includes waiting in the PC send queue) |

The display is shown at twice the stream size with larger text (`ESCALA_PANTALLA`, `LETRA`). Pose estimation still runs on the original 480×320 image, and **the classification rules and thresholds are unchanged from v3**; versions 4 to 4.5 only add the display, the counters, the two modes and the data logging.

### Analysis of the validation data
```bash
python pc/analizar_validacion.py --datos pc/datos_validacion
```
Reads every `reps_*`, `frames_*` and `comandos_*` file in the folder and writes to `<datos>/resultados/`: the confusion matrix and metrics (positive class = incorrect repetition; sensitivity, specificity, accuracy, F1), results by label, sensitivity per error type, frame rate per set, processing latency and command round-trip time (median and range), a figure of elbow angle versus time for one set of each label, 95 % Wilson confidence intervals of every proportion and the measured range of motion (5th–95th percentiles of the elbow angle in the correct sets). Repetitions with a video gap (`corte_video = si`) are excluded and reported; the metrics are repeated with them counted as errors.

What the participant **actually** did comes from the phone video, not from the CSV. On the first run the script creates `revision_series.csv` (one row per set: repetitions performed, default 7, and CSV repetition numbers that were extra detections). Fill it in from the video and run the script again. A repetition performed but not detected counts against the system; an extra detection is reported as a false alarm, outside the matrix.

## Validation (9 December 2026)
Seven sets with a target of 7 correct repetitions each. In the three correct sets every attempt was performed correctly; in each of the four error sets (trunk sway, elbow drift, too fast, half repetition) wrong repetitions were interspersed on purpose following a sequence fixed in advance. Counts read from the monitor screen at the end of each set (the sets were not filmed):

| Set | Label | Planned wrong | REPS | Malas | Intentos |
|---|---|---:|---|---:|---:|
| 1 | Correct | 0 | 7/7 | 0 | 7 |
| 2 | Trunk sway | 11 | 7/7 | 11 | 18 |
| 3 | Elbow drift | 18 | 7/7 | 18 | 25 |
| 4 | Too fast | 8 | 7/7 | 8 | 15 |
| 5 | Half repetition | 14 | 7/7 | 14 | 21 |
| 6 | Correct | 0 | 7/7 | 0 | 7 |
| 7 | Correct | 0 | 7/7 | 0 | 7 |

Confusion matrix by attempt (positive = incorrect repetition): TP 51, FN 0, FP 0, TN 49. Sensitivity 100 % (95 % Wilson CI 93.0–100 %), specificity 100 % (92.7–100 %), one participant, deliberate and clearly performed errors.

Frame the camera so that **shoulder, elbow, wrist and hip** of the working arm are visible (`http://192.168.4.1/` shows a framing page).

## Known limitations
- 2-D analysis from a single camera: the measured angle depends on the camera position.
- About 10 frames per second on the ESP32-CAM stream.
- Thresholds are the same for everyone; they are not adjusted to each person's range of motion.
- The firmware plays the feedback patterns with blocking `delay()` calls (up to 650 ms); verdicts are queued, so none is lost.
- v3 did not save data and showed *"codo pegado al cuerpo"* when the elbow moved away from the trunk; v4 saves the CSV files above and shows *"pega el codo al cuerpo"* ("keep the elbow close to the body").

## Repository layout
```
firmware/curl_esp32cam/curl_esp32cam.ino   ESP32-CAM firmware (Arduino, ESP32 core 3.x)
pc/monitor_curl.py                         Pose monitor v4.5 (Python, OpenCV, MediaPipe): counters, normal/validation modes, CSV logging
pc/analizar_validacion.py                  Analysis of the validation CSV files (matrix, metrics, timing, figure)
pc/requirements.txt                        Python dependencies
docs/                                      Figures: architecture, wiring, elbow-angle thresholds, dumbbell
LICENSE                                    MIT License
```

## References
- Bazarevsky, V., et al. (2020). *BlazePose: On-device real-time body pose tracking*. arXiv:2006.10204.
- Lugaresi, C., et al. (2019). *MediaPipe: A framework for building perception pipelines*. arXiv:1906.08172.
- Espressif Systems. *Arduino core for the ESP32*. https://github.com/espressif/arduino-esp32

## License
Released under the [MIT License](LICENSE). The firmware and the pose monitor are the work of **Luis Tobar** (Bioelectronics Laboratory, Yachay Tech) and are published with his authorisation; please keep this attribution if you reuse them. Versions 4 to 4.5 of the monitor (CSV logging, large display, normal and validation modes, on-screen counters) and the analysis script were added by Cristian Chuquin.
