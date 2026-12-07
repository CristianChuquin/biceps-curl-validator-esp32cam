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

The feedback is **non-blocking**: each pattern is a table of steps (LED state, buzzer tone, duration) that `loop()` advances with `millis()`, so the main loop never waits inside a `delay()`. Commands arriving while a pattern plays wait in the FreeRTOS queue (8 events) and play in order; none is lost. The timing of every pattern is the same as in the original blocking version (start 640 ms, correct 800 ms, incorrect 1260 ms, set complete 2080 ms).

## Hardware

| Part | Role |
|---|---|
| ESP32-CAM AI Thinker (camera module marked OV3660; the firmware auto-detects the sensor) | Video capture, Wi-Fi access point, LED/buzzer control |
| NodeMCU ESP-32S (ESP32-WROOM-32) | USB-to-serial bridge to program the ESP32-CAM |
| Green LED + 220 Ω (GPIO 14), red LED + 220 Ω (GPIO 15) | Visual verdict |
| Active buzzer (GPIO 13) | Sound verdict |
| Breadboards, Dupont wires, alligator clips, USB-C cable | Assembly and power |

Power and pin notes:
- The ESP32-CAM is fed at 5 V through the breadboard rail (alligator clips). The firmware disables the brownout reset because the Wi-Fi transmit peaks can briefly pull the supply down; a weak supply therefore shows up as a frozen or missing video stream rather than a reset.
- GPIO 13, 14 and 15 are shared with the microSD slot of the ESP32-CAM: **leave the microSD slot empty**.
| Laptop (Windows 11) | Pose estimation and user interface |
| 3 kg dumbbell, neon lime coating | Load (the analysis does not depend on the weight) |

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
python pc/monitor_curl.py --reps 7 --brazo der --etiqueta correcta
```
Options: `--ip` (default 192.168.4.1), `--reps` (target repetitions), `--brazo auto|izq|der` (arm to track), `--etiqueta correcta|balanceo|codo_separado|rapida|media_rep` (true label of the first set; asked in the console if omitted), `--datos` (folder for the CSV files), `--sin-datos` (do not save data).
Keyboard: `q` quit · `r` new set · `e` next label (also opens a new set) · `+`/`−` target reps · `b` arm · `v` rotate 180° · `h` mirror.

### Data logging for validation (v4)
Each session writes three CSV files to `pc/datos_validacion/` (never overwritten; every row is flushed to disk at once):

| File | One row per | Main columns |
|---|---|---|
| `reps_*.csv` | repetition | set, true label (chosen **before** the set), minimum elbow angle, maximum trunk sway, maximum elbow drift, duration, verdict, reason, live warning, video gap during the repetition, how it ended |
| `frames_*.csv` | processed image | elbow angle, trunk sway, elbow drift, state, processing latency (JPEG arrival → verdict) |
| `comandos_*.csv` | command to the ESP32 | event, round-trip time from the verdict to the ESP32 reply (includes waiting in the PC send queue) |

The display is shown at twice the stream size with larger text (`ESCALA_PANTALLA`, `LETRA`). Pose estimation still runs on the original 480×320 image, and **the classification rules and thresholds are unchanged from v3**.

### Analysis of the validation data
```bash
python pc/analizar_validacion.py --datos pc/datos_validacion
```
Reads every `reps_*`, `frames_*` and `comandos_*` file in the folder and writes to `<datos>/resultados/`: the confusion matrix and metrics (positive class = incorrect repetition; sensitivity, specificity, accuracy, F1), results by label, sensitivity per error type, frame rate per set, processing latency and command round-trip time (median and range), and a figure of elbow angle versus time for one set of each label. Repetitions with a video gap (`corte_video = si`) are excluded and reported; the metrics are repeated with them counted as errors.

What the participant **actually** did comes from the phone video, not from the CSV. On the first run the script creates `revision_series.csv` (one row per set: repetitions performed, default 7, and CSV repetition numbers that were extra detections). Fill it in from the video and run the script again. A repetition performed but not detected counts against the system; an extra detection is reported as a false alarm, outside the matrix.

Frame the camera so that **shoulder, elbow, wrist and hip** of the working arm are visible (`http://192.168.4.1/` shows a framing page).

## Known limitations
- 2-D analysis from a single camera: the measured angle depends on the camera position.
- About 10 frames per second on the ESP32-CAM stream.
- Fixed thresholds, not tuned per person.
- Firmware v1 played the feedback patterns with blocking `delay()` calls (up to 650 ms); the current firmware is non-blocking (same patterns and timing).
- v3 did not save data and showed *"codo pegado al cuerpo"* when the elbow moved away from the trunk; v4 saves the CSV files above and shows *"pega el codo al cuerpo"* ("keep the elbow close to the body").

## Repository layout
```
firmware/curl_esp32cam/curl_esp32cam.ino   ESP32-CAM firmware (Arduino, ESP32 core 3.x)
pc/monitor_curl.py                         Pose monitor (Python, OpenCV, MediaPipe); v4 adds CSV logging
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
Released under the [MIT License](LICENSE). The firmware and the pose monitor are the work of **Luis Tobar** (Bioelectronics Laboratory, Yachay Tech) and are published with his authorisation; please keep this attribution if you reuse them. Version 4 of the monitor (CSV logging and large display), the non-blocking feedback in the firmware and the analysis script were added by Cristian Chuquin.
