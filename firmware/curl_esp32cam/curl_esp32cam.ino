/*
 * =====================================================================
 *  MONITOR DE CURL DE BÍCEPS - FIRMWARE PARA ESP32-CAM (AI THINKER)
 * =====================================================================
 *  Qué hace este programa:
 *   1. Enciende la cámara y CREA SU PROPIA RED WiFi ("CurlMonitor").
 *      La IP es SIEMPRE 192.168.4.1: no depende de ningún router.
 *   2. Transmite el video en  http://<IP>:81/stream  (la PC lo analiza).
 *   3. Espera órdenes de la PC en estas direcciones:
 *        http://<IP>/ok     -> repetición correcta  (LED verde + bip)
 *        http://<IP>/error  -> repetición incorrecta (LED rojo + 3 pitidos)
 *        http://<IP>/done   -> serie terminada (melodía + LEDs alternados)
 *        http://<IP>/start  -> inicio de serie (ambos LEDs + 2 bips)
 *        http://<IP>/ping   -> solo responde "OK" (para comprobar conexión)
 *   4. En http://<IP>/ hay una página para ver la cámara y encuadrarte.
 *
 *  Configuración en Arduino IDE:
 *   Placa: "AI Thinker ESP32-CAM" | PSRAM: Enabled | Partition: "Huge APP"
 *   Core de ESP32 versión 3.x (Herramientas > Placa > Gestor de placas)
 * =====================================================================
 */

// ---------------------- LIBRERÍAS ----------------------
#include "esp_camera.h"        // Control de la cámara (viene con el core de ESP32)
#include <WiFi.h>              // Conexión WiFi
#include "esp_http_server.h"   // Servidor web interno (para el video y las órdenes)
#include "soc/soc.h"           // Acceso a registros internos del chip...
#include "soc/rtc_cntl_reg.h"  // ...necesario para desactivar el detector de brownout
#include "esp_system.h"        // Motivo del último reinicio (diagnóstico)

// =====================================================================
//  CONFIGURACIÓN: ESTO ES LO QUE NORMALMENTE VAS A MODIFICAR
// =====================================================================
// El ESP32-CAM crea su propia red WiFi. Tu computadora se conecta a ella.
// Así la IP es siempre 192.168.4.1 y no importa en qué lugar o red estés.
const char* AP_NOMBRE = "CurlMonitor";    // Nombre de la red que aparecerá en tu computadora
const char* AP_CLAVE  = "curl12345";      // Contraseña de esa red (mínimo 8 caracteres)

#define PIN_LED_VERDE 14   // GPIO donde está el LED verde (con resistencia de 220 ohm)
#define PIN_LED_ROJO  15   // GPIO donde está el LED rojo  (con resistencia de 220 ohm)
#define PIN_BUZZER    13   // GPIO que controla el buzzer (directo o vía transistor)

// Tipo de buzzer:
//   0 = ACTIVO: suena solo al darle voltaje. Los sonidos se diferencian
//       por la cantidad y duración de los pitidos.
//   1 = PASIVO: necesita una señal de frecuencia. Permite tonos agudos
//       (correcto) y graves (error).
#define BUZZER_PASIVO 0

// Calidad del video. Si se traba o va lento, baja la resolución:
//   FRAMESIZE_VGA  = 640x480 (más detalle)
//   FRAMESIZE_HVGA = 480x320 (recomendado: buen equilibrio, más fluido)
//   FRAMESIZE_QVGA = 320x240 (muy fluido, menos preciso)
#define TAMANO_IMAGEN FRAMESIZE_HVGA
#define CALIDAD_JPEG  15   // 10-20: número mayor = imagen más liviana y fluida

// Canal de la red "CurlMonitor" (1, 6 u 11). Si el video va a saltos,
// prueba otro canal: puede haber otras redes cercanas usando el mismo.
#define CANAL_WIFI 1

// =====================================================================
//  PINES DE LA CÁMARA EN LA PLACA AI THINKER (NO MODIFICAR)
//  Son fijos porque así está soldada la cámara en la placa.
// =====================================================================
#define PWDN_GPIO_NUM     32   // Pin para apagar/encender la cámara
#define RESET_GPIO_NUM    -1   // La placa no tiene pin de reset de cámara (-1 = no usado)
#define XCLK_GPIO_NUM      0   // Reloj que el ESP32 le da a la cámara
#define SIOD_GPIO_NUM     26   // Datos del bus de configuración (SCCB/I2C)
#define SIOC_GPIO_NUM     27   // Reloj del bus de configuración (SCCB/I2C)
#define Y9_GPIO_NUM       35   // Y2..Y9: los 8 bits de datos de la imagen
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25   // Señal de "nuevo cuadro" (sincronía vertical)
#define HREF_GPIO_NUM     23   // Señal de "nueva línea" (sincronía horizontal)
#define PCLK_GPIO_NUM     22   // Reloj de cada píxel

// =====================================================================
//  EVENTOS: lo que la PC le puede pedir al ESP32
// =====================================================================
// Cada orden se guarda como un número. El orden debe coincidir con la
// lista "rutas" en iniciarServidores(): /ping=0, /ok=1, /error=2, /done=3, /start=4
enum Evento : uint8_t { EV_PING = 0, EV_OK = 1, EV_ERROR = 2, EV_DONE = 3, EV_START = 4 };

// Cola (lista de espera) donde el servidor web deja las órdenes y loop()
// las ejecuta una por una. Así, si llegan "ok" y "done" seguidos, ninguno se pierde.
QueueHandle_t colaEventos;

// ---------- Contadores para el DIAGNÓSTICO (se muestran en el Monitor Serie) ----------
volatile uint32_t fotosEnviadas = 0;      // Fotos enviadas al navegador/Python
volatile uint32_t capturasFallidas = 0;   // Veces que la cámara no entregó foto
volatile bool clienteVideo = false;       // ¿Hay alguien viendo el video?
uint32_t fotosAntes = 0;                  // Para calcular las fotos por segundo
unsigned long tEstado = 0;                // Última vez que se imprimió el estado

// =====================================================================
//  FUNCIONES DE SONIDO Y LEDS
// =====================================================================

// Hace sonar el buzzer durante "ms" milisegundos.
// "freq" es la frecuencia en Hz (solo se usa con buzzer pasivo).
void tono(int freq, int ms) {
#if BUZZER_PASIVO                       // Si el buzzer es pasivo...
  ledcWriteTone(PIN_BUZZER, freq);      //   genera una onda de "freq" Hz en el pin
  delay(ms);                            //   espera el tiempo indicado
  ledcWriteTone(PIN_BUZZER, 0);         //   frecuencia 0 = silencio
#else                                   // Si el buzzer es activo...
  (void)freq;                           //   ignora la frecuencia (evita un aviso del compilador)
  digitalWrite(PIN_BUZZER, HIGH);       //   da voltaje: el buzzer suena
  delay(ms);                            //   espera el tiempo indicado
  digitalWrite(PIN_BUZZER, LOW);        //   quita voltaje: silencio
#endif
}

// Repetición CORRECTA: LED verde + un bip corto y agudo
void patronOK() {
  digitalWrite(PIN_LED_ROJO, LOW);      // Asegura que el rojo esté apagado
  digitalWrite(PIN_LED_VERDE, HIGH);    // Enciende el verde
  tono(2200, 150);                      // Bip de 150 ms (2200 Hz si es pasivo)
  delay(650);                           // Mantiene el verde encendido un poco más
  digitalWrite(PIN_LED_VERDE, LOW);     // Apaga el verde
}

// Repetición INCORRECTA: LED rojo + tres pitidos graves
void patronError() {
  digitalWrite(PIN_LED_VERDE, LOW);     // Asegura que el verde esté apagado
  digitalWrite(PIN_LED_ROJO, HIGH);     // Enciende el rojo
  for (int i = 0; i < 3; i++) {         // Repite 3 veces:
    tono(350, 220);                     //   pitido de 220 ms (350 Hz si es pasivo)
    delay(100);                         //   pausa de 100 ms entre pitidos
  }
  delay(300);                           // Mantiene el rojo un poco más
  digitalWrite(PIN_LED_ROJO, LOW);      // Apaga el rojo
}

// SERIE TERMINADA: tres notas ascendentes + LEDs alternando
void patronFin() {
  tono(1000, 180); delay(60);           // Nota 1 (grave)
  tono(1500, 180); delay(60);           // Nota 2 (media)
  tono(2200, 400);                      // Nota 3 (aguda y más larga)
  for (int i = 0; i < 6; i++) {         // 6 cambios de LED:
    digitalWrite(PIN_LED_VERDE, i % 2 == 0);  //   verde encendido en pasos pares
    digitalWrite(PIN_LED_ROJO,  i % 2 == 1);  //   rojo encendido en pasos impares
    delay(200);                               //   200 ms por paso
  }
  digitalWrite(PIN_LED_VERDE, LOW);     // Apaga ambos al terminar
  digitalWrite(PIN_LED_ROJO, LOW);
}

// INICIO / LISTO: ambos LEDs parpadean dos veces con dos bips cortos
void patronInicio() {
  for (int i = 0; i < 2; i++) {         // Repite 2 veces:
    digitalWrite(PIN_LED_VERDE, HIGH);  //   enciende verde
    digitalWrite(PIN_LED_ROJO, HIGH);   //   enciende rojo
    tono(2600, 80);                     //   bip muy corto
    delay(120);                         //   espera
    digitalWrite(PIN_LED_VERDE, LOW);   //   apaga verde
    digitalWrite(PIN_LED_ROJO, LOW);    //   apaga rojo
    delay(120);                         //   espera antes del siguiente parpadeo
  }
}

// =====================================================================
//  STREAM DE VIDEO (MJPEG)
//  Envía una foto JPEG tras otra sin cerrar la conexión. El navegador o
//  OpenCV las muestran como si fuera video.
// =====================================================================
#define PART_BOUNDARY "123456789000000000000987654321"   // Texto separador entre fotos
// Encabezado que avisa: "voy a mandar muchas partes separadas por PART_BOUNDARY"
static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
// Separador que se envía antes de cada foto
static const char* STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
// Encabezado de cada foto: tipo JPEG y su tamaño en bytes (%u se reemplaza)
static const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// Esta función se ejecuta cuando alguien abre http://<IP>:81/stream
static esp_err_t stream_handler(httpd_req_t* req) {
  char part_buf[64];                                        // Espacio para armar el encabezado de cada foto
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);  // Indica que es un stream
  if (res != ESP_OK) return res;                            // Si falló, termina
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");    // Permite abrirlo desde cualquier página

  Serial.println("[VIDEO] Cliente conectado");
  clienteVideo = true;
  int fallos = 0;                                           // Capturas fallidas seguidas
  while (true) {                                            // Bucle infinito: una foto tras otra
    camera_fb_t* fb = esp_camera_fb_get();                  // Toma una foto (fb = "frame buffer")
    if (!fb) {                                              // Si la cámara falló una vez...
      Serial.println("[VIDEO] Captura fallida (revisa alimentacion)");
      capturasFallidas++;
      if (++fallos > 50) { res = ESP_FAIL; break; }         // ...solo se rinde tras 50 fallos seguidos
      delay(30);                                            // ...espera un poco y reintenta
      continue;                                             // (antes cerraba el video al primer fallo)
    }
    fallos = 0;
    size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, fb->len);  // Arma el encabezado con el tamaño
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY)); // Envía el separador
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part_buf, hlen);       // Envía el encabezado
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len); // Envía la imagen
    esp_camera_fb_return(fb);                               // Libera la memoria de la foto (¡obligatorio!)
    if (res != ESP_OK) break;                               // Si falló el envío (cliente se fue), termina
    fotosEnviadas++;                                        // Una foto más enviada
  }
  Serial.println("[VIDEO] Cliente desconectado");
  clienteVideo = false;
  return res;
}

// =====================================================================
//  RECEPCIÓN DE ÓRDENES (/ok, /error, /done, /start, /ping)
// =====================================================================
// Se ejecuta cuando la PC visita una de esas direcciones.
static esp_err_t evento_handler(httpd_req_t* req) {
  uint8_t ev = (uint8_t)(uintptr_t)req->user_ctx;           // Recupera qué evento es (número guardado al registrar la ruta)
  if (ev != EV_PING) xQueueSend(colaEventos, &ev, 0);       // Si no es ping, lo pone en la cola para loop()
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_sendstr(req, "OK");                     // Responde "OK" de inmediato (no espera al sonido)
}

// Página principal (http://<IP>/): muestra el video para encuadrar la cámara
static esp_err_t index_handler(httpd_req_t* req) {
  char html[400];                                           // Espacio para la página
  snprintf(html, sizeof(html),                              // Arma el HTML insertando la IP actual
    "<html><body style='background:#111;color:#eee;font-family:sans-serif;text-align:center'>"
    "<h3>ESP32-CAM Curl Monitor</h3>"
    "<img src='http://%s:81/stream' style='max-width:100%%'>"
    "<p>Encuadra hombro, codo, mu&ntilde;eca y cadera.</p></body></html>",
    WiFi.softAPIP().toString().c_str());
  httpd_resp_set_type(req, "text/html");                    // Indica que es una página web
  return httpd_resp_sendstr(req, html);                     // La envía
}

// Crea dos servidores: puerto 80 para órdenes y puerto 81 para el video.
// Van separados para que el video (que nunca termina) no bloquee las órdenes.
void iniciarServidores() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();           // Configuración por defecto
  config.server_port = 80;                                  // Puerto web normal
  config.max_uri_handlers = 8;                              // Máximo de rutas registrables
  config.lru_purge_enable = true;                           // Si hay conexiones viejas colgadas, las cierra para aceptar nuevas
  config.send_wait_timeout = 2;                             // Si el cliente desaparece, se entera en 2 s (antes 5 s): reconecta más rápido
  config.recv_wait_timeout = 2;

  httpd_handle_t ctrl = NULL;                               // "Manija" del servidor de órdenes
  if (httpd_start(&ctrl, &config) == ESP_OK) {              // Arranca el servidor
    // Lista de rutas: su posición (0..4) es el número de evento
    static const char* rutas[] = { "/ping", "/ok", "/error", "/done", "/start" };
    for (int i = 0; i < 5; i++) {                           // Registra cada ruta
      httpd_uri_t u = { .uri = rutas[i], .method = HTTP_GET,
                        .handler = evento_handler, .user_ctx = (void*)(uintptr_t)i };  // i = número de evento
      httpd_register_uri_handler(ctrl, &u);
    }
    httpd_uri_t idx = { .uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL };
    httpd_register_uri_handler(ctrl, &idx);                 // Registra la página principal
  }

  config.server_port = 81;                                  // Segundo servidor en el puerto 81
  config.send_wait_timeout = 6;                             // El video tolera pausas del WiFi de hasta 6 s sin cortarse
  config.ctrl_port += 1;                                    // Puerto interno distinto para que no choquen
  httpd_handle_t stream = NULL;                             // "Manija" del servidor de video
  if (httpd_start(&stream, &config) == ESP_OK) {            // Arranca el servidor
    httpd_uri_t s = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
    httpd_register_uri_handler(stream, &s);                 // Registra la ruta del video
  }
}

// =====================================================================
//  INICIALIZACIÓN DE LA CÁMARA
// =====================================================================
bool iniciarCamara() {
  camera_config_t c = {};                   // Estructura de configuración, con todo en cero
  c.ledc_channel = LEDC_CHANNEL_0;          // Canal PWM que genera el reloj de la cámara
  c.ledc_timer   = LEDC_TIMER_0;            // Temporizador de ese PWM
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;   // Pines de datos de la imagen
  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;               // Pines de reloj y sincronía
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;           // Pines del bus de configuración
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;               // Pin de encendido
  c.pin_reset = RESET_GPIO_NUM;             // Pin de reset (no usado)
  c.xclk_freq_hz = 10000000;                // Reloj de 10 MHz: más estable que 20 MHz en muchos ESP32-CAM
  c.pixel_format = PIXFORMAT_JPEG;          // La cámara entrega fotos ya comprimidas en JPEG
  c.frame_size = TAMANO_IMAGEN;             // Resolución elegida en la sección de CONFIGURACIÓN
  c.jpeg_quality = CALIDAD_JPEG;            // Compresión elegida en la sección de CONFIGURACIÓN
  c.fb_count = 2;                           // 2 buffers: mientras uno se envía, el otro captura
  c.fb_location = CAMERA_FB_IN_PSRAM;       // Guarda las fotos en la PSRAM (memoria extra de 4 MB)
  c.grab_mode = CAMERA_GRAB_LATEST;         // Entrega siempre la foto más reciente (menos retraso)

  if (esp_camera_init(&c) != ESP_OK) return false;  // Inicia la cámara; si falla, avisa

  sensor_t* s = esp_camera_sensor_get();    // Acceso a los ajustes del sensor
  s->set_vflip(s, 0);                       // Voltear vertical: pon 1 si la imagen sale de cabeza
  s->set_hmirror(s, 0);                     // Espejo horizontal: pon 1 para verte como en un espejo
  return true;                              // Todo bien
}

// =====================================================================
//  SETUP: se ejecuta UNA vez al encender o reiniciar
// =====================================================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // Desactiva el reinicio por bajo voltaje (picos del WiFi)
  Serial.begin(115200);                       // Abre el Monitor Serie a 115200 baudios

  pinMode(PIN_LED_VERDE, OUTPUT);             // El pin del LED verde será salida
  pinMode(PIN_LED_ROJO, OUTPUT);              // El pin del LED rojo será salida
  digitalWrite(PIN_LED_VERDE, LOW);           // Ambos LEDs comienzan apagados
  digitalWrite(PIN_LED_ROJO, LOW);
#if BUZZER_PASIVO                             // Si el buzzer es pasivo:
  ledcAttachChannel(PIN_BUZZER, 2000, 8, 4);  //   asigna PWM al pin (2000 Hz, 8 bits, canal 4 para no chocar con la cámara)
  ledcWriteTone(PIN_BUZZER, 0);               //   empieza en silencio
#else                                         // Si es activo:
  pinMode(PIN_BUZZER, OUTPUT);                //   el pin es una salida normal
  digitalWrite(PIN_BUZZER, LOW);              //   empieza en silencio
#endif

  colaEventos = xQueueCreate(8, sizeof(uint8_t));  // Crea la cola con espacio para 8 órdenes pendientes

  // ---------- DIAGNÓSTICO 1: ¿por qué arrancó? ----------
  delay(300);
  Serial.println();
  Serial.println("========== DIAGNOSTICO ESP32-CAM ==========");
  Serial.print("Motivo del ultimo arranque: ");
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  Serial.println("ENCENDIDO normal"); break;
    case ESP_RST_EXT:      Serial.println("Boton RST"); break;
    case ESP_RST_SW:       Serial.println("Reinicio por software"); break;
    case ESP_RST_PANIC:    Serial.println("ERROR del programa (panic) -> avisa a Claude"); break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      Serial.println("SE COLGO y se reinicio solo (watchdog) -> alimentacion/calor"); break;
    case ESP_RST_BROWNOUT: Serial.println("BAJO VOLTAJE (brownout) -> alimentacion"); break;
    default:               Serial.println("Otro"); break;
  }
  Serial.print("PSRAM detectada: ");
  Serial.println(psramFound() ? "SI" : "NO  -> en Herramientas pon PSRAM: Enabled");

  if (!iniciarCamara()) {                     // Intenta iniciar la cámara
    Serial.println("Error al iniciar la camara. Reiniciando...");
    patronError();                            // Avisa con LED rojo y pitidos
    delay(2000);                              // Espera 2 s
    ESP.restart();                            // Reinicia el ESP32 para reintentar
  }

  // ---------- DIAGNÓSTICO 2: prueba de la cámara SIN WiFi ----------
  int buenas = 0;
  size_t tamTotal = 0;
  unsigned long t0 = millis();
  for (int i = 0; i < 20; i++) {              // Intenta tomar 20 fotos seguidas
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) { buenas++; tamTotal += fb->len; esp_camera_fb_return(fb); }
  }
  float seg = (millis() - t0) / 1000.0;
  Serial.printf("Prueba de camara: %d/20 fotos OK, %.1f fotos/s, %u bytes por foto\n",
                buenas, buenas / seg, buenas ? (unsigned)(tamTotal / buenas) : 0);
  if (buenas < 20) Serial.println("  -> La camara falla incluso sin WiFi: revisa el cable plano y la alimentacion");

  WiFi.mode(WIFI_AP);                         // Modo punto de acceso: el ESP32 crea su propia red
  WiFi.softAP(AP_NOMBRE, AP_CLAVE, CANAL_WIFI, 0, 2);  // Red, clave, canal, visible, máximo 2 dispositivos
  WiFi.setSleep(false);                       // Desactiva el ahorro de energía del WiFi (video más fluido)
  WiFi.setTxPower(WIFI_POWER_19_5dBm);        // Potencia de transmisión al máximo (señal más fuerte)
  Serial.print("Red WiFi creada: ");
  Serial.println(AP_NOMBRE);
  Serial.print("IP fija: ");
  Serial.println(WiFi.softAPIP());            // Siempre 192.168.4.1
  Serial.print("Stream: http://");
  Serial.print(WiFi.softAPIP());
  Serial.println(":81/stream");

  iniciarServidores();                        // Arranca los servidores de órdenes y de video
  patronInicio();                             // Parpadeo + bips: "estoy listo"
  Serial.println("Listo. Cada 3 s se mostrara una linea [ESTADO].");
  Serial.println("===========================================");
}

// =====================================================================
//  LOOP: se repite sin parar después de setup()
// =====================================================================
void loop() {
  // ---------- DIAGNÓSTICO 3: estado cada 3 segundos ----------
  if (millis() - tEstado >= 3000) {
    float fps = (fotosEnviadas - fotosAntes) / ((millis() - tEstado) / 1000.0);
    fotosAntes = fotosEnviadas;
    tEstado = millis();
    Serial.printf("[ESTADO] t=%lus | video: %s | %.1f fotos/s | fallas camara: %lu | dispositivos WiFi: %d | RAM libre: %u | PSRAM libre: %u\n",
                  millis() / 1000, clienteVideo ? "SI" : "no", fps, (unsigned long)capturasFallidas,
                  WiFi.softAPgetStationNum(), ESP.getFreeHeap(), ESP.getFreePsram());
  }

  uint8_t ev;                                                  // Aquí se guardará la orden recibida
  if (xQueueReceive(colaEventos, &ev, pdMS_TO_TICKS(500)) == pdTRUE) {  // Espera hasta 500 ms por una orden
    switch (ev) {                                              // Según la orden...
      case EV_OK:    patronOK();     break;                    //   correcta
      case EV_ERROR: patronError();  break;                    //   incorrecta
      case EV_DONE:  patronFin();    break;                    //   serie completa
      case EV_START: patronInicio(); break;                    //   inicio
    }
  }
}
