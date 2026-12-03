// =============================================================================
//  Foveated ESP32-CAM live video  -  fw "foveated-esp32-cam" v1.0.0
//
//  Board : AI-Thinker ESP32-CAM  (FQBN esp32:esp32:esp32cam, PartitionScheme=huge_app)
//  Libs  : only what ships with the ESP32 Arduino core (esp_camera, esp_http_server).
//
//  Port 80 : GET /          small viewer page
//            GET /capture   single JPEG
//            GET /status    {"fw":"foveated-esp32-cam","ver":"1.0.0","ip":..,"rssi":..,"framesize":"VGA","fps":..}
//            GET /flash?on=1|0   flash LED (GPIO4), OFF at boot
//  Port 81 : GET /stream    multipart/x-mixed-replace;boundary=frame  (MJPEG)
//  All responses carry "Access-Control-Allow-Origin: *".
//  Serial (115200): {"cmd":"wifi","ssid":"..","pass":".."} / {"cmd":"wifi_clear"} / {"cmd":"status"}
// =============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "config.h"

#define FW_NAME    "foveated-esp32-cam"
#define FW_VERSION "1.0.0"

// AI-Thinker ESP32-CAM pin map
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

static httpd_handle_t ctrlHttpd = nullptr;
static httpd_handle_t streamHttpd = nullptr;
static Preferences prefs;

static char     staSsid[33] = WIFI_SSID;
static char     staPass[65] = WIFI_PASSWORD;
static bool     apMode = false;
static bool     cameraOk = false;
static bool     flashOn = false;
static volatile float    streamFps = 0.0f;
static volatile uint32_t lastFrameMs = 0;
static uint32_t restartAtMs = 0;

static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
static const char *STREAM_BOUNDARY = "\r\n--frame\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %d.%06d\r\n\r\n";

// ----------------------------------------------------------------- camera ----
static bool cameraInit() {
  // The camera driver logs "cam_hal: FB-OVF" for every dropped frame. At 115200 baud
  // that flood (thousands of lines a second) starves the CPU and Wi-Fi, which shows up
  // as a frozen, black or half-grey stream. Keep only real errors from the driver.
  esp_log_level_set("cam_hal", ESP_LOG_ERROR);
  esp_log_level_set("camera", ESP_LOG_WARN);
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = CAM_XCLK_HZ;
  c.pixel_format = PIXFORMAT_JPEG;
  if (psramFound()) {
    c.frame_size = CAM_FRAMESIZE;
    c.jpeg_quality = CAM_JPEG_QUALITY;
    c.fb_count = CAM_FB_COUNT;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAM_GRAB_LATEST ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  } else {
    c.frame_size = CAM_FRAMESIZE_NOPSRAM;
    c.jpeg_quality = CAM_JPEG_QUALITY_NOPSRAM;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("[cam] camera init failed 0x%x (check ribbon cable / 5 V supply)\n", (unsigned)err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
  }
  Serial.printf("[cam] camera ok, PSRAM %s\n", psramFound() ? "yes" : "NO (reduced settings)");
  return true;
}

static const char *frameSizeName() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return "NONE";
  switch (s->status.framesize) {
    case FRAMESIZE_QQVGA: return "QQVGA";
    case FRAMESIZE_QCIF:  return "QCIF";
    case FRAMESIZE_HQVGA: return "HQVGA";
    case FRAMESIZE_QVGA:  return "QVGA";
    case FRAMESIZE_CIF:   return "CIF";
    case FRAMESIZE_HVGA:  return "HVGA";
    case FRAMESIZE_VGA:   return "VGA";
    case FRAMESIZE_SVGA:  return "SVGA";
    case FRAMESIZE_XGA:   return "XGA";
    case FRAMESIZE_HD:    return "HD";
    case FRAMESIZE_SXGA:  return "SXGA";
    case FRAMESIZE_UXGA:  return "UXGA";
    default:              return "OTHER";
  }
}

static void setFlash(bool on) {
  flashOn = on;
  digitalWrite(PIN_FLASH_LED, on ? HIGH : LOW);
}

// ------------------------------------------------------------------- HTTP ----
static void cors(httpd_req_t *req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

static esp_err_t sendJson(httpd_req_t *req, const char *body) {
  cors(req);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t optionsHandler(httpd_req_t *req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Private-Network", "true");
  httpd_resp_set_status(req, "204 No Content");
  return httpd_resp_send(req, nullptr, 0);
}

static String currentIp() {
  return apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char buf[320];
  float fps = (millis() - lastFrameMs < 2000) ? streamFps : 0.0f;
  String ip = currentIp();
  snprintf(buf, sizeof buf,
           "{\"fw\":\"" FW_NAME "\",\"ver\":\"" FW_VERSION "\",\"ip\":\"%s\",\"rssi\":%d,"
           "\"framesize\":\"%s\",\"fps\":%.1f,\"mode\":\"%s\",\"camera_ok\":%s,\"psram\":%s,"
           "\"flash\":%s,\"uptime_ms\":%lu,\"stream_url\":\"http://%s:%d/stream\"}",
           ip.c_str(), apMode ? 0 : (int)WiFi.RSSI(), frameSizeName(), fps,
           apMode ? "ap" : "sta", cameraOk ? "true" : "false", psramFound() ? "true" : "false",
           flashOn ? "true" : "false", (unsigned long)millis(), ip.c_str(), STREAM_PORT);
  return sendJson(req, buf);
}

static esp_err_t captureHandler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    cors(req);
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  cors(req);
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  esp_err_t res;
  if (fb->format == PIXFORMAT_JPEG) {
    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
  } else {
    uint8_t *jpg = nullptr;
    size_t jlen = 0;
    bool ok = frame2jpg(fb, 80, &jpg, &jlen);
    esp_camera_fb_return(fb);
    if (!ok) { httpd_resp_send_500(req); return ESP_FAIL; }
    res = httpd_resp_send(req, (const char *)jpg, jlen);
    free(jpg);
  }
  return res;
}

static esp_err_t flashHandler(httpd_req_t *req) {
  char q[32], v[8];
  bool on = false;
  if (httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK &&
      httpd_query_key_value(q, "on", v, sizeof v) == ESP_OK) {
    on = (v[0] == '1' || v[0] == 't');
  }
  setFlash(on);
  return sendJson(req, on ? "{\"ok\":true,\"flash\":1}" : "{\"ok\":true,\"flash\":0}");
}

static const char INDEX_HTML[] = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Foveated Cam</title>
<style>body{background:#111;color:#eee;font-family:sans-serif;text-align:center;margin:0;padding:10px}
img{max-width:100%;border-radius:8px}a{color:#6cf}</style></head><body>
<h3>Foveated Cam</h3><img id="v" alt="stream"><p id="s">...</p>
<p><a href="/capture">capture</a> | <a href="#" onclick="fetch('/flash?on=1');return false">flash on</a> |
<a href="#" onclick="fetch('/flash?on=0');return false">flash off</a></p>
<script>const u='http://'+location.hostname+':81/stream';document.getElementById('v').src=u;
setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{document.getElementById('s').textContent=
j.framesize+'  '+j.fps+' fps  RSSI '+j.rssi+'  '+u}).catch(()=>{}),1000);</script></body></html>)HTML";

static esp_err_t indexHandler(httpd_req_t *req) {
  cors(req);
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t streamHandler(httpd_req_t *req) {
  char part[128];
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "X-Framerate", "60");

  uint32_t windowStart = millis();
  uint32_t frames = 0;
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("[cam] frame capture failed");
      res = ESP_FAIL;
      break;
    }
    uint8_t *jpg = fb->buf;
    size_t jlen = fb->len;
    bool converted = false;
    if (fb->format != PIXFORMAT_JPEG) {
      if (!frame2jpg(fb, 80, &jpg, &jlen)) { esp_camera_fb_return(fb); res = ESP_FAIL; break; }
      converted = true;
    }
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hlen = snprintf(part, sizeof part, STREAM_PART, (unsigned)jlen,
                             (int)fb->timestamp.tv_sec, (int)fb->timestamp.tv_usec);
      res = httpd_resp_send_chunk(req, part, hlen);
    }
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)jpg, jlen);
    if (converted) free(jpg);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;                  // client went away

    frames++;
    uint32_t now = millis();
    lastFrameMs = now;
    if (now - windowStart >= 1000) {
      streamFps = frames * 1000.0f / (now - windowStart);
      frames = 0;
      windowStart = now;
    }
  }
  return res;
}

static void registerUri(httpd_handle_t h, const char *uri, httpd_method_t m, esp_err_t (*fn)(httpd_req_t *)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = m;
  u.handler = fn;
  u.user_ctx = nullptr;
  httpd_register_uri_handler(h, &u);
}

static void httpInit() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = HTTP_PORT;
  cfg.max_uri_handlers = 12;
  cfg.lru_purge_enable = true;
  if (httpd_start(&ctrlHttpd, &cfg) == ESP_OK) {
    registerUri(ctrlHttpd, "/", HTTP_GET, indexHandler);
    registerUri(ctrlHttpd, "/capture", HTTP_GET, captureHandler);
    registerUri(ctrlHttpd, "/status", HTTP_GET, statusHandler);
    registerUri(ctrlHttpd, "/flash", HTTP_GET, flashHandler);
    registerUri(ctrlHttpd, "/capture", HTTP_OPTIONS, optionsHandler);
    registerUri(ctrlHttpd, "/status", HTTP_OPTIONS, optionsHandler);
    registerUri(ctrlHttpd, "/flash", HTTP_OPTIONS, optionsHandler);
  } else {
    Serial.println("[cam] HTTP server (80) failed to start");
  }

  cfg.server_port = STREAM_PORT;
  cfg.ctrl_port += 1;                          // each httpd instance needs its own ctrl port
  if (httpd_start(&streamHttpd, &cfg) == ESP_OK) {
    registerUri(streamHttpd, "/stream", HTTP_GET, streamHandler);
    registerUri(streamHttpd, "/stream", HTTP_OPTIONS, optionsHandler);
  } else {
    Serial.println("[cam] stream server (81) failed to start");
  }
}

// ------------------------------------------------------------------ Wi-Fi ----
static void wifiInit() {
  prefs.begin("cam", true);
  String s = prefs.getString("ssid", ""), p = prefs.getString("pass", "");
  prefs.end();
  if (s.length()) {
    strlcpy(staSsid, s.c_str(), sizeof staSsid);
    strlcpy(staPass, p.c_str(), sizeof staPass);
  }
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  if (strlen(staSsid)) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(staSsid, staPass);
    Serial.printf("[cam] connecting to \"%s\"", staSsid);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_CONNECT_TIMEOUT_MS) {
      delay(250);
      Serial.print('.');
    }
    Serial.println();
  }
  if (WiFi.status() == WL_CONNECTED) {
    apMode = false;
  } else {
    if (strlen(staSsid)) Serial.println("[cam] STA failed - starting fallback AP");
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
    WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL);
    apMode = true;
    Serial.printf("[cam] AP \"%s\" (pass \"%s\")\n", AP_SSID, AP_PASSWORD);
  }
  WiFi.setSleep(false);                        // big latency win for streaming
  applyTxPower();
  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", HTTP_PORT);
    MDNS.addServiceTxt("http", "tcp", "fw", FW_NAME);
  }
}

// ------------------------------------------------------------ serial cmds ---
static bool jsonStr(const char *s, const char *key, char *out, size_t n) {
  char pat[24];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  const char *q = strstr(s, pat);
  if (!q || n == 0) return false;
  q += strlen(pat);
  while (*q == ' ' || *q == ':' || *q == '\t') q++;
  if (*q != '"') return false;
  q++;
  size_t i = 0;
  while (*q && *q != '"' && i + 1 < n) {
    if (*q == '\\' && q[1]) q++;
    out[i++] = *q++;
  }
  out[i] = '\0';
  return *q == '"';
}

static void printStatus() {
  String ip = currentIp();
  Serial.printf("{\"fw\":\"" FW_NAME "\",\"ver\":\"" FW_VERSION "\",\"ip\":\"%s\",\"mode\":\"%s\","
                "\"framesize\":\"%s\",\"stream_url\":\"http://%s:%d/stream\"}\n",
                ip.c_str(), apMode ? "ap" : "sta", frameSizeName(), ip.c_str(), STREAM_PORT);
}

// Wi-Fi transmit power in quarter-dBm (e.g. 34 = 8.5 dBm, 78 = 19.5 dBm). 0 = core default.
// Full power makes the ESP32-CAM's supply sag on weak USB adapters, which shows up as
// a stream that crawls (a few KB/s) even with a strong signal. Lower power often fixes it.
static int txPowerQdbm() {
  prefs.begin("cam", true);
  int q = prefs.getInt("txp", CAM_WIFI_TX_QDBM);
  prefs.end();
  return q;
}

static void applyTxPower() {
  int q = txPowerQdbm();
  if (q > 0) {
    WiFi.setTxPower((wifi_power_t)q);
    Serial.printf("[cam] Wi-Fi TX power %.1f dBm\n", q / 4.0f);
  }
}

static void handleSerialLine(const char *line) {
  char cmd[16];
  if (!jsonStr(line, "cmd", cmd, sizeof cmd)) return;
  if (!strcmp(cmd, "status")) {
    printStatus();
  } else if (!strcmp(cmd, "wifi")) {
    char ssid[33], pass[65] = "";
    if (!jsonStr(line, "ssid", ssid, sizeof ssid) || !ssid[0]) { Serial.println("{\"ok\":false,\"error\":\"need ssid\"}"); return; }
    jsonStr(line, "pass", pass, sizeof pass);
    prefs.begin("cam", false);
    prefs.putString("ssid", ssid);
    prefs.putString("pass", pass);
    prefs.end();
    Serial.println("{\"ok\":true,\"msg\":\"wifi saved, rebooting\"}");
    restartAtMs = millis() + 300;
  } else if (!strcmp(cmd, "wifi_clear")) {
    prefs.begin("cam", false);
    prefs.clear();
    prefs.end();
    Serial.println("{\"ok\":true,\"msg\":\"wifi cleared, rebooting\"}");
    restartAtMs = millis() + 300;
  } else if (!strcmp(cmd, "reboot")) {
    restartAtMs = millis() + 100;
  } else if (!strcmp(cmd, "txpower")) {
    // {"cmd":"txpower","qdbm":34}  -> applied now and remembered across reboots
    const char *k = strstr(line, "\"qdbm\"");
    const char *c = k ? strchr(k, ':') : nullptr;
    int q = c ? atoi(c + 1) : -1;
    if (q < 0 || q > 84) { Serial.println("{\"ok\":false,\"error\":\"qdbm 0..84 (quarter dBm)\"}"); return; }
    prefs.begin("cam", false);
    prefs.putInt("txp", q);
    prefs.end();
    applyTxPower();
    Serial.printf("{\"ok\":true,\"txp_qdbm\":%d}\n", q);
  }
}

static void serialTask() {
  static char buf[192];
  static size_t len = 0;
  static bool overflow = false;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len && !overflow) { buf[len] = '\0'; handleSerialLine(buf); }
      len = 0;
      overflow = false;
    } else if (len + 1 < sizeof buf) {
      buf[len++] = c;
    } else {
      overflow = true;
    }
  }
}

// ------------------------------------------------------------- setup/loop ---
void setup() {
  pinMode(PIN_FLASH_LED, OUTPUT);
  setFlash(false);                             // flash LED OFF by default
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);          // active LOW -> off
  Serial.begin(115200);
  delay(50);
  Serial.println();
  Serial.println("[cam] " FW_NAME " v" FW_VERSION " booting");

  cameraOk = cameraInit();
  wifiInit();
  httpInit();
  String ip = currentIp();
  Serial.printf("[cam] ready. IP %s\n", ip.c_str());
  Serial.printf("[cam] viewer : http://%s/   or http://" HOSTNAME ".local/\n", ip.c_str());
  Serial.printf("[cam] stream : http://%s:%d/stream   or http://" HOSTNAME ".local:%d/stream\n",
                ip.c_str(), STREAM_PORT, STREAM_PORT);
}

void loop() {
  serialTask();
  uint32_t now = millis();

  // Status LED: solid = on Wi-Fi network, slow blink = AP mode, fast blink = reconnecting.
  bool up = !apMode && WiFi.status() == WL_CONNECTED;
  bool led = apMode ? ((now / 500) & 1) : (up ? true : ((now / 100) & 1));
  digitalWrite(PIN_STATUS_LED, led ? LOW : HIGH);

  static uint32_t lastTryMs = 0;
  if (!apMode && !up && now - lastTryMs > 5000) {
    lastTryMs = now;
    WiFi.reconnect();
  }
  if (restartAtMs && (int32_t)(now - restartAtMs) >= 0) {
    Serial.flush();
    ESP.restart();
  }
  delay(10);
}
