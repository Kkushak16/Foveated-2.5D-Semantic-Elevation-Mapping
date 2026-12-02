// =============================================================================
//  Foveated ESP32 Rover controller  -  fw "foveated-esp32-rover" v1.0.0
//
//  Board : ESP32 DevKit V1 / ESP32-WROOM-32  (FQBN esp32:esp32:esp32)
//  Core  : ESP32 Arduino core 3.x / 4.x (2.x supported via LEDC guards)
//  Libs  : only libraries bundled with the ESP32 core.
//
//  HTTP (port 80, all JSON + "Access-Control-Allow-Origin: *"):
//    GET /status | /deviceInfo   telemetry JSON
//    GET /drive?left=L&right=R   L,R in -1..1  (feeds the 600 ms deadman)
//    GET /stop                   immediate stop
//    GET /                       tiny phone driving page
//  Serial (USB, 115200, newline-delimited JSON):
//    {"cmd":"drive","left":0.5,"right":0.5} {"cmd":"stop"} {"cmd":"status"}
//    {"T":1001} / {"T":130}  -> one status line (bridge handshake)
//    {"cmd":"wifi","ssid":"..","pass":".."} / {"cmd":"wifi_clear"} / {"cmd":"reboot"}
//    A status JSON line is also emitted every 250 ms.
//
//  All configuration lives in config.h.
// =============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "esp_timer.h"
#include "soc/gpio_reg.h"
#include "config.h"

#define FW_NAME    "foveated-esp32-rover"
#define FW_VERSION "1.0.0"

#if (MOTOR_DRIVER_TB6612 + MOTOR_DRIVER_L298N) != 1
#error "config.h: set exactly one of MOTOR_DRIVER_TB6612 / MOTOR_DRIVER_L298N to 1"
#endif

#define US_ENABLED   (PIN_US_TRIG >= 0 && PIN_US_ECHO >= 0)
#define ENC_L_ENABLED (PIN_ENC_LEFT >= 0)
#define ENC_R_ENABLED (PIN_ENC_RIGHT >= 0)
#define BATT_ENABLED (PIN_BATT_ADC >= 0)

// ------------------------------------------------------------------ state ----
static WebServer server(80);
static Preferences prefs;

static float    curL = 0.0f, curR = 0.0f;     // applied normalized commands
static uint32_t lastDriveMs = 0;              // last accepted drive command
static bool     otaActive = false;
static bool     lowBatt = false;
[[maybe_unused]] static uint32_t lowBattSinceMs = 0, battOkSinceMs = 0;
static float    battV = NAN;
static float    rangeCm = -1.0f;
static uint32_t restartAtMs = 0;              // pending reboot (after wifi cmd)

// Wi-Fi
static char     staSsid[33] = WIFI_SSID;
static char     staPass[65] = WIFI_PASSWORD;
static bool     staConfigured = false;        // STA connected at boot -> keep STA role
static bool     staWasConnected = false;
static bool     apActive = false;
static uint32_t staLostAtMs = 0, lastReconnectMs = 0;

// Encoders (ISR-updated). Direction comes from the commanded sign.
static volatile int32_t encLeft = 0, encRight = 0;
static volatile int8_t  encDirL = 1, encDirR = 1;

// Ultrasonic (ISR-measured echo pulse)
static volatile int64_t usRiseUs = 0, usFallUs = 0;
static volatile bool    usDone = false;
[[maybe_unused]] static bool     usWaiting = false;
[[maybe_unused]] static uint32_t usPingMs = 0;

// ------------------------------------------------------------------- ISRs ----
#if ENC_L_ENABLED
void IRAM_ATTR encLeftIsr()  { encLeft += encDirL; }
#endif
#if ENC_R_ENABLED
void IRAM_ATTR encRightIsr() { encRight += encDirR; }
#endif

#if US_ENABLED
// Read the echo pin straight from the GPIO input register (IRAM-safe).
static inline bool IRAM_ATTR echoLevel() {
#if PIN_US_ECHO < 32
  return (REG_READ(GPIO_IN_REG) >> PIN_US_ECHO) & 1;
#else
  return (REG_READ(GPIO_IN1_REG) >> (PIN_US_ECHO - 32)) & 1;
#endif
}
void IRAM_ATTR usEchoIsr() {
  int64_t t = esp_timer_get_time();
  if (echoLevel()) {
    usRiseUs = t;
  } else if (usRiseUs != 0 && !usDone) {
    usFallUs = t;
    usDone = true;
  }
}
#endif

// ----------------------------------------------------------------- motors ----
static const uint32_t PWM_MAX = (1UL << MOTOR_PWM_RES_BITS) - 1;

static void pwmSetup(int pin, int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcWrite(pin, 0);
#else
  ledcSetup(channel, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttachPin(pin, channel);
  ledcWrite(channel, 0);
#endif
}

static void pwmWrite(int pin, int channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

// Drive one H-bridge channel. cmd already clamped/deadbanded, invert applied.
static void motorWrite(int in1, int in2, int pwmPin, int ch, float cmd) {
  if (cmd == 0.0f) {
#if MOTOR_BRAKE_ON_STOP
#if MOTOR_DRIVER_TB6612
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); pwmWrite(pwmPin, ch, 0);       // short brake
#else
    digitalWrite(in1, LOW); digitalWrite(in2, LOW); pwmWrite(pwmPin, ch, PWM_MAX);   // L298N fast stop
#endif
#else
    digitalWrite(in1, LOW); digitalWrite(in2, LOW); pwmWrite(pwmPin, ch, 0);         // coast
#endif
    return;
  }
  bool fwd = cmd > 0.0f;
  uint32_t duty = (uint32_t)lroundf(fabsf(cmd) * MOTOR_MAX_DUTY * (float)PWM_MAX);
  if (duty > PWM_MAX) duty = PWM_MAX;
  digitalWrite(in1, fwd ? HIGH : LOW);
  digitalWrite(in2, fwd ? LOW : HIGH);
  pwmWrite(pwmPin, ch, duty);
}

static float shapeCmd(float c) {
  if (!isfinite(c)) return 0.0f;
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  if (fabsf(c) < MOTOR_DEADBAND) c = 0.0f;
  return c;
}

static void applyMotors(float l, float r) {
  curL = shapeCmd(l);
  curR = shapeCmd(r);
  if (curL > 0) encDirL = 1; else if (curL < 0) encDirL = -1;   // keep last dir while coasting
  if (curR > 0) encDirR = 1; else if (curR < 0) encDirR = -1;
  motorWrite(PIN_LEFT_IN1,  PIN_LEFT_IN2,  PIN_LEFT_PWM,  0, LEFT_MOTOR_INVERT  ? -curL : curL);
  motorWrite(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_PWM, 1, RIGHT_MOTOR_INVERT ? -curR : curR);
}

static void stopMotors() { applyMotors(0.0f, 0.0f); }

static void motorsInit() {
#if MOTOR_DRIVER_TB6612 && (PIN_MOTOR_STBY >= 0)
  pinMode(PIN_MOTOR_STBY, OUTPUT);
  digitalWrite(PIN_MOTOR_STBY, LOW);            // keep driver asleep while configuring
#endif
  const int outs[] = {PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_RIGHT_IN1, PIN_RIGHT_IN2};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmSetup(PIN_LEFT_PWM, 0);
  pwmSetup(PIN_RIGHT_PWM, 1);
  stopMotors();
#if MOTOR_DRIVER_TB6612 && (PIN_MOTOR_STBY >= 0)
  digitalWrite(PIN_MOTOR_STBY, HIGH);           // enabled, but commanded to 0
#endif
}

// Accepts a drive request. Returns false if refused (low battery / OTA).
static bool requestDrive(float l, float r) {
  lastDriveMs = millis();
  if (lowBatt || otaActive) { stopMotors(); return false; }
  applyMotors(l, r);
  return true;
}

// ---------------------------------------------------------------- sensors ----
static void sensorsInit() {
#if ENC_L_ENABLED
  pinMode(PIN_ENC_LEFT, INPUT);    // 34-39 have no internal pull-ups
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT), encLeftIsr, RISING);
#endif
#if ENC_R_ENABLED
  pinMode(PIN_ENC_RIGHT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT), encRightIsr, RISING);
#endif
#if US_ENABLED
  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), usEchoIsr, CHANGE);
#endif
#if BATT_ENABLED
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATT_ADC, ADC_11db);
#endif
}

static void ultrasonicTask(uint32_t now) {
#if US_ENABLED
  if (usWaiting) {
    if (usDone) {
      int64_t dt = usFallUs - usRiseUs;
      float cm = (float)dt * 0.01715f;              // (343 m/s / 2) in cm/us
      rangeCm = (dt > 0 && dt <= (int64_t)US_TIMEOUT_US && cm >= 2.0f && cm <= 400.0f) ? cm : -1.0f;
      usWaiting = false;
    } else if (now - usPingMs > US_TIMEOUT_US / 1000UL) {
      rangeCm = -1.0f;                                // no echo in 25 ms
      usWaiting = false;
    }
  }
  if (!usWaiting && now - usPingMs >= US_PERIOD_MS) {
    usRiseUs = 0; usFallUs = 0; usDone = false;
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);
    usPingMs = now;
    usWaiting = true;
  }
#else
  (void)now;
#endif
}

static void batteryTask(uint32_t now) {
#if BATT_ENABLED
  static uint32_t lastMs = 0;
  if (now - lastMs < 100) return;
  lastMs = now;
  uint32_t sum = 0;
  const int N = 8;
  for (int i = 0; i < N; i++) sum += analogReadMilliVolts(PIN_BATT_ADC);
  float v = (sum / (float)N) / 1000.0f * ((BATT_R1_OHMS + BATT_R2_OHMS) / BATT_R2_OHMS) * BATT_CAL;
  battV = isnan(battV) ? v : battV + 0.3f * (v - battV);   // light EMA

  bool present = battV >= BATT_PRESENT_MIN_V;             // ~0 V = bench/USB without pack
  if (present && battV < LOW_BATT_CUTOFF_V) {
    battOkSinceMs = 0;
    if (lowBattSinceMs == 0) lowBattSinceMs = now ? now : 1;
    if (!lowBatt && now - lowBattSinceMs > LOW_BATT_HOLD_MS) {
      lowBatt = true;
      stopMotors();
      Serial.printf("[rover] LOW BATTERY %.2f V < %.2f V - motion disabled\n", battV, LOW_BATT_CUTOFF_V);
    }
  } else {
    lowBattSinceMs = 0;
    if (lowBatt && (!present || battV > LOW_BATT_CUTOFF_V + LOW_BATT_RECOVER_V)) {
      if (battOkSinceMs == 0) battOkSinceMs = now ? now : 1;
      if (now - battOkSinceMs > LOW_BATT_HOLD_MS) {
        lowBatt = false;
        battOkSinceMs = 0;
        Serial.println("[rover] battery recovered - motion enabled");
      }
    } else {
      battOkSinceMs = 0;
    }
  }
#else
  (void)now;
#endif
}

// ----------------------------------------------------------------- status ----
static bool staUp() { return WiFi.status() == WL_CONNECTED; }

static String currentIp() {
  if (staUp()) return WiFi.localIP().toString();
  if (apActive) return WiFi.softAPIP().toString();
  return String("0.0.0.0");
}

static size_t buildStatus(char *buf, size_t n) {
  uint32_t now = millis();
  bool sta = staUp();
  char vbuf[16];
  if (BATT_ENABLED && !isnan(battV)) snprintf(vbuf, sizeof vbuf, "%.2f", battV);
  else strcpy(vbuf, "null");
  int32_t l = encLeft, r = encRight;
  int len = snprintf(buf, n,
    "{\"fw\":\"" FW_NAME "\",\"ver\":\"" FW_VERSION "\",\"ip\":\"%s\",\"mode\":\"%s\","
    "\"rssi\":%d,\"uptime_ms\":%lu,\"v\":%s,\"range_cm\":%.1f,\"left\":%ld,\"right\":%ld,"
    "\"tpr\":%d,\"wheel_d_m\":%.4f,\"track_m\":%.4f,\"armed\":%s,\"cmd_age_ms\":%lu,"
    "\"l\":%.3f,\"r\":%.3f,\"low_batt\":%s}",
    currentIp().c_str(), (sta || !apActive) ? "sta" : "ap",
    sta ? (int)WiFi.RSSI() : 0, (unsigned long)now, vbuf, rangeCm, (long)l, (long)r,
    (int)ENC_TICKS_PER_REV, (double)WHEEL_DIAMETER_M, (double)TRACK_WIDTH_M,
    otaActive ? "false" : "true", (unsigned long)(now - lastDriveMs),
    curL, curR, lowBatt ? "true" : "false");
  return len < 0 ? 0 : (size_t)len;
}

// ------------------------------------------------------------------- HTTP ----
static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Foveated Rover</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:12px;text-align:center;touch-action:none;user-select:none}
#g{display:grid;grid-template-columns:repeat(3,90px);gap:10px;justify-content:center;margin:16px 0}
button{height:90px;font-size:28px;border:0;border-radius:14px;background:#2a6;color:#fff}
#s{background:#c33}pre{text-align:left;font-size:12px;background:#222;padding:8px;border-radius:8px;white-space:pre-wrap}
</style></head><body><h3>Foveated Rover</h3>
<label>Speed <input id="sp" type="range" min="0.2" max="1" step="0.05" value="0.5"></label>
<div id="g"><span></span><button data-l="1" data-r="1">&#9650;</button><span></span>
<button data-l="-0.6" data-r="0.6">&#9664;</button><button id="s">&#9632;</button>
<button data-l="0.6" data-r="-0.6">&#9654;</button><span></span>
<button data-l="-1" data-r="-1">&#9660;</button><span></span></div><pre id="st">...</pre>
<script>
let t=null,c=null;const sp=document.getElementById('sp');
function send(){if(c)fetch('/drive?left='+(c[0]*sp.value).toFixed(3)+'&right='+(c[1]*sp.value).toFixed(3)).catch(()=>{});}
function halt(){if(t){clearInterval(t);t=null;}c=null;fetch('/stop').catch(()=>{});}
document.querySelectorAll('button[data-l]').forEach(b=>{
b.addEventListener('pointerdown',e=>{e.preventDefault();halt();c=[+b.dataset.l,+b.dataset.r];send();t=setInterval(send,150);});
['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,()=>{if(c)halt();}));});
document.getElementById('s').addEventListener('pointerdown',halt);
window.addEventListener('blur',halt);document.addEventListener('visibilitychange',halt);
setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{document.getElementById('st').textContent=JSON.stringify(j,null,1);}).catch(()=>{}),1000);
</script></body></html>)HTML";

static void sendJson(int code, const char *body) {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

static void handleStatus() {
  char buf[512];
  buildStatus(buf, sizeof buf);
  sendJson(200, buf);
}

// Strict float parse: whole string must be a finite number.
static bool parseFloatArg(const String &s, float &out) {
  const char *p = s.c_str();
  char *end = nullptr;
  out = strtof(p, &end);
  if (end == p) return false;
  while (*end == ' ') end++;
  return *end == '\0' && isfinite(out);
}

static void handleDrive() {
  float l, r;
  if (!server.hasArg("left") || !server.hasArg("right") ||
      !parseFloatArg(server.arg("left"), l) || !parseFloatArg(server.arg("right"), r)) {
    sendJson(400, "{\"ok\":false,\"error\":\"need numeric left and right in -1..1\"}");
    return;
  }
  bool ok = requestDrive(l, r);
  char buf[128];
  if (ok) snprintf(buf, sizeof buf, "{\"ok\":true,\"l\":%.3f,\"r\":%.3f}", curL, curR);
  else snprintf(buf, sizeof buf, "{\"ok\":false,\"error\":\"%s\",\"l\":0.000,\"r\":0.000}",
                lowBatt ? "low_batt" : "ota");
  sendJson(200, buf);
}

static void handleStop() {
  stopMotors();
  sendJson(200, "{\"ok\":true}");
}

static void handleRoot() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send_P(200, "text/html", INDEX_HTML);
}

static void handleNotFound() {
  if (server.method() == HTTP_OPTIONS) {          // CORS preflight
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers", "*");
    server.sendHeader("Access-Control-Allow-Private-Network", "true");
    server.sendHeader("Access-Control-Max-Age", "600");
    server.send(204);
    return;
  }
  sendJson(404, "{\"ok\":false,\"error\":\"not found\"}");
}

static void httpInit() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/deviceInfo", HTTP_GET, handleStatus);
  server.on("/drive", HTTP_GET, handleDrive);
  server.on("/stop", HTTP_GET, handleStop);
  server.onNotFound(handleNotFound);
  server.begin();
}

// ------------------------------------------------------------------ Wi-Fi ----
static void startAp() {
  WiFi.mode(staConfigured ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL);
  apActive = true;
  Serial.printf("[rover] AP \"%s\" (pass \"%s\") -> http://%s/  or http://" HOSTNAME ".local/\n",
                AP_SSID, AP_PASSWORD, WiFi.softAPIP().toString().c_str());
}

static void stopAp() {
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apActive = false;
  Serial.println("[rover] STA back - fallback AP closed");
}

static void ledSet(bool on) {
#if PIN_STATUS_LED >= 0
  digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
#else
  (void)on;
#endif
}

static void wifiInit() {
  prefs.begin("rover", true);
  String s = prefs.getString("ssid", ""), p = prefs.getString("pass", "");
  prefs.end();
  if (s.length()) {                       // NVS credentials override config.h
    strlcpy(staSsid, s.c_str(), sizeof staSsid);
    strlcpy(staPass, p.c_str(), sizeof staPass);
  }
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  if (strlen(staSsid)) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(staSsid, staPass);
    Serial.printf("[rover] connecting to \"%s\"", staSsid);
    uint32_t t0 = millis();
    while (!staUp() && millis() - t0 < WIFI_CONNECT_TIMEOUT_MS) {
      ledSet((millis() / 100) & 1);
      delay(100);
      Serial.print('.');
    }
    Serial.println();
  }
  if (staUp()) {
    staConfigured = true;
    staWasConnected = true;
    WiFi.setSleep(false);                 // lower latency for driving
    Serial.printf("[rover] STA connected, IP %s  RSSI %d dBm -> http://%s/  or http://" HOSTNAME ".local/\n",
                  WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), WiFi.localIP().toString().c_str());
  } else {
    if (strlen(staSsid)) Serial.println("[rover] STA failed - starting fallback AP");
    WiFi.disconnect(true);
    staConfigured = false;
    startAp();
  }

  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addServiceTxt("http", "tcp", "fw", FW_NAME);
    MDNS.enableArduino(3232, strlen(OTA_PASSWORD) > 0);
  } else {
    Serial.println("[rover] mDNS start failed");
  }
}

static void wifiTask(uint32_t now) {
  if (!staConfigured) return;             // pure AP mode: nothing to supervise
  bool up = staUp();
  if (!up && staWasConnected) {
    staWasConnected = false;
    staLostAtMs = now;
    lastReconnectMs = now;
    stopMotors();
    Serial.println("[rover] Wi-Fi STA lost - motors stopped, reconnecting");
  } else if (up && !staWasConnected) {
    staWasConnected = true;
    Serial.printf("[rover] Wi-Fi STA reconnected, IP %s\n", WiFi.localIP().toString().c_str());
    if (apActive) stopAp();
  }
  if (!up) {
    if (now - lastReconnectMs > 5000) {
      lastReconnectMs = now;
      WiFi.reconnect();
    }
    if (STA_LOST_AP_FALLBACK_MS > 0 && !apActive && now - staLostAtMs > STA_LOST_AP_FALLBACK_MS) {
      Serial.println("[rover] STA down too long - opening fallback AP too");
      startAp();
    }
  }
}

static void ledTask(uint32_t now) {
  if (staUp()) ledSet(true);                             // solid: on network
  else if (apActive) ledSet((now / 500) & 1);            // slow blink: AP mode
  else ledSet((now / 100) & 1);                          // fast blink: reconnecting
}

// ---------------------------------------------------------------- OTA -------
static void otaInit() {
  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setMdnsEnabled(false);       // we run mDNS ourselves (enableArduino above)
  if (strlen(OTA_PASSWORD)) ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { otaActive = true; stopMotors(); Serial.println("[rover] OTA start - motors locked"); });
  ArduinoOTA.onEnd([]() { Serial.println("[rover] OTA done"); });
  ArduinoOTA.onError([](ota_error_t e) { otaActive = false; stopMotors(); Serial.printf("[rover] OTA error %d\n", (int)e); });
  ArduinoOTA.begin();
}

// ------------------------------------------------------------ serial JSON ---
// Returns pointer just after  "key"<ws>:<ws>  or nullptr.
static const char *jsonValue(const char *s, const char *key) {
  char pat[24];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  size_t pl = strlen(pat);
  for (const char *p = strstr(s, pat); p; p = strstr(p + 1, pat)) {
    const char *q = p + pl;
    while (*q == ' ' || *q == '\t') q++;
    if (*q != ':') continue;
    q++;
    while (*q == ' ' || *q == '\t') q++;
    return q;
  }
  return nullptr;
}

static bool jsonNum(const char *s, const char *key, float &out) {
  const char *q = jsonValue(s, key);
  if (!q) return false;
  if (*q == '"') q++;                     // tolerate "0.5"
  char *end = nullptr;
  out = strtof(q, &end);
  return end != q && isfinite(out);
}

static bool jsonStr(const char *s, const char *key, char *out, size_t n) {
  const char *q = jsonValue(s, key);
  if (!q || *q != '"' || n == 0) return false;
  q++;
  size_t i = 0;
  while (*q && *q != '"' && i + 1 < n) {
    if (*q == '\\' && q[1]) q++;
    out[i++] = *q++;
  }
  out[i] = '\0';
  return *q == '"';
}

static void printStatusLine() {
  char buf[512];
  buildStatus(buf, sizeof buf);
  Serial.println(buf);
}

static void handleSerialLine(const char *line) {
  float t;
  if (jsonNum(line, "T", t) && (lroundf(t) == 1001 || lroundf(t) == 130)) {
    printStatusLine();                    // bridge handshake probe
    return;
  }
  char cmd[16];
  if (!jsonStr(line, "cmd", cmd, sizeof cmd)) return;
  if (!strcmp(cmd, "drive")) {
    float l, r;
    if (jsonNum(line, "left", l) && jsonNum(line, "right", r)) requestDrive(l, r);
    else Serial.println("{\"ok\":false,\"error\":\"need numeric left and right\"}");
  } else if (!strcmp(cmd, "stop")) {
    stopMotors();
  } else if (!strcmp(cmd, "status")) {
    printStatusLine();
  } else if (!strcmp(cmd, "wifi")) {
    char ssid[33], pass[65] = "";
    if (!jsonStr(line, "ssid", ssid, sizeof ssid) || !ssid[0]) {
      Serial.println("{\"ok\":false,\"error\":\"need ssid\"}");
      return;
    }
    jsonStr(line, "pass", pass, sizeof pass);
    prefs.begin("rover", false);
    prefs.putString("ssid", ssid);
    prefs.putString("pass", pass);
    prefs.end();
    Serial.println("{\"ok\":true,\"msg\":\"wifi saved, rebooting\"}");
    stopMotors();
    restartAtMs = millis() + 300;
  } else if (!strcmp(cmd, "wifi_clear")) {
    prefs.begin("rover", false);
    prefs.clear();
    prefs.end();
    Serial.println("{\"ok\":true,\"msg\":\"wifi cleared, rebooting\"}");
    stopMotors();
    restartAtMs = millis() + 300;
  } else if (!strcmp(cmd, "reboot")) {
    stopMotors();
    restartAtMs = millis() + 100;
  }
}

static void serialTask() {
  static char buf[256];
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
      overflow = true;                    // drop over-long line
    }
  }
}

// ------------------------------------------------------------- setup/loop ---
void setup() {
  motorsInit();                           // FIRST: motors stopped before anything else
#if PIN_STATUS_LED >= 0
  pinMode(PIN_STATUS_LED, OUTPUT);
  ledSet(false);
#endif
  Serial.setTxBufferSize(1024);           // status lines must not block loop()
  Serial.begin(SERIAL_BAUD);
  delay(50);
  Serial.println();
  Serial.println("[rover] " FW_NAME " v" FW_VERSION " booting");
  sensorsInit();
  wifiInit();
  otaInit();
  httpInit();
  lastDriveMs = millis();
  Serial.printf("[rover] ready. IP %s  mode %s\n", currentIp().c_str(), staUp() ? "sta" : "ap");
}

void loop() {
  uint32_t now = millis();

  ArduinoOTA.handle();
  server.handleClient();
  serialTask();

  now = millis();
  // Deadman: no drive command (HTTP or serial) within DEADMAN_MS -> stop.
  if ((curL != 0.0f || curR != 0.0f) && now - lastDriveMs > DEADMAN_MS) stopMotors();

  wifiTask(now);
  batteryTask(now);
  ultrasonicTask(now);
  ledTask(now);

  static uint32_t lastStatusMs = 0;
  if (now - lastStatusMs >= SERIAL_STATUS_MS) {
    lastStatusMs = now;
    printStatusLine();
  }

  if (restartAtMs && (int32_t)(now - restartAtMs) >= 0) {
    stopMotors();
    Serial.flush();
    ESP.restart();
  }
  delay(1);                               // let the idle task run
}
