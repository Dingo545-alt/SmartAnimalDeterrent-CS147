#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <Wire.h>
#include <time.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>
#include <BH1750.h>
#include "iot_common.h"
#include "iot_display.h"
#include "iot_provision.h"
#include "iot_ca_certs.h"

// CS147 Smart Animal Deterrent (ESP32). See README.md for wiring, topics and setup.
// Camera detection starts a visit -> deterrent fires if armed -> visit ends 5 s after the last sign.

// ---------------- Settings ----------------
#define TEAM_ID "T25"

constexpr uint16_t MQTT_PORT        = 8883;     // MQTT over TLS
constexpr uint16_t MQTT_KEEPALIVE_S = 15;
constexpr uint32_t WIFI_RETRY_MS    = 20000;
constexpr uint32_t BACKOFF_START_MS = 1000;
constexpr uint32_t BACKOFF_MAX_MS   = 30000;
constexpr uint32_t STATE_PERIOD_MS  = 10000;    // publish state every 10 s

constexpr uint32_t VIB_SAMPLE_MS    = 50;       // 20 Hz
constexpr float    VIB_THRESHOLD    = 1.5f;     // m/s^2 jump = vibration
constexpr uint32_t VISIT_END_MS     = 5000;     // visit ends 5 s after last sign
constexpr uint32_t DETER_MS         = 3000;     // shortest siren
constexpr uint32_t MOTION_HOLD_MS   = 1500;     // siren stays on this long after the camera's last detection
constexpr uint32_t DISPLAY_MS       = 1000;     // OLED refresh
constexpr uint32_t SILENCE_MS       = 30UL * 60 * 1000;   // BOOT silence lasts 30 min

const char* TZ_INFO = "PST8PDT,M3.2.0,M11.1.0";  // Pacific time

// ---------------- Credentials (stored in NVS) ----------------
struct Credentials {
  String wifiSsid, wifiPass;
  String mqttHost;
  String mqttUser, mqttPass;
};
Credentials creds;
Preferences prefs;
constexpr const char* NVS_CREDS    = "creds";
constexpr const char* NVS_SETTINGS = "settings";

// ---------------- MQTT ----------------
WiFiClientSecure net;
PubSubClient mqtt(net);

const String TOPIC_STATE  = String("iot/") + TEAM_ID + "/state";
const String TOPIC_STATUS = String("iot/") + TEAM_ID + "/status";
const String TOPIC_CMD    = String("iot/") + TEAM_ID + "/cmd";
String clientId;

uint32_t backoffMs   = BACKOFF_START_MS;
uint32_t lastMqttTry = 0;
bool stateDirty      = false;  // publish state soon

// ---------------- Sensors ----------------
Adafruit_BMP280 bmp(&Wire);
Adafruit_MPU6050 mpu;
BH1750 lightMeter;
bool bmpOk = false, mpuOk = false, luxOk = false, oledOk = false;
float tempC = NAN, lux = NAN;
bool pirNow = false;
uint32_t lastVibMs = 0, vibrations = 0;

// ---------------- Schedule (saved in NVS) ----------------
enum Mode : uint8_t { MODE_OFF = 0, MODE_ON = 1, MODE_SCHEDULE = 2 };
Mode mode = MODE_ON;
uint8_t schedStart = 20, schedEnd = 6;   // armed 20:00-06:00
bool silenced = false;                   // set by BOOT button
uint32_t silencedAt = 0;

// ---------------- Visit stats (since boot) ----------------
uint16_t visitsByHour[24] = {0};   // today's visits per hour
int statsDay = -1;                 // day of year for visitsByHour
uint32_t visitsTotal = 0, visitsDone = 0, deterrentsFired = 0;
float dwellTotalS = 0;
String lastDetected = "never";

bool inVisit = false, visitDeterred = false;
uint32_t visitStartMs = 0, lastPresenceMs = 0, lastCameraMs = 0;

bool sirenOn = false;
uint32_t sirenStartMs = 0;
int sirenFreq = 0;

// ---------------- Time (NTP) ----------------

// Local time, or false until NTP syncs.
bool localNow(struct tm& t) {
  time_t now = time(nullptr);
  if (now < 1700000000) return false;   // not synced yet
  localtime_r(&now, &t);
  return true;
}

String timeText(const char* fmt) {
  struct tm t;
  if (!localNow(t)) return "t+" + String(millis() / 1000) + "s";   // uptime until synced
  char buf[32];
  strftime(buf, sizeof buf, fmt, &t);
  return String(buf);
}

// LOG,<time>,<event>,<detail>  (bridge.py saves these; detail uses ';' not ',')
void logEvent(const char* event, const String& detail) {
  Serial.print("LOG,");
  Serial.print(timeText("%Y-%m-%d %H:%M:%S"));
  Serial.print(",");
  Serial.print(event);
  Serial.print(",");
  Serial.println(detail);
}

// ---------------- Credentials ----------------

bool loadCredentials() {
  prefs.begin(NVS_CREDS, true);
  creds.wifiSsid = prefs.getString("wifi_ssid", "");
  creds.wifiPass = prefs.getString("wifi_pass", "");
  creds.mqttHost = prefs.getString("mqtt_host", "");
  creds.mqttUser = prefs.getString("mqtt_user", "");
  creds.mqttPass = prefs.getString("mqtt_pass", "");
  prefs.end();
  return creds.wifiSsid.length() > 0 && creds.mqttHost.length() > 0 &&
         creds.mqttUser.length() > 0;
}

void saveCredentials() {
  prefs.begin(NVS_CREDS, false);
  prefs.putString("wifi_ssid", creds.wifiSsid);
  prefs.putString("wifi_pass", creds.wifiPass);
  prefs.putString("mqtt_host", creds.mqttHost);
  prefs.putString("mqtt_user", creds.mqttUser);
  prefs.putString("mqtt_pass", creds.mqttPass);
  prefs.end();
}

void forgetCredentials() {
  prefs.begin(NVS_CREDS, false);
  prefs.clear();
  prefs.end();
  creds = Credentials();
  Serial.println("Credentials erased from NVS.");
}

void printCredentials() {
  Serial.print("  Wi-Fi SSID    : "); Serial.println(creds.wifiSsid);
  Serial.print("  Wi-Fi password: "); Serial.println(iotMasked(creds.wifiPass));
  Serial.print("  MQTT host     : "); Serial.println(creds.mqttHost);
  Serial.print("  MQTT username : "); Serial.println(creds.mqttUser);
  Serial.print("  MQTT password : "); Serial.println(iotMasked(creds.mqttPass));
}

#ifdef DEBUG_BUILD
// Debug builds only: print config with passwords.
void dumpConfig() {
  Serial.println("wifi_ssid=" + creds.wifiSsid);
  Serial.println("wifi_pass=" + creds.wifiPass);
  Serial.println("mqtt_host=" + creds.mqttHost);
  Serial.println("mqtt_user=" + creds.mqttUser);
  Serial.println("mqtt_pass=" + creds.mqttPass);
  Serial.println("client_id=" + clientId);
}
#endif

void runProvisioning() {
  Serial.println();
  Serial.println("=== Provisioning ===");
  Serial.println("Values are stored in this board's NVS flash, never in your source code.");
  do {
    creds.wifiSsid = iotAsk("Wi-Fi SSID:");
  } while (creds.wifiSsid.length() == 0);
  creds.wifiPass = iotAsk("Wi-Fi password (leave empty for an open network):");
  do {
    creds.mqttHost = iotCleanHost(iotAsk("MQTT host (EMQX address, e.g. abc123.ala.us-east-1.emqxsl.com):"));
  } while (creds.mqttHost.length() == 0);
  do {
    creds.mqttUser = iotAsk("MQTT username:");
  } while (creds.mqttUser.length() == 0);
  creds.mqttPass = iotAsk("MQTT password:");
  saveCredentials();
  Serial.println("Saved to NVS:");
  printCredentials();
}

// ---------------- Schedule: ON / OFF / SCHEDULE <start> <end> ----------------

void loadSettings() {
  prefs.begin(NVS_SETTINGS, true);
  mode       = (Mode)prefs.getUChar("mode", MODE_ON);
  schedStart = prefs.getUChar("start", 20);
  schedEnd   = prefs.getUChar("end", 6);
  prefs.end();
}

void saveSettings() {
  prefs.begin(NVS_SETTINGS, false);
  prefs.putUChar("mode", mode);
  prefs.putUChar("start", schedStart);
  prefs.putUChar("end", schedEnd);
  prefs.end();
}

const char* modeName() {
  return mode == MODE_ON ? "on" : (mode == MODE_OFF ? "off" : "schedule");
}

String modeText() {
  if (mode != MODE_SCHEDULE) return modeName();
  return String("schedule ") + schedStart + ":00-" + schedEnd + ":00";
}

// Can the deterrent fire right now?
bool isArmed() {
  if (silenced)         return false;
  if (mode == MODE_ON)  return true;
  if (mode == MODE_OFF) return false;
  struct tm t;
  if (!localNow(t)) return false;            // no clock yet
  const int h = t.tm_hour;
  if (schedStart < schedEnd) return h >= schedStart && h < schedEnd;
  return h >= schedStart || h < schedEnd;    // crosses midnight
}

// True if the command was valid and applied.
bool applyScheduleCommand(String cmd, const char* source) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd == "ON") {
    mode = MODE_ON;
  } else if (cmd == "OFF") {
    mode = MODE_OFF;
  } else if (cmd.startsWith("SCHEDULE")) {
    int s = -1, e = -1;
    if (sscanf(cmd.c_str(), "SCHEDULE %d %d", &s, &e) != 2 || s < 0 || s > 23 || e < 0 || e > 23) {
      Serial.println("ERR use: SCHEDULE <startHour 0-23> <endHour 0-23>");
      return false;
    }
    mode = MODE_SCHEDULE;
    schedStart = s;
    schedEnd = e;
  } else {
    Serial.println("ERR unknown command. Type HELP");
    return false;
  }
  saveSettings();
  logEvent("mode", modeText() + ";source=" + source + ";armed_now=" + (isArmed() ? "yes" : "no"));
  stateDirty = true;
  return true;
}

// Dashboard commands (iot/<TEAM_ID>/cmd).
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  char msg[32];
  if (TOPIC_CMD != topic) return;
  if (length >= sizeof msg) {                 // too long: reject instead of overflowing
    logEvent("cmd_rejected", "too_long;length=" + String(length));
    return;
  }
  memcpy(msg, payload, length);
  msg[length] = '\0';
  Serial.print("CMD from cloud: ");
  Serial.println(msg);
  applyScheduleCommand(String(msg), "cloud");
}

// ---------------- Deterrent: LED + two-tone siren (non-blocking) ----------------

void setLeds(bool on) {
  for (uint8_t pin : IoTPins::LEDS) digitalWrite(pin, on ? HIGH : LOW);
}

void startSiren() {
  sirenOn = true;
  sirenStartMs = millis();
  sirenFreq = 0;
  setLeds(true);
}

void updateSiren() {
  if (!sirenOn) return;
  const uint32_t elapsed = millis() - sirenStartMs;
  const bool motion = millis() - lastCameraMs < MOTION_HOLD_MS;
  if (elapsed >= DETER_MS && (!motion || !isArmed())) {   // play while the camera sees motion
    sirenOn = false;
    noTone(IoTPins::BUZZER);
    setLeds(false);
    return;
  }
  const int freq = ((elapsed / 250) % 2) ? 3000 : 2000;   // swap every 250 ms
  if (freq != sirenFreq) {
    tone(IoTPins::BUZZER, freq);
    sirenFreq = freq;
  }
}

// Hold BOOT 3 s to silence the deterrent for 30 min. Logged and sent to the dashboard.
void pollBootButton() {
  static uint32_t downSince = 0;
  if (silenced && millis() - silencedAt >= SILENCE_MS) {
    silenced = false;
    logEvent("unsilenced", "timeout");
    stateDirty = true;
  }
  if (digitalRead(IoTPins::BOOT_BUTTON) == HIGH) { downSince = 0; return; }
  if (downSince == 0) downSince = millis();
  if (!silenced && millis() - downSince >= 3000) {
    silenced = true;
    silencedAt = millis();
    if (sirenOn) sirenStartMs = millis() - DETER_MS;   // stop siren now
    logEvent("silenced", "source=boot_button;minutes=" + String(SILENCE_MS / 60000));
    stateDirty = true;
  }
}

void fireDeterrent() {
  deterrentsFired++;
  visitDeterred = true;
  startSiren();
  logEvent("deterrent", "fired;total=" + String(deterrentsFired));
}

// ---------------- Detection + visits ----------------

// Animal seen. source = "laptop" (Serial DETECT) or "esp32cam" (pin).
void onCameraDetection(const char* source) {
  lastPresenceMs = millis();
  lastCameraMs = lastPresenceMs;
  lastDetected = timeText("%b %d %I:%M %p");
  if (inVisit) return;                          // already in a visit

  inVisit = true;
  visitDeterred = false;
  visitStartMs = lastPresenceMs;
  visitsTotal++;
  struct tm t;
  if (localNow(t)) visitsByHour[t.tm_hour]++;
  const bool armed = isArmed();
  logEvent("visit_start", String("source=") + source + ";armed=" + (armed ? "yes" : "no") +
                          ";temp_c=" + String(tempC, 1) + ";lux=" + String(lux, 0));
  if (armed) fireDeterrent();
  stateDirty = true;
}

void pollSensors() {
  const uint32_t now = millis();

  // PIR
  const bool pir = digitalRead(IoTPins::PIR) == HIGH;
  if (pir != pirNow) {
    pirNow = pir;
    logEvent("pir", pir ? "motion" : "clear");
  }

  // Vibration = sudden change in acceleration
  static uint32_t lastSample = 0, lastVibLog = 0;
  static float lastMag = 0;
  if (mpuOk && iotEvery(VIB_SAMPLE_MS, lastSample)) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    const float mag = sqrtf(a.acceleration.x * a.acceleration.x +
                            a.acceleration.y * a.acceleration.y +
                            a.acceleration.z * a.acceleration.z);
    if (lastMag > 0 && fabsf(mag - lastMag) > VIB_THRESHOLD) {
      lastVibMs = now;
      vibrations++;
      if (now - lastVibLog > 2000) {               // log at most every 2 s
        lastVibLog = now;
        logEvent("vibration", "delta=" + String(fabsf(mag - lastMag), 2));
      }
    }
    lastMag = mag;
  }

  // ESP32-CAM: rising edge = detection
  static bool camWas = false;
  const bool cam = digitalRead(IoTPins::CAM_DETECT) == HIGH;
  if (cam && !camWas) onCameraDetection("esp32cam");
  camWas = cam;

  // Any sign keeps the visit open
  const bool vibRecent = (now - lastVibMs) < 1000;
  if (inVisit && (pir || cam || vibRecent)) lastPresenceMs = now;
}

void updateVisit() {
  if (!inVisit) return;
  if (millis() - lastPresenceMs < VISIT_END_MS) {
    // Camera sees motion again after a pause: siren back on
    if (!sirenOn && millis() - lastCameraMs < MOTION_HOLD_MS && isArmed()) {
      fireDeterrent();
      stateDirty = true;
    }
    return;
  }
  inVisit = false;
  const float dwellS = (lastPresenceMs - visitStartMs) / 1000.0f;
  dwellTotalS += dwellS;
  visitsDone++;
  logEvent("visit_end", "dwell_s=" + String(dwellS, 1) + ";deterred=" + (visitDeterred ? "yes" : "no"));
  stateDirty = true;
}

// Reset hourly counts at midnight.
void rollDayIfNeeded() {
  struct tm t;
  if (!localNow(t) || t.tm_yday == statsDay) return;
  if (statsDay != -1) {
    memset(visitsByHour, 0, sizeof visitsByHour);
    logEvent("new_day", "hourly counts reset");
  }
  statsDay = t.tm_yday;
}

void readEnvironment() {
  tempC = bmpOk ? bmp.readTemperature() : NAN;
  if (luxOk) {
    const float l = lightMeter.readLightLevel();
    lux = (l >= 0) ? l : NAN;                       // <0 = error
  }
}

// ---------------- MQTT over TLS (EMQX Cloud) ----------------

void configureMqtt() {
  net.setCACert(EMQX_ROOT_CA_PEM);   // verify broker cert
  mqtt.setServer(creds.mqttHost.c_str(), MQTT_PORT);   // keeps pointer
  mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
  mqtt.setSocketTimeout(5);
  mqtt.setBufferSize(1024);          // state JSON ~450 B
  mqtt.setCallback(onMqttMessage);
}

const char* mqttStateText(int s) {
  switch (s) {
    case MQTT_CONNECTION_TIMEOUT:      return "-4 CONNECTION_TIMEOUT (no answer: host/port/firewall?)";
    case MQTT_CONNECTION_LOST:         return "-3 CONNECTION_LOST (network dropped)";
    case MQTT_CONNECT_FAILED:          return "-2 CONNECT_FAILED (TCP/TLS failed: see the TLS error line)";
    case MQTT_DISCONNECTED:            return "-1 DISCONNECTED";
    case MQTT_CONNECTED:               return "0 CONNECTED";
    case MQTT_CONNECT_BAD_PROTOCOL:    return "1 BAD_PROTOCOL";
    case MQTT_CONNECT_BAD_CLIENT_ID:   return "2 BAD_CLIENT_ID";
    case MQTT_CONNECT_UNAVAILABLE:     return "3 UNAVAILABLE (broker busy)";
    case MQTT_CONNECT_BAD_CREDENTIALS: return "4 BAD_CREDENTIALS (username/password)";
    case MQTT_CONNECT_UNAUTHORIZED:    return "5 UNAUTHORIZED (credential lacks permission)";
    default:                           return "unknown";
  }
}

bool mqttConnect() {
  Serial.print("MQTT: connecting to ");
  Serial.print(creds.mqttHost);
  Serial.print(":");
  Serial.print(MQTT_PORT);
  Serial.print(" as ");
  Serial.println(clientId);
  bool ok = mqtt.connect(clientId.c_str(),
                         creds.mqttUser.c_str(), creds.mqttPass.c_str(),
                         TOPIC_STATUS.c_str(), 1, true, "offline");   // Last Will
  if (!ok) {
    char err[128];
    int code = net.lastError(err, sizeof err);
    if (code != 0) {
      Serial.print("TLS error ");
      Serial.print(code);
      Serial.print(": ");
      Serial.println(err);
    }
    return false;
  }
  mqtt.publish(TOPIC_STATUS.c_str(), "online", true);
  mqtt.subscribe(TOPIC_CMD.c_str(), 1);   // retained cmd arrives now
  stateDirty = true;
  return true;
}

void maintainWiFi() {
  static uint32_t lastBegin = 0;
  static bool started = false, wasUp = false, ntpStarted = false;
  const bool up = (WiFi.status() == WL_CONNECTED);
  if (up && !wasUp) {
    Serial.print("Wi-Fi: connected, IP ");
    Serial.println(WiFi.localIP());
    if (!ntpStarted) {                   // start NTP once
      configTzTime(TZ_INFO, "pool.ntp.org", "time.nist.gov");
      ntpStarted = true;
    }
  }
  if (!up && wasUp) Serial.println("Wi-Fi: connection lost");
  wasUp = up;
  if (!up && (!started || millis() - lastBegin >= WIFI_RETRY_MS)) {
    started = true;
    lastBegin = millis();
    Serial.print("Wi-Fi: connecting to ");
    Serial.println(creds.wifiSsid);
    WiFi.begin(creds.wifiSsid.c_str(), creds.wifiPass.c_str());
  }
}

void maintainMqtt() {
  if (WiFi.status() != WL_CONNECTED || mqtt.connected()) return;
  const uint32_t now = millis();
  if (now - lastMqttTry < backoffMs) return;
  lastMqttTry = now;
  if (mqttConnect()) {
    Serial.println("MQTT: connected over TLS, broker certificate verified");
    backoffMs = BACKOFF_START_MS;
  } else {
    Serial.print("MQTT: failed, state ");
    Serial.println(mqttStateText(mqtt.state()));
    backoffMs = std::min<uint32_t>(backoffMs * 2, BACKOFF_MAX_MS) + (millis() % 500);
    Serial.print("MQTT: next try in ");
    Serial.print(backoffMs / 1000.0f, 1);
    Serial.println(" s");
  }
}

// NaN -> "null" for JSON
String jsonNum(float v, int decimals) {
  return isnan(v) ? String("null") : String(v, decimals);
}

void publishState() {
  String hours = "[";
  for (int h = 0; h < 24; h++) {
    if (h) hours += ",";
    hours += visitsByHour[h];
  }
  hours += "]";
  const float avgDwell = visitsDone ? dwellTotalS / visitsDone : 0;

  char buf[768];
  snprintf(buf, sizeof buf,
           "{\"armed\":%s,\"silenced\":%s,\"mode\":\"%s\",\"sched_start\":%u,\"sched_end\":%u,"
           "\"visits_by_hour\":%s,\"visits\":%lu,\"avg_dwell_s\":%.1f,\"deterrents\":%lu,"
           "\"last_detected\":\"%s\",\"in_visit\":%s,"
           "\"temp_c\":%s,\"lux\":%s,\"pir\":%s,\"vibrations\":%lu,"
           "\"time\":\"%s\",\"uptime_s\":%lu,\"rssi\":%d}",
           isArmed() ? "true" : "false", silenced ? "true" : "false", modeName(), schedStart, schedEnd,
           hours.c_str(), (unsigned long)visitsTotal, avgDwell, (unsigned long)deterrentsFired,
           lastDetected.c_str(), inVisit ? "true" : "false",
           jsonNum(tempC, 1).c_str(), jsonNum(lux, 0).c_str(), pirNow ? "true" : "false",
           (unsigned long)vibrations,
           timeText("%H:%M").c_str(), (unsigned long)(millis() / 1000), (int)WiFi.RSSI());
  const bool ok = mqtt.publish(TOPIC_STATE.c_str(), buf, true);   // retained
  Serial.print(ok ? "STATE " : "STATE PUBLISH FAILED ");
  Serial.println(buf);
}

// ---------------- OLED (8 lines x 21 chars) ----------------

void drawDisplay() {
  auto& d = iotDisplay();
  const float avgDwell = visitsDone ? dwellTotalS / visitsDone : 0;
  const String sched = mode == MODE_ON  ? "(always)" :
                       mode == MODE_OFF ? "(off)"    :
                       "(" + String(schedStart) + "-" + String(schedEnd) + "h)";
  const String temp = isnan(tempC) ? String("--") : String(tempC, 1);
  const String light = isnan(lux) ? String("--") : String(lux, 0);
  const char* activity = sirenOn ? ">> DETERRING! <<" :
                         inVisit ? "ANIMAL HERE"      :
                         pirNow  ? "PIR: motion"      : "Watching...";

  d.invertDisplay(sirenOn);          // flash while siren is on
  d.clearDisplay();
  d.setCursor(0, 0);
  d.printf("%s         %s\n", TEAM_ID, timeText("%H:%M").c_str());
  d.printf("WiFi %s  MQTT %s\n", WiFi.status() == WL_CONNECTED ? "ok" : "--", mqtt.connected() ? "ok" : "--");
  d.printf("%s %s\n", silenced ? "SILENCED" : isArmed() ? "ARMED" : "DISARMED", sched.c_str());
  d.printf("Visits %lu  Deter %lu\n", (unsigned long)visitsTotal, (unsigned long)deterrentsFired);
  d.printf("Avg dwell %.1f s\n", avgDwell);
  d.printf("Last %s\n", lastDetected.c_str());
  d.printf("%s C   %s lux\n", temp.c_str(), light.c_str());
  d.print(activity);
  d.display();
}

// ---------------- Serial console ----------------

void printHelp() {
  Serial.println("Commands: HELP | STATUS | DETECT | TEST | ON | OFF | SCHEDULE <start> <end> | SCAN | PROVISION | FORGET");
}

void printStatus() {
  Serial.print("Team "); Serial.print(TEAM_ID); Serial.print("  client id "); Serial.println(clientId);
  printCredentials();
  Serial.print("  Wi-Fi : "); Serial.println(WiFi.status() == WL_CONNECTED ? "connected" : "down");
  Serial.print("  MQTT  : "); Serial.println(mqttStateText(mqtt.state()));
  Serial.print("  time  : "); Serial.println(timeText("%Y-%m-%d %H:%M:%S"));
  Serial.print("  mode  : "); Serial.print(modeText()); Serial.print("  armed now: "); Serial.println(isArmed() ? "yes" : "no");
  Serial.print("  sensors: BMP280 "); Serial.print(bmpOk ? "ok" : "MISSING");
  Serial.print(", MPU6050 "); Serial.print(mpuOk ? "ok" : "MISSING");
  Serial.print(", BH1750 "); Serial.print(luxOk ? "ok" : "MISSING");
  Serial.print(", OLED "); Serial.println(oledOk ? "ok" : "MISSING");
  Serial.print("  visits "); Serial.print(visitsTotal);
  Serial.print(", deterrents "); Serial.print(deterrentsFired);
  Serial.print(", avg dwell "); Serial.print(visitsDone ? dwellTotalS / visitsDone : 0, 1);
  Serial.print(" s, last detected "); Serial.println(lastDetected);
}

void goOfflineCleanly() {
  if (mqtt.connected()) {
    mqtt.publish(TOPIC_STATUS.c_str(), "offline", true);
    mqtt.disconnect();
  }
}

void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;
  if (line == "HELP")   { printHelp(); return; }
  if (line == "STATUS") { printStatus(); return; }
  if (line == "DETECT") { onCameraDetection("laptop"); return; }
  if (line == "TEST")   { startSiren(); Serial.println("OK siren test (not counted)"); return; }
  if (line == "SCAN")   { iotI2CScan(); return; }
#ifdef DEBUG_BUILD
  if (line == "DUMP")   { dumpConfig(); return; }
#endif
  if (line == "FORGET") { goOfflineCleanly(); forgetCredentials(); Serial.println("Rebooting..."); ESP.restart(); return; }
  if (line == "PROVISION") { goOfflineCleanly(); runProvisioning(); Serial.println("Rebooting..."); ESP.restart(); return; }
  if (applyScheduleCommand(line, "serial")) {
    Serial.print("OK mode ");
    Serial.println(modeText());
  }
}

void pollConsole() {
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handleCommand(buf); buf = ""; continue; }
    if (buf.length() < 60) buf += c;
  }
}

void setup() {
  iotStartSerial("CS147 Smart Animal Deterrent");
  iotInitI2C();
  iotInitSPI();
  oledOk = iotInitDisplay();

  for (uint8_t pin : IoTPins::LEDS) pinMode(pin, OUTPUT);
  setLeds(false);
  pinMode(IoTPins::PIR, INPUT);
  pinMode(IoTPins::CAM_DETECT, INPUT_PULLDOWN);
  pinMode(IoTPins::BOOT_BUTTON, INPUT_PULLUP);

  bmpOk = bmp.begin(IoTPins::BMP280_ADDR);
  mpuOk = mpu.begin(IoTPins::MPU6050_ADDR, &Wire);
  if (mpuOk) mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  luxOk = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, IoTPins::BH1750_ADDR, &Wire);
  Serial.println(bmpOk ? "BMP280 OK (temperature)" : "BMP280 not found (temp will be null)");
  Serial.println(mpuOk ? "MPU6050 OK (vibration)"  : "MPU6050 not found (no vibration sensing)");
  Serial.println(luxOk ? "BH1750 OK (lux)"         : "BH1750 not found (lux will be null)");

  loadSettings();

  uint64_t chip = ESP.getEfuseMac();
  char idbuf[32];
  snprintf(idbuf, sizeof idbuf, "%s-%08lX", TEAM_ID, (unsigned long)(chip & 0xFFFFFFFF));
  clientId = idbuf;

  Serial.println("Type PROVISION (new credentials) or FORGET (erase) within 3 s...");
  if (oledOk) iotDisplayLines("Animal Deterrent", "PROVISION/FORGET?", "(3 s, Serial)");
  String cmd = iotReadLine(3000);
  cmd.toUpperCase();
  if (cmd == "FORGET") forgetCredentials();

  bool haveCreds = loadCredentials();
  if (cmd == "PROVISION" || !haveCreds) {
    if (!haveCreds) Serial.println("No credentials in NVS yet.");
    if (oledOk) iotDisplayLines("Provisioning:", "use Serial Monitor", "(115200 baud)");
    runProvisioning();
  } else {
    Serial.println("Credentials loaded from NVS:");
    printCredentials();
  }

  WiFi.mode(WIFI_STA);
  configureMqtt();
  readEnvironment();
  logEvent("boot", "mode=" + modeText());
  printHelp();
}

void loop() {
  pollConsole();
  maintainWiFi();
  maintainMqtt();
  mqtt.loop();

  pollSensors();
  pollBootButton();
  updateVisit();
  updateSiren();

  static uint32_t lastState = 0;
  if (iotEvery(STATE_PERIOD_MS, lastState)) {
    rollDayIfNeeded();
    readEnvironment();
    logEvent("telemetry", "temp_c=" + jsonNum(tempC, 1) + ";lux=" + jsonNum(lux, 0) +
                          ";pir=" + (pirNow ? "1" : "0") + ";armed=" + (isArmed() ? "yes" : "no"));
    stateDirty = true;
  }
  if (stateDirty && mqtt.connected()) {
    publishState();
    stateDirty = false;
  }

  static uint32_t lastDraw = 0;
  if (oledOk && iotEvery(DISPLAY_MS, lastDraw)) drawDisplay();
}
