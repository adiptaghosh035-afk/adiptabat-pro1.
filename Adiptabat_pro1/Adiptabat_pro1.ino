#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLECharacteristic.h>

// ---------------- PIN DEFINITIONS (ESP32-C3 Super Mini) ----------------
#define PIN_RED       2
#define PIN_GREEN     3
#define PIN_BLUE      4
#define PIN_BTN       5    // Active-LOW tactile zap button (to GND)
#define PIN_MOSFET    6    // IRLZ44N gate via 220R resistor (10kR gate-to-GND)
#define PIN_I2C_SDA   8
#define PIN_I2C_SCL   9

// PWM channels & resolution
#define PWM_FREQ      5000
#define PWM_RES_BITS  10   // 0..1023 for smooth sub-percent dimming

// ---------------- INA219 REGISTERS & CONSTANTS ----------------
#define INA219_ADDR          0x40
#define INA219_REG_CONFIG    0x00
#define INA219_REG_SHUNT_V   0x01
#define INA219_REG_BUS_V     0x02
#define INA219_REG_POWER     0x03
#define INA219_REG_CURRENT   0x04
#define INA219_REG_CALIB     0x05

// ---------------- BLE FALLBACK CONFIG ----------------
#define BLE_DEVICE_NAME      "Adiptabat pro1"
#define BLE_SERVICE_UUID     "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define BLE_WIFI_CHAR_UUID   "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define BLE_CFG_CHAR_UUID    "d1e5a101-36e1-4688-b7f5-ea07361b26a8"
#define BLE_STATUS_CHAR_UUID "1c95d5e3-d8f7-413a-bf3d-7a2e5d7be87e"

// ---------------- CONFIGURABLE PARAMETERS (PERSISTED IN NVS) ----------------
char wifiSsid[64]      = "Adipta";
char wifiPass[64]      = "adiptasecure@12345";
int  webPort           = 80;
uint32_t longPressMs   = 1200;   // Hold time (ms) before pulse loop starts
uint32_t pulseOnMs     = 350;    // Zap ON duration (ms) during pulse mode
uint32_t pulseOffMs    = 250;    // Zap OFF rest duration (ms) during pulse mode
float vMax             = 4.25f;  // 100.00% voltage
float vMin             = 3.20f;  // 0.00% stable low-voltage floor
float maxLedDutyPct    = 40.0f;  // Direct percentage (e.g. 40 = 40%, 50 = 50%)
char customNote[64]    = "";

Preferences prefs;
WebServer* server = nullptr;
BLEServer* bleServer = nullptr;
BLECharacteristic* bleStatusChar = nullptr;
BLECharacteristic* bleCfgChar = nullptr;
bool bleStarted = false;
bool bleClientConnected = false;

// Internal sensor state
float latestBusV = 4.00f;
float filteredSocV = 4.00f;
float latestCurrentMa = 0.0f;
float latestPowerMw = 0.0f;
uint32_t lastSensorSampleMs = 0;

// Telemetry RAM buffer (captures data while Wi-Fi is connecting) & 1-min standby
struct TelemetrySample {
  uint32_t uptimeMs;
  float busV;
  float currentMa;
  float powerMw;
  uint8_t zapping;
};

const int MAX_TELEM_BUF = 120;  // 60 seconds at 500ms intervals
TelemetrySample telemBuf[MAX_TELEM_BUF];
int telemBufCount = 0;
uint32_t lastTelemBufMs = 0;

uint32_t lastActivityMs = 0;
const uint32_t STANDBY_BEFORE_SLEEP_MS = 60000UL;  // 1 minute standby after zap
bool zappingLive = false;

// Non-blocking Wi-Fi & fallback state
uint32_t wifiConnectStartMs = 0;
uint32_t lastWifiRetryMs = 0;
bool wifiConnecting = false;
bool webStarted = false;

// Button & pulse state
bool btnPressed = false;
uint32_t pressStartMs = 0;
bool pulseActive = false;
uint32_t pulsePhaseStartMs = 0;
bool pulseOutputOn = false;

// Low-band flash state (5% -> 0%)
uint32_t lastFlashMs = 0;
bool flashState = true;

// BLE pending update flags
volatile bool bleWifiUpdated = false;
volatile bool bleFullCfgUpdated = false;
char pendingBleSsid[64] = "";
char pendingBlePass[64] = "";
String pendingFullPayload = "";

// ---------------- INA219 LOW-LEVEL HELPERS ----------------
void ina219WriteReg(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(reg);
  Wire.write((value >> 8) & 0xFF);
  Wire.write(value & 0xFF);
  Wire.endTransmission();
}

uint16_t ina219ReadReg(uint8_t reg) {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom((uint8_t)INA219_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  return (hi << 8) | lo;
}

void initINA219() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  // 16V FSR, Gain /2 (+/-80mV), 12-bit bus & shunt with 8-sample averaging
  ina219WriteReg(INA219_REG_CONFIG, 0x099F);
  // Calibration for 0.1 ohm shunt with Current_LSB = 50uA (0.05mA) -> Cal = 8192
  ina219WriteReg(INA219_REG_CALIB, 8192);
}

void sampleINA219(uint32_t nowMs, bool zappingNow) {
  if (nowMs - lastSensorSampleMs < 100) return;
  lastSensorSampleMs = nowMs;

  uint16_t rawBus = ina219ReadReg(INA219_REG_BUS_V);
  int16_t busSteps = (int16_t)(rawBus >> 3);
  float v = busSteps * 0.004f;
  if (v > 0.5f && v < 16.0f) {
    latestBusV = v;
  }

  int16_t rawCur = (int16_t)ina219ReadReg(INA219_REG_CURRENT);
  latestCurrentMa = rawCur * 0.05f;

  int16_t rawPwr = (int16_t)ina219ReadReg(INA219_REG_POWER);
  latestPowerMw = rawPwr * 1.0f;

  // Hold voltage reference steady while actively zapping to avoid sag flicker
  if (!zappingNow) {
    filteredSocV = (filteredSocV * 0.85f) + (latestBusV * 0.15f);
  }
}

// ---------------- NVS LOAD / SAVE ----------------
void loadConfig() {
  prefs.begin("batcfg", true);
  prefs.getString("ssid", wifiSsid, sizeof(wifiSsid));
  prefs.getString("pass", wifiPass, sizeof(wifiPass));
  webPort = prefs.getInt("port", webPort);
  longPressMs = prefs.getUInt("lp_ms", longPressMs);
  pulseOnMs = prefs.getUInt("on_ms", pulseOnMs);
  pulseOffMs = prefs.getUInt("off_ms", pulseOffMs);
  vMax = prefs.getFloat("vmax", vMax);
  vMin = prefs.getFloat("vmin", vMin);
  maxLedDutyPct = prefs.getFloat("led_cap", maxLedDutyPct);
  prefs.getString("note", customNote, sizeof(customNote));
  prefs.end();

  if (vMax < vMin + 0.05f) {
    vMax = 4.25f;
    vMin = 3.20f;
  }
  filteredSocV = constrain(4.00f, vMin, vMax);
}

void saveConfig() {
  prefs.begin("batcfg", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.putInt("port", webPort);
  prefs.putUInt("lp_ms", longPressMs);
  prefs.putUInt("on_ms", pulseOnMs);
  prefs.putUInt("off_ms", pulseOffMs);
  prefs.putFloat("vmax", vMax);
  prefs.putFloat("vmin", vMin);
  prefs.putFloat("led_cap", maxLedDutyPct);
  prefs.putString("note", customNote);
  prefs.end();
}

String buildConfigPacket() {
  return String(wifiSsid) + "|" + String(wifiPass) + "|" + String(webPort) + "|" +
         String(longPressMs) + "|" + String(pulseOnMs) + "|" + String(pulseOffMs) + "|" +
         String(vMax, 2) + "|" + String(vMin, 2) + "|" + String(maxLedDutyPct, 0) + "|" +
         String(customNote);
}

bool applyFullConfigPacket(const String& pkt) {
  // Format: SSID|PASS|PORT|LP_MS|ON_MS|OFF_MS|VMAX|VMIN|LED_CAP|NOTE
  // Returns true if Wi-Fi credentials changed
  String parts[10];
  int idx = 0;
  int start = 0;
  while (idx < 9) {
    int sep = pkt.indexOf('|', start);
    if (sep < 0) break;
    parts[idx++] = pkt.substring(start, sep);
    start = sep + 1;
  }
  if (idx < 9) return false;
  parts[9] = pkt.substring(start);

  char prevSsid[64];
  char prevPass[64];
  strlcpy(prevSsid, wifiSsid, sizeof(prevSsid));
  strlcpy(prevPass, wifiPass, sizeof(prevPass));

  if (parts[0].length() > 0) parts[0].toCharArray(wifiSsid, sizeof(wifiSsid));
  parts[1].toCharArray(wifiPass, sizeof(wifiPass));

  int p = parts[2].toInt();
  if (p >= 1 && p <= 65535) webPort = p;

  longPressMs = (uint32_t)max(0L, parts[3].toInt());
  pulseOnMs = (uint32_t)max(1L, parts[4].toInt());
  pulseOffMs = (uint32_t)max(0L, parts[5].toInt());

  float newMax = parts[6].toFloat();
  float newMin = parts[7].toFloat();
  if (newMax >= newMin + 0.05f && newMin > 2.0f && newMax <= 5.0f) {
    vMax = newMax;
    vMin = newMin;
  }

  maxLedDutyPct = constrain(parts[8].toFloat(), 0.0f, 100.0f);
  parts[9].toCharArray(customNote, sizeof(customNote));
  saveConfig();

  return (strcmp(prevSsid, wifiSsid) != 0) || (strcmp(prevPass, wifiPass) != 0);
}

// ---------------- LED OUTPUT & COLOR BANDS ----------------
void writeRgbPct(float rPct, float gPct, float bPct) {
  float scale = constrain(maxLedDutyPct, 0.0f, 100.0f) / 100.0f;
  rPct = constrain(rPct, 0.0f, 100.0f) * scale;
  gPct = constrain(gPct, 0.0f, 100.0f) * scale;
  bPct = constrain(bPct, 0.0f, 100.0f) * scale;

  uint32_t maxCounts = (1u << PWM_RES_BITS) - 1u;
  uint32_t rDuty = (uint32_t)((rPct / 100.0f) * maxCounts);
  uint32_t gDuty = (uint32_t)((gPct / 100.0f) * maxCounts);
  uint32_t bDuty = (uint32_t)((bPct / 100.0f) * maxCounts);

  ledcWrite(PIN_RED, rDuty);
  ledcWrite(PIN_GREEN, gDuty);
  ledcWrite(PIN_BLUE, bDuty);
}

float voltageToSocPct(float v) {
  if (vMax <= vMin) return 0.0f;
  float pct = ((v - vMin) / (vMax - vMin)) * 100.0f;
  return constrain(pct, 0.0f, 100.0f);
}

void updateLedState(bool zapHoldActive, float socPct, uint32_t nowMs) {
  if (zapHoldActive) {
    writeRgbPct(100.0f, 0.0f, 0.0f);
    return;
  }

  float r = 0.0f, g = 0.0f, b = 0.0f;

  if (socPct >= 50.0f) {
    float dropFrom100 = 100.0f - socPct;
    r = 100.0f;
    g = 100.0f;
    b = constrain(100.0f - (dropFrom100 * 2.0f), 0.0f, 100.0f);
  } else if (socPct >= 5.0f) {
    float dropFrom50 = 50.0f - socPct;
    r = 100.0f;
    g = constrain(100.0f - (dropFrom50 * (100.0f / 45.0f)), 0.0f, 100.0f);
    b = 0.0f;
  } else {
    float dropFrom5 = 5.0f - socPct;
    r = constrain(100.0f - (dropFrom5 * 12.0f), 40.0f, 100.0f);
    g = 0.0f;
    b = 0.0f;

    if (nowMs - lastFlashMs >= 250) {
      lastFlashMs = nowMs;
      flashState = !flashState;
    }
    if (!flashState) {
      r = 0.0f;
    }
  }

  writeRgbPct(r, g, b);
}

// ---------------- ZAPPER & LONG-PRESS PULSE ENGINE ----------------
bool updateZapper(uint32_t nowMs) {
  bool rawDown = (digitalRead(PIN_BTN) == LOW);

  if (rawDown && !btnPressed) {
    btnPressed = true;
    pressStartMs = nowMs;
    pulseActive = false;
    pulseOutputOn = true;
    pulsePhaseStartMs = nowMs;
  } else if (!rawDown && btnPressed) {
    btnPressed = false;
    pulseActive = false;
    pulseOutputOn = false;
  }

  if (!btnPressed) {
    digitalWrite(PIN_MOSFET, LOW);
    return false;
  }

  uint32_t heldMs = nowMs - pressStartMs;
  if (heldMs < longPressMs) {
    pulseOutputOn = true;
  } else {
    if (!pulseActive) {
      pulseActive = true;
      pulsePhaseStartMs = nowMs;
      pulseOutputOn = true;
    }
    uint32_t phaseElapsed = nowMs - pulsePhaseStartMs;
    if (pulseOutputOn && phaseElapsed >= pulseOnMs) {
      pulseOutputOn = false;
      pulsePhaseStartMs = nowMs;
    } else if (!pulseOutputOn && phaseElapsed >= pulseOffMs) {
      pulseOutputOn = true;
      pulsePhaseStartMs = nowMs;
    }
  }

  digitalWrite(PIN_MOSFET, pulseOutputOn ? HIGH : LOW);
  return true;
}

// ---------------- BLE CALLBACKS (STRICT FALLBACK ONLY) ----------------
class BatBleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    bleClientConnected = true;
  }
  void onDisconnect(BLEServer* pServer) override {
    bleClientConnected = false;
    BLEDevice::startAdvertising();
  }
};

class WifiPushCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String val = pChar->getValue();
    val.trim();
    int sep = val.indexOf('|');
    if (sep <= 0) return;

    String s = val.substring(0, sep);
    String p = val.substring(sep + 1);
    if (s.length() > 0 && s.length() < (int)sizeof(pendingBleSsid) &&
        p.length() < (int)sizeof(pendingBlePass)) {
      s.toCharArray(pendingBleSsid, sizeof(pendingBleSsid));
      p.toCharArray(pendingBlePass, sizeof(pendingBlePass));
      bleWifiUpdated = true;
    }
  }
};

class FullCfgCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String val = pChar->getValue();
    val.trim();
    if (val.length() > 0) {
      pendingFullPayload = val;
      bleFullCfgUpdated = true;
    }
  }
};

void stopBleFallback() {
  if (!bleStarted) return;
  BLEDevice::getAdvertising()->stop();
  BLEDevice::deinit(false);  // Keep BT memory so BLE can re-enable later
  bleServer = nullptr;
  bleStatusChar = nullptr;
  bleCfgChar = nullptr;
  bleClientConnected = false;
  bleStarted = false;
}

void initBleFallback() {
  if (bleStarted) return;
  bleStarted = true;
  lastWifiRetryMs = millis();

  if (server) {
    server->stop();
    delete server;
    server = nullptr;
    webStarted = false;
  }

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  BLEDevice::init(BLE_DEVICE_NAME);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new BatBleServerCallbacks());
  BLEService* svc = bleServer->createService(BLE_SERVICE_UUID);

  BLECharacteristic* wifiChar = svc->createCharacteristic(
      BLE_WIFI_CHAR_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  wifiChar->setCallbacks(new WifiPushCallbacks());

  bleCfgChar = svc->createCharacteristic(
      BLE_CFG_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  bleCfgChar->setCallbacks(new FullCfgCallbacks());
  bleCfgChar->setValue(buildConfigPacket().c_str());

  bleStatusChar = svc->createCharacteristic(
      BLE_STATUS_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ);
  bleStatusChar->setValue("BLE_FALLBACK_ACTIVE");

  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->setDeviceName(BLE_DEVICE_NAME);
  adv->addServiceUUID(BLE_SERVICE_UUID);
  adv->start();
}

// ---------------- PLAIN WHITE WEB CONFIG, OTA & TELEMETRY SERVER ----------------
void startWebServer();
void startPrimaryWifiAsync(uint32_t nowMs);

String htmlEscape(const char* in) {
  String out = String(in);
  out.replace("&", "&amp;");
  out.replace("<", "&lt;");
  out.replace(">", "&gt;");
  out.replace("\"", "&quot;");
  return out;
}

void handleRoot() {
  String page =
      "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>Adiptabat Config</title>"
      "<style>body{background:#ffffff;color:#000000;font-family:sans-serif;max-width:480px;margin:20px auto;padding:0 16px;}"
      "label{display:block;margin-top:10px;font-weight:bold;}"
      "input[type=text],input[type=number]{width:100%;padding:8px;margin-top:4px;box-sizing:border-box;background:#ffffff;color:#000000;border:1px solid #888;}"
      "button{margin-top:14px;padding:10px 16px;background:#ffffff;color:#000000;border:1px solid #000;}</style></head><body>"
      "<h3>Configuration</h3>"
      "<form method='POST' action='/save'>"
      "<label for='ssid'>Wi-Fi Name (SSID)</label>"
      "<input id='ssid' type='text' name='ssid' value='" + htmlEscape(wifiSsid) + "'>"
      "<label for='pass'>Wi-Fi Password</label>"
      "<input id='pass' type='text' name='pass' value='" + htmlEscape(wifiPass) + "'>"
      "<label for='port'>Web Port</label>"
      "<input id='port' type='number' name='port' value='" + String(webPort) + "'>"
      "<label for='lp_ms'>Long Press Activation (ms)</label>"
      "<input id='lp_ms' type='number' name='lp_ms' value='" + String(longPressMs) + "'>"
      "<label for='on_ms'>Pulse ON Duration (ms)</label>"
      "<input id='on_ms' type='number' name='on_ms' value='" + String(pulseOnMs) + "'>"
      "<label for='off_ms'>Pulse OFF Duration (ms)</label>"
      "<input id='off_ms' type='number' name='off_ms' value='" + String(pulseOffMs) + "'>"
      "<label for='vmax'>100% Voltage (V)</label>"
      "<input id='vmax' type='number' step='0.01' name='vmax' value='" + String(vMax, 2) + "'>"
      "<label for='vmin'>0% Voltage (V)</label>"
      "<input id='vmin' type='number' step='0.01' name='vmin' value='" + String(vMin, 2) + "'>"
      "<label for='led_cap'>Max LED Brightness (%)</label>"
      "<input id='led_cap' type='number' step='1' min='0' max='100' name='led_cap' value='" + String(maxLedDutyPct, 0) + "'>"
      "<label for='note'>Custom Text / Value Box</label>"
      "<input id='note' type='text' name='note' value='" + htmlEscape(customNote) + "'>"
      "<button type='submit'>Save &amp; Apply</button></form>"
      "<hr><h3>Firmware Update (.bin)</h3>"
      "<form method='POST' action='/update' enctype='multipart/form-data'>"
      "<input type='file' name='firmware' accept='.bin'>"
      "<button type='submit'>Upload &amp; Flash</button></form>"
      "</body></html>";
  server->send(200, "text/html", page);
}

void handleSave() {
  char prevSsid[64];
  char prevPass[64];
  int prevPort = webPort;
  strlcpy(prevSsid, wifiSsid, sizeof(prevSsid));
  strlcpy(prevPass, wifiPass, sizeof(prevPass));

  if (server->hasArg("ssid")) server->arg("ssid").toCharArray(wifiSsid, sizeof(wifiSsid));
  if (server->hasArg("pass")) server->arg("pass").toCharArray(wifiPass, sizeof(wifiPass));
  if (server->hasArg("port")) {
    int p = server->arg("port").toInt();
    if (p >= 1 && p <= 65535) webPort = p;
  }
  if (server->hasArg("lp_ms")) longPressMs = (uint32_t)max(0L, server->arg("lp_ms").toInt());
  if (server->hasArg("on_ms")) pulseOnMs = (uint32_t)max(1L, server->arg("on_ms").toInt());
  if (server->hasArg("off_ms")) pulseOffMs = (uint32_t)max(0L, server->arg("off_ms").toInt());
  if (server->hasArg("vmax")) vMax = server->arg("vmax").toFloat();
  if (server->hasArg("vmin")) vMin = server->arg("vmin").toFloat();
  if (vMax < vMin + 0.05f) vMax = vMin + 0.05f;
  if (server->hasArg("led_cap")) maxLedDutyPct = constrain(server->arg("led_cap").toFloat(), 0.0f, 100.0f);
  if (server->hasArg("note")) server->arg("note").toCharArray(customNote, sizeof(customNote));

  saveConfig();

  bool wifiChanged = (strcmp(prevSsid, wifiSsid) != 0) || (strcmp(prevPass, wifiPass) != 0);
  bool portChanged = (prevPort != webPort);

  if (wifiChanged || portChanged) {
    server->send(200, "text/html",
        "<!DOCTYPE html><html><body style='background:#fff;color:#000;'>Saved. Applying new Wi-Fi/port live...</body></html>");
    if (portChanged) {
      webStarted = false;
      startWebServer();
    }
    if (wifiChanged) {
      WiFi.disconnect(true);
      startPrimaryWifiAsync(millis());
    }
  } else {
    server->send(200, "text/html",
        "<!DOCTYPE html><html><body style='background:#fff;color:#000;'>Saved live. <a href='/'>Back</a></body></html>");
  }
}

void handleOtaUpload() {
  if (Update.hasError()) return;
  HTTPUpload& upload = server->upload();
  if (upload.status == UPLOAD_FILE_START) {
    size_t binSize = (upload.totalSize > 0) ? upload.totalSize : UPDATE_SIZE_UNKNOWN;
    Update.begin(binSize);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.isRunning()) Update.write(upload.buf, upload.currentSize);
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.isRunning()) Update.end(true);
  }
}

void handleOtaDone() {
  bool ok = !Update.hasError() && Update.isFinished();
  server->send(200, "text/html", ok
      ? "<!DOCTYPE html><html><body style='background:#fff;color:#000;'>Updated. Rebooting...</body></html>"
      : "<!DOCTYPE html><html><body style='background:#fff;color:#000;'>Update failed. <a href='/'>Back</a></body></html>");
  if (ok) {
    delay(400);
    ESP.restart();
  }
}

void handleLive() {
  uint32_t nowMs = millis();
  uint32_t elapsed = nowMs - lastActivityMs;
  uint32_t leftSec = (elapsed < STANDBY_BEFORE_SLEEP_MS)
                         ? ((STANDBY_BEFORE_SLEEP_MS - elapsed) / 1000UL)
                         : 0;
  float socPct = voltageToSocPct(filteredSocV);
  String state = zappingLive ? "ZAPPING" : (leftSec > 0 ? "STANDBY" : "SLEEPING");

  // Format: BusV|Current_mA|Power_mW|SoC%|State|StandbyLeftSec|BufferedCount
  String out = String(latestBusV, 3) + "|" +
               String(latestCurrentMa, 2) + "|" +
               String(latestPowerMw, 1) + "|" +
               String(socPct, 1) + "|" +
               state + "|" +
               String(leftSec) + "|" +
               String(telemBufCount);
  server->send(200, "text/plain", out);
}

void handleSync() {
  S
