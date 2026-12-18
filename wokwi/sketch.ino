/*
 * GridCtrl — Minimal Wokwi Simulation Firmware (ESP32)
 * Live Dashboard : https://smartloadmanagement.web.app
 * MQTT Broker    : broker.hivemq.com:1883 | Topic: smartload/demo01
 *
 * Wiring: D25 -> CH1 (P3: LED 3.0W), D26 -> CH2 (P2: Fan 8.4W), D27 -> CH3 (P1: RS-555 10.2W)
 * Starts at 24.0 W budget (all 3 loads ON = 21.6 W). Lower budget on GridCtrl to demo P3 -> P2 -> P1 shedding.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>

const char* WIFI_SSID    = "Wokwi-GUEST";
const char* WIFI_PASS    = "";
const int   WIFI_CHANNEL = 6;

const char* MQTT_BROKER  = "broker.hivemq.com";
const uint16_t MQTT_PORT = 1883;
const char* TOPIC_PREFIX = "smartload/gridctrl";

const uint8_t RELAY_PINS[3]   = { 27, 26, 25 };  // D27=LED (P3), D26=Fan (P2), D25=RS-555 (P1)
const char*   LOAD_NAMES[3]   = { "Luminor LED", "CPU Fan", "RS-555 Motor" };
const float   LOAD_WATTS[3]   = { 3.0f, 8.4f, 10.2f };  // Sum = 21.6 W
const bool    RELAY_ACTIVE_LOW = false;                 // Wokwi relay module is active-HIGH

// Priority order: P1 = RS-555 (ch 2), P2 = CPU Fan (ch 1), P3 = Luminor LED (ch 0)
uint8_t prioOrder[3] = { 2, 1, 0 };

float energyBudgetW                 = 24.0f;  // Starts above 21.6 W so all 3 loads begin ON
const float MIN_BUDGET_W            = 3.0f;
const float MAX_BUDGET_W            = 30.0f;
const float HYSTERESIS_W            = 1.5f;
const unsigned long SAMPLE_MS       = 100;
const unsigned long DEBOUNCE_MS     = 1800;   // 1.8 s overload debounce
const unsigned long SHED_SETTLE_MS  = 600;
const unsigned long RESTORE_DELAY_MS = 4000;  // 4.0 s staggered restore
const unsigned long TELEMETRY_MS    = 500;
const unsigned long NET_RETRY_MS    = 4000;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

bool relayState[3] = { true, true, true };
bool autoShed[3]   = { false, false, false };
bool manualOff[3]  = { false, false, false };

float busVoltageV  = 12.0f;
float busCurrentA  = 0.0f;
float busPowerW    = 0.0f;
char  alertMsg[64] = "System nominal";

unsigned long lastSampleMs    = 0;
unsigned long overloadStartMs = 0;
unsigned long lastActionMs    = 0;
unsigned long lastPubMs       = 0;
unsigned long lastWifiTryMs   = 0;
unsigned long lastMqttTryMs   = 0;

String topicTelemetry;
String topicControl;

void applyRelay(uint8_t ch, bool on) {
  relayState[ch] = on;
  digitalWrite(RELAY_PINS[ch], (RELAY_ACTIVE_LOW ? !on : on) ? HIGH : LOW);
}

void setAlert(const char* msg) {
  strncpy(alertMsg, msg, sizeof(alertMsg) - 1);
  alertMsg[sizeof(alertMsg) - 1] = '\0';
}

void samplePower() {
  float activeW = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    if (relayState[i]) activeW += LOAD_WATTS[i];
  }
  busPowerW   = activeW;
  busVoltageV = 12.0f;
  busCurrentA = busPowerW / busVoltageV;
}

void runBudgetControl(unsigned long now) {
  if (busPowerW > energyBudgetW) {
    if (overloadStartMs == 0) {
      overloadStartMs = now;
      setAlert("Over budget — debouncing");
    }

    if ((now - overloadStartMs >= DEBOUNCE_MS) && (now - lastActionMs >= SHED_SETTLE_MS)) {
      bool shedDone = false;
      // Shed P3 -> P2 -> P1
      for (int rank = 2; rank >= 0; rank--) {
        uint8_t ch = prioOrder[rank];
        if (relayState[ch]) {
          applyRelay(ch, false);
          autoShed[ch] = true;
          lastActionMs = now;
          overloadStartMs = 0;
          snprintf(alertMsg, sizeof(alertMsg), "Auto-shed CH%u (%s)", ch + 1, LOAD_NAMES[ch]);
          Serial.println(alertMsg);
          shedDone = true;
          break;
        }
      }
      if (!shedDone) setAlert("All loads shed — budget exceeded");
    }
  } else {
    overloadStartMs = 0;

    // Staggered restore: P1 -> P2 -> P3
    if (now - lastActionMs >= RESTORE_DELAY_MS) {
      for (int rank = 0; rank <= 2; rank++) {
        uint8_t ch = prioOrder[rank];
        if (autoShed[ch] && !relayState[ch] && !manualOff[ch]) {
          if (busPowerW + LOAD_WATTS[ch] <= (energyBudgetW - HYSTERESIS_W)) {
            applyRelay(ch, true);
            autoShed[ch] = false;
            lastActionMs = now;
            snprintf(alertMsg, sizeof(alertMsg), "Restored CH%u (%s)", ch + 1, LOAD_NAMES[ch]);
            Serial.println(alertMsg);
            return;
          }
        }
      }
    }

    if (!autoShed[0] && !autoShed[1] && !autoShed[2]) {
      setAlert("System nominal");
    }
  }
}

void publishTelemetry() {
  if (!mqtt.connected()) return;
  char payload[280];
  snprintf(
    payload, sizeof(payload),
    "{\"voltage\":%.2f,\"current\":%.3f,\"power\":%.2f,"
    "\"limit\":%.1f,\"effLimit\":%.1f,"
    "\"prio\":[%u,%u,%u],\"relays\":[%u,%u,%u],\"shed\":[%u,%u,%u],"
    "\"alert\":\"%s\"}",
    busVoltageV, busCurrentA, busPowerW,
    energyBudgetW, energyBudgetW,
    prioOrder[0], prioOrder[1], prioOrder[2],
    relayState[0] ? 1 : 0, relayState[1] ? 1 : 0, relayState[2] ? 1 : 0,
    autoShed[0] ? 1 : 0, autoShed[1] ? 1 : 0, autoShed[2] ? 1 : 0,
    alertMsg
  );
  mqtt.publish(topicTelemetry.c_str(), payload);
}

void handleCommand(const String& cmd) {
  String c = cmd;
  c.trim();
  Serial.println("CMD <- " + c);

  if (c.startsWith("LIMIT:")) {
    float v = c.substring(6).toFloat();
    if (v >= MIN_BUDGET_W && v <= MAX_BUDGET_W) {
      energyBudgetW = v;
      overloadStartMs = 0;
      snprintf(alertMsg, sizeof(alertMsg), "Budget set to %.1f W", energyBudgetW);
      publishTelemetry();
    }
  } else if (c.startsWith("PRIO:")) {
    int p0 = -1, p1 = -1, p2 = -1;
    if (sscanf(c.c_str() + 5, "%d,%d,%d", &p0, &p1, &p2) == 3) {
      if (p0 >= 0 && p0 <= 2 && p1 >= 0 && p1 <= 2 && p2 >= 0 && p2 <= 2 &&
          p0 != p1 && p1 != p2 && p0 != p2) {
        prioOrder[0] = (uint8_t)p0;
        prioOrder[1] = (uint8_t)p1;
        prioOrder[2] = (uint8_t)p2;
        setAlert("Priority order updated");
        publishTelemetry();
      }
    }
  } else if (c.startsWith("TOGGLE:")) {
    int chNum = c.substring(7).toInt();
    if (chNum >= 1 && chNum <= 3) {
      uint8_t ch = (uint8_t)(chNum - 1);
      bool nextOn = !relayState[ch];
      applyRelay(ch, nextOn);
      autoShed[ch]  = false;
      manualOff[ch] = !nextOn;
      lastActionMs  = millis();
      snprintf(alertMsg, sizeof(alertMsg), "Manual CH%u %s", chNum, nextOn ? "ON" : "OFF");
      samplePower();
      publishTelemetry();
    }
  } else if (c == "SHED_NONCRIT") {
    for (int rank = 1; rank <= 2; rank++) {
      uint8_t ch = prioOrder[rank];
      applyRelay(ch, false);
      autoShed[ch] = true;
    }
    lastActionMs = millis();
    overloadStartMs = 0;
    setAlert("Emergency shed: P2 & P3 cut");
    samplePower();
    publishTelemetry();
  } else if (c == "RESET") {
    for (uint8_t ch = 0; ch < 3; ch++) {
      manualOff[ch] = false;
      autoShed[ch]  = false;
      applyRelay(ch, true);
    }
    lastActionMs = millis();
    overloadStartMs = 0;
    setAlert("All loads restored");
    samplePower();
    publishTelemetry();
  }
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  handleCommand(msg);
}

void maintainNetwork(unsigned long now) {
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWifiTryMs >= NET_RETRY_MS) {
      lastWifiTryMs = now;
      WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
    }
    return;
  }
  if (!mqtt.connected()) {
    if (now - lastMqttTryMs >= NET_RETRY_MS) {
      lastMqttTryMs = now;
      String clientId = "wokwi-gridctrl-" + String(random(10000, 99999));
      if (mqtt.connect(clientId.c_str())) {
        mqtt.subscribe(topicControl.c_str());
        Serial.println("[MQTT] Connected -> " + topicTelemetry);
        publishTelemetry();
      }
    }
  } else {
    mqtt.loop();
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    applyRelay(i, true);
  }

  topicTelemetry = String(TOPIC_PREFIX) + "/telemetry";
  topicControl   = String(TOPIC_PREFIX) + "/control";

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(512);

  lastActionMs = millis();
  samplePower();
  Serial.println("GridCtrl Wokwi ready — open https://smartloadmanagement.web.app");
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    samplePower();
    runBudgetControl(now);
  }
  maintainNetwork(now);
  if (now - lastPubMs >= TELEMETRY_MS) {
    lastPubMs = now;
    publishTelemetry();
  }
}
