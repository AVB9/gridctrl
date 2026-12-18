/*
 * ============================================================================
 * IoT-Based Smart Load Management — Wokwi Simulation Firmware (ESP32)
 * 5th Energy Conservation Week 2026 Make-a-Thon · SENSE, VIT-AP University
 * ============================================================================
 * Live Dashboard : https://smartloadmanagement.web.app
 * MQTT Broker    : broker.hivemq.com:1883
 * Topics         : smartload/demo01/telemetry (pub)
 *                  smartload/demo01/control   (sub)
 *
 * Wokwi Controls:
 *   - Dashboard slider / buttons -> live MQTT sync (LIMIT, PRIO, TOGGLE, SHED_NONCRIT, RESET)
 *   - Potentiometer (D34)        -> inject +0.0 W to +12.0 W load surge live
 *   - SSD1306 OLED (D21/D22)     -> live V, I, W, Budget bar, Relay/Shed status
 *   - Serial Monitor (115200)    -> type STATUS, LIMIT:10.0, TOGGLE:1, PRIO:0,2,1, SHED_NONCRIT, RESET
 */

#include <WiFi.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ============================================================================
// 1. WI-FI & MQTT CONFIGURATION
// ============================================================================
const char* WIFI_SSID    = "Wokwi-GUEST";
const char* WIFI_PASS    = "";
const int   WIFI_CHANNEL = 6;  // Fast-connect channel in Wokwi

const char* MQTT_BROKER  = "broker.hivemq.com";
const uint16_t MQTT_PORT = 1883;
const char* TOPIC_PREFIX = "smartload/demo01";  // Match dashboard footer TOPIC

// ============================================================================
// 2. HARDWARE PIN MAP & LOAD PROFILES (MATCHES smartloadmanagement.web.app)
// ============================================================================
const uint8_t RELAY_PINS[3]   = { 25, 26, 27 };  // CH1=D25, CH2=D26, CH3=D27
const char*   LOAD_NAMES[3]   = { "Luminor LED", "12V Fan", "RS-555 Motor" };
const float   LOAD_WATTS[3]   = { 3.0f, 8.4f, 10.2f };  // Sum = 21.6 W
const bool    RELAY_ACTIVE_LOW = false;          // Wokwi relay module is active-HIGH

const uint8_t PIN_POT_SURGE   = 34;              // ADC1_CH6 (safe with Wi-Fi ON)
const float   MAX_SURGE_W     = 12.0f;           // Potentiometer injects 0..12 W surge
const float   V_BUS_NOMINAL   = 12.0f;

// ============================================================================
// 3. EDGE PROTECTION PARAMETERS (OFFLINE-FIRST)
// ============================================================================
float energyBudgetW                 = 15.0f;  // Default Energy Budget (W)
const float MIN_BUDGET_W            = 3.0f;
const float MAX_BUDGET_W            = 30.0f;
const float HYSTERESIS_W            = 1.5f;   // Headroom deadband before restore
const unsigned long SAMPLE_MS       = 100;    // 10 Hz edge control loop
const unsigned long DEBOUNCE_MS     = 1800;   // 1.8 s motor-inrush debounce
const unsigned long SHED_SETTLE_MS  = 600;    // Pause between cascading shed tiers
const unsigned long RESTORE_DELAY_MS = 4000;  // 4.0 s staggered restore cooldown
const unsigned long TELEMETRY_MS    = 500;    // 2 Hz MQTT publish (keeps dashboard LIVE)
const unsigned long OLED_MS         = 250;    // 4 Hz OLED refresh
const unsigned long NET_RETRY_MS    = 4000;   // Non-blocking reconnect cadence

// ============================================================================
// 4. RUNTIME STATE & PERIPHERALS
// ============================================================================
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledReady = false;

// prioOrder[0] = P1 (RS-555, shed last), prioOrder[1] = P2 (CPU Fan), prioOrder[2] = P3 (LED, shed first)
uint8_t prioOrder[3] = { 2, 1, 0 };
bool relayState[3]   = { true, true, true };
bool autoShed[3]     = { false, false, false };
bool manualOff[3]    = { false, false, false };

float busVoltageV    = V_BUS_NOMINAL;
float busCurrentA    = 0.0f;
float busPowerW      = 0.0f;
float surgeW         = 0.0f;
char  alertMsg[64]   = "System nominal";

unsigned long lastSampleMs    = 0;
unsigned long overloadStartMs = 0;
unsigned long lastActionMs    = 0;
unsigned long lastPubMs       = 0;
unsigned long lastOledMs      = 0;
unsigned long lastWifiTryMs   = 0;
unsigned long lastMqttTryMs   = 0;

String topicTelemetry;
String topicControl;

// ============================================================================
// 5. RELAY & STATUS HELPERS
// ============================================================================
void applyRelayHardware(uint8_t ch, bool on) {
  relayState[ch] = on;
  bool level = RELAY_ACTIVE_LOW ? !on : on;
  digitalWrite(RELAY_PINS[ch], level ? HIGH : LOW);
}

void setAlert(const char* msg) {
  strncpy(alertMsg, msg, sizeof(alertMsg) - 1);
  alertMsg[sizeof(alertMsg) - 1] = '\0';
}

// ============================================================================
// 6. SIMULATED INA219 POWER SAMPLING (LOADS + LIVE SURGE KNOB)
// ============================================================================
void samplePower() {
  int rawAdc = analogRead(PIN_POT_SURGE);  // 0..4095
  surgeW = (rawAdc / 4095.0f) * MAX_SURGE_W;
  if (surgeW < 0.15f) surgeW = 0.0f;       // Clean zero at bottom of knob

  float activeW = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    if (relayState[i]) activeW += LOAD_WATTS[i];
  }

  // Slight realistic bus droop under load (12.00 V -> ~11.82 V at 20 W)
  busPowerW   = activeW + surgeW;
  busVoltageV = V_BUS_NOMINAL - (busPowerW * 0.008f);
  busCurrentA = (busVoltageV > 0.1f) ? (busPowerW / busVoltageV) : 0.0f;
}

// ============================================================================
// 7. CORE EDGE CONTROL LOOP (OFFLINE-FIRST SHEDDING & STAGGERED RESTORE)
// ============================================================================
void runBudgetControl(unsigned long now) {
  if (busPowerW > energyBudgetW) {
    if (overloadStartMs == 0) {
      overloadStartMs = now;
      setAlert("Over budget — debouncing");
    }

    if ((now - overloadStartMs >= DEBOUNCE_MS) && (now - lastActionMs >= SHED_SETTLE_MS)) {
      bool shedDone = false;
      // Shed P3 (rank 2) -> P2 (rank 1) -> P1 (rank 0) if budget is still exceeded
      for (int rank = 2; rank >= 0; rank--) {
        uint8_t ch = prioOrder[rank];
        if (relayState[ch]) {
          applyRelayHardware(ch, false);
          autoShed[ch] = true;
          lastActionMs = now;
          overloadStartMs = 0;
          snprintf(alertMsg, sizeof(alertMsg), "Auto-shed CH%u (%s)", ch + 1, LOAD_NAMES[ch]);
          Serial.println(alertMsg);
          shedDone = true;
          break;
        }
      }
      if (!shedDone) {
        setAlert("All loads shed — budget exceeded");
      }
    }
  } else {
    overloadStartMs = 0;

    // Staggered restore: P1 (rank 0) -> P2 (rank 1) -> P3 (rank 2) once hysteresis headroom holds
    if (now - lastActionMs >= RESTORE_DELAY_MS) {
      for (int rank = 0; rank <= 2; rank++) {
        uint8_t ch = prioOrder[rank];
        if (autoShed[ch] && !relayState[ch] && !manualOff[ch]) {
          if (busPowerW + LOAD_WATTS[ch] <= (energyBudgetW - HYSTERESIS_W)) {
            applyRelayHardware(ch, true);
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
      if (surgeW > 0.2f) {
        snprintf(alertMsg, sizeof(alertMsg), "Nominal (+%.1fW surge)", surgeW);
      } else {
        setAlert("System nominal");
      }
    }
  }
}

// ============================================================================
// 8. LIVE SSD1306 OLED POWER METER DISPLAY
// ============================================================================
void updateOled() {
  if (!oledReady) return;

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);

  // Header + MQTT badge
  oled.setCursor(0, 0);
  oled.print("SMART LOAD");
  oled.setCursor(86, 0);
  oled.print(mqtt.connected() ? "MQTT:OK" : "OFFLINE");
  oled.drawFastHLine(0, 10, 128, SSD1306_WHITE);

  // Power & Budget
  oled.setCursor(0, 14);
  oled.printf("P:%5.2fW  Cap:%4.1fW", busPowerW, energyBudgetW);
  oled.setCursor(0, 24);
  oled.printf("V:%5.2fV  I:%5.2fA", busVoltageV, busCurrentA);

  // Budget progress bar
  int barW = (int)(min(1.0f, busPowerW / max(0.1f, energyBudgetW)) * 124.0f);
  oled.drawRect(0, 35, 128, 7, SSD1306_WHITE);
  if (barW > 0) oled.fillRect(2, 37, barW, 3, SSD1306_WHITE);

  // Channel states
  oled.setCursor(0, 45);
  for (uint8_t i = 0; i < 3; i++) {
    const char* tag = autoShed[i] ? "SHD" : (relayState[i] ? "ON " : "OFF");
    oled.printf("C%u:%s ", i + 1, tag);
  }

  // Alert ticker (truncated to 21 chars)
  oled.setCursor(0, 56);
  char shortAlert[22];
  strncpy(shortAlert, alertMsg, 21);
  shortAlert[21] = '\0';
  oled.print(shortAlert);

  oled.display();
}

// ============================================================================
// 9. MQTT TELEMETRY & COMMAND HANDLER (100% MATCH TO smartloadmanagement.web.app)
// ============================================================================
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
  Serial.print("CMD <- ");
  Serial.println(c);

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
      bool valid = (p0 >= 0 && p0 <= 2 && p1 >= 0 && p1 <= 2 && p2 >= 0 && p2 <= 2 &&
                    p0 != p1 && p1 != p2 && p0 != p2);
      if (valid) {
        prioOrder[0] = (uint8_t)p0;
        prioOrder[1] = (uint8_t)p1;
        prioOrder[2] = (uint8_t)p2;
        // Protect newly promoted P1 if it was auto-shed
        if (autoShed[prioOrder[0]] && !manualOff[prioOrder[0]]) {
          autoShed[prioOrder[0]] = false;
          applyRelayHardware(prioOrder[0], true);
        }
        setAlert("Priority order updated");
        publishTelemetry();
      }
    }
  } else if (c.startsWith("TOGGLE:")) {
    int chNum = c.substring(7).toInt();
    if (chNum >= 1 && chNum <= 3) {
      uint8_t ch = (uint8_t)(chNum - 1);
      bool nextOn = !relayState[ch];
      applyRelayHardware(ch, nextOn);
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
      applyRelayHardware(ch, false);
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
      applyRelayHardware(ch, true);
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

void maintainNetworkNonBlocking(unsigned long now) {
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
      String clientId = "wokwi-slm-" + String(random(10000, 99999));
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

void handleSerialCommands() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.equalsIgnoreCase("STATUS")) {
    Serial.printf("V=%.2fV I=%.3fA P=%.2fW (Surge=%.1fW) Budget=%.1fW Relays=[%d,%d,%d] Shed=[%d,%d,%d] | %s\n",
      busVoltageV, busCurrentA, busPowerW, surgeW, energyBudgetW,
      relayState[0], relayState[1], relayState[2],
      autoShed[0], autoShed[1], autoShed[2], alertMsg);
  } else if (line.length() > 0) {
    handleCommand(line);
  }
}

// ============================================================================
// 10. SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println("\n=== Smart Load Management — Wokwi Simulation ===");

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    applyRelayHardware(i, false);
  }
  delay(200);
  for (uint8_t i = 0; i < 3; i++) {
    applyRelayHardware(i, true);
    delay(250);
  }

  analogReadResolution(12);
  Wire.begin(21, 22);
  oledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledReady) {
    oled.clearDisplay();
    oled.display();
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
  updateOled();
  Serial.println("Ready. Open https://smartloadmanagement.web.app (topic: smartload/demo01)");
}

void loop() {
  unsigned long now = millis();

  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    samplePower();
    runBudgetControl(now);
  }

  maintainNetworkNonBlocking(now);

  if (now - lastPubMs >= TELEMETRY_MS) {
    lastPubMs = now;
    publishTelemetry();
  }

  if (now - lastOledMs >= OLED_MS) {
    lastOledMs = now;
    updateOled();
  }

  handleSerialCommands();
}
