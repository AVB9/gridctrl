/*
 * ============================================================================
 * IoT-Based Smart Load Management — ESP32 Firmware (Wokwi & Hardware Ready)
 * ============================================================================
 * Features:
 *   1. Local priority load shedding (runs on ESP32 even if Wi-Fi drops)
 *   2. Dynamic Priority Reordering over MQTT ("PRIO:0,2,1,3")
 *   3. Operating Modes: AUTO, PEAK (5.5 W peak-hour limit), MANUAL
 *   4. 2 s overload delay + 4 s staggered restore with 1.5 W safety margin
 *   5. Emergency Non-Critical Shed ("SHED_NONCRIT") & Full Restore ("RESET")
 */

#include <WiFi.h>               // Built-in ESP32 Wi-Fi library
#include <PubSubClient.h>       // MQTT client for cloud telemetry & control

// ============================================================================
// 1. WI-FI & MQTT CLOUD SETTINGS
// ============================================================================
const char* WIFI_SSID   = "Wokwi-GUEST";      // Swap with phone hotspot / lab Wi-Fi on hardware
const char* WIFI_PASS   = "";
const char* MQTT_BROKER = "broker.hivemq.com";
const int   MQTT_PORT   = 1883;

const char* TOPIC_TELEMETRY = "smartload/demo01/telemetry";
const char* TOPIC_CONTROL   = "smartload/demo01/control";

// ============================================================================
// 2. HARDWARE PIN MAPPING & LOAD PROFILES
// ============================================================================
const int   RELAY_PINS[4] = {26, 25, 33, 32}; // Physical GPIOs for LOAD 1..LOAD 4
const char* LOAD_NAMES[4] = {"LOAD 1", "LOAD 2", "LOAD 3", "LOAD 4"};
const float LOAD_WATTS[4] = {1.2f, 1.8f, 2.5f, 3.6f}; // Stepped loads (Sum = 9.1 W)

// Set to `true` for physical 5V active-low opto-isolated relay boards
const bool RELAY_ACTIVE_LOW = false;

// ============================================================================
// 3. LOAD-SHEDDING PARAMETERS & OPERATING MODES
// ============================================================================
float powerLimitW = 10.0f;                   // Normal rated power limit (Watts)
const float PEAK_LIMIT_W     = 5.5f;         // Stricter peak-hour demand limit in PEAK mode
const float RESTORE_MARGIN_W = 1.5f;         // Safety margin before restoring a shed load
const unsigned long SHED_DELAY_MS    = 2000; // 2 s overload delay (ignores startup spikes)
const unsigned long RESTORE_DELAY_MS = 4000; // 4 s staggered restore delay

// Operating Mode: "AUTO", "PEAK", or "MANUAL"
String opMode = "AUTO";

// Dynamic priority order: priorityOrder[0] = P1 (Protected), priorityOrder[3] = P4 (Shed First)
int priorityOrder[4] = {0, 1, 2, 3};

// ============================================================================
// 4. RUNTIME STATE & PERIPHERALS
// ============================================================================
bool manualOff[4] = {false, false, false, false}; // Turned off manually by user
bool autoShed[4]  = {false, false, false, false}; // Cut automatically by ESP32 protection

unsigned long overloadStartMs = 0;
unsigned long safeStartMs     = 0;
unsigned long lastPublishMs   = 0;
unsigned long lastMqttTryMs   = 0;
String lastAlert = "System nominal";

WiFiClient espClient;
PubSubClient mqtt(espClient);

// ============================================================================
// 5. HELPER FUNCTIONS
// ============================================================================
bool isChannelOn(int ch) {
  return (!manualOff[ch] && !autoShed[ch]);
}

void applyRelays() {
  for (int ch = 0; ch < 4; ch++) {
    bool on = isChannelOn(ch);
    digitalWrite(RELAY_PINS[ch], RELAY_ACTIVE_LOW ? !on : on);
  }
}

float getEffectiveLimitW() {
  if (opMode == "PEAK") {
    return (powerLimitW < PEAK_LIMIT_W) ? powerLimitW : PEAK_LIMIT_W;
  }
  return powerLimitW;
}

// Virtual power model for Wokwi (sum of active loads; lower limit on dashboard or use PEAK mode to trigger shedding)
// REAL HARDWARE SWAP: replace this function body with `return ina219.getPower_mW() / 1000.0f;`
float readTotalWatts() {
  float activeLoadsW = 0.0f;
  for (int ch = 0; ch < 4; ch++) {
    if (isChannelOn(ch)) activeLoadsW += LOAD_WATTS[ch];
  }
  return activeLoadsW;
}

void publishTelemetry(float voltage, float current, float watts) {
  char json[340];
  snprintf(
    json, sizeof(json),
    "{\"voltage\":%.2f,\"current\":%.2f,\"power\":%.2f,\"limit\":%.1f,\"effLimit\":%.1f,"
    "\"mode\":\"%s\",\"prio\":[%d,%d,%d,%d],"
    "\"relays\":[%d,%d,%d,%d],\"shed\":[%d,%d,%d,%d],\"alert\":\"%s\"}",
    voltage, current, watts, powerLimitW, getEffectiveLimitW(),
    opMode.c_str(),
    priorityOrder[0], priorityOrder[1], priorityOrder[2], priorityOrder[3],
    isChannelOn(0), isChannelOn(1), isChannelOn(2), isChannelOn(3),
    autoShed[0], autoShed[1], autoShed[2], autoShed[3],
    lastAlert.c_str()
  );

  if (mqtt.connected()) {
    mqtt.publish(TOPIC_TELEMETRY, json);
  }
  Serial.println(json);
}

// Handles commands from web dashboard:
// "TOGGLE:1..4", "LIMIT:7.5", "PRIO:0,2,1,3", "MODE:AUTO|PEAK|MANUAL", "SHED_NONCRIT", "RESET"
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();

  if (msg.startsWith("TOGGLE:")) {
    int ch = msg.substring(7).toInt() - 1;
    if (ch >= 0 && ch < 4) {
      manualOff[ch] = !manualOff[ch];
      if (!manualOff[ch]) autoShed[ch] = false;
      applyRelays();
      lastAlert = String("Manual toggle: ") + LOAD_NAMES[ch];
    }
  } else if (msg.startsWith("LIMIT:")) {
    float newLimit = msg.substring(6).toFloat();
    if (newLimit >= 1.0f && newLimit <= 24.0f) {
      powerLimitW = newLimit;
      overloadStartMs = 0;
      safeStartMs = 0;
      lastAlert = "Rated limit set to " + String(powerLimitW, 1) + " W";
    }
  } else if (msg.startsWith("MODE:")) {
    String m = msg.substring(5);
    if (m == "AUTO" || m == "PEAK" || m == "MANUAL") {
      opMode = m;
      overloadStartMs = 0;
      safeStartMs = 0;
      lastAlert = "Operating mode switched to " + opMode;
    }
  } else if (msg.startsWith("PRIO:")) {
    int parsed[4] = {-1, -1, -1, -1};
    bool seen[4]  = {false, false, false, false};
    String rest = msg.substring(5);
    int pos = 0;
    bool valid = true;
    for (int k = 0; k < 4; k++) {
      int comma = rest.indexOf(',', pos);
      String token = (comma == -1) ? rest.substring(pos) : rest.substring(pos, comma);
      int val = token.toInt();
      if (val < 0 || val > 3 || seen[val]) { valid = false; break; }
      seen[val] = true;
      parsed[k] = val;
      if (comma == -1 && k < 3) { valid = false; break; }
      pos = comma + 1;
    }
    if (valid) {
      for (int k = 0; k < 4; k++) priorityOrder[k] = parsed[k];
      autoShed[priorityOrder[0]] = false;
      applyRelays();
      lastAlert = String("Priority order updated (P1: ") + LOAD_NAMES[priorityOrder[0]] + ")";
    }
  } else if (msg == "SHED_NONCRIT") {
    for (int rank = 1; rank <= 3; rank++) {
      autoShed[priorityOrder[rank]] = true;
    }
    applyRelays();
    lastAlert = "Emergency shed: all non-critical loads cut";
  } else if (msg == "RESET") {
    for (int ch = 0; ch < 4; ch++) {
      manualOff[ch] = false;
      autoShed[ch]  = false;
    }
    applyRelays();
    overloadStartMs = 0;
    safeStartMs = 0;
    lastAlert = "All loads restored";
  }

  float w = readTotalWatts();
  publishTelemetry(12.0f, w / 12.0f, w);
}

void ensureConnections() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!mqtt.connected() && millis() - lastMqttTryMs > 5000) {
    lastMqttTryMs = millis();
    String clientId = "ESP32-SLM-" + String(random(1000, 9999));
    if (mqtt.connect(clientId.c_str())) {
      mqtt.subscribe(TOPIC_CONTROL);
      Serial.println("[MQTT] Connected to HiveMQ");
    }
  }
}

// ============================================================================
// 6. SETUP (RUNS ONCE ON BOOT)
// ============================================================================
void setup() {
  Serial.begin(115200);

  for (int ch = 0; ch < 4; ch++) {
    pinMode(RELAY_PINS[ch], OUTPUT);
  }
  applyRelays();

  Serial.print("Connecting to Wi-Fi");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long startWait = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startWait < 8000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? " Connected!" : " Offline mode (local protection active)");

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
}

// ============================================================================
// 7. MAIN LOOP (RUNS FOREVER)
// ============================================================================
void loop() {
  ensureConnections();
  mqtt.loop();

  float totalWatts = readTotalWatts();
  float voltageV   = 12.0f;
  float currentA   = totalWatts / voltageV;
  float activeCap  = getEffectiveLimitW();
  unsigned long now = millis();

  if (opMode != "MANUAL") {
    if (totalWatts > activeCap) {
      safeStartMs = 0;
      if (overloadStartMs == 0) overloadStartMs = now;

      if (now - overloadStartMs >= SHED_DELAY_MS) {
        for (int rank = 3; rank >= 1; rank--) {
          int ch = priorityOrder[rank];
          if (isChannelOn(ch)) {
            autoShed[ch] = true;
            applyRelays();
            totalWatts = readTotalWatts();
            currentA = totalWatts / voltageV;
            lastAlert = String("Overload! Shed ") + LOAD_NAMES[ch] + " (Rank " + String(rank + 1) + ")";
            publishTelemetry(voltageV, currentA, totalWatts);
            break;
          }
        }
        overloadStartMs = now;
      }
    } else {
      overloadStartMs = 0;

      int toRestoreCh = -1;
      for (int rank = 1; rank <= 3; rank++) {
        int ch = priorityOrder[rank];
        if (autoShed[ch] && !manualOff[ch] && (totalWatts + LOAD_WATTS[ch] <= activeCap - RESTORE_MARGIN_W)) {
          toRestoreCh = ch;
          break;
        }
      }

      if (toRestoreCh != -1) {
        if (safeStartMs == 0) safeStartMs = now;
        if (now - safeStartMs >= RESTORE_DELAY_MS) {
          autoShed[toRestoreCh] = false;
          applyRelays();
          totalWatts = readTotalWatts();
          currentA = totalWatts / voltageV;
          lastAlert = String("Power safe — restored ") + LOAD_NAMES[toRestoreCh];
          publishTelemetry(voltageV, currentA, totalWatts);
          safeStartMs = now;
        }
      } else {
        safeStartMs = 0;
      }
    }
  } else {
    overloadStartMs = 0;
    safeStartMs = 0;
  }

  if (now - lastPublishMs >= 1000) {
    lastPublishMs = now;
    publishTelemetry(voltageV, currentA, totalWatts);
  }
}
