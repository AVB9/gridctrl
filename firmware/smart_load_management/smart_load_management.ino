/*
 * IoT-Based Smart Load Management — Core ESP32 Firmware
 * 5th Energy Conservation Week 2026 Make-a-Thon · SENSE, VIT-AP University
 *
 * Compatible with live dashboard: https://smartloadmanagement.web.app
 * MQTT Broker: broker.hivemq.com:1883
 * Topics: <TOPIC_PREFIX>/telemetry (pub) | <TOPIC_PREFIX>/control (sub)
 *
 * Required Arduino Library:
 *   - PubSubClient (by Nick O'Leary)
 * Optional (ONLY if SENSOR_MODE == SENSOR_INA219):
 *   - Adafruit INA219
 */

#include <WiFi.h>
#include <PubSubClient.h>

// ============================================================================
// 1. QUICK BENCH CONFIGURATION (EDIT THESE FIRST)
// ============================================================================
const char* WIFI_SSID     = "YOUR_HOTSPOT_SSID";
const char* WIFI_PASS     = "YOUR_HOTSPOT_PASS";
const char* MQTT_BROKER   = "broker.hivemq.com";
const uint16_t MQTT_PORT  = 1883;
const char* TOPIC_PREFIX  = "smartload/gridctrl";  // Match dashboard footer TOPIC

// Relay pins (D27 = CH1 LED [P3], D26 = CH2 Fan [P2], D25 = CH3 RS-555 [P1])
const uint8_t RELAY_PINS[3] = { 27, 26, 25 };
#define RELAY_ON             LOW     // Change to HIGH if your relay board is active-HIGH
#define RELAY_OFF            HIGH
#define RELAY_USE_HIGHZ_OFF  false   // Set true if 3.3V HIGH doesn't fully turn off a 5V active-LOW relay

// Select ONE sensing mode:
#define SENSOR_ESTIMATED  0   // Calibrated per-channel PSU watts (works with ZERO sensors)
#define SENSOR_SHUNT      1   // Plan B: 1.0 Ohm shunt/rheostat -> D34 (ADC1_CH6)
#define SENSOR_INA219     2   // Plan A: INA219 I2C (D21 SDA, D22 SCL)
#define SENSOR_ACS712     3   // Plan C: ACS712 5A via 1k/2k divider -> D34

#define SENSOR_MODE       SENSOR_INA219

// Bench calibration constants (from Wiring_Board.html Checks)
const float V_BUS_FIXED     = 12.0f;  // Exact PSU CH1 voltage with loads ON
const float R_SHUNT_OHMS    = 1.00f;  // Measured shunt/rheostat resistance (Plan B)
const float ZERO_OFFSET_A   = 0.00f;  // Raw sensor amps with all relays OFF
const float CAL_FACTOR      = 1.00f;  // I_psu / I_esp at all-loads-ON

// Measured per-channel nominal currents (Amps) from Bench Check #2
// Used for: (a) SENSOR_ESTIMATED mode, and (b) safe staggered restore headroom check
float I_CH_NOMINAL[3] = {
  0.015f,  // CH1 (D25): Luminor LED + 270 Ohm (~0.18 W) — measured at 12V
  0.370f,  // CH2 (D26): CPU Fan (~4.44 W) — measured at 12V
  0.500f   // CH3 (D27): RS-555 DC Motor (~6.00 W) — measured at 12V
};

// Energy Budget & edge protection parameters
float energyBudgetW                 = 15.0f;   // Default Energy Budget (W)
const float MIN_BUDGET_W            = 3.0f;
const float MAX_BUDGET_W            = 30.0f;
const float HYSTERESIS_W            = 1.5f;    // Deadband below budget before restore
const float RESTORE_MARGIN_MULT     = 1.10f;   // +10% safety margin on estimated load wattage
const unsigned long SAMPLE_MS       = 100;     // 10 Hz edge control loop
const unsigned long DEBOUNCE_MS     = 1800;    // Inrush/overload debounce (1.5 - 2.0 s)
const unsigned long SHED_SETTLE_MS  = 600;     // Wait after shedding before checking next tier
const unsigned long RESTORE_DELAY_MS = 4000;   // Staggered restore cooldown
const unsigned long TELEMETRY_MS    = 500;     // MQTT publish interval
const unsigned long NET_RETRY_MS    = 5000;    // Non-blocking Wi-Fi/MQTT retry interval

const uint8_t PIN_ADC_CURRENT       = 34;      // ADC1_CH6 (safe with Wi-Fi ON)

#if SENSOR_MODE == SENSOR_INA219
  #include <Wire.h>
  #include <Adafruit_INA219.h>
  Adafruit_INA219 ina219;
  bool inaReady = false;
#endif

// ============================================================================
// 2. RUNTIME STATE
// ============================================================================
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// Priority order: prioOrder[0] = P1 (RS-555, shed last), prioOrder[1] = P2 (CPU Fan), prioOrder[2] = P3 (LED, shed first)
uint8_t prioOrder[3]  = { 2, 1, 0 };
bool relayState[3]    = { true, true, true };   // Desired/actual relay ON/OFF
bool autoShed[3]      = { false, false, false }; // True if turned off by budget protection
bool manualOff[3]     = { false, false, false }; // True if user explicitly turned OFF

float busVoltageV     = V_BUS_FIXED;
float busCurrentA     = 0.0f;
float busPowerW       = 0.0f;
char  alertMsg[64]    = "System nominal";

unsigned long lastSampleMs    = 0;
unsigned long overloadStartMs = 0;
unsigned long lastActionMs    = 0;
unsigned long lastPubMs       = 0;
unsigned long lastWifiTryMs   = 0;
unsigned long lastMqttTryMs   = 0;

String topicTelemetry;
String topicControl;

// ============================================================================
// 3. RELAY HARDWARE CONTROL (ZERO BOOT SLAM + OPTIONAL HIGH-Z OFF)
// ============================================================================
void applyRelayHardware(uint8_t ch, bool on) {
  relayState[ch] = on;
  uint8_t pin = RELAY_PINS[ch];

  if (on) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, RELAY_ON);
  } else {
    #if RELAY_USE_HIGHZ_OFF
      pinMode(pin, INPUT);  // High-Z prevents 5V->3.3V optocoupler leakage
    #else
      digitalWrite(pin, RELAY_OFF);
      pinMode(pin, OUTPUT);
    #endif
  }
}

void setAlert(const char* msg) {
  strncpy(alertMsg, msg, sizeof(alertMsg) - 1);
  alertMsg[sizeof(alertMsg) - 1] = '\0';
}

// ============================================================================
// 4. SENSING (MODULAR: ESTIMATED / SHUNT / INA219 / ACS712)
// ============================================================================
void samplePower() {
  #if SENSOR_MODE == SENSOR_INA219
    if (inaReady) {
      busVoltageV = ina219.getBusVoltage_V();
      float rawA  = ina219.getCurrent_mA() / 1000.0f;
      busCurrentA = max(0.0f, (rawA - ZERO_OFFSET_A) * CAL_FACTOR);
    } else {
      busVoltageV = V_BUS_FIXED;
      busCurrentA = 0.0f;
    }

  #elif SENSOR_MODE == SENSOR_SHUNT
    // Average 64 factory-calibrated millivolt samples to reject brush noise
    uint32_t sumMv = 0;
    for (int i = 0; i < 64; i++) {
      sumMv += analogReadMilliVolts(PIN_ADC_CURRENT);
    }
    float vShunt = (sumMv / 64.0f) / 1000.0f;
    float rawA   = vShunt / R_SHUNT_OHMS;
    busVoltageV  = V_BUS_FIXED;
    busCurrentA  = max(0.0f, (rawA - ZERO_OFFSET_A) * CAL_FACTOR);

  #elif SENSOR_MODE == SENSOR_ACS712
    // 1k / 2k divider scales 5V sensor output by 2/3 -> multiply back by 1.5
    uint32_t sumMv = 0;
    for (int i = 0; i < 64; i++) {
      sumMv += analogReadMilliVolts(PIN_ADC_CURRENT);
    }
    float vOut   = ((sumMv / 64.0f) / 1000.0f) * 1.50f;
    float rawA   = (vOut - 2.50f) / 0.185f;  // 5A ACS712 sensitivity = 185 mV/A
    busVoltageV  = V_BUS_FIXED;
    busCurrentA  = max(0.0f, (rawA - ZERO_OFFSET_A) * CAL_FACTOR);

  #else
    // SENSOR_ESTIMATED: Calibrated sum of active channels (zero-sensor fallback)
    busVoltageV = V_BUS_FIXED;
    float sumA  = 0.0f;
    for (uint8_t i = 0; i < 3; i++) {
      if (relayState[i]) sumA += I_CH_NOMINAL[i];
    }
    busCurrentA = sumA;
  #endif

  busPowerW = busVoltageV * busCurrentA;
}

// ============================================================================
// 5. CORE EDGE CONTROL LOGIC (OFFLINE-FIRST PRIORITY SHEDDING & RESTORE)
// ============================================================================
void runBudgetControl(unsigned long now) {
  if (busPowerW > energyBudgetW) {
    if (overloadStartMs == 0) {
      overloadStartMs = now;
      setAlert("Over budget — debouncing");
    }

    if ((now - overloadStartMs >= DEBOUNCE_MS) && (now - lastActionMs >= SHED_SETTLE_MS)) {
      // Shed lowest priority active load first: P3 (rank 2) -> P2 (rank 1) -> P1 (rank 0)
      bool shedDone = false;
      for (int rank = 2; rank >= 0; rank--) {
        uint8_t ch = prioOrder[rank];
        if (relayState[ch]) {
          applyRelayHardware(ch, false);
          autoShed[ch] = true;
          lastActionMs = now;
          overloadStartMs = 0;
          snprintf(alertMsg, sizeof(alertMsg), "Auto-shed CH%u (P%d) to hold budget", ch + 1, rank + 1);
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

    // Staggered restore: highest priority first (P1 -> P2 -> P3)
    if (now - lastActionMs >= RESTORE_DELAY_MS) {
      for (int rank = 0; rank <= 2; rank++) {
        uint8_t ch = prioOrder[rank];
        if (autoShed[ch] && !relayState[ch] && !manualOff[ch]) {
          float estW = I_CH_NOMINAL[ch] * busVoltageV * RESTORE_MARGIN_MULT;
          if (busPowerW + estW <= (energyBudgetW - HYSTERESIS_W)) {
            applyRelayHardware(ch, true);
            autoShed[ch] = false;
            lastActionMs = now;
            snprintf(alertMsg, sizeof(alertMsg), "Restored CH%u (P%d)", ch + 1, rank + 1);
            Serial.println(alertMsg);
            return;
          }
        }
      }
    }

    // Update nominal status if no loads are currently shed
    bool anyShed = autoShed[0] || autoShed[1] || autoShed[2];
    if (!anyShed) {
      setAlert("System nominal");
    }
  }
}

// ============================================================================
// 6. MQTT TELEMETRY & COMMAND HANDLER (MATCHES smartloadmanagement.web.app)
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
      Serial.println("Wi-Fi reconnecting (edge safety stays active)...");
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }

  if (!mqtt.connected()) {
    if (now - lastMqttTryMs >= NET_RETRY_MS) {
      lastMqttTryMs = now;
      String clientId = "esp32-slm-" + String((uint32_t)ESP.getEfuseMac(), HEX);
      if (mqtt.connect(clientId.c_str())) {
        mqtt.subscribe(topicControl.c_str());
        Serial.println("MQTT connected & subscribed: " + topicControl);
        publishTelemetry();
      }
    }
  } else {
    mqtt.loop();
  }
}

// ============================================================================
// 7. SERIAL BENCH TEST COMMANDS (WORKS WITH ZERO WI-FI)
//    Type in Serial Monitor (115200 baud):
//      LIMIT:10.0   |   TOGGLE:1   |   PRIO:0,2,1   |   STATUS
// ============================================================================
void handleSerialCommands() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.equalsIgnoreCase("STATUS")) {
    Serial.printf("V=%.2fV I=%.3fA P=%.2fW Budget=%.1fW Relays=[%d,%d,%d] Shed=[%d,%d,%d] Alert=%s\n",
      busVoltageV, busCurrentA, busPowerW, energyBudgetW,
      relayState[0], relayState[1], relayState[2],
      autoShed[0], autoShed[1], autoShed[2], alertMsg);
  } else if (line.length() > 0) {
    handleCommand(line);
  }
}

// ============================================================================
// 8. SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Smart Load Management ESP32 Boot ===");

  // Initialize relays safely (OFF first to prevent boot-time relay slam)
  for (uint8_t i = 0; i < 3; i++) {
    applyRelayHardware(i, false);
  }
  delay(300);

  // Stagger initial turn-ON by 350 ms so motors don't spike together on boot
  for (uint8_t i = 0; i < 3; i++) {
    applyRelayHardware(i, true);
    delay(350);
  }

  #if SENSOR_MODE == SENSOR_INA219
    Wire.begin(21, 22);
    inaReady = ina219.begin();
    Serial.println(inaReady ? "INA219 ready." : "ERROR: INA219 not found on I2C!");
  #elif SENSOR_MODE == SENSOR_SHUNT || SENSOR_MODE == SENSOR_ACS712
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC_CURRENT, ADC_11db);
  #endif

  topicTelemetry = String(TOPIC_PREFIX) + "/telemetry";
  topicControl   = String(TOPIC_PREFIX) + "/control";

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(512);

  lastActionMs = millis();
  Serial.println("Ready. Edge protection active.");
}

void loop() {
  unsigned long now = millis();

  // 1. High-priority local edge control (100 ms, never blocked by Wi-Fi/MQTT)
  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    samplePower();
    runBudgetControl(now);
  }

  // 2. Non-blocking Wi-Fi + MQTT telemetry
  maintainNetworkNonBlocking(now);
  if (now - lastPubMs >= TELEMETRY_MS) {
    lastPubMs = now;
    publishTelemetry();
  }

  // 3. Local Serial Monitor control for quick bench testing
  handleSerialCommands();
}
