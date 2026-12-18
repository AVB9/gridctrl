/*
 * ============================================================================
 * GridCtrl — Bulletproof Core ESP32 Firmware (Hardware + INA219 + Failsafe)
 * 5th Energy Conservation Week 2026 Make-a-Thon · SENSE, VIT-AP University
 * ============================================================================
 * Target Board   : DOIT ESP32 DEVKIT V1 (Type-C, 30-pin)
 * Live Dashboard : https://smartloadmanagement.web.app
 * MQTT Broker    : broker.hivemq.com:1883
 * Topics         : smartload/gridctrl/telemetry (pub)
 *                  smartload/gridctrl/control   (sub)
 *
 * Wiring:
 *   - Relays : D25 -> CH3 (P1: RS-555), D26 -> CH2 (P2: CPU Fan), D27 -> CH1 (P3: Luminor LED)
 *   - INA219 : VCC -> 3V3, GND -> GND (shared with PSU), SDA -> D21, SCL -> D22
 *              VIN+ -> PSU CH1 (+12V), VIN- -> Relay COM bus
 *
 * Libraries (PlatformIO lib_deps or Arduino Library Manager):
 *   - knolleary/PubSubClient
 *   - adafruit/Adafruit INA219   (only required when SENSOR_MODE == SENSOR_INA219)
 */

#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <PubSubClient.h>

// ============================================================================
// 1. BENCH CONFIGURATION (EDIT WIFI CREDENTIALS BEFORE FLASHING)
// ============================================================================
const char*    WIFI_SSID    = "YOUR_HOTSPOT_SSID";  // Must be 2.4 GHz hotspot
const char*    WIFI_PASS    = "YOUR_HOTSPOT_PASS";
const char*    MQTT_BROKER  = "broker.hivemq.com";
const uint16_t MQTT_PORT    = 1883;
const char*    TOPIC_PREFIX = "smartload/gridctrl";

// Relay GPIOs indexed by channel:
//   ch 0 = CH1 (P3: Luminor LED) -> GPIO 27
//   ch 1 = CH2 (P2: CPU Fan)     -> GPIO 26
//   ch 2 = CH3 (P1: RS-555)      -> GPIO 25
const uint8_t RELAY_PINS[3] = { 27, 26, 25 };
#define RELAY_ON             LOW    // Change to HIGH if your relay board is active-HIGH
#define RELAY_OFF            HIGH
#define RELAY_USE_HIGHZ_OFF  false  // Set true if a 5V active-LOW relay stays dimly latched at 3.3V

// Sensing mode selector:
#define SENSOR_ESTIMATED  0   // Zero-sensor fallback using measured per-channel bench currents
#define SENSOR_SHUNT      1   // 1.0 Ohm shunt/rheostat -> GPIO 34
#define SENSOR_INA219     2   // INA219 I2C on D21 (SDA) / D22 (SCL) with auto-fallback
#define SENSOR_ACS712     3   // ACS712 5A via 1k/2k divider -> GPIO 34

#define SENSOR_MODE       SENSOR_INA219

// Calibration & measured bench constants (at 12.0 V DC)
const float V_BUS_FIXED     = 12.0f;
const float R_SHUNT_OHMS    = 1.00f;
const float ZERO_OFFSET_A   = 0.00f;
const float CAL_FACTOR      = 1.00f;

// Measured bench currents (Amps at 12 V) — used for restore headroom & INA219 failsafe
float I_CH_NOMINAL[3] = {
  0.015f,  // ch 0 / CH1 (D27, P3): Luminor LED + 270 Ohm (~0.18 W)
  0.370f,  // ch 1 / CH2 (D26, P2): CPU Fan (~4.44 W)
  0.500f   // ch 2 / CH3 (D25, P1): RS-555 DC Motor (~6.00 W)
};

// Edge protection & timing parameters
float energyBudgetW                  = 15.0f;  // Starts above 10.62 W total so all 3 begin ON
const float MIN_BUDGET_W             = 3.0f;
const float MAX_BUDGET_W             = 30.0f;
const float HYSTERESIS_W             = 1.5f;   // Headroom required before staggered restore
const float RESTORE_MARGIN_MULT      = 1.10f;  // +10% safety margin on estimated restore load
const unsigned long SAMPLE_MS        = 100;    // 10 Hz edge control loop
const unsigned long DEBOUNCE_MS      = 1800;   // 1.8 s motor-inrush / overload debounce
const unsigned long SHED_SETTLE_MS   = 600;    // Pause between cascading shed tiers
const unsigned long RESTORE_DELAY_MS = 4000;   // 4.0 s staggered restore cooldown
const unsigned long TELEMETRY_MS     = 500;    // 2 Hz MQTT publish (keeps GridCtrl LIVE)
const unsigned long NET_RETRY_MS     = 5000;   // Non-blocking Wi-Fi/MQTT retry interval
const unsigned long INA_RETRY_MS     = 5000;   // I2C auto-recovery retry interval

const uint8_t PIN_I2C_SDA            = 21;
const uint8_t PIN_I2C_SCL            = 22;
const uint8_t PIN_ADC_CURRENT        = 34;

#if SENSOR_MODE == SENSOR_INA219
  #include <Wire.h>
  #include <Adafruit_INA219.h>
  Adafruit_INA219 ina219;
  bool inaReady = false;
  uint8_t inaBadReads = 0;
  unsigned long lastInaTryMs = 0;
#endif

// ============================================================================
// 2. RUNTIME STATE
// ============================================================================
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// Priority order: rank 0 = P1 (RS-555, shed last), rank 1 = P2 (Fan), rank 2 = P3 (LED, shed first)
uint8_t prioOrder[3] = { 2, 1, 0 };
bool relayState[3]   = { false, false, false };
bool autoShed[3]     = { false, false, false };
bool manualOff[3]    = { false, false, false };
bool emergencyHold   = false;  // Holds SHED_NONCRIT until RESET / LIMIT / TOGGLE

float busVoltageV    = V_BUS_FIXED;
float busCurrentA    = 0.0f;
float busPowerW      = 0.0f;
char  alertMsg[64]   = "System nominal";

unsigned long lastSampleMs    = 0;
unsigned long overloadStartMs = 0;
unsigned long lastActionMs    = 0;
unsigned long lastPubMs       = 0;
unsigned long lastWifiTryMs   = 0;
unsigned long lastMqttTryMs   = 0;

String topicTelemetry;
String topicControl;

// ============================================================================
// 3. RELAY & STATUS HELPERS (ZERO BOOT SLAM + HIGH-Z OPTION)
// ============================================================================
void applyRelayHardware(uint8_t ch, bool on) {
  if (ch >= 3) return;
  relayState[ch] = on;
  uint8_t pin = RELAY_PINS[ch];

  if (on) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, RELAY_ON);
  } else {
    #if RELAY_USE_HIGHZ_OFF
      pinMode(pin, INPUT);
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

float estimatedActiveCurrentA() {
  float sumA = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    if (relayState[i]) sumA += I_CH_NOMINAL[i];
  }
  return sumA;
}

// ============================================================================
// 4. I2C / INA219 INIT & NOISE-HARDENED POWER SAMPLING
// ============================================================================
#if SENSOR_MODE == SENSOR_INA219
bool initIna219Bus() {
  Wire.end();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);   // 100 kHz: high noise immunity on breadboard jumpers
  Wire.setTimeOut(50);     // 50 ms timeout: prevents ESP32 hang on EMI glitch
  inaReady = ina219.begin();
  if (inaReady) {
    inaBadReads = 0;
    Serial.println("[INA219] Online on I2C (D21/D22).");
  } else {
    Serial.println("[INA219] Not detected — using calibrated bench failsafe.");
  }
  return inaReady;
}
#endif

void samplePower(unsigned long now) {
  #if SENSOR_MODE == SENSOR_INA219
    if (!inaReady && (now - lastInaTryMs >= INA_RETRY_MS)) {
      lastInaTryMs = now;
      initIna219Bus();
    }

    if (inaReady) {
      float v    = ina219.getBusVoltage_V();
      float rawA = fabsf(ina219.getCurrent_mA() / 1000.0f);  // Handles reversed VIN+/VIN- safely

      bool valid = isfinite(v) && isfinite(rawA) &&
                   v >= 0.0f && v <= 26.0f &&
                   rawA >= 0.0f && rawA <= 5.0f;

      if (valid) {
        inaBadReads = 0;
        // If bus voltage reads ~0V while relays are ON, keep nominal 12V only if V_BUS is floating
        busVoltageV = (v > 1.0f) ? v : V_BUS_FIXED;
        float adjA  = (rawA - ZERO_OFFSET_A) * CAL_FACTOR;
        busCurrentA = (adjA > 0.005f) ? adjA : 0.0f;
      } else {
        inaBadReads++;
        if (inaBadReads >= 3) {
          inaReady = false;
          lastInaTryMs = now;
          Serial.println("[INA219] Bus glitch detected — switching to failsafe & scheduling re-init.");
        }
        busVoltageV = V_BUS_FIXED;
        busCurrentA = estimatedActiveCurrentA();
      }
    } else {
      // Seamless failsafe so demo & edge protection NEVER stop if INA219 disconnects
      busVoltageV = V_BUS_FIXED;
      busCurrentA = estimatedActiveCurrentA();
    }

  #elif SENSOR_MODE == SENSOR_SHUNT
    uint32_t sumMv = 0;
    for (int i = 0; i < 64; i++) {
      sumMv += analogReadMilliVolts(PIN_ADC_CURRENT);
    }
    float vShunt = (sumMv / 64.0f) / 1000.0f;
    float rawA   = vShunt / R_SHUNT_OHMS;
    busVoltageV  = V_BUS_FIXED;
    float adjA   = (rawA - ZERO_OFFSET_A) * CAL_FACTOR;
    busCurrentA  = (adjA > 0.0f) ? adjA : 0.0f;

  #elif SENSOR_MODE == SENSOR_ACS712
    uint32_t sumMv = 0;
    for (int i = 0; i < 64; i++) {
      sumMv += analogReadMilliVolts(PIN_ADC_CURRENT);
    }
    float vOut  = ((sumMv / 64.0f) / 1000.0f) * 1.50f;
    float rawA  = fabsf((vOut - 2.50f) / 0.185f);
    busVoltageV = V_BUS_FIXED;
    float adjA  = (rawA - ZERO_OFFSET_A) * CAL_FACTOR;
    busCurrentA = (adjA > 0.0f) ? adjA : 0.0f;

  #else
    (void)now;
    busVoltageV = V_BUS_FIXED;
    busCurrentA = estimatedActiveCurrentA();
  #endif

  busPowerW = busVoltageV * busCurrentA;
}

// ============================================================================
// 5. CORE EDGE CONTROL LOGIC (OFFLINE-FIRST P3 -> P2 -> P1 SHEDDING)
// ============================================================================
void runBudgetControl(unsigned long now) {
  if (busPowerW > energyBudgetW) {
    if (overloadStartMs == 0) {
      overloadStartMs = now;
      setAlert("Over budget — debouncing");
    }

    if ((now - overloadStartMs >= DEBOUNCE_MS) && (now - lastActionMs >= SHED_SETTLE_MS)) {
      bool shedDone = false;
      // Shed lowest priority active load first: P3 (rank 2) -> P2 (rank 1) -> P1 (rank 0)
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

    // Staggered restore: highest priority first (P1 -> P2 -> P3), paused if SHED_NONCRIT hold is active
    if (!emergencyHold && (now - lastActionMs >= RESTORE_DELAY_MS)) {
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

    if (!autoShed[0] && !autoShed[1] && !autoShed[2] && !emergencyHold) {
      setAlert("System nominal");
    }
  }
}

// ============================================================================
// 6. MQTT TELEMETRY & COMMAND HANDLER (MATCHES smartloadmanagement.web.app)
// ============================================================================
void publishTelemetry() {
  if (!mqtt.connected()) return;

  char payload[300];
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
    if (isfinite(v) && v >= MIN_BUDGET_W && v <= MAX_BUDGET_W) {
      energyBudgetW = v;
      emergencyHold = false;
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
      emergencyHold = false;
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
    emergencyHold = true;
    lastActionMs = millis();
    overloadStartMs = 0;
    setAlert("Emergency shed: P2 & P3 cut");
    publishTelemetry();
  } else if (c == "RESET") {
    emergencyHold = false;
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
  (void)topic;
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }
  handleCommand(msg);
}

void maintainNetworkNonBlocking(unsigned long now) {
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWifiTryMs >= NET_RETRY_MS) {
      lastWifiTryMs = now;
      Serial.println("[WiFi] Connecting (edge protection stays active)...");
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }

  if (!mqtt.connected()) {
    if (now - lastMqttTryMs >= NET_RETRY_MS) {
      lastMqttTryMs = now;
      String clientId = "gridctrl-esp32-" + String((uint32_t)ESP.getEfuseMac(), HEX);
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

// ============================================================================
// 7. SERIAL BENCH TEST COMMANDS (WORKS OFFLINE AT 115200 BAUD)
//    STATUS | LIMIT:8.0 | TOGGLE:1 | PRIO:2,1,0 | SHED_NONCRIT | RESET
// ============================================================================
void handleSerialCommands() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.equalsIgnoreCase("STATUS")) {
    #if SENSOR_MODE == SENSOR_INA219
      const char* src = inaReady ? "INA219" : "FAILSAFE";
    #else
      const char* src = "EST/ADC";
    #endif
    Serial.printf("[%s] V=%.2fV I=%.3fA P=%.2fW Budget=%.1fW Relays=[%d,%d,%d] Shed=[%d,%d,%d] | %s\n",
      src, busVoltageV, busCurrentA, busPowerW, energyBudgetW,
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
  Serial.println("\n=== GridCtrl ESP32 Boot ===");

  // Force all relays OFF first (zero boot-time relay slam)
  for (uint8_t i = 0; i < 3; i++) {
    applyRelayHardware(i, false);
  }
  delay(300);

  // Stagger initial turn-ON by 350 ms so motor/fan inrush never stacks
  for (uint8_t i = 0; i < 3; i++) {
    applyRelayHardware(i, true);
    delay(350);
  }

  #if SENSOR_MODE == SENSOR_INA219
    initIna219Bus();
  #elif SENSOR_MODE == SENSOR_SHUNT || SENSOR_MODE == SENSOR_ACS712
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC_CURRENT, ADC_11db);
  #endif

  topicTelemetry = String(TOPIC_PREFIX) + "/telemetry";
  topicControl   = String(TOPIC_PREFIX) + "/control";

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(512);
  mqtt.setSocketTimeout(2);   // Never stall edge control loop on weak hotspot
  mqtt.setKeepAlive(15);

  lastActionMs = millis();
  samplePower(lastActionMs);
  Serial.println("Ready. Edge protection active.");
}

void loop() {
  unsigned long now = millis();

  // 1. High-priority local edge control (100 ms, never blocked by Wi-Fi/MQTT)
  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    samplePower(now);
    runBudgetControl(now);
  }

  // 2. Non-blocking Wi-Fi + MQTT telemetry
  maintainNetworkNonBlocking(now);
  if (now - lastPubMs >= TELEMETRY_MS) {
    lastPubMs = now;
    publishTelemetry();
  }

  // 3. Local Serial Monitor control (115200 baud)
  handleSerialCommands();
}
