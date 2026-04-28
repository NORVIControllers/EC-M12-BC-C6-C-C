#include <STM32LowPower.h>
#include <Wire.h>
#include <SPI.h>
#include <ArduinoJson.h>
#include <HardwareTimer.h>

#define TINY_GSM_MODEM_SIM7070
#define SerialMon Serial
#define TINY_GSM_USE_GPRS true
#define GSM_PIN ""

// APN settings
const char apn[] = "";
const char gprsUser[] = "";
const char gprsPass[] = "";

// ThingsBoard Cloud MQTT settings
const char* mqttServer = "mqtt.thingsboard.cloud";
const int mqttPort = 1883;
const char* accessToken = "";

#include <TinyGsmClient.h>
#include <PubSubClient.h>

#if TINY_GSM_USE_GPRS && not defined TINY_GSM_MODEM_HAS_GPRS
#undef TINY_GSM_USE_GPRS
#undef TINY_GSM_USE_WIFI
#define TINY_GSM_USE_GPRS false
#define TINY_GSM_USE_WIFI true
#endif
#if TINY_GSM_USE_WIFI && not defined TINY_GSM_MODEM_HAS_WIFI
#undef TINY_GSM_USE_GPRS
#undef TINY_GSM_USE_WIFI
#define TINY_GSM_USE_GPRS true
#define TINY_GSM_USE_WIFI false
#endif

#define SCL_PIN PA9
#define SDA_PIN PA10
#define GSM_POWER PA1
#define GSM_TX PA2
#define GSM_RX PA3
#define BOOST_EN PA4

// Pulse train input
#define IN1 PC13

// Compute speed every 1 second with hardware timer
const uint32_t SAMPLE_INTERVAL_MS = 1000;
const uint32_t SHUTDOWN_INTERVAL_MS = 900000;
const uint32_t STARTUP_SETTLE_MS = 3000;
const uint32_t MIN_PULSE_GAP_US = 500;

// Datasheet/photo based configuration for the current DN15 sanitary turbine meter.
const float FLOWMETER_K_FACTOR_PPL = 820.0f;  // pulses per liter
const uint16_t FLOWMETER_NOMINAL_DIAMETER_MM = 15;

unsigned long mqtt_interval = 30000;
uint32_t lastReconnectAttempt = 0;
uint8_t mqttRetryCount = 0;

HardwareSerial Serial2(GSM_RX, GSM_TX);
TinyGsm modem(Serial2);
TinyGsmClient client(modem);
PubSubClient mqtt(client);

TwoWire Wire2(SDA_PIN, SCL_PIN);

HardwareTimer* sampleTimer = nullptr;
volatile uint32_t totalPulseCount = 0;
volatile uint32_t windowPulseCount = 0;
volatile uint32_t latestWindowPulses = 0;
volatile bool sampleReady = false;
volatile uint32_t lastPulseMicros = 0;
float pulseHz = 0.0f;
float flowLitersPerSecond = 0.0f;
float flowLitersPerMinute = 0.0f;
float flowCubicMetersPerHour = 0.0f;

bool Modem_Init();
bool Modem_Init_WithRetry(uint8_t maxRetries = 3);
void modemPowerToggle();
bool PowerOffModem_WithVerify(uint8_t maxRetries = 3);
bool waitForModemResponse(const char* successToken, const char* errorToken, uint32_t timeoutMs);
String readModemResponse(uint32_t timeoutMs);
bool waitForATReady(uint32_t timeoutMs);
bool ensureFixedBaud9600();
bool mqttConnect();
void setupPulseCounter();
void resetPulseCounters();
void onPulseRise();
void onSampleTick();
void updatePulseSpeed();
void publishTelemetry();
void shutdownCycle(uint32_t sleepMs);

void onPulseRise() {
  const uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastPulseMicros) < MIN_PULSE_GAP_US) {
    return;
  }

  lastPulseMicros = nowUs;
  totalPulseCount++;
  windowPulseCount++;
}

void onSampleTick() {
  latestWindowPulses = windowPulseCount;
  windowPulseCount = 0;
  sampleReady = true;
}

void setupPulseCounter() {
  pinMode(IN1, INPUT_PULLUP);
  // Open-collector pulse outputs are typically cleaner on the active low edge.
  attachInterrupt(digitalPinToInterrupt(IN1), onPulseRise, RISING);

  sampleTimer = new HardwareTimer(TIM2);
  sampleTimer->setOverflow(SAMPLE_INTERVAL_MS * 1000, MICROSEC_FORMAT);
  sampleTimer->attachInterrupt(onSampleTick);
  sampleTimer->resume();

  SerialMon.println("Pulse counter initialized on IN1");
}

void resetPulseCounters() {
  noInterrupts();
  totalPulseCount = 0;
  windowPulseCount = 0;
  latestWindowPulses = 0;
  sampleReady = false;
  lastPulseMicros = 0;
  interrupts();

  pulseHz = 0.0f;
  flowLitersPerSecond = 0.0f;
  flowLitersPerMinute = 0.0f;
  flowCubicMetersPerHour = 0.0f;
}

void updatePulseSpeed() {
  if (!sampleReady) {
    return;
  }

  noInterrupts();
  uint32_t pulses = latestWindowPulses;
  sampleReady = false;
  interrupts();

  pulseHz = (1000.0f * pulses) / SAMPLE_INTERVAL_MS;
  flowLitersPerSecond = pulseHz / FLOWMETER_K_FACTOR_PPL;
  flowLitersPerMinute = flowLitersPerSecond * 60.0f;
  flowCubicMetersPerHour = flowLitersPerSecond * 3.6f;
}

void publishTelemetry() {
  noInterrupts();
  const uint32_t totalSnapshot = totalPulseCount;
  const uint32_t windowSnapshot = latestWindowPulses;
  interrupts();

  const float sessionTotalLiters = totalSnapshot / FLOWMETER_K_FACTOR_PPL;
  const float sessionTotalCubicMeters = sessionTotalLiters / 1000.0f;

  StaticJsonDocument<512> doc;
  
  doc["hz"] = pulseHz;         // pulse_hz
  doc["pwc"] = windowSnapshot; // pulse_window_count
  doc["session_pulse_total_count"] = totalSnapshot;
  doc["pt"] = totalSnapshot;   // session_pulse_total_count
  doc["lpm"] = flowLitersPerMinute; // flow_lpm
  doc["m3h"] = flowCubicMetersPerHour;//flow_m3h
  doc["tl"] = sessionTotalLiters;   // session_total_l

  String json;
  serializeJson(doc, json);

  const char* topic = "v1/devices/me/telemetry";
  const bool ok = mqtt.publish(topic, json.c_str());

  SerialMon.print("Published telemetry: ");
  SerialMon.println(json);
  SerialMon.print("MQTT publish status: ");
  SerialMon.println(ok ? "OK" : "FAIL");
}

boolean mqttConnect() {
  SerialMon.print("Connecting to MQTT server: ");
  SerialMon.println(mqttServer);

  mqtt.disconnect();

  String clientId = "PulseTrain-" + String(random(0xFFFF), HEX);
  bool status = mqtt.connect(clientId.c_str(), accessToken, "");

  if (!status) {
    SerialMon.println("MQTT connect failed");
    return false;
  }

  SerialMon.println("MQTT connected");
  return mqtt.connected();
}

bool Modem_Init_WithRetry(uint8_t maxRetries) {
  for (uint8_t attempt = 1; attempt <= maxRetries; attempt++) {
    SerialMon.print("Modem init attempt: ");
    SerialMon.println(attempt);

    if (Modem_Init()) {
      SerialMon.println("Modem initialized successfully");
      return true;
    }

    SerialMon.println("Modem init failed, retrying...");
    delay(3000);
  }

  SerialMon.println("Modem initialization failed after retries");
  return false;
}

void modemPowerToggle() {
  digitalWrite(GSM_POWER, LOW);
  delay(1500);
  digitalWrite(GSM_POWER, HIGH);
  delay(5000);
}

bool PowerOffModem_WithVerify(uint8_t maxRetries) {
  for (uint8_t attempt = 1; attempt <= maxRetries; attempt++) {
    SerialMon.print("Modem power OFF attempt: ");
    SerialMon.println(attempt);

    Serial2.println("AT+CPOWD=1");
    if (waitForModemResponse("NORMAL POWER DOWN", NULL, 7000)) {
      delay(500);
      Serial2.println("AT");
      if (!waitForModemResponse("OK", NULL, 3000)) {
        SerialMon.println("Modem is OFF (no response)");
        return true;
      }
      SerialMon.println("Modem still ON after CPOWD, using fallback PWRKEY");
    } else {
      SerialMon.println("CPOWD failed, using fallback PWRKEY");
    }

    modemPowerToggle();
    while (Serial2.available()) {
      Serial2.read();
    }

    Serial2.println("AT");
    if (!waitForModemResponse("OK", NULL, 3000)) {
      SerialMon.println("Modem is OFF after PWRKEY fallback");
      return true;
    }

    SerialMon.println("Modem still ON, retrying...");
    delay(2000);
  }

  SerialMon.println("Modem can't be powered OFF after retries");
  return false;
}

bool waitForModemResponse(const char* successToken, const char* errorToken, uint32_t timeoutMs) {
  unsigned long start = millis();

  while (millis() - start < timeoutMs) {
    if (Serial2.available()) {
      String resp = Serial2.readString();
      SerialMon.print(resp);

      if (successToken && resp.indexOf(successToken) >= 0) {
        return true;
      }
      if (errorToken && resp.indexOf(errorToken) >= 0) {
        return false;
      }
    }
  }

  return false;
}

String readModemResponse(uint32_t timeoutMs) {
  unsigned long start = millis();
  String resp;

  while (millis() - start < timeoutMs) {
    while (Serial2.available()) {
      resp += (char)Serial2.read();
    }

    if (resp.indexOf("OK") >= 0 || resp.indexOf("ERROR") >= 0) {
      break;
    }
  }

  if (resp.length()) {
    SerialMon.print(resp);
  }

  return resp;
}

bool waitForATReady(uint32_t timeoutMs) {
  unsigned long start = millis();

  while (millis() - start < timeoutMs) {
    if (modem.testAT(1000)) {
      return true;
    }
    delay(500);
  }

  return false;
}

bool ensureFixedBaud9600() {
  while (Serial2.available()) {
    Serial2.read();
  }

  SerialMon.println("Checking modem baud...");
  Serial2.println("AT+IPR?");
  String resp = readModemResponse(3000);

  if (resp.indexOf("+IPR: 9600") >= 0) {
    SerialMon.println("Modem baud already 9600");
    return true;
  }

  SerialMon.println("Setting modem baud to 9600");
  Serial2.println("AT+IPR=9600");
  if (!waitForModemResponse("OK", "ERROR", 3000)) {
    SerialMon.println("Failed to set modem baud");
    return false;
  }

  return true;
}

bool Modem_Init() {
  digitalWrite(GSM_POWER, HIGH);
  delay(200);
  digitalWrite(GSM_POWER, LOW);
  delay(2000);

  SerialMon.println("Waiting modem boot...");
  delay(6000);

  if (!waitForATReady(10000)) {
    SerialMon.println("AT not ready");
    modemPowerToggle();
    if (!waitForATReady(10000)) {
      return false;
    }
  }

  if (!ensureFixedBaud9600()) {
    return false;
  }

  SerialMon.println("Initializing modem...");
  if (!modem.init()) {
    SerialMon.println("modem.init() failed");
    return false;
  }

  SerialMon.print("Modem Info: ");
  SerialMon.println(modem.getModemInfo());

#if TINY_GSM_USE_GPRS
  if (GSM_PIN && modem.getSimStatus() != 3) {
    modem.simUnlock(GSM_PIN);
  }
#endif

  SerialMon.print("Waiting for network...");
  if (!modem.waitForNetwork(180000L, true)) {
    SerialMon.println(" fail");
    return false;
  }
  SerialMon.println(" success");

#if TINY_GSM_USE_GPRS
  SerialMon.print("Connecting GPRS...");
  if (!modem.gprsConnect(apn, gprsUser, gprsPass)) {
    SerialMon.println(" fail");
    return false;
  }
  SerialMon.println(" success");
#endif

  return true;
}

void shutdownCycle(uint32_t sleepMs) {
  SPI.end();
  delay(1000);
  Wire2.end();
  delay(1000);

  digitalWrite(BOOST_EN, LOW);
  delay(1000);

  if (!PowerOffModem_WithVerify()) {
    SerialMon.println("Warning: Modem still ON before shutdown");
  }

  LowPower.shutdown(sleepMs);
}

void setup() {
  SerialMon.begin(9600);
  pinMode(GSM_POWER, OUTPUT);
  pinMode(BOOST_EN, OUTPUT);
  digitalWrite(GSM_POWER, HIGH);
  digitalWrite(BOOST_EN, LOW);

  LowPower.begin();

  Serial2.begin(9600);
  delay(100);

  Wire2.begin();
  SPI.begin();

  setupPulseCounter();

  if (!Modem_Init_WithRetry()) {
    SerialMon.println("Shutdown due to modem init failure...");
    LowPower.shutdown(10000);
  }

  mqtt.setServer(mqttServer, mqttPort);
  mqtt.setKeepAlive(mqtt_interval / 1000);
  mqtt.setSocketTimeout(mqtt_interval / 1000);
}

void loop() {
  SerialMon.println("System is awake!");
  mqttRetryCount = 0;
  resetPulseCounters();
  digitalWrite(BOOST_EN, HIGH);
  delay(5000);

  SerialMon.println(digitalRead(IN1));

  // Allow the sensor output and input line to settle before starting measurement.
  delay(STARTUP_SETTLE_MS);
  resetPulseCounters();

  updatePulseSpeed();

  if (!modem.isNetworkConnected()) {
    SerialMon.println("Network disconnected");
    if (!modem.waitForNetwork(180000L, true)) {
      SerialMon.println("Network reconnect failed");
      shutdownCycle(SHUTDOWN_INTERVAL_MS);
      return;
    }

#if TINY_GSM_USE_GPRS
    if (!modem.isGprsConnected()) {
      if (!modem.gprsConnect(apn, gprsUser, gprsPass)) {
        SerialMon.println("GPRS reconnect failed");
        shutdownCycle(SHUTDOWN_INTERVAL_MS);
        return;
      }
    }
#endif
  }

  if (!mqtt.connected()) {
    SerialMon.println("=== MQTT NOT CONNECTED ===");
    while (!mqtt.connected() && mqttRetryCount < 3) {
      uint32_t t = millis();
      if (t - lastReconnectAttempt > 10000L) {
        lastReconnectAttempt = t;
        if (mqttConnect()) {
          SerialMon.println("MQTT connected");
          lastReconnectAttempt = 0;
          mqttRetryCount = 0;
          break;
        }

        mqttRetryCount++;
        SerialMon.print("MQTT Retry Count: ");
        SerialMon.println(mqttRetryCount);
      }
      delay(200);
    }

    if (!mqtt.connected()) {
      SerialMon.println("MQTT FAILED 3 TIMES -> GOING TO SHUTDOWN");
      shutdownCycle(SHUTDOWN_INTERVAL_MS);
      return;
    }
  }

  mqtt.loop();

  // Wait up to 1.5s for one full pulse sample window before publishing.
  unsigned long sampleWaitStart = millis();
  while (!sampleReady && (millis() - sampleWaitStart < 1500)) {
    delay(10);
  }
  updatePulseSpeed();

  publishTelemetry();
  delay(2000);

  SerialMon.println("Entering low power mode...");
  shutdownCycle(SHUTDOWN_INTERVAL_MS);
}
