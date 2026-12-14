#include <WiFi.h>
#include <esp_random.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>

#if __has_include("config.local.h")
#include "config.local.h"
#else
#include "config.example.h"
#endif

#ifdef MQTT_CA_CERT
#include <WiFiClientSecure.h>
#endif

const char* MQTT_RADAR_TOPIC = "esp32/radar";
const char* MQTT_MQ135_TOPIC = "esp32/mq135";

const char* MQTT_RELAY_CMD_TOPIC    = "esp32/relay/cmd";
const char* MQTT_RELAY_STATE_TOPIC  = "esp32/relay/state";
const char* MQTT_RELAY_STATUS_TOPIC = "esp32/relay/status";

const char* MQTT_BUZZER_CMD_TOPIC   = "esp32/buzzer/cmd";
const char* MQTT_BUZZER_STATE_TOPIC = "esp32/buzzer/state";

char mqttClientId[32];

constexpr int RELAY_PIN = 27;
constexpr int RELAY_ON = RELAY_ACTIVE_LOW ? LOW : HIGH;
constexpr int RELAY_OFF = RELAY_ACTIVE_LOW ? HIGH : LOW;
bool relayState = false;

constexpr int BUZZER_PIN = 25;
constexpr int BUZZER_FREQ = 2000;
// Use a separate LEDC timer from the servo on ESP32 DevKit V1.
constexpr int BUZZER_CHANNEL = 6;
bool buzzerReady = false;
bool buzzerState = false;

constexpr int MQ135_PIN = 34;
constexpr uint32_t MQ135_INTERVAL = 2000;
uint32_t previousMQ135Millis = 0;

constexpr int SOUNDSENSOR_PIN = 35;
constexpr int LED_PIN = 26;
constexpr int SOUND_THRESHOLD = 350;
constexpr uint32_t SOUND_READ_INTERVAL = 100;
constexpr uint32_t LED_HOLD_MS = 5000;
uint32_t previousSoundReadMillis = 0;
uint32_t lastLoudSample = 0;
bool isAlerting = false;

Servo myServo;

const int SERVO_PIN = 18;

const int SERVO_MIN_ANGLE = 0;
const int SERVO_MAX_ANGLE = 180;

const int SERVO_STEP = 3;

const float AREA_HALF_WIDTH_CM = 20.0;
const float AREA_DEPTH_CM = 20.0;
const unsigned long SERVO_SETTLE_MS = 100;

int currentAngle = 0;
int direction = 1;

bool servoReady = false;

const unsigned long SERVO_STARTUP_TIME = 500;
unsigned long servoStartupMillis = 0;

const int TRIG_PIN = 16;
const int ECHO_PIN = 17;

const float MAX_DISTANCE_CM = 29.0;
const float MIN_DISTANCE_CM = 2.0;

const unsigned long ECHO_TIMEOUT_US = 38000;

volatile unsigned long echoRiseTime = 0;
volatile unsigned long echoDuration = 0;
volatile bool echoFinished = false;

void IRAM_ATTR echoISR() {
  if (digitalRead(ECHO_PIN) == HIGH) {
    echoRiseTime = micros();
  } else {
    if (echoRiseTime != 0) {
      unsigned long dur = micros() - echoRiseTime;
      echoRiseTime = 0;
      if (dur >= 100) {
        echoDuration = dur;
        echoFinished = true;
      }
    }
  }
}

unsigned long echoWaitStartMicros = 0;

enum ScanState { ST_SETTLE, ST_WAIT_ECHO, ST_MOVE };
ScanState scanState = ST_SETTLE;
unsigned long stateStartMs = 0;

constexpr size_t ANGLE_COUNT = SERVO_MAX_ANGLE + 1;
constexpr size_t POINT_LIMIT = (SERVO_MAX_ANGLE - SERVO_MIN_ANGLE) / SERVO_STEP + 1;

// Each entry is a polar sample, not a distinct physical object.
struct Sweep {
  uint32_t id;
  uint32_t capturedMs;
  float distance[ANGLE_COUNT];
};
struct AirSample {
  uint32_t capturedMs;
  int value;
};

Sweep sweep = {};
QueueHandle_t radarQueue;
QueueHandle_t airQueue;
uint32_t bootId;
bool telemetryReady = false;

const float NEIGHBOR_TOL_CM = 2.0;
const int NEIGHBOR_RANGE_STEPS = 2;

void clearRawDistance() {
  for (float& distance : sweep.distance) {
    distance = -1.0f;
  }
}

#ifdef MQTT_CA_CERT
WiFiClientSecure wifiClient;
#else
WiFiClient wifiClient;
#endif
PubSubClient mqttClient(wifiClient);

unsigned long previousWiFiMillis = 0;
unsigned long previousMQTTMillis = 0;

const unsigned long RECONNECT_INTERVAL = 5000;

void updateWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  unsigned long now = millis();

  if (now - previousWiFiMillis < RECONNECT_INTERVAL) {
    return;
  }

  previousWiFiMillis = now;

  Serial.println("Connecting to WiFi...");

  if (WIFI_SSID[0]) WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void publishRelayState() {
  if (!mqttClient.connected()) return;
  mqttClient.publish(MQTT_RELAY_STATE_TOPIC, relayState ? "ON" : "OFF", true); // retain
}

void setBuzzer(bool on) {
  if (!buzzerReady || !ledcWrite(BUZZER_PIN, on ? 128 : 0)) {
    Serial.println("Buzzer PWM unavailable");
    return;
  }
  buzzerState = on;
}

void publishBuzzerState() {
  if (!mqttClient.connected()) return;
  mqttClient.publish(MQTT_BUZZER_STATE_TOPIC, buzzerState ? "ON" : "OFF", true); // retain
}

void updateMQTT() {

  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (mqttClient.connected()) {
    return;
  }

  unsigned long now = millis();

  if (now - previousMQTTMillis < RECONNECT_INTERVAL) {
    return;
  }

  previousMQTTMillis = now;

  Serial.println("Connecting to MQTT Broker...");

  if (mqttClient.connect(mqttClientId,
                          MQTT_USER, MQTT_PASSWORD,
                          MQTT_RELAY_STATUS_TOPIC, 1, true, "offline")) {

    mqttClient.subscribe(MQTT_RELAY_CMD_TOPIC);
    mqttClient.subscribe(MQTT_BUZZER_CMD_TOPIC);

    mqttClient.publish(MQTT_RELAY_STATUS_TOPIC, "online", true);
    publishRelayState();
    publishBuzzerState();

    Serial.println("MQTT Connected!");
  } else {
    Serial.print("MQTT connection failed: ");
    Serial.println(mqttClient.state());
  }
}

void setRelay(bool on) {
  if (on == relayState) return;
  if (on && !myServo.attached()) {
    Serial.println("Servo unavailable");
    return;
  }

  digitalWrite(RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
  relayState = on;
  // A new session must never reuse a partial sweep or a pending packet.
  clearRawDistance();
  xQueueReset(radarQueue);
  scanState = ST_SETTLE;
  currentAngle = SERVO_MIN_ANGLE;
  direction = 1;
  servoReady = false;
  if (on) {
    myServo.write(currentAngle);
    servoStartupMillis = millis();
  }
}

void processDistance(float distance) {

  float rad = currentAngle * DEG_TO_RAD;
  float x = distance * cosf(rad);
  float y = distance * sinf(rad);

  if (distance >= MIN_DISTANCE_CM && distance < MAX_DISTANCE_CM &&
      fabsf(x) <= AREA_HALF_WIDTH_CM + 0.5f &&
      y >= -0.5f && y <= AREA_DEPTH_CM + 0.5f) {

    sweep.distance[currentAngle] = roundf(distance * 10.0f) / 10.0f;
  }
}

void finishScan() {
  ++sweep.id;
  sweep.capturedMs = millis();
  xQueueOverwrite(radarQueue, &sweep);
  clearRawDistance();
  direction = -direction;
}

void triggerPulse() {

  noInterrupts();
  echoFinished = false;
  echoRiseTime = 0;
  echoDuration = 0;
  interrupts();

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  echoWaitStartMicros = micros();
}

void updateScan() {

  if (!servoReady) {
    if (millis() - servoStartupMillis >= SERVO_STARTUP_TIME) {
      servoReady = true;
      scanState = ST_SETTLE;
      stateStartMs = millis();
      Serial.println("Servo ready. Start scanning.");
    }
    return;
  }

  switch (scanState) {

    case ST_SETTLE:
      if (millis() - stateStartMs < SERVO_SETTLE_MS) {
        return;
      }
      triggerPulse();
      scanState = ST_WAIT_ECHO;
      break;

    case ST_WAIT_ECHO: {
      noInterrupts();
      bool finished = echoFinished;
      unsigned long duration = echoDuration;
      interrupts();

      if (!finished && micros() - echoWaitStartMicros < ECHO_TIMEOUT_US) {
        return;
      }

      if (finished) {
        float distance = duration * 0.0343f / 2.0f;
        processDistance(distance);
      }

      bool atEnd = (direction > 0 && currentAngle >= SERVO_MAX_ANGLE) ||
                   (direction < 0 && currentAngle <= SERVO_MIN_ANGLE);

      scanState = ST_MOVE;

      if (atEnd) {
        finishScan();
      }
      break;
    }

    case ST_MOVE:
      currentAngle += direction * SERVO_STEP;
      currentAngle = constrain(currentAngle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
      myServo.write(currentAngle);

      stateStartMs = millis();
      scanState = ST_SETTLE;
      break;
  }
}

bool hasNeighbor(const float* distances, int angle) {
  for (int step = 1; step <= NEIGHBOR_RANGE_STEPS; ++step) {
    for (int sign : {-1, 1}) {
      const int other = angle + sign * step * SERVO_STEP;
      if (other >= SERVO_MIN_ANGLE && other <= SERVO_MAX_ANGLE &&
          distances[other] >= 0 &&
          fabsf(distances[other] - distances[angle]) <= NEIGHBOR_TOL_CM) {
        return true;
      }
    }
  }
  return false;
}

constexpr size_t JSON_CAPACITY = 128 + POINT_LIMIT * 36;
constexpr size_t MQTT_CAPACITY = JSON_CAPACITY + 64;

bool publishScan() {
  static Sweep sample;
  static char json[JSON_CAPACITY];
  if (!xQueueReceive(radarQueue, &sample, 0)) return true;
  const uint32_t age = millis() - sample.capturedMs;
  int n = snprintf(json, sizeof(json),
                   "{\"scan_id\":%u,\"boot_id\":\"%08x\",\"age_ms\":%u,\"objects\":[",
                   sample.id, bootId, age);
  if (n < 0 || size_t(n) >= sizeof(json)) return false;
  size_t used = n;
  bool first = true;
  for (int a = SERVO_MIN_ANGLE; a <= SERVO_MAX_ANGLE; a += SERVO_STEP) {
    if (sample.distance[a] < 0 || !hasNeighbor(sample.distance, a)) continue;
    n = snprintf(json + used, sizeof(json) - used,
                 "%s{\"angle\":%d,\"distance\":%.1f}", first ? "" : ",", a, sample.distance[a]);
    if (n < 0 || size_t(n) >= sizeof(json) - used) return false;
    used += n;
    first = false;
  }
  if (used + 3 > sizeof(json)) return false;
  memcpy(json + used, "]}", 3);
  return mqttClient.publish(MQTT_RADAR_TOPIC, json);
}

bool publishMQ135() {
  AirSample sample;
  if (!xQueueReceive(airQueue, &sample, 0)) return true;
  char json[96];
  const uint32_t age = millis() - sample.capturedMs;
  const int n = snprintf(json, sizeof(json),
                         "{\"value\":%d,\"boot_id\":\"%08x\",\"age_ms\":%u}",
                         sample.value, bootId, age);
  return n > 0 && size_t(n) < sizeof(json) && mqttClient.publish(MQTT_MQ135_TOPIC, json);
}

void updateMQ135() {
  const uint32_t now = millis();
  if (now - previousMQ135Millis < MQ135_INTERVAL) return;
  previousMQ135Millis = now;
  const AirSample sample = {now, analogRead(MQ135_PIN)};
  xQueueOverwrite(airQueue, &sample);
}

void updateSoundLevel() {
  const uint32_t now = millis();
  if (now - previousSoundReadMillis < SOUND_READ_INTERVAL) return;
  previousSoundReadMillis = now;
  if (analogRead(SOUNDSENSOR_PIN) > SOUND_THRESHOLD) {
    lastLoudSample = now;
    isAlerting = true;
  } else if (now - lastLoudSample >= LED_HOLD_MS) {
    isAlerting = false;
  }
  digitalWrite(LED_PIN, isAlerting ? HIGH : LOW);
}

void callback(char* topic, byte* payload, unsigned int length) {
  const bool on = length == 2 && memcmp(payload, "ON", 2) == 0;
  if (!on && !(length == 3 && memcmp(payload, "OFF", 3) == 0)) {
    Serial.println("Invalid command");
    return;
  }

  if (strcmp(topic, MQTT_RELAY_CMD_TOPIC) == 0) {
    setRelay(on);
    publishRelayState();
  } else if (strcmp(topic, MQTT_BUZZER_CMD_TOPIC) == 0) {
    setBuzzer(on);
    publishBuzzerState();
  }
}

void setup() {

  Serial.begin(115200);

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);
  clearRawDistance();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echoISR, CHANGE);

  myServo.setPeriodHertz(50);
  myServo.attach(SERVO_PIN, 500, 2400);
  if (!myServo.attached()) Serial.println("Servo initialization failed");

  snprintf(mqttClientId, sizeof(mqttClientId), "esp32-%012llx", ESP.getEfuseMac());
#ifdef MQTT_CA_CERT
  wifiClient.setCACert(MQTT_CA_CERT);
#endif
  WiFi.mode(WIFI_STA);
  if (WIFI_SSID[0]) WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(callback);
  bootId = esp_random();
  radarQueue = xQueueCreate(1, sizeof(Sweep));
  airQueue = xQueueCreate(1, sizeof(AirSample));
  if (!radarQueue || !airQueue || !mqttClient.setBufferSize(MQTT_CAPACITY)) {
    Serial.println("Telemetry allocation failed");
    return;
  }

  Serial.println("ESP32 Radar System Initialized!");
  telemetryReady = true;

  buzzerReady = ledcAttachChannel(BUZZER_PIN, BUZZER_FREQ, 8, BUZZER_CHANNEL);
  setBuzzer(false);

  pinMode(MQ135_PIN, INPUT);
  pinMode(SOUNDSENSOR_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(LED_PIN, LOW);
}

void loop() {
  if (!telemetryReady) {
    delay(1000);
    return;
  }

  updateWiFi();
  updateMQTT();

  if (mqttClient.connected()) {
    mqttClient.loop();
  }

  updateMQ135();
  updateSoundLevel();

  if (relayState) updateScan();
  if (mqttClient.connected()) {
    publishScan();
    publishMQ135();
  }
}