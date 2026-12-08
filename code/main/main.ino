#include <WiFi.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>

// =====================================================
// 1. WIFI + MQTT CONFIGURATION
// =====================================================

const char* WIFI_SSID = "nytq";
const char* WIFI_PASSWORD = "********";

const char* MQTT_SERVER = "192.168.137.1";
const int MQTT_PORT = 1883;

const char* MQTT_RADAR_TOPIC = "esp32/radar";
const char* MQTT_MQ135_TOPIC = "esp32/mq135";

// Relay: tách riêng lệnh / trạng thái thật / trạng thái online-offline
const char* MQTT_RELAY_CMD_TOPIC    = "esp32/relay/cmd";
const char* MQTT_RELAY_STATE_TOPIC  = "esp32/relay/state";
const char* MQTT_RELAY_STATUS_TOPIC = "esp32/relay/status";

// Buzzer: dùng chung status với relay (cùng 1 ESP32)
const char* MQTT_BUZZER_CMD_TOPIC   = "esp32/buzzer/cmd";
const char* MQTT_BUZZER_STATE_TOPIC = "esp32/buzzer/state";

const char* MQTT_CLIENT_ID = "ESP32_Project";

//======================================================
// Relay Config
const int RELAY_PIN = 27;
bool relayState = false;        // an toàn: mặc định không chạy cho tới khi có lệnh thật
bool relayStateKnown = false;   // true khi đã nhận cmd từ broker (kể cả retained)

//======================================================
// Buzzer Config (passive buzzer, tần số không cố định qua ledc)
const int BUZZER_PIN = 25;
const int BUZZER_FREQ = 2000;      // Hz - tần số phát khi bật, chỉnh tùy ý
const int BUZZER_RESOLUTION = 8;   // bit

bool buzzerState = false;
bool buzzerStateKnown = false;     // fail-safe giống relayStateKnown

//======================================================

// =====================================================
// MQ135 CONFIGURATION
const int MQ135_PIN = 34;

int mq135Value = 0;

unsigned long previousMQ135Millis = 0;
const unsigned long MQ135_INTERVAL = 2000;
// =====================================================


// =====================================================
// Sound Sensor + LED Configuration

const int SOUNDSENSOR_PIN = 35;
const int LED_PIN = 26;

const int SOUND_THRESHOLD = 350;

const unsigned long SOUND_READ_INTERVAL = 100;
const unsigned long SOUNDSENSOR_INTERVAL = 5000;

unsigned long previousSoundReadMillis = 0;
unsigned long previousSoundSensorMillis = 0;

bool isAlerting = false;



// =====================================================



// =====================================================
// 2. SERVO CONFIGURATION
// =====================================================

Servo myServo;

const int SERVO_PIN = 18;

const int SERVO_MIN_ANGLE = 0;
const int SERVO_MAX_ANGLE = 180;

const int SERVO_STEP = 3;

const float AREA_HALF_WIDTH_CM = 20.0;
const float AREA_DEPTH_CM = 20.0;
const unsigned long SERVO_SETTLE_MS = 100;
const unsigned long SAMPLE_GAP_MS = 20;
unsigned long currentSettleMs = SERVO_SETTLE_MS;

const int SAMPLES_PER_ANGLE = 3;
const float AGREE_CM = 1.5;
float samples[SAMPLES_PER_ANGLE];
int sampleCount = 0;

int currentAngle = 0;
int direction = 1;

bool servoReady = false;

const unsigned long SERVO_STARTUP_TIME = 500;
unsigned long servoStartupMillis = 0;

// =====================================================
// 3. ULTRASONIC CONFIGURATION
// =====================================================

const int TRIG_PIN = 16;
const int ECHO_PIN = 17;

const float MAX_DISTANCE_CM = 29.0;
const float MIN_DISTANCE_CM = 2.0;

const unsigned long ECHO_TIMEOUT_US = 38000;

// =====================================================
// 4. ECHO INTERRUPT
// =====================================================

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

// =====================================================
// 5. SCAN STATE MACHINE
// =====================================================

enum ScanState { ST_SETTLE, ST_WAIT_ECHO, ST_MOVE };
ScanState scanState = ST_SETTLE;
unsigned long stateStartMs = 0;

// =====================================================
// 6. RADAR DATA STORAGE
// =====================================================

struct RadarObject {
  int angle;
  float distance;
};

const int MAX_OBJECTS = 181;

RadarObject objects[MAX_OBJECTS];

int objectCount = 0;

unsigned long scanId = 0;

const float NEIGHBOR_TOL_CM = 2.0;
const int NEIGHBOR_RANGE_STEPS = 2;

float rawDistance[MAX_OBJECTS];

void clearRawDistance() {
  for (int i = 0; i < MAX_OBJECTS; i++) {
    rawDistance[i] = -1.0f;
  }
}

// =====================================================
// 7. WIFI + MQTT CLIENT
// =====================================================

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

unsigned long previousWiFiMillis = 0;
unsigned long previousMQTTMillis = 0;

const unsigned long RECONNECT_INTERVAL = 5000;

String pendingPayload = "";
bool waitingPublish = false;

// =====================================================
// 8. WIFI CONNECTION
// =====================================================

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

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// =====================================================
// 9. RELAY + BUZZER STATE PUBLISH (nguồn sự thật cho web)
// =====================================================

void publishRelayState() {
  if (!mqttClient.connected()) return;
  mqttClient.publish(MQTT_RELAY_STATE_TOPIC, relayState ? "ON" : "OFF", true); // retain
}

void setBuzzer(bool on) {
  ledcWriteTone(BUZZER_PIN, on ? BUZZER_FREQ : 0);
}

void publishBuzzerState() {
  if (!mqttClient.connected()) return;
  mqttClient.publish(MQTT_BUZZER_STATE_TOPIC, buzzerState ? "ON" : "OFF", true); // retain
}

// =====================================================
// 10. MQTT CONNECTION
// =====================================================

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

  // LWT: nếu mất kết nối đột ngột, broker tự publish "offline" (retained)
  if (mqttClient.connect(MQTT_CLIENT_ID,
                          nullptr, nullptr,
                          MQTT_RELAY_STATUS_TOPIC, 1, true, "offline")) {

    mqttClient.subscribe(MQTT_RELAY_CMD_TOPIC);
    mqttClient.subscribe(MQTT_BUZZER_CMD_TOPIC);

    mqttClient.publish(MQTT_RELAY_STATUS_TOPIC, "online", true);
    publishRelayState();    // gửi ngay trạng thái thật, dù boot lần đầu hay reconnect sau mất điện
    publishBuzzerState();   // tương tự cho buzzer

    Serial.println("MQTT Connected!");
  } else {
    Serial.print("MQTT connection failed: ");
    Serial.println(mqttClient.state());
  }
}

// =====================================================
// 11. SERVO INITIALIZATION
// =====================================================

void initializeServo() {

  myServo.setPeriodHertz(50);
  myServo.attach(SERVO_PIN, 500, 2400);

  currentAngle = SERVO_MIN_ANGLE;
  myServo.write(SERVO_MIN_ANGLE);

  direction = 1;

  servoStartupMillis = millis();
  servoReady = false;

  Serial.println("Servo moving to 0 degrees...");
}

// =====================================================
// 12. STORE DETECTED OBJECT
// =====================================================

void processDistance(float distance) {

  float rad = currentAngle * DEG_TO_RAD;
  float x = distance * cosf(rad);
  float y = distance * sinf(rad);

  if (distance >= MIN_DISTANCE_CM && distance < MAX_DISTANCE_CM &&
      fabsf(x) <= AREA_HALF_WIDTH_CM + 0.5f &&
      y >= -0.5f && y <= AREA_DEPTH_CM + 0.5f) {

    if (currentAngle >= 0 && currentAngle < MAX_OBJECTS) {
      rawDistance[currentAngle] = roundf(distance * 10.0f) / 10.0f;
    }
  }
}

// =====================================================
// 13. GENERATE JSON AND FINISH SCAN
// =====================================================

void finishScan() {

  scanId++;

  Serial.println();
  Serial.println("========== SCAN COMPLETED ==========");

  Serial.print("Scan ID: ");
  Serial.println(scanId);

  objectCount = 0;
  int rawCount = 0;

  for (int a = SERVO_MIN_ANGLE; a <= SERVO_MAX_ANGLE; a++) {

    if (rawDistance[a] < 0) {
      continue;
    }

    rawCount++;
    bool hasNeighbor = false;

    for (int k = 1; k <= NEIGHBOR_RANGE_STEPS && !hasNeighbor; k++) {
      int lo = a - k * SERVO_STEP;
      int hi = a + k * SERVO_STEP;

      if (lo >= SERVO_MIN_ANGLE && rawDistance[lo] >= 0 &&
          fabsf(rawDistance[lo] - rawDistance[a]) <= NEIGHBOR_TOL_CM) {
        hasNeighbor = true;
      }

      if (hi <= SERVO_MAX_ANGLE && rawDistance[hi] >= 0 &&
          fabsf(rawDistance[hi] - rawDistance[a]) <= NEIGHBOR_TOL_CM) {
        hasNeighbor = true;
      }
    }

    if (hasNeighbor && objectCount < MAX_OBJECTS) {
      objects[objectCount].angle = a;
      objects[objectCount].distance = rawDistance[a];
      objectCount++;
    }
  }

  String json = "";
  json.reserve(64 + objectCount * 45);

  json += "{\"scan_id\":";
  json += String(scanId);
  json += ",\"objects\":[";

  for (int i = 0; i < objectCount; i++) {

    if (i > 0) {
      json += ",";
    }

    json += "{\"angle\":";
    json += String(objects[i].angle);
    json += ",\"distance\":";
    json += String(objects[i].distance, 1);
    json += "}";
  }

  json += "]}";

  pendingPayload = json;
  waitingPublish = true;
}

// =====================================================
// 14. TRIGGER PULSE
// =====================================================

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

// =====================================================
// 14b. QUYẾT ĐỊNH TỪ NHIỀU LẦN ĐO (lọc nhiễu)
// =====================================================

bool sampleDecision(float &result) {

  result = -1.0f;

  for (int i = 0; i < sampleCount; i++) {
    for (int j = i + 1; j < sampleCount; j++) {
      if (samples[i] > 0 && samples[j] > 0 &&
          fabsf(samples[i] - samples[j]) <= AGREE_CM) {
        result = (samples[i] + samples[j]) / 2.0f;
        return true;
      }
    }
  }

  if (sampleCount >= SAMPLES_PER_ANGLE) {
    return true;
  }

  if (sampleCount >= 2) {
    int valid = 0;
    for (int i = 0; i < sampleCount; i++) {
      if (samples[i] > 0) valid++;
    }
    if (valid == 0) {
      return true;
    }
  }

  return false;
}

// =====================================================
// 15. SCAN + MEASURE
// =====================================================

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

  if (waitingPublish) {
    return;
  }

  switch (scanState) {

    case ST_SETTLE:
      if (millis() - stateStartMs < currentSettleMs) {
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

      samples[sampleCount++] = finished ? duration * 0.0343f / 2.0f : -1.0f;

      float result;
      if (!sampleDecision(result)) {
        currentSettleMs = SAMPLE_GAP_MS;
        stateStartMs = millis();
        scanState = ST_SETTLE;
        break;
      }

      if (result > 0) {
        processDistance(result);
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

      sampleCount = 0;
      currentSettleMs = SERVO_SETTLE_MS;

      stateStartMs = millis();
      scanState = ST_SETTLE;
      break;
  }
}

// =====================================================
// 16. PUBLISH SCAN DATA
// =====================================================

void publishScan() {

  if (!waitingPublish) {
    return;
  }

  if (!mqttClient.connected()) {
    return;
  }

  if (mqttClient.publish(MQTT_RADAR_TOPIC, pendingPayload.c_str())) {

    Serial.println("MQTT Published successfully!");

    objectCount = 0;
    clearRawDistance();
    pendingPayload = "";
    waitingPublish = false;

    direction = -direction;

    Serial.println("Next scan started.");
    Serial.println();
  } else {
    Serial.println("MQTT Publish failed. Retrying...");
  }
}

// =====================================================
// MQ135 Publish
// =====================================================

void publishMQ135() {

  if (!mqttClient.connected()) {
    return;
  }

  mq135Value = analogRead(MQ135_PIN);

  String json = "";
  json.reserve(32);

  json += "{\"value\":";
  json += String(mq135Value);
  json += "}";

  if (mqttClient.publish(MQTT_MQ135_TOPIC, json.c_str())) {
    // ok
  } else {
    Serial.println("MQ135 Publish failed!");
  }
}

void updateMQ135(){
  if (millis() - previousMQ135Millis >= MQ135_INTERVAL) {
    previousMQ135Millis = millis();
    publishMQ135();
  }
}

void updateSoundLevel() {

  unsigned long currentMillis = millis();

  if (isAlerting) {

    if (currentMillis - previousSoundSensorMillis >= SOUNDSENSOR_INTERVAL) {

      digitalWrite(LED_PIN, LOW);
      isAlerting = false;

      Serial.println("Ket thuc canh bao");
    }

    return;
  }

  if (currentMillis - previousSoundReadMillis < SOUND_READ_INTERVAL) {
    return;
  }

  previousSoundReadMillis = currentMillis;

  int soundLevel = analogRead(SOUNDSENSOR_PIN);

  if (soundLevel > SOUND_THRESHOLD) {

    digitalWrite(LED_PIN, HIGH);

    previousSoundSensorMillis = currentMillis;
    isAlerting = true;

    Serial.println("CANH BAO: Am thanh bat thuong!");
  }
}

// =====================================================
// MQTT CALLBACK (xử lý lệnh relay + buzzer)
// =====================================================

void callback(char* topic, byte* payload, unsigned int length) {

    String message = "";

    for (unsigned int i = 0; i < length; i++) {
        message += (char)payload[i];
    }

    if (String(topic) == MQTT_RELAY_CMD_TOPIC) {

        if (message == "ON") {
            digitalWrite(RELAY_PIN, LOW);
            relayState = true;
            Serial.println("RELAY: ON");
        }
        else if (message == "OFF") {
            digitalWrite(RELAY_PIN, HIGH);
            relayState = false;
            Serial.println("RELAY: OFF");
        }

        relayStateKnown = true;
        publishRelayState();   // xác nhận trạng thái thật cho web, không giả định
    }
    else if (String(topic) == MQTT_BUZZER_CMD_TOPIC) {

        buzzerState = (message == "ON");
        setBuzzer(buzzerState);
        Serial.println(buzzerState ? "BUZZER: ON" : "BUZZER: OFF");

        buzzerStateKnown = true;
        publishBuzzerState();
    }
}

// =====================================================
// 17. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  clearRawDistance();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echoISR, CHANGE);

  initializeServo();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(callback);
  mqttClient.setBufferSize(8192);

  Serial.println("ESP32 Radar System Initialized!");

  // Relay — mặc định an toàn: OFF, chờ xác nhận lệnh thật mới cho phép quét
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, HIGH); // tắt relay vật lý (logic HIGH = OFF theo callback hiện tại)
  relayState = false;
  relayStateKnown = false;

  // Buzzer — mặc định an toàn: tắt, chờ xác nhận lệnh thật
  ledcAttach(BUZZER_PIN, BUZZER_FREQ, BUZZER_RESOLUTION);
  setBuzzer(false);
  buzzerState = false;
  buzzerStateKnown = false;

  //MQ135
  pinMode(MQ135_PIN, INPUT);
  //SoundSensor + Led
  pinMode(SOUNDSENSOR_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(LED_PIN, LOW);
}

// =====================================================
// 18. MAIN LOOP
// =====================================================

void loop() {

  updateWiFi();
  updateMQTT();

  if (mqttClient.connected()) {
    mqttClient.loop();
  }

  updateMQ135();
  updateSoundLevel();

  if (relayState && relayStateKnown) {
    updateScan();
    publishScan();
  }
}