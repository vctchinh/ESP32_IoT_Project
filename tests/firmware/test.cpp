#include "../../code/main/main.ino"

void sendCommand(const char* topic, const char* value) {
  char name[64];
  byte payload[16];
  strcpy(name, topic);
  memcpy(payload, value, strlen(value));
  callback(name, payload, strlen(value));
  applyCommand();
  serviceNetwork();
}

int main() {
  WIFI_SSID = "test";
  setup();
  assert(telemetryReady && pins[RELAY_PIN] == RELAY_OFF && !buzzerState);
  clockMs = RECONNECT_INTERVAL;
  serviceNetwork();
  assert(mqttClient.connected());
  sendCommand(MQTT_RELAY_CMD_TOPIC, "ON");
  assert(relayState && confirmed.relay && pins[RELAY_PIN] == RELAY_ON);
  sendCommand(MQTT_BUZZER_CMD_TOPIC, "ON");
  sendCommand(MQTT_BUZZER_CMD_TOPIC, "true");
  sendCommand(MQTT_RELAY_CMD_TOPIC, "OFF ");
  assert(confirmed.buzzer && confirmed.relay && pins[BUZZER_PIN] == 128);
  sendCommand(MQTT_BUZZER_CMD_TOPIC, "OFF");
  assert(!confirmed.buzzer && !pins[BUZZER_PIN]);
  buzzerReady = false;
  sendCommand(MQTT_BUZZER_CMD_TOPIC, "ON");
  assert(!confirmed.buzzer);
  buzzerReady = true;

  sweep.distance[30] = 10;
  finishScan();
  sweep.distance[15] = 11;
  sendCommand(MQTT_RELAY_CMD_TOPIC, "OFF");
  assert(!relayState && !radarQueue->full && sweep.distance[15] < 0);
  sendCommand(MQTT_RELAY_CMD_TOPIC, "ON");
  assert(!servoReady && currentAngle == 0 && direction == 1);
  currentAngle = 60;
  sendCommand(MQTT_RELAY_CMD_TOPIC, "ON");
  assert(currentAngle == 60);
  puts("PASS commands, GPIO acknowledgments and session resets");

  WiFi.link = 0;
  serviceNetwork();
  pins[SOUNDSENSOR_PIN] = SOUND_THRESHOLD + 1;
  pins[MQ135_PIN] = 420;
  loop();
  assert(pins[LED_PIN] && airQueue->full);
  clockMs += 4900;
  loop();
  pins[SOUNDSENSOR_PIN] = 0;
  clockMs += 200;
  loop();
  assert(pins[LED_PIN]);
  clockMs += 5000;
  loop();
  assert(!pins[LED_PIN]);
  const uint32_t startId = sweep.id;
  for (int i = 0; i < 20000; i++) loop();
  assert(sweep.id >= startId + 2 && radarQueue->full);
  WiFi.link = WL_CONNECTED;
  serviceNetwork();
  assert(mqttClient.connected() && !airQueue->full && !radarQueue->full);
  assert(!strcmp(mqttClient.lastMessage, "online"));
  puts("PASS offline sound, MQ135, scan progress and reconnect");

  clearRawDistance();
  sweep.distance[3] = 9;
  finishScan();
  assert(publishScan() && strstr(mqttClient.lastMessage, "\"objects\":[]}"));
  for (int a = 0; a <= 180; a += SERVO_STEP) sweep.distance[a] = 10;
  finishScan();
  assert(publishScan() && strstr(mqttClient.lastMessage, "\"angle\":180"));
  const char* point = mqttClient.lastMessage;
  for (int a = 0; a <= 180; a += SERVO_STEP) {
    char expected[48];
    snprintf(expected, sizeof(expected), "{\"angle\":%d,\"distance\":10.0}", a);
    point = strstr(point, expected);
    assert(point);
    point += strlen(expected);
  }
  assert(!strcmp(point, "]}"));
  previousMQ135Millis = UINT32_MAX - 1000;
  clockMs = 1200;
  updateMQ135();
  assert(publishMQ135() && strstr(mqttClient.lastMessage, "\"value\":420"));
  puts("PASS empty and full scan payloads, ADC and millisecond rollover");

  finishScan();
  mqttClient.canPublish = false;
  serviceNetwork();
  assert(!mqttClient.connected());
  int attempts = mqttClient.attempts;
  clockMs += RECONNECT_INTERVAL - 1;
  serviceNetwork();
  assert(mqttClient.attempts == attempts);
  ++clockMs;
  mqttClient.canPublish = true;
  mqttClient.canSubscribe = false;
  serviceNetwork();
  assert(!mqttClient.connected() && mqttClient.attempts == attempts + 1);
  clockMs += RECONNECT_INTERVAL;
  mqttClient.canSubscribe = true;
  serviceNetwork();
  assert(mqttClient.connected());
  sendCommand(MQTT_RELAY_CMD_TOPIC, "OFF");
  assert(!confirmed.relay && pins[RELAY_PIN] == RELAY_OFF);
  puts("PASS publish failure, retry backoff and failed subscription");
}
