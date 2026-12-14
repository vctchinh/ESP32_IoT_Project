#pragma once
struct PubSubClient {
  WiFiClient& transport;
  bool canSubscribe = true;
  bool canPublish = true;
  int attempts = 0;
  size_t capacity = 0;
  char lastMessage[4096] = {};
  explicit PubSubClient(WiFiClient& client) : transport(client) {}
  void setServer(const char*, int) {}
  void setSocketTimeout(int) {}
  void setCallback(void (*)(char*, byte*, unsigned int)) {}
  bool setBufferSize(size_t size) { capacity = size; return true; }
  bool connected() { return transport.up; }
  bool connect(const char*, const char*, const char*, const char*, int, bool, const char*) {
    ++attempts;
    transport.up = true;
    return true;
  }
  bool subscribe(const char*) { return canSubscribe; }
  bool publish(const char* topic, const char* payload, bool = false) {
    assert(strlen(topic) + strlen(payload) + 7 <= capacity);
    assert(strlen(payload) < sizeof(lastMessage));
    strcpy(lastMessage, payload);
    return canPublish;
  }
  int state() { return 0; }
  bool loop() { return connected(); }
};
