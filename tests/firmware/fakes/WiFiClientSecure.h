#pragma once
struct WiFiClientSecure : WiFiClient {
  void setCACert(const char*) {}
};
