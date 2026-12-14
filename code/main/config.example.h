#pragma once

// Copy to config.local.h before flashing. Never commit credentials.
const char* WIFI_SSID = "";
const char* WIFI_PASSWORD = "";
const char* MQTT_SERVER = "192.168.137.1";
constexpr uint16_t MQTT_PORT = 1883;
const char* MQTT_USER = nullptr;
const char* MQTT_PASSWORD = nullptr;

// Define MQTT_CA_CERT as a PEM string and use the TLS port for a secure broker.
constexpr bool RELAY_ACTIVE_LOW = true;
