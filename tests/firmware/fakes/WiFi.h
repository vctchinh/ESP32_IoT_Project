#pragma once
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

using byte = unsigned char;
constexpr int HIGH = 1, LOW = 0, INPUT = 0, OUTPUT = 1, CHANGE = 2;
constexpr int WL_CONNECTED = 3, WIFI_STA = 1, pdPASS = 1;
constexpr float DEG_TO_RAD = 0.01745329252f;
#define IRAM_ATTR
#define pdMS_TO_TICKS(x) (x)

uint32_t clockMs;
int pins[40];
uint32_t millis() { return clockMs; }
uint32_t micros() { return clockMs * 1000; }
void delay(int ms) { clockMs += ms; }
void delayMicroseconds(int) {}
void vTaskDelay(int) {}
void pinMode(int, int) {}
void digitalWrite(int pin, int value) { pins[pin] = value; }
int digitalRead(int pin) { return pins[pin]; }
int analogRead(int pin) { return pins[pin]; }
bool ledcWrite(int pin, int duty) { pins[pin] = duty; return true; }
bool ledcAttachChannel(int, int, int, int) { return true; }
void attachInterrupt(int, void (*)(), int) {}
int digitalPinToInterrupt(int pin) { return pin; }
void noInterrupts() {}
void interrupts() {}
int constrain(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }
struct {
  void begin(int) {}
  void println(const char*) {}
  void printf(const char*, int) {}
} Serial;
struct { unsigned long long getEfuseMac() { return 42; } } ESP;
struct {
  int link = WL_CONNECTED;
  void mode(int) {}
  void begin(const char*, const char*) {}
  int status() { return link; }
  bool reconnect() { return true; }
} WiFi;
struct WiFiClient {
  bool up = false;
  void stop() { up = false; }
};

// Single-slot queues, driven deterministically by the host tests.
struct Queue {
  size_t size;
  bool full;
  byte data[1024];
};
using QueueHandle_t = Queue*;
QueueHandle_t xQueueCreate(int length, size_t size) {
  static Queue pool[4];
  static int index;
  assert(index < 4 && length == 1 && size <= sizeof(pool[0].data));
  pool[index].size = size;
  return &pool[index++];
}
void xQueueReset(Queue* q) { q->full = false; }
void xQueueOverwrite(Queue* q, const void* item) {
  memcpy(q->data, item, q->size);
  q->full = true;
}
int xQueueSend(Queue* q, const void* item, int) {
  if (q->full) return 0;
  xQueueOverwrite(q, item);
  return pdPASS;
}
bool xQueueReceive(Queue* q, void* dest, int) {
  if (!q->full) return false;
  memcpy(dest, q->data, q->size);
  q->full = false;
  return true;
}
int xTaskCreate(void (*)(void*), const char*, int, void*, int, void*) { return pdPASS; }
