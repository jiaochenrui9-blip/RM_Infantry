// 极简 Arduino/ESP32 桩, 仅用于在 PC 上做语法/类型检查 (tests/compile_firmware.sh)
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#define PI 3.14159265358979f
#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.29577951308232f
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define SERIAL_8N1 0
inline uint32_t millis() { return 0; }
inline uint32_t micros() { return 0; }
inline void delay(uint32_t) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return 0; }
inline uint32_t analogReadMilliVolts(int) { return 0; }
inline float temperatureRead() { return 40; }
struct String { const char *c_str() const { return ""; } };
struct HardwareSerial {
  void begin(unsigned long, int = 0, int = -1, int = -1) {}
  void setRxBufferSize(size_t) {}
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const uint8_t *, size_t n) { return n; }
  void print(const char *) {}
  void println(const String &) {}
  void println(const char *) {}
  int printf(const char *, ...) { return 0; }
};
extern HardwareSerial Serial, Serial2;
struct EspClass { void restart() {} };
extern EspClass ESP;
