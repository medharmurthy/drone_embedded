#ifndef HELIOS_MOCK_ARDUINO_H
#define HELIOS_MOCK_ARDUINO_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <deque>
#include <string>
#include <map>

// Intentionally DO NOT define Arduino String class so any accidental use fails compile!

#ifndef OUTPUT
#define OUTPUT 1
#endif
#ifndef INPUT
#define INPUT 0
#endif
#ifndef INPUT_PULLUP
#define INPUT_PULLUP 2
#endif
#ifndef HIGH
#define HIGH 1
#endif
#ifndef LOW
#define LOW 0
#endif
#ifndef _BV
#define _BV(bit) (1U << (bit))
#endif
#ifndef F
#define F(s) (s)
#endif

#ifndef A0
#define A0 54
#define A1 55
#define A2 56
#define A3 57
#define A4 58
#define A5 59
#endif

#include <vector>

namespace helios_mock {
inline unsigned long g_millis = 0;
inline std::map<int, int> g_pinMode;
inline std::map<int, int> g_pinState;
inline std::map<int, int> g_analogState;
struct ToneEvent {
  uint8_t pin;
  unsigned int freq;
  unsigned long durMs;
  unsigned long atMs;
};
inline std::vector<ToneEvent> g_tones;
inline bool g_isUnoContext = false;

inline void resetPins() {
  g_pinMode.clear();
  g_pinState.clear();
  g_analogState.clear();
  g_tones.clear();
}
}  // namespace helios_mock

inline unsigned long millis() { return helios_mock::g_millis; }
inline void delay(unsigned long ms) { helios_mock::g_millis += ms; }
inline void pinMode(uint8_t pin, uint8_t mode) {
  helios_mock::g_pinMode[pin] = mode;
  if (mode == INPUT_PULLUP && helios_mock::g_pinState.find(pin) == helios_mock::g_pinState.end()) {
    helios_mock::g_pinState[pin] = HIGH;
  }
}
inline void digitalWrite(uint8_t pin, uint8_t val) { helios_mock::g_pinState[pin] = val; }
inline int digitalRead(uint8_t pin) {
  auto it = helios_mock::g_pinState.find(pin);
  if (it != helios_mock::g_pinState.end()) return it->second;
  auto mit = helios_mock::g_pinMode.find(pin);
  if (mit != helios_mock::g_pinMode.end() && mit->second == INPUT_PULLUP) return HIGH;
  return LOW;
}
inline int analogRead(uint8_t pin) {
  auto it = helios_mock::g_analogState.find(pin);
  return (it != helios_mock::g_analogState.end()) ? it->second : 512;
}
inline void tone(uint8_t pin, unsigned int frequency, unsigned long duration = 0) {
  helios_mock::g_tones.push_back({pin, frequency, duration, helios_mock::g_millis});
}
inline void noTone(uint8_t) {}

class MockSerial {
 public:
  std::deque<char> rx;
  std::string tx;
  unsigned long baud = 0;

  void begin(unsigned long b) { baud = b; }
  int available() { return (int)rx.size(); }
  int read() {
    if (rx.empty()) return -1;
    char c = rx.front();
    rx.pop_front();
    return (unsigned char)c;
  }
  void print(const char *s) { tx += s; }
  void print(int v) { tx += std::to_string(v); }
  void print(unsigned int v) { tx += std::to_string(v); }
  void print(long v) { tx += std::to_string(v); }
  void print(unsigned long v) { tx += std::to_string(v); }
  void println(const char *s) { tx += s; tx += '\n'; }
  void println(unsigned long v) { tx += std::to_string(v); tx += '\n'; }

  void pushRx(const std::string &s) {
    for (char c : s) rx.push_back(c);
  }
  std::string drainTx() {
    std::string out;
    out.swap(tx);
    return out;
  }
  void reset() {
    rx.clear();
    tx.clear();
    baud = 0;
  }
};

inline MockSerial Serial;
inline MockSerial Serial1;
inline MockSerial Serial2;

#endif
