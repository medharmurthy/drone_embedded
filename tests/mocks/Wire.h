#ifndef HELIOS_MOCK_WIRE_H
#define HELIOS_MOCK_WIRE_H

#include "Arduino.h"
#include <vector>

class MockWire {
 public:
  uint32_t clockHz = 0;
  uint8_t currentAddr = 0;
  std::vector<uint8_t> buf;
  size_t maxBurstLen = 0;
  size_t txCount = 0;

  void begin() {}
  void setClock(uint32_t hz) { clockHz = hz; }
  void beginTransmission(uint8_t addr) {
    currentAddr = addr;
    buf.clear();
  }
  size_t write(uint8_t b) {
    buf.push_back(b);
    return 1;
  }
  uint8_t endTransmission() {
    if (buf.size() > maxBurstLen) {
      maxBurstLen = buf.size();
    }
    txCount++;
    buf.clear();
    return 0;
  }
  void resetStats() {
    maxBurstLen = 0;
    txCount = 0;
    buf.clear();
  }
};

inline MockWire Wire;

#endif
