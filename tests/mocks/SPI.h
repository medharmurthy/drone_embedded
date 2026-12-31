#ifndef HELIOS_MOCK_SPI_H
#define HELIOS_MOCK_SPI_H

#include "Arduino.h"

#define MSBFIRST 1
#define SPI_MODE0 0
#define SPIF 7

inline uint8_t SPDR = 0;
inline uint8_t SPSR = (1U << SPIF);

struct SPISettings {
  unsigned long clock;
  uint8_t bitOrder;
  uint8_t dataMode;
  SPISettings(unsigned long c, uint8_t b, uint8_t d)
      : clock(c), bitOrder(b), dataMode(d) {}
};

class MockSPI {
 public:
  void begin() {}
  void beginTransaction(const SPISettings &) {}
  void endTransaction() {}
};

inline MockSPI SPI;

#endif
