#ifndef HELIOS_MOCK_PGMSPACE_H
#define HELIOS_MOCK_PGMSPACE_H

#include <stdint.h>

#ifndef PROGMEM
#define PROGMEM
#endif

static inline uint8_t pgm_read_byte(const uint8_t *addr) {
  return *addr;
}

#endif
