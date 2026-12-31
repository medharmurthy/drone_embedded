/*
 * HELIOS - Arduino Uno (ATmega328P) 8-bit fire-control computer
 * Zero third-party display libs, zero String/heap allocation
 *
 * Hardware pinout (ewsim.io):
 *   OLED_FLIP_180 = 0 (upright), addr 0x3C, 400 kHz, <= 18 data bytes/Wire TX
 *   Servo ~9 (1000-2000 us), Lock LED D7, Laser LED D8 (built-in 150R + GND)
 *   UART 38400 8N1: RX 0 <- Mega D18 (TX1), TX 1 -> Mega D19 (RX1), common GND
 *
 * IMPORTANT: Do NOT print debug logs to Serial on Uno; Serial strictly carries
 * framed $C,<cmd_deg_x10>,<pred_x>,<pred_y>,<lock_id>,<fire>*<HH>\n packets.
 */
#define OLED_FLIP_180 0

#include <Servo.h>
#include <Wire.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// -------------------- Hardware & Display Constants --------------------
#define OLED_ADDR          0x3C
#define OLED_COLS          128
#define OLED_PAGES         8
#define OLED_CHARS_PER_ROW 21
#define OLED_REFRESH_MS    30UL

#define SERVO_PIN          9
#define SERVO_MIN_US       1000
#define SERVO_MAX_US       2000

#define LED_LOCK_PIN       7
#define LED_LASER_PIN      8
#define LASER_LATCH_MS     120UL

#define UART_BAUD          38400UL
#define LINK_TIMEOUT_MS    1000UL

// -------------------- Fire-Control Constants --------------------
#define MAX_ACTIVE_DRONES  4
#define MAX_TRACK_SLOTS    6

#define TRACK_ALPHA        0.65f
#define TRACK_BETA         0.25f
#define DT_MIN_S           0.02f
#define DT_MAX_S           1.00f
#define TRACK_STALE_MS     600U

#define LEAD_T_LAT_S       0.48f
#define LEAD_ITERS         4
#define LEAD_MAX_T_S       3.0f
#define FIRE_TOL_DEG       3.5f
#define FIRE_MAX_RANGE     102.0f
#define FIRE_COOLDOWN_MS   550U

#define MODE_AUTO_LEAD     0
#define MODE_AUTO_NOLEAD   1
#define MODE_MANUAL        2

#define RAD2DEG_F          57.2957795f
#define DEG2RAD_F          0.0174532925f

// -------------------- Compact 5x7 ASCII Font (0x20..0x5F) --------------------
// Column-major: bit 0 = top row, bit 6 = bottom row (matches SSD1306 pages).
static const uint8_t FONT5X7[64][5] PROGMEM = {
  {0x00, 0x00, 0x00, 0x00, 0x00}, // 0x20 ' '
  {0x00, 0x00, 0x5F, 0x00, 0x00}, // 0x21 '!'
  {0x00, 0x07, 0x00, 0x07, 0x00}, // 0x22 '"'
  {0x14, 0x7F, 0x14, 0x7F, 0x14}, // 0x23 '#'
  {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // 0x24 '$'
  {0x23, 0x13, 0x08, 0x64, 0x62}, // 0x25 '%'
  {0x36, 0x49, 0x55, 0x22, 0x50}, // 0x26 '&'
  {0x00, 0x05, 0x03, 0x00, 0x00}, // 0x27 '''
  {0x00, 0x1C, 0x22, 0x41, 0x00}, // 0x28 '('
  {0x00, 0x41, 0x22, 0x1C, 0x00}, // 0x29 ')'
  {0x14, 0x08, 0x3E, 0x08, 0x14}, // 0x2A '*'
  {0x08, 0x08, 0x3E, 0x08, 0x08}, // 0x2B '+'
  {0x00, 0x50, 0x30, 0x00, 0x00}, // 0x2C ','
  {0x08, 0x08, 0x08, 0x08, 0x08}, // 0x2D '-'
  {0x00, 0x60, 0x60, 0x00, 0x00}, // 0x2E '.'
  {0x20, 0x10, 0x08, 0x04, 0x02}, // 0x2F '/'
  {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0x30 '0'
  {0x00, 0x42, 0x7F, 0x40, 0x00}, // 0x31 '1'
  {0x42, 0x61, 0x51, 0x49, 0x46}, // 0x32 '2'
  {0x21, 0x41, 0x45, 0x4B, 0x31}, // 0x33 '3'
  {0x18, 0x14, 0x12, 0x7F, 0x10}, // 0x34 '4'
  {0x27, 0x45, 0x45, 0x45, 0x39}, // 0x35 '5'
  {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 0x36 '6'
  {0x01, 0x71, 0x09, 0x05, 0x03}, // 0x37 '7'
  {0x36, 0x49, 0x49, 0x49, 0x36}, // 0x38 '8'
  {0x06, 0x49, 0x49, 0x29, 0x1E}, // 0x39 '9'
  {0x00, 0x36, 0x36, 0x00, 0x00}, // 0x3A ':'
  {0x00, 0x56, 0x36, 0x00, 0x00}, // 0x3B ';'
  {0x08, 0x14, 0x22, 0x41, 0x00}, // 0x3C '<'
  {0x14, 0x14, 0x14, 0x14, 0x14}, // 0x3D '='
  {0x00, 0x41, 0x22, 0x14, 0x08}, // 0x3E '>'
  {0x02, 0x01, 0x51, 0x09, 0x06}, // 0x3F '?'
  {0x32, 0x49, 0x79, 0x41, 0x3E}, // 0x40 '@'
  {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 0x41 'A'
  {0x7F, 0x49, 0x49, 0x49, 0x36}, // 0x42 'B'
  {0x3E, 0x41, 0x41, 0x41, 0x22}, // 0x43 'C'
  {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 0x44 'D'
  {0x7F, 0x49, 0x49, 0x49, 0x41}, // 0x45 'E'
  {0x7F, 0x09, 0x09, 0x09, 0x01}, // 0x46 'F'
  {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 0x47 'G'
  {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 0x48 'H'
  {0x00, 0x41, 0x7F, 0x41, 0x00}, // 0x49 'I'
  {0x20, 0x40, 0x41, 0x3F, 0x01}, // 0x4A 'J'
  {0x7F, 0x08, 0x14, 0x22, 0x41}, // 0x4B 'K'
  {0x7F, 0x40, 0x40, 0x40, 0x40}, // 0x4C 'L'
  {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 0x4D 'M'
  {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 0x4E 'N'
  {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 0x4F 'O'
  {0x7F, 0x09, 0x09, 0x09, 0x06}, // 0x50 'P'
  {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 0x51 'Q'
  {0x7F, 0x09, 0x19, 0x29, 0x46}, // 0x52 'R'
  {0x46, 0x49, 0x49, 0x49, 0x31}, // 0x53 'S'
  {0x01, 0x01, 0x7F, 0x01, 0x01}, // 0x54 'T'
  {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 0x55 'U'
  {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 0x56 'V'
  {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 0x57 'W'
  {0x63, 0x14, 0x08, 0x14, 0x63}, // 0x58 'X'
  {0x07, 0x08, 0x70, 0x08, 0x07}, // 0x59 'Y'
  {0x61, 0x51, 0x49, 0x45, 0x43}, // 0x5A 'Z'
  {0x00, 0x7F, 0x41, 0x41, 0x00}, // 0x5B '['
  {0x02, 0x04, 0x08, 0x10, 0x20}, // 0x5C '\'
  {0x00, 0x41, 0x41, 0x7F, 0x00}, // 0x5D ']'
  {0x04, 0x02, 0x01, 0x02, 0x04}, // 0x5E '^'
  {0x40, 0x40, 0x40, 0x40, 0x40}  // 0x5F '_'
};

// -------------------- Small Portable Helpers --------------------
static inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static inline int clampi(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

#ifdef HELIOS_HOST_TEST
static int freeRam() {
  return 950;
}
#else
extern int __heap_start, *__brkval;
static int freeRam() {
  int v;
  return (int)((intptr_t)&v - ((__brkval == 0) ? (intptr_t)&__heap_start : (intptr_t)__brkval));
}
#endif

// -------------------- Zero-Framebuffer SSD1306 I2C Driver --------------------
static void oledCmd(uint8_t cmd) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00);
  Wire.write(cmd);
  Wire.endTransmission();
}

static void oledCmd2(uint8_t cmd, uint8_t arg) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00);
  Wire.write(cmd);
  Wire.write(arg);
  Wire.endTransmission();
}

static void oledSetPage(uint8_t page) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00);
  Wire.write((uint8_t)(0xB0 | (page & 0x07)));
  Wire.write(0x00);
  Wire.write(0x10);
  Wire.endTransmission();
}

static void oledInit() {
  Wire.begin();
  Wire.setClock(400000UL);
  delay(20);

  oledCmd(0xAE);        // Display OFF
  oledCmd2(0xD5, 0x80); // Clock divide ratio
  oledCmd2(0xA8, 0x3F); // Multiplex ratio 1/64
  oledCmd2(0xD3, 0x00); // Display offset 0
  oledCmd(0x40);        // Start line 0
  oledCmd2(0x8D, 0x14); // Enable charge pump
  oledCmd2(0x20, 0x02); // Page Addressing Mode

#if OLED_FLIP_180
  oledCmd(0xA0);        // Segment remap off (180 deg flip)
  oledCmd(0xC0);        // COM scan ascending (180 deg flip)
#else
  oledCmd(0xA1);        // Segment remap on (standard upright)
  oledCmd(0xC8);        // COM scan descending (standard upright)
#endif

  oledCmd2(0xDA, 0x12); // COM pins hardware config (128x64)
  oledCmd2(0x81, 0xCF); // Contrast
  oledCmd2(0xD9, 0xF1); // Pre-charge period
  oledCmd2(0xDB, 0x40); // VCOMH deselect level
  oledCmd(0xA4);        // Display follows RAM
  oledCmd(0xA6);        // Normal display
  oledCmd(0xAF);        // Display ON
}

static void oledClear() {
  for (uint8_t page = 0; page < OLED_PAGES; page++) {
    oledSetPage(page);
    for (uint8_t offset = 0; offset < OLED_COLS; offset += 16) {
      Wire.beginTransmission(OLED_ADDR);
      Wire.write(0x40);
      for (uint8_t i = 0; i < 16; i++) {
        Wire.write(0x00);
      }
      Wire.endTransmission();
    }
  }
}

static uint8_t mapGlyphIndex(char c) {
  if (c >= 'a' && c <= 'z') {
    c = (char)(c - ('a' - 'A'));
  }
  if (c < 0x20 || c > 0x5F) {
    return 0;
  }
  return (uint8_t)(c - 0x20);
}

// Chunks strictly to 3 chars (18 data bytes + 1 control byte = 19 bytes max).
static void oledPrintRow(uint8_t page, const char *text) {
  oledSetPage(page);
  bool ended = false;
  uint8_t colIdx = 0;

  while (colIdx < OLED_CHARS_PER_ROW) {
    uint8_t batch = (uint8_t)(OLED_CHARS_PER_ROW - colIdx);
    if (batch > 3) batch = 3;

    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x40);
    for (uint8_t b = 0; b < batch; b++) {
      char ch = ' ';
      if (!ended) {
        if (text[colIdx] == '\0') {
          ended = true;
        } else {
          ch = text[colIdx];
        }
      }
      uint8_t idx = mapGlyphIndex(ch);
      for (uint8_t g = 0; g < 5; g++) {
        Wire.write(pgm_read_byte(&FONT5X7[idx][g]));
      }
      Wire.write(0x00);
      colIdx++;
    }
    Wire.endTransmission();
  }

  // Clear trailing 2 pixels (21 * 6 = 126 -> cols 126..127)
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x40);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.endTransmission();
}

// -------------------- CRC-8/ATM (poly 0x07, init 0x00) --------------------
static uint8_t crc8Update(uint8_t crc, uint8_t data) {
  crc ^= data;
  for (uint8_t i = 0; i < 8; i++) {
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

static uint8_t crc8Compute(const char *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc = crc8Update(crc, (uint8_t)data[i]);
  }
  return crc;
}

static int8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return (int8_t)(c - '0');
  if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
  if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
  return -1;
}

static bool parseHexByte(const char *s, uint8_t *out) {
  int8_t hi = hexNibble(s[0]);
  int8_t lo = hexNibble(s[1]);
  if (hi < 0 || lo < 0) return false;
  *out = (uint8_t)((hi << 4) | lo);
  return true;
}

// Strict integer field parser (pointer walker, zero strtok nesting bugs).
static bool parseIntField(const char **pp, int32_t *out, bool expectComma) {
  const char *p = *pp;
  bool neg = false;
  if (*p == '-') {
    neg = true;
    p++;
  }
  if (*p < '0' || *p > '9') return false;
  int32_t val = 0;
  while (*p >= '0' && *p <= '9') {
    val = val * 10 + (int32_t)(*p - '0');
    if (val > 100000L) return false;
    p++;
  }
  if (expectComma) {
    if (*p != ',') return false;
    p++;
  } else {
    if (*p != '\0') return false;
  }
  *out = neg ? -val : val;
  *pp = p;
  return true;
}

// -------------------- Alpha-Beta Tracker & Fire-Control State --------------------
struct TrackSlot {
  int16_t id;
  bool active;
  uint8_t frames;
  uint16_t t_prev;
  float x;
  float y;
  float vx;
  float vy;
};

static Servo turretServo;

static TrackSlot tracks[MAX_TRACK_SLOTS];

static char rxBuf[80];
static uint8_t rxLen = 0;
static bool rxActive = false;

static uint16_t crcErr = 0;
static uint16_t rxCount = 0;
static uint8_t lastMode = MODE_AUTO_LEAD;
static float lastTurretDeg = 90.0f;
static float lastCmdDeg = 90.0f;
static int16_t lastLockId = -1;
static uint8_t lastLockFrames = 0;
static int16_t lastLeadDeg = 0;
static uint8_t lastFireFlag = 0;
static bool cooldownActive = false;
static uint16_t lastFireTU16 = 0;

static bool havePacket = false;
static bool failsafeActive = false;
static unsigned long lastRxMs = 0;
static unsigned long laserOffMs = 0;
static unsigned long lastOledMs = 0;
static uint8_t oledPageIdx = 0;
static bool oledDirty = true;
static uint16_t oledRowHash[OLED_PAGES];
static bool oledRowValid[OLED_PAGES];

static uint16_t hashRowText(const char *s) {
  uint16_t h = 0x811CU;
  while (*s) {
    h ^= (uint8_t)(*s++);
    h = (uint16_t)(h * 0x0193U);
  }
  return h;
}

static void resetTracker() {
  for (uint8_t i = 0; i < MAX_TRACK_SLOTS; i++) {
    tracks[i].id = -1;
    tracks[i].active = false;
    tracks[i].frames = 0;
    tracks[i].t_prev = 0;
    tracks[i].x = 0.0f;
    tracks[i].y = 0.0f;
    tracks[i].vx = 0.0f;
    tracks[i].vy = 0.0f;
  }
  lastLockId = -1;
  lastLockFrames = 0;
  cooldownActive = false;
  lastFireTU16 = 0;
}

static void updateTrack(int16_t id, float xm, float ym, uint16_t tNow) {
  int8_t found = -1;
  for (uint8_t i = 0; i < MAX_TRACK_SLOTS; i++) {
    if (tracks[i].active && tracks[i].id == id) {
      found = (int8_t)i;
      break;
    }
  }

  if (found >= 0) {
    TrackSlot &s = tracks[found];
    uint16_t dtMs = (uint16_t)(tNow - s.t_prev);
    float dt = clampf((float)dtMs * 0.001f, DT_MIN_S, DT_MAX_S);

    if (s.frames == 1) {
      s.vx = (xm - s.x) / dt;
      s.vy = (ym - s.y) / dt;
      s.x = xm;
      s.y = ym;
      s.frames = 2;
    } else {
      float xp = s.x + s.vx * dt;
      float yp = s.y + s.vy * dt;
      float rx = xm - xp;
      float ry = ym - yp;
      s.x = xp + TRACK_ALPHA * rx;
      s.y = yp + TRACK_ALPHA * ry;
      s.vx = s.vx + (TRACK_BETA / dt) * rx;
      s.vy = s.vy + (TRACK_BETA / dt) * ry;
      if (s.frames < 255) {
        s.frames++;
      }
    }
    s.t_prev = tNow;
    return;
  }

  // Allocate inactive slot, or evict stalest slot if all 6 are occupied
  int8_t slotIdx = -1;
  for (uint8_t i = 0; i < MAX_TRACK_SLOTS; i++) {
    if (!tracks[i].active) {
      slotIdx = (int8_t)i;
      break;
    }
  }
  if (slotIdx < 0) {
    uint16_t maxAge = 0;
    slotIdx = 0;
    for (uint8_t i = 0; i < MAX_TRACK_SLOTS; i++) {
      uint16_t age = (uint16_t)(tNow - tracks[i].t_prev);
      if (age >= maxAge) {
        maxAge = age;
        slotIdx = (int8_t)i;
      }
    }
  }

  TrackSlot &s = tracks[slotIdx];
  s.id = id;
  s.active = true;
  s.frames = 1;
  s.t_prev = tNow;
  s.x = xm;
  s.y = ym;
  s.vx = 0.0f;
  s.vy = 0.0f;
}

static void expireStaleTracks(uint16_t tNow) {
  for (uint8_t i = 0; i < MAX_TRACK_SLOTS; i++) {
    if (tracks[i].active && (uint16_t)(tNow - tracks[i].t_prev) > TRACK_STALE_MS) {
      tracks[i].active = false;
      tracks[i].id = -1;
      tracks[i].frames = 0;
    }
  }
}

static void sendCommandFrame(int16_t cmdDegX10, int16_t predX, int16_t predY, int16_t lockId, uint8_t fire) {
  char payload[40];
  char frame[48];
  snprintf(payload, sizeof(payload), "C,%d,%d,%d,%d,%u",
           (int)cmdDegX10, (int)predX, (int)predY, (int)lockId, (unsigned)fire);
  uint8_t crc = crc8Compute(payload, strlen(payload));
  snprintf(frame, sizeof(frame), "$%s*%02X\n", payload, (unsigned)crc);
  Serial.print(frame);
}

static void processTelemetry(uint16_t tNow, float turretDeg, float slewDps, uint8_t mode,
                             uint8_t count, const int16_t *obsId,
                             const int16_t *obsX, const int16_t *obsY) {
  // Update cooldown safely across uint16_t rollover
  if (cooldownActive && (uint16_t)(tNow - lastFireTU16) >= FIRE_COOLDOWN_MS) {
    cooldownActive = false;
  }

  // Always update tracker so mode switches have warm velocity estimates
  for (uint8_t i = 0; i < count; i++) {
    updateTrack(obsId[i], (float)obsX[i], (float)obsY[i], tNow);
  }
  expireStaleTracks(tNow);

  float effSlew = (slewDps > 10.0f) ? slewDps : 10.0f;
  float cmdDeg = clampf(turretDeg, 0.0f, 180.0f);
  float px = 0.0f;
  float py = 90.0f;
  int16_t lockId = -1;
  uint8_t lockFrames = 0;
  int16_t leadDeg = 0;
  uint8_t fire = 0;

  if (mode == MODE_MANUAL) {
    float rad = cmdDeg * DEG2RAD_F;
    px = cosf(rad) * 90.0f;
    py = sinf(rad) * 90.0f;
    lockId = -1;
    fire = 0;
  } else {
    // Threat prioritization across tracks observed in this $T frame
    int8_t bestIdx = -1;
    float bestScore = 1.0e9f;

    for (uint8_t i = 0; i < MAX_TRACK_SLOTS; i++) {
      const TrackSlot &s = tracks[i];
      if (!s.active || s.t_prev != tNow) continue;

      float r = sqrtf(s.x * s.x + s.y * s.y);
      if (r < 1.0f) r = 1.0f;

      float vClose = -(s.x * s.vx + s.y * s.vy) / r;
      float tti = (vClose > 2.0f) ? (r / vClose) : (r / 12.0f + 4.0f);

      float angI = clampf(atan2f(s.y, s.x) * RAD2DEG_F, 0.0f, 180.0f);
      float tSlew = fabsf(angI - turretDeg) / effSlew;
      float bonus = (s.id == lastLockId) ? 0.50f : 0.0f;
      float score = tti + 0.60f * tSlew - bonus;

      if (bestIdx < 0 || score < bestScore) {
        bestScore = score;
        bestIdx = (int8_t)i;
      }
    }

    if (bestIdx >= 0) {
      const TrackSlot &s = tracks[bestIdx];
      lockId = s.id;
      lockFrames = s.frames;

      float angNow = clampf(atan2f(s.y, s.x) * RAD2DEG_F, 0.0f, 180.0f);

      if (mode == MODE_AUTO_LEAD) {
        float tLead = clampf(fabsf(angNow - turretDeg) / effSlew + LEAD_T_LAT_S, 0.0f, LEAD_MAX_T_S);
        for (uint8_t iter = 0; iter < LEAD_ITERS; iter++) {
          px = s.x + s.vx * tLead;
          py = s.y + s.vy * tLead;
          if (py < 0.0f) py = 0.0f;
          cmdDeg = clampf(atan2f(py, px) * RAD2DEG_F, 0.0f, 180.0f);
          tLead = clampf(fabsf(cmdDeg - turretDeg) / effSlew + LEAD_T_LAT_S, 0.0f, LEAD_MAX_T_S);
        }
        leadDeg = (int16_t)clampi((int)lroundf(cmdDeg - angNow), -180, 180);
      } else {
        // MODE_AUTO_NOLEAD: aim at instantaneous position (t_lead = 0)
        px = s.x;
        py = (s.y < 0.0f) ? 0.0f : s.y;
        cmdDeg = clampf(atan2f(py, px) * RAD2DEG_F, 0.0f, 180.0f);
        leadDeg = 0;
      }

      // Closed-loop fire-control gate
      float predRange = sqrtf(px * px + py * py);
      if (lockFrames >= 2 &&
          fabsf(turretDeg - cmdDeg) <= FIRE_TOL_DEG &&
          predRange <= FIRE_MAX_RANGE &&
          !cooldownActive) {
        fire = 1;
        lastFireTU16 = tNow;
        cooldownActive = true;
      }
    }
  }

  int16_t cmdDegX10 = (int16_t)clampi((int)lroundf(cmdDeg * 10.0f), 0, 1800);
  int16_t predXi = (int16_t)clampi((int)lroundf(px), -105, 105);
  int16_t predYi = (int16_t)clampi((int)lroundf(py), 0, 105);

  lastMode = mode;
  lastTurretDeg = clampf(turretDeg, 0.0f, 180.0f);
  lastCmdDeg = cmdDeg;
  lastLockId = lockId;
  lastLockFrames = lockFrames;
  lastLeadDeg = leadDeg;
  lastFireFlag = fire;

  turretServo.write(clampi((int)lroundf(cmdDeg), 0, 180));
  digitalWrite(LED_LOCK_PIN, (lockId >= 0) ? HIGH : LOW);
  if (fire == 1) {
    digitalWrite(LED_LASER_PIN, HIGH);
    laserOffMs = millis() + LASER_LATCH_MS;
  }

  sendCommandFrame(cmdDegX10, predXi, predYi, lockId, fire);

  rxCount++;
  havePacket = true;
  failsafeActive = false;
  lastRxMs = millis();
  oledDirty = true;
}

static void handleTelemetryFrame(char *line) {
  char *star = strchr(line, '*');
  if (!star || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
    crcErr++;
    oledDirty = true;
    return;
  }

  uint8_t expectedCrc = 0;
  if (!parseHexByte(star + 1, &expectedCrc)) {
    crcErr++;
    oledDirty = true;
    return;
  }

  uint8_t actualCrc = crc8Compute(line, (size_t)(star - line));
  if (actualCrc != expectedCrc) {
    crcErr++;
    oledDirty = true;
    return;
  }

  *star = '\0';
  if (line[0] != 'T' || line[1] != ',') {
    crcErr++;
    oledDirty = true;
    return;
  }

  const char *p = line + 2;
  int32_t tMsRaw = 0, degX10 = 0, slewRaw = 0, modeRaw = 0, nRaw = 0;
  if (!parseIntField(&p, &tMsRaw, true) ||
      !parseIntField(&p, &degX10, true) ||
      !parseIntField(&p, &slewRaw, true) ||
      !parseIntField(&p, &modeRaw, true)) {
    crcErr++;
    oledDirty = true;
    return;
  }

  if (tMsRaw < 0 || tMsRaw > 65535L ||
      degX10 < 0 || degX10 > 1800L ||
      slewRaw < 10 || slewRaw > 360L ||
      modeRaw < 0 || modeRaw > 2) {
    crcErr++;
    oledDirty = true;
    return;
  }

  // Peek count without expecting trailing comma if n == 0
  if (!parseIntField(&p, &nRaw, false)) {
    // Try parsing with trailing comma for n > 0
    const char *pRetry = p;
    if (!parseIntField(&pRetry, &nRaw, true) || nRaw <= 0 || nRaw > MAX_ACTIVE_DRONES) {
      crcErr++;
      oledDirty = true;
      return;
    }
    p = pRetry;
  } else {
    if (nRaw != 0) {
      crcErr++;
      oledDirty = true;
      return;
    }
  }

  int16_t obsId[MAX_ACTIVE_DRONES];
  int16_t obsX[MAX_ACTIVE_DRONES];
  int16_t obsY[MAX_ACTIVE_DRONES];
  for (int32_t i = 0; i < nRaw; i++) {
    int32_t id = 0, x = 0, y = 0;
    bool moreAfter = (i + 1 < nRaw);
    if (!parseIntField(&p, &id, true) ||
        !parseIntField(&p, &x, true) ||
        !parseIntField(&p, &y, moreAfter)) {
      crcErr++;
      oledDirty = true;
      return;
    }
    obsId[i] = (int16_t)id;
    obsX[i] = (int16_t)x;
    obsY[i] = (int16_t)y;
  }

  processTelemetry((uint16_t)tMsRaw, (float)degX10 * 0.1f, (float)slewRaw,
                   (uint8_t)modeRaw, (uint8_t)nRaw, obsId, obsX, obsY);
}

static void pollMegaUart() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '$') {
      rxLen = 0;
      rxActive = true;
      continue;
    }
    if (!rxActive) continue;

    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      rxActive = false;
      if (rxLen > 0) {
        handleTelemetryFrame(rxBuf);
      }
      rxLen = 0;
    } else if (rxLen < (sizeof(rxBuf) - 1)) {
      rxBuf[rxLen++] = c;
    } else {
      rxActive = false;
      rxLen = 0;
      crcErr++;
      oledDirty = true;
    }
  }
}

static void formatOledRow(uint8_t page, bool linkOk, bool laserOn, char *out, size_t outLen) {
  switch (page) {
    case 0:
      snprintf(out, outLen, "HELIOS FIRE-CTRL");
      break;
    case 1:
      if (failsafeActive) {
        snprintf(out, outLen, "SAFE: LINK LOST");
      } else if (lastMode == MODE_AUTO_LEAD) {
        snprintf(out, outLen, "MODE: AUTO-LEAD");
      } else if (lastMode == MODE_AUTO_NOLEAD) {
        snprintf(out, outLen, "MODE: AUTO-NOLEAD");
      } else {
        snprintf(out, outLen, "MODE: MANUAL");
      }
      break;
    case 2:
      if (failsafeActive) {
        snprintf(out, outLen, "LINK:LOST CRC:%u", (unsigned)crcErr);
      } else {
        snprintf(out, outLen, "LINK:%-4s CRC:%u", linkOk ? "OK" : "WAIT", (unsigned)crcErr);
      }
      break;
    case 3:
      if (lastLockId >= 0) {
        snprintf(out, outLen, "LOCK: ID %02d  FR:%u", (int)lastLockId, (unsigned)lastLockFrames);
      } else {
        snprintf(out, outLen, "LOCK: ID --  FR:0");
      }
      break;
    case 4:
      snprintf(out, outLen, "ANG: %03d -> CMD: %03d",
               (int)lroundf(lastTurretDeg), (int)lroundf(lastCmdDeg));
      break;
    case 5:
      snprintf(out, outLen, "LEAD:%+4dD FIRE:%s",
               (int)clampi(lastLeadDeg, -180, 180),
               (laserOn || lastFireFlag) ? "YES" : "NO ");
      break;
    case 6:
      snprintf(out, outLen, "FREE RAM: %dB", freeRam());
      break;
    case 7:
    default:
      snprintf(out, outLen, "D9:SERVO D7:LK D8:LS");
      break;
  }
}

static bool refreshOledPage(uint8_t page, bool linkOk, bool laserOn) {
  char line[24];
  formatOledRow(page, linkOk, laserOn, line, sizeof(line));
  uint16_t h = hashRowText(line);
  if (oledRowValid[page] && oledRowHash[page] == h) {
    return false;
  }
  oledPrintRow(page, line);
  oledRowHash[page] = h;
  oledRowValid[page] = true;
  return true;
}

// -------------------- Setup & Main Loop --------------------
void setup() {
  Serial.begin(UART_BAUD);

  pinMode(LED_LOCK_PIN, OUTPUT);
  pinMode(LED_LASER_PIN, OUTPUT);
  digitalWrite(LED_LOCK_PIN, LOW);
  digitalWrite(LED_LASER_PIN, LOW);

  turretServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  turretServo.write(90);

  failsafeActive = false;
  resetTracker();

  oledInit();
  oledClear();
  for (uint8_t p = 0; p < OLED_PAGES; p++) {
    oledRowValid[p] = false;
    refreshOledPage(p, false, false);
  }
  lastOledMs = millis();
  oledDirty = false;
}

void loop() {
  pollMegaUart();

  unsigned long now = millis();
  bool linkOk = havePacket && ((now - lastRxMs) <= LINK_TIMEOUT_MS);
  bool laserOn = (laserOffMs != 0UL) && ((long)(laserOffMs - now) > 0);

  if (!linkOk) {
    if (havePacket && !failsafeActive) {
      failsafeActive = true;
      turretServo.write(90);
      lastCmdDeg = 90.0f;
      lastLockId = -1;
      lastLockFrames = 0;
      lastLeadDeg = 0;
      lastFireFlag = 0;
      resetTracker();
      oledDirty = true;
    }
    digitalWrite(LED_LOCK_PIN, LOW);
    digitalWrite(LED_LASER_PIN, LOW);
    laserOn = false;
    laserOffMs = 0UL;
  } else if (!laserOn) {
    digitalWrite(LED_LASER_PIN, LOW);
    laserOffMs = 0UL;
  }

  // Scan up to 8 rows per 30 ms tick, drawing at most 1 changed row (skips unchanged rows)
  if ((now - lastOledMs) >= OLED_REFRESH_MS) {
    lastOledMs = now;
    bool updated = false;
    for (uint8_t attempt = 0; attempt < OLED_PAGES; attempt++) {
      uint8_t p = oledPageIdx;
      oledPageIdx = (uint8_t)((oledPageIdx + 1U) & 0x07U);
      if (refreshOledPage(p, linkOk, laserOn)) {
        updated = true;
        break;
      }
    }
    if (!updated) {
      oledDirty = false;
    }
  }
}
