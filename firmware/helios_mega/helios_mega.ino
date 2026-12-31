/*
 * HELIOS - Arduino Mega 2560 (Radar plant simulator, TFT HUD & controls)
 * Zero third-party libraries, zero String class
 *
 * EWsim pinout:
 *   ILI9341 240x320 SPI TFT: CS=D53, DC=D49, RS=D48, DI=D51, CK=D52, DO=D50
 *   TFT_BGR = 1 -> MADCTL = 0x48
 *   UART1 (38400 8N1): Mega D18 (TX1) -> Uno RX 0, Mega D19 (RX1) <- Uno TX 1
 *   Controls: Joystick (A0, A1, D22), Mode Btn (D24), Swarm Btn (D26),
 *             Slew Pot (A2), Passive Buzzer (D6 -> 100R -> +)
 *   USB Serial (38400): periodic debug logs
 */
#define TFT_BGR          1
#define SIM_TICK_MS      150UL
#define DEFAULT_SLEW_DPS 90
#define HIT_RADIUS       7.0f
#define RADAR_NOISE_AMP  2
#ifndef ENABLE_BUZZER
#define ENABLE_BUZZER    1  // 1 = crisp 1 kHz (50 ms) hit-only chirp on confirmed drone kill
#endif

#include <SPI.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// -------------------- Pin & Display Constants --------------------
#define TFT_CS 53
#define TFT_DC 49
#define TFT_RS 48

#define JOY_VRX_PIN  A0
#define JOY_VRY_PIN  A1
#define JOY_SW_PIN   22
#define POT_SLEW_PIN A2
#define BTN_MODE_PIN 24
#define BTN_SWARM_PIN 26
#define BUZZER_PIN   6

#define BTN_DEBOUNCE_MS        2UL
#define JOY_POLL_MS            30UL
#define JOY_DEADZONE           60
#define MANUAL_FIRE_COOLDOWN_MS 550UL

#define TFT_W  240
#define TFT_H  320

#if TFT_BGR
#define TFT_MADCTL 0x48
#else
#define TFT_MADCTL 0x40
#endif

// Pure black matches EWsim initial VRAM so boot skips the 76,800-px full clear!
#define COL_BG      0x0000
#define COL_PANEL   0x0823
#define COL_CYAN    0x07FF
#define COL_GREEN   0x07E0
#define COL_DKGREEN 0x0320
#define COL_GRID    0x01A0
#define COL_RED     0xF800
#define COL_ORANGE  0xFD20
#define COL_YELLOW  0xFFE0
#define COL_WHITE   0xFFFF
#define COL_GRAY    0x8410

// Radar geometry (1 px = 1 world unit)
#define RADAR_CX    120
#define RADAR_CY    215
#define RADAR_R1    35
#define RADAR_R2    70
#define RADAR_R_OUT 105
#define RAY_IDLE_R  22
#define RAY_FIRE_R  103

// Game & HIL Constants
#define UART_BAUD          38400UL
#define LINK_TIMEOUT_MS    1000UL
#define GAMEOVER_RESTART_MS 3000UL
#define WAVE_CLEAR_MS       900UL
#define LASER_CHARGE_MS     450UL
#define LASER_VIS_MS        180UL
#define EXPLOSION_VIS_MS    250UL
#define HUB_FLASH_MS        250UL
#define STATUS_HOLD_MS      1100UL
#define NOLEAD_DEMO_SLEW    45U

#define MAX_ACTIVE_DRONES  4
#define MAX_EXPLOSIONS     4
#define BASE_HP_INIT       5
#define BREACH_RADIUS      8.0f

#define MODE_AUTO_LEAD     0
#define MODE_AUTO_NOLEAD   1
#define MODE_MANUAL        2

#define STATE_PLAYING      1
#define STATE_GAMEOVER     2

#define DEG2RAD_F          0.0174532925f

// -------------------- Compact 5x7 ASCII Font (0x20..0x5F) --------------------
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

static uint32_t rngState = 0x1234ABCDUL;
static uint32_t lcgNext() {
  rngState = rngState * 1664525UL + 1013904223UL;
  return rngState;
}

static int32_t rngRange(int32_t lo, int32_t hi) {
  if (hi <= lo) return lo;
  return lo + (int32_t)(lcgNext() % (uint32_t)(hi - lo + 1));
}

// -------------------- Minimal ILI9341 SPI Driver --------------------
static const SPISettings tftSpiSettings(8000000UL, MSBFIRST, SPI_MODE0);

static inline void spiWriteByte(uint8_t b) {
  SPDR = b;
  while (!(SPSR & _BV(SPIF))) {
  }
}

static inline void spiWriteColor(uint16_t color) {
  SPDR = (uint8_t)(color >> 8);
  while (!(SPSR & _BV(SPIF))) {
  }
  SPDR = (uint8_t)(color & 0xFF);
  while (!(SPSR & _BV(SPIF))) {
  }
}

static inline void tftSelect() {
  SPI.beginTransaction(tftSpiSettings);
  digitalWrite(TFT_CS, LOW);
}

static inline void tftDeselect() {
  digitalWrite(TFT_CS, HIGH);
  SPI.endTransaction();
}

static void tftWriteCmd(uint8_t cmd) {
  digitalWrite(TFT_DC, LOW);
  spiWriteByte(cmd);
  digitalWrite(TFT_DC, HIGH);
}

static void tftSetWindow(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
  tftWriteCmd(0x2A);
  spiWriteByte((uint8_t)(x0 >> 8));
  spiWriteByte((uint8_t)(x0 & 0xFF));
  spiWriteByte((uint8_t)(x1 >> 8));
  spiWriteByte((uint8_t)(x1 & 0xFF));

  tftWriteCmd(0x2B);
  spiWriteByte((uint8_t)(y0 >> 8));
  spiWriteByte((uint8_t)(y0 & 0xFF));
  spiWriteByte((uint8_t)(y1 >> 8));
  spiWriteByte((uint8_t)(y1 & 0xFF));

  tftWriteCmd(0x2C);
}

static void tftInit() {
  pinMode(TFT_CS, OUTPUT);
  digitalWrite(TFT_CS, HIGH);
  pinMode(TFT_DC, OUTPUT);
  digitalWrite(TFT_DC, HIGH);
  pinMode(TFT_RS, OUTPUT);
  digitalWrite(TFT_RS, HIGH);

  SPI.begin();

  digitalWrite(TFT_RS, LOW);
  delay(20);
  digitalWrite(TFT_RS, HIGH);
  delay(50);

  tftSelect();
  tftWriteCmd(0x01); // Software Reset
  tftDeselect();
  delay(120);

  tftSelect();
  tftWriteCmd(0x11); // Sleep Out
  tftDeselect();
  delay(120);

  tftSelect();
  tftWriteCmd(0x3A); // 16-bit RGB565
  spiWriteByte(0x55);

  tftWriteCmd(0x36); // MADCTL portrait
  spiWriteByte(TFT_MADCTL);

  tftWriteCmd(0x29); // Display ON
  tftDeselect();
  delay(20);
}

static void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
  if (w <= 0 || h <= 0 || x >= TFT_W || y >= TFT_H) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > TFT_W) w = TFT_W - x;
  if (y + h > TFT_H) h = TFT_H - y;
  if (w <= 0 || h <= 0) return;

  uint8_t hi = (uint8_t)(color >> 8);
  uint8_t lo = (uint8_t)(color & 0xFF);
  uint32_t total = (uint32_t)w * (uint32_t)h;

  tftSelect();
  tftSetWindow(x, y, x + w - 1, y + h - 1);
  while (total--) {
    SPDR = hi;
    while (!(SPSR & _BV(SPIF))) {
    }
    SPDR = lo;
    while (!(SPSR & _BV(SPIF))) {
    }
  }
  tftDeselect();
}

static void drawHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
  fillRect(x, y, w, 1, color);
}

static void drawVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
  fillRect(x, y, 1, h, color);
}

static void drawRectOutline(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
  drawHLine(x, y, w, color);
  drawHLine(x, y + h - 1, w, color);
  drawVLine(x, y, h, color);
  drawVLine(x + w - 1, y, h, color);
}

static void drawDashedLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
  int16_t dx = (int16_t)abs((int)(x1 - x0));
  int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t dy = (int16_t)-abs((int)(y1 - y0));
  int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = (int16_t)(dx + dy);
  uint8_t step = 0;

  tftSelect();
  for (;;) {
    if ((step & 0x03U) < 2U && x0 >= 0 && x0 < TFT_W && y0 >= 40 && y0 < 224) {
      tftSetWindow(x0, y0, x0, y0);
      spiWriteColor(color);
    }
    if (x0 == x1 && y0 == y1) break;
    step++;
    int16_t e2 = (int16_t)(2 * err);
    if (e2 >= dy) {
      err = (int16_t)(err + dy);
      x0 = (int16_t)(x0 + sx);
    }
    if (e2 <= dx) {
      err = (int16_t)(err + dx);
      y0 = (int16_t)(y0 + sy);
    }
  }
  tftDeselect();
}

static void drawCornerBrackets(int16_t cx, int16_t cy, int16_t half, int16_t arm, uint16_t color) {
  int16_t x0 = (int16_t)(cx - half);
  int16_t x1 = (int16_t)(cx + half);
  int16_t y0 = (int16_t)(cy - half);
  int16_t y1 = (int16_t)(cy + half);

  if (y0 >= 40 && y0 < 224) {
    drawHLine(x0, y0, arm, color);
    drawHLine((int16_t)(x1 - arm + 1), y0, arm, color);
  }
  if (y1 >= 40 && y1 < 224) {
    drawHLine(x0, y1, arm, color);
    drawHLine((int16_t)(x1 - arm + 1), y1, arm, color);
  }
  int16_t topY = (y0 < 40) ? 40 : y0;
  int16_t topH = (int16_t)((y0 + arm > 224 ? 224 : y0 + arm) - topY);
  if (topH > 0) {
    if (x0 >= 0 && x0 < TFT_W) drawVLine(x0, topY, topH, color);
    if (x1 >= 0 && x1 < TFT_W) drawVLine(x1, topY, topH, color);
  }
  int16_t botStart = (int16_t)(y1 - arm + 1);
  if (botStart < 40) botStart = 40;
  int16_t botEnd = (y1 >= 224) ? 223 : y1;
  int16_t botH = (int16_t)(botEnd - botStart + 1);
  if (botH > 0) {
    if (x0 >= 0 && x0 < TFT_W) drawVLine(x0, botStart, botH, color);
    if (x1 >= 0 && x1 < TFT_W) drawVLine(x1, botStart, botH, color);
  }
}

static void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
  int16_t dx = (int16_t)abs((int)(x1 - x0));
  int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t dy = (int16_t)-abs((int)(y1 - y0));
  int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = (int16_t)(dx + dy);

  tftSelect();
  for (;;) {
    if (x0 >= 0 && x0 < TFT_W && y0 >= 0 && y0 < TFT_H) {
      tftSetWindow(x0, y0, x0, y0);
      spiWriteColor(color);
    }
    if (x0 == x1 && y0 == y1) break;
    int16_t e2 = (int16_t)(2 * err);
    if (e2 >= dy) {
      err = (int16_t)(err + dy);
      x0 = (int16_t)(x0 + sx);
    }
    if (e2 <= dx) {
      err = (int16_t)(err + dx);
      y0 = (int16_t)(y0 + sy);
    }
  }
  tftDeselect();
}

static inline void plotArcPoint(int16_t px, int16_t py, int16_t maxY, uint16_t color) {
  if (py <= maxY && px >= 0 && px < TFT_W && py >= 40 && py < 224) {
    tftSetWindow(px, py, px, py);
    spiWriteColor(color);
  }
}

static void drawCircleArc(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
  int16_t x = r;
  int16_t y = 0;
  int16_t d = (int16_t)(1 - r);

  tftSelect();
  while (x >= y) {
    plotArcPoint((int16_t)(cx + x), (int16_t)(cy - y), cy, color);
    plotArcPoint((int16_t)(cx - x), (int16_t)(cy - y), cy, color);
    plotArcPoint((int16_t)(cx + y), (int16_t)(cy - x), cy, color);
    plotArcPoint((int16_t)(cx - y), (int16_t)(cy - x), cy, color);
    y++;
    if (d <= 0) {
      d = (int16_t)(d + 2 * y + 1);
    } else {
      x--;
      d = (int16_t)(d + 2 * (y - x) + 1);
    }
  }
  tftDeselect();
}

static void drawFullCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
  if (r <= 0) return;
  int16_t x = r;
  int16_t y = 0;
  int16_t d = (int16_t)(1 - r);

  tftSelect();
  while (x >= y) {
    int16_t pts[8][2] = {
      {(int16_t)(cx + x), (int16_t)(cy + y)}, {(int16_t)(cx - x), (int16_t)(cy + y)},
      {(int16_t)(cx + x), (int16_t)(cy - y)}, {(int16_t)(cx - x), (int16_t)(cy - y)},
      {(int16_t)(cx + y), (int16_t)(cy + x)}, {(int16_t)(cx - y), (int16_t)(cy + x)},
      {(int16_t)(cx + y), (int16_t)(cy - x)}, {(int16_t)(cx - y), (int16_t)(cy - x)}
    };
    for (uint8_t i = 0; i < 8; i++) {
      int16_t px = pts[i][0];
      int16_t py = pts[i][1];
      if (px >= 0 && px < TFT_W && py >= 40 && py < 224) {
        tftSetWindow(px, py, px, py);
        spiWriteColor(color);
      }
    }
    y++;
    if (d <= 0) {
      d = (int16_t)(d + 2 * y + 1);
    } else {
      x--;
      d = (int16_t)(d + 2 * (y - x) + 1);
    }
  }
  tftDeselect();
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

static void drawChar(int16_t x, int16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale) {
  uint8_t idx = mapGlyphIndex(c);
  if (scale == 0) scale = 1;
  int16_t cw = (int16_t)(6 * scale);
  int16_t ch = (int16_t)(7 * scale);
  if (x < 0 || y < 0 || x + cw > TFT_W || y + ch > TFT_H) return;

  uint8_t fgHi = (uint8_t)(fg >> 8);
  uint8_t fgLo = (uint8_t)(fg & 0xFF);
  uint8_t bgHi = (uint8_t)(bg >> 8);
  uint8_t bgLo = (uint8_t)(bg & 0xFF);

  uint8_t cols[5];
  for (uint8_t col = 0; col < 5; col++) {
    cols[col] = pgm_read_byte(&FONT5X7[idx][col]);
  }

  tftSelect();
  tftSetWindow(x, y, x + cw - 1, y + ch - 1);
  for (uint8_t row = 0; row < 7; row++) {
    for (uint8_t sy = 0; sy < scale; sy++) {
      for (uint8_t col = 0; col < 6; col++) {
        bool on = (col < 5) && ((cols[col] >> row) & 0x01);
        uint8_t hi = on ? fgHi : bgHi;
        uint8_t lo = on ? fgLo : bgLo;
        for (uint8_t sx = 0; sx < scale; sx++) {
          SPDR = hi;
          while (!(SPSR & _BV(SPIF))) {
          }
          SPDR = lo;
          while (!(SPSR & _BV(SPIF))) {
          }
        }
      }
    }
  }
  tftDeselect();
}

static void drawText(int16_t x, int16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale) {
  int16_t cx = x;
  int16_t step = (int16_t)(6 * (scale == 0 ? 1 : scale));
  while (*str) {
    drawChar(cx, y, *str++, fg, bg, scale);
    cx = (int16_t)(cx + step);
  }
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

// -------------------- Battlefield, Plant & HIL State --------------------
struct Drone {
  bool active;
  int16_t id;
  float x;
  float y;
  float vx;
  float vy;
  float turnRate;
  int16_t prevSx;
  int16_t prevSy;
};

struct Explosion {
  bool active;
  int16_t sx;
  int16_t sy;
  int16_t prevR;
  unsigned long startMs;
};

static Drone drones[MAX_ACTIVE_DRONES];
static Explosion explosions[MAX_EXPLOSIONS];

static uint8_t gameState = STATE_PLAYING;
static unsigned long stateEnterMs = 0;
static unsigned long lastTickMs = 0;
static unsigned long lastSpawnMs = 0;
static unsigned long waveClearMs = 0;
static bool waveClearing = false;

static bool autoDemoMode = true;
static uint8_t mode = MODE_AUTO_LEAD;
static uint16_t slewDps = DEFAULT_SLEW_DPS;
static uint16_t wave = 1;
static uint8_t waveTotal = 3;
static uint8_t waveSpawned = 0;
static uint8_t waveMaxConcurrent = 2;
static uint16_t waveSpeedMin = 10;
static uint16_t waveSpeedMax = 13;
static unsigned long waveSpawnIntervalMs = 2200UL;

static int8_t baseHp = BASE_HP_INIT;
static uint32_t score = 0;
static uint16_t shots = 0;
static uint16_t hits = 0;
static uint16_t leadShots = 0;
static uint16_t leadHits = 0;
static uint16_t noleadShots = 0;
static uint16_t noleadHits = 0;
static bool benchmarkReported = false;
static bool radarNoiseEnabled = false;
static uint8_t nextDroneId = 1;

static float turretDeg = 90.0f;
static float cmdDeg = 90.0f;
static int16_t predX = 0;
static int16_t predY = 90;
static int16_t lockId = -1;

static unsigned long laserOffMs = 0;
static int16_t laserEndX = -1;
static int16_t laserEndY = -1;
static bool chargeActive = false;
static unsigned long chargeFireMs = 0;
static float chargeDeg = 90.0f;
static unsigned long hubFlashOffMs = 0;

// Controls & audio state
static bool btnStable[3] = {true, true, true};
static bool btnLastRaw[3] = {true, true, true};
static unsigned long btnChangeMs[3] = {0UL, 0UL, 0UL};

static uint16_t potSamples[4] = {512, 512, 512, 512};
static uint8_t potIdx = 0;

static bool cursorActive = false;
static float cursorX = 0.0f;
static float cursorY = 75.0f;
static unsigned long manualFireReadyMs = 0UL;
static unsigned long lastJoyMs = 0UL;

static int16_t lastLoggedSlew = -1;
static int16_t lastLoggedManDeg = -1;

// UART state
static char rxBuf[80];
static uint8_t rxLen = 0;
static bool rxActive = false;
static uint16_t txCount = 0;
static uint16_t rxCount = 0;
static uint16_t crcErr = 0;
static bool haveCmd = false;
static unsigned long lastRxMs = 0;

// Dirty-rectangle erase tracking
static bool gridDirty = false;
static uint8_t gridTickDiv = 0;
static int16_t prevRayX = -1;
static int16_t prevRayY = -1;
static int16_t prevPredSx = -1;
static int16_t prevPredSy = -1;
static int16_t prevCurSx = -1;
static int16_t prevCurSy = -1;
static bool prevRayThick = false;
static int16_t prevVecX0 = -1;
static int16_t prevVecY0 = -1;
static int16_t prevVecX1 = -1;
static int16_t prevVecY1 = -1;
static int8_t cacheHpDrawn = -1;
static int16_t cacheChargeState = -1;
static int16_t cacheLeadPct = -1;
static int16_t cacheNoleadPct = -1;
static char cacheLeadTxt[8];
static char cacheNoleadTxt[8];

// -------------------- Hit-Only Buzzer & Input Helpers --------------------
static void playSfx(uint16_t freq, uint16_t durMs) {
#if ENABLE_BUZZER
  tone(BUZZER_PIN, freq, durMs);
#else
  (void)freq;
  (void)durMs;
#endif
}

static bool pollButtonEdge(uint8_t idx, uint8_t pin, unsigned long now) {
  bool raw = (digitalRead(pin) == HIGH);
  if (raw != btnLastRaw[idx]) {
    btnLastRaw[idx] = raw;
    btnChangeMs[idx] = now;
  }
  if ((now - btnChangeMs[idx]) >= BTN_DEBOUNCE_MS && raw != btnStable[idx]) {
    btnStable[idx] = raw;
    if (!btnStable[idx]) {
      return true;
    }
  }
  return false;
}

static uint16_t updatePotSlew(uint16_t rawAdc) {
  potSamples[potIdx] = (rawAdc > 1023U) ? 1023U : rawAdc;
  potIdx = (uint8_t)((potIdx + 1U) & 0x03U);
  uint32_t sum = (uint32_t)potSamples[0] + potSamples[1] + potSamples[2] + potSamples[3];
  uint32_t avg = sum / 4UL;
  return (uint16_t)clampi((int)(30UL + (avg * 150UL) / 1023UL), 30, 180);
}

static char cacheHdrBadge[8];
static char cacheHdrWave[8];
static char cacheHdrHp[8];
static char cacheHdrLink[8];
static char cacheStatus[42];
static char cacheRow[5][42];
static char cacheOverCd[24];

static char statusText[40];
static uint16_t statusColor = COL_CYAN;
static unsigned long statusHoldUntil = 0UL;

static uint16_t effectiveSlewDps() {
  if (autoDemoMode && mode == MODE_AUTO_NOLEAD) {
    return (slewDps < NOLEAD_DEMO_SLEW) ? slewDps : (uint16_t)NOLEAD_DEMO_SLEW;
  }
  return slewDps;
}

static void setStatusMsg(const char *msg, uint16_t color, unsigned long holdMs, unsigned long now) {
  snprintf(statusText, sizeof(statusText), "%-34s", msg);
  statusColor = color;
  statusHoldUntil = now + holdMs;
}

static void reportAbBenchmark(unsigned long now) {
  benchmarkReported = true;
  uint16_t leadAcc = (leadShots > 0) ? (uint16_t)(((uint32_t)leadHits * 100UL) / leadShots) : 0;
  uint16_t noleadAcc = (noleadShots > 0) ? (uint16_t)(((uint32_t)noleadHits * 100UL) / noleadShots) : 0;
  Serial.print(F("[BENCHMARK] AUTO-LEAD: "));
  Serial.print(leadAcc);
  Serial.print(F("% ("));
  Serial.print(leadHits);
  Serial.print(F("/"));
  Serial.print(leadShots);
  Serial.print(F(") vs AUTO-NOLEAD: "));
  Serial.print(noleadAcc);
  Serial.print(F("% ("));
  Serial.print(noleadHits);
  Serial.print(F("/"));
  Serial.print(noleadShots);
  Serial.println(F(")"));

  char msg[36];
  snprintf(msg, sizeof(msg), "LEAD:%u%% vs NO-LEAD:%u%%", (unsigned)leadAcc, (unsigned)noleadAcc);
  setStatusMsg(msg, COL_CYAN, 2200UL, now);
}

static uint8_t countActiveDrones() {
  uint8_t c = 0;
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    if (drones[i].active) c++;
  }
  return c;
}

static void configureWave(uint16_t w, unsigned long now) {
  wave = w;
  waveSpawned = 0;
  waveClearing = false;
  radarNoiseEnabled = (w >= 3U);

  if (w == 3U) {
    Serial.println(F("[RADAR] Sensor noise (+/-2u) + evasive drones ON"));
  }

  if (autoDemoMode) {
    if ((w % 2U) == 0U) {
      mode = MODE_AUTO_NOLEAD;
      setStatusMsg("DEMO: NO-LEAD (WATCH MISS)", COL_ORANGE, 2000UL, now);
      Serial.println(F("[DEMO] Wave switched to AUTO-NOLEAD (45 dps cap - watch misses!)"));
    } else {
      mode = MODE_AUTO_LEAD;
      if (w > 1) {
        setStatusMsg("DEMO: AUTO-LEAD (WATCH HITS)", COL_GREEN, 2000UL, now);
        Serial.println(F("[DEMO] Wave switched to AUTO-LEAD (smart prediction!)"));
      }
    }
  }

  if (w == 1) {
    waveTotal = 3;
    waveSpeedMin = 11;
    waveSpeedMax = 14;
    waveSpawnIntervalMs = 2000UL;
    waveMaxConcurrent = 2;
  } else if (autoDemoMode && (w % 2U) == 0U) {
    waveTotal = 3;
    waveSpeedMin = 18;
    waveSpeedMax = 22;
    waveSpawnIntervalMs = 1700UL;
    waveMaxConcurrent = 3;
  } else if (w == 3) {
    waveTotal = 5;
    waveSpeedMin = 14;
    waveSpeedMax = 18;
    waveSpawnIntervalMs = 1500UL;
    waveMaxConcurrent = 3;
  } else if (w == 4) {
    waveTotal = 6;
    waveSpeedMin = 16;
    waveSpeedMax = 20;
    waveSpawnIntervalMs = 1200UL;
    waveMaxConcurrent = 4;
  } else {
    uint16_t tot = (uint16_t)(6 + (w - 4));
    waveTotal = (uint8_t)((tot > 10) ? 10 : tot);
    waveSpeedMin = 18;
    waveSpeedMax = 22;
    waveSpawnIntervalMs = 1000UL;
    waveMaxConcurrent = 4;
  }
}

static void spawnDrone(unsigned long now) {
  int8_t slot = -1;
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    if (!drones[i].active) {
      slot = (int8_t)i;
      break;
    }
  }
  if (slot < 0) return;

  bool crossing = (autoDemoMode && mode == MODE_AUTO_NOLEAD) || (rngRange(0, 99) < 60);
  int32_t angDeg;
  if (crossing) {
    angDeg = (rngRange(0, 1) == 0) ? rngRange(15, 50) : rngRange(130, 165);
  } else {
    angDeg = rngRange(25, 155);
  }

  float r = (float)rngRange(100, 103);
  float rad = (float)angDeg * DEG2RAD_F;
  float x = cosf(rad) * r;
  float y = sinf(rad) * r;
  float speed = (float)rngRange((int32_t)waveSpeedMin, (int32_t)waveSpeedMax);

  float tx = 0.0f;
  float ty = 0.0f;
  if (crossing) {
    // Aim across the inner defense zone so tangential velocity is high
    tx = (x > 0.0f) ? (float)rngRange(-45, -15) : (float)rngRange(15, 45);
    ty = (float)rngRange(18, 42);
  } else {
    tx = (float)rngRange(-6, 6);
    ty = 0.0f;
  }

  float dx = tx - x;
  float dy = ty - y;
  float dist = sqrtf(dx * dx + dy * dy);
  if (dist < 1.0f) dist = 1.0f;

  Drone &d = drones[slot];
  d.active = true;
  d.id = (int16_t)nextDroneId;
  nextDroneId++;
  if (nextDroneId > 99) nextDroneId = 1;
  d.x = x;
  d.y = y;
  d.vx = (dx / dist) * speed;
  d.vy = (dy / dist) * speed;
  d.turnRate = (wave >= 3U && rngRange(0, 1) == 0)
                   ? ((rngRange(0, 1) == 0 ? 1.0f : -1.0f) * 0.18f)
                   : 0.0f;
  d.prevSx = -1;
  d.prevSy = -1;

  waveSpawned++;
  lastSpawnMs = now;
}

static void spawnDroneAt(unsigned long now, float x, float y, uint16_t minSpd, uint16_t maxSpd) {
  int8_t slot = -1;
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    if (!drones[i].active) {
      slot = (int8_t)i;
      break;
    }
  }
  if (slot < 0) return;

  float speed = (float)rngRange((int32_t)minSpd, (int32_t)maxSpd);
  float tx = (x > 0.0f) ? (float)rngRange(-45, -15) : (float)rngRange(15, 45);
  float ty = (float)rngRange(18, 42);
  float dx = tx - x;
  float dy = ty - y;
  float dist = sqrtf(dx * dx + dy * dy);
  if (dist < 1.0f) {
    dx = 0.0f;
    dy = -1.0f;
    dist = 1.0f;
  }

  Drone &d = drones[slot];
  d.active = true;
  d.id = (int16_t)nextDroneId;
  nextDroneId++;
  if (nextDroneId > 99) nextDroneId = 1;
  d.x = x;
  d.y = y;
  d.vx = (dx / dist) * speed;
  d.vy = (dy / dist) * speed;
  d.turnRate = 0.0f;
  d.prevSx = -1;
  d.prevSy = -1;
  lastSpawnMs = now;
}

static void launchSwarm(unsigned long now) {
  uint16_t minSpd = (waveSpeedMin > 16U) ? waveSpeedMin : 16U;
  uint16_t maxSpd = (waveSpeedMax > 22U) ? waveSpeedMax : 22U;
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    if (drones[i].active) continue;
    int32_t angDeg = (rngRange(0, 1) == 0) ? rngRange(18, 52) : rngRange(128, 162);
    float r = (float)rngRange(96, 102);
    float rad = (float)angDeg * DEG2RAD_F;
    spawnDroneAt(now, cosf(rad) * r, sinf(rad) * r, minSpd, maxSpd);
  }
}

static void addExplosion(int16_t sx, int16_t sy, unsigned long now) {
  for (uint8_t i = 0; i < MAX_EXPLOSIONS; i++) {
    if (!explosions[i].active) {
      explosions[i].active = true;
      explosions[i].sx = sx;
      explosions[i].sy = sy;
      explosions[i].prevR = 0;
      explosions[i].startMs = now;
      return;
    }
  }
}

static void clearTextCaches() {
  cacheHdrBadge[0] = '\0';
  cacheHdrWave[0] = '\0';
  cacheHdrHp[0] = '\0';
  cacheHdrLink[0] = '\0';
  cacheStatus[0] = '\0';
  cacheOverCd[0] = '\0';
  for (uint8_t i = 0; i < 5; i++) {
    cacheRow[i][0] = '\0';
  }
  cacheHpDrawn = -1;
  cacheChargeState = -1;
  cacheLeadPct = -1;
  cacheNoleadPct = -1;
  cacheLeadTxt[0] = '\0';
  cacheNoleadTxt[0] = '\0';
}

static void drawRadarGrid(bool hubAlert) {
  // Subtle 30/60/120/150 degree sector spokes
  drawLine(RADAR_CX, RADAR_CY, (int16_t)(RADAR_CX + 91), (int16_t)(RADAR_CY - 53), COL_GRID);
  drawLine(RADAR_CX, RADAR_CY, (int16_t)(RADAR_CX + 53), (int16_t)(RADAR_CY - 91), COL_GRID);
  drawLine(RADAR_CX, RADAR_CY, (int16_t)(RADAR_CX - 53), (int16_t)(RADAR_CY - 91), COL_GRID);
  drawLine(RADAR_CX, RADAR_CY, (int16_t)(RADAR_CX - 91), (int16_t)(RADAR_CY - 53), COL_GRID);

  drawCircleArc(RADAR_CX, RADAR_CY, RADAR_R_OUT, COL_GREEN);
  drawCircleArc(RADAR_CX, RADAR_CY, RADAR_R2, COL_DKGREEN);
  drawCircleArc(RADAR_CX, RADAR_CY, RADAR_R1, COL_DKGREEN);
  drawHLine(RADAR_CX - RADAR_R_OUT, RADAR_CY, 2 * RADAR_R_OUT + 1, COL_GREEN);
  drawVLine(RADAR_CX, RADAR_CY - RADAR_R_OUT, RADAR_R_OUT + 1, COL_DKGREEN);

  // Stylized turret dome hub
  fillRect((int16_t)(RADAR_CX - 4), (int16_t)(RADAR_CY - 4), 9, 5, hubAlert ? COL_RED : COL_CYAN);
  fillRect(RADAR_CX, (int16_t)(RADAR_CY - 2), 1, 1, COL_WHITE);
}

static void drawMainStaticUI() {
  // Header bar (y=0..25) — skips 76,800-px clear on pure-black boot!
  fillRect(0, 0, TFT_W, 25, COL_PANEL);
  drawHLine(0, 25, TFT_W, COL_CYAN);
  drawText(6, 5, "HELIOS", COL_CYAN, COL_PANEL, 2);

  // Plain-English live status strip (y=26..39)
  fillRect(0, 26, TFT_W, 13, COL_BG);
  drawHLine(0, 39, TFT_W, COL_DKGREEN);

  // Subtle cockpit corner bezel ticks on radar viewport
  drawHLine(2, 42, 6, COL_DKGREEN);
  drawVLine(2, 42, 6, COL_DKGREEN);
  drawHLine(232, 42, 6, COL_DKGREEN);
  drawVLine(237, 42, 6, COL_DKGREEN);
  drawHLine(2, 221, 6, COL_DKGREEN);
  drawVLine(2, 216, 6, COL_DKGREEN);
  drawHLine(232, 221, 6, COL_DKGREEN);
  drawVLine(237, 216, 6, COL_DKGREEN);

  // Radar degree labels & mini legend
  drawText(114, 98, "90", COL_GRAY, COL_BG, 1);
  drawText(2, 206, "180", COL_GRAY, COL_BG, 1);
  drawText(228, 206, "0", COL_GRAY, COL_BG, 1);

  fillRect(6, 44, 5, 5, COL_RED);
  drawText(14, 43, "DRN", COL_RED, COL_BG, 1);
  drawHLine(6, 55, 5, COL_GREEN);
  drawVLine(8, 53, 5, COL_GREEN);
  drawText(14, 52, "PRED", COL_GREEN, COL_BG, 1);
  drawRectOutline(5, 61, 7, 7, COL_YELLOW);
  drawText(14, 61, "LOCK", COL_YELLOW, COL_BG, 1);
  drawHLine(6, 73, 5, COL_CYAN);
  drawVLine(8, 71, 5, COL_CYAN);
  drawText(14, 70, "CUR", COL_CYAN, COL_BG, 1);

  drawRadarGrid(false);

  // Bottom cockpit telemetry panel (y=224..319)
  drawHLine(0, 224, TFT_W, COL_CYAN);
  fillRect(0, 225, TFT_W, TFT_H - 225, COL_PANEL);

  // Static labels & frames for HP / CHG / A-B bars
  drawText(6, 271, "HP", COL_WHITE, COL_PANEL, 1);
  drawText(122, 271, "CHG", COL_CYAN, COL_PANEL, 1);
  drawRectOutline(144, 270, 88, 9, COL_CYAN);

  drawText(6, 287, "LD", COL_GREEN, COL_PANEL, 1);
  drawRectOutline(22, 286, 58, 8, COL_DKGREEN);
  drawText(122, 287, "NL", COL_ORANGE, COL_PANEL, 1);
  drawRectOutline(138, 286, 58, 8, COL_GRAY);

  clearTextCaches();
}

static void drawGameOverOverlay() {
  fillRect(14, 68, 212, 140, COL_BG);
  drawRectOutline(14, 68, 212, 140, COL_RED);
  drawRectOutline(15, 69, 210, 138, COL_RED);
  fillRect(18, 72, 204, 28, COL_RED);
  drawText(42, 79, "BASE BREACHED", COL_WHITE, COL_RED, 2);

  char buf[32];
  uint16_t acc = (shots > 0) ? (uint16_t)(((uint32_t)hits * 100UL) / shots) : 0;

  snprintf(buf, sizeof(buf), "SCORE: %lu", (unsigned long)score);
  drawText(34, 112, buf, COL_WHITE, COL_BG, 2);

  snprintf(buf, sizeof(buf), "WAVE:%u  ACC:%u%%", (unsigned)wave, (unsigned)acc);
  drawText(34, 140, buf, COL_GREEN, COL_BG, 1);

  snprintf(buf, sizeof(buf), "HITS:%u  SHOTS:%u", (unsigned)hits, (unsigned)shots);
  drawText(34, 158, buf, COL_GRAY, COL_BG, 1);

  cacheOverCd[0] = '\0';
}

static void resetGame(unsigned long now, bool clearOverlay) {
  if (clearOverlay) {
    fillRect(14, 68, 212, 140, COL_BG);
    drawMainStaticUI();
  }

  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    drones[i].active = false;
    drones[i].turnRate = 0.0f;
    drones[i].prevSx = -1;
    drones[i].prevSy = -1;
  }
  for (uint8_t i = 0; i < MAX_EXPLOSIONS; i++) {
    explosions[i].active = false;
    explosions[i].prevR = 0;
  }

  autoDemoMode = true;
  mode = MODE_AUTO_LEAD;
  baseHp = BASE_HP_INIT;
  score = 0;
  shots = 0;
  hits = 0;
  leadShots = 0;
  leadHits = 0;
  noleadShots = 0;
  noleadHits = 0;
  benchmarkReported = false;
  radarNoiseEnabled = false;
  turretDeg = 90.0f;
  cmdDeg = 90.0f;
  predX = 0;
  predY = 90;
  lockId = -1;
  laserOffMs = 0UL;
  laserEndX = -1;
  laserEndY = -1;
  chargeActive = false;
  chargeFireMs = 0UL;
  chargeDeg = 90.0f;
  hubFlashOffMs = 0UL;
  cursorActive = false;
  cursorX = 0.0f;
  cursorY = 75.0f;
  manualFireReadyMs = 0UL;
  gridDirty = false;
  gridTickDiv = 0;
  prevRayX = -1;
  prevRayY = -1;
  prevPredSx = -1;
  prevPredSy = -1;
  prevCurSx = -1;
  prevCurSy = -1;
  prevRayThick = false;
  prevVecX0 = -1;
  prevVecY0 = -1;
  prevVecX1 = -1;
  prevVecY1 = -1;

  configureWave(1, now);
  gameState = STATE_PLAYING;
  stateEnterMs = now;
  lastTickMs = now;
  lastJoyMs = now;
  lastSpawnMs = now;

  setStatusMsg("AUTO-LEAD: TRACKING TARGET", COL_CYAN, 1500UL, now);
  lastLoggedSlew = (int16_t)slewDps;
  lastLoggedManDeg = (int16_t)lroundf(turretDeg);
  Serial.println(F("=== HELIOS READY: AUTO-LEAD (NO SPLASH) ==="));
  spawnDrone(now);
}

// Honest ray-cast laser hit detection using latched slewed turret angle
static void fireHonestLaser(unsigned long now, float fireDeg) {
  shots++;
  if (mode == MODE_AUTO_LEAD) {
    leadShots++;
  } else if (mode == MODE_AUTO_NOLEAD) {
    noleadShots++;
  }
  float rad = fireDeg * DEG2RAD_F;
  float ux = cosf(rad);
  float uy = sinf(rad);

  int8_t hitIdx = -1;
  float hitProj = 1.0e9f;

  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    if (!drones[i].active) continue;
    float proj = drones[i].x * ux + drones[i].y * uy;
    if (proj >= 0.0f && proj <= (float)RADAR_R_OUT) {
      float perp = fabsf(drones[i].x * uy - drones[i].y * ux);
      if (perp <= HIT_RADIUS && proj < hitProj) {
        hitProj = proj;
        hitIdx = (int8_t)i;
      }
    }
  }

  float beamLen = (hitIdx >= 0) ? hitProj : (float)RAY_FIRE_R;
  laserEndX = (int16_t)(RADAR_CX + (int16_t)lroundf(ux * beamLen));
  laserEndY = (int16_t)(RADAR_CY - (int16_t)lroundf(uy * beamLen));
  laserOffMs = now + LASER_VIS_MS;

  if (hitIdx >= 0) {
    Drone &d = drones[hitIdx];
    int16_t sx = (int16_t)(RADAR_CX + (int16_t)lroundf(d.x));
    int16_t sy = (int16_t)(RADAR_CY - (int16_t)lroundf(d.y));
    if (d.prevSx >= 0) {
      fillRect((int16_t)(d.prevSx - 7), (int16_t)(d.prevSy - 7), 15, 15, COL_BG);
    }
    d.active = false;
    d.prevSx = -1;
    d.prevSy = -1;
    addExplosion(sx, sy, now);
    hits++;
    if (mode == MODE_AUTO_LEAD) {
      leadHits++;
    } else if (mode == MODE_AUTO_NOLEAD) {
      noleadHits++;
    }
    score += 100UL;
    gridDirty = true;
    playSfx(1000, 50);
    setStatusMsg("TARGET HIT! +100 PTS", COL_GREEN, STATUS_HOLD_MS, now);
    uint16_t acc = (uint16_t)(((uint32_t)hits * 100UL) / shots);
    Serial.print(F("[FIRE] HIT! Score="));
    Serial.print(score);
    Serial.print(F(" Acc="));
    Serial.print(acc);
    Serial.println(F("%"));
  } else {
    setStatusMsg((mode == MODE_AUTO_NOLEAD) ? "MISSED! (NO-LEAD LAG)" : "SHOT MISSED!",
                 COL_ORANGE, STATUS_HOLD_MS, now);
    uint16_t acc = (uint16_t)(((uint32_t)hits * 100UL) / shots);
    Serial.print(F("[FIRE] MISS! Acc="));
    Serial.print(acc);
    Serial.println(F("%"));
  }
}

static void sendTelemetryFrame(unsigned long now) {
  char payload[76];
  char frame[84];
  uint16_t tMsU16 = (uint16_t)(now & 0xFFFFUL);
  int16_t degX10 = (int16_t)clampi((int)lroundf(turretDeg * 10.0f), 0, 1800);

  uint8_t n = 0;
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    if (drones[i].active) n++;
  }

  uint16_t effSlew = effectiveSlewDps();
  int pos = snprintf(payload, sizeof(payload), "T,%u,%d,%u,%u,%u",
                     (unsigned)tMsU16, (int)degX10, (unsigned)effSlew,
                     (unsigned)mode, (unsigned)n);
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES && pos > 0 && (size_t)pos < sizeof(payload); i++) {
    if (!drones[i].active) continue;
    int32_t nx = (int32_t)lroundf(drones[i].x);
    int32_t ny = (int32_t)lroundf(drones[i].y);
    if (radarNoiseEnabled) {
      nx += rngRange(-RADAR_NOISE_AMP, RADAR_NOISE_AMP);
      ny += rngRange(-RADAR_NOISE_AMP, RADAR_NOISE_AMP);
    }
    int xi = clampi((int)nx, -105, 105);
    int yi = clampi((int)ny, 0, 105);
    pos += snprintf(payload + pos, sizeof(payload) - (size_t)pos,
                    ",%d,%d,%d", (int)drones[i].id, xi, yi);
  }

  uint8_t crc = crc8Compute(payload, strlen(payload));
  snprintf(frame, sizeof(frame), "$%s*%02X\n", payload, (unsigned)crc);
  Serial1.print(frame);
  txCount++;
}

static void handleCommandFrame(char *line) {
  char *star = strchr(line, '*');
  if (!star || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
    crcErr++;
    return;
  }

  uint8_t expectedCrc = 0;
  if (!parseHexByte(star + 1, &expectedCrc)) {
    crcErr++;
    return;
  }

  uint8_t actualCrc = crc8Compute(line, (size_t)(star - line));
  if (actualCrc != expectedCrc) {
    crcErr++;
    return;
  }

  *star = '\0';
  if (line[0] != 'C' || line[1] != ',') {
    crcErr++;
    return;
  }

  const char *p = line + 2;
  int32_t degX10 = 0, px = 0, py = 0, lid = -1, fire = 0;
  if (!parseIntField(&p, &degX10, true) ||
      !parseIntField(&p, &px, true) ||
      !parseIntField(&p, &py, true) ||
      !parseIntField(&p, &lid, true) ||
      !parseIntField(&p, &fire, false)) {
    crcErr++;
    return;
  }

  if (degX10 < 0 || degX10 > 1800L || (fire != 0 && fire != 1)) {
    crcErr++;
    return;
  }

  unsigned long now = millis();
  cmdDeg = clampf((float)degX10 * 0.1f, 0.0f, 180.0f);
  predX = (int16_t)clampi((int)px, -105, 105);
  predY = (int16_t)clampi((int)py, 0, 105);
  lockId = (int16_t)lid;
  haveCmd = true;
  rxCount++;
  lastRxMs = now;

  if (gameState == STATE_PLAYING && fire == 1 && !chargeActive) {
    chargeActive = true;
    chargeFireMs = now + LASER_CHARGE_MS;
    chargeDeg = turretDeg;
    setStatusMsg("CHARGING LASER -> FIRING!", COL_YELLOW, LASER_CHARGE_MS, now);
  }
}

static void pollUnoUart() {
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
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
        handleCommandFrame(rxBuf);
      }
      rxLen = 0;
    } else if (rxLen < (sizeof(rxBuf) - 1)) {
      rxBuf[rxLen++] = c;
    } else {
      rxActive = false;
      rxLen = 0;
      crcErr++;
    }
  }
}

static void stepSimulation(unsigned long now, float dt) {
  // 1. Turret slew dynamics (capped at 45 dps in auto-demo NO-LEAD wave)
  float maxStep = (float)effectiveSlewDps() * dt;
  float diff = clampf(cmdDeg - turretDeg, -maxStep, maxStep);
  turretDeg = clampf(turretDeg + diff, 0.0f, 180.0f);

  // 2. Move drones (with optional curving evasive turn) & fire charged laser
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    Drone &d = drones[i];
    if (!d.active) continue;
    if (d.turnRate != 0.0f) {
      float ang = d.turnRate * dt;
      float c = cosf(ang);
      float s = sinf(ang);
      float nvx = d.vx * c - d.vy * s;
      float nvy = d.vx * s + d.vy * c;
      d.vx = nvx;
      d.vy = nvy;
    }
    d.x += d.vx * dt;
    d.y += d.vy * dt;
  }

  if (chargeActive && (long)(now - chargeFireMs) >= 0) {
    chargeActive = false;
    fireHonestLaser(now, chargeDeg);
  }

  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    Drone &d = drones[i];
    if (!d.active) continue;

    float r = sqrtf(d.x * d.x + d.y * d.y);
    if (r <= BREACH_RADIUS || (d.y <= 2.0f && fabsf(d.x) <= 35.0f)) {
      if (d.prevSx >= 0) {
        fillRect((int16_t)(d.prevSx - 7), (int16_t)(d.prevSy - 7), 15, 15, COL_BG);
      }
      d.active = false;
      d.prevSx = -1;
      d.prevSy = -1;
      if (baseHp > 0) baseHp--;
      hubFlashOffMs = now + HUB_FLASH_MS;
      gridDirty = true;
      setStatusMsg("BASE BREACHED! HP LOST", COL_RED, STATUS_HOLD_MS, now);
      Serial.print(F("[ALERT] BASE HIT! HP="));
      Serial.print((int)baseHp);
      Serial.println(F("/5"));
    } else if (r > (float)(RADAR_R_OUT + 2) || d.y < 0.0f) {
      if (d.prevSx >= 0) {
        fillRect((int16_t)(d.prevSx - 7), (int16_t)(d.prevSy - 7), 15, 15, COL_BG);
      }
      d.active = false;
      d.prevSx = -1;
      d.prevSy = -1;
      gridDirty = true;
    }
  }

  // 3. Game over check
  if (baseHp <= 0) {
    if (!benchmarkReported && (leadShots > 0 || noleadShots > 0)) {
      reportAbBenchmark(now);
    }
    chargeActive = false;
    gameState = STATE_GAMEOVER;
    stateEnterMs = now;
    drawGameOverOverlay();
    Serial.println(F("[GAMEOVER] Base breached! Auto-restarting..."));
    return;
  }

  // 4. Wave progression & spawning
  uint8_t active = countActiveDrones();
  if (waveSpawned < waveTotal &&
      active < waveMaxConcurrent &&
      (now - lastSpawnMs) >= waveSpawnIntervalMs) {
    spawnDrone(now);
  } else if (waveSpawned >= waveTotal && active == 0) {
    if (!waveClearing) {
      waveClearing = true;
      waveClearMs = now;
      score += 250UL;
      if (wave == 2U && autoDemoMode && !benchmarkReported && (leadShots > 0 || noleadShots > 0)) {
        reportAbBenchmark(now);
      } else {
        setStatusMsg("WAVE CLEAR -> NEXT WAVE!", COL_GREEN, WAVE_CLEAR_MS, now);
      }
    } else if ((now - waveClearMs) >= WAVE_CLEAR_MS) {
      configureWave((uint16_t)(wave + 1), now);
      Serial.print(F("[WAVE] Cleared! Starting Wave "));
      Serial.println(wave);
      spawnDrone(now);
    }
  } else if ((long)(now - statusHoldUntil) >= 0) {
    if (mode == MODE_AUTO_LEAD) {
      setStatusMsg(lockId >= 0 ? "AUTO-LEAD: TRACKING TARGET" : "AUTO-LEAD: SCANNING...",
                   COL_CYAN, 200UL, now);
    } else if (mode == MODE_AUTO_NOLEAD) {
      setStatusMsg(lockId >= 0 ? "NO-LEAD: CHASING TARGET" : "NO-LEAD: SCANNING...",
                   COL_ORANGE, 200UL, now);
    } else {
      setStatusMsg("MANUAL: JOYSTICK AIM + FIRE", COL_YELLOW, 200UL, now);
    }
  }
}

static void updateJoystick(float dt) {
  int16_t vrx = (int16_t)analogRead(JOY_VRX_PIN);
  int16_t vry = (int16_t)analogRead(JOY_VRY_PIN);
  int16_t dx = (int16_t)(vrx - 512);
  int16_t dy = (int16_t)(512 - vry);

  if (mode == MODE_MANUAL) {
    if (abs((int)dx) > JOY_DEADZONE) {
      turretDeg = clampf(turretDeg - ((float)dx / 512.0f) * (float)slewDps * dt, 0.0f, 180.0f);
    }
    cmdDeg = turretDeg;
    int16_t degI = (int16_t)lroundf(turretDeg);
    if (abs((int)degI - (int)lastLoggedManDeg) >= 5) {
      lastLoggedManDeg = degI;
      Serial.print(F("[JOY] Manual aim = "));
      Serial.print((int)degI);
      Serial.println(F(" deg"));
    }
  } else {
    if (abs((int)dx) > JOY_DEADZONE || abs((int)dy) > JOY_DEADZONE) {
      cursorActive = true;
      cursorX += ((float)dx / 512.0f) * 85.0f * dt;
      cursorY += ((float)dy / 512.0f) * 85.0f * dt;
      if (cursorY < 12.0f) cursorY = 12.0f;
      if (cursorY > 100.0f) cursorY = 100.0f;
      float r = sqrtf(cursorX * cursorX + cursorY * cursorY);
      if (r > 100.0f) {
        float scale = 100.0f / r;
        cursorX *= scale;
        cursorY *= scale;
      }
    }
  }
}

static void renderHudDirty(unsigned long dtMs, bool linkOk);

static void handleButtons(unsigned long now) {
  if (pollButtonEdge(0, BTN_MODE_PIN, now)) {
    if (gameState == STATE_GAMEOVER) {
      resetGame(now, true);
      return;
    }
    if (gameState == STATE_PLAYING) {
      autoDemoMode = false;
      mode = (uint8_t)((mode + 1U) % 3U);
      chargeActive = false;
      if (mode == MODE_MANUAL) {
        cmdDeg = turretDeg;
        lastLoggedManDeg = (int16_t)lroundf(turretDeg);
      }
      if (mode == MODE_AUTO_LEAD) {
        setStatusMsg("MODE: AUTO-LEAD (SMART AIM)", COL_CYAN, STATUS_HOLD_MS, now);
        Serial.println(F("[MODE] -> AUTO-LEAD"));
      } else if (mode == MODE_AUTO_NOLEAD) {
        setStatusMsg("MODE: NO-LEAD (WATCH MISS)", COL_ORANGE, STATUS_HOLD_MS, now);
        Serial.println(F("[MODE] -> AUTO-NOLEAD"));
      } else {
        setStatusMsg("MANUAL: JOYSTICK AIM + FIRE", COL_YELLOW, STATUS_HOLD_MS, now);
        Serial.println(F("[MODE] -> MANUAL (use Joystick!)"));
      }
      bool linkOk = haveCmd && ((now - lastRxMs) <= LINK_TIMEOUT_MS);
      renderHudDirty(SIM_TICK_MS, linkOk);
    }
  }

  if (pollButtonEdge(1, BTN_SWARM_PIN, now)) {
    if (gameState == STATE_GAMEOVER) {
      resetGame(now, true);
      return;
    }
    if (gameState == STATE_PLAYING) {
      launchSwarm(now);
      setStatusMsg("SWARM LAUNCHED! 4 DRONES", COL_YELLOW, STATUS_HOLD_MS, now);
      Serial.println(F("[SWARM] Launched 4 drones!"));
    }
  }

  if (pollButtonEdge(2, JOY_SW_PIN, now) && gameState == STATE_PLAYING) {
    if (mode == MODE_MANUAL) {
      if (manualFireReadyMs == 0UL || (long)(now - manualFireReadyMs) >= 0) {
        manualFireReadyMs = now + MANUAL_FIRE_COOLDOWN_MS;
        Serial.println(F("[JOY] Manual FIRE!"));
        fireHonestLaser(now, turretDeg);
      }
    } else {
      if (countActiveDrones() < MAX_ACTIVE_DRONES) {
        float sx = cursorActive ? cursorX : 0.0f;
        float sy = cursorActive ? cursorY : 95.0f;
        spawnDroneAt(now, sx, sy, waveSpeedMin, waveSpeedMax);
        Serial.println(F("[JOY] Spawned custom drone!"));
      }
    }
  }
}

static void renderRadarDirty(unsigned long now) {
  bool laserActive = (laserOffMs != 0UL) && ((long)(laserOffMs - now) > 0);

  // Erase previous ray/laser (handle 3-px thick laser beam)
  if (prevRayX >= 0) {
    drawLine(RADAR_CX, RADAR_CY, prevRayX, prevRayY, COL_BG);
    if (prevRayThick) {
      int16_t odx = (abs((int)(prevRayX - RADAR_CX)) >= abs((int)(prevRayY - RADAR_CY))) ? 0 : 1;
      int16_t ody = (odx == 0) ? 1 : 0;
      drawLine((int16_t)(RADAR_CX + odx), (int16_t)(RADAR_CY + ody),
               (int16_t)(prevRayX + odx), (int16_t)(prevRayY + ody), COL_BG);
      drawLine((int16_t)(RADAR_CX - odx), (int16_t)(RADAR_CY - ody),
               (int16_t)(prevRayX - odx), (int16_t)(prevRayY - ody), COL_BG);
      prevRayThick = false;
    }
    if (!laserActive && laserOffMs != 0UL) {
      gridDirty = true;
    }
    prevRayX = -1;
    prevRayY = -1;
  }

  // Erase previous dashed lead-vector line
  if (prevVecX0 >= 0) {
    drawDashedLine(prevVecX0, prevVecY0, prevVecX1, prevVecY1, COL_BG);
    prevVecX0 = -1;
    prevVecY0 = -1;
    prevVecX1 = -1;
    prevVecY1 = -1;
  }

  // Erase previous predicted intercept crosshair (11x11)
  if (prevPredSx >= 0) {
    fillRect((int16_t)(prevPredSx - 5), (int16_t)(prevPredSy - 5), 11, 11, COL_BG);
    prevPredSx = -1;
    prevPredSy = -1;
  }

  // Erase previous joystick cursor (9x9)
  if (prevCurSx >= 0) {
    fillRect((int16_t)(prevCurSx - 4), (int16_t)(prevCurSy - 4), 9, 9, COL_BG);
    prevCurSx = -1;
    prevCurSy = -1;
  }

  // Erase previous drones & corner brackets (15x15 bounding boxes)
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    if (drones[i].prevSx >= 0) {
      fillRect((int16_t)(drones[i].prevSx - 7), (int16_t)(drones[i].prevSy - 7), 15, 15, COL_BG);
      if (!drones[i].active) {
        drones[i].prevSx = -1;
        drones[i].prevSy = -1;
      }
    }
  }

  // Erase previous double-ring explosion shockwaves
  for (uint8_t i = 0; i < MAX_EXPLOSIONS; i++) {
    Explosion &e = explosions[i];
    if (e.prevR > 0) {
      drawFullCircle(e.sx, e.sy, e.prevR, COL_BG);
      if (e.prevR >= 6) {
        drawFullCircle(e.sx, e.sy, (int16_t)(e.prevR - 3), COL_BG);
      }
      e.prevR = 0;
      gridDirty = true;
    }
  }

  // Refresh static radar arcs only when dirty or every 8th tick (huge SPI speedup)
  bool hubAlert = (hubFlashOffMs != 0UL) && ((long)(hubFlashOffMs - now) > 0);
  if (!hubAlert) hubFlashOffMs = 0UL;
  gridTickDiv++;
  if (gridTickDiv >= 8) {
    gridTickDiv = 0;
    gridDirty = true;
  }
  if (gridDirty) {
    drawRadarGrid(hubAlert);
    gridDirty = false;
  } else {
    fillRect((int16_t)(RADAR_CX - 4), (int16_t)(RADAR_CY - 4), 9, 5, hubAlert ? COL_RED : COL_CYAN);
    fillRect(RADAR_CX, (int16_t)(RADAR_CY - 2), 1, 1, COL_WHITE);
  }

  // Draw glowing 3-px laser beam (white core + red edges), charging barrel, or idle turret ray
  if (laserActive && laserEndX >= 0) {
    int16_t odx = (abs((int)(laserEndX - RADAR_CX)) >= abs((int)(laserEndY - RADAR_CY))) ? 0 : 1;
    int16_t ody = (odx == 0) ? 1 : 0;
    drawLine((int16_t)(RADAR_CX + odx), (int16_t)(RADAR_CY + ody),
             (int16_t)(laserEndX + odx), (int16_t)(laserEndY + ody), COL_RED);
    drawLine((int16_t)(RADAR_CX - odx), (int16_t)(RADAR_CY - ody),
             (int16_t)(laserEndX - odx), (int16_t)(laserEndY - ody), COL_RED);
    drawLine(RADAR_CX, RADAR_CY, laserEndX, laserEndY, COL_WHITE);
    prevRayX = laserEndX;
    prevRayY = laserEndY;
    prevRayThick = true;
  } else if (chargeActive) {
    laserOffMs = 0UL;
    float rad = chargeDeg * DEG2RAD_F;
    int16_t rx = (int16_t)(RADAR_CX + (int16_t)lroundf(cosf(rad) * (float)RAY_IDLE_R));
    int16_t ry = (int16_t)(RADAR_CY - (int16_t)lroundf(sinf(rad) * (float)RAY_IDLE_R));
    drawLine(RADAR_CX, RADAR_CY, rx, ry, COL_YELLOW);
    prevRayX = rx;
    prevRayY = ry;
    prevRayThick = false;
  } else {
    laserOffMs = 0UL;
    float rad = turretDeg * DEG2RAD_F;
    int16_t rx = (int16_t)(RADAR_CX + (int16_t)lroundf(cosf(rad) * (float)RAY_IDLE_R));
    int16_t ry = (int16_t)(RADAR_CY - (int16_t)lroundf(sinf(rad) * (float)RAY_IDLE_R));
    drawLine(RADAR_CX, RADAR_CY, rx, ry, COL_CYAN);
    prevRayX = rx;
    prevRayY = ry;
    prevRayThick = false;
  }

  // Draw predicted intercept crosshair [+] (9x9) & dashed green lead vector when locked in AUTO modes
  if (lockId >= 0 && mode != MODE_MANUAL) {
    int16_t psx = (int16_t)(RADAR_CX + predX);
    int16_t psy = (int16_t)(RADAR_CY - predY);
    if (psx >= 5 && psx < TFT_W - 5 && psy >= 45 && psy < 219) {
      for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
        if (drones[i].active && drones[i].id == lockId) {
          int16_t lsx = (int16_t)(RADAR_CX + (int16_t)lroundf(drones[i].x));
          int16_t lsy = (int16_t)(RADAR_CY - (int16_t)lroundf(drones[i].y));
          if (abs((int)(psx - lsx)) + abs((int)(psy - lsy)) >= 6) {
            drawDashedLine(lsx, lsy, psx, psy, COL_GREEN);
            prevVecX0 = lsx;
            prevVecY0 = lsy;
            prevVecX1 = psx;
            prevVecY1 = psy;
          }
          break;
        }
      }
      drawHLine((int16_t)(psx - 4), psy, 9, COL_GREEN);
      drawVLine(psx, (int16_t)(psy - 4), 9, COL_GREEN);
      prevPredSx = psx;
      prevPredSy = psy;
    }
  }

  // Draw joystick spawn cursor (7x7 cyan +) in AUTO modes when active
  if (cursorActive && mode != MODE_MANUAL) {
    int16_t csx = (int16_t)(RADAR_CX + (int16_t)lroundf(cursorX));
    int16_t csy = (int16_t)(RADAR_CY - (int16_t)lroundf(cursorY));
    if (csx >= 4 && csx < TFT_W - 4 && csy >= 44 && csy < 220) {
      drawHLine((int16_t)(csx - 3), csy, 7, COL_CYAN);
      drawVLine(csx, (int16_t)(csy - 3), 7, COL_CYAN);
      prevCurSx = csx;
      prevCurSy = csy;
    }
  }

  // Draw hot-core drones (7x7 red + 3x3 orange core) & tactical yellow corner lock brackets
  for (uint8_t i = 0; i < MAX_ACTIVE_DRONES; i++) {
    Drone &d = drones[i];
    if (!d.active) continue;
    int16_t sx = (int16_t)(RADAR_CX + (int16_t)lroundf(d.x));
    int16_t sy = (int16_t)(RADAR_CY - (int16_t)lroundf(d.y));
    fillRect((int16_t)(sx - 3), (int16_t)(sy - 3), 7, 7, COL_RED);
    fillRect((int16_t)(sx - 1), (int16_t)(sy - 1), 3, 3, COL_ORANGE);
    if (d.id == lockId) {
      drawCornerBrackets(sx, sy, 7, 4, COL_YELLOW);
    }
    d.prevSx = sx;
    d.prevSy = sy;
  }

  // Draw expanding double-ring shockwave explosions
  for (uint8_t i = 0; i < MAX_EXPLOSIONS; i++) {
    Explosion &e = explosions[i];
    if (!e.active) continue;
    unsigned long age = now - e.startMs;
    if (age >= EXPLOSION_VIS_MS) {
      e.active = false;
      e.prevR = 0;
      gridDirty = true;
    } else {
      int16_t r = (int16_t)(4 + (age * 6UL) / EXPLOSION_VIS_MS);
      drawFullCircle(e.sx, e.sy, r, COL_ORANGE);
      if (r >= 6) {
        drawFullCircle(e.sx, e.sy, (int16_t)(r - 3), COL_YELLOW);
      }
      e.prevR = r;
    }
  }
}

static void drawCachedText(int16_t x, int16_t y, const char *str, char *cache,
                           size_t cacheLen, uint16_t fg, uint16_t bg) {
  if (strcmp(str, cache) != 0) {
    drawText(x, y, str, fg, bg, 1);
    snprintf(cache, cacheLen, "%s", str);
  }
}

static void renderHudDirty(unsigned long dtMs, bool linkOk) {
  char buf[42];

  const char *badge = (mode == MODE_AUTO_LEAD) ? "[LEAD]" :
                      (mode == MODE_AUTO_NOLEAD) ? "[NOL] " : "[MAN] ";
  uint16_t badgeCol = (mode == MODE_AUTO_LEAD) ? COL_CYAN :
                      (mode == MODE_AUTO_NOLEAD) ? COL_ORANGE : COL_YELLOW;
  drawCachedText(86, 9, badge, cacheHdrBadge, sizeof(cacheHdrBadge), badgeCol, COL_PANEL);

  snprintf(buf, sizeof(buf), "W:%02u", (unsigned)wave);
  drawCachedText(132, 9, buf, cacheHdrWave, sizeof(cacheHdrWave), COL_WHITE, COL_PANEL);

  snprintf(buf, sizeof(buf), "HP:%d", (int)baseHp);
  drawCachedText(166, 9, buf, cacheHdrHp, sizeof(cacheHdrHp),
                 (baseHp <= 2) ? COL_RED : COL_GREEN, COL_PANEL);

  drawCachedText(200, 9, linkOk ? "L:OK" : "L:WT", cacheHdrLink, sizeof(cacheHdrLink),
                 linkOk ? COL_GREEN : COL_YELLOW, COL_PANEL);

  // Plain-English live status banner
  drawCachedText(6, 29, statusText, cacheStatus, sizeof(cacheStatus),
                 statusColor, COL_BG);

  uint16_t acc = (shots > 0) ? (uint16_t)(((uint32_t)hits * 100UL) / shots) : 0;
  uint8_t active = countActiveDrones();
  uint16_t effSlew = effectiveSlewDps();
  unsigned long now = millis();

  // Row 0 (y=229): Score / Accuracy / Shots / Hits
  snprintf(buf, sizeof(buf), "SCR:%05lu ACC:%3u%% SH:%03u HIT:%03u",
           (unsigned long)(score % 100000UL), (unsigned)acc,
           (unsigned)shots, (unsigned)hits);
  drawCachedText(6, 229, buf, cacheRow[0], sizeof(cacheRow[0]), COL_WHITE, COL_PANEL);

  // Row 1 (y=242): Turret / Command / Slew / Active drones
  snprintf(buf, sizeof(buf), "ANG:%03d CMD:%03d SLW:%03u DRN:%u/4",
           (int)lroundf(turretDeg), (int)lroundf(cmdDeg),
           (unsigned)effSlew, (unsigned)active);
  drawCachedText(6, 242, buf, cacheRow[1], sizeof(cacheRow[1]), COL_CYAN, COL_PANEL);

  // Row 2 (y=255): Link / CRC / DT / Demo badge
  snprintf(buf, sizeof(buf), "LINK:%-4s CRC:%03u DT:%04lums %s",
           linkOk ? "OK" : "WAIT", (unsigned)crcErr, (unsigned long)dtMs,
           autoDemoMode ? "DEMO" : "USER");
  drawCachedText(6, 255, buf, cacheRow[2], sizeof(cacheRow[2]),
                 (crcErr == 0) ? COL_GREEN : COL_RED, COL_PANEL);

  // Row 3 (y=270): 5 Segmented HP blocks + Laser Charge / Status Gauge
  if (cacheHpDrawn != baseHp) {
    uint16_t hpCol = (baseHp <= 1) ? COL_RED : (baseHp <= 3) ? COL_YELLOW : COL_GREEN;
    for (uint8_t i = 0; i < BASE_HP_INIT; i++) {
      int16_t bx = (int16_t)(24 + (int16_t)i * 16);
      if (i < baseHp) {
        fillRect(bx, 270, 13, 9, hpCol);
      } else {
        fillRect(bx, 270, 13, 9, COL_BG);
        drawRectOutline(bx, 270, 13, 9, COL_GRAY);
      }
    }
    cacheHpDrawn = baseHp;
  }

  bool laserActive = (laserOffMs != 0UL) && ((long)(laserOffMs - now) > 0);
  int16_t chgState = 0;
  if (laserActive) {
    chgState = 10;  // Full red firing bar
  } else if (chargeActive) {
    long rem = (long)(chargeFireMs - now);
    if (rem < 0) rem = 0;
    long elapsed = (long)LASER_CHARGE_MS - rem;
    if (elapsed < 0) elapsed = 0;
    chgState = (int16_t)(1 + (elapsed * 7L) / (long)LASER_CHARGE_MS);  // 1..8 yellow steps
    if (chgState > 8) chgState = 8;
  } else if (lockId >= 0) {
    chgState = -1;  // Locked & ready tick (green)
  }

  if (cacheChargeState != chgState) {
    fillRect(145, 271, 86, 7, COL_BG);
    if (chgState == 10) {
      fillRect(145, 271, 86, 7, COL_RED);
    } else if (chgState >= 1) {
      int16_t w = (int16_t)((chgState * 86) / 8);
      fillRect(145, 271, w, 7, COL_YELLOW);
    } else if (chgState == -1) {
      fillRect(145, 271, 22, 7, COL_GREEN);
    }
    cacheChargeState = chgState;
  }

  // Row 4 (y=286): Live A/B Accuracy Bars (LEAD vs NO-LEAD)
  int16_t ldPct = (leadShots > 0) ? (int16_t)(((uint32_t)leadHits * 100UL) / leadShots) : -1;
  int16_t nlPct = (noleadShots > 0) ? (int16_t)(((uint32_t)noleadHits * 100UL) / noleadShots) : -1;

  if (cacheLeadPct != ldPct) {
    fillRect(23, 287, 56, 6, COL_BG);
    if (ldPct > 0) {
      fillRect(23, 287, (int16_t)((ldPct * 56) / 100), 6, COL_GREEN);
    }
    cacheLeadPct = ldPct;
  }
  if (ldPct >= 0) {
    snprintf(buf, sizeof(buf), "%3d%%", (int)ldPct);
  } else {
    snprintf(buf, sizeof(buf), " --%%");
  }
  drawCachedText(84, 287, buf, cacheLeadTxt, sizeof(cacheLeadTxt), COL_GREEN, COL_PANEL);

  if (cacheNoleadPct != nlPct) {
    fillRect(139, 287, 56, 6, COL_BG);
    if (nlPct > 0) {
      fillRect(139, 287, (int16_t)((nlPct * 56) / 100), 6, COL_ORANGE);
    }
    cacheNoleadPct = nlPct;
  }
  if (nlPct >= 0) {
    snprintf(buf, sizeof(buf), "%3d%%", (int)nlPct);
  } else {
    snprintf(buf, sizeof(buf), " --%%");
  }
  drawCachedText(200, 287, buf, cacheNoleadTxt, sizeof(cacheNoleadTxt), COL_ORANGE, COL_PANEL);

  // Row 5 (y=303): Lock ID / TX / RX / Mode
  const char *modeShort = (mode == MODE_AUTO_LEAD) ? "LEAD" :
                          (mode == MODE_AUTO_NOLEAD) ? "NOLD" : "MAN ";
  char lockTok[4];
  if (lockId >= 0) {
    snprintf(lockTok, sizeof(lockTok), "%02d", (int)lockId);
  } else {
    snprintf(lockTok, sizeof(lockTok), "--");
  }
  snprintf(buf, sizeof(buf), "LOCK:%s  TX:%05u  RX:%05u  %s",
           lockTok, (unsigned)txCount, (unsigned)rxCount, modeShort);
  drawCachedText(6, 303, buf, cacheRow[3], sizeof(cacheRow[3]), COL_YELLOW, COL_PANEL);
}

// -------------------- Setup & Main Loop --------------------
void setup() {
  Serial.begin(UART_BAUD);
  Serial1.begin(UART_BAUD);

  pinMode(JOY_SW_PIN, INPUT_PULLUP);
  pinMode(BTN_MODE_PIN, INPUT_PULLUP);
  pinMode(BTN_SWARM_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  uint16_t initPot = (uint16_t)analogRead(POT_SLEW_PIN);
  for (uint8_t i = 0; i < 4; i++) {
    potSamples[i] = initPot;
  }
  slewDps = updatePotSlew(initPot);

  tftInit();
  drawMainStaticUI();
  resetGame(millis(), false);
  renderRadarDirty(millis());
  renderHudDirty(SIM_TICK_MS, false);
}

void loop() {
  unsigned long now = millis();
  pollUnoUart();
  handleButtons(now);

  if (gameState == STATE_PLAYING && (now - lastJoyMs) >= JOY_POLL_MS) {
    float joyDt = clampf((float)(now - lastJoyMs) * 0.001f, 0.01f, 0.50f);
    lastJoyMs = now;
    updateJoystick(joyDt);
  }

  if ((now - lastTickMs) < SIM_TICK_MS) {
    return;
  }

  unsigned long dtMs = now - lastTickMs;
  lastTickMs = now;
  float dt = clampf((float)dtMs * 0.001f, 0.02f, 1.00f);

  slewDps = updatePotSlew((uint16_t)analogRead(POT_SLEW_PIN));
  if (lastLoggedSlew < 0 || abs((int)slewDps - (int)lastLoggedSlew) >= 5) {
    lastLoggedSlew = (int16_t)slewDps;
    Serial.print(F("[POT] Turret speed = "));
    Serial.print(slewDps);
    Serial.println(F(" deg/s"));
  }
  bool linkOk = haveCmd && ((now - lastRxMs) <= LINK_TIMEOUT_MS);

  if (gameState == STATE_GAMEOVER) {
    sendTelemetryFrame(now);
    unsigned long elapsed = now - stateEnterMs;
    if (elapsed >= GAMEOVER_RESTART_MS) {
      resetGame(now, true);
      return;
    }
    uint8_t remainS = (uint8_t)(((GAMEOVER_RESTART_MS - elapsed) + 999UL) / 1000UL);
    char cdBuf[24];
    snprintf(cdBuf, sizeof(cdBuf), "RESTART IN %us...", (unsigned)remainS);
    drawCachedText(62, 180, cdBuf, cacheOverCd, sizeof(cacheOverCd), COL_YELLOW, COL_BG);
    return;
  }

  // STATE_PLAYING
  stepSimulation(now, dt);
  if (gameState != STATE_PLAYING) {
    return;
  }

  sendTelemetryFrame(now);
  renderRadarDirty(now);
  renderHudDirty(dtMs, linkOk);
}
