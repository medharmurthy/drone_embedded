#define HELIOS_HOST_TEST 1
#define ENABLE_BUZZER 1

// Pre-include all standard and mock headers outside namespaces so that
// #include directives inside the .ino sketches become guarded no-ops.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Arduino.h"
#include "SPI.h"
#include "Servo.h"
#include "Wire.h"
#include "avr/pgmspace.h"

#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

namespace uno_fw {
#include "../../firmware/helios_uno/helios_uno.ino"
}

namespace mega_fw {
#include "../../firmware/helios_mega/helios_mega.ino"
}

// -------------------- Test Helpers --------------------
static std::string readFileText(const std::string &path) {
  std::ifstream ifs(path);
  assert(ifs.is_open() && "Failed to open source file for static check");
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return oss.str();
}

static std::string stripCommentsAndStrings(const std::string &src) {
  std::string out;
  out.reserve(src.size());
  size_t i = 0;
  while (i < src.size()) {
    if (i + 1 < src.size() && src[i] == '/' && src[i + 1] == '/') {
      while (i < src.size() && src[i] != '\n') i++;
    } else if (i + 1 < src.size() && src[i] == '/' && src[i + 1] == '*') {
      i += 2;
      while (i + 1 < src.size() && !(src[i] == '*' && src[i + 1] == '/')) i++;
      i += 2;
    } else if (src[i] == '"') {
      i++;
      while (i < src.size() && src[i] != '"') {
        if (src[i] == '\\') i++;
        i++;
      }
      i++;
    } else {
      out.push_back(src[i++]);
    }
  }
  return out;
}

static std::string buildFrame(const std::string &payload) {
  uint8_t crc = uno_fw::crc8Compute(payload.c_str(), payload.size());
  char buf[128];
  snprintf(buf, sizeof(buf), "$%s*%02X\n", payload.c_str(), (unsigned)crc);
  return std::string(buf);
}

static bool validateFrameCrc(const std::string &rawFrame) {
  if (rawFrame.size() < 5 || rawFrame.front() != '$') return false;
  std::string line = rawFrame.substr(1);
  while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
    line.pop_back();
  }
  size_t star = line.find('*');
  if (star == std::string::npos || star + 3 != line.size()) return false;
  uint8_t expected = 0;
  if (!uno_fw::parseHexByte(line.c_str() + star + 1, &expected)) return false;
  uint8_t actual = uno_fw::crc8Compute(line.c_str(), star);
  return actual == expected;
}

static std::vector<std::string> splitLines(const std::string &s) {
  std::vector<std::string> lines;
  std::istringstream iss(s);
  std::string line;
  while (std::getline(iss, line)) {
    if (!line.empty()) lines.push_back(line);
  }
  return lines;
}

static void resetWorld() {
  helios_mock::g_millis = 0;
  helios_mock::resetPins();
  Serial.reset();
  Serial1.reset();
  Wire.resetStats();
  uno_fw::turretServo.reset();
  uno_fw::crcErr = 0;
  uno_fw::rxCount = 0;
  uno_fw::rxLen = 0;
  uno_fw::rxActive = false;
  uno_fw::havePacket = false;
  uno_fw::failsafeActive = false;
  uno_fw::lastRxMs = 0;
  uno_fw::laserOffMs = 0;
  uno_fw::lastOledMs = 0;
  uno_fw::oledPageIdx = 0;
  uno_fw::oledDirty = false;
  for (int i = 0; i < 8; i++) {
    uno_fw::oledRowValid[i] = false;
    uno_fw::oledRowHash[i] = 0;
  }
  uno_fw::resetTracker();

  mega_fw::crcErr = 0;
  mega_fw::rxCount = 0;
  mega_fw::txCount = 0;
  mega_fw::rxLen = 0;
  mega_fw::rxActive = false;
  mega_fw::haveCmd = false;
  mega_fw::lastRxMs = 0;
  mega_fw::chargeActive = false;
  mega_fw::chargeFireMs = 0;
  mega_fw::chargeDeg = 90.0f;
  mega_fw::turretDeg = 90.0f;
  mega_fw::cmdDeg = 90.0f;
  mega_fw::slewDps = 90;
  mega_fw::autoDemoMode = true;
  mega_fw::mode = MODE_AUTO_LEAD;
  mega_fw::leadShots = 0;
  mega_fw::leadHits = 0;
  mega_fw::noleadShots = 0;
  mega_fw::noleadHits = 0;
  mega_fw::benchmarkReported = false;
  mega_fw::radarNoiseEnabled = false;
  mega_fw::cursorActive = false;
  mega_fw::cursorX = 0.0f;
  mega_fw::cursorY = 75.0f;
  mega_fw::manualFireReadyMs = 0UL;
  mega_fw::gridDirty = false;
  mega_fw::gridTickDiv = 0;
  mega_fw::prevCurSx = -1;
  mega_fw::prevCurSy = -1;
  for (int i = 0; i < 3; i++) {
    mega_fw::btnStable[i] = true;
    mega_fw::btnLastRaw[i] = true;
    mega_fw::btnChangeMs[i] = 0UL;
  }
  for (int i = 0; i < 4; i++) {
    mega_fw::potSamples[i] = 512;
  }
  mega_fw::potIdx = 0;
  helios_mock::g_analogState[A0] = 512;
  helios_mock::g_analogState[A1] = 512;
  helios_mock::g_analogState[A2] = 512;
  helios_mock::g_pinState[BTN_MODE_PIN] = HIGH;
  helios_mock::g_pinState[BTN_SWARM_PIN] = HIGH;
  helios_mock::g_pinState[JOY_SW_PIN] = HIGH;
}

// -------------------- 1. Static Source Audit --------------------
static void testStaticSourceAudit() {
  std::string unoClean = stripCommentsAndStrings(readFileText("firmware/helios_uno/helios_uno.ino"));
  std::string megaClean = stripCommentsAndStrings(readFileText("firmware/helios_mega/helios_mega.ino"));

  for (const char *pat : {"\\bString\\b", "\\bmalloc\\s*\\(", "\\bcalloc\\s*\\(", "\\brealloc\\s*\\(", "\\bnew\\s+"}) {
    std::regex re(pat);
    assert(!std::regex_search(unoClean, re) && "Forbidden dynamic/String token in helios_uno.ino");
  }
  assert(!std::regex_search(megaClean, std::regex("\\bString\\b")) && "Forbidden String in helios_mega.ino");
  std::cout << "[PASS] 1. Static audit: zero String/heap on Uno, zero String on Mega\n";
}

// -------------------- 2. All 10 CRC-8/ATM Test Vectors --------------------
static void testCrc8Vectors() {
  struct Vec {
    const char *name;
    const char *payload;
    uint8_t expected;
    const char *expectedFrame;
  };
  const Vec vectors[] = {
    {"Smoke CMD",        "S,1,30",                                                       0x31, "$S,1,30*31\n"},
    {"Smoke ACK",        "A,7,115",                                                      0xFE, "$A,7,115*FE\n"},
    {"Smoke ACK clamp",  "A,8,180",                                                      0x68, "$A,8,180*68\n"},
    {"Full $T (0)",      "T,1250,900,90,0,0",                                            0xCF, "$T,1250,900,90,0,0*CF\n"},
    {"Full $T (1)",      "T,1350,850,90,0,1,3,-42,68",                                   0x4C, "$T,1350,850,90,0,1,3,-42,68*4C\n"},
    {"Full $T (2)",      "T,1450,925,75,0,2,1,-80,62,2,45,74",                           0x47, "$T,1450,925,75,0,2,1,-80,62,2,45,74*47\n"},
    {"Full $T (4 max)",  "T,65535,1800,180,2,4,10,-105,99,11,105,98,12,-99,100,13,99,101", 0x4E, "$T,65535,1800,180,2,4,10,-105,99,11,105,98,12,-99,100,13,99,101*4E\n"},
    {"Full $C (idle)",   "C,900,0,90,-1,0",                                              0x75, "$C,900,0,90,-1,0*75\n"},
    {"Full $C (lead)",   "C,1185,-38,61,3,1",                                            0x1B, "$C,1185,-38,61,3,1*1B\n"},
    {"Full $C (manual)", "C,450,74,74,-1,1",                                             0xD0, "$C,450,74,74,-1,1*D0\n"},
  };

  for (const auto &v : vectors) {
    uint8_t unoCrc = uno_fw::crc8Compute(v.payload, strlen(v.payload));
    uint8_t megaCrc = mega_fw::crc8Compute(v.payload, strlen(v.payload));
    assert(unoCrc == v.expected);
    assert(megaCrc == v.expected);
    std::string built = buildFrame(v.payload);
    assert(built == v.expectedFrame);
    assert(validateFrameCrc(built));
  }

  // Feed valid $T vectors into Uno parser and confirm exact rxCount and 0 errors
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();
  Serial.pushRx("$T,1250,900,90,0,0*CF\n");
  Serial.pushRx("$T,1350,850,90,0,1,3,-42,68*4C\n");
  Serial.pushRx("$T,1450,925,75,0,2,1,-80,62,2,45,74*47\n");
  Serial.pushRx("$T,65535,1800,180,2,4,10,-105,99,11,105,98,12,-99,100,13,99,101*4E\n");
  uno_fw::pollMegaUart();
  assert(uno_fw::crcErr == 0);
  assert(uno_fw::rxCount == 4);

  // Confirm every byte emitted by Uno is a valid $C,...*HH frame (zero stray debug logs!)
  auto outLines = splitLines(Serial.drainTx());
  assert(outLines.size() == 4);
  for (const auto &ln : outLines) {
    assert(ln.rfind("$C,", 0) == 0);
    assert(validateFrameCrc(ln));
  }

  // Feed valid $C vectors into Mega parser
  Serial1.pushRx("$C,900,0,90,-1,0*75\n");
  Serial1.pushRx("$C,1185,-38,61,3,1*1B\n");
  Serial1.pushRx("$C,450,74,74,-1,1*D0\n");
  mega_fw::pollUnoUart();
  assert(mega_fw::crcErr == 0);
  assert(mega_fw::rxCount == 3);

  std::cout << "[PASS] 2. All 10 CRC-8/ATM vectors & zero stray Uno Serial output\n";
}

// -------------------- 3. Corrupt Frames, Overflow & Resync --------------------
static void testParserResilience() {
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();

  // Bad CRC
  Serial.pushRx("$T,1250,900,90,0,0*FF\n");
  // Missing '*'
  Serial.pushRx("$T,1250,900,90,0,0\n");
  // Truncated hex
  Serial.pushRx("$T,1250,900,90,0,0*C\n");
  // Bad hex char
  Serial.pushRx("$T,1250,900,90,0,0*ZZ\n");
  // Trailing comma for n=0
  Serial.pushRx(buildFrame("T,1250,900,90,0,0,"));
  // Mismatched drone count (says 2, supplies 1)
  Serial.pushRx(buildFrame("T,1250,900,90,0,2,1,10,50"));
  // 100-byte overflow burst without newline
  Serial.pushRx("$" + std::string(100, 'X') + "\n");
  // Immediate valid frame after garbage (tests '$' resync)
  Serial.pushRx("GARBAGE$T,1250,900,90,0,0*CF\n");

  uno_fw::pollMegaUart();
  assert(uno_fw::rxCount == 1);
  assert(uno_fw::crcErr == 7);

  auto outLines = splitLines(Serial.drainTx());
  assert(outLines.size() == 1);
  assert(validateFrameCrc(outLines[0]));

  std::cout << "[PASS] 3. Corrupt/truncated/overflow frames dropped & resynced\n";
}

// -------------------- 4. Wire Burst, Servo Bounds & OLED Rows --------------------
static void testHardwareConstraints() {
  resetWorld();
  uno_fw::setup();

  assert(uno_fw::turretServo.attached);
  assert(uno_fw::turretServo.attachedPin == 9);
  assert(uno_fw::turretServo.minUs == 1000);
  assert(uno_fw::turretServo.maxUs == 2000);
  assert(Wire.clockHz == 400000UL);
  assert(Wire.maxBurstLen <= 19);

  // Check every OLED row length <= 21 chars under worst-case values
  uno_fw::crcErr = 9999;
  uno_fw::lastLockId = 99;
  uno_fw::lastLockFrames = 255;
  uno_fw::lastTurretDeg = 180.0f;
  uno_fw::lastCmdDeg = 180.0f;
  uno_fw::lastLeadDeg = -180;
  for (uint8_t m = 0; m < 3; m++) {
    uno_fw::lastMode = m;
    for (uint8_t p = 0; p < 8; p++) {
      char buf[32];
      uno_fw::formatOledRow(p, false, true, buf, sizeof(buf));
      assert(strlen(buf) <= 21);
      uno_fw::oledPrintRow(p, buf);
    }
  }
  uno_fw::failsafeActive = true;
  for (uint8_t p = 0; p < 8; p++) {
    char buf[32];
    uno_fw::formatOledRow(p, false, false, buf, sizeof(buf));
    assert(strlen(buf) <= 21);
  }
  uno_fw::failsafeActive = false;
  assert(Wire.maxBurstLen <= 19);

  // Verify OLED hash cache skips unchanged row with zero Wire traffic
  size_t txBefore = Wire.txCount;
  bool wroteFirst = uno_fw::refreshOledPage(0, false, false);
  (void)wroteFirst;
  size_t txAfterFirst = Wire.txCount;
  bool wroteSecond = uno_fw::refreshOledPage(0, false, false);
  assert(!wroteSecond && Wire.txCount == txAfterFirst && "Unchanged OLED row must skip Wire TX");
  // Force one write to confirm it does write when invalidated
  uno_fw::oledRowValid[0] = false;
  bool wroteThird = uno_fw::refreshOledPage(0, false, false);
  assert(wroteThird && Wire.txCount > txBefore);

  // Verify FONT5X7 mapping covers printable ASCII and clamps safely
  assert(uno_fw::mapGlyphIndex(' ') == 0);
  assert(uno_fw::mapGlyphIndex('_') == 63);
  assert(uno_fw::mapGlyphIndex('a') == uno_fw::mapGlyphIndex('A'));
  assert(uno_fw::mapGlyphIndex('~') == 0);

  std::cout << "[PASS] 4. Servo(9,1000,2000), Wire burst=" << Wire.maxBurstLen
            << "B (<=19), all OLED rows <=21 chars, FONT5X7 safe\n";
}

// -------------------- 5. Wrap-Safe dt & Alpha-Beta Convergence --------------------
static void testTrackerAndWrapDt() {
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();

  // Drone starts at (-80, 60) moving (+15, -5) units/s, crossing uint16_t wrap 65500 -> 65
  const uint16_t ts[] = {65500, 65, 166, 267, 368};
  float x = -80.0f, y = 60.0f;
  for (int i = 0; i < 5; i++) {
    if (i > 0) {
      uint16_t dtMs = (uint16_t)(ts[i] - ts[i - 1]);
      if (i == 1) assert(dtMs == 101);  // 65500 -> 65 == 0.101 s wrap-safe
      float dt = dtMs * 0.001f;
      x += 15.0f * dt;
      y += -5.0f * dt;
    }
    char p[64];
    snprintf(p, sizeof(p), "T,%u,900,90,0,1,7,%d,%d",
             (unsigned)ts[i], (int)lroundf(x), (int)lroundf(y));
    Serial.pushRx(buildFrame(p));
    uno_fw::pollMegaUart();
  }

  assert(uno_fw::lastLockId == 7);
  const uno_fw::TrackSlot *slot = nullptr;
  for (int i = 0; i < MAX_TRACK_SLOTS; i++) {
    if (uno_fw::tracks[i].active && uno_fw::tracks[i].id == 7) {
      slot = &uno_fw::tracks[i];
    }
  }
  assert(slot != nullptr);
  float vxErr = std::fabs(slot->vx - 15.0f) / 15.0f;
  float vyErr = std::fabs(slot->vy - (-5.0f)) / 5.0f;
  assert(vxErr < 0.15f);
  assert(vyErr < 0.15f);

  std::cout << "[PASS] 5. Wrap-safe uint16 dt (65500->65=101ms) & Alpha-Beta convergence (vxErr="
            << (vxErr * 100.0f) << "%, vyErr=" << (vyErr * 100.0f) << "%)\n";
}

// -------------------- 6. Threat Prioritization & Hysteresis --------------------
static void testThreatPriorityAndHysteresis() {
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();

  // Drone 1 approaching at r=60 (x=0,y=60,vy=-15); Drone 2 retreating at r=60 (x=0,y=60 -> moved out)
  // Place symmetrically in angle around turret=90 deg so slew cost is equal!
  // Drone 1: (-42, 42) moving inward toward origin (+10, -10) -> closing
  // Drone 2: (+42, 42) moving outward away from origin (+10, +10) -> retreating
  const uint16_t t0 = 1000, t1 = 1200, t2 = 1400;
  Serial.pushRx(buildFrame("T," + std::to_string(t0) + ",900,90,0,2,1,-42,42,2,42,42"));
  uno_fw::pollMegaUart();
  Serial.pushRx(buildFrame("T," + std::to_string(t1) + ",900,90,0,2,1,-40,40,2,44,44"));
  uno_fw::pollMegaUart();
  Serial.pushRx(buildFrame("T," + std::to_string(t2) + ",900,90,0,2,1,-38,38,2,46,46"));
  uno_fw::pollMegaUart();
  assert(uno_fw::lastLockId == 1 && "Approaching drone must outrank retreating drone at equal range");

  // Hysteresis test: two near-identical approaching drones, locked on ID 10; ID 11 slightly closer shouldn't steal lock
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();
  // Establish lock on ID 10 alone
  Serial.pushRx(buildFrame("T,1000,900,90,0,1,10,-2,70"));
  Serial.pushRx(buildFrame("T,1200,900,90,0,1,10,-2,67"));
  uno_fw::pollMegaUart();
  assert(uno_fw::lastLockId == 10);
  // Introduce ID 11 slightly closer by 2 units (tiny TTI difference < 0.50 lock bonus)
  Serial.pushRx(buildFrame("T,1400,900,90,0,2,10,-2,64,11,2,62"));
  uno_fw::pollMegaUart();
  Serial.pushRx(buildFrame("T,1600,900,90,0,2,10,-2,61,11,2,59"));
  uno_fw::pollMegaUart();
  assert(uno_fw::lastLockId == 10 && "Hysteresis bonus must prevent thrashing on near-tie");

  std::cout << "[PASS] 6. Threat priority (approaching > retreating) & lock hysteresis\n";
}

// -------------------- 7. Closed-Loop Lead-Angle A/B Proof --------------------
struct AbResult {
  int shots = 0;
  int hits = 0;
  float minPerp = 999.0f;
};

static AbResult runCrossingDroneTrial(uint8_t mode) {
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();

  const float slewDps = 40.0f;
  float turretDeg = 150.0f;  // Realistic pursuit behind spec-speed crossing drone
  float dx = -45.0f, dy = 52.0f;
  const float vx = 22.0f, vy = 0.0f;
  bool chargeActive = false;
  unsigned long chargeFireMs = 0;
  float chargeDeg = turretDeg;
  AbResult res;

  for (int tick = 0; tick < 45; tick++) {
    unsigned long now = (unsigned long)(1000 + tick * 150);
    helios_mock::g_millis = now;

    if (tick > 0) {
      dx += vx * 0.15f;
      dy += vy * 0.15f;
    }

    // Honest ray-cast check after the 450 ms capacitor charge latency
    if (chargeActive && (long)(now - chargeFireMs) >= 0) {
      chargeActive = false;
      res.shots++;
      float rad = chargeDeg * 0.0174532925f;
      float ux = cosf(rad), uy = sinf(rad);
      float proj = dx * ux + dy * uy;
      float perp = std::fabs(dx * uy - dy * ux);
      if (perp < res.minPerp) res.minPerp = perp;
      if (proj >= 0.0f && proj <= 105.0f && perp <= HIT_RADIUS) {
        res.hits++;
        break;
      }
    }

    if (dx > 60.0f || dy < 2.0f) break;

    char tPayload[64];
    snprintf(tPayload, sizeof(tPayload), "T,%u,%d,%d,%u,1,5,%d,%d",
             (unsigned)(now & 0xFFFFUL),
             (int)lroundf(turretDeg * 10.0f),
             (int)lroundf(slewDps),
             (unsigned)mode,
             (int)lroundf(dx),
             (int)lroundf(dy));
    Serial.pushRx(buildFrame(tPayload));
    uno_fw::pollMegaUart();

    std::string reply = Serial.drainTx();
    assert(validateFrameCrc(reply));

    // Parse $C,<cmdX10>,<px>,<py>,<lock>,<fire>*HH
    int cmdX10 = 0, px = 0, py = 0, lid = -1, fire = 0;
    int parsed = sscanf(reply.c_str(), "$C,%d,%d,%d,%d,%d*", &cmdX10, &px, &py, &lid, &fire);
    assert(parsed == 5);
    float cmdDeg = cmdX10 * 0.1f;

    // Step Mega plant turret slew
    float maxStep = slewDps * 0.15f;
    float diff = cmdDeg - turretDeg;
    if (diff > maxStep) diff = maxStep;
    if (diff < -maxStep) diff = -maxStep;
    turretDeg += diff;

    // Latch 450 ms capacitor charge using actual slewed angle
    if (fire == 1 && !chargeActive) {
      chargeActive = true;
      chargeFireMs = now + 450UL;
      chargeDeg = turretDeg;
    }
  }
  return res;
}

static void testLeadAngleABProof() {
  AbResult lead = runCrossingDroneTrial(MODE_AUTO_LEAD);
  AbResult nolead = runCrossingDroneTrial(MODE_AUTO_NOLEAD);

  std::cerr << "       AUTO-LEAD   -> hits=" << lead.hits << "/" << lead.shots
            << " minPerp=" << lead.minPerp << " (HIT_RADIUS=7.0)\n";
  std::cerr << "       AUTO-NOLEAD -> hits=" << nolead.hits << "/" << nolead.shots
            << " minPerp=" << nolead.minPerp << " (HIT_RADIUS=7.0)\n";

  assert(lead.hits == 1 && lead.shots == 1 && "AUTO-LEAD must hit the fast crossing drone on first shot");
  assert(nolead.shots >= 3 && nolead.hits == 0 && "AUTO-NOLEAD must lag behind and miss across crossing pass");

  std::cout << "[PASS] 7. Closed-loop Lead-Angle A/B proof verified\n";
}

// -------------------- 8. End-to-End Mega <-> Uno 300-Tick Soak Test --------------------
static void testEndToEndSoak() {
  resetWorld();
  uno_fw::setup();
  mega_fw::setup();
  Serial.drainTx();
  Serial1.drainTx();

  // Instant pure-black boot: NO splash screen!
  assert(mega_fw::gameState == STATE_PLAYING);
  assert(mega_fw::wave == 1 && mega_fw::mode == MODE_AUTO_LEAD && mega_fw::autoDemoMode);

  bool sawWave2NoLead = false;
  bool sawKill = false;
  bool sawGameOver = false;
  bool sawRestart = false;

  for (int tick = 1; tick <= 300; tick++) {
    helios_mock::g_millis = (unsigned long)(tick * 150);
    // Force game over around tick 220 to verify auto-restart cycle cleanly
    if (tick == 220 && mega_fw::gameState == STATE_PLAYING) {
      mega_fw::baseHp = 0;
    }

    mega_fw::loop();
    // Discard Mega USB Serial debug output (separate physical port from Uno Serial)
    Serial.drainTx();
    // Wire Mega Serial1 TX -> Uno Serial RX
    std::string toUno = Serial1.drainTx();
    if (!toUno.empty()) {
      for (const auto &ln : splitLines(toUno)) {
        assert(ln.rfind("$T,", 0) == 0);
        assert(validateFrameCrc(ln));
      }
      Serial.pushRx(toUno);
    }

    uno_fw::loop();
    // Wire Uno Serial TX -> Mega Serial1 RX
    std::string toMega = Serial.drainTx();
    if (!toMega.empty()) {
      for (const auto &ln : splitLines(toMega)) {
        assert(ln.rfind("$C,", 0) == 0);
        assert(validateFrameCrc(ln));
      }
      Serial1.pushRx(toMega);
    }

    if (mega_fw::hits > 0) sawKill = true;
    if (mega_fw::wave == 2 && mega_fw::mode == MODE_AUTO_NOLEAD) {
      sawWave2NoLead = true;
      assert(mega_fw::effectiveSlewDps() <= 45U);
    }
    if (mega_fw::gameState == STATE_GAMEOVER) sawGameOver = true;
    if (sawGameOver && mega_fw::gameState == STATE_PLAYING) sawRestart = true;
  }

  assert(sawKill);
  assert(sawWave2NoLead);
  assert(sawGameOver);
  assert(sawRestart);
  assert(uno_fw::crcErr == 0);
  assert(mega_fw::crcErr == 0);
  assert(Wire.maxBurstLen <= 19);

  std::cout << "[PASS] 8. End-to-end 300-tick soak: instant Wave1->kill->W2 NO-LEAD->gameover->restart, "
            << "unoCRC=" << uno_fw::crcErr << ", megaCRC=" << mega_fw::crcErr
            << ", WireMax=" << Wire.maxBurstLen << "B\n";
}

// -------------------- 9. Button Debouncing, Mode Cycling & Game Over Restart --------------------
static void testButtonDebounceAndModeCycle() {
  resetWorld();
  mega_fw::setup();
  helios_mock::g_millis = 2000UL;
  mega_fw::resetGame(helios_mock::g_millis, false);
  helios_mock::g_tones.clear();
  assert(mega_fw::mode == MODE_AUTO_LEAD);

  // Short bounce (< 2 ms) MUST be ignored
  helios_mock::g_pinState[BTN_MODE_PIN] = LOW;
  helios_mock::g_millis += 1UL;
  mega_fw::handleButtons(helios_mock::g_millis);
  helios_mock::g_pinState[BTN_MODE_PIN] = HIGH;
  helios_mock::g_millis += 5UL;
  mega_fw::handleButtons(helios_mock::g_millis);
  assert(mega_fw::mode == MODE_AUTO_LEAD && "Bounce < 2 ms must not trigger mode switch");

  // Clean press helper (>= 2 ms debounce)
  auto pressButton = [](uint8_t pin) {
    helios_mock::g_pinState[pin] = LOW;
    helios_mock::g_millis += 1UL;
    mega_fw::handleButtons(helios_mock::g_millis);
    helios_mock::g_millis += 5UL;
    mega_fw::handleButtons(helios_mock::g_millis);
    helios_mock::g_pinState[pin] = HIGH;
    helios_mock::g_millis += 1UL;
    mega_fw::handleButtons(helios_mock::g_millis);
    helios_mock::g_millis += 5UL;
    mega_fw::handleButtons(helios_mock::g_millis);
  };

  // Cycle 0 -> 1 -> 2 -> 0 (hit-only buzzer must remain silent on buttons)
  pressButton(BTN_MODE_PIN);
  assert(mega_fw::mode == MODE_AUTO_NOLEAD);

  pressButton(BTN_MODE_PIN);
  assert(mega_fw::mode == MODE_MANUAL);

  pressButton(BTN_MODE_PIN);
  assert(mega_fw::mode == MODE_AUTO_LEAD);
  assert(helios_mock::g_tones.empty() && "Mode button must not chirp hit-only buzzer");

  // Game Over restart via MODE button
  mega_fw::gameState = STATE_GAMEOVER;
  pressButton(BTN_MODE_PIN);
  assert(mega_fw::gameState == STATE_PLAYING);
  assert(mega_fw::baseHp == BASE_HP_INIT);

  std::cout << "[PASS] 9. Button debounce (<2ms rejected), mode cycling (buzzer silent), Game Over restart\n";
}

// -------------------- 10. Potentiometer 4-Sample Avg & Swarm Button --------------------
static void testPotAndSwarm() {
  resetWorld();
  mega_fw::setup();
  // Verify exact linear mapping endpoints after 4 samples flush the moving average
  uint16_t slew = 0;
  for (int i = 0; i < 4; i++) slew = mega_fw::updatePotSlew(0);
  assert(slew == 30);
  for (int i = 0; i < 4; i++) slew = mega_fw::updatePotSlew(512);
  assert(slew == 105);
  for (int i = 0; i < 4; i++) slew = mega_fw::updatePotSlew(1023);
  assert(slew == 180);

  // Swarm button fills all 4 drone slots (hit-only buzzer remains silent)
  helios_mock::g_millis = 2000UL;
  mega_fw::resetGame(helios_mock::g_millis, false);
  helios_mock::g_tones.clear();
  helios_mock::g_pinState[BTN_SWARM_PIN] = LOW;
  helios_mock::g_millis += 5UL;
  mega_fw::handleButtons(helios_mock::g_millis);
  helios_mock::g_millis += 45UL;
  mega_fw::handleButtons(helios_mock::g_millis);
  assert(mega_fw::countActiveDrones() == MAX_ACTIVE_DRONES);
  assert(helios_mock::g_tones.empty() && "Swarm button must not chirp hit-only buzzer");

  std::cout << "[PASS] 10. Pot 4-sample avg (0->30, 512->105, 1023->180 dps) & Swarm spawns 4 drones (buzzer silent)\n";
}

// -------------------- 11. Joystick Deadzone, Cursor Spawn & Manual Aim/Fire --------------------
static void testJoystickAndManualMode() {
  resetWorld();
  mega_fw::setup();
  helios_mock::g_millis = 2000UL;
  mega_fw::resetGame(helios_mock::g_millis, false);
  mega_fw::slewDps = 100;

  // Inside deadzone (512 +/- 60): cursor stays inactive
  helios_mock::g_analogState[A0] = 560;
  helios_mock::g_analogState[A1] = 460;
  mega_fw::updateJoystick(0.2f);
  assert(!mega_fw::cursorActive);

  // Outside deadzone: moves cursor right & up
  float startX = mega_fw::cursorX;
  float startY = mega_fw::cursorY;
  helios_mock::g_analogState[A0] = 1023;
  helios_mock::g_analogState[A1] = 0;
  mega_fw::updateJoystick(0.2f);
  assert(mega_fw::cursorActive);
  assert(mega_fw::cursorX > startX);
  assert(mega_fw::cursorY > startY);

  // AUTO mode JOY_SW press spawns custom drone at cursor
  auto pressJoySw = []() {
    helios_mock::g_pinState[JOY_SW_PIN] = LOW;
    helios_mock::g_millis += 5UL;
    mega_fw::handleButtons(helios_mock::g_millis);
    helios_mock::g_millis += 45UL;
    mega_fw::handleButtons(helios_mock::g_millis);
    helios_mock::g_pinState[JOY_SW_PIN] = HIGH;
    helios_mock::g_millis += 5UL;
    mega_fw::handleButtons(helios_mock::g_millis);
    helios_mock::g_millis += 45UL;
    mega_fw::handleButtons(helios_mock::g_millis);
  };

  uint8_t before = mega_fw::countActiveDrones();
  helios_mock::g_tones.clear();
  pressJoySw();
  assert(mega_fw::countActiveDrones() == before + 1);
  assert(helios_mock::g_tones.empty() && "Custom drone spawn must not chirp hit-only buzzer");

  // MANUAL mode: VRX proportional slew & hold at center
  mega_fw::mode = MODE_MANUAL;
  mega_fw::turretDeg = 90.0f;
  helios_mock::g_analogState[A0] = 0;  // Full left -> increases angle toward 180
  mega_fw::updateJoystick(0.2f);
  assert(mega_fw::turretDeg > 105.0f);
  float held = mega_fw::turretDeg;
  helios_mock::g_analogState[A0] = 512;  // Center release -> holds
  mega_fw::updateJoystick(0.5f);
  assert(std::fabs(mega_fw::turretDeg - held) < 0.001f);

  // MANUAL fire on JOY_SW + 550 ms cooldown
  uint16_t shotsBefore = mega_fw::shots;
  helios_mock::g_tones.clear();
  pressJoySw();
  assert(mega_fw::shots == shotsBefore + 1);

  // Immediate re-press within 550 ms cooldown is blocked
  pressJoySw();
  assert(mega_fw::shots == shotsBefore + 1 && "Manual fire must respect 550 ms cooldown");

  std::cout << "[PASS] 11. Joystick deadzone, AUTO cursor spawn, MANUAL rate slew/hold & fire cooldown\n";
}

// -------------------- 12. Uno Hardware Link-Loss Failsafe --------------------
static void testUnoLinkLossFailsafe() {
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();

  // Send 2 valid frames for target at (-42, 42) (~135 deg) so tracker locks and fires
  helios_mock::g_millis = 1000UL;
  Serial.pushRx(buildFrame("T,1000,1350,90,0,1,3,-42,42"));
  uno_fw::loop();
  helios_mock::g_millis = 1150UL;
  Serial.pushRx(buildFrame("T,1150,1350,90,0,1,3,-42,42"));
  uno_fw::loop();
  Serial.drainTx();

  assert(uno_fw::havePacket);
  assert(!uno_fw::failsafeActive);
  assert(uno_fw::lastLockId == 3);
  assert(uno_fw::turretServo.lastAngle != 90);
  assert(helios_mock::g_pinState[LED_LOCK_PIN] == HIGH);
  assert(helios_mock::g_pinState[LED_LASER_PIN] == HIGH);

  // Drop UART link for > 1000 ms
  helios_mock::g_millis += 1100UL;
  uno_fw::loop();

  assert(uno_fw::failsafeActive);
  assert(uno_fw::turretServo.lastAngle == 90);
  assert(helios_mock::g_pinState[LED_LOCK_PIN] == LOW);
  assert(helios_mock::g_pinState[LED_LASER_PIN] == LOW);
  assert(uno_fw::lastLockId == -1);

  char row1[24], row2[24];
  uno_fw::formatOledRow(1, false, false, row1, sizeof(row1));
  uno_fw::formatOledRow(2, false, false, row2, sizeof(row2));
  assert(strcmp(row1, "SAFE: LINK LOST") == 0);
  assert(strncmp(row2, "LINK:LOST", 9) == 0);

  // Restore UART link and confirm failsafe clears & tracking resumes
  helios_mock::g_millis += 150UL;
  char p[64];
  snprintf(p, sizeof(p), "T,%u,1350,90,0,1,3,-40,40", (unsigned)(helios_mock::g_millis & 0xFFFFUL));
  Serial.pushRx(buildFrame(p));
  uno_fw::loop();
  Serial.drainTx();

  assert(!uno_fw::failsafeActive);
  assert(uno_fw::lastLockId == 3);
  assert(helios_mock::g_pinState[LED_LOCK_PIN] == HIGH);

  std::cout << "[PASS] 12. Uno link-loss failsafe (safe-park 90 deg, LEDs LOW, OLED SAFE: LINK LOST) & recovery\n";
}

// -------------------- 13. Alpha-Beta Noise Rejection Proof --------------------
static void testAlphaBetaNoiseRejection() {
  resetWorld();
  uno_fw::setup();
  Serial.drainTx();

  const float trueVx = 18.0f;
  const float trueVy = -6.0f;
  const float dt = 0.15f;
  const int noiseX[] = {+2, -2, +2, -1, -2, +2, -2, +1, +2, -2, +2, -2};
  const int noiseY[] = {-2, +2, -1, +2, +1, -2, +2, -2, -1, +2, -2, +1};

  double rawSqSum = 0.0;
  double abSqSum = 0.0;
  int evalCount = 0;
  int prevMeasX = 0;
  int prevMeasY = 0;

  for (int k = 0; k < 12; k++) {
    unsigned long now = (unsigned long)(1000 + k * 150);
    helios_mock::g_millis = now;
    float trueX = -70.0f + trueVx * (k * dt);
    float trueY = 82.0f + trueVy * (k * dt);
    int measX = (int)lroundf(trueX) + noiseX[k];
    int measY = (int)lroundf(trueY) + noiseY[k];

    char p[64];
    snprintf(p, sizeof(p), "T,%u,900,90,0,1,9,%d,%d",
             (unsigned)(now & 0xFFFFUL), measX, measY);
    Serial.pushRx(buildFrame(p));
    uno_fw::pollMegaUart();
    Serial.drainTx();

    if (k >= 4) {
      float rawVx = (float)(measX - prevMeasX) / dt;
      float rawVy = (float)(measY - prevMeasY) / dt;
      float rawErrSq = (rawVx - trueVx) * (rawVx - trueVx) + (rawVy - trueVy) * (rawVy - trueVy);

      const uno_fw::TrackSlot *slot = nullptr;
      for (int i = 0; i < MAX_TRACK_SLOTS; i++) {
        if (uno_fw::tracks[i].active && uno_fw::tracks[i].id == 9) {
          slot = &uno_fw::tracks[i];
        }
      }
      assert(slot != nullptr);
      float abErrSq = (slot->vx - trueVx) * (slot->vx - trueVx) + (slot->vy - trueVy) * (slot->vy - trueVy);
      rawSqSum += rawErrSq;
      abSqSum += abErrSq;
      evalCount++;
    }
    prevMeasX = measX;
    prevMeasY = measY;
  }

  double rawRms = std::sqrt(rawSqSum / evalCount);
  double abRms = std::sqrt(abSqSum / evalCount);
  assert(abRms < 0.60 * rawRms && "Alpha-Beta filter must significantly beat raw finite difference under +/-2u noise");

  std::cout << "[PASS] 13. Alpha-Beta noise rejection (+/-2u): abRMS=" << abRms
            << " u/s vs rawRMS=" << rawRms << " u/s (" << (abRms / rawRms * 100.0) << "% of raw)\n";
}

// -------------------- 14. Auto A/B Benchmark & Wave 3+ Noise/Evasive Drones --------------------
static void testBenchmarkAndWave3Evasive() {
  resetWorld();
  mega_fw::setup();
  helios_mock::g_millis = 2000UL;
  mega_fw::resetGame(helios_mock::g_millis, false);
  Serial.drainTx();

  // Verify A/B shot/hit counters increment per mode
  mega_fw::drones[0].active = true;
  mega_fw::drones[0].id = 41;
  mega_fw::drones[0].x = 0.0f;
  mega_fw::drones[0].y = 60.0f;
  mega_fw::drones[0].vx = 0.0f;
  mega_fw::drones[0].vy = 0.0f;
  mega_fw::drones[0].turnRate = 0.0f;
  mega_fw::mode = MODE_AUTO_LEAD;
  helios_mock::g_tones.clear();
  mega_fw::fireHonestLaser(helios_mock::g_millis, 90.0f);  // Hit
  assert(mega_fw::leadShots == 1 && mega_fw::leadHits == 1);
  assert(helios_mock::g_tones.size() == 1 &&
         helios_mock::g_tones.back().freq == 1000 &&
         helios_mock::g_tones.back().durMs == 50);

  mega_fw::mode = MODE_AUTO_NOLEAD;
  helios_mock::g_tones.clear();
  mega_fw::fireHonestLaser(helios_mock::g_millis, 30.0f);  // Miss (no drone at 30 deg)
  assert(mega_fw::noleadShots == 1 && mega_fw::noleadHits == 0);
  assert(helios_mock::g_tones.empty() && "Miss must not chirp hit-only buzzer");

  // Verify benchmark output & flag
  Serial.drainTx();
  mega_fw::reportAbBenchmark(helios_mock::g_millis);
  std::string benchOut = Serial.drainTx();
  assert(mega_fw::benchmarkReported);
  assert(benchOut.find("[BENCHMARK] AUTO-LEAD: 100% (1/1) vs AUTO-NOLEAD: 0% (0/1)") != std::string::npos);

  // Verify Wave 3 enables radar noise
  assert(!mega_fw::radarNoiseEnabled);
  mega_fw::configureWave(3, helios_mock::g_millis);
  assert(mega_fw::radarNoiseEnabled);
  std::string w3Out = Serial.drainTx();
  assert(w3Out.find("[RADAR] Sensor noise (+/-2u) + evasive drones ON") != std::string::npos);

  // Verify curving evasive drone rotates velocity while preserving speed magnitude (<1% drift)
  mega_fw::drones[0].active = true;
  mega_fw::drones[0].id = 42;
  mega_fw::drones[0].x = -30.0f;
  mega_fw::drones[0].y = 70.0f;
  mega_fw::drones[0].vx = 18.0f;
  mega_fw::drones[0].vy = -4.0f;
  mega_fw::drones[0].turnRate = 0.18f;
  float initSpeed = std::sqrt(18.0f * 18.0f + 16.0f);
  float initVx = mega_fw::drones[0].vx;
  float initVy = mega_fw::drones[0].vy;
  for (int i = 0; i < 6; i++) {
    helios_mock::g_millis += 150UL;
    mega_fw::stepSimulation(helios_mock::g_millis, 0.15f);
  }
  assert(mega_fw::drones[0].active);
  float finalSpeed = std::sqrt(mega_fw::drones[0].vx * mega_fw::drones[0].vx +
                               mega_fw::drones[0].vy * mega_fw::drones[0].vy);
  assert(std::fabs(finalSpeed - initSpeed) / initSpeed < 0.01f);
  assert(std::fabs(mega_fw::drones[0].vx - initVx) > 0.2f ||
         std::fabs(mega_fw::drones[0].vy - initVy) > 0.2f);

  std::cout << "[PASS] 14. Auto A/B [BENCHMARK] summary, Wave 3+ radar noise (+/-2u) & curving evasive drones\n";
}

int main() {
  testStaticSourceAudit();
  testCrc8Vectors();
  testParserResilience();
  testHardwareConstraints();
  testTrackerAndWrapDt();
  testThreatPriorityAndHysteresis();
  testLeadAngleABProof();
  testEndToEndSoak();
  testButtonDebounceAndModeCycle();
  testPotAndSwarm();
  testJoystickAndManualMode();
  testUnoLinkLossFailsafe();
  testAlphaBetaNoiseRejection();
  testBenchmarkAndWave3Evasive();
  std::cout << "\nALL 14 HELIOS HOST VERIFICATION TESTS PASSED!\n";
  return 0;
}
