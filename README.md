# HELIOS

Dual-Arduino (Mega 2560 + Uno) radar tracking and laser turret fire-control simulation built on [ewsim.io](https://ewsim.io/projects/156).

The Mega simulates incoming targets, turret slew limits, laser charge delay, and the color radar screen. It sends only raw target coordinates over a 38400-baud CRC-8 UART link to the Uno. Running inside 2 KB SRAM with zero heap allocation, the Uno filters sensor noise, ranks threats, predicts future intercept angles, drives the servo turret, LEDs, and OLED, and enters a safe-park failsafe if the link drops.

## Links

- Live circuit (EWsim): https://ewsim.io/projects/156
- Story demo: open `index.html` (Level-5 alert -> No Prediction vs. Prediction -> Free Play)
- Technical deep dive: open `technical.html` (live OLED, Servo, Scope, Logic Analyzer, UART, BOM)

## Repo Layout

```text
.
├── README.md
├── index.html                           # Guided story demo (No Prediction vs. Prediction)
├── technical.html                       # Technical bench, signals, algorithms, and BOM
├── firmware/
│   ├── helios_mega/helios_mega.ino      # Plant simulator, ILI9341 TFT HUD, controls, buzzer
│   └── helios_uno/helios_uno.ino        # Alpha-Beta tracker, lead solver, OLED, servo, failsafe
└── tests/
    ├── test_helios.cpp                  # 14 host unit & closed-loop HIL tests
    └── mocks/                           # Minimal Arduino / SPI / Wire / Servo / pgmspace mocks
```

## Architecture

```text
+----------------------------------+     $T (coords, angle, slew, mode)     +--------------------------------+
|        Arduino Mega 2560         | -------------------------------------> |          Arduino Uno           |
|  - Target waves & slew physics   |          38400 baud CRC-8 UART         |  - Alpha-Beta velocity filter  |
|  - 450 ms charge & hit ray-cast  | <------------------------------------- |  - Threat scorer + lead solver |
|  - ILI9341 240x320 SPI TFT       |      $C (cmd deg, lead X/Y, fire)      |  - Servo (~9), OLED, LEDs      |
|  - Pot, buttons, joystick, buzz  |                                        |  - Link-loss safe-park (90 deg)|
+----------------------------------+                                        +--------------------------------+
```

## Wiring

| Component | Board | Pins |
| :--- | :--- | :--- |
| ILI9341 240x320 SPI TFT | Mega | `CS: D53`, `DC: D49`, `RS: D48`, `DI: D51`, `CK: D52`, `DO: D50` |
| UART cross-link | Mega <-> Uno | `D18 (TX1) -> RX 0`, `D19 (RX1) <- TX 1`, `GND -- GND` |
| SSD1306 128x64 I2C OLED | Uno | `SDA: A4`, `SCL: A5` (`0x3C`, 400 kHz) |
| SG90 Servo Motor | Uno | `Sig: ~9` (`1000-2000 us`), `5V`, `GND` |
| Lock / Laser LEDs | Uno | Lock (yellow): `D7`, Laser (red): `D8` (internal 150 ohm + GND in EWsim) |
| Passive Buzzer + 100 ohm | Mega | `D6 -> 100 ohm -> +`, `- -> GND` (1 kHz, 50 ms chirp on hit only) |
| Potentiometer | Mega | `A2` (turret slew speed, 30-180 deg/s) |
| Mode / Swarm Buttons | Mega | Mode: `D24`, Swarm: `D26` (`INPUT_PULLUP`) |
| Joystick (optional manual) | Mega | `VRX: A0`, `VRY: A1`, `SW: D22` |
| Oscilloscope | Probe | `Ch1 -> Uno ~9` (50 Hz Servo PWM) |
| Logic Analyzer | Probe | `D0 -> Mega D18`, `D1 -> Mega D19`, `D2 -> Uno 8` |

## How It Works

### UART Protocol (38400 8N1, CRC-8/ATM poly `0x07`)
- Mega -> Uno: `$T,<t_ms_u16>,<turret_deg_x10>,<slew_dps>,<mode>,<n>,<id,x,y,...>*<CRC8>\n`
- Uno -> Mega: `$C,<cmd_deg_x10>,<pred_x>,<pred_y>,<lock_id>,<fire>*<CRC8>\n`

Fixed `rxBuf[80]` parser with `$` resynchronization drops malformed, truncated, or bad-CRC frames without blocking.

### Uno Fire-Control Pipeline
- **Zero-framebuffer OLED driver:** streams 5x7 glyphs directly from `PROGMEM` in <= 19 B I2C transactions with an 8-row FNV-1a hash cache, leaving `816 B` live free SRAM (vs. losing `1,024 B` to a standard framebuffer).
- **Alpha-Beta tracker (`alpha=0.65`, `beta=0.25`, 6 slots):** computes velocity from wrap-safe `uint16_t` simulated timestamps so physics stays accurate even when browser simulation runs below real time.
- **Threat scoring:** `TTI + 0.60 * slew_time - 0.50 * lock_bonus` prioritizes approaching targets and avoids jittery target switching.
- **Lead-angle solver (4 iterations):** projects target position forward by `slew_time + 0.48 s` (accounting for UART + 450 ms laser capacitor charge) and fires only when converged within `+-3.5 deg`.
- **Link-loss failsafe:** if valid telemetry stops for `> 1000 ms`, Uno clears Lock/Laser LEDs, resets tracks, safe-parks the servo at `90 deg`, shows `SAFE: LINK LOST`, and resumes automatically when packets return.

### Default Auto-Showcase Waves
- **Wave 1 (`AUTO-LEAD`):** 3 targets with predictive aiming enabled.
- **Wave 2 (`AUTO-NOLEAD`):** switches prediction off (45 deg/s cap, fast crossing targets) and prints `[BENCHMARK] AUTO-LEAD: X% vs AUTO-NOLEAD: Y%` on Serial and TFT.
- **Wave 3+ (`AUTO-LEAD` + chaos):** re-enables prediction with `+-2` unit radar noise and curving evasive targets (`+-0.18 rad/s`).

Pressing **Mode (`D24`)** overrides auto mode and cycles `AUTO-LEAD` -> `AUTO-NOLEAD` -> `MANUAL`.

## Build Sizes & Verification

| Metric | Result |
| :--- | :--- |
| Mega build (EWsim) | `30,170 B` (11%) flash, `1,976 B` (24%) globals |
| Uno build (EWsim) | `17,242 B` (53%) flash, `994 B` (48%) globals, `816 B` live free SRAM |
| UART CRC errors | `0` (live EWsim and 300-tick soak test) |
| Lead vs. no-lead (22 u/s crossing, 40 deg/s) | `1/1 (100%, minPerp=2.83)` vs. `0/6 (0%, minPerp=7.81)` (`HIT_RADIUS=7.0`) |
| Alpha-Beta noise rejection (`+-2 u`) | `5.02 u/s` RMS vs. `30.18 u/s` raw finite difference (`16.6%` of raw) |
| Host unit tests | `14 / 14 PASS` (`-std=c++17 -Wall -Wextra -Werror`) |

## Running the Local Tests

```bash
g++ -std=c++17 -Wall -Wextra -Werror -Itests/mocks tests/test_helios.cpp -o tests/test_helios
./tests/test_helios
```

On Windows PowerShell:

```powershell
g++ -std=c++17 -Wall -Wextra -Werror -Itests/mocks tests/test_helios.cpp -o tests/test_helios.exe
.\tests\test_helios.exe
```
