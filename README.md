# ESP32-S3 DC motor vibration monitor

*[Türkçe açıklama](README.tr.md)*

It runs a small DC motor through its speed range, measures the vibration at every speed, and tells you on a screen whether the propeller is balanced.

![The display after a sweep with the unbalanced propeller: the red bar reads TARAMA: DENGESİZ, sweep: unbalanced](docs/screen-sweep-unbalanced.jpg)

*The result after a sweep with an unbalanced propeller. The points are the measured vibration, the two lines are the healthy limits.*

![Vibration spectrum of a healthy and an unbalanced propeller during the same speed sweep](docs/en/sweep.gif)

*The same comparison as a spectrum, from measured data. An unbalanced propeller pushes the motor sideways once per turn, so one tall peak appears at the rotation frequency.*

> **Using your own motor? Calibrate first.** The healthy limits stored in this repository belong to one motor, one propeller and one mounting. On any other setup the verdict means nothing until you record your own. It takes two sweeps of about three minutes each: see [Calibrate it for your motor](#calibrate-it-for-your-motor).

## How it decides

```mermaid
flowchart TD
  A[Motor at a set speed] --> B[ADXL345<br>vibration, 3 axes]
  A --> C[TCRT5000<br>speed]
  B --> D[FFT on the ESP32-S3]
  C --> E[Vibration once per turn]
  D --> E
  E --> F{More than 8× the<br>healthy limit?}
  G[(Your healthy<br>sweeps)] --> F
  F -- no --> H[NORMAL]
  F -- yes --> I[DENGESİZ<br>unbalanced]
```

The screen shows the majority of the last three measurements, so a single odd reading does not flip the verdict.

![Ratio to the healthy limit: healthy sweeps stay at or below about 5×, the unbalanced sweep is at about 8× or more](docs/en/decision.png)

| Test on the real rig | Ratio to the healthy limit | Verdict on screen |
|---|---|---|
| Healthy propeller, 60% power | 1.2 – 2.3 | NORMAL |
| Healthy propeller, 75% power | 1.3 – 2.6 | NORMAL |
| Unbalanced propeller, 60% power | 38 – 47 | DENGESİZ (unbalanced) |
| Unbalanced propeller, 75% power | 49 – 59 | DENGESİZ (unbalanced) |
| Sweep started from the display, healthy propeller | up to 4.2 | NORMAL, 0 of 22 steps above 8 |
| Sweep started from the display, unbalanced propeller | up to 92 | DENGESİZ (unbalanced), 17 of 17 steps above 8 |

**Why once per turn?** Imbalance raised this one component by about 31 dB on the vertical axis, while taking a healthy propeller off and refitting it changed it by only about 3 dB. Overall vibration (RMS) separated the two propellers by only 2–12 dB, depending on the axis.

## What this does not prove

- **One motor, one fault.** It was tested with one motor, two propellers and one kind of unbalance (a drop of hot glue on a blade). Bearing wear, looseness and other faults were not tested.
- **The 8× limit was chosen after looking at the demo data.** It separates these two propellers well, but it is not an independently validated threshold. In the chart, the slowest unbalanced step (7.9×) falls just under it.
- **The Isolation Forest missed the fault.** Trained on a single healthy sweep, it called the unbalanced sweep normal. A z-score on all features caught it, but also raised false alarms on 9 of 21 healthy steps. The simple once-per-turn ratio worked best. Compare them with `tools/anomaly.py`.
- **No resonance was found.** The vibration rises smoothly with speed over the tested range, and tapping the beam to find its natural frequency gave inconsistent results.

## Parts

- ESP32-S3-WROOM-1 **N16R8** board (16 MB flash, 8 MB octal PSRAM)
- Small 130-size DC motor with a 3-blade propeller, on the end of a 3D-printed (PETG) beam clamped to a table
- ADXL345 accelerometer (SPI), fixed to the motor mount
- TCRT5000 reflective sensor with digital output, looking at the blades
- LR7843 MOSFET module, UF5408 flyback diode, separate 5 V 3 A supply for the motor
- 2.4" ST7789 320×240 display with rotary encoder and K0 button

## Wiring

![Wiring diagram: sensors, display and motor power stage](docs/en/wiring.png)

| Part | Signal → GPIO |
|---|---|
| MOSFET gate | 1 |
| TCRT5000 D0 | 2 |
| ADXL345 | CS 10, MOSI 11, SCLK 12, MISO 13, INT1 14 |
| ST7789 display | SCLK 6, MOSI 7, CS 15, DC 16, RES 17, BLK 18 |
| Encoder and button | A 4, B 5, PUSH 8, K0 9 |

- Power the sensors **and the display** from **3.3 V**. The encoder pull-ups go to the display's supply, so 5 V there reaches the ESP32 pins.
- Connect the ESP32 ground to the motor supply's minus.
- The MOSFET gate is driven **directly** from GPIO 1. The module's optocoupler input could not switch the MOSFET fully on with a 5 V supply (0.5–1 V was lost across it; driven directly, 0.01 V).
- Put the flyback diode across the motor with its band on the plus side. The wrong way round it is a short circuit and burns out.
- GPIO 35, 36 and 37 are used by the PSRAM. Leave them free.

> **Safety:** the propeller reaches about 7,900 rpm. Clamp the rig, keep fingers and faces out of the blade's plane, and wear eye protection, above all with weight stuck to a blade. **K0 stops the motor at once**, and it also stops by itself after 30 seconds at one setting (sweeps use their own time limit per step).

## Build and flash

You need [ESP-IDF 5.5](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32s3/get-started/). In an ESP-IDF terminal:

```
git clone https://github.com/ArdaUP/esp32-motor-monitor
cd esp32-motor-monitor
idf.py set-target esp32s3
idf.py -p COM3 flash
```

Replace `COM3` with your port. The serial console runs at **921600** baud.

If the board resets when the motor starts, the supply voltage is dropping. Give the motor its own supply and add a large capacitor next to it.

## Calibrate it for your motor

**1. Check these values against your parts**

| What | Where | Here |
|---|---|---|
| Pulses per turn (number of blades) | `RPM_PULSES_PER_REV` in `main/rpm.h` | 3 |
| Highest believable speed | `RPM_MAX_VALID` in `main/rpm.h` | 10,000 rpm |
| Power needed to start the motor | `KICK_DUTY` in `main/cmd.c` and `main/ui.c` | 60% |
| Speed range of the result chart | `RES_RPM_MIN`, `RES_RPM_MAX` in `main/ui.c` | 3,000–8,000 rpm |

The verdict uses the X and Z axes, so mount the accelerometer with **Y along the motor shaft**.

**2. Install the PC tools and flash the board**

```
python -m venv tools/.venv
tools/.venv/Scripts/activate
pip install -r requirements.txt
```

On Linux or macOS: `source tools/.venv/bin/activate`. Use a separate terminal from the ESP-IDF one.

**3. Record two sweeps with a healthy propeller**

Close any serial monitor, do not touch the board or the display while it measures (the touch reaches the accelerometer through the cables), and wait about 15 seconds after the board starts. The motor starts by itself and climbs from 40% to 100% power.

```
python tools/sweep_logger.py --port COM3 --label healthy_1
```

Take the propeller off, put it back on, and record the second one. This teaches the table how much refitting alone changes the vibration.

```
python tools/sweep_logger.py --port COM3 --label healthy_2
```

`Ctrl+C` stops the motor.

**4. Build your own table**

```
python tools/gen_ref.py --healthy healthy_1 healthy_2
```

This rewrites `main/ref_table.h` and prints how the two sweeps compare. In the `LOO` lines each healthy sweep is checked against the other one, and the ratios should stay **well below 8**. If they do not, something moved: check the clamp, the sensor and the propeller, then sweep again.

**5. Flash again**

```
idf.py -p COM3 flash
```

**6. Test it with a fault you know**

Record a sweep with a slightly unbalanced propeller and add it to the report:

```
python tools/gen_ref.py --healthy healthy_1 healthy_2 --faulty unbalanced_1
```

If the healthy and faulty ratios separate somewhere other than 8, change `UI_UNBAL_RATIO` in `main/ui.h`. The check line in `gen_ref.py` uses its own copy, `THRESH`. Flash once more.

Repeat the calibration whenever you change the motor, the propeller, the mounting or the sensor position. Outside the calibrated speed range the screen shows "—" instead of guessing.

## Using it

Turn the encoder to move between pages. The screen texts are in Turkish.

| Healthy propeller, live | Spectrum of the unbalanced propeller |
|---|---|
| ![Dashboard page reading NORMAL](docs/screen-dashboard.jpg) | ![FFT page with one tall peak at 103 Hz](docs/screen-fft-unbalanced.jpg) |

| Page | Shows |
|---|---|
| PANO | Power, speed, vibration and the verdict: NORMAL, DENGESİZ (unbalanced) or RPM GEÇERSİZ (speed reading not believable) |
| FFT | Live spectrum; press the encoder to change axis |
| SONUÇ | Result of the last sweep |
| KONTROL | Set the power, start the motor, start a sweep |

Serial commands: `SWEEP`, `STOP`, `STAT`, `IMPACT` (tap test) and `RAW <duty> <blocks>`.

## What is in the repository

| Folder | Contents |
|---|---|
| `main/` | Firmware: motor control, ADXL345 driver, speed, FFT, serial commands, display |
| `tools/` | Recording, calibration and analysis in Python |
| `data/` | The three sweeps behind the charts: two healthy (`saglam`), one unbalanced (`dengesiz`) |

`python tools/gen_ref.py`, `tools/anomaly.py` and `tools/rezonans.py` run on the sample data without any hardware.

## Two things worth knowing if you use the ADXL345

- **The real sample rate was about 4% below the nominal 1600 Hz.** The firmware measures it and uses that value for the frequency axis; otherwise every peak lands in the wrong place.
- **At 5 MHz SPI, single-bit errors appeared while the motor was running.** 2 MHz reduced them, and the firmware throws away any block with an impossible jump.

## About

An embedded systems course project by Arda Uğuralp, Electrical-Electronics Engineering, Manisa Celal Bayar University. The code was written with the help of Claude Code and tested on the real rig.

License: [MIT](LICENSE). The display font is generated from DejaVu Sans Mono.
