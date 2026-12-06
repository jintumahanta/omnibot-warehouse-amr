# Wiring

![wiring diagram](wiring_diagram.png)

Diagram source: `wiring_diagram.py` (re-run it after a change; it writes the PNG and an SVG).
Part choices and every current / runtime number come from `cad/analysis/electrical.py`.

## Power

| Path | Parts | Wire | Notes |
|---|---|---|---|
| Battery → fuse → switch | 3S LiPo 5000 mAh (XT60), 15 A blade fuse, toggle switch | 16 AWG | Peak draw 8.2 A, so the fuse protects the wiring and does not trip in normal driving |
| Switch → relay contact (30 → 87) → both drivers VB+ | 12 V / 30 A automotive relay | 16 AWG | **Motor power only.** Pressing the E-stop opens the relay coil circuit, the contact opens, motors lose power |
| Switch → buck converter → Pi 5 | 12 V → 5.1 V / 5 A buck | 18 AWG | Not cut by the E-stop: the computer keeps running and can report the stop |
| Driver M1/M2 → motors | Cytron MDD10A ×2 | 20 AWG | Stall 5.5 A per motor; driver rated 10 A continuous per channel |
| 5 V → encoder Vcc (blue), level shifter HV | | 24 AWG | Encoders draw at most 10 mA each |

**Ground:** one star point at the battery minus. Drivers (16 AWG), buck (18 AWG), ESP32,
Pi, level shifters and encoders all return there. This avoids motor current flowing
through the signal grounds.

## E-stop circuit

* +12 V → E-stop **NC** contact → relay coil+ → relay coil− → GND. Released: coil energised,
  contact 30–87 closed, motors powered. Pressed (latched): coil off, motors unpowered.
* The ESP32 also reads the E-stop: coil+ voltage through a **100 kΩ / 33 kΩ** divider to
  GPIO 23 (12.6 V → 3.13 V, 10.5 V → 2.61 V, both read as "high"; 0 V when pressed). The firmware
  then zeroes all PWM and reports `estop` to ROS, so the motors do not jump when it is released.
* The relay is a mechanical cut that does not depend on any software working.

## ESP32 pin map

| Function | FL | RL | FR | RR |
|---|---|---|---|---|
| Driver | MDD10A #1 ch1 | MDD10A #1 ch2 | MDD10A #2 ch1 | MDD10A #2 ch2 |
| PWM (20 kHz, LEDC) | GPIO 25 | GPIO 26 | GPIO 27 | GPIO 14 |
| DIR | GPIO 33 | GPIO 32 | GPIO 13 | GPIO 4 |
| Encoder A / B (via level shifter, PCNT) | 34 / 35 | 36 / 39 | 16 / 17 | 18 / 19 |

| Other | Pin |
|---|---|
| E-stop sense (divider) | GPIO 23 |
| Status LED bar (WS2812 data) | GPIO 21 |
| Link to the Pi (micro-ROS serial) + 5 V power | USB |

Pins avoided on purpose: 0, 2, 5, 12, 15 (boot-strapping) and 6–11 (flash). GPIO 34–39 are
input-only and have no internal pull-ups, which is fine for the push-pull encoder outputs.

## Raspberry Pi 5

| Connection | Pins / port |
|---|---|
| 5.1 V in | GPIO header pins 2 (5 V) and 6 (GND). Set `usb_max_current_enable=1` in `config.txt`, because power that does not come through USB-C cannot announce that it supplies 5 A |
| IMU (I2C) | GPIO 2 SDA, GPIO 3 SCL, 3.3 V, GND |
| RPLIDAR C1 | USB (through its USB-UART adapter) |
| ESP32 | USB |

## Encoders: why level shifters

The Pololu 37D Hall encoder needs 3.5–20 V, so it cannot run from the ESP32's 3.3 V, and its
A/B outputs swing from 0 V to its supply. Powered from 5 V they output 5 V, which the ESP32
inputs must not see. Two 4-channel BSS138 level shifters (HV = 5 V, LV = 3.3 V) bring the 8
signals down to 3.3 V.

Wire colours (Pololu): red / black motor, green encoder GND, blue encoder Vcc, yellow A, white B.
If a wheel counts backwards, swap A and B in firmware rather than rewiring.

## Bring-up order (prototype)

1. Without motors: check the buck output is 5.1 V under load, then power the Pi.
2. Relay test: press / release the E-stop, measure the 87 terminal (0 V / battery voltage) and
   GPIO 23 (0 V / ~3 V).
3. One motor at a time, wheels in the air: low PWM, check direction and that encoder counts go
   up when the wheel turns "forward" for that corner (same sign convention as `kinematics.py`).
4. Run the four PI loops on the ESP32, then `ros2 run omni_robot drive_test` on the floor and
   compare with the simulation results in `docs/results/drive_test_v2.csv`.
