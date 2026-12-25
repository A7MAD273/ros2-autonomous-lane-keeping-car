# Wiring of the real car

ESP32 38-pin DevKit (ESP32-WROOM-32). No flash pins (6–11) or boot pins (0, 12, 15) are used.

## ESP32 pin map

| Part | Part pin | ESP32 GPIO | Notes |
|---|---|---|---|
| BTS7960 #1 (rear **left** motor) | RPWM | **25** | forward PWM, 20 kHz |
| | LPWM | **26** | reverse PWM |
| | R_EN + L_EN (tied together) | **27** | |
| | VCC / GND | 5 V / GND | logic supply |
| | B+ / B− | 12 V battery (after the power switch) | motor supply |
| | M+ / M− | left motor red / white | |
| BTS7960 #2 (rear **right** motor) | RPWM | **32** | |
| | LPWM | **33** | |
| | R_EN + L_EN (tied together) | **23** | |
| | VCC / GND | 5 V / GND | |
| | B+ / B− | 12 V battery (after the power switch) | |
| | M+ / M− | right motor red / white | |
| Left encoder (JGA25-370) | yellow (A) | **34** | input-only pin, the encoder has its own pull-ups |
| | green (B) | **35** | |
| | blue (+) | **3.3 V** | **not 5 V**: the outputs would then be 5 V |
| | black (−) | GND | |
| Right encoder | yellow (A) / green (B) | **18 / 19** | |
| | blue / black | 3.3 V / GND | |
| MPU6050 (GY-521) | SDA / SCL | **13 / 14** | I2C 400 kHz |
| | VCC / GND | 3.3 V / GND | |
| | AD0 | GND | address 0x68 |
| HC-SR04 | TRIG | **16** | 3.3 V is enough to trigger |
| | ECHO | **17** through the divider below | 5 V → 3.3 V |
| | VCC / GND | 5.1 V supply / GND | |
| MG996R servo | signal (orange) | **4** | |
| | + (red) / − (brown) | 5.1 V supply / GND | never from the ESP32 or the Pi |
| ESP32 | USB | Raspberry Pi 5 USB port | power + serial link |

Notes:
- If your board is an **ESP32-WROVER** module (it has PSRAM), GPIO 16 and 17 are taken. In that case, move TRIG to 21 and ECHO to 22, and change `pins.h`.
- The motor wires can go either way round. The GUI calibration fixes the direction without rewiring.

## HC-SR04 ECHO divider (required)

```
HC-SR04 ECHO ──[1 kΩ]──●── GPIO17
                       │
                     [2 kΩ]   (or two 1 kΩ in series)
                       │
                      GND
```

## Power

```
12 V drill battery ──[power switch]──┬── BTS7960 #1 B+ / B−
                                     ├── BTS7960 #2 B+ / B−
                                     ├── 5.1 V supply ── MG996R servo, HC-SR04
                                     └── car USB charger ── Raspberry Pi 5 (USB-C)
                                                              └── USB ── ESP32
```

- **Every ground is connected together:** battery −, both BTS7960, the 5.1 V supply, the ESP32 and the Pi.
- The ESP32 is powered by the Pi over USB. The encoders and the MPU6050 run from the ESP32's 3.3 V pin.
- A car charger usually gives 5 V / 3 A, while the Pi 5 asks for 5 A. That's fine here (camera + ESP32 only). The Pi may print a "low power" warning, which you can ignore.
- About the power switch: if it also cuts the Pi, the Pi has to boot again before every run (~40 s), and pulling its power can corrupt the SD card. Let the switch cut only the motors and the servo, then start runs from the GUI.

## Camera

Pi Camera v1.3 (OV5647) on the Pi 5 **CAM/DISP 1** connector. The Pi 5 needs a 22-pin to 15-pin camera cable. Mount it at the same height (0.18 m) and tilt (24° down) as in the simulation. If it ends up upside down, set `camera_orientation: 180` in `config/hardware.yaml`.
