// =====================================================================================
//  Pin map, ESP32 38-pin DevKit (ESP32-WROOM-32)
//  Avoided: GPIO 6-11 (flash), 0 / 12 / 15 (boot strapping).
//  See WIRING.md for the full wiring with power and grounds.
// =====================================================================================
#pragma once

// ---- Rear-left motor, BTS7960 #1 ------------------------------------------------------
#define PIN_L_RPWM   25   // forward PWM
#define PIN_L_LPWM   26   // reverse PWM
#define PIN_L_EN     27   // R_EN + L_EN tied together

// ---- Rear-right motor, BTS7960 #2 -----------------------------------------------------
#define PIN_R_RPWM   32
#define PIN_R_LPWM   33
#define PIN_R_EN     23   // R_EN + L_EN tied together

// ---- Motor encoders (JGA25-370 hall encoder, powered from 3.3 V) -----------------------
// 34/35 are input-only pins without internal pull-ups: fine, the encoder has its own.
#define PIN_ENC_L_A  34
#define PIN_ENC_L_B  35
#define PIN_ENC_R_A  18
#define PIN_ENC_R_B  19

// ---- MPU6050 (I2C, address 0x68: AD0 to GND) ------------------------------------------
// On the same side of the board as the motor pins (shorter wires). GPIO14 sends a short
// PWM at boot: harmless, the MPU6050 is set up after the boot.
#define PIN_I2C_SDA  13
#define PIN_I2C_SCL  14

// ---- HC-SR04 ultrasonic ---------------------------------------------------------------
#define PIN_US_TRIG  16
#define PIN_US_ECHO  17   // through the 1 k / 2 k divider (5 V echo -> 3.3 V)

// ---- MG996R steering servo (signal only; power from the 5.1 V supply) --------------
#define PIN_SERVO    4
