#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ===================================================================
//  RADIO MODE
//  Chosen by the PlatformIO environment (-DRC_MODE=...), see platformio.ini.
// ===================================================================

#define RC_MODE_SBUS 1 // one wire, inverted serial, up to 16 channels (FS-iA6B)
#define RC_MODE_IBUS 2 // one wire, FlySky serial, up to 14 channels (FS-X6B)
#define RC_MODE_PWM 3  // one wire per channel, 1000-2000 us pulses (FS-X6B)

#ifndef RC_MODE
#error "RC_MODE not set. Build with one of the environments in platformio.ini."
#endif

// ===================================================================
//  PINS (ESP32-S3 DevKitC-1)
//  Avoid 0, 3, 45, 46 (strapping), 19/20 (USB), 26-37 (flash/PSRAM).
//  Receiver signals are often 5 V. The S3 pins take 3.3 V, so measure
//  and use a divider or level shifter.
// ===================================================================

#define HOVER_RX_PIN 18
#define HOVER_TX_PIN 8
#define WEAPON_PIN 14

#if RC_MODE == RC_MODE_PWM
#define PWM_THROTTLE_PIN 4
#define PWM_STEERING_PIN 5
#define PWM_WEAPON_PIN 6
#else
#define RC_SERIAL Serial2
#define RC_RX_PIN 16
#define RC_TX_PIN -1
#endif

// ===================================================================
//  RADIO INPUT
// ===================================================================

// Serial modes only: transmitter channel numbers, counted from 1.
#define CH_THROTTLE 2
#define CH_STEERING 4
#define CH_WEAPON 6

// Raw value range mapped to full stick travel, and the weapon threshold.
// The weapon is ON while its raw value is at or below WEAPON_ON_MAX_RAW.
#if RC_MODE == RC_MODE_SBUS
#define RC_MIN 200
#define RC_MAX 1800
#define WEAPON_ON_MAX_RAW 1000
#define SBUS_INVERTED true // false only for a non-inverted source
#else
#define RC_MIN 1000
#define RC_MAX 2000
#define WEAPON_ON_MAX_RAW 1500
#endif

// Debug build only (-DDEBUG_PLOT): how many raw channels are printed, and how often.
#if RC_MODE == RC_MODE_SBUS
#define RC_DEBUG_CHANNELS 16
#elif RC_MODE == RC_MODE_IBUS
#define RC_DEBUG_CHANNELS 14
#else
#define RC_DEBUG_CHANNELS 3 // only the three wired pins
#endif
#define DEBUG_PRINT_INTERVAL_MS 50 // 20 times a second

#define PWM_VALID_MIN_US 800  // PWM pulses outside this window are rejected
#define PWM_VALID_MAX_US 2200
#define SIGNAL_TIMEOUT_MS 500 // no valid frame for this long -> stop everything

// ===================================================================
//  DRIVE
// ===================================================================

#define SPEED_LIMIT 1000 // hoverboard firmware accepts -1000..1000
#define STEER_LIMIT 1000
#define STICK_DEADZONE 50 // on the -1000..1000 scale, 50 = 5% of stick travel
#define STEER_SIGN 1      // set to -1 if the robot turns the wrong way
#define SEND_INTERVAL_MS 10

// ===================================================================
//  HOVERBOARD UART (hoverboard-firmware-hack-FOC, VARIANT_USART)
// ===================================================================

#define HOVER_SERIAL Serial1
#define HOVER_BAUD 115200
#define HOVER_START_FRAME 0xABCD

#endif // CONFIG_H
