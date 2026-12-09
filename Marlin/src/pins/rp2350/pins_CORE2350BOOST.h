/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2026 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */
#pragma once

/**
 * Core2350Boost pin assignments
 *
 * A carrier in the Arduino Mega 2560 outline for a Waveshare Core2350B (RP2350B)
 * with a RAMPS 1.4 plugged on top. Each pin below is named by the Mega pin it
 * drives on the RAMPS.
 *
 * Step, direction, enable, heater and fan outputs are buffered to 5V.
 * Thermistor inputs are divided by 2/3 and buffered, so the RAMPS 5V pull-ups
 * read full scale at 3.3V.
 *
 * Not connected: D0, D1, D7, D12, D20, D21, D22, D32, D39, D40, D42-D45, D47,
 *                A3, A4, A5, A9-A12
 */

#include "env_validate.h"

#if !defined(__PICO_RP2350A) || __PICO_RP2350A
  #error "Core2350Boost has an RP2350B. Build with the 'RP2350B' environment."
#endif

#define BOARD_INFO_NAME "Core2350Boost"
#define DEFAULT_MACHINE_NAME "Core2350Boost"

#ifndef MARLIN_EEPROM_SIZE
  #define MARLIN_EEPROM_SIZE             0x1000U  // 4K
  #define FLASH_EEPROM_EMULATION
#endif

//
// Servos
//
#define SERVO0_PIN                            41  // GP41 - D11
#define SERVO1_PIN                            40  // GP40 - D6
#define SERVO2_PIN                            38  // GP38 - D5
#define SERVO3_PIN                            36  // GP36 - D4

//
// Limit Switches
//
#define X_MIN_PIN                             34  // GP34 - D3
#define X_MAX_PIN                             32  // GP32 - D2
#define Y_MIN_PIN                             37  // GP37 - D14
#define Y_MAX_PIN                             35  // GP35 - D15
#define Z_MIN_PIN                             30  // GP30 - D18
#define Z_MAX_PIN                             29  // GP29 - D19

//
// Steppers
//
#define X_STEP_PIN                            12  // GP12 - A0
#define X_DIR_PIN                             14  // GP14 - A1
#define X_ENABLE_PIN                           5  // GP5  - D38

#define Y_STEP_PIN                             0  // GP0  - A6
#define Y_DIR_PIN                              2  // GP2  - A7
#define Y_ENABLE_PIN                          10  // GP10 - A2

#define Z_STEP_PIN                             6  // GP6  - D46
#define Z_DIR_PIN                              8  // GP8  - D48
#define Z_ENABLE_PIN                           4  // GP4  - A8

#define E0_STEP_PIN                           13  // GP13 - D26
#define E0_DIR_PIN                            11  // GP11 - D28
#define E0_ENABLE_PIN                          7  // GP7  - D24

#define E1_STEP_PIN                            1  // GP1  - D36
#define E1_DIR_PIN                             3  // GP3  - D34
#define E1_ENABLE_PIN                          9  // GP9  - D30

//
// Temperature Sensors
// The RP2350B has its analog inputs on GP40-GP47
//
#define TEMP_0_PIN                            44  // GP44 (ADC4) - A13
#define TEMP_BED_PIN                          43  // GP43 (ADC3) - A14
#define TEMP_1_PIN                            42  // GP42 (ADC2) - A15

//
// Heaters / Fans
//
#define HEATER_0_PIN                          47  // GP47 - D10
#define HEATER_BED_PIN                        45  // GP45 - D8
#if HAS_MULTI_HOTEND
  #define HEATER_1_PIN                        46  // GP46 - D9
#else
  #define FAN0_PIN                            46  // GP46 - D9
#endif

//
// Misc. Functions
//
#define LED_PIN                               39  // GP39 - D13, and the LED on the module

//
// SD Card on SPI0
//
#define SD_SCK_PIN                            18  // GP18 - D52
#define SD_MISO_PIN                           16  // GP16 - D50
#define SD_MOSI_PIN                           19  // GP19 - D51
#define SD_SS_PIN                             17  // GP17 - D53
#define SDCARD_CONNECTION                    LCD

/**
 *               ------                               ------
 *   (D37) GP21 | 1  2 | GP22 (D35)     (D50) GP16 | 1  2 | GP18 (D52)
 *   (D17) GP31 | 3  4 | GP33 (D16)     (D31) GP24 | 3  4 | GP17 (D53)
 *   (D23) GP28   5  6 | GP27 (D25)     (D33) GP23   5  6 | GP19 (D51)
 *   (D27) GP26 | 7  8 | GP25 (D29)     (D49) GP15 | 7  8 | GP20 (D41)
 *          GND | 9 10 | 5V                    GND | 9 10 | --
 *               ------                               ------
 *                EXP1                                 EXP2
 *
 * EXP1 pins 7 and 8 are also SWDIO and SWCLK.
 */
#define EXP1_01_PIN                           21
#define EXP1_02_PIN                           22
#define EXP1_03_PIN                           31
#define EXP1_04_PIN                           33
#define EXP1_05_PIN                           28
#define EXP1_06_PIN                           27
#define EXP1_07_PIN                           26
#define EXP1_08_PIN                           25

#define EXP2_01_PIN                           16
#define EXP2_02_PIN                           18
#define EXP2_03_PIN                           24
#define EXP2_04_PIN                           17
#define EXP2_05_PIN                           23
#define EXP2_06_PIN                           19
#define EXP2_07_PIN                           15
#define EXP2_08_PIN                           20

//
// LCD / Controller
//
#if HAS_WIRED_LCD

  #define BEEPER_PIN                 EXP1_01_PIN
  #define BTN_ENC                    EXP1_02_PIN
  #define BTN_EN1                    EXP2_03_PIN
  #define BTN_EN2                    EXP2_05_PIN

  #define LCD_PINS_EN                EXP1_03_PIN
  #define LCD_PINS_RS                EXP1_04_PIN
  #define LCD_PINS_D4                EXP1_05_PIN
  #if !IS_RRD_FG_SC
    #define LCD_PINS_D5              EXP1_06_PIN
    #define LCD_PINS_D6              EXP1_07_PIN
    #define LCD_PINS_D7              EXP1_08_PIN
  #endif

  #define SD_DETECT_PIN              EXP2_07_PIN
  #define KILL_PIN                   EXP2_08_PIN

#endif // HAS_WIRED_LCD
