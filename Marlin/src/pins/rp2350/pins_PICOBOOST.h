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
 * PicoBoost pin assignments
 *
 * A carrier in the Arduino Mega 2560 outline for a Raspberry Pi Pico 2 (RP2350A)
 * with a RAMPS 1.4 plugged on top. Each pin below is named by the Mega pin it
 * drives on the RAMPS.
 *
 * Step, direction, enable, heater and fan outputs are buffered to 5V.
 * Thermistor inputs are divided by 2/3 and buffered, so the RAMPS 5V pull-ups
 * read full scale at 3.3V.
 *
 * The Pico 2 has 26 GPIO, so the board has one enable for all drivers, no E1
 * step or direction, no max endstops, no third thermistor, no SD detect and no
 * kill button. GP5 is the beeper or one servo, chosen by jumper JP1.
 */

#include "env_validate.h"

#define BOARD_INFO_NAME "PicoBoost"
#define DEFAULT_MACHINE_NAME "PicoBoost"

#ifndef MARLIN_EEPROM_SIZE
  #define MARLIN_EEPROM_SIZE             0x1000U  // 4K
  #define FLASH_EEPROM_EMULATION
#endif

//
// Servos
//
#if NUM_SERVOS > 0
  #define SERVO0_PIN                           5  // GP5  - D4, with JP1 on SERVO
#endif

//
// Limit Switches
//
#define X_STOP_PIN                             0  // GP0  - D3
#define Y_STOP_PIN                             1  // GP1  - D14
#define Z_STOP_PIN                             2  // GP2  - D18

//
// Steppers
// One enable for every driver socket, E1 included
//
#define X_STEP_PIN                             3  // GP3  - A0
#define X_DIR_PIN                              6  // GP6  - A1
#define X_ENABLE_PIN                           7  // GP7  - D38, A2, A8, D24, D30

#define Y_STEP_PIN                             8  // GP8  - A6
#define Y_DIR_PIN                              9  // GP9  - A7
#define Y_ENABLE_PIN                X_ENABLE_PIN

#define Z_STEP_PIN                            10  // GP10 - D46
#define Z_DIR_PIN                             11  // GP11 - D48
#define Z_ENABLE_PIN                X_ENABLE_PIN

#define E0_STEP_PIN                           12  // GP12 - D26
#define E0_DIR_PIN                            13  // GP13 - D28
#define E0_ENABLE_PIN               X_ENABLE_PIN

//
// Temperature Sensors
//
#define TEMP_0_PIN                            A0  // GP26 (ADC0) - A13
#define TEMP_BED_PIN                          A1  // GP27 (ADC1) - A14

//
// Heaters / Fans
//
#define HEATER_0_PIN                          14  // GP14 - D10
#define HEATER_BED_PIN                        15  // GP15 - D8
#define FAN0_PIN                              28  // GP28 - D9

//
// Misc. Functions
//
#define LED_PIN                               25  // GP25 - the LED on the Pico 2

//
// SD Card on SPI0
//
#define SD_SCK_PIN                            18  // GP18 - D52
#define SD_MISO_PIN                           16  // GP16 - D50
#define SD_MOSI_PIN                           19  // GP19 - D51
#define SD_SS_PIN                             17  // GP17 - D53
#define SD_DETECT_PIN                         -1
#define SDCARD_CONNECTION                    LCD

/**
 *               ------                               ------
 *   (D37)  GP5 | 1  2 | GP22 (D35)     (D50) GP16 | 1  2 | GP18 (D52)
 *   (D17) GP19 | 3  4 | GP4  (D16)     (D31) GP20 | 3  4 | GP17 (D53)
 *   (D23) GP18   5  6 | --   (D25)     (D33) GP21   5  6 | GP19 (D51)
 *   (D27)   -- | 7  8 | --   (D29)     (D49)   -- | 7  8 | --   (D41)
 *          GND | 9 10 | 5V                    GND | 9 10 | --
 *               ------                               ------
 *                EXP1                                 EXP2
 *
 * EXP1 pin 1 has GP5 only with JP1 on BEEPER.
 * EXP1 pins 3 and 5 are the SD card's MOSI and SCK: the display shares them.
 */
#define EXP1_01_PIN                            5
#define EXP1_02_PIN                           22
#define EXP1_03_PIN                           19
#define EXP1_04_PIN                            4
#define EXP1_05_PIN                           18

#define EXP2_01_PIN                           16
#define EXP2_02_PIN                           18
#define EXP2_03_PIN                           20
#define EXP2_04_PIN                           17
#define EXP2_05_PIN                           21
#define EXP2_06_PIN                           19

//
// LCD / Controller
//
#if HAS_WIRED_LCD

  #if HAS_MARLINUI_HD44780
    #error "PicoBoost has no LCD D5-D7 lines. Use a display with a serial interface, such as REPRAP_DISCOUNT_FULL_GRAPHIC_SMART_CONTROLLER."
  #endif

  #if NUM_SERVOS == 0
    #define BEEPER_PIN               EXP1_01_PIN  // With JP1 on BEEPER
  #endif
  #define BTN_ENC                    EXP1_02_PIN
  #define BTN_EN1                    EXP2_03_PIN
  #define BTN_EN2                    EXP2_05_PIN

  #define LCD_PINS_EN                EXP1_03_PIN
  #define LCD_PINS_RS                EXP1_04_PIN
  #define LCD_PINS_D4                EXP1_05_PIN

#endif // HAS_WIRED_LCD
