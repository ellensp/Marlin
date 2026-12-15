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
 * LCDSPIBridge
 *
 * HD44780 character LCD on a 74HCT595 shift register that sits on the SD card's
 * SPI bus, for boards without the six pins of the parallel interface.
 *
 * The register's data and clock inputs are the bus's MOSI and SCK. One more pin,
 * LCD_BRIDGE_LATCH_PIN, goes to both its latch clock and its output enable:
 * a high pulse copies the last byte sent on the bus to the outputs, and the
 * outputs are on while the pin is low. SD card traffic passes through the
 * register without reaching the outputs.
 */

#include <Print.h>
#include <stdint.h>

class LCDSPIBridge : public Print {
public:
  void begin(const uint8_t cols, const uint8_t rows);

  void clear()  { command(0x01); }
  void home()   { command(0x02); }
  void setCursor(const uint8_t col, const uint8_t row);
  void createChar(const uint8_t location, const uint8_t * const charmap);
  void command(const uint8_t value);

  virtual size_t write(uint8_t value);
  using Print::write;

  // Sound the beeper for a time in ms. A frequency of 0 is a pause. Returns when it ends.
  void buzz(const uint16_t duration, const uint16_t freq);

private:
  // Shift register outputs, QA = bit 0 (the last bit sent) to QH = bit 7. QA is spare.
  enum : uint8_t {
    SR_D7     = _BV(1),
    SR_D6     = _BV(2),
    SR_D5     = _BV(3),
    SR_D4     = _BV(4),
    SR_RS     = _BV(5),
    SR_EN     = _BV(6),
    SR_BEEPER = _BV(7)
  };

  static uint8_t beeper;    // SR_BEEPER while the beeper sounds

  static void latch(const uint8_t bits);
  static void write4(const uint8_t nibble, const bool rs);
  static void send(const uint8_t value, const bool rs);
};
