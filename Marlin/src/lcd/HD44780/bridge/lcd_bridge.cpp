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

#include "../../../inc/MarlinConfig.h"

#if ENABLED(LCD_SPI_BRIDGE)

#include "lcd_bridge.h"
#include "../../../core/utility.h"
#include "../../../HAL/shared/Delay.h"

#ifndef LCD_BRIDGE_SPI_SPEED
  #define LCD_BRIDGE_SPI_SPEED SPI_QUARTER_SPEED
#endif

uint8_t LCDSPIBridge::beeper; // = 0

// The register is on the SD card's SPI bus. The card sets its own speed whenever it is selected.
static void bridge_begin() { spiBegin(); }
static void bridge_speed() { spiInit(LCD_BRIDGE_SPI_SPEED); }
static void bridge_send(const uint8_t b) { spiSend(b); }

// Send a byte and copy it to the outputs. The outputs are off for the length of the pulse.
void LCDSPIBridge::latch(const uint8_t bits) {
  bridge_send(bits);
  WRITE(LCD_BRIDGE_LATCH_PIN, HIGH);
  DELAY_NS(60);
  WRITE(LCD_BRIDGE_LATCH_PIN, LOW);
}

// Put a nibble on D4-D7 and pulse EN
void LCDSPIBridge::write4(const uint8_t nibble, const bool rs) {
  const uint8_t bits = beeper
    | (rs ? SR_RS : 0)
    | (TEST(nibble, 0) ? SR_D4 : 0)
    | (TEST(nibble, 1) ? SR_D5 : 0)
    | (TEST(nibble, 2) ? SR_D6 : 0)
    | (TEST(nibble, 3) ? SR_D7 : 0);
  latch(bits);
  latch(bits | SR_EN);
  latch(bits);
}

void LCDSPIBridge::send(const uint8_t value, const bool rs) {
  bridge_speed();
  write4(value >> 4, rs);
  write4(value & 0x0F, rs);
  DELAY_US(50);                     // Most operations take 37us
}

void LCDSPIBridge::begin(const uint8_t, const uint8_t rows) {
  bridge_begin();
  bridge_speed();

  // The pin is pulled high until now, which keeps the register's outputs off.
  // Load zeros and give the latch its first rising edge before leaving them on.
  // The edge needs the pin low first, so the outputs show what the register
  // powered up with for the moment between the next two lines.
  bridge_send(0);
  OUT_WRITE(LCD_BRIDGE_LATCH_PIN, LOW);
  WRITE(LCD_BRIDGE_LATCH_PIN, HIGH);
  DELAY_NS(60);
  WRITE(LCD_BRIDGE_LATCH_PIN, LOW);

  // Get the display to 8-bit mode from any state, then to 4-bit
  delay(50);
  write4(0x3, false); delay(5);
  write4(0x3, false); delay(5);
  write4(0x3, false); DELAY_US(150);
  write4(0x2, false); DELAY_US(150);

  command(rows > 1 ? 0x28 : 0x20);  // 4-bit, 2 or 1 line, 5x8 font
  command(0x0C);                    // Display on, no cursor
  clear();
  command(0x06);                    // Move right after each character
}

void LCDSPIBridge::command(const uint8_t value) {
  send(value, false);
  if (value < 0x04) delay(2);       // Clear and home take 1.52ms
}

size_t LCDSPIBridge::write(uint8_t value) {
  send(value, true);
  return 1;
}

void LCDSPIBridge::setCursor(const uint8_t col, const uint8_t row) {
  static const uint8_t row_address[] PROGMEM = { 0x00, 0x40, 0x14, 0x54 };
  command(0x80 | (pgm_read_byte(&row_address[row & 3]) + col));
}

void LCDSPIBridge::createChar(const uint8_t location, const uint8_t * const charmap) {
  command(0x40 | ((location & 0x7) << 3));
  for (uint8_t i = 0; i < 8; ++i) write(charmap[i]);
}

void LCDSPIBridge::buzz(const uint16_t duration, const uint16_t freq) {
  if (freq) {
    beeper = SR_BEEPER;
    bridge_speed();
    latch(beeper);
  }
  safe_delay(duration);
  if (freq) {
    beeper = 0;
    bridge_speed();
    latch(0);
  }
}

#endif // LCD_SPI_BRIDGE
