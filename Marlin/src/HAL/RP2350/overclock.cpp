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
#include "../platforms.h"

#ifdef __PLAT_RP2350__

#include "../../inc/MarlinConfig.h"

#if RP2350_OVERCLOCK

/**
 * Overclocking: a system clock above the RP2350's rated 150 MHz.
 *
 * The clock is chosen by the environment with 'board_build.f_cpu'. The Arduino core
 * switches to it at the start of main() and does nothing else, so the two things the
 * faster clock needs are done here, in a constructor that runs before main():
 *
 *  - The core voltage is raised above its 1.10V default. Above 1.30V the
 *    regulator's voltage limit is switched off first.
 *  - The flash chip's clock is the system clock divided down. The divider is
 *    raised so the flash clock stays at or below RP2350_FLASH_MAX_HZ.
 *
 * Erasing or programming flash puts the boot-time divider back, so flash writes
 * go through rp2350_flash_erase_program(), which sets it again.
 *
 * The peripheral clock (UART, SPI) needs nothing: when the SDK changes the system
 * clock it moves the peripherals to the 48MHz USB PLL.
 *
 * Default core voltage by clock:
 *
 *   up to  200  250  300  360 | 400  440  480 | 504  546  570  600  MHz
 *         1.15 1.20 1.25 1.30 | 1.35 1.40 1.50 | 1.60 1.70 1.80 1.90 V
 *
 * The last four come from https://stm32world.com/wiki/RP2350_Extreme_Overclock
 * (Arm cores, one board, room temperature, no heatsink): the highest clock that ran
 * a light load at each voltage was 540, 588, 612 and 636MHz, taken here 7% lower,
 * and 600MHz at 1.90V is the most that held under a real load. The others are
 * estimates between the 1.10V default and those figures. Nothing above 600MHz
 * has a default: 624MHz crashed under load on that board.
 *
 * The RISC-V cores use the same table. On that page they reached slightly higher
 * clocks than the Arm cores at every voltage, so the Arm figures are the safe ones.
 *
 * Optional build flags:
 *   -DRP2350_OVERCLOCK_VREG=VREG_VOLTAGE_1_25   Core voltage
 *   -DRP2350_FLASH_MAX_HZ=90000000              Highest flash clock
 */

#include <hardware/vreg.h>
#include <hardware/flash.h>
#include <hardware/sync.h>
#include <hardware/structs/qmi.h>
#include <pico/platform.h>

// The SDK's set_sys_clock_khz() panics at boot on a clock the PLL can't make exactly.
// This is the same search as its check_sys_clock_hz(), done at compile time.
constexpr bool pll_can_make(const uint32_t hz) {
  for (uint32_t fbdiv = 320; fbdiv >= 16; fbdiv--) {
    const uint64_t vco = uint64_t(fbdiv) * 12000000;    // 12MHz crystal, reference divider 1
    if (vco < 750000000 || vco > 1600000000) continue;
    for (uint32_t pd1 = 7; pd1 >= 1; pd1--)
      for (uint32_t pd2 = pd1; pd2 >= 1; pd2--)
        if (vco % (pd1 * pd2) == 0 && vco / (pd1 * pd2) == hz) return true;
  }
  return false;
}
static_assert(pll_can_make(F_CPU), "The RP2350 PLL can't make this f_cpu. Use (12MHz * N) / (A * B) with N = 63-133, A and B = 1-7.");

#ifndef RP2350_OVERCLOCK_VREG
  #if F_CPU <= 200000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_15
  #elif F_CPU <= 250000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_20
  #elif F_CPU <= 300000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_25
  #elif F_CPU <= 360000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_30
  #elif F_CPU <= 400000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_35
  #elif F_CPU <= 440000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_40
  #elif F_CPU <= 480000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_50
  #elif F_CPU <= 504000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_60
  #elif F_CPU <= 546000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_70
  #elif F_CPU <= 570000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_80
  #elif F_CPU <= 600000000
    #define RP2350_OVERCLOCK_VREG VREG_VOLTAGE_1_90
  #else
    #error "No default core voltage above 600MHz. Set RP2350_OVERCLOCK_VREG in the environment's build_flags."
  #endif
#endif

#ifndef RP2350_FLASH_MAX_HZ
  #define RP2350_FLASH_MAX_HZ 90000000
#endif

// Flash clock = system clock / divider. The read sample delay is in half system clock cycles.
constexpr uint32_t flash_clkdiv = _MAX(3U, (uint32_t(F_CPU) + (RP2350_FLASH_MAX_HZ) - 1) / (RP2350_FLASH_MAX_HZ)),
                   flash_rxdelay = flash_clkdiv <= 4 ? 2 : 4;
static_assert(flash_clkdiv <= 255, "RP2350_FLASH_MAX_HZ is too low.");

// The flash timing must not change under code running from flash, so these stay in RAM
#define SET_FLASH_TIMING() do{ \
    qmi_hw->m[0].timing = (qmi_hw->m[0].timing & ~(QMI_M0_TIMING_CLKDIV_BITS | QMI_M0_TIMING_RXDELAY_BITS)) \
                        | (flash_clkdiv << QMI_M0_TIMING_CLKDIV_LSB) | (flash_rxdelay << QMI_M0_TIMING_RXDELAY_LSB); \
    __compiler_memory_barrier(); \
  }while(0)

static void __no_inline_not_in_flash_func(set_flash_timing)() {
  const uint32_t intstate = save_and_disable_interrupts();
  SET_FLASH_TIMING();
  flash_flush_cache();
  restore_interrupts(intstate);
}

void __no_inline_not_in_flash_func(rp2350_flash_erase_program)(const uint32_t offset, const uint8_t * const data, const size_t erase_size, const size_t data_size) {
  flash_range_erase(offset, erase_size);
  flash_range_program(offset, data, data_size);
  SET_FLASH_TIMING();
}

// Runs before main(), while the clock is still 150MHz
__attribute__((constructor)) static void rp2350_overclock_prepare() {
  if (RP2350_OVERCLOCK_VREG > VREG_VOLTAGE_MAX) vreg_disable_voltage_limit();   // Needed above 1.30V
  vreg_set_voltage(RP2350_OVERCLOCK_VREG);
  busy_wait_at_least_cycles(150000 * 10);   // 10ms for the supply to settle
  set_flash_timing();
}

#endif // RP2350_OVERCLOCK
#endif // __PLAT_RP2350__
