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

#include "../../inc/MarlinConfigPre.h"

#if ENABLED(POSTMORTEM_DEBUGGING)

#include "../shared/MinSerial.h"

#include <hardware/exception.h>

static void TXBegin() {
  #if SERIAL_PORT == -1
    USBSerial.begin(BAUDRATE);
  #elif SERIAL_PORT == 0
    MSerial0.begin(BAUDRATE);
  #elif SERIAL_PORT == 1
    MSerial1.begin(BAUDRATE);
  #endif
}

static void TX(char b) {
  #if SERIAL_PORT == -1
    USBSerial
  #elif SERIAL_PORT == 0
    MSerial0
  #elif SERIAL_PORT == 1
    MSerial1
  #endif
  .write(b);
}

#ifdef __riscv

  /**
   * RISC-V cores: the shared fault handler (cpu_exception/exception_arm.cpp) is for Arm,
   * so the report is made here. The SDK's exception entry has pushed the caller-saved
   * registers (t0-t2 at 4, a0-a7 at 16, t3-t6 at 48, in a 64 byte frame), left the
   * interrupted code's ra in mscratch, and calls the handler for the cause from its table.
   * There is no backtrace.
   */

  #include <hardware/riscv.h>
  #include <hardware/watchdog.h>
  #include <pico/time.h>

  extern "C" void riscv_fault_report(const uint32_t * const frame) {
    static const char * const causestr[] = {
      "Instruction misaligned", "Instruction access fault", "Illegal instruction", "Breakpoint",
      "Load misaligned", "Load access fault", "Store misaligned", "Store access fault"
    };
    const uint32_t cause = riscv_read_csr(mcause), pc = riscv_read_csr(mepc),
                   addr = riscv_read_csr(mtval), ra = riscv_read_csr(mscratch);

    MinSerial::init();
    MinSerial::TX("\n\n## Software Fault detected ##\n");
    MinSerial::TX("Cause: "); MinSerial::TX(cause < COUNT(causestr) ? causestr[cause] : "Unknown"); MinSerial::TX('\n');
    MinSerial::TX("PC   : "); MinSerial::TXHex(pc);   MinSerial::TX('\n');
    MinSerial::TX("Addr : "); MinSerial::TXHex(addr); MinSerial::TX('\n');
    MinSerial::TX("RA   : "); MinSerial::TXHex(ra);   MinSerial::TX('\n');
    MinSerial::TX("SP   : "); MinSerial::TXHex(uint32_t(frame) + 64); MinSerial::TX('\n');
    for (uint8_t i = 0; i < 8; i++) {
      MinSerial::TX("A"); MinSerial::TXDigit(i); MinSerial::TX("   : "); MinSerial::TXHex(frame[4 + i]); MinSerial::TX('\n');
    }
    for (uint8_t i = 0; i < 7; i++) {
      MinSerial::TX("T"); MinSerial::TXDigit(i); MinSerial::TX("   : "); MinSerial::TXHex(frame[i < 3 ? 1 + i : 9 + i]); MinSerial::TX('\n');
    }

    busy_wait_ms(100);          // Let the UART finish
    watchdog_reboot(0, 0, 1);
    for (;;) { /* until the reset */ }
  }

  extern "C" exception_handler_t __riscv_exception_table[];
  #define riscv_exception_table __riscv_exception_table

  // Pass the SDK's register frame on
  __attribute__((naked)) static void riscv_fault_entry() { __asm__ volatile("mv a0, sp\n j riscv_fault_report"); }

  void install_min_serial() {
    HAL_min_serial_init = &TXBegin;
    HAL_min_serial_out = &TX;

    // The faults that mean a crash. A breakpoint is one of them: with no debugger attached it is
    // the trap GCC emits for code it knows is invalid. Environment calls are left alone.
    // The handlers go straight into the SDK's table (it is in RAM). exception_set_exclusive_handler()
    // can't be used: on RISC-V its check of the current handler always fails and it panics.
    static const exception_number faults[] = {
      INSTR_ALIGN_EXCEPTION, INSTR_FAULT_EXCEPTION, INSTR_ILLEGAL_EXCEPTION, EBREAK_EXCEPTION,
      LOAD_ALIGN_EXCEPTION, LOAD_FAULT_EXCEPTION, STORE_ALIGN_EXCEPTION, STORE_FAULT_EXCEPTION
    };
    for (const exception_number f : faults) riscv_exception_table[f] = riscv_fault_entry;
  }

#else // Arm cores

  extern "C" void CommonHandler_ASM();

  void install_min_serial() {
    HAL_min_serial_init = &TXBegin;
    HAL_min_serial_out = &TX;

    // Route faults to Marlin's handler. The SDK keeps its vector table in RAM and names the
    // vectors differently from CMSIS, so the handler is installed here and not by symbol name.
    // MemManage, BusFault and UsageFault are not enabled, so they all arrive as a HardFault.
    exception_set_exclusive_handler(HARDFAULT_EXCEPTION, CommonHandler_ASM);
  }

#endif

#endif // POSTMORTEM_DEBUGGING
#endif // __PLAT_RP2350__
