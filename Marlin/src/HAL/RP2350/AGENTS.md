# AGENTS.md — RP2350 HAL

Working notes and conventions for the **RP2350 HAL** folder (`Marlin/src/HAL/RP2350/`). Overview, environments, boards and measured figures are in `README.md` in this folder.

## Build & Test Loop

Validate with `mftest` (it regenerates `Marlin/Configuration.h` per target, which raw `pio run -e` does not do reliably):

```bash
cd "$(git rev-parse --show-toplevel)"
buildroot/bin/mftest -t RP2350 -n1 -y            # Raspberry Pi Pico 2, default configuration
buildroot/bin/mftest -t RP2350 -n2 -y            # EEPROM, MCU temperature, fast PWM, endstop interrupts, M43, crash report
```

`buildroot/tests/RP2350/` is the test folder for this HAL and `RP2350` is in the CI matrix (`.github/workflows/ci-build-tests.yml`). The other environments in `ini/raspberrypi.ini` have no test folder:

| Environment | Chip | Cores |
|---|---|---|
| `RP2350` | RP2350A | Arm |
| `RP2350B` | RP2350B | Arm |
| `RP2350_riscv` | RP2350A | RISC-V |
| `RP2350B_riscv` | RP2350B | RISC-V |
| `RP2350_overclock` | RP2350A | Arm, clock set by `board_build.f_cpu` |
| `RP2350_riscv_overclock` | RP2350A | RISC-V, clock set by `board_build.f_cpu` |

A change to this HAL should build for an Arm and a RISC-V environment, and for an RP2350B board (`BOARD_CORE2350BOOST` with `RP2350B`) when it touches pin counts, ADC or PWM.

> After editing `pinsDebug.h` (or any file reached only through `#include HAL_PATH(...)`), PlatformIO does not recompile the file that includes it. Delete the stale object (`M43.cpp.o`) from the build directory, or clean the environment.

## Framework / Platform Integration (upstream, not vendored)

The core is the upstream [Arduino-Pico core](https://arduino-pico.readthedocs.io/) (earlephilhower), which wraps the Raspberry Pi **Pico SDK** and TinyUSB, through `platform = https://github.com/maxgerhardt/platform-raspberrypi.git` with `board_build.core = earlephilhower`. Nothing is vendored. The compile guard is `-D__PLAT_RP2350__` (set in `raspberrypi.ini` `build_flags`); all HAL sources are guarded by `#ifdef __PLAT_RP2350__`.

This is a separate HAL from `HAL/RP2040`, not a variant of it. A fix made in one does not reach the other.

### Gotchas that are not obvious from the source

1. **Two chip packages, chosen by the environment.** RP2350A: 30 GPIO, ADC on GPIO26-29. RP2350B: 48 GPIO, ADC on GPIO40-47. The core takes the package from `PICO_RP2350A`, which the generic board derives from `-D__PICO_RP2350A=0|1`. Use the core's `__GPIOCNT` and `__FIRSTANALOGGPIO` for pin counts. Do not use the variant's own `NUM_DIGITAL_PINS` / `NUM_ANALOG_INPUTS`: the generic variant gives the RP2350A's values for both chips, so `HAL.h` redefines them.

2. **Two kinds of core, one HAL.** The Arm (Cortex-M33) and RISC-V (Hazard3) builds share every file. Core-specific code is guarded by `#ifdef __riscv`. Three places differ:
   - **Interrupt state.** `save_and_disable_interrupts()` returns PRIMASK on Arm (bit 0 set = masked) and `mstatus` on RISC-V (bit 3 set = enabled). Never pass a literal `0` to `restore_interrupts()` to mean "enable": use `ISR_STATE_ENABLED` and `ISR_STATE_IS_ON()` (`HAL.h`).
   - **Short delays.** `HAL/shared/Delay.h` has a RISC-V branch: a counted loop of 3 cycles a pass, measured, kept word aligned and uncompressed so its timing does not change.
   - **Crash report.** `HAL_MinSerial.cpp`: Arm uses the shared `CommonHandler_ASM`; RISC-V has its own report from the SDK's exception frame, with no backtrace.

3. **The SDK's `exception_set_exclusive_handler()` panics on RISC-V.** Its check of the current handler is wrong there, so the firmware stops at start-up with USB enumerated and nothing running. Write `__riscv_exception_table` directly, as `HAL_MinSerial.cpp` does.

4. **No floating point unit on the RISC-V cores.** Float maths is software there. Keep float out of interrupt code.

5. **Timers.** Marlin owns TIMER1 (the SDK keeps TIMER0), runs it at 12MHz from the crystal, and uses two of its alarms for the Stepper and Temperature interrupts (`timers.h`, `timers.cpp`). It does not change with the system clock.

6. **Marlin runs on one core.** Unlike `HAL/RP2040`, there is no ADC task on the second core: the ADC is read from the Temperature interrupt. The watchdog is refreshed by the main loop each time that interrupt has delivered new readings, so a firmware whose interrupts never start is reset every 4 seconds.

7. **Overclocking is done before `main()`.** With `board_build.f_cpu` above 150MHz the core only switches the PLL. `overclock.cpp` raises the core voltage and the flash clock divider in a constructor that runs first, and flash writes go through `rp2350_flash_erase_program()`, which puts the divider back. Code that changes the flash timing must be in RAM (`__no_inline_not_in_flash_func`).

8. **`Serial` is USB-CDC, not a UART.** `MSerial0` / `MSerial1` are UART0 / UART1 and `MSerial2` is USB (`MarlinSerial.h`). `SERIAL_PORT` and the other port options take `-1..1`. UART pins are set in `initVariant()`, before any `begin()`, from `SERIAL0_TX_PIN` / `SERIAL0_RX_PIN` and `SERIAL1_TX_PIN` / `SERIAL1_RX_PIN`.

9. **SPI and I2C need their settings applied.** `SPI.begin()` alone leaves the SPI block uninitialized and the first transfer then waits forever: call `SPI.beginTransaction()` once after it. `Wire` has no `begin(sda, scl)`: use `setSDA()` / `setSCL()`, then `begin()`. `Wire` is I2C0 and `Wire1` is I2C1, and a pin of the other controller is refused with a panic.

10. **EEPROM backend is per-board.** `eeprom/eeprom_flash.cpp` (`FLASH_EEPROM_EMULATION`) writes the last flash sector, `PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE`; `eeprom/eeprom_wired.cpp` is `USE_WIRED_EEPROM`. A board's pins file must choose one.

11. **`M997` reboots into the USB bootloader** (`reset_usb_boot`), and `freeMemory()` uses the linker's `__StackLimit`, as on RP2040.

12. **Internal pull-downs are unreliable** (erratum RP2350-E9): an internal pull-down may not pull a pin low. Do not depend on `SET_INPUT_PULLDOWN` without an external resistor.

## Conventions

- All HAL source is guarded by `#ifdef __PLAT_RP2350__` (defined by `ini/raspberrypi.ini`, not by the core).
- Keep HAL changes in `Marlin/src/HAL/RP2350/` and board pin changes in `Marlin/src/pins/rp2350/`. Environments go in `ini/raspberrypi.ini`.
- A pin number is its GPIO number. A board for the RP2350B must refuse an RP2350A build (see `pins_CORE2350BOOST.h`).
- The framework is upstream Arduino-Pico: do not vendor or patch it in-repo; if a core fix is needed, report upstream or keep it in the HAL.

## Related

- `README.md` in this folder — chips, cores, environments, boards and measured figures.
- `Marlin/src/HAL/RP2040/AGENTS.md` — the RP2040 HAL, same core, different HAL.
- `Marlin/src/HAL/shared/` — shared HAL APIs (`eeprom_api`, `Delay.h`, `MinSerial`) this HAL reuses.
- Upstream: <https://arduino-pico.readthedocs.io/en/latest/platformio.html>.
