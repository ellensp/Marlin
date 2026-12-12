# RP2350 RISC-V build: plan

Goal: Marlin running on the RP2350's two Hazard3 RISC-V cores at the standard 150 MHz, built from the same HAL
(`HAL/RP2350`) as the Arm build. A second environment, not a second HAL.

## What is already known (probe builds, 2026-12-12, all reverted)

- The platform has the target: `board_build.mcu = rp2350-riscv` switches to a RISC-V toolchain (GCC 15.1,
  `-march=rv32imac_zicsr_zifencei_zba_zbb_zbs_zbkb -mabi=ilp32`). It installed and ran here.
- With a stand-in short-delay routine in `HAL/shared/Delay.h`, these configurations **build** and produce a UF2:
  - the default configuration (162 kB, against 136 kB for Arm)
  - SD card + OLED + encoder + EEPROM + pins debugging + emergency parser + MCU temperature (240 kB)
- Two things stop a build:
  1. `HAL/shared/Delay.h`: no branch for RISC-V ("Unsupported MCU architecture").
  2. `HAL/RP2350/HAL_MinSerial.cpp` (`POSTMORTEM_DEBUGGING`): uses the Arm hard-fault exception.
- No floating-point unit: the flags have no `f`, so all float maths is software. The Arm build uses the FPU.
- Nothing has run on a board.

## Steps

Each step is one commit and leaves the Arm build unchanged. A step is done when its check passes.

### 1. Environment and delay routine: done 2026-12-12
- Add `[env:RP2350_riscv]` (extends `env:RP2350`, `board_build.mcu = rp2350-riscv`).
- Add a RISC-V branch to `HAL/shared/Delay.h`: `DELAY_CYCLES`, `DELAY_CYCLES_VAR`, `DELAY_US`, with a counted loop
  whose cycles per pass are known for Hazard3.
- Check: default configuration builds for `RP2350_riscv`; `RP2350` still builds; the two Arm `.bin` files before and
  after are identical.
- Result: both build. The Arm `.bin` before and after differs in 5 bytes, the build time.

### 2. First boot: done 2026-12-12
- Flash the Pico 2 over USB (picotool) and talk to it.
- Check: `M115` answers, `G4 P3000` takes 3.00 s, `M997` reaches the bootloader and an Arm image flashes again
  afterwards (so the board can always be brought back).
- Risk here: the RP2350 chooses the core type from the image. If it will not start a RISC-V image, stop and find out
  why before going on.
- Result: the Pico 2 starts the RISC-V image as flashed by picotool; no setting needed. `M115` answers,
  `G4 P3000` 3.00 s, a 300 mm move at F6000 3.70 s and 24000 steps (same as Arm), five restarts through `M997`
  all came up, and Arm then RISC-V flashed over each other with a normal upload.
- **Found: interrupts were never enabled.** The first build printed its settings and was reset by the watchdog every
  4 s. `sei()` and `hal.isr_on()` passed 0 to `restore_interrupts()`: on Arm 0 is "enabled" (PRIMASK), on RISC-V it
  is "disabled" (mstatus MIE). `isr_state()` tested the Arm bit too. Fixed in `HAL.h` with `ISR_STATE_ENABLED` and
  `ISR_STATE_IS_ON()`.
- A firmware that resets every 4 s cannot be uploaded to the normal way. `~/claude-temp/rp2350-riscv/toboot.sh`
  catches it in its USB window and puts it in the bootloader, so the BOOTSEL button was not needed.

### 3. Delay calibration: done 2026-12-12
- Measure the delay routine on the board (a temporary command timing `DELAY_US` and `DELAY_NS` against the timer).
- Check: 1 ms asked gives 1 ms within a few percent; short delays are not shorter than asked.
- Result (interrupts off, timed with the SDK timer): the loop is 3 cycles a pass, the same on every run, once its
  two instructions are full size and word aligned. As compressed instructions it measured 2 cycles on one run and
  3 on the next. With 3: 1 ms asked = 1.000035 ms, 10 us = 10.03 us, 1000 ns = 1033 ns and 100 ns = 107 ns, each
  including the test's own loop.

### 4. Timers, steps and interrupts
- The stepper and temperature timers, critical sections and interrupt priorities go through the SDK, which handles
  interrupts differently on Hazard3. Nothing is expected to change in the code; it has to be seen working.
- Check (same methods as the Arm bench tests in `todo.md`): a 300 mm move at F6000 takes 3.70 s; step count and
  step rate correct by the edge-timing debug command; endstop interrupt fires; no lost steps at the highest rate the
  Arm build was tested at.

### 5. Peripherals, one pass each
- ADC and MCU temperature, PWM (heater/fan pins, duty and frequency measured), UART0, USB serial with the emergency
  parser, servo pulses, SD card on hardware SPI, OLED on I2C, encoder, flash EEPROM (`M500`/`M501` across a reboot),
  watchdog reset.
- Check: each gives the result recorded for Arm in `todo.md`. Differences go in `todo.md` as findings.

### 6. Speed: what software float costs
- Measure on both builds: planner time per block, the highest step rate before the stepper interrupt overruns, and a
  short SD print with many small segments.
- Check: numbers recorded side by side. This decides what the documentation says the RISC-V build is good for.
- No optimisation in this step.

### 7. Crash report (`POSTMORTEM_DEBUGGING`)
- Either a RISC-V exception handler in `HAL_MinSerial.cpp`, or a sanity error saying the option needs the Arm build.
- Check: with the option on, the RISC-V build either reports a forced fault or stops at compile time with a clear
  message. Decide which after looking at how much the handler takes.

### 8. Other boards and sanity checks
- Build the RISC-V environment for the RP2350B (`-D__PICO_RP2350A=0`), Core2350Boost and PicoBoost.
- Add sanity checks for anything found in steps 4-7 that does not work on RISC-V.
- Check: all three build; an unsupported option gives a named error, not a link failure.

### 9. Write-up
- `HAL/RP2350/README.md` and `todo.md`: how to build it, what was tested, the speed figures, what is not supported.
- Check: every claim in the text traces to a recorded test.

## Out of scope for now

- Overclocking the RISC-V cores. `overclock.cpp` is written for both, but its voltage table is from Arm figures.
- Making float maths faster on RISC-V.
- Upstream pull request and CI test entries; those come with the RP2350 HAL itself.

## Order and stopping points

Steps 1-3 are small and tell us whether it works at all. Step 4 is the one that can turn up real HAL work.
Step 6 can be done any time after step 4. Steps 7-9 are tidying.
