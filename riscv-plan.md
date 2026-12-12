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
- A firmware that resets every 4 s cannot be uploaded to the normal way. A script that keeps
  asking picotool to reboot it catches it in its USB window and puts it in the bootloader, so the BOOTSEL button was
  not needed.

### 3. Delay calibration: done 2026-12-12
- Measure the delay routine on the board (a temporary command timing `DELAY_US` and `DELAY_NS` against the timer).
- Check: 1 ms asked gives 1 ms within a few percent; short delays are not shorter than asked.
- Result (interrupts off, timed with the SDK timer): the loop is 3 cycles a pass, the same on every run, once its
  two instructions are full size and word aligned. As compressed instructions it measured 2 cycles on one run and
  3 on the next. With 3: 1 ms asked = 1.000035 ms, 10 us = 10.03 us, 1000 ns = 1033 ns and 100 ns = 107 ns, each
  including the test's own loop.

### 4. Timers, steps and interrupts: done 2026-12-12
- The stepper and temperature timers, critical sections and interrupt priorities go through the SDK, which handles
  interrupts differently on Hazard3. Nothing is expected to change in the code; it has to be seen working.
- Check (same methods as the Arm bench tests in `todo.md`): a 300 mm move at F6000 takes 3.70 s; step count and
  step rate correct by the edge-timing debug command; endstop interrupt fires; no lost steps at the highest rate the
  Arm build was tested at.

- Result, Pico 2, same test script on both builds (pulses counted on the X step
  pin's own pad by a temporary PIO counter, `D2351`; out and back at each rate):

  | Step rate asked | Pulses wanted | Arm counted | RISC-V counted | Arm move (s) | RISC-V move (s) |
  |---|---|---|---|---|---|
  | 16 kHz | 8000 | 8000 | 8000 | 0.731 | 0.729 |
  | 100 kHz | 16000 | 16000 | 16000 | 0.365 | 0.369 |
  | 200 kHz | 160000 | 160000 | 160000 | 1.015 | 1.012 |
  | 320 kHz | 160000 | 160000 | 160000 | 0.741 | 0.744 |
  | 640 kHz | 320000 | 320000 | 320000 | 0.931 | 0.883 |

  Each move time is the ideal time plus the same 0.165 s of command overhead on both builds; at 640 kHz both are
  held to the A4988 timing in the configuration (500 kHz). `G4 P2000` 2.005 s Arm, 2.004 s RISC-V. No code change
  was needed. Not done here: an endstop interrupt (pin interrupts are covered in step 5 by the PWM edge timing).

### 5. Peripherals, one pass each: done 2026-12-12, except the items listed
- ADC and MCU temperature, PWM (heater/fan pins, duty and frequency measured), UART0, USB serial with the emergency
  parser, servo pulses, SD card on hardware SPI, OLED on I2C, encoder, flash EEPROM (`M500`/`M501` across a reboot),
  watchdog reset.
- Check: each gives the result recorded for Arm in `todo.md`. Differences go in `todo.md` as findings.

- Result, Pico 2 with OLED, encoder and SD card wired, RISC-V build:
  - MCU temperature (ADC): 20.7 C (Arm at the start of its runs: 18.8 C).
  - PWM on GP28, timed on its own pad through a pin interrupt: 999 us period; 251, 502 and 753 us high at duty
    64, 128 and 192 of 255.
  - USB serial and emergency parser: `M410` sent 3 s into a 20 s move stopped it at X 14.85 (Arm 14.49).
  - SD card on hardware SPI: 16 files listed, the 3000-line file printed in 132.1 s and ended at X 75.00
    (Arm 131.9 s, X 75.00).
  - Flash EEPROM: `M500` stored 552 bytes; the changed `M92` value was still there after a restart; the card still
    listed after five flash writes.
  - Watchdog: `D100` (a forced hang) reset the board after 3.9 s and it came back up.
  - `M997` to the bootloader: works (used for every restart in these tests).
  - I2C OLED and encoder: the screen showed and the encoder worked, at 150 MHz and through the overclock runs
    to 300 MHz (seen by ellensp).
- Not done: UART0 (no adapter on the board now), servo pulses (the Pico 2 pins file has no servo pin), an endstop
  interrupt.
- No code change was needed in this step.

### 6. Speed: what software float costs: done 2026-12-13
- Measure on both builds: planner time per block, the highest step rate before the stepper interrupt overruns, and a
  short SD print with many small segments.
- Check: numbers recorded side by side. This decides what the documentation says the RISC-V build is good for.
- No optimisation in this step.

- Result, Pico 2, the same test script on four builds. Limits lifted so the
  processor is what is measured: `MINIMUM_STEPPER_PULSE_NS 100`, `MAXIMUM_STEPPER_RATE 5000000`, `M205 B0`
  (no low-buffer slowdown), acceleration 100000.

  | Build | Segments planned per second | 640 kHz move (s) | 960 kHz move (s) | 1280 kHz move (s) |
  |---|---|---|---|---|
  | Arm 150 MHz | 1100 | 0.477 | 0.485 | 0.536 |
  | RISC-V 150 MHz | 737 | 0.476 | 0.476 | 0.486 |
  | Arm 300 MHz | 1960 | 0.466 | 0.476 | 0.476 |
  | RISC-V 300 MHz | 1321 | 0.466 | 0.468 | 0.465 |

  - Segments: a file of 10000 moves of 0.1 mm at F60000 printed from the SD card (reading, parsing and planning
    each line), twice, both runs within 0.02 s. RISC-V plans 67% as many segments a second as Arm at the same clock.
    RISC-V at 300 MHz is faster than Arm at 150 MHz.
  - Step pulses: a 50 mm move at 200 mm/s with the steps per mm set for the rate; the pulse count on the pin was
    exact in all twelve runs (160000, 240000, 320000). On time is 0.48 s. Only Arm at 150 MHz ran late, at 1280 kHz
    (0.536 s). The stepper interrupt is integer code and is no slower on RISC-V.
  - Both end positions after the segment file were X 999.90 and 999.76 on every build (single-precision rounding
    of 10000 relative moves, the same on Arm and RISC-V).
- Not measured: planner time per block on its own, and a real sliced print.

### 7. Crash report (`POSTMORTEM_DEBUGGING`): done 2026-12-13
- Either a RISC-V exception handler in `HAL_MinSerial.cpp`, or a sanity error saying the option needs the Arm build.
- Check: with the option on, the RISC-V build either reports a forced fault or stops at compile time with a clear
  message. Decide which after looking at how much the handler takes.

- Result: a RISC-V handler in `HAL_MinSerial.cpp`. The shared handler is Arm only, so on RISC-V the HAL prints its
  own report from the SDK's exception frame: cause, PC (`mepc`), address (`mtval`), RA, SP, a0-a7, t0-t6. No
  backtrace. Then it restarts the board. Hooked: instruction misaligned / access fault / illegal, breakpoint, load
  and store misaligned / access fault.
- Run on the Pico 2, report read on UART0 (GP0 / GP1, FT232), `D451` fault tests:
  - `T4` (jump to 0xE0000000): `Cause: Instruction access fault`, `PC : 0xE0000000`, registers, then a restart.
  - `T1` (write to address 0): `Cause: Breakpoint`, `PC : 0x100067C4`. The disassembly shows the write itself
    (`sw zero,0(zero)`, which does not fault) followed by an `ebreak` at that address that GCC adds because the
    code is invalid.
  - `T2` (divide by zero) and `T3` (unaligned access) do not fault on RISC-V and answer `ok`.
  - The Arm build was run again after the change: `T1` still gives its full report.
- **Found: the SDK's `exception_set_exclusive_handler()` cannot be used on RISC-V.** Its check that the current
  handler is the default compares the handler with the first byte at `__unhandled_exception` (the `&` is missing),
  so it always fails and the firmware panics at start-up with USB up but nothing running. The handlers are written
  straight into `__riscv_exception_table` instead. A board in that state does not answer picotool; it needs BOOTSEL.

### 8. Other boards and sanity checks: done 2026-12-13
- Build the RISC-V environment for the RP2350B (`-D__PICO_RP2350A=0`), Core2350Boost and PicoBoost.
- Add sanity checks for anything found in steps 4-7 that does not work on RISC-V.
- Check: all three build; an unsupported option gives a named error, not a link failure.

- Result, all RISC-V builds:
  - PicoBoost (`RP2350_riscv`): full graphic LCD + SD + EEPROM + one servo + pins debugging builds.
  - Core2350Boost (`RP2350B_riscv`): 2 extruders + full graphic LCD + SD + EEPROM + 3 servos + pins debugging builds.
  - Pico 2, feature-heavy: S-curve acceleration, linear advance, input shaping X and Y, fast PWM fan, endstop
    interrupts, SD, OLED, EEPROM, MCU temperature, emergency parser, pins debugging, crash report. Builds, and run
    on the Pico 2: `G4 P3000` 3.01 s, a 300 mm move 3.71 s and 24000 steps, `M593` and `M900` report their
    settings, the card lists.
  - UART0 on RISC-V (GP0 / GP1, FT232, 250000 baud): answers `M115`, and carried the crash reports of step 7.
- No sanity check was needed: nothing was found that the RISC-V build does not support.
- Arm-only code met in the shared sources and why it does not matter here: the S-curve assembly in `stepper.cpp`
  has a C path; `SdFatUtil.cpp` free-RAM has a non-Arm path; `libs/softspi.h` is not used by this HAL.

### 9. Write-up: done 2026-12-13
- `HAL/RP2350/README.md` and `todo.md`: how to build it, what was tested, the speed figures, what is not supported.
- Check: every claim in the text traces to a recorded test.

- Result: `HAL/RP2350/README.md` written (chips and cores, environments, boards, how the HAL works, RISC-V figures,
  overclocking, pull-down erratum, 5 V). The 5 V statement was checked against the datasheet's pin table: GPIO26-29
  are analogue pads on the RP2350A and fault-tolerant pads on the RP2350B, where the analogue pads are GPIO40-47.

## Overclocking on RISC-V: done 2026-12-12

Env `RP2350_riscv_overclock` (300 MHz; `board_build.f_cpu` sets the speed), the same `overclock.cpp` and voltage
table as Arm, no code change. Run on the Pico 2 (OLED, encoder, SD card wired) at 200, 250 and 300 MHz with a
temporary read-out in `M115`, same result at each speed and the same as RISC-V at 150 MHz: `G4 P3000` 3.00 s, a 300 mm
move at F6000 3.70 s, 16 files listed, the 3000-line SD file printed in 131.9 s and ended at X 75.00, `M500` then
`M501` returned the stored value, the card still listed after five flash writes. Read-out: clk_sys 200000000 /
250000000 / 300000000, core voltage 1.15 / 1.20 / 1.25 V, flash divider 3 / 3 / 4 (unchanged after the flash
writes), clk_peri 48000000. MCU temperature 21, 23 and 24 C. Not done: above 300 MHz, a soak, the delay loop
re-measured at the higher clocks.

## Out of scope for now

- Making float maths faster on RISC-V.
- Upstream pull request and CI test entries; those come with the RP2350 HAL itself.

## Order and stopping points

Steps 1-3 are small and tell us whether it works at all. Step 4 is the one that can turn up real HAL work.
Step 6 can be done any time after step 4. Steps 7-9 are tidying.
