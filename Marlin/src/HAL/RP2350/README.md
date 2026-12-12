# RP2350 Hardware Interface

HAL for the Raspberry Pi RP2350 (Raspberry Pi Pico 2 and other RP2350 boards), on the
[Arduino-Pico](https://github.com/earlephilhower/arduino-pico) core and the Pico SDK.

## Chips and cores

The RP2350 comes in two packages, and each has two kinds of processor core. One image runs on one kind of core.

| | RP2350A | RP2350B |
|---|---|---|
| GPIO | 30 (GPIO0-29) | 48 (GPIO0-47) |
| Analog inputs | GPIO26-29 | GPIO40-47 |

- **Arm cores** (two Cortex-M33, with a floating point unit).
- **RISC-V cores** (two Hazard3, no floating point unit).

The chip starts whichever image is in flash. Both kinds are flashed the same way, and one can be flashed over the other.

## Environments

| Environment | Chip | Cores | Clock |
|---|---|---|---|
| `RP2350` | RP2350A | Arm | 150MHz |
| `RP2350B` | RP2350B | Arm | 150MHz |
| `RP2350_riscv` | RP2350A | RISC-V | 150MHz |
| `RP2350B_riscv` | RP2350B | RISC-V | 150MHz |
| `RP2350_overclock` | RP2350A | Arm | 300MHz (set by `board_build.f_cpu`) |
| `RP2350_riscv_overclock` | RP2350A | RISC-V | 300MHz (set by `board_build.f_cpu`) |

The environments are in `ini/raspberrypi.ini`. The chip package comes from the environment (`-D__PICO_RP2350A=0`
for the RP2350B), so a board with an RP2350B must be built with a `RP2350B` environment.

## Boards

| `MOTHERBOARD` | Board |
|---|---|
| `BOARD_RP2350` | Generic RP2350 test board |
| `BOARD_RASPBERRY_PI_PICO2` | Raspberry Pi Pico 2 |
| `BOARD_PICOBOOST` | PicoBoost: a Pico 2 under a RAMPS 1.4 |
| `BOARD_CORE2350BOOST` | Core2350Boost: a Waveshare Core2350B (RP2350B) under a RAMPS 1.4 |

## How it works

- **Timers.** The RP2350 has two timer blocks. The SDK keeps TIMER0. Marlin runs TIMER1 at 12MHz and drives the
  Stepper and Temperature interrupts from two of its alarms. The timer counts crystal cycles, so it does not change
  with the system clock.
- **PWM.** Hardware PWM slices; GPIO n is on slice (n / 2) mod 8, and GPIO32-47 are on slices 8-11.
- **ADC.** Read from the Temperature interrupt: the input is selected on one tick and converted on the next.
- **EEPROM.** Emulated in the last flash sector (`FLASH_EEPROM_EMULATION`, 4K).
- **Serial.** USB is `SERIAL_PORT -1`. UART0 and UART1 are ports 0 and 1; a pins file can choose their pins with
  `SERIAL0_TX_PIN` / `SERIAL0_RX_PIN` and `SERIAL1_TX_PIN` / `SERIAL1_RX_PIN`.
- **SD card.** Hardware SPI on the core's default SPI0 pins (GPIO16 MISO, 17 CS, 18 SCK, 19 MOSI), or software
  SPI with `SOFTWARE_SPI`.
- **`M997`** restarts the chip in its USB bootloader.
- **`M43`** (`PINS_DEBUGGING`) shows what each GPIO is routed to: `Input` / `Output` with the pull, or the
  peripheral and signal (`I2C0 SDA`, `SPI0 SCK`, `UART1 TX`, `PWM6A 1000Hz 50%`, `PIO0`, `USB`).

## RISC-V cores

The same HAL, boards and pins files. Measured on a Raspberry Pi Pico 2, the same test on both builds:

| | Arm 150MHz | RISC-V 150MHz | Arm 300MHz | RISC-V 300MHz |
|---|---|---|---|---|
| Short segments read from SD and planned, per second | 1100 | 737 | 1960 | 1321 |
| 1280kHz of step pulses, a 0.48s move | 0.536s | 0.486s | 0.476s | 0.465s |

- Planning uses floating point, which the RISC-V cores do in software: about two thirds of the Arm rate at the
  same clock. It matters for prints made of very many short segments.
- The Stepper interrupt is integer code. Step counts were exact on both, to 1280kHz.
- `POSTMORTEM_DEBUGGING` reports the cause, PC, fault address and registers on RISC-V. The backtrace is Arm only.
- Dividing by zero does not fault on the RISC-V cores.

## Overclocking

`RP2350_overclock` and `RP2350_riscv_overclock` run the chip above its rated 150MHz. Change `board_build.f_cpu`
for another speed; the notes above those environments in `ini/raspberrypi.ini` give the range and what is set for
each speed. Before the clock changes, Marlin raises the core voltage and slows the flash clock (`overclock.cpp`).

This is outside the datasheet. Every overclocked build prints a warning, and a second one above 360MHz, where the
core voltage goes past the regulator's 1.30V limit.

## Things to know

- **Internal pull-downs.** On current RP2350 chips (erratum RP2350-E9) an internal pull-down does not reliably
  pull a pin low. Use an external resistor of 8.2k or less where a pull-down is needed.
- **5V.** GPIO that are not analog inputs take 5V while the chip is powered. Analog-capable GPIO (26-29 on the
  RP2350A, 40-47 on the RP2350B) are 3.3V only.
