# Pico 2 motor firmware

MicroPython for the Raspberry Pi Pico 2, which drives the two wheel motors through the Cytron MDD3A.

| File | What it does |
|---|---|
| `motor.py` | Motor and drive control: speed limit, acceleration limit and watchdog |
| `main.py` | Runs at power-up and takes speed commands over USB serial |
| `bench_test.py` | Steps each channel through a few speeds so you can check them with a meter |

## Wiring (bench-tested 2026-12-14)

| Pico 2 | MDD3A |
|---|---|
| pin 3, GND | GND |
| pin 4, GP2 | M1A |
| pin 5, GP3 | M1B |
| pin 6, GP4 | M2A |
| pin 7, GP5 | M2B |

MDD3A 5VO is not connected; the Pico is powered over USB. Motor power is 12 V on VB+ and VB-, through the 5 A fuse and the e-stop.

## Put it on the Pico (Thonny, on the PC)

1. Plug the Pico in over USB and open Thonny. Press the red Stop button.
2. Open `firmware/pico/motor.py`, then File > Save as > Raspberry Pi Pico, and save it as `motor.py`.
3. Do the same with `main.py`, saved as `main.py` (this replaces the old LED blink program).
4. With `main.py` still open, press the green Run button. The Shell should print `motor control ready`. (It also starts by itself whenever the Pico powers up without Thonny.)

## Commands

Type in the Thonny Shell while `main.py` runs. Speeds are in percent; the firmware never goes above 60%.

| Command | Effect |
|---|---|
| `M 30 0` | motor 1 at 30% one way, motor 2 stopped |
| `M -30 0` | motor 1 at 30% the other way |
| `S` | stop |
| `?` | show target and actual speeds |

The motors stop half a second after the last command, so a typed command only runs for a moment: you will see the M1A light flash and the onboard LED blink. That is the watchdog doing its job. The Pi will send commands many times a second.

## Bench test

Wheels off the ground once motors are fitted. Open `bench_test.py` in Thonny and press Run (it needs `motor.py` saved on the Pico). It runs each motor at +25%, +50%, -25%, -50% and stop, four seconds each, and prints the voltage to expect across the A and B screws. Press the e-stop during a step: the reading should drop to 0.

Run `python tools/check.py` on the PC to test the control logic without any hardware.
