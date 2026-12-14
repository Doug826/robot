"""Bench test: step each motor channel through a few speeds, slowly.

Needs motor.py saved on the Pico. Open this file in Thonny and press Run
(it does not need saving to the Pico). Have the 12 V supply on, and the
wheels off the ground once motors are fitted.

Each step lasts 4 seconds. Put the meter on DC 20 V, red probe on the
channel's A screw (M1A or M2A) and black on its B screw (M1B or M2B), and
check the reading. With a 12.25 V supply, 25% should read about +3.1 V.
Pressing the e-stop during a step should drop the reading to 0.
Pressing Stop in Thonny stops both motors.
"""

import time

from motor import MAX_SPEED, Motor

STEP_S = 4
SUPPLY_V = 12.25  # measured at VB+/VB- on 2026-12-14

STEPS = [0.25, 0.5, -0.25, -0.5, 0]


def run(name, motor):
    for speed in STEPS:
        speed = max(-MAX_SPEED, min(MAX_SPEED, speed))
        print("%s at %+.0f%%: expect about %+.1f V, A light %s, B light %s" % (
            name, speed * 100, speed * SUPPLY_V,
            "on" if speed > 0 else "off", "on" if speed < 0 else "off"))
        motor.set(speed)
        time.sleep(STEP_S)
    motor.stop()


motors = [("Motor 1", Motor(2, 3)), ("Motor 2", Motor(4, 5))]
try:
    for name, motor in motors:
        run(name, motor)
    print("Done: both motors stopped.")
finally:
    for _, motor in motors:
        motor.stop()
