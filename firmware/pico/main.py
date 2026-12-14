"""Pico 2 main program: drive both motors from commands sent over USB serial.

Save this file and motor.py to the Pico (in Thonny: File > Save as >
Raspberry Pi Pico). Press Run in Thonny to start it there; away from
Thonny it starts by itself whenever the Pico powers up.

Type commands in the Thonny Shell while it runs (speeds in percent):
    M 30 0     motor 1 at 30% one way, motor 2 stopped
    M -30 0    motor 1 at 30% the other way
    S          stop
    ?          show target and actual speeds
The motors stop half a second after the last command (the watchdog), so a
person typing will see each command run only briefly. The Pi will send
commands many times a second.

The onboard LED is on while commands keep arriving. Pressing Stop in Thonny
stops the motors before the program ends.
"""

import select
import sys
import time

from machine import Pin

from motor import Drive, Motor

LOOP_S = 0.02        # update the motors 50 times a second
MAX_LINE = 64        # longer lines are thrown away


def main():
    led = Pin("LED", Pin.OUT, value=0)
    drive = Drive([Motor(2, 3), Motor(4, 5)])  # outputs start at zero
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)

    line = ""
    now = 0.0  # seconds since start, added up so it never wraps
    prev = time.ticks_ms()
    print("motor control ready")
    try:
        while True:
            while poll.poll(0):
                ch = sys.stdin.read(1)
                if ch in ("\r", "\n"):
                    reply = drive.command(line, now) if len(line) <= MAX_LINE else "ERR too long"
                    if reply:
                        print(reply)
                    line = ""
                else:
                    line += ch
                    if len(line) > MAX_LINE + 1:
                        line = line[-(MAX_LINE + 1):]

            tick = time.ticks_ms()
            dt = time.ticks_diff(tick, prev) / 1000
            prev = tick
            now += dt
            drive.update(now, min(dt, 0.1))  # a stall never allows a big jump
            led.value(1 if drive.alive(now) else 0)
            time.sleep(LOOP_S)
    finally:
        drive.stop()
        led.value(0)


main()
