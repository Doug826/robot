"""Motor control for the Cytron MDD3A driver, run on the Pico 2 (MicroPython).

Wiring (bench-tested 2026-12-14):
    GP2 (pin 4) -> M1A      GP4 (pin 6) -> M2A
    GP3 (pin 5) -> M1B      GP5 (pin 7) -> M2B
    GND (pin 3) -> MDD3A GND (MDD3A 5VO is not connected)

The MDD3A has two inputs per motor:
    A = PWM, B = low   -> the motor turns one way, speed set by the duty cycle
    A = low, B = PWM   -> it turns the other way
    A = low, B = low   -> no drive
Bench measurement with a 12.25 V supply: 25% duty gave 3.06 V across the
M1A/M1B outputs, 100% gave 12.25 V, and both inputs low gave 0 V.

Which motor is left and which is right is decided when the wheels go on.
"""

try:
    from machine import Pin, PWM
except ImportError:  # on the PC, tools/check.py supplies a stand-in
    Pin = PWM = None

PWM_FREQ_HZ = 1000   # bench-tested; Cytron's MDD3A page allows up to 20 kHz
FULL_DUTY = 65535    # duty_u16 value for always on

MAX_SPEED = 0.6      # the most power the firmware ever sends (0.6 = 60%)
ACCEL_PER_S = 2.0    # speed can rise by at most this much per second
WATCHDOG_S = 0.5     # stop if no command has arrived for this long


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class Motor:
    """One motor channel. Speed runs from -1 (full reverse) to 1 (full forward)."""

    def __init__(self, pin_a, pin_b):
        # Both pins are set low before PWM starts, so the motor starts stopped.
        self.a = PWM(Pin(pin_a, Pin.OUT, value=0))
        self.b = PWM(Pin(pin_b, Pin.OUT, value=0))
        for p in (self.a, self.b):
            p.freq(PWM_FREQ_HZ)
            p.duty_u16(0)

    def set(self, speed):
        speed = clamp(speed, -MAX_SPEED, MAX_SPEED)
        duty = int(abs(speed) * FULL_DUTY + 0.5)
        if speed > 0:
            self.b.duty_u16(0)
            self.a.duty_u16(duty)
        elif speed < 0:
            self.a.duty_u16(0)
            self.b.duty_u16(duty)
        else:
            self.a.duty_u16(0)
            self.b.duty_u16(0)

    def stop(self):
        self.set(0)


class Drive:
    """Two motors with a speed limit, an acceleration limit and a watchdog.

    Commands, one per line, speeds in percent:
        M <motor 1> <motor 2>   set both target speeds, e.g. "M 30 -30"
        S                       stop now
        P                       ping: keep the current targets running
        ?                       report target and actual speeds
    If no command arrives for WATCHDOG_S seconds, both motors stop.
    """

    def __init__(self, motors):
        self.motors = motors
        self.target = [0.0] * len(motors)
        self.speed = [0.0] * len(motors)
        self.last_command = None  # no command yet, so the watchdog holds it stopped
        self.stop()

    def stop(self):
        for i, m in enumerate(self.motors):
            self.target[i] = 0.0
            self.speed[i] = 0.0
            m.stop()

    def alive(self, now):
        return self.last_command is not None and now - self.last_command <= WATCHDOG_S

    def command(self, line, now):
        parts = line.split()
        if not parts:
            return ""
        op = parts[0].upper()
        if op == "M":
            if len(parts) != 1 + len(self.motors):
                return "ERR use: M <motor 1 %> <motor 2 %>"
            try:
                values = [float(p) for p in parts[1:]]
            except ValueError:
                return "ERR not a number"
            if any(v != v or v in (float("inf"), float("-inf")) for v in values):
                return "ERR not a number"
            self.target = [clamp(v / 100, -MAX_SPEED, MAX_SPEED) for v in values]
            self.last_command = now
            return "OK"
        if op == "S":
            self.stop()
            self.last_command = now
            return "OK"
        if op == "P":
            self.last_command = now
            return "OK"
        if op == "?":
            return "target %s speed %s" % (
                " ".join("%.0f" % (t * 100) for t in self.target),
                " ".join("%.0f" % (s * 100) for s in self.speed))
        return "ERR unknown command (use M, S, P or ?)"

    def update(self, now, dt):
        """Move each motor towards its target. Call this about 50 times a second."""
        if not self.alive(now):
            self.target = [0.0] * len(self.motors)
        step = ACCEL_PER_S * dt
        for i, m in enumerate(self.motors):
            s, t = self.speed[i], self.target[i]
            if s != 0 and (t == 0 or (t > 0) != (s > 0)):
                s = 0.0  # stopping or reversing: cut the power first
            if abs(t) <= abs(s):
                s = t    # slowing down happens at once
            else:
                s += clamp(t - s, -step, step)  # speeding up is limited
            self.speed[i] = s
            m.set(s)
