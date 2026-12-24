"""batan_servo.py - MicroPython (ESP32) driver for Batan B2122-class micro servos.

3-wire analog servo with an optional 4th feedback wire. Pulses come from the
ESP32's hardware PWM at 50 Hz, so they don't depend on your Python code's timing.

Angles are "logical" degrees 0..180 mapped linearly onto the pulse range
[min_us, max_us]. These servos' real travel is only about 120 degrees over
roughly 500-2500 us, so tune min_us/max_us for your unit. Defaults are
conservative (1000-2000 us); widen them in small steps and stop if the servo
buzzes or strains at an end.

Example:
    from batan_servo import BatanServo
    import time

    a = BatanServo(25)
    b = BatanServo(26)
    a.write(90); b.write(90)          # first command makes the servo jump here

    a.move_to(150, 90)                # 90 deg/s, non-blocking
    b.move_to(30, 45)
    while a.update() | b.update():    # call update() often; returns True while moving
        time.sleep_ms(5)              # your display / other work can go here instead

Wiring: servo signal -> GPIO, servo power from a separate 5 V supply (not the
ESP32 3V3 pin), grounds tied together, ~470-1000 uF capacitor across the servo
supply. Feedback wire: use an ADC1 pin (GPIO 32-39; ADC2 is unusable with WiFi)
and check its voltage first. The ESP32 ADC reads at most ~3.1 V, so use a voltage
divider if the wire swings higher.
"""

import time
from machine import Pin, PWM, ADC

try:
    from esp32 import RMT
except ImportError:
    RMT = None

_FREQ_HZ = 50
_PERIOD_US = 20000
_rmt_next = [0]            # next free RMT channel (the ESP32 has 8)


class BatanServo:
    def __init__(self, pin, min_us=1000, max_us=2000, feedback_pin=None, freq=_FREQ_HZ, backend="pwm"):
        """freq: PWM refresh rate in Hz. Leave at 50 unless you are experimenting;
        analog servos can run hot or buzz at higher rates.
        backend: "pwm" (default) is the plain PWM driver. On recent MicroPython every duty
        change blocks for about two periods (40 ms at 50 Hz). "auto" tries the ESP32's RMT
        peripheral instead, but that is untested and can hang, so it is not the default."""
        if min_us >= max_us:
            raise ValueError("min_us must be less than max_us")
        self._freq = int(freq)
        self._period_us = 1000000 // self._freq
        self._pin = pin
        self._min_us = min_us
        self._max_us = max_us
        self._pwm = None           # created on first command: no pulses at boot
        self._rmt = None
        self._ch = None
        self._last_us = -1
        self._use_rmt = (backend == "auto" and RMT is not None and self._freq == 50
                         and _rmt_next[0] < 8)
        self._current = 90.0       # last commanded logical angle
        self._target = 90.0
        self._speed = 0.0
        self._last = 0
        self._moving = False

        self._adc = None
        self._fb_cal = None        # (mv_at_min, mv_at_max)
        if feedback_pin is not None:
            self.attach_feedback(feedback_pin)

    # ---- pulse range -------------------------------------------------------
    @property
    def min_us(self):
        return self._min_us

    @property
    def max_us(self):
        return self._max_us

    def set_pulse_range(self, min_us, max_us):
        if min_us >= max_us:
            raise ValueError("min_us must be less than max_us")
        self._min_us = min_us
        self._max_us = max_us
        if self._pwm is not None or self._rmt is not None:
            self._last_us = -1
            self._output(self._current)

    # ---- output ------------------------------------------------------------
    def _angle_to_us(self, deg):
        if deg < 0:
            deg = 0
        elif deg > 180:
            deg = 180
        return self._min_us + (deg / 180.0) * (self._max_us - self._min_us)

    @property
    def backend(self):
        return "rmt" if self._rmt is not None else ("pwm" if self._pwm is not None else
                                                     ("rmt" if self._use_rmt else "pwm"))

    def _output_us(self, us):
        if self._use_rmt:
            try:
                n = int(us + 0.5)
                if n == self._last_us:
                    return
                if self._rmt is None:
                    if self._ch is None:
                        self._ch = _rmt_next[0]
                        _rmt_next[0] += 1
                    r = RMT(self._ch, pin=Pin(self._pin), clock_div=80)   # 1 tick = 1 us
                    r.loop(True)
                    self._rmt = r
                self._rmt.write_pulses((n, self._period_us - n), True)
                self._last_us = n
                return
            except Exception:
                self._use_rmt = False       # fall back to PWM
                self._rmt = None
        duty = min(65535, int(us * 65535 // self._period_us))
        if self._pwm is None:
            self._pwm = PWM(Pin(self._pin), freq=self._freq, duty_u16=duty)
        else:
            self._pwm.duty_u16(duty)

    def _output(self, deg):
        self._output_us(self._angle_to_us(deg))

    def write(self, deg):
        """Jump to a logical angle 0..180. The first call starts the pulses."""
        deg = max(0.0, min(180.0, float(deg)))
        self._current = self._target = deg
        self._moving = False
        self._output(deg)

    def write_us(self, us):
        """Set a raw pulse width, clamped to [min_us, max_us]."""
        us = max(self._min_us, min(self._max_us, us))
        self._current = self._target = 180.0 * (us - self._min_us) / (self._max_us - self._min_us)
        self._moving = False
        self._output_us(us)

    def detach(self):
        """Stop sending pulses (the servo goes limp) and release the pin."""
        if self._pwm is not None:
            self._pwm.deinit()
            self._pwm = None
        if self._rmt is not None:
            try:
                self._rmt.loop(False)
                self._rmt.deinit()
            except Exception:
                pass
            self._rmt = None
            self._last_us = -1
            Pin(self._pin, Pin.OUT, value=0)
        self._moving = False

    @property
    def angle(self):
        """Last commanded logical angle (not measured)."""
        return self._current

    @property
    def pulse_us(self):
        return self._angle_to_us(self._current)

    # ---- smooth, non-blocking motion --------------------------------------
    def move_to(self, deg, deg_per_sec):
        """Start moving toward `deg` at `deg_per_sec`. Call update() often.
        With no known start position (first command) or a speed <= 0, jumps."""
        deg = max(0.0, min(180.0, float(deg)))
        if (self._pwm is None and self._rmt is None) or deg_per_sec <= 0:
            self.write(deg)
            return
        self._target = deg
        self._speed = float(deg_per_sec)
        self._last = time.ticks_us()
        self._moving = self._target != self._current

    def update(self):
        """Advance the motion; returns True while still moving."""
        if not self._moving:
            return False
        now = time.ticks_us()
        dt = time.ticks_diff(now, self._last) / 1000000.0
        self._last = now
        step = self._speed * dt
        diff = self._target - self._current
        if abs(diff) <= step:
            self._current = self._target
            self._moving = False
        else:
            self._current += step if diff > 0 else -step
        self._output(self._current)
        return self._moving

    @property
    def is_moving(self):
        return self._moving

    def stop(self):
        """Freeze at the current commanded position."""
        self._moving = False
        self._target = self._current

    # ---- optional feedback wire -------------------------------------------
    def attach_feedback(self, pin):
        self._adc = ADC(Pin(pin))
        try:
            self._adc.atten(ADC.ATTN_11DB)
        except AttributeError:
            pass
        self._fb_cal = None

    def feedback_mv(self, samples=16):
        """Average feedback voltage in millivolts."""
        if self._adc is None:
            raise RuntimeError("no feedback pin attached")
        total = 0.0
        for _ in range(samples):
            try:
                total += self._adc.read_uv() / 1000.0   # calibrated (MicroPython 1.20+)
            except AttributeError:
                total += self._adc.read_u16() * 3300.0 / 65535.0   # rough fallback
            time.sleep_us(200)
        return total / samples

    def calibrate_feedback(self, settle_ms=700):
        """Drive to logical 0 and 180 (the ends of the configured pulse range),
        record the feedback voltage at each. Blocking. Returns True on success."""
        if self._adc is None:
            return False
        self.write(0)
        time.sleep_ms(settle_ms)
        mv_min = self.feedback_mv()
        self.write(180)
        time.sleep_ms(settle_ms)
        mv_max = self.feedback_mv()
        if abs(mv_max - mv_min) < 100:     # no usable signal: wiring or pin problem
            return False
        self._fb_cal = (mv_min, mv_max)
        return True

    def set_feedback_cal(self, mv_at_min, mv_at_max):
        """Restore a saved calibration (so you can skip calibrate_feedback())."""
        self._fb_cal = (mv_at_min, mv_at_max) if mv_at_min != mv_at_max else None

    @property
    def feedback_cal(self):
        return self._fb_cal

    def feedback_angle(self, samples=16):
        """Measured logical angle from feedback, or None if not calibrated."""
        if self._fb_cal is None:
            return None
        mv_min, mv_max = self._fb_cal
        a = 180.0 * (self.feedback_mv(samples) - mv_min) / (mv_max - mv_min)
        return max(0.0, min(180.0, a))