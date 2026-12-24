# main.py - runs on boot. The servos move one at a time (A, then B) on a smooth minimum-jerk
# profile. The eyes stay centered, and blink while the servos are sitting still.
#
# Needs on the board: batan_servo.py and st7735.py (centers.json is optional). Save this file to
# the board as main.py. At boot it waits a few seconds so you can still press Stop in Thonny.
#
# Servo commands take about 40 ms each on this MicroPython version, so nothing is drawn while a
# servo is moving: the screen only changes during the pauses.

import time
import json
from machine import Pin, SPI
from st7735 import ST7735, rgb, BLACK
from batan_servo import BatanServo

# ---- hardware ---------------------------------------------------------------
BAUD = 20_000_000    # drop to 10_000_000 if the picture glitches
ROTATION = 1         # landscape, 160x128
BGR = False          # set True if the blues come out orange/red

spi = SPI(2, baudrate=BAUD, polarity=0, phase=0,
          sck=Pin(18), mosi=Pin(23), miso=Pin(19))
tft = ST7735(spi, cs=Pin(5, Pin.OUT, value=1), dc=Pin(21, Pin.OUT),
             rst=Pin(22, Pin.OUT), rotation=ROTATION, bgr=BGR)
W, H = tft.width, tft.height

# ---- look ---------------------------------------------------------------------
EYE_HW = 16          # eye half-width in pixels
EYE_HH = 24          # eye half-height in pixels
EYE_GAP = 34         # eye centers are this far left/right of screen center
GAZE_SHIFT = 14      # max sideways shift in pixels at gaze = +-1
CY = H // 2

# Glow layers drawn outermost first: (grow_px, color)
LAYERS = (
    (8, rgb(0, 10, 36)),
    (6, rgb(0, 28, 84)),
    (4, rgb(0, 58, 148)),
    (2, rgb(20, 112, 226)),
    (0, rgb(80, 190, 255)),     # core
)
HIGHLIGHT = rgb(200, 238, 255)  # small bright center
GAZE_MAX_DEG = 30               # servo degrees from center that map to gaze = 1

_cap_tables = {}


def _cap(r):
    """Half-width offsets for a rounded end of radius r (cached)."""
    t = _cap_tables.get(r)
    if t is None:
        t = [int((r * r - d * d) ** 0.5) for d in range(r + 1)]
        _cap_tables[r] = t
    return t


_hook = None     # called now and then while drawing, so the servos keep getting commands


def rrect(cx, cy, hw, hh, color):
    """Filled rounded rectangle (fully rounded ends), centered at cx, cy."""
    if hw < 1 or hh < 1:
        return
    r = hw if hw < hh else hh
    tbl = _cap(r)
    flat = hh - r
    for dy in range(-hh, hh + 1):
        a = dy if dy >= 0 else -dy
        w = hw if a <= flat else hw - r + tbl[a - flat]
        tft.hline(cx - w, cy + dy, 2 * w + 1, color)
        if _hook is not None and (dy & 7) == 0:
            _hook()


def eye(cx, hw, hh):
    for grow, color in LAYERS:
        rrect(cx, CY, hw + grow, hh + grow, color)
    if hh > 10:
        rrect(cx, CY - hh // 4, max(2, hw // 3), max(2, hh // 4), HIGHLIGHT)


def draw(gaze, openness=1.0):
    """Render one frame and send it to the screen."""
    gaze = max(-1.0, min(1.0, gaze))
    hh = max(2, int(EYE_HH * openness))
    shift = int(gaze * GAZE_SHIFT)
    # The eye on the far side of the turn gets a little narrower for depth.
    hw_left = EYE_HW - int(3 * max(0.0, gaze))
    hw_right = EYE_HW - int(3 * max(0.0, -gaze))
    tft.fill(BLACK)
    eye(W // 2 - EYE_GAP + shift, hw_left, hh)
    eye(W // 2 + EYE_GAP + shift, hw_right, hh)
    if _hook is not None:
        _hook()
    tft.show()
    if _hook is not None:
        _hook()


def gaze_from_angle(servo_angle):
    """Map a servo angle (90 = center) to gaze -1..+1 for the later hookup."""
    return max(-1.0, min(1.0, (servo_angle - 90) / GAZE_MAX_DEG))






# ======================= sequence =======================
# ---- settings -------------------------------------------------------------
PIN_A = 25
PIN_B = 26
CENTER_A = 90.0         # overridden by centers.json if it exists
CENTER_B = 90.0

PAN_DEG = 20.0          # total sweep per servo, logical degrees, centered on its center
MOVE_S = 1.2            # seconds each move takes
HOLD_S = 3.8            # pause after each move (so a move starts about every 5 s)
BLINK_AFTER_S = 1.0     # blink this long after a move ends
REVERSE_A = False       # True to flip servo A's direction
REVERSE_B = False
START_DELAY_S = 3       # wait at boot (lets you interrupt from Thonny)
# ---------------------------------------------------------------------------

HALF = PAN_DEG / 2.0

try:
    with open("centers.json") as f:
        _c = json.load(f)
    CENTER_A = float(_c.get("A", CENTER_A))
    CENTER_B = float(_c.get("B", CENTER_B))
except (OSError, ValueError):
    pass


def minjerk(s):
    if s <= 0.0:
        return 0.0
    if s >= 1.0:
        return 1.0
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s))


servo_a = BatanServo(PIN_A, backend="pwm")
servo_b = BatanServo(PIN_B, backend="pwm")


def move(servo, center, reverse, a, b):
    """Smooth move from offset a to offset b (logical degrees from center)."""
    sign = -1.0 if reverse else 1.0
    t0 = time.ticks_ms()
    while True:
        el = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
        p = a + (b - a) * minjerk(el / MOVE_S)
        servo.write(center + sign * p)          # each write takes ~40 ms
        if el >= MOVE_S:
            break
    servo.write(center + sign * b)


def blink():
    for k in (0.7, 0.35, 0.1, 0.35, 0.7, 1.0):
        draw(0.0, k)


def pause_and_blink():
    time.sleep_ms(int(BLINK_AFTER_S * 1000))
    blink()
    rest = HOLD_S - BLINK_AFTER_S - 0.3
    if rest > 0:
        time.sleep_ms(int(rest * 1000))


def pan(servo, center, reverse):
    move(servo, center, reverse, 0.0, HALF)
    pause_and_blink()
    move(servo, center, reverse, HALF, -HALF)
    pause_and_blink()
    move(servo, center, reverse, -HALF, 0.0)
    pause_and_blink()


def main():
    time.sleep(START_DELAY_S)
    draw(0.0)
    servo_a.write(CENTER_A)
    servo_b.write(CENTER_B)
    time.sleep_ms(800)
    try:
        while True:
            pan(servo_a, CENTER_A, REVERSE_A)
            pan(servo_b, CENTER_B, REVERSE_B)
    except KeyboardInterrupt:
        pass
    finally:
        servo_a.write(CENTER_A)
        servo_b.write(CENTER_B)
        time.sleep_ms(500)
        servo_a.detach()
        servo_b.detach()
        tft.fill(0)
        tft.show()


main()