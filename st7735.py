"""st7735.py - minimal ST7735R driver for the Adafruit 1.8" 128x160 TFT (MicroPython, ESP32).

Draws into an in-memory RGB565 frame buffer (MicroPython's built-in framebuf),
then show() pushes the whole frame to the screen over SPI. Because it subclasses
framebuf.FrameBuffer you get fill(), pixel(), line(), hline(), vline(), rect(),
fill_rect(), text() (8x8 font), scroll() and blit() for free.

Colors: use rgb(r, g, b) or the constants below. rgb() returns the color
byte-swapped, because the screen wants big-endian RGB565 and framebuf stores
little-endian; this lets show() send the buffer as-is with no per-pixel work.
Don't mix in plain RGB565 numbers from elsewhere.

Memory: the frame buffer is 128*160*2 = 40,960 bytes in one block. Create the
display early in your program, before the heap gets fragmented.
"""

import time
import framebuf
from ustruct import pack


def rgb(r, g, b):
    """8-bit r, g, b -> byte-swapped RGB565 (see module docstring)."""
    c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return ((c & 0xFF) << 8) | (c >> 8)


BLACK = rgb(0, 0, 0)
WHITE = rgb(255, 255, 255)
RED = rgb(255, 0, 0)
GREEN = rgb(0, 255, 0)
BLUE = rgb(0, 0, 255)
YELLOW = rgb(255, 255, 0)
CYAN = rgb(0, 255, 255)
MAGENTA = rgb(255, 0, 255)
ORANGE = rgb(255, 128, 0)
GRAY = rgb(128, 128, 128)

# MADCTL values for rotation 0..3 (portrait, landscape, portrait flipped, landscape flipped)
_MADCTL = (0xC0, 0xA0, 0x00, 0x60)

# Standard ST7735R init sequence (same as Adafruit's, "black tab" panel)
_INIT = (
    (0x11, b"", 150),                          # sleep out
    (0xB1, b"\x01\x2c\x2d", 0),                # frame rate control (normal)
    (0xB2, b"\x01\x2c\x2d", 0),                # frame rate control (idle)
    (0xB3, b"\x01\x2c\x2d\x01\x2c\x2d", 0),    # frame rate control (partial)
    (0xB4, b"\x07", 0),                        # display inversion control
    (0xC0, b"\xa2\x02\x84", 0),                # power control 1
    (0xC1, b"\xc5", 0),                        # power control 2
    (0xC2, b"\x0a\x00", 0),                    # power control 3
    (0xC3, b"\x8a\x2a", 0),                    # power control 4
    (0xC4, b"\x8a\xee", 0),                    # power control 5
    (0xC5, b"\x0e", 0),                        # VCOM control
    (0x20, b"", 0),                            # inversion off
    (0x3A, b"\x05", 0),                        # 16 bits per pixel
    (0xE0, b"\x02\x1c\x07\x12\x37\x32\x29\x2d\x29\x25\x2b\x39\x00\x01\x03\x10", 0),  # gamma +
    (0xE1, b"\x03\x1d\x07\x06\x2e\x2c\x29\x2d\x2e\x2e\x37\x3f\x00\x00\x02\x10", 0),  # gamma -
    (0x13, b"", 10),                           # normal display mode
    (0x29, b"", 100),                          # display on
)


class ST7735(framebuf.FrameBuffer):
    def __init__(self, spi, cs, dc, rst, rotation=0, bgr=False, x_off=0, y_off=0):
        """spi: machine.SPI; cs, dc, rst: machine.Pin objects set as outputs.
        rotation: 0..3. bgr: set True if red and blue come out swapped.
        x_off, y_off: pixel offsets, only needed if the image is shifted
        (some panel variants use 2, 1)."""
        self.spi = spi
        self.cs = cs
        self.dc = dc
        self.rst = rst
        w, h = (128, 160) if rotation in (0, 2) else (160, 128)
        self.width = w
        self.height = h
        self._xo = x_off
        self._yo = y_off
        self._buf = bytearray(w * h * 2)
        super().__init__(self._buf, w, h, framebuf.RGB565)

        self.cs(1)
        self.rst(1)
        time.sleep_ms(10)
        self.rst(0)
        time.sleep_ms(20)
        self.rst(1)
        time.sleep_ms(150)
        self._cmd(0x01)                         # software reset
        time.sleep_ms(150)
        for cmd, data, delay in _INIT:
            self._cmd(cmd, data)
            if delay:
                time.sleep_ms(delay)
        madctl = _MADCTL[rotation % 4] | (0x08 if bgr else 0x00)
        self._cmd(0x36, bytes([madctl]))
        self.fill(BLACK)
        self.show()

    def _cmd(self, cmd, data=b""):
        self.cs(0)
        self.dc(0)
        self.spi.write(bytes([cmd]))
        if data:
            self.dc(1)
            self.spi.write(data)
        self.cs(1)

    def show(self):
        """Push the whole frame buffer to the screen."""
        x0, y0 = self._xo, self._yo
        self._cmd(0x2A, pack(">HH", x0, x0 + self.width - 1))    # column range
        self._cmd(0x2B, pack(">HH", y0, y0 + self.height - 1))   # row range
        self.cs(0)
        self.dc(0)
        self.spi.write(b"\x2c")                                  # memory write
        self.dc(1)
        self.spi.write(self._buf)
        self.cs(1)