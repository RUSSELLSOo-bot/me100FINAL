# screen.py - Feather ESP32-S3 TFT built-in screen (ST7789 240x135). Save to the board.
# Use:  from screen import Screen
#       scr = Screen()
#       scr.show("123.4 g")
import time, framebuf
from machine import Pin, SPI


class Screen:
    def __init__(self):
        Pin(21, Pin.OUT, value=1)  # screen power
        time.sleep_ms(200)         # cold boot: let the screen's power settle first
        self.spi = SPI(1, 40_000_000, sck=Pin(36), mosi=Pin(35))
        self.cs, self.dc = Pin(7, Pin.OUT, value=1), Pin(39, Pin.OUT)
        rst = Pin(40, Pin.OUT)
        rst(0); time.sleep_ms(50); rst(1); time.sleep_ms(150)
        self.cmd(0x01); time.sleep_ms(150)  # software reset too
        self.cmd(0x11); time.sleep_ms(120)
        self.cmd(0x3A, b"\x55"); self.cmd(0x36, b"\x60"); self.cmd(0x21); self.cmd(0x29)
        self.cmd(0x2A, b"\x00\x28\x01\x17"); self.cmd(0x2B, b"\x00\x35\x00\xbb")  # 240x135
        Pin(45, Pin.OUT, value=1)  # backlight
        self.buf = bytearray(240 * 135 * 2)
        self.fb = framebuf.FrameBuffer(self.buf, 240, 135, framebuf.RGB565)
        self.small = framebuf.FrameBuffer(bytearray(240), 240, 8, framebuf.MONO_HLSB)  # 1 line

    def cmd(self, c, d=None):
        self.cs(0); self.dc(0); self.spi.write(bytes([c]))
        if d: self.dc(1); self.spi.write(d)
        self.cs(1)

    def show(self, s, size=None):  # "\n" starts a new line
        # size None = auto: 3 for up to 5 lines (10 chars each),
        #                   2 for up to 7 lines (15 chars), else 1 (30 chars)
        lines = str(s).split("\n")
        if size is None:
            size = 3 if len(lines) <= 5 else 2 if len(lines) <= 7 else 1
        self.fb.fill(0)
        y0 = max(0, (135 - len(lines) * 9 * size) // 2)  # 9 px per line: 8 font + 1 gap
        for i, line in enumerate(lines):
            line = line[:240 // (8 * size)]          # what fits across the screen
            self.small.fill(0); self.small.text(line, 0, 0, 1)
            for y in range(8):
                for x in range(len(line) * 8):
                    if self.small.pixel(x, y):
                        self.fb.fill_rect(x * size, y0 + (i * 9 + y) * size,
                                          size, size, 0xFFFF)
        self.cmd(0x2C, self.buf)
