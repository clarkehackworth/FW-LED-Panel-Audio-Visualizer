#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Stream per-key colours to a Framework 16 RGB (ANSI) keyboard. Linux, no dependencies.

    key_stream.py info        show firmware support
    key_stream.py demo        moving waterfall until Ctrl+C
    key_stream.py bench       measure displayed frame rate
    key_stream.py selftest    check packet encoding, no keyboard needed

Protocol: see key_stream.h
"""
import colorsys
import glob
import math
import os
import select
import sys
import time

CMD, SHOW = 0x60, 0x80
INFO, INDEXED, RGB, PALETTE, RELEASE = range(5)
DATA_SIZE = 28

# Physical (x, y) of each LED: x 0-224 left to right, y 0-64 top to bottom.
# Copied from g_led_config in ansi/ansi.c, selftest compares them.
POSITIONS = [
    (11, 23), (0, 23), (57, 22), (41, 22), (73, 22), (25, 22), (121, 22), (89, 22),
    (105, 22), (82, 10), (114, 10), (66, 10), (50, 10), (34, 10), (98, 10), (18, 10),
    (2, 10), (130, 10), (56, 0), (40, 0), (72, 0), (24, 0), (88, 0), (10, 0),
    (104, 0), (0, 0), (120, 0), (38, 47), (22, 47), (54, 47), (5, 48), (70, 47),
    (1, 48), (86, 47), (0, 60), (102, 47), (30, 34), (62, 34), (7, 35), (94, 34),
    (110, 34), (46, 34), (13, 36), (78, 34), (1, 36), (8, 60), (38, 59), (54, 59),
    (174, 34), (126, 34), (142, 34), (158, 34), (190, 34), (205, 34), (202, 22), (219, 22),
    (223, 36), (185, 22), (137, 22), (153, 22), (169, 22), (162, 10), (194, 10), (178, 10),
    (209, 11), (222, 11), (181, 0), (136, 0), (168, 0), (146, 10), (199, 0), (186, 0),
    (213, 0), (224, 0), (152, 0), (166, 47), (118, 47), (134, 47), (150, 47), (182, 47),
    (197, 48), (202, 58), (203, 48), (217, 48), (150, 59), (108, 60), (121, 60), (134, 60),
    (166, 59), (183, 64), (202, 62), (220, 64), (222, 48), (22, 59), (70, 60), (83, 60),
    (95, 60),
]


def packet(op, start=0, count=0, data=b""):
    return bytes([CMD, op, start, count]) + bytes(data).ljust(DATA_SIZE, b"\0")


def packets(op, data, start=0, show=False):
    """Split data into packets. With show, the last one displays the frame."""
    width = 1 if op == INDEXED else 3
    step = DATA_SIZE // width
    total = len(data) // width
    out = []
    for i in range(0, total, step):
        n = min(step, total - i)
        flag = SHOW if show and i + n == total else 0
        out.append(packet(op | flag, start + i, n, data[i * width:(i + n) * width]))
    return out


def find_device():
    for path in sorted(glob.glob("/sys/class/hidraw/*")):
        with open(path + "/device/uevent") as f:
            if "HID_ID=0003:000032AC:00000012" not in f.read():
                continue
        with open(path + "/device/report_descriptor", "rb") as f:
            if f.read(3) == b"\x06\x60\xff":  # Usage page 0xFF60, raw HID
                return "/dev/" + os.path.basename(path)
    raise RuntimeError("Framework 16 ANSI keyboard not found")


class KeyStream:
    def __init__(self, path=None):
        self.fd = os.open(path or find_device(), os.O_RDWR | os.O_NONBLOCK)
        try:
            self.frames_drawn()
        except BaseException:
            os.close(self.fd)
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        try:
            self.send([packet(RELEASE)])
        finally:
            os.close(self.fd)

    def send(self, pkts):
        for p in pkts:
            os.write(self.fd, b"\0" + p)  # Leading 0: no report ID

    def frames_drawn(self):
        """Frames displayed so far (16 bit, wraps). Raises if unsupported."""
        self.send([packet(INFO)])
        deadline = time.monotonic() + 1
        while select.select([self.fd], [], [], max(0, deadline - time.monotonic()))[0]:
            r = os.read(self.fd, 32)
            if r[:4] == bytes([CMD, INFO, 1, len(POSITIONS)]):
                return r[4] | r[5] << 8
            if r[0] == 0xFF:  # VIA's reply to unknown commands
                break
        raise RuntimeError("This keyboard firmware does not support key streaming")

    def palette(self, colors, start=0, show=False):
        """colors: list of (r, g, b)"""
        self.send(packets(PALETTE, bytes(c for rgb in colors for c in rgb), start, show))

    def indexed(self, indices, start=0, show=True):
        self.send(packets(INDEXED, bytes(indices), start, show))

    def rgb(self, colors, start=0, show=True):
        self.send(packets(RGB, bytes(c for rgb in colors for c in rgb), start, show))


def rainbow():
    # Dark at 0, brightest at 255
    return [tuple(int(255 * c * (i / 255) ** 2) for c in colorsys.hsv_to_rgb(0.7 * (1 - i / 255), 1, 1)) for i in range(256)]


def waterfall(t):
    """Fake spectrum. Lower rows show older audio, so patterns fall."""
    out = []
    for x, y in POSITIONS:
        age = t - y / 64
        level = math.sin(x / 25 + age * 3) * math.sin(x / 60 - age * 2.3)
        out.append(int(255 * abs(level)))
    return out


def demo(kb, fps=30):
    kb.palette(rainbow())
    start = time.monotonic()
    frame = 0
    while True:
        kb.indexed(waterfall(frame / fps))
        frame += 1
        time.sleep(max(0, start + frame / fps - time.monotonic()))


def bench(kb, seconds=5):
    kb.palette(rainbow())
    tests = [("indexed", fps) for fps in (30, 60, 0)] + [("rgb", fps) for fps in (30, 0)]
    colors = rainbow()
    for name, fps in tests:
        before = kb.frames_drawn()
        start = time.monotonic()
        sent = 0
        while (now := time.monotonic()) - start < seconds:
            level = waterfall(now)
            kb.indexed(level) if name == "indexed" else kb.rgb([colors[v] for v in level])
            sent += 1
            if fps:
                time.sleep(max(0, start + sent / fps - time.monotonic()))
        shown = (kb.frames_drawn() - before) & 0xFFFF
        took = time.monotonic() - start
        print(f"{name:8} target {fps or 'max':>3}: sent {sent / took:5.1f} fps, displayed {shown / took:5.1f} fps")


def selftest():
    import re
    frame = packets(INDEXED, bytes(range(97)), show=True)
    assert [len(p) for p in frame] == [32] * 4
    assert [(p[1], p[2], p[3]) for p in frame] == [(1, 0, 28), (1, 28, 28), (1, 56, 28), (0x81, 84, 13)]
    assert b"".join(p[4:4 + p[3]] for p in frame) == bytes(range(97))
    frame = packets(RGB, bytes(97 * 3), show=True)
    assert len(frame) == 11 and frame[-1][1:4] == bytes([0x82, 90, 7])
    pal = packets(PALETTE, bytes(256 * 3))
    assert len(pal) == 29 and pal[-1][1:4] == bytes([3, 252, 4])
    ansi_c = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ansi", "ansi.c")
    if os.path.exists(ansi_c):  # Missing when this file is copied into another project
        with open(ansi_c) as f:
            table = f.read().split("LED Index to Physical Position")[1]
        assert POSITIONS == [(int(x), int(y)) for x, y in re.findall(r"\{\s*(\d+),\s*(\d+)\s*\}, // LED", table)]
    assert all(0 <= v <= 255 for t in range(50) for v in waterfall(t / 7))
    print("ok")


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) == 2 else ""
    if mode == "selftest":
        selftest()
    elif mode in ("info", "demo", "bench"):
        try:
            with KeyStream() as kb:
                if mode == "info":
                    print("Key streaming supported,", len(POSITIONS), "LEDs")
                else:
                    {"demo": demo, "bench": bench}[mode](kb)
        except KeyboardInterrupt:
            pass
        except (OSError, RuntimeError) as e:
            sys.exit(str(e))
    else:
        sys.exit(__doc__)
