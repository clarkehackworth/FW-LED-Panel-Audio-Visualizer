#!/usr/bin/env python3
"""
Framework LED Matrix Audio Visualizer
======================================
Captures system audio playback and streams real-time FFT bar-graph data to
one or two Framework LED matrix panels, and optionally the RGB keyboard.

Requires custom firmware built with firmware/setup.sh.

Platform support:
  Linux  — auto-detects PipeWire tap sources (e.g. "Easy Effects Sink",
               "Equalizer (Speakers)") for system audio capture
  Windows — auto-detects default output device via WASAPI loopback
               (set audio.wasapi_loopback: false in config to use mic instead)

Usage:
    python3 audio_viz.py [--config config.yaml] [options]
    python3 audio_viz.py --list-devices   # show audio devices and exit
    python3 audio_viz.py --left /dev/ttyACM0 --right /dev/ttyACM1
    python3 audio_viz.py --list-devices   # Windows: look for OUTPUT device names

Keyboard output (keyboard: section in config.yaml) needs the key_stream firmware;
its protocol is in key_stream.py. See README.md for the styles and settings.

Protocol (custom panel firmware commands):
    SetEQConfig [0x32 0xAC 0x1D <flags> <fade_min>]
        flags bit 0: 0=bars extend left-to-right, 1=right-to-left
        flags bit 1: 0=low-freq at top row, 1=low-freq at bottom row
        fade_min: brightness at bar tip (0-255, default 60)
    DisplayEQ   [0x32 0xAC 0x21 <h0..h33> <p0..p33> <b0..b33>]
        h_i: bar length     0-9 cols  (one bar per row, 34 bars total)
        p_i: peak dot       0=none, 1-9=col position from bar base
        b_i: peak brightness 0-255, nibble-packed (optional, default 255)
"""

from __future__ import annotations

import argparse

import colorsys

import os

import queue

import re

import sys

import threading

import time

from contextlib import contextmanager

from pathlib import Path

from typing import Optional

import numpy as np

import serial
import serial.tools.list_ports

import sounddevice as sd

import yaml

import key_stream


# ---------------------------------------------------------------------------
# PortAudio/ALSA error suppression
# ---------------------------------------------------------------------------
# PortAudio writes error messages directly to C-level stderr (fd 2) via
# vfprintf(stderr, ...), which bypasses Python's sys.stderr entirely.
# We must redirect at the raw file descriptor level using os.dup2.
#
# _stderr_lock serializes all fd-2 redirections across threads.  Without it,
# two concurrent _suppress_stderr() calls (e.g. a probe thread + a main-thread
# device switch) race to restore the original fd, corrupting the fd table and
# eventually crashing PortAudio.

_stderr_lock = threading.Lock()

@contextmanager
def _suppress_stderr():
    """Silence PortAudio/ALSA errors at the C-level stderr (fd 2)."""
    with _stderr_lock:
        devnull_fd = os.open(os.devnull, os.O_WRONLY)
        old_fd2 = os.dup(2)
        try:
            os.dup2(devnull_fd, 2)
            yield
        finally:
            os.dup2(old_fd2, 2)
            os.close(devnull_fd)
            os.close(old_fd2)


# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------

PANEL_USB_VID = 0x32AC
PANEL_USB_PID = 0x0020

MAGIC = bytes([0x32, 0xAC])
CMD_SET_EQ_CONFIG = 0x1D
CMD_DISPLAY_EQ = 0x21

PANEL_WIDTH = 9    # firmware cols — bar height axis, 0-9 (physical top-bottom)
PANEL_HEIGHT = 34  # firmware rows — frequency band axis, 0-33 (physical right-left)
NUM_BANDS = PANEL_HEIGHT   # one frequency band per firmware row
BAR_MAX   = PANEL_WIDTH    # max bar height value sent to firmware


def _find_panel_ports() -> list[str]:
    """Return sorted serial port paths for connected Framework LED Matrix panels."""
    return sorted(
        p.device for p in serial.tools.list_ports.comports()
        if p.vid == PANEL_USB_VID and p.pid == PANEL_USB_PID
    )


# ---------------------------------------------------------------------------
# Panel
# ---------------------------------------------------------------------------

class Panel:
    """Manages the serial connection and protocol for a single LED panel."""

    def __init__(self, port: str, flags: int, fade_min: int) -> None:
        self.port = port
        self._configured_port = port  # original port from config; tried first on reconnect
        # flags bit 0: 0=left-to-right, 1=right-to-left
        # flags bit 1: 0=low-freq at top, 1=low-freq at bottom
        self._flags = flags & 0x03
        self._fade_min = max(0, min(255, fade_min))
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def _send_config(self) -> None:
        cfg_cmd = MAGIC + bytes([CMD_SET_EQ_CONFIG, self._flags, self._fade_min])
        for attempt in range(3):
            try:
                self._ser.write(cfg_cmd)
                self._ser.in_waiting  # force read-check
                break
            except serial.SerialException as exc:
                if attempt < 2:
                    print(f"  Warning: config write to {self.port} attempt {attempt+1} failed: {exc} — retrying…")
                    self._ser.reset_input_buffer()
                    self._ser.reset_output_buffer()
                else:
                    print(f"  Warning: config write to {self.port} failed after 3 attempts: {exc}")

    def connect(self) -> None:
        # Close any stale handle before (re)opening
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = serial.Serial(self.port, 115200, timeout=0.1, write_timeout=2.0)
        self._ser.reset_input_buffer()
        self._ser.reset_output_buffer()
        self._send_config()
        ext = "right-to-left" if self._flags & 0x01 else "left-to-right"
        freq = "bottom" if self._flags & 0x02 else "top"
        print(f"  Panel {self.port}: connected (bars {ext}, low-freq at {freq})")
        self._connected = True

    def try_reconnect(self, available_ports: list[str]) -> bool:
        """Attempt to reconnect, preferring the originally configured port.

        *available_ports* should exclude ports already claimed by other panels.
        Returns True on success.
        """
        candidates = []
        if self._configured_port in available_ports:
            candidates.append(self._configured_port)
        candidates += [p for p in available_ports if p not in candidates]
        for port in candidates:
            try:
                self.port = port
                self.connect()
                return True
            except serial.SerialException:
                self._connected = False
        return False

    @staticmethod
    def _pack_nibbles(values: list[int]) -> bytes:
        """Pack NUM_BANDS values (0-15 each) into 17 bytes, low nibble first."""
        arr = np.array(values[:NUM_BANDS], dtype=np.uint8) & 0x0F
        return (arr[0::2] | (arr[1::2] << 4)).tobytes()

    def send_eq(self, heights: list[int], peaks: list[int], peak_brightness: list[int]) -> None:
        if not self._connected:
            return  # skip until reconnect succeeds
        h = [max(0, min(BAR_MAX, v)) for v in heights[:NUM_BANDS]]
        p = [max(0, min(BAR_MAX, v)) for v in peaks[:NUM_BANDS]]
        # Convert brightness 0-255 → nibble 0-15; firmware decodes as nibble * 17
        b = [max(0, min(15, v // 17)) for v in peak_brightness[:NUM_BANDS]]
        # Pad to exactly 34 values then nibble-pack → 17 bytes each (54 bytes total)
        h += [0] * (NUM_BANDS - len(h))
        p += [0] * (NUM_BANDS - len(p))
        b += [0] * (NUM_BANDS - len(b))
        cmd = MAGIC + bytes([CMD_DISPLAY_EQ]) + self._pack_nibbles(h) + self._pack_nibbles(p) + self._pack_nibbles(b)
        with self._lock:
            if self._ser and self._ser.is_open:
                # Retry up to 3 times on timeout; mark disconnected on persistent failure
                for attempt in range(3):
                    try:
                        self._ser.write(cmd)
                        break
                    except serial.SerialException as exc:
                        if attempt < 2:
                            print(f"  Warning: serial write to {self.port} attempt {attempt+1} failed: {exc} — retrying…")
                            time.sleep(0.05)  # brief pause before retry
                        else:
                            print(f"  Panel {self.port} lost — will attempt reconnect…")
                            self._connected = False

    def close(self) -> None:
        self._connected = False
        if self._ser and self._ser.is_open:
            self._ser.close()


# ---------------------------------------------------------------------------
# Keyboard
# ---------------------------------------------------------------------------

KEY_ROWS = 6
KEY_COLS = 15   # approximate; key rows are staggered
KEY_DEPTH = 8   # peak positions from where a mirror bar starts to its far end
KEY_COLORS = 224          # palette entries for the rainbow; the rest are white shades for peaks
KEY_IDLE_LEVEL = 0.02     # below this everywhere counts as silence
KEY_IDLE_SECONDS = 3.0


class KeyboardOutput:
    """Shows the spectrum on a Framework 16 RGB keyboard with key_stream firmware.

    "mirror" continues the LED panels: each row is a group of bands, with left
    channel bars growing from the far left edge toward the center and right channel
    bars from the far right. It uses one colour, bright at the edge and fading to
    the bar tip. "scroll" has the same layout and colour, but shows loudness as
    brightness: new audio appears at both edges and moves in to the center.
    Direction "outward" reverses both, so they start in the center.
    The other styles have bass on the left: "waterfall" puts the newest
    audio on the top row and scrolls it down; "bars" rises from the bottom row.
    "mirror" and "bars" also show a falling peak key above each bar.
    After a few silent seconds it stops sending, and the firmware returns to the
    keyboard's normal lighting.
    """

    def __init__(self, style: str, fall_seconds: float, fps: int, color: str = "color",
                 cycle_seconds: float = 20.0, fade_min: int = 60, freq_start: str = "top",
                 scale: float = 1.0, peaks: Optional[tuple[int, float, float]] = None,
                 peak_brightness: int = 255, direction: str = "inward",
                 color_hex: str = "#ffffff", brightness: int = 255) -> None:
        """peaks: (hold_frames, fall_speed, fade_speed) in panel units, or None for no peaks."""
        if style not in ("mirror", "scroll", "waterfall", "bars"):
            raise ValueError(f"keyboard.style must be 'mirror', 'scroll', 'waterfall' or 'bars', not {style!r}")
        if color not in ("color", "cycle"):
            raise ValueError(f"keyboard.color must be 'color' or 'cycle', not {color!r}")
        # Unquoted, YAML reads #ff8800 as a comment and 112233 as a number
        if not isinstance(color_hex, str) or not re.fullmatch(r"#?[0-9a-fA-F]{6}", color_hex):
            raise ValueError(f"keyboard.color_hex must be quoted, like \"#ff8800\", not {color_hex!r}")
        if freq_start not in ("top", "bottom"):
            raise ValueError(f"keyboard.freq_start must be 'top' or 'bottom', not {freq_start!r}")
        if direction not in ("inward", "outward"):
            raise ValueError(f"keyboard.direction must be 'inward' or 'outward', not {direction!r}")
        if cycle_seconds <= 0:
            raise ValueError("keyboard.cycle_seconds must be above 0")
        self._style = style
        self._color = color
        self._rgb = tuple(c / 255 for c in bytes.fromhex(color_hex.lstrip("#")))
        self._cycle_seconds = cycle_seconds
        self._cycle_start: Optional[float] = None    # time of the first frame
        self._brightness = max(0, min(255, brightness)) / 255
        self._fade_min = max(0, min(255, fade_min)) / 255
        self._history = np.zeros((max(KEY_ROWS, round(fall_seconds * fps)), KEY_COLS))
        xy = np.array(key_stream.POSITIONS)
        self._col = np.rint(xy[:, 0] / 224 * (KEY_COLS - 1)).astype(int)
        self._row = np.rint(xy[:, 1] / 64 * (KEY_ROWS - 1)).astype(int)  # 0 = top
        self._age = self._row * (len(self._history) - 1) // (KEY_ROWS - 1)
        self._is_left = xy[:, 0] < 112
        self._depth = np.where(self._is_left, xy[:, 0], 224 - xy[:, 0]) / 112  # 0 = edge, 1 = center
        if direction == "outward":
            self._depth = 1 - self._depth   # 0 is always where bars start
        self._band_row = self._row if freq_start == "top" else KEY_ROWS - 1 - self._row
        self._side_history = np.zeros((len(self._history), 2, KEY_ROWS))  # newest first; left, right
        self._side_age = np.rint(self._depth * (len(self._history) - 1)).astype(int)
        self._scale = scale

        # _peak_led[bar][position] = the one LED that shows a peak there. Rows are
        # staggered, so use the nearest key instead of requiring an exact column.
        self._peak_tracker: Optional[PeakTracker] = None
        if peaks is not None and style in ("mirror", "bars"):
            if style == "mirror":   # bars: 6 left rows, then 6 right rows
                self._peak_led = np.array([[
                    self._nearest((self._is_left == left) & (self._band_row == row),
                                  self._depth - i / (KEY_DEPTH - 1))
                    for i in range(KEY_DEPTH)] for left in (True, False) for row in range(KEY_ROWS)])
            else:
                self._peak_led = np.array([[
                    self._nearest(self._row == KEY_ROWS - 1 - i, xy[:, 0] / 224 - col / (KEY_COLS - 1))
                    for i in range(KEY_ROWS)] for col in range(KEY_COLS)])
            hold, fall, fade = peaks
            bars, steps = self._peak_led.shape
            self._peak_tracker = PeakTracker(bars, hold, fall * steps / BAR_MAX, fade, peak_brightness)
        self._last_sound = 0.0
        self._kb: Optional[key_stream.KeyStream] = None
        self._last_error = ""

    @staticmethod
    def _nearest(allowed: np.ndarray, offset: np.ndarray) -> int:
        return int(np.argmin(np.where(allowed, np.abs(offset), np.inf)))

    def _add_peaks(self, value: np.ndarray, levels: np.ndarray) -> np.ndarray:
        """Draw peaks into value (0-1 per LED). Returns the LEDs that show one."""
        shown = np.zeros(len(value), dtype=bool)
        if self._peak_tracker is None:
            return shown
        steps = self._peak_led.shape[1]
        pos, brightness = self._peak_tracker.update(np.rint(np.clip(levels, 0, 1) * steps))
        for bar in np.flatnonzero(pos > 0):
            led = self._peak_led[bar, pos[bar] - 1]
            if brightness[bar] / 255 > value[led]:
                value[led] = brightness[bar] / 255
                shown[led] = True
        return shown

    def try_connect(self) -> None:
        """Connect if needed. Prints each distinct problem once, so it can be polled."""
        if self._kb is not None:
            return
        try:
            self._kb = key_stream.KeyStream()
            rainbow = key_stream.rainbow()
            whites = 256 - KEY_COLORS
            self._kb.palette([rainbow[i * 255 // (KEY_COLORS - 1)] for i in range(KEY_COLORS)]
                             + [(round(255 * ((i + 1) / whites) ** 2),) * 3 for i in range(whites)])
            self._last_error = ""
            print(f"  Keyboard: connected ({self._style})")
        except (OSError, RuntimeError) as exc:
            self._drop(str(exc))

    def _drop(self, error: str) -> None:
        self.close()
        if error != self._last_error:
            print(f"  Keyboard: {error} — will retry")
            self._last_error = error

    def render(self, levels: np.ndarray) -> np.ndarray:
        """Turn band levels (0-1, bass first) into one palette index per LED."""
        # Loudest band in each column, so no band is skipped
        starts = np.arange(KEY_COLS) * len(levels) // KEY_COLS
        linear = np.maximum.reduceat(levels, starts)
        cols = linear ** self._scale   # like the panels: gamma on bars, not on peaks
        self._history = np.roll(self._history, 1, axis=0)
        self._history[0] = cols
        if self._style == "waterfall":
            value = self._history[self._age, self._col]
            peak = np.zeros(len(value), dtype=bool)
        else:
            height = KEY_ROWS - self._row   # 1 = bottom row
            fill = np.clip(cols[self._col] * KEY_ROWS - (height - 1), 0, 1)
            value = fill * height / KEY_ROWS
            peak = self._add_peaks(value, linear)
        value = np.clip(value, 0, 1)
        return np.where(peak, KEY_COLORS + np.rint(value * (255 - KEY_COLORS)),
                        np.rint(value * (KEY_COLORS - 1))).astype(np.uint8)

    def render_sides(self, left: np.ndarray, right: np.ndarray, now: float) -> np.ndarray:
        """Turn per-channel band levels (0-1, bass first) into one (r, g, b) per LED."""
        starts = np.arange(KEY_ROWS) * len(left) // KEY_ROWS
        self._side_history = np.roll(self._side_history, 1, axis=0)
        linear = np.array([np.maximum.reduceat(ch, starts) for ch in (left, right)])
        self._side_history[0] = linear ** self._scale
        side = np.where(self._is_left, 0, 1)

        if self._style == "scroll":
            value = np.clip(self._side_history[self._side_age, side, self._band_row], 0, 1)
            value = value * self._brightness ** 2   # same curve as the bars below
        else:
            length = np.clip(self._side_history[0, side, self._band_row], 0, 1)
            # About 7 keys between edge and center; the key at the tip lights up gradually
            fill = np.clip(length * 8 - self._depth * 7, 0, 1)
            along = np.clip(self._depth / np.maximum(length, 1e-6), 0, 1)
            value = fill * (self._brightness - along * max(0, self._brightness - self._fade_min))
            self._add_peaks(value, linear.ravel())
            value = value ** 2   # LED brightness looks compressed to the eye

        rgb = self._rgb
        if self._color == "cycle":
            if self._cycle_start is None:
                self._cycle_start = now
            hue, sat, val = colorsys.rgb_to_hsv(*rgb)
            if sat == 0:                    # white and grays have no hue to cycle
                sat = val = 1.0
            rgb = colorsys.hsv_to_rgb((hue + (now - self._cycle_start) / self._cycle_seconds) % 1, sat, val)
        return np.rint(value[:, None] * np.array(rgb) * 255).astype(np.uint8)

    def send(self, left: np.ndarray, right: np.ndarray, now: float) -> None:
        sides = self._style in ("mirror", "scroll")
        frame = self.render_sides(left, right, now) if sides else self.render((left + right) / 2)
        if max(left.max(), right.max()) > KEY_IDLE_LEVEL:
            self._last_sound = now
        if self._kb is None or now - self._last_sound > KEY_IDLE_SECONDS:
            return
        try:
            if sides:
                self._kb.rgb(frame.tolist())
            else:
                self._kb.indexed(frame.tolist())
        except OSError as exc:
            self._drop(f"lost ({exc})")

    def close(self) -> None:
        if self._kb is not None:
            try:
                self._kb.__exit__()   # restores normal lighting
            except OSError:
                pass   # unplugged
            self._kb = None


# ---------------------------------------------------------------------------
# Peak tracker (host-side)
# ---------------------------------------------------------------------------

class PeakTracker:
    """Tracks per-band peak indicators with hold, fall-off, and brightness fade."""

    def __init__(self, n_bars: int, hold_frames: int, fall_speed: float, fade_speed: float,
                 max_brightness: int = 255) -> None:
        self._peaks = np.zeros(n_bars, dtype=float)
        self._hold = np.zeros(n_bars, dtype=int)
        self._brightness = np.zeros(n_bars, dtype=float)
        self._hold_frames = hold_frames
        self._fall_speed = fall_speed    # pixels per frame
        self._fade_speed = fade_speed    # brightness units per frame (0-255 scale)
        # Scales the result, so dimmer peaks still take the same time to fade
        self._gain = max(0, min(255, max_brightness)) / 255

    def update(self, bar_heights: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return (peak_positions, peak_brightnesses), each clipped to valid range."""
        risen = bar_heights > self._peaks
        self._peaks[risen] = bar_heights[risen]
        self._hold[risen] = self._hold_frames
        self._brightness[risen] = 255.0  # new peak: snap to full brightness

        falling = ~risen
        self._hold[falling] = np.maximum(0, self._hold[falling] - 1)
        should_fall = falling & (self._hold == 0)
        self._peaks[should_fall] = np.maximum(0.0, self._peaks[should_fall] - self._fall_speed)

        # Fade brightness for all peaks that didn't just rise this frame
        self._brightness[~risen] = np.maximum(0.0, self._brightness[~risen] - self._fade_speed)

        return self._peaks.astype(int), np.rint(self._brightness * self._gain).astype(int)


# ---------------------------------------------------------------------------
# Frequency bin builder
# ---------------------------------------------------------------------------

def make_log_bins(n_bars: int, freq_min: float, freq_max: float,
                  fft_size: int, sample_rate: int) -> list[np.ndarray]:
    """
    Return a list of boolean masks (one per bar) mapping FFT bins to frequency bands.
    Bands are spaced logarithmically between freq_min and freq_max.
    """
    edges = np.logspace(np.log10(freq_min), np.log10(freq_max), n_bars + 1)
    freqs = np.fft.rfftfreq(fft_size, d=1.0 / sample_rate)
    masks = []
    for i in range(n_bars):
        mask = (freqs >= edges[i]) & (freqs < edges[i + 1])
        if not mask.any():
            # Band is narrower than one FFT bin — snap to nearest bin
            center = (edges[i] + edges[i + 1]) / 2.0
            nearest = int(np.argmin(np.abs(freqs - center)))
            mask = np.zeros(len(freqs), dtype=bool)
            mask[nearest] = True
        masks.append(mask)
    return masks


# ---------------------------------------------------------------------------
# Microphone detection helpers
# ---------------------------------------------------------------------------

_MICROPHONE_PATTERNS = [
    "mic",
    "microphone",
    "alsa_input",
    "pulse_input",
]

# Internal processing nodes and other visualizers that should never be used as
# an audio source.  "easy effects filter" is an intermediate EQ chain node
# (not the final output), and "spectrum" is another audio analyzer that would
# create a feedback loop if used as our source.
_EXCLUDED_DEVICE_PATTERNS = [
    "easy effects filter",
    "easyeffects filter",
    "spectrum",
    # Raw ALSA hardware devices (e.g. "HD-Audio Generic: ALC295 Analog (hw:2,0)").
    # PipeWire holds exclusive access to these; probing them with rapid open/close
    # cycles eventually triggers a PortAudio internal assertion (SIGABRT).
    "(hw:",
]

_capture_cache: tuple[float, set] = (0.0, set())

def _pactl_capture_names(max_age: float = 5.0) -> set:
    """Descriptions of PipeWire sources that are NOT sink monitors, i.e. real
    capture hardware (mics). PortAudio's JACK host API names its nodes with
    exactly these descriptions, so this is the authoritative "is it a mic?"
    answer — no name-pattern guessing.

    A sink's monitor and the matching capture device often share one
    description verbatim (e.g. "Ryzen HD Audio Controller Analog Stereo" is
    both alsa_output.pci-....monitor and alsa_input.pci-...). PortAudio exposes
    a single device for that name, so the two are indistinguishable there.
    Excluding the ambiguous name is the safe resolution: guessing wrong feeds
    the visualizer microphone noise, and nothing is lost, because the default
    sink's monitor is always reachable through the "default" device.

    ponytail: 5 s TTL so hotplugging a headset is picked up without spawning a
    subprocess per device per scan. Empty set on any failure (non-PulseAudio
    systems), which just falls back to the name patterns below.
    """
    global _capture_cache
    now = time.monotonic()
    if now - _capture_cache[0] < max_age:
        return _capture_cache[1]
    names = set()
    try:
        import subprocess
        out = subprocess.run(["pactl", "list", "sources"], capture_output=True,
                             text=True, timeout=2).stdout
        desc = None
        for line in out.splitlines():
            line = line.strip()
            if line.startswith("Description:"):
                desc = line.split(":", 1)[1].strip()
            elif line.startswith("Monitor of Sink:"):
                if line.split(":", 1)[1].strip() == "n/a" and desc:
                    names.add(desc.lower())
                desc = None
    except Exception:
        pass
    # A failed or empty read (pactl timing out while the default sink churns)
    # must not replace a known-good set — an empty set silently re-admits every
    # microphone. Keep the last good answer and retry on the next call.
    if not names and _capture_cache[1]:
        return _capture_cache[1]
    # Keep names seen before: a mic is briefly missing while PipeWire recreates
    # its card (sleep/wake), and one such read must not turn it into a candidate.
    names |= _capture_cache[1]
    _capture_cache = (now, names)
    return names

def _is_microphone(name: str) -> bool:
    """Return True if *name* looks like a microphone / capture device."""
    lower = name.lower()
    if lower in _pactl_capture_names():
        return True
    for pat in _MICROPHONE_PATTERNS:
        if pat in lower:
            return True
    # Also flag devices that are purely "Default" input without "loopback" or "tap"
    if lower == "default" or lower.startswith("default input"):
        return True
    return False

def _is_excluded_device(name: str) -> bool:
    """Return True if *name* is a known bad candidate (internal node or other visualizer)."""
    lower = name.lower()
    return any(pat in lower for pat in _EXCLUDED_DEVICE_PATTERNS)

def _is_pipewire_per_app_source(dev: dict) -> bool:
    """Return True if this is a PipeWire per-app client source.

    These devices (e.g. 'Firefox', 'Godot Engine Editor', 'speech-dispatcher-dummy')
    appear as input devices with 0 output channels via the PipeWire host API.
    They work for audio routing but return silence when monitored via PortAudio/ALSA,
    because the per-app capture feature requires direct PipeWire API access.
    The system-wide output monitor already captures all app audio, so these are
    redundant and misleading as auto-switch candidates.
    """
    # PipeWire host API (hostapi=2 on Linux) with input-only and an app-like name.
    if dev.get("hostapi") != 2:
        return False
    if dev["max_output_channels"] > 0:
        return False
    # Skip hardware audio devices that happen to be on the PipeWire host API
    # (e.g. "Ryzen HD Audio Controller Analog Stereo" which has outputs).
    hw_keywords = [
        "audio controller", "hd audio", "hdmi", "dp-", "displayport",
        "realtek", "alc", "hdmi", "codec", "analog stereo",
    ]
    lower = dev["name"].lower()
    if any(kw in lower for kw in hw_keywords):
        return False
    return True



# ---------------------------------------------------------------------------
# PortAudio re-init helper (forces device list refresh)
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Audio device monitor (background auto-switching)
# ---------------------------------------------------------------------------

class _ProbeDevice:
    """Monitors a single audio input device for signal energy."""

    def __init__(self, device, sample_rate: int, fft_size: int) -> None:
        self.device = device
        self._sample_rate = sample_rate
        self._fft_size = fft_size
        self._device_name = ""
        self._lock = threading.Lock()
        self._energy = 0.0
        self._updated = 0.0
        self._last_active = 0.0  # monotonic time of last energy > threshold

    # -- probing via short-lived stream --------------------------------

    def probe(self) -> float:
        """Open a short-lived stream, read energy, return RMS level.

        Runs in a background thread with a 5-second join timeout so we
        don't hang on devices that can't be opened.  Blocks until the
        probe finishes or times out.
        """
        buf = []
        done = threading.Event()
        result = {"energy": 0.0}

        def _cb(indata, frames, time_info, status):
            if status and "input overflow" not in str(status) and "output underflow" not in str(status):
                print(f"  [probe] status for {self.device}: {status}")
            if indata.ndim < 2 or indata.shape[1] < 1:
                return
            buf.append(indata[:, 0].copy())

        def _resolve_device():
            """Resolve a device identifier (index or name) to what sounddevice accepts."""
            dev = self.device
            # None (Python None) means "use sounddevice default" — pass through.
            if dev is None:
                return None
            # The literal string 'None' can appear if a config value or CLI
            # arg was the word "none" — treat it the same as Python None.
            if isinstance(dev, str) and dev.lower() == "none":
                return None
            if isinstance(dev, int):
                return dev
            # String name — verify it matches a real PortAudio input device.
            for d in sd.query_devices():
                if d["max_input_channels"] == 0:
                    continue
                dname = d["name"]
                if dname is None:
                    continue
                if isinstance(dev, str) and dev in dname.lower():
                    return d["index"]
            print(f"  [probe] device name '{dev}' not found in PortAudio devices")
            return None

        def _do_probe():
            stream = None
            opened = False
            try:
                dev = _resolve_device()
                if dev is None:
                    return

                with _suppress_stderr():
                    # Try stereo first (for PipeWire monitor sources),
                    # then mono (for regular hardware inputs).
                    for channels in (2, 1):
                        for rate in (self._sample_rate, 48000, 44100, 48001, 44101):
                            if stream is not None:
                                try:
                                    stream.stop()
                                    stream.close()
                                except Exception:
                                    pass
                            try:
                                stream = sd.InputStream(
                                    device=dev,
                                    channels=channels,
                                    samplerate=rate,
                                    blocksize=256,
                                    dtype=np.float32,
                                    callback=_cb,
                                )
                                stream.start()
                                opened = True
                                break
                            except Exception:
                                stream = None  # type: ignore[assignment]
                        if opened:
                            break
                    else:
                        print(f"  [probe] failed to open device {self.name} (stereo+mono)")
                        return

                # Release the stderr lock while the stream runs (0.5 s sleep)
                # so main-thread device-switch calls to _suppress_stderr don't block.
                time.sleep(0.5)

                with _suppress_stderr():
                    stream.stop()
                    stream.close()
                    stream = None

                    if buf:
                        samples = np.concatenate(buf)
                        # ponytail: DC-removed RMS. A broken node (PortAudio's
                        # JACK host API on an unreadable PipeWire node) returns a
                        # constant rail, e.g. all -1.0 -> raw RMS 1.0, which beats
                        # every real source and smears across the whole spectrum.
                        energy = float(np.std(samples))
                        now = time.monotonic()
                        with self._lock:
                            self._energy = energy
                            self._updated = now
                            if energy > 1e-6:
                                self._last_active = now
                        result["energy"] = energy
                        db = 20.0 * np.log10(energy) if energy > 1e-10 else -100.0
                        print(f"  [probe] {self.name}: {energy:.6f} RMS ({db:.1f} dB)")
            except Exception as e:
                print(f"  [probe] error on {self.name}: {e}")
            finally:
                done.set()

        t = threading.Thread(target=_do_probe, daemon=True)
        t.start()
        t.join(timeout=5.0)  # wait up to ~5.5 s total
        return result["energy"]

    @property
    def energy(self) -> float:
        with self._lock:
            return self._energy

    @property
    def updated(self) -> float:
        with self._lock:
            return self._updated

    @property
    def name(self) -> str:
        return self._device_name

    @name.setter
    def name(self, value: str) -> None:
        self._device_name = value


class AudioMonitor:
    """
    Background monitor that listens on multiple audio devices and detects
    which one has the strongest audio signal.  Used to auto-switch the
    main visualizer stream when a louder source becomes available.

    Periodically refreshes the device list to pick up new devices or
    remove devices that disappeared.
    """

    def __init__(
        self,
        probe_devices: list[_ProbeDevice],
        current_device,
        sample_rate: int,
        threshold: float = 1e-3,       # ~ -60 dBFS
        hysteresis_db: float = 6.0,    # dB margin before switching
        persistence_timeout: float = 60.0,  # seconds of silence before considering switch
        refresh_interval: float = 30.0,     # seconds between device list refreshes
        allow_mics: bool = False,           # include microphone candidates
        probe_map: Optional[dict] = None,   # shared map updated by refresh
        fft_size: int = 1024,              # used to create new ProbeDevice instances
    ) -> None:
        self._probes = probe_devices
        self._initial_device = current_device
        self._sample_rate = sample_rate
        self._fft_size = fft_size
        self._threshold = threshold
        self._hysteresis_db = hysteresis_db
        self._persistence_timeout = persistence_timeout
        self._refresh_interval = refresh_interval
        self._allow_mics = allow_mics
        self._probe_map = probe_map
        self._switch_event: Optional[threading.Event] = None

    # -- helpers ----------------------------------------------------------

    @staticmethod
    def _rms_to_db(rms: float) -> float:
        """Convert RMS (0-1) to dBFS."""
        if rms < 1e-10:
            return -100.0
        return 20.0 * np.log10(rms)

    @staticmethod
    def _db_to_linear(db: float) -> float:
        """Convert dBFS back to RMS."""
        return 10.0 ** (db / 20.0)

    # -- probing ----------------------------------------------------------

    def _is_unwanted_mic(self, probe: _ProbeDevice) -> bool:
        """True for a microphone that auto-switch must not use.

        Not the device chosen at startup: that is the user's own audio.source, or
        "Easy Effects Source", which PipeWire lists like a mic.
        """
        return (not self._allow_mics and probe.device != self._initial_device
                and _is_microphone(probe.name))

    def _leave_mic(self) -> bool:
        """If the current device turns out to be a microphone, switch away from it."""
        current = self._probes[self._current_index]
        if not self._is_unwanted_mic(current):
            return False
        for i, probe in enumerate(self._probes):
            if not self._is_unwanted_mic(probe):
                print(f"  Auto-switch: {current.name} is a microphone -> {probe.name}")
                self._current_index = i
                self._switch_event.set()
                return True
        return False

    def _probe_all(self) -> None:
        """Probe every non-current device via short-lived streams."""
        _pactl_capture_names(max_age=0)   # a device may have appeared since the last read
        current_idx = self._current_index
        for i, probe in enumerate(self._probes):
            if i == current_idx or self._is_unwanted_mic(probe):
                continue  # skip the device we're already listening on
            probe.probe()

  # -- device list refresh ----------------------------------------------

    def _refresh_devices(self, probe_map: dict) -> tuple[bool, set]:
        """Re-query the system for audio devices and rebuild the probe list.

        Returns (True if the probe list changed, set of new device indices).
        """
        # 1. Query PortAudio devices
        devices = sd.query_devices()

        # 2. Build candidates from PortAudio
        pa_new_candidates: list[tuple[object, str]] = []
        for dev in devices:
            if dev["max_input_channels"] == 0:
                continue
            name_lower = dev["name"].lower()
            if name_lower in ("pipewire", "default"):
                continue
            if not self._allow_mics and _is_microphone(dev["name"]):
                continue
            if _is_excluded_device(dev["name"]):
                continue
            if _is_pipewire_per_app_source(dev):
                continue
            pa_new_candidates.append((dev["index"], dev["name"]))

        # Build a set of candidate device indices (excluding the current one).
        # ponytail: clamp — a previous refresh can shrink _probes (a device went
        # away) while _current_index still points past the end. Fix the attribute,
        # not just the local, so later readers see a valid index too.
        self._current_index = max(0, min(self._current_index, len(self._probes) - 1))
        current_idx = self._current_index
        current_device = self._probes[current_idx].device if self._probes else None

        # Deduplicate candidates
        seen_indices: set = set()
        new_candidates = []
        for idx, name in pa_new_candidates:
            if idx not in seen_indices:
                seen_indices.add(idx)
                new_candidates.append((idx, name))
        

        # Separate current device from candidates.
        new_probes: list[_ProbeDevice] = []
        candidates_added = False
        new_device_indices: set = set()

        # Check if current device still exists in the candidate list.
        # None means "sounddevice default input" — it always exists.
        if current_device is None:
            current_still_present = True
        else:
            current_still_present = False
            for idx, name in new_candidates:
                if idx == current_device:
                    current_still_present = True
                    break
            # Also check against all PortAudio input devices (handles string names
            # and index mismatches after a PortAudio re-init).
            if not current_still_present:
                if isinstance(current_device, str):
                    for dev in devices:
                        if dev["max_input_channels"] == 0:
                            continue
                        if current_device in dev["name"].lower():
                            current_still_present = True
                            break
                else:
                    for dev in devices:
                        if dev["max_input_channels"] == 0:
                            continue
                        if dev["index"] == current_device:
                            current_still_present = True
                            break
 

        # If current device is gone, fall back to the first candidate.
        if not current_still_present and new_candidates:
            fallback_idx, fallback_name = new_candidates[0]
            new_probe = _ProbeDevice(fallback_idx, self._sample_rate, self._fft_size)
            new_probe.name = fallback_name
            new_probes.append(new_probe)
            new_candidates = [(idx, name) for idx, name in new_candidates if idx != fallback_idx]
            # Rebuild probe_map with the new current device.
            probe_map.clear()
            probe_map[fallback_idx] = new_probe
            for idx, name in new_candidates:
                probe = _ProbeDevice(idx, self._sample_rate, self._fft_size)
                probe.name = name
                probe_map[idx] = probe
            self._probes = [new_probe] + [probe_map[idx] for idx, _ in new_candidates]
            self._current_index = 0
            for idx, _ in new_candidates:
                new_device_indices.add(idx)
            # Signal the main loop to switch to the new current device.
            if self._switch_event is not None:
                self._switch_event.set()
            return True, new_device_indices

        # Start with the current probe.
        if not self._probes:
            return False, new_device_indices
        current_probe = self._probes[current_idx]
        new_probes.append(self._probes[0])
        if current_idx != 0:
            new_probes.append(current_probe)   # the stream uses it, so never drop it

        # Add or update candidate probes.
        old_candidates = [p for p in self._probes[1:] if p is not current_probe]
        old_candidate_map = {p.device: p for p in old_candidates}
        # Also exclude the current device so it's not counted as "new"
        known_indices = set(old_candidate_map.keys())
        known_indices.update(p.device for p in new_probes)

        for idx, name in new_candidates:
            if idx in known_indices:
                probe = old_candidate_map.get(idx)
                if probe is None:
                    # It's the current probe — reuse it at index 0 already
                    continue
                probe.name = name  # update name in case it changed
                new_probes.append(probe)
            else:
                # Genuinely new device — create a fresh probe.
                probe = _ProbeDevice(idx, self._sample_rate, self._fft_size)
                probe.name = name
                new_probes.append(probe)
                candidates_added = True
                new_device_indices.add(idx)
                probe_map[idx] = probe

        # Remove probes for devices that no longer exist.
        new_candidate_indices = {idx for idx, _ in new_candidates}
        for probe in old_candidates:
            if probe.device not in new_candidate_indices:
                if probe.device in probe_map:
                    del probe_map[probe.device]

        # Update the probe list. The first probe stays first, and the index follows
        # the current one, which may have moved.
        self._probes = new_probes
        self._current_index = new_probes.index(current_probe)

        # Only signal device change when genuinely new devices are added
        # or existing devices are removed. Name-only updates don't count.
        devices_removed = any(
            p.device not in {idx for idx, _ in new_candidates}
            for p in old_candidates
        )
        return candidates_added or devices_removed, new_device_indices

    # -- the background worker thread -------------------------------------

    def _run(self) -> None:
        self._switch_event = threading.Event()
        self._running = True
        self._last_refresh = time.monotonic()
        print(f"  [monitor] refresh_interval={self._refresh_interval}s, probe_map={self._probe_map is not None}, probes={len(self._probes)}")

        while self._running:
            # Wait for interval
            self._switch_event.wait(self._interval)

            if not self._running:
                break

            # Periodically refresh the device list to pick up new/disconnected devices.
            now = time.monotonic()

            # Periodically refresh the device list to pick up new/disconnected devices.
            device_changed = False
            new_devices: set = set()
            if (self._probe_map is not None and
                    now - self._last_refresh >= self._refresh_interval):
                device_changed, new_devices = self._refresh_devices(self._probe_map)
                if device_changed:
                    print(f"  [refresh] Device list changed (changed={device_changed}, new={new_devices})")
                self._last_refresh = now

            if self._current_index >= len(self._probes):
                continue
            if self._leave_mic():
                continue

            current_probe = self._probes[self._current_index]

            # --- persistence / locking ---
            # Only consider switching if the current device has been silent
            # for longer than the persistence timeout.  While the current
            # device is still active, we do NOT probe other devices.
            with current_probe._lock:
                current_silence = (now - current_probe._last_active
                                   if current_probe._last_active > 0 else float('inf'))
            can_switch = current_silence >= self._persistence_timeout

            current_db = self._rms_to_db(current_probe.energy)

            # When the current device is locked in (active within the persistence
            # window), back off probe frequency to persistence_timeout — there's
            # no point sampling other devices every 5 s when we won't switch anyway.
            probe_interval = self._interval if can_switch else self._persistence_timeout
            should_probe = device_changed or (now - self._last_probe >= probe_interval)

            if should_probe:
                self._last_probe = now
                if device_changed and new_devices:
                    print(f"  Device list changed (new={new_devices}), probing candidates...")
                else:
                    print(f"  Scanning for better audio device...")

                self._probe_all()

                best_idx = self._current_index
                best_db = current_db

                # Re-read current energy AFTER probing to get the live value.
                # The main callback may have updated it since we computed
                # current_db above.  Also, the probe's own _last_active
                # was set during probing if it saw energy > threshold.
                current_db = self._rms_to_db(current_probe.energy)

                for i, probe in enumerate(self._probes):
                    if i == self._current_index or self._is_unwanted_mic(probe):
                        continue
                    p_db = self._rms_to_db(probe.energy)
                    print(f", {probe.name[:20]}={p_db:.1f} dB", end="")
                    if p_db > best_db and p_db > self._rms_to_db(self._threshold):
                        best_idx = i
                        best_db = p_db
                print()

                switch = False
                if device_changed and new_devices:
                    # Device list changed + new devices found.
                    # Only switch to the new device if it's a known-good monitor source
                    # (priority name match) OR if it already has audio signal.
                    # Avoid switching to raw ALSA hw devices with no signal — those
                    # are typically mic inputs that will never carry system audio.
                    _priority_pats = [
                        "monitor", "firefox", "chromium",
                        "easy effects", "easyeffects", "equalizer", "output level",
                    ]
                    best_new_probe = None
                    for probe in self._probes:
                        if probe.device not in new_devices or self._is_unwanted_mic(probe):
                            continue
                        name_lower = probe.name.lower()
                        p_db = self._rms_to_db(probe.energy)
                        is_priority = any(p in name_lower for p in _priority_pats)
                        has_signal = p_db > self._rms_to_db(self._threshold)
                        if is_priority or has_signal:
                            best_new_probe = probe
                            break

                    if best_new_probe is not None:
                        current_name = current_probe.name
                        new_name = best_new_probe.name
                        print(f"  Auto-switch (new device): {current_name} -> {new_name}")
                        self._current_index = self._probes.index(best_new_probe)
                        self._switch_event.set()
                        switch = True
                    else:
                        print(f"  (new device(s) found but none are priority sources or have signal — keeping current)")
                elif best_idx != self._current_index:
                    margin_db = best_db - current_db
                    # Bypass hysteresis when the current device is effectively
                    # silent — there's nothing to "hold" onto so we should
                    # immediately switch to the first loud candidate.
                    current_silent = current_db < self._rms_to_db(self._threshold)
                    # Only allow margin-based switching when the current device
                    # has been silent long enough (can_switch).  This prevents
                    # switching away from a good active source just because
                    # another node briefly peaks louder (e.g. Spectrum catching
                    # the same audio, or a device-list refresh forcing a probe).
                    can_margin_switch = margin_db >= self._hysteresis_db and can_switch
                    can_silent_switch = current_silent and best_db > self._rms_to_db(self._threshold)
                    if can_margin_switch or can_silent_switch:
                        current_name = current_probe.name
                        new_name = self._probes[best_idx].name
                        print(f"  Auto-switch: {current_name} -> {new_name} "
                              f"({current_db:.1f} dB -> {best_db:.1f} dB)")
                        self._current_index = best_idx
                        self._switch_event.set()
                        switch = True
                    else:
                        print(f"    (no candidate loud enough by {self._hysteresis_db:.0f} dB; "
                              f"margin={margin_db:.1f} dB, best_idx={best_idx}, can_switch={can_switch})")

                # If ALL candidates are silent, speed up device-list refresh so a new
                # PipeWire monitor source (e.g. Firefox starting to play) is detected
                # within one probe cycle instead of waiting up to refresh_interval seconds.
                all_silent = (current_db < self._rms_to_db(self._threshold) and
                              best_db < self._rms_to_db(self._threshold))
                if all_silent:
                    self._refresh_interval = self._interval  # refresh every probe cycle
                else:
                    # Back off to the normal refresh cadence once we have signal.
                    self._refresh_interval = self._interval * 4

    # -- public API -------------------------------------------------------

    @property
    def interval(self) -> float:
        return self._interval

    @interval.setter
    def interval(self, value: float) -> None:
        self._interval = value

    @property
    def current_index(self) -> int:
        return self._current_index

    @current_index.setter
    def current_index(self, value: int) -> None:
        self._current_index = value

    def start(self) -> threading.Thread:
        self._interval = 5.0  # default interval in seconds
        self._current_index = 0
        self._last_probe = 0.0
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name="audio-monitor")
        self._thread.start()
        return self._thread

    def stop(self) -> None:
        self._running = False

    def wait_for_switch(self, timeout: float | None = None) -> bool:
        """Check (non-blocking when timeout=0) for a switch event.
        Returns True and clears the event if a switch was signalled.
        """
        if self._switch_event is None:
            return False
        return self._switch_event.wait(timeout=timeout)


# ---------------------------------------------------------------------------
# Main visualizer
# ---------------------------------------------------------------------------

class AudioVisualizer:
    def __init__(self, cfg: dict, auto_switch: bool = True, allow_mics: bool = False) -> None:
        viz = cfg.get("visualization", {})
        audio = cfg.get("audio", {})

        self._num_bars: int = min(NUM_BANDS, int(viz.get("num_bars", NUM_BANDS)))
        self._freq_min: float = float(viz.get("freq_min", 60))
        self._freq_max: float = float(viz.get("freq_max", 16000))
        self._db_floor: float = float(viz.get("db_floor", -60))
        self._db_ceil: float = float(viz.get("db_ceiling", -10))
        self._scale: float = float(viz.get("scale", 1.0))
        self._decay: float = float(viz.get("decay", 0.75))
        self._attack: float = float(viz.get("attack", 0.9))
        self._target_fps: int = int(viz.get("target_fps", 30))
        self._peaks_enabled: bool = bool(viz.get("peaks", True))
        peak_hold: int = int(viz.get("peak_hold_frames", 30))
        peak_fall: float = float(viz.get("peak_fall_speed", 1.0))
        peak_fade: float = float(viz.get("peak_fade_speed", 5.0))
        peak_brightness: int = int(viz.get("peak_brightness", 255))
        self._bar_fade_min: int = int(viz.get("bar_fade_min", 60))

        self._sample_rate: int = int(audio.get("sample_rate", 44100))
        self._fft_size: int = int(audio.get("fft_size", 1024))
        self._source = audio.get("source", "auto")
        # WASAPI loopback: capture system output on Windows. Defaults to True on
        # Windows, False elsewhere. Override with audio.wasapi_loopback in config.
        default_loopback = sys.platform == "win32"
        self._wasapi_loopback: bool = bool(audio.get("wasapi_loopback", default_loopback))

        # Auto-switch settings
        self._auto_switch: bool = auto_switch
        self._auto_switch_threshold: float = float(audio.get("auto_switch_threshold", -50))
        self._auto_switch_hysteresis: float = float(audio.get("auto_switch_hysteresis", 6))
        self._auto_switch_persistence: float = float(audio.get("auto_switch_persistence", 60))
        self._auto_switch_interval: float = float(audio.get("auto_switch_interval", 5))
        # CLI flag wins; config sets default
        self._allow_mics: bool = allow_mics or bool(audio.get("allow_mics", False))

        # Pre-computed state
        self._bass_skip: int = int(viz.get("bass_skip", 6))

        self._hann = np.hanning(self._fft_size).astype(np.float32)
        # Normalise so a full-scale sine reads 0 dBFS. Without this, magnitudes
        # scale with fft_size (~+48 dB at N=1024), every band pegs at db_ceiling,
        # and the only way to get dynamics back is an absurd `scale` exponent.
        self._fft_gain = 2.0 / float(self._hann.sum())
        all_masks = make_log_bins(
            self._num_bars + self._bass_skip, self._freq_min, self._freq_max,
            self._fft_size, self._sample_rate,
        )
        self._rebuild_fft_bins(all_masks[self._bass_skip:])
        self._smooth_left  = np.zeros(self._num_bars, dtype=float)
        self._smooth_right = np.zeros(self._num_bars, dtype=float)
        self._peak_tracker_left  = PeakTracker(self._num_bars, peak_hold, peak_fall, peak_fade, peak_brightness)
        self._peak_tracker_right = PeakTracker(self._num_bars, peak_hold, peak_fall, peak_fade, peak_brightness)

        # Audio ring buffers — one per stereo channel (filled by callback, drained by main thread)
        # Implemented as a circular buffer; _ring_ptr is the next-write position.
        self._ring_left  = np.zeros(self._fft_size, dtype=np.float32)
        self._ring_right = np.zeros(self._fft_size, dtype=np.float32)
        self._ring_ptr   = 0
        self._audio_q: queue.Queue[tuple[np.ndarray, np.ndarray]] = queue.Queue(maxsize=8)

        # Current probe for auto-switch energy tracking (set before stream open)
        self._current_probe: Optional[_ProbeDevice] = None

        # Panels
        ext_map  = {"left": 0, "right": 1}   # bar extension direction
        freq_map = {"top": 0, "bottom": 2}    # low-freq position (bit 1)
        self._panels: list[Panel] = []
        self._left_panel:  Optional[Panel] = None
        self._right_panel: Optional[Panel] = None
        self._direction_set = {s for s in ("left_panel", "right_panel") if "direction" in (cfg.get(s) or {})}
        for side in ("left_panel", "right_panel"):
            pcfg = cfg.get(side, {})
            port = pcfg.get("port")
            if not port:
                continue
            flags  = ext_map.get(pcfg.get("direction", "left"), 0)
            flags |= freq_map.get(pcfg.get("freq_start", "top"), 0)
            if pcfg.get("mirror", False):
                flags ^= 0x01  # flip bar direction
            panel = Panel(port, flags, self._bar_fade_min)
            self._panels.append(panel)
            if side == "left_panel":
                self._left_panel = panel
            else:
                self._right_panel = panel

        kcfg = cfg.get("keyboard") or {}
        self._keyboard: Optional[KeyboardOutput] = None
        if kcfg.get("enabled", False):
            self._keyboard = KeyboardOutput(
                kcfg.get("style", "mirror"), float(kcfg.get("fall_seconds", 0.6)), self._target_fps,
                color=kcfg.get("color", "color"), color_hex=kcfg.get("color_hex", "#ffffff"),
                brightness=int(kcfg.get("brightness", 255)), cycle_seconds=float(kcfg.get("cycle_seconds", 20)),
                fade_min=self._bar_fade_min, scale=self._scale,
                peaks=(peak_hold, peak_fall, peak_fade) if kcfg.get("peaks", self._peaks_enabled) else None,
                direction=kcfg.get("direction", "inward"),
                peak_brightness=int(kcfg.get("peak_brightness", peak_brightness)),
                freq_start=kcfg.get("freq_start", (cfg.get("left_panel") or {}).get("freq_start", "top")))

    # ------------------------------------------------------------------
    # FFT bin state helpers
    # ------------------------------------------------------------------

    def _rebuild_fft_bins(self, masks: list[np.ndarray]) -> None:
        """Pre-compute vectorized bin-to-band mapping from boolean masks.

        Stores a per-FFT-bin integer assignment array so _process can use
        np.bincount instead of iterating over 34 boolean masks per frame.
        """
        self._bin_masks = masks
        n_bins = self._fft_size // 2 + 1
        assign = np.full(n_bins, -1, dtype=np.int32)
        for i, mask in enumerate(masks):
            assign[mask] = i
        valid = assign >= 0
        counts = np.bincount(assign[valid], minlength=self._num_bars).astype(np.float32)
        self._bin_assign        = assign
        self._bin_assign_valid  = valid
        self._bin_assign_counts = counts

        # At low frequencies, log bands are narrower than one FFT bin, so multiple
        # bands snap to the same bin and only the last one wins in the assignment
        # above.  The earlier bands end up with count=0 and would show db_floor.
        # Fix: for each zero-count band, copy the value from the nearest live neighbor.
        zero_bands = np.where(counts == 0)[0]
        nz_bands   = np.where(counts > 0)[0]
        self._zero_band_sources: dict[int, int] = {}
        if len(zero_bands) and len(nz_bands):
            for z in zero_bands:
                nearest = nz_bands[int(np.argmin(np.abs(nz_bands - z)))]
                self._zero_band_sources[int(z)] = int(nearest)

    # ------------------------------------------------------------------
    # Audio callback — runs in a separate C thread; keep it minimal
    # ------------------------------------------------------------------

    def _audio_callback(self, indata: np.ndarray, frames: int, time_info, status) -> None:
        if indata.ndim > 1 and indata.shape[1] >= 2:
            left  = indata[:, 0].copy()
            right = indata[:, 1].copy()
        else:
            left = right = (indata[:, 0] if indata.ndim > 1 else indata.ravel()).copy()
        try:
            self._audio_q.put_nowait((left, right))
        except queue.Full:
            pass  # drop chunk — main loop is behind, visual glitch is acceptable

        # Track current device energy for auto-switch comparison (use L+R mean)
        if self._current_probe is not None:
            mono = (left + right) * 0.5
            energy = float(np.std(mono))  # ponytail: DC-removed, see _ProbeDevice.probe
            now = time.monotonic()
            with self._current_probe._lock:
                self._current_probe._energy = energy
                self._current_probe._updated = now
                if energy > 1e-6:
                    self._current_probe._last_active = now

    # ------------------------------------------------------------------
    # FFT + bar computation
    # ------------------------------------------------------------------

    def _process(self, samples: np.ndarray, smooth: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return (bar_lengths, peak_lengths), each an int array clipped to [0, BAR_MAX].

        `smooth` is updated in-place — pass _smooth_left or _smooth_right.
        """
        windowed = samples * self._hann
        spectrum = np.abs(np.fft.rfft(windowed, n=self._fft_size)) * self._fft_gain
        db = 20.0 * np.log10(spectrum + 1e-10)

        valid   = self._bin_assign_valid
        assigns = self._bin_assign[valid]
        sums    = np.bincount(assigns, weights=db[valid], minlength=self._num_bars)
        # np.where evaluates both branches, so guard against div-by-zero
        counts  = np.where(self._bin_assign_counts > 0, self._bin_assign_counts, 1)
        raw     = np.where(self._bin_assign_counts > 0,
                           sums / counts,
                           self._db_floor)
        for z, src in self._zero_band_sources.items():
            raw[z] = raw[src]

        # Map dB range to [0, 1]
        normalized = np.clip((raw - self._db_floor) / (self._db_ceil - self._db_floor), 0.0, 1.0)

        # Attack-fast / decay-slow smoothing
        rising = normalized > smooth
        smooth[rising] = (self._attack * normalized[rising]
                          + (1.0 - self._attack) * smooth[rising])
        smooth[~rising] *= self._decay

        # Bars use gamma curve; peaks stay linear so they always reach full brightness
        # Round, don't truncate: the attack filter approaches 1.0 asymptotically,
        # so int() capped every bar at BAR_MAX-1 and the top row never lit.
        bars  = np.clip(np.rint(smooth ** self._scale * BAR_MAX), 0, BAR_MAX).astype(int)
        peaks = np.clip(np.rint(smooth * BAR_MAX), 0, BAR_MAX).astype(int)
        return bars, peaks

    # ------------------------------------------------------------------
    # Device discovery
    # ------------------------------------------------------------------

    def _find_device(self):
        if self._source == "default":
            return None
        if self._source != "auto":
            try:
                return int(self._source)
            except ValueError:
                return self._source  # sounddevice accepts name substrings

        if self._wasapi_loopback:
            return self._find_device_wasapi_loopback()

        return self._find_device_monitor()

    def _find_device_wasapi_loopback(self) -> Optional[int]:
        """Return the default WASAPI output device index for loopback capture."""
        try:
            default_out = sd.default.device[1]
            if default_out is not None and default_out >= 0:
                name = sd.query_devices(default_out)["name"]
                print(f"  Auto-selected WASAPI loopback: {name}")
                return int(default_out)
        except Exception:
            pass

        # Fallback: first device with output channels
        for dev in sd.query_devices():
            if dev["max_output_channels"] > 0:
                print(f"  Auto-selected WASAPI loopback: {dev['name']}")
                return int(dev["index"])

        print("  Warning: no WASAPI output device found — falling back to default input")
        print("  Tip: run --list-devices to see device names, then set audio.source in config.yaml")
        self._wasapi_loopback = False
        return None

    @staticmethod
    def _setup_pactl_monitor() -> Optional[str]:
        """Use pactl to find the default output sink's monitor source and set it
        as the PipeWire default source.  Returns the monitor source name or None.

        This ensures sounddevice's default input (device=None) routes to the
        output monitor, capturing all system audio regardless of which app
        is playing.
        """
        try:
            import subprocess
            r = subprocess.run(
                ["pactl", "get-default-sink"],
                capture_output=True, text=True, timeout=2,
            )
            if r.returncode != 0 or not r.stdout.strip():
                return None
            monitor = r.stdout.strip() + ".monitor"
            subprocess.run(
                ["pactl", "set-default-source", monitor],
                capture_output=True, text=True, timeout=2,
            )
            return monitor
        except Exception:
            return None

    def _find_device_monitor(self) -> Optional[object]:
        """Find a PipeWire tap source for system audio capture (Linux).

        Priority order:
        1. Named tap sources (Easy Effects, Equalizer, output-level meters, etc.)
           — these carry clean post-processed audio with no noise floor issues.
        2. pactl: set the PipeWire default source to the output-sink monitor and
           return None so sounddevice opens that default input.  Captures all
           system audio when no named tap source is present.
        3. Last resort: sounddevice default input (usually the output monitor on
           PipeWire desktops even without pactl).
        """
        devices = sd.query_devices()

        # --- priority scan: prefer named tap/post-processing sources ----------
        # These give a cleaner signal than the raw output monitor (no noise
        # floor bleed from other PipeWire nodes).  "easy effects source" is
        # the post-EQ output; prefer it over "easy effects sink" (pre-EQ).
        priority_names = [
            "easy effects source",
            "easyeffects source",
            "easy effects sink",
            "easyeffects sink",
            "equalizer",
            "output level meter",
            "monitor",
            "chromium",
        ]

        for pri in priority_names:
            for dev in devices:
                if dev["max_input_channels"] == 0:
                    continue
                if pri in dev["name"].lower():
                    print(f"  Auto-selected audio device: {dev['name']}")
                    return dev["index"]

        # --- pactl path: set the default source to the output monitor ----------
        monitor_name = self._setup_pactl_monitor()
        if monitor_name is not None:
            # Prefer a sounddevice device whose name contains "monitor" if one
            # is explicitly listed (some setups expose it as a named device).
            for dev in devices:
                if dev["max_input_channels"] == 0:
                    continue
                if "monitor" in dev["name"].lower() and dev["name"].lower() not in ("pipewire", "default"):
                    print(f"  Auto-selected output monitor: {dev['name']}")
                    return dev["index"]
            # No named monitor device — use the default input, which pactl just
            # pointed at the monitor.
            print(f"  Auto-selected output monitor (default source): {monitor_name}")
            return None

        # --- last-resort fallback ---------------------------------------------
        print("  Warning: no usable monitor source found — falling back to default input")
        print("  Tip: run --list-devices to see sounddevice inputs, or set audio.source in config.yaml")
        return None

    def _find_candidate_devices(self, exclude: object) -> list[tuple[object, str]]:
        """
        Return a list of (device, name) tuples for all usable input devices,
        excluding *exclude*.  Microphone devices are excluded by default;
        use --allow-mics to include them.

        The "default" sounddevice device is included when the initial device is
        not the default, because pactl may have configured it to point at the
        output monitor — making it the best fallback for system-audio capture.

        PipeWire per-app client sources (e.g. "Firefox", "Godot") are excluded
        because they return silence when monitored via PortAudio/ALSA.
        """
        candidates: list[tuple[object, str]] = []
        devices = sd.query_devices()
        default_included = False
        for dev in devices:
            if dev["index"] == exclude or dev["max_input_channels"] == 0:
                continue
            name_lower = dev["name"].lower()
            if name_lower == "pipewire":
                continue
            # Include "default" only once and only when the current device is not
            # the default (so we can auto-switch to the output monitor via pactl).
            if name_lower == "default":
                if exclude is not None and not default_included:
                    candidates.append((dev["index"], "default (output monitor)"))
                    default_included = True
                continue
            if not self._allow_mics and _is_microphone(dev["name"]):
                continue
            if _is_excluded_device(dev["name"]):
                continue
            if _is_pipewire_per_app_source(dev):
                continue
            candidates.append((dev["index"], dev["name"]))

        return candidates

    # ------------------------------------------------------------------
    # Sample-rate negotiation
    # ------------------------------------------------------------------

    def _resolve_sample_rate(self, device) -> int:
        """Return the sample rate to use, falling back to the device's native rate."""
        wanted = self._sample_rate
        try:
            # WASAPI loopback uses the output device's native rate; can't negotiate.
            kind = "output" if self._wasapi_loopback else "input"
            info = sd.query_devices(device, kind=kind)
            native = int(info["default_samplerate"])
        except Exception:
            return wanted

        if native == wanted:
            return wanted

        # For regular input, verify the wanted rate is actually supported first.
        if not self._wasapi_loopback:
            try:
                with _suppress_stderr():
                    sd.check_input_settings(device=device, channels=1, samplerate=wanted)
                return wanted
            except Exception:
                pass

        # Rebuild FFT state for the native rate
        print(f"  Sample rate {wanted} Hz not supported — using device native {native} Hz")
        self._sample_rate = native
        self._ring_left  = np.zeros(self._fft_size, dtype=np.float32)
        self._ring_right = np.zeros(self._fft_size, dtype=np.float32)
        self._ring_ptr   = 0
        all_masks = make_log_bins(
            self._num_bars + self._bass_skip, self._freq_min, self._freq_max,
            self._fft_size, native,
        )
        self._rebuild_fft_bins(all_masks[self._bass_skip:])
        self._hann = np.hanning(self._fft_size).astype(np.float32)
        # Normalise so a full-scale sine reads 0 dBFS. Without this, magnitudes
        # scale with fft_size (~+48 dB at N=1024), every band pegs at db_ceiling,
        # and the only way to get dynamics back is an absurd `scale` exponent.
        self._fft_gain = 2.0 / float(self._hann.sum())
        return native

    # ------------------------------------------------------------------
    # Stream management
    # ------------------------------------------------------------------

    def _open_stream(self, device, sample_rate: int):
        """Open and start the main audio InputStream.

        Tries multiple sample rates and channel counts (stereo then mono)
        because PipeWire monitor sources may be stereo while hardware
        inputs are mono.

        Returns (stream, actual_rate).
        """
        # Suppress PortAudio/ALSA error messages at the C-level (fd 2).
        # PortAudio writes via vfprintf(stderr, ...) which bypasses Python's sys.stderr.
        with _suppress_stderr():
            extra = sd.WasapiSettings(loopback=True) if self._wasapi_loopback else None
            candidates = (sample_rate, 48000, 44100, 48001, 44101)
            for channels in (2, 1):
                for rate in candidates:
                    try:
                        stream = sd.InputStream(
                            device=device,
                            channels=channels,
                            samplerate=rate,
                            blocksize=256,
                            dtype=np.float32,
                            callback=self._audio_callback,
                            extra_settings=extra,
                        )
                        stream.start()
                        return stream, rate
                    except Exception:
                        pass
            # None of the rates worked — raise the last error
            stream = sd.InputStream(
                device=device,
                channels=1,
                samplerate=sample_rate,
                blocksize=256,
                dtype=np.float32,
                callback=self._audio_callback,
                extra_settings=extra,
            )
            stream.start()
            return stream, sample_rate

    def _switch_device(self, new_device, new_device_name: str) -> None:
        """Close current stream, resolve sample rate for new device, reopen stream."""
        # Close the old stream FIRST so ALSA releases the device handle.
        if self._stream is not None:
            try:
                self._stream.close()
            except Exception:
                pass
        sample_rate = self._resolve_sample_rate(new_device)
        self._ring_left  = np.zeros(self._fft_size, dtype=np.float32)
        self._ring_right = np.zeros(self._fft_size, dtype=np.float32)
        self._ring_ptr   = 0
        self._smooth_left[:]  = 0.0
        self._smooth_right[:] = 0.0
        stream, actual_rate = self._open_stream(new_device, sample_rate)
        self._stream = stream
        if actual_rate != sample_rate:
            print(f"  Sample rate {sample_rate} Hz not supported — using {actual_rate} Hz")
            self._sample_rate = actual_rate
            all_masks = make_log_bins(
                self._num_bars + self._bass_skip, self._freq_min, self._freq_max,
                self._fft_size, actual_rate,
            )
            self._rebuild_fft_bins(all_masks[self._bass_skip:])

    # ------------------------------------------------------------------
    # Panel reconnection
    # ------------------------------------------------------------------

    def _reconnect_panels(self) -> None:
        """Try to reconnect any panels that lost their serial connection.

        Called periodically from the main loop.  Scans /dev/ttyACM* and
        /dev/ttyUSB* for available ports, excluding ones already owned by
        healthy panels, then lets each disconnected panel attempt to claim
        one (preferring its originally configured path).
        """
        disconnected = [p for p in self._panels if not p.is_connected]
        if not disconnected:
            return

        all_ports = _find_panel_ports()
        in_use = {p.port for p in self._panels if p.is_connected}
        available = [p for p in all_ports if p not in in_use]

        if not available:
            return  # nothing to try yet — device hasn't re-enumerated

        for panel in disconnected:
            if panel.try_reconnect(available):
                available = [p for p in available if p != panel.port]
            else:
                print(f"  Panel (was {panel._configured_port}): no usable port found — will retry")

    # ------------------------------------------------------------------
    # Audio capture (re)build  — used at startup and on default-sink change
    # ------------------------------------------------------------------

    @staticmethod
    def _get_default_sink() -> Optional[str]:
        """Return the current PipeWire/PulseAudio default sink name, or None.

        Used to detect output-device changes (headphones plugged in, sleep/wake
        remapping, Bluetooth) so we can refresh PortAudio's frozen device list.
        """
        try:
            import subprocess
            r = subprocess.run(
                ["pactl", "get-default-sink"],
                capture_output=True, text=True, timeout=2,
            )
            if r.returncode == 0 and r.stdout.strip():
                return r.stdout.strip()
        except Exception:
            pass
        return None

    def _build_audio_capture(self):
        """Discover the audio device, build probes + monitor, and open the stream.

        Sets self._stream and self._current_probe.  Returns
        (device, monitor, monitor_thread, probe_map).  Safe to call repeatedly —
        _reinit_audio() uses it to rebuild capture after the default sink changes.
        """
        device = self._find_device()
        sample_rate = self._resolve_sample_rate(device)

        # Build probes FIRST so the callback can track energy from the start
        current_probe: Optional[_ProbeDevice] = None
        monitor: Optional[AudioMonitor] = None
        monitor_thread: Optional[threading.Thread] = None
        probe_map: dict[object, _ProbeDevice] = {}

        if self._auto_switch:
            candidates = self._find_candidate_devices(device)
            if candidates:
                current_probe = _ProbeDevice(device, self._sample_rate, self._fft_size)
                try:
                    info = sd.query_devices(device, kind="input")
                    current_probe.name = info["name"]
                except Exception:
                    current_probe.name = str(device)
                probe_map[device] = current_probe

                for dev_idx, dev_name in candidates:
                    probe = _ProbeDevice(dev_idx, self._sample_rate, self._fft_size)
                    probe.name = dev_name
                    probe_map[dev_idx] = probe

                probes_list = [current_probe] + [probe_map[d] for d, _ in candidates]

                monitor = AudioMonitor(
                    probe_devices=probes_list,
                    current_device=device,
                    sample_rate=self._sample_rate,
                    threshold=self._auto_switch_threshold,
                    hysteresis_db=self._auto_switch_hysteresis,
                    persistence_timeout=self._auto_switch_persistence,
                    refresh_interval=self._auto_switch_interval * 4,
                    allow_mics=self._allow_mics,
                    probe_map=probe_map,
                    fft_size=self._fft_size,
                )
                monitor.interval = self._auto_switch_interval
                monitor.current_index = 0
                # Set name on the current probe
                if current_probe:
                    current_probe.name = probe_map[device].name
                monitor_thread = monitor.start()
                print(f"  Auto-switch enabled — scanning {len(probes_list)} devices "
                      f"every {self._auto_switch_interval:.1f}s")

        # Assign current probe BEFORE opening the stream so the callback
        # sees a non-None _current_probe on its very first invocation.
        self._current_probe = current_probe

        # Open the audio stream (must happen before the main loop processes frames)
        try:
            stream, actual_rate = self._open_stream(device, sample_rate)
        except Exception:
            self._stop_monitor(monitor)
            raise
        self._stream = stream
        if actual_rate != sample_rate:
            print(f"  Sample rate {sample_rate} Hz not supported — using {actual_rate} Hz")
            self._sample_rate = actual_rate
            all_masks = make_log_bins(
                self._num_bars + self._bass_skip, self._freq_min, self._freq_max,
                self._fft_size, actual_rate,
            )
            self._rebuild_fft_bins(all_masks[self._bass_skip:])

        return device, monitor, monitor_thread, probe_map

    @staticmethod
    def _stop_monitor(monitor: Optional[AudioMonitor]) -> None:
        """Stop the monitor thread and wait for any in-flight probe streams to
        finish, so PortAudio isn't pulled out from under them."""
        if monitor is None:
            return
        monitor.stop()
        if monitor._switch_event is not None:
            monitor._switch_event.set()  # wake it from its interval wait
        thread = getattr(monitor, "_thread", None)
        if thread is not None:
            thread.join(timeout=10.0)

    def _reinit_audio(self, old_monitor: Optional[AudioMonitor]):
        """Tear down PortAudio and rebuild capture from scratch.

        PortAudio snapshots its device list at Pa_Initialize() and never updates
        it, so devices that appear after startup (headphones, Bluetooth, sleep/wake
        re-enumeration) are invisible to sd.query_devices().  Terminating and
        re-initializing forces a fresh snapshot; _build_audio_capture() then
        re-points pactl at the new default sink's monitor and rebuilds probes.
        """
        self._stop_monitor(old_monitor)

        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            except Exception:
                pass
            self._stream = None
        self._current_probe = None

        # Refresh PortAudio's device snapshot.
        try:
            with _suppress_stderr():
                sd._terminate()
                sd._initialize()
        except Exception as e:
            print(f"  Warning: PortAudio re-init failed: {e}")
        _pactl_capture_names(max_age=0)   # judge the new device list by a new mic list

        return self._build_audio_capture()

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    def _assign_sides(self) -> None:
        """With two panels, the lower port is the left one. Give each its side's settings.

        Ports can be renumbered, so the panel opened for left_panel may be the right one.
        """
        if len(self._panels) != 2:
            return
        flags = [self._left_panel._flags, self._right_panel._flags]
        # Without a configured direction: left = right-to-left, right = left-to-right
        for i, (side, bit) in enumerate((("left_panel", 1), ("right_panel", 0))):
            if side not in self._direction_set:
                flags[i] = (flags[i] & ~0x01) | bit
        self._left_panel, self._right_panel = sorted(self._panels, key=lambda p: p.port)
        for panel, new_flags in zip((self._left_panel, self._right_panel), flags):
            if new_flags != panel._flags:
                panel._flags = new_flags
                panel._send_config()

    def run(self) -> None:
        if not self._panels and self._keyboard is None:
            print("ERROR: no outputs configured. Set left_panel.port / right_panel.port "
                  "or keyboard.enabled in config.yaml")
            sys.exit(1)

        print("Connecting to outputs...")
        all_ports = _find_panel_ports()
        claimed: set[str] = set()
        for panel in self._panels:
            available = [p for p in all_ports if p not in claimed]
            if not panel.try_reconnect(available):
                print(f"ERROR: could not connect panel (configured port: {panel._configured_port})")
                if all_ports:
                    print(f"Available serial devices: {', '.join(all_ports)}")
                else:
                    print("No serial devices found. Check that panels are connected and recognized by the system.")
                print("Update the port in config.yaml or pass --left / --right on the command line.")
                sys.exit(1)
            if panel.port != panel._configured_port:
                print(f"  Note: {panel._configured_port} not found; auto-assigned to {panel.port}")
            claimed.add(panel.port)

        self._assign_sides()

        frame_interval = 1.0 / self._target_fps

        device, monitor, monitor_thread, probe_map = self._build_audio_capture()

        last_frame = time.monotonic()
        last_reconnect_check = 0.0
        _RECONNECT_INTERVAL = 5.0  # seconds between panel reconnect attempts

        # Track the default output sink so we can refresh PortAudio's frozen
        # device list when audio routing changes (headphones, sleep/wake, BT).
        last_sink = self._get_default_sink()
        last_sink_check = time.monotonic()
        _SINK_CHECK_INTERVAL = 3.0  # seconds between default-sink polls
        audio_lost = False          # no open stream: rebuild capture, retrying each poll

        try:
            while True:
                # Periodically probe for disconnected panels (sleep/wake device remapping)
                now = time.monotonic()
                if now - last_reconnect_check >= _RECONNECT_INTERVAL:
                    last_reconnect_check = now
                    self._reconnect_panels()
                    if self._keyboard:
                        self._keyboard.try_connect()

                # Detect default-sink changes (headphones plugged in, sleep/wake,
                # Bluetooth) and rebuild capture so the new output monitor — which
                # PortAudio can't see in its boot-time snapshot — becomes usable.
                if now - last_sink_check >= _SINK_CHECK_INTERVAL:
                    last_sink_check = now
                    cur_sink = self._get_default_sink()
                    sink_changed = cur_sink is not None and cur_sink != last_sink
                    if sink_changed or audio_lost:
                        if sink_changed:
                            print(f"  Default audio sink changed: {last_sink} -> {cur_sink} "
                                  f"— re-detecting audio devices…")
                            last_sink = cur_sink
                        try:
                            device, monitor, monitor_thread, probe_map = self._reinit_audio(monitor)
                            audio_lost = False
                        except Exception as e:
                            print(f"  ERROR: Failed to open audio: {e} — will retry")
                            monitor, audio_lost = None, True
                        last_frame = time.monotonic()
                        continue

                # Check for auto-switch signal (non-blocking)
                # wait_for_switch returns True only when a new switch is signalled
                # and clears the event, so repeated calls won't re-trigger.
                if monitor is not None:
                    if monitor.wait_for_switch(timeout=0):
                        # A switch was signalled — clear the event so we don't
                        # re-trigger on every loop iteration.
                        monitor._switch_event.clear()
                        # The monitor already updated current_index.
                        # Look up device from the monitor's probe list (which may
                        # have been updated by _refresh_devices).
                        new_probe = monitor._probes[monitor.current_index]
                        new_device = new_probe.device
                        new_name = new_probe.name
                        self._stream.stop()
                        try:
                            self._switch_device(new_device, new_name)
                        except Exception as e:
                            print(f"  ERROR: Failed to switch to device {new_name}: {e}")
                            # The old stream is closed and the device list is out of date:
                            # Easy Effects removes nodes like "Equalizer" when audio stops.
                            print("  Re-detecting audio devices…")
                            audio_lost, last_sink_check = True, 0.0
                            continue
                        # Sync the main-loop probe pointer and start the persistence
                        # lock from this moment so the monitor doesn't re-probe.
                        self._current_probe = probe_map[new_device]
                        self._current_probe._last_active = time.monotonic()
                        print("  Resume streaming...")

                # Accumulate audio into per-channel ring buffers (circular, no roll)
                try:
                    left_chunk, right_chunk = self._audio_q.get(timeout=0.2)
                except queue.Empty:
                    continue

                n   = len(left_chunk)
                ptr = self._ring_ptr
                end = ptr + n
                if end <= self._fft_size:
                    self._ring_left[ptr:end]  = left_chunk
                    self._ring_right[ptr:end] = right_chunk
                else:
                    split = self._fft_size - ptr
                    self._ring_left[ptr:]      = left_chunk[:split]
                    self._ring_left[:n - split] = left_chunk[split:]
                    self._ring_right[ptr:]      = right_chunk[:split]
                    self._ring_right[:n - split] = right_chunk[split:]
                self._ring_ptr = end % self._fft_size

                now = time.monotonic()
                if now - last_frame < frame_interval:
                    continue
                last_frame = now

                # Unroll circular buffer into a contiguous window for FFT
                ptr = self._ring_ptr
                if ptr == 0:
                    left_window  = self._ring_left
                    right_window = self._ring_right
                else:
                    left_window  = np.concatenate((self._ring_left[ptr:],  self._ring_left[:ptr]))
                    right_window = np.concatenate((self._ring_right[ptr:], self._ring_right[:ptr]))

                bars_l, peaks_l = self._process(left_window,  self._smooth_left)
                bars_r, peaks_r = self._process(right_window, self._smooth_right)

                def _build_eq(bars, peaks, tracker):
                    pad = NUM_BANDS - self._num_bars
                    h = bars.tolist() + [0] * pad
                    if self._peaks_enabled:
                        pa, pb = tracker.update(peaks)
                        p = pa.tolist() + [0] * pad
                        b = pb.tolist() + [0] * pad
                    else:
                        p = [0] * NUM_BANDS
                        b = [0] * NUM_BANDS
                    return h, p, b

                h_l, p_l, b_l = _build_eq(bars_l, peaks_l, self._peak_tracker_left)
                h_r, p_r, b_r = _build_eq(bars_r, peaks_r, self._peak_tracker_right)

                if self._left_panel:
                    self._left_panel.send_eq(h_l, p_l, b_l)
                if self._right_panel:
                    self._right_panel.send_eq(h_r, p_r, b_r)
                if self._keyboard:
                    self._keyboard.send(self._smooth_left, self._smooth_right, now)

        except KeyboardInterrupt:
            print("\nStopping...")
            zeros = [0] * NUM_BANDS
            for panel in self._panels:
                panel.send_eq(zeros, zeros, zeros)
        finally:
            if self._stream is not None:
                try:
                    self._stream.stop()
                    self._stream.close()
                except Exception:
                    pass
            for panel in self._panels:
                panel.close()
            if self._keyboard:
                self._keyboard.close()
            # Stop the monitor thread
            if monitor is not None:
                monitor.stop()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Framework LED Matrix Audio Visualizer",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("-c", "--config", default="config.yaml",
                   help="Path to YAML config file (default: config.yaml)")
    p.add_argument("--left", metavar="PORT",
                   help="Left panel serial port (e.g. /dev/ttyACM0)")
    p.add_argument("--right", metavar="PORT",
                   help="Right panel serial port (e.g. /dev/ttyACM1)")
    p.add_argument("--left-dir", choices=["left", "right"], default=None,
                   help="Left panel bar extension direction (default from config)")
    p.add_argument("--right-dir", choices=["left", "right"], default=None,
                   help="Right panel bar extension direction (default from config)")
    p.add_argument("--left-freq", choices=["top", "bottom"], default=None,
                   help="Left panel low-frequency position (default from config)")
    p.add_argument("--right-freq", choices=["top", "bottom"], default=None,
                   help="Right panel low-frequency position (default from config)")
    p.add_argument("--bars", type=int, metavar="N",
                   help="Number of frequency bars 1-34 (default from config)")
    p.add_argument("--fps", type=int, metavar="N",
                   help="Target frame rate (default from config)")
    p.add_argument("--no-peaks", action="store_true",
                   help="Disable peak indicators on the panels and the keyboard")
    p.add_argument("--no-panel-peaks", action="store_true",
                   help="Disable peak indicators on the LED panels only")
    p.add_argument("--no-keyboard-peaks", action="store_true",
                   help="Disable peak indicators on the keyboard only")
    p.add_argument("--no-auto-switch", action="store_true",
                   help="Disable auto-switching to the loudest audio source")
    p.add_argument("--allow-mics", action="store_true",
                   help="Include microphone devices in auto-switch candidate list")
    p.add_argument("--list-devices", action="store_true",
                   help="List audio input devices and exit")
    p.add_argument("--device", metavar="INDEX_OR_NAME",
                   help="Audio input device index or substring of name")
    p.add_argument("--clear", action="store_true",
                   help="Send an all-zero frame to each panel (blanks the display) and exit")
    return p.parse_args()


def main() -> None:
    args = parse_args()

    if args.list_devices:
        print(sd.query_devices())
        return

    # Load config file (optional)
    cfg_path = Path(args.config)
    if cfg_path.exists():
        with open(cfg_path) as f:
            cfg: dict = yaml.safe_load(f) or {}
    else:
        if args.config != "config.yaml":
            print(f"WARNING: config file not found: {cfg_path}")
        cfg = {}

    # Auto-assign ports from detected panels if not set in config or CLI
    detected = _find_panel_ports()
    if not cfg.get("left_panel", {}).get("port") and not args.left and len(detected) >= 1:
        cfg.setdefault("left_panel", {})["port"] = detected[0]
    if not cfg.get("right_panel", {}).get("port") and not args.right and len(detected) >= 2:
        cfg.setdefault("right_panel", {})["port"] = detected[1]

    # CLI overrides
    if args.left:
        cfg.setdefault("left_panel", {})["port"] = args.left
    if args.right:
        cfg.setdefault("right_panel", {})["port"] = args.right
    if args.left_dir:
        cfg.setdefault("left_panel", {})["direction"] = args.left_dir
    if args.right_dir:
        cfg.setdefault("right_panel", {})["direction"] = args.right_dir
    if args.left_freq:
        cfg.setdefault("left_panel", {})["freq_start"] = args.left_freq
    if args.right_freq:
        cfg.setdefault("right_panel", {})["freq_start"] = args.right_freq
    if args.bars:
        cfg.setdefault("visualization", {})["num_bars"] = args.bars
    if args.fps:
        cfg.setdefault("visualization", {})["target_fps"] = args.fps
    if args.no_peaks or args.no_panel_peaks or args.no_keyboard_peaks:
        viz = cfg.setdefault("visualization", {})
        kcfg = cfg["keyboard"] = cfg.get("keyboard") or {}
        kcfg.setdefault("peaks", viz.get("peaks", True))  # resolve before changing the panels
        if args.no_peaks or args.no_panel_peaks:
            viz["peaks"] = False
        if args.no_peaks or args.no_keyboard_peaks:
            kcfg["peaks"] = False
    if args.device:
        cfg.setdefault("audio", {})["source"] = args.device
    if args.allow_mics:
        cfg.setdefault("audio", {})["allow_mics"] = True

    if args.clear:
        zeros = [0] * NUM_BANDS
        for side in ("left_panel", "right_panel"):
            port = cfg.get(side, {}).get("port")
            if not port:
                continue
            panel = Panel(port, flags=0, fade_min=0)
            try:
                panel.connect()
                panel.send_eq(zeros, zeros, zeros)
            finally:
                panel.close()
        return

    AudioVisualizer(cfg, auto_switch=not args.no_auto_switch, allow_mics=args.allow_mics).run()


if __name__ == "__main__":
    main()
