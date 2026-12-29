# Framework LED Matrix Audio Visualizer

![Demo](assets/demo.gif)

Real-time FFT frequency-bar visualizer for the Framework 16 LED input-module
panels.  Both left and right panels display the same audio spectrum; the bar
direction on each side is mirrored and configurable at runtime.

It can also drive the Framework 16 RGB keyboard at the same time, with several styles.
See [Keyboard](#keyboard-optional-linux).

```
Left panel (← bars)        Right panel (bars →)
┌─────────┐                ┌─────────┐
│░░░░░████│ low            │████░░░░░│ low
│░░░░░░░██│                │██░░░░░░░│
│░████████│                │████████░│
│░░░░█████│                │█████░░░░│
│░░░░░░███│                │███░░░░░░│
│░░░░░░░░░│ high           │░░░░░░░░░│ high
└─────────┘                └─────────┘
```

## How it works

- **Host** (`host/audio_viz.py`) captures system audio playback (PulseAudio/
  PipeWire on Linux; WASAPI loopback on Windows), computes an FFT, maps it to
  up to 34 log-spaced frequency bands, and sends bar heights + peaks + brightness
  to each panel over USB serial (~54 bytes per panel per frame).
- **Firmware** (patched `inputmodule-rs`) receives two new commands
  (`SetEQConfig` / `DisplayEQ`) and renders the bar graph directly on the panel,
  handling the direction logic in hardware.  The host sends only heights; the
  panel draws them.  This is ~26× less data than sending full column pixel data.

## Quick start

### 1 — Flash custom firmware

```bash
cd firmware
bash setup.sh          # installs toolchain, clones repo, patches, builds
```

Then follow the flash instructions printed at the end.  Repeat for both panels.

### 2 — Install host dependencies

```bash
cd host
pip install -r requirements.txt
```

`sounddevice` requires PortAudio.  Install the system library if `pip install` fails:

```bash
sudo dnf install portaudio-devel   # Fedora
sudo apt install libportaudio2     # Debian/Ubuntu
# Windows: no extra step — PortAudio is bundled with the sounddevice wheel
```

### 3 — Configure

Edit `host/config.yaml`:

- Set `left_panel.port` and `right_panel.port` to your panel devices.
  - **Linux**: find them with `ls /dev/ttyACM*` (plug/unplug to identify which is which).
  - **Windows**: find them in Device Manager → Ports (COM & LPT) — look for `COMx`.
- Set `left_panel.direction` and `right_panel.direction` (`left` or `right`). With
  `mirror: true` this is the way the bars grow. Swap both to reverse the panels.
- Adjust `num_bars`, `freq_min/max`, `target_fps` to taste; see
  [Tuning tips](#tuning-tips) for the dB range and smoothing settings.

#### Keyboard (optional, Linux)

The spectrum can also be shown on a Framework 16 RGB (ANSI) keyboard running the
`main` branch of [this QMK fork](https://github.com/clarkehackworth/qmk_firmware).
Set `keyboard.enabled` and pick a `keyboard.style`:

| Style | What it shows |
|---|---|
| `mirror` | Like the panels: bars grow from the far left and right edges toward the center, one stereo channel per side. Single colour, bright at the edge and fading to `bar_fade_min` at the tip. `color: color` uses `color_hex`; `color: cycle` starts there and moves through all colours |
| `scroll` | Same layout and colour options as `mirror`, but new audio appears at both edges and moves in to the center over `fall_seconds`. Louder is brighter |
| `waterfall` | Newest audio on the top row, scrolling down, bass on the left |
| `bars` | Bars rising from the bottom row, bass on the left |

`direction: outward` reverses `mirror` and `scroll`, so they start in the center and move
out to the edges.

`mirror` and `bars` also show peak keys. `keyboard.peaks` turns them on or off separately
from the panels (`visualization.peaks`), and `keyboard.peak_brightness` sets their brightness
separately (`visualization.peak_brightness`). The hold, fall and fade settings apply to both.

After three silent seconds, or when the program exits, the normal keyboard lighting returns.
`python3 host/key_stream.py info` checks whether the firmware supports it.

#### Audio source

**Linux** — `audio.source: auto` finds the first PipeWire/PulseAudio `.monitor`
source automatically.  Run `--list-devices` to see inputs; set `audio.source` to
an index or name substring if auto-detection picks the wrong one.

**Windows** — `audio.source: auto` uses WASAPI loopback on the default output
device (speakers/headphones), capturing whatever is playing back.  Run
`--list-devices` and look at the **output** device list if you need to target a
specific device.  To capture a microphone instead, set `audio.wasapi_loopback: false`.

```bash
python3 host/audio_viz.py --list-devices
```

### 4 — Run

```bash
# Linux
python3 host/audio_viz.py
python3 host/audio_viz.py --left /dev/ttyACM0 --right /dev/ttyACM1

# Windows
python host/audio_viz.py
python host/audio_viz.py --left COM3 --right COM4
```

### CLI flags

| Flag | Description |
|---|---|
| `-c FILE` | Config file path (default: `config.yaml`) |
| `--left PORT` | Left panel serial port |
| `--right PORT` | Right panel serial port |
| `--left-dir left\|right` | Override left bar extension direction |
| `--right-dir left\|right` | Override right bar extension direction |
| `--left-freq top\|bottom` | Override left panel low-frequency position |
| `--right-freq top\|bottom` | Override right panel low-frequency position |
| `--bars N` | Number of frequency bars (1-34) |
| `--fps N` | Target frame rate |
| `--no-peaks` | Disable peak-hold indicators on the panels and keyboard |
| `--no-panel-peaks` | Disable them on the panels only |
| `--no-keyboard-peaks` | Disable them on the keyboard only |
| `--device IDX` | Audio device index or name substring from `--list-devices` |
| `--list-devices` | Print audio devices and exit |
| `--clear` | Blank both panels and exit |

## Firmware protocol

Two new commands are added to the existing USB ACM serial protocol
(`[0x32, 0xAC, cmd, ...]`):

| Command | ID | Payload | Description |
|---|---|---|---|
| `SetEQConfig` | `0x1D` | `[flags, fade_min]` | Configure display (flags bit 0: bar direction; bit 1: freq orientation; fade_min: tip brightness 0-255) |
| `DisplayEQ` | `0x21` | `[h0..h33, p0..p33, b0..b33]` | Bar heights + peak positions + peak brightness, each nibble-packed to 17 bytes (51 bytes total) |

`SetEQConfig` is sent once on connect.
`DisplayEQ` is sent every frame (54 bytes total: 2 magic + 1 cmd + 51 data).

## Project layout

```
ledpanels/
├── firmware/
│   ├── setup.sh          # clone, patch, build, flash instructions
│   ├── patch.py          # applies our command additions to inputmodule-rs
│   └── inputmodule-rs/   # created by setup.sh
└── host/
    ├── audio_viz.py      # main script
    ├── key_stream.py     # keyboard streaming (copied from the QMK fork)
    ├── config.yaml       # runtime configuration
    └── requirements.txt
```

## Tuning tips

The spectrum is normalised to **dBFS** — a full-scale sine reads 0 dB, so
`db_floor`/`db_ceiling` are absolute and portable across `fft_size` values.
Typical music sits well below 0: bass around -20 dB, treble around -65 dB.

| Setting | Default | What it does |
|---|---|---|
| `db_floor` | `-100` | dB mapped to an empty bar. Raise it to cut quiet detail, lower it to bring faint treble alive. |
| `db_ceiling` | `-25` | dB mapped to a full bar. Lower it for a hotter, more pegged look. |
| `scale` | `2.0` | Gamma on the bar fill. `1.0` linear, higher pulls the midrange down. Above ~4 the fill collapses to nothing. |
| `attack` | `0.25` | Fraction of the new value blended in on the way up. |
| `decay` | `0.5` | Fraction of the current value kept each frame on the way down. |
| `bar_fade_min` | `100` | Brightness at the bar tip (base is always 255). `0` = hard fade to black. |
| `peaks` | `true` | Show peak indicators on the panels, and on the keyboard unless `keyboard.peaks` is set. |
| `peak_brightness` | `255` | Brightness of a new peak, 0-255. The panels have 16 steps, and values below 17 are dark. |
| `peak_hold_frames` | `5` | Frames a peak stays put before it falls. |
| `peak_fall_speed` | `1.0` | Panel columns a peak falls per frame, scaled to match on the keyboard. |
| `peak_fade_speed` | `10.0` | How fast a peak fades. `10` takes about 26 frames at any `peak_brightness`; `0` = no fade. |

These are under `visualization:`. The keyboard has its own settings under `keyboard:`:

| Setting | Default | What it does |
|---|---|---|
| `enabled` | `true` | Send to the keyboard. Off if the `keyboard:` section is missing. |
| `style` | `mirror` | `mirror`, `scroll`, `waterfall` or `bars`. |
| `direction` | `inward` | `mirror` and `scroll`: `inward` from the outer edges, or `outward` from the center. |
| `freq_start` | `top` | `mirror` and `scroll`: put the low frequencies on the `top` or `bottom` row. Follows `left_panel.freq_start` if left out. |
| `color` | `color` | `mirror` and `scroll`: `color` always uses `color_hex`; `cycle` starts there and moves through all colours. |
| `color_hex` | `"#ffffff"` | The colour as RGB hex. Keep the quotes, because YAML reads a bare `#` as a comment. With `cycle`, white and grays start at red. |
| `brightness` | `255` | `mirror` and `scroll`: full brightness, 0-255. A `mirror` bar starts at this and fades to `bar_fade_min`; in `scroll` it is the loudest sound. Peaks use `peak_brightness`. |
| `cycle_seconds` | `20` | Time for one trip through the colours with `color: cycle`. |
| `fall_seconds` | `0.6` | `scroll` and `waterfall`: approximate time for audio to cross the keys. |
| `peaks` | `true` | `mirror` and `bars`: show peak keys. Follows `visualization.peaks` if left out. |
| `peak_brightness` | `255` | Brightness of a new peak key. Follows `visualization.peak_brightness` if left out. The keyboard dims more steeply than the panels, so the same number looks darker here. |

- **Bass-heavy response**: lower `freq_min` to 40 Hz, lower `db_ceiling` to -30.
- **Snappy attack**: set `attack: 0.95`, `decay: 0.6`.
- **Smooth, glowing decay**: `attack: 0.85`, `decay: 0.88`.
- **Bars look dead at the top end**: lower `db_floor` (quiet treble is below it).
- **Bars pegged at full, blacking out between beats**: raise `db_ceiling` and
  drop `scale` toward `1.0` — a high gamma on a clipped signal is a cliff.
- **No peaks, cleaner look**: `peaks: false` or `--no-peaks`. To change only one device,
  use `--no-panel-peaks` or `--no-keyboard-peaks`.
- **7 bars with gaps**: `num_bars: 7` — the two rightmost columns will stay dark.
