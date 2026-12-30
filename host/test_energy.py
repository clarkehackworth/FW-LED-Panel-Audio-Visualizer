"""Energy metric must ignore DC: a stuck rail is not audio."""
import numpy as np

def energy(x):
    return float(np.std(x))

def test():
    rail = np.full(4096, -1.0, dtype=np.float32)          # broken node
    quiet = np.random.default_rng(0).normal(0, 0.05, 4096) # real quiet audio
    assert energy(rail) < 1e-6, energy(rail)
    assert energy(quiet) > energy(rail)
    # DC offset on real audio doesn't inflate it
    assert abs(energy(quiet + 0.7) - energy(quiet)) < 1e-9

def test_capture_filter():
    """Real capture sources (mics) must be excluded; sink monitors kept."""
    import importlib.util as u, sounddevice as sd
    ns = {}
    src = open(__file__.replace("test_energy.py", "audio_viz.py")).read()
    exec(compile(src.split("class AudioVisualizer")[0], "av", "exec"), ns)
    caps = ns["_pactl_capture_names"]()
    if not caps:
        return  # no PulseAudio/PipeWire here, nothing to assert
    for c in caps:
        assert ns["_is_microphone"](c), c
        assert not ns["_is_microphone"]("monitor of " + c)


def test_fft_dbfs():
    """A full-scale sine must read ~0 dBFS after normalisation, not +48."""
    N = 1024
    h = np.hanning(N).astype(np.float32)
    gain = 2.0 / float(h.sum())
    t = np.arange(N) / 48000.0
    sine = np.sin(2 * np.pi * 1000 * t)          # bin-centred enough at N=1024
    sp = np.abs(np.fft.rfft(sine * h)) * gain
    db = 20 * np.log10(sp.max() + 1e-10)
    assert -1.0 < db < 0.5, db
    # half-scale sine -> ~-6 dBFS
    sp2 = np.abs(np.fft.rfft(0.5 * sine * h)) * gain
    assert -7.0 < 20 * np.log10(sp2.max()) < -5.0


def _load():
    ns = {}
    src = open(__file__.replace("test_energy.py", "audio_viz.py")).read()
    exec(compile(src.split("class AudioVisualizer")[0], "av", "exec"), ns)
    return ns


def test_stale_current_index():
    """A refresh that shrinks _probes must not IndexError on a stale index."""
    ns = _load()
    probe = ns["_ProbeDevice"](0, 48000, 1024)
    probe.name = "default"
    mon = ns["AudioMonitor"]([probe], None, 48000, probe_map={})
    mon._current_index = 5           # points far past the single probe
    mon._refresh_devices({})         # used to raise IndexError
    assert mon._current_index < max(len(mon._probes), 1)

    # and with no probes at all
    mon._probes = []
    mon._current_index = 3
    mon._refresh_devices({})


def test_pactl_cache_keeps_last_good():
    """A failed pactl read must not wipe a known-good capture set."""
    ns = _load()
    good = {"some microphone"}
    ns["_capture_cache"] = (0.0, good)          # stale (forces a re-read)
    import subprocess
    orig = subprocess.run
    subprocess.run = lambda *a, **k: (_ for _ in ()).throw(OSError("pactl gone"))
    try:
        assert ns["_pactl_capture_names"]() == good
    finally:
        subprocess.run = orig


def test_keyboard_render():
    """Bass is on the left; waterfall moves down; bars rise from the bottom."""
    ns = _load()
    bass = np.zeros(34); bass[0] = 1.0
    quiet = np.zeros(34)

    kb = ns["KeyboardOutput"]("waterfall", 0.6, 30)
    first = kb.render(bass)
    assert set(kb._row[first > 0]) == {0} and set(kb._col[first > 0]) == {0}
    seen = [set(kb._row[kb.render(quiet) > 0]) for _ in range(20)]
    assert [r for s in seen for r in s] == [1, 2, 3, 4, 5], seen

    kb = ns["KeyboardOutput"]("bars", 0.6, 30)
    assert set(kb._row[kb.render(bass * 0.5) > 0]) == {3, 4, 5}
    assert kb.render(np.ones(34)).min() > 0
    for n in range(1, 35):   # any num_bars, and no band is lost
        for band in range(n):
            one = np.zeros(n); one[band] = 1.0
            # not == 255: the top row has fewer keys than there are columns
            assert kb.render(one).max() > 0, (n, band)


def test_keyboard_mirror():
    """Bars grow from both outer edges to the center, one channel per side."""
    ns = _load()
    make = lambda **k: ns["KeyboardOutput"]("mirror", 0.6, 30, **k)
    kb, quiet, full = make(), np.zeros(34), np.ones(34)
    lit = lambda l, r: kb.render_sides(l, r, 0.0)[:, 0].astype(int)

    assert lit(quiet, quiet).max() == 0
    assert lit(full, full).min() > 0                      # reaches the center
    left = lit(full, quiet)
    assert (left[kb._is_left] > 0).all() and (left[~kb._is_left] == 0).all()

    half = lit(full * 0.5, full * 0.5)                    # outer half only
    assert (half[kb._depth < 0.4] > 0).all() and (half[kb._depth > 0.6] == 0).all()
    before = np.zeros(97, int)
    for step in range(101):                               # louder never darkens a key
        after = lit(full * step / 100, full * step / 100)
        assert (after >= before).all(); before = after
    order = np.argsort(kb._depth)                         # bright edge, dim tip
    assert (np.diff(before[order]) <= 0).all() and before.max() == 255

    bass = quiet.copy(); bass[0] = 1.0
    assert set(kb._row[lit(bass, bass) > 0]) == {0}
    kb = make(freq_start="bottom")
    assert set(kb._row[lit(bass, bass) > 0]) == {5}

    white = make().render_sides(full, full, 3.0)
    assert (white[:, 0] == white[:, 1]).all() and (white[:, 1] == white[:, 2]).all()
    kb = make(color="cycle", cycle_seconds=9)
    edge = int(np.argmin(kb._depth))
    colors = [tuple(int(c) for c in kb.render_sides(full, full, t)[edge]) for t in (0, 3, 6, 9)]
    assert colors == [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 0, 0)], colors

    rgb = lambda kb, t=0.0: tuple(int(c) for c in kb.render_sides(full, full, t)[edge])
    assert rgb(make(color_hex="#ff8000")) == (255, 128, 0)
    kb = make(color="cycle", cycle_seconds=9, color_hex="0000ff")
    assert [rgb(kb, t) for t in (100, 103)] == [(0, 0, 255), (255, 0, 0)]   # starts at the hex
    for bad in (None, 112233, "#fff", "white"):
        try:
            make(color_hex=bad)
        except ValueError:
            continue
        raise AssertionError(bad)

    for style in ("mirror", "scroll"):                    # brightness = the brightest key
        for b in (0, 128, 255):
            kb = ns["KeyboardOutput"](style, 0.6, 30, brightness=b)
            for _ in range(20):
                frame = kb.render_sides(full, full, 0.0)
            assert frame.max() == round((b / 255) ** 2 * 255), (style, b, frame.max())
    dim = make(brightness=40, fade_min=60).render_sides(full, full, 0.0)
    assert dim.min() == dim.max()                         # the tip is never brighter than the start


def test_keyboard_scroll():
    """A short sound starts at both edges and moves to the center, then leaves."""
    ns = _load()
    kb = ns["KeyboardOutput"]("scroll", 0.6, 30)
    quiet, bass = np.zeros(34), np.zeros(34)
    bass[0] = 1.0
    frames = [kb.render_sides(bass if i == 0 else quiet, bass * 0.5 if i == 0 else quiet, 0.0)[:, 0]
              for i in range(19)]
    top = kb._row == 0
    assert all((f[~top] == 0).all() for f in frames)       # bass stays in its row
    for side, level in ((kb._is_left, 255), (~kb._is_left, 128)):
        depths = [kb._depth[side & (f > 0)].mean() for f in frames if f[side].any()]
        assert depths == sorted(depths) and depths[0] < 0.1 and depths[-1] > 0.8, depths
        assert {int(v) for f in frames for v in f[side]} == {0, level}   # loudness = brightness
        hits = sum((f[side & top] > 0).astype(int) for f in frames)
        assert (hits == 1).all()                           # passes every key once
    assert frames[-1].max() == 0


def test_keyboard_peaks():
    """One key per bar marks the peak, holds, then falls back to the base."""
    ns = _load()
    make = lambda style, **k: ns["KeyboardOutput"](style, 0.6, 30, peaks=(3, 1.0, 5.0), **k)
    quiet, bass = np.zeros(34), np.zeros(34)
    bass[0] = 1.0

    kb = make("mirror")                                   # horizontal
    draw = lambda l, r: kb.render_sides(l, r, 0.0)[:, 0]
    draw(bass, quiet)
    depths = []
    for _ in range(40):
        lit = np.flatnonzero(draw(quiet, quiet))
        assert len(lit) <= 1 and all(kb._is_left[lit]) and all(kb._row[lit] == 0)
        depths += list(kb._depth[lit])
    assert depths[0] == depths[1] > 0.8 and depths[-1] < 0.1   # held, then fell
    assert depths == sorted(depths, reverse=True)
    assert len(lit) == 0                                  # and disappears

    kb = make("bars")                                     # vertical
    kb.render(bass)
    rows = []
    for _ in range(40):
        frame = kb.render(quiet)
        lit = np.flatnonzero(frame)
        assert len(lit) <= 1 and all(frame[lit] >= ns["KEY_COLORS"])   # white
        rows += list(kb._row[lit])
    assert rows[0] == rows[1] == 0 and rows[-1] == 5 and rows == sorted(rows)
    assert len(lit) == 0

    # Gamma shortens bars but not peaks, so peaks stay visible past the tip
    kb = make("mirror", scale=2.0)
    frame = kb.render_sides(np.full(34, 0.7), quiet, 0.0)[:, 0].astype(int)
    assert (frame[kb._is_left & (kb._depth > 0.62)] == 255).sum() == 6

    # Every peak position on every bar has its own row and side
    for style in ("mirror", "bars"):
        kb = make(style)
        for bar, leds in enumerate(kb._peak_led):
            if style == "mirror":
                assert set(kb._row[leds]) == {bar % 6} and set(kb._is_left[leds]) == {bar < 6}
            else:
                assert list(kb._row[leds]) == [5, 4, 3, 2, 1, 0]
    for style in ("scroll", "waterfall"):
        assert make(style)._peak_tracker is None


def test_peaks_separate():
    """Panel and keyboard peaks can be switched independently, by config or flag."""
    import sys, tempfile, unittest.mock as mock
    import audio_viz as av

    def run(config, *flags):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml") as f:
            f.write(config); f.flush()
            seen = []
            with mock.patch.object(sys, "argv", ["audio_viz.py", "-c", f.name, *flags]), \
                 mock.patch.object(av, "_find_panel_ports", return_value=[]), \
                 mock.patch.object(av.AudioVisualizer, "run", lambda self: seen.append(self)):
                av.main()
        return seen[0]._peaks_enabled, seen[0]._keyboard._peak_tracker is not None

    kb = "keyboard: {enabled: true}\n"
    assert run(kb) == (True, True)
    assert run(kb + "visualization: {peaks: false}") == (False, False)      # keyboard follows
    assert run("keyboard: {enabled: true, peaks: false}") == (True, False)
    assert run("keyboard: {enabled: true, peaks: true}\nvisualization: {peaks: false}") == (False, True)
    assert run(kb, "--no-peaks") == (False, False)
    assert run(kb, "--no-panel-peaks") == (False, True)
    assert run(kb, "--no-keyboard-peaks") == (True, False)
    assert run("keyboard: {enabled: true, peaks: true}", "--no-peaks") == (False, False)


def test_peak_brightness():
    """Panels and keyboard have their own peak brightness; dimmer peaks fade as slowly."""
    import audio_viz as av
    def make(viz, kb):
        v = av.AudioVisualizer({"visualization": viz, "keyboard": {"enabled": True, **kb}})
        one = lambda t: int(t.update(np.ones(len(t._peaks)))[1][0])
        return one(v._peak_tracker_left), one(v._peak_tracker_right), one(v._keyboard._peak_tracker)
    assert make({}, {}) == (255, 255, 255)
    assert make({"peak_brightness": 100}, {}) == (100, 100, 100)       # keyboard follows
    assert make({"peak_brightness": 100}, {"peak_brightness": 200}) == (100, 100, 200)
    assert make({}, {"peak_brightness": 0}) == (255, 255, 0)
    assert make({"peak_brightness": 999}, {"peak_brightness": -5}) == (255, 255, 0)

    dim, full = (av.PeakTracker(1, 3, 1.0, 10.0, b) for b in (100, 255))
    seen = [(dim.update(np.array([9 * (i == 0)]))[1][0], full.update(np.array([9 * (i == 0)]))[1][0])
            for i in range(30)]
    assert all(abs(d - f * 100 / 255) <= 1 for d, f in seen) and seen[-1] == (0, 0)

    # On the keys: dimmer setting, dimmer peak, in both peak styles
    for style in ("mirror", "bars"):
        shown = []
        for b in (0, 100, 255):
            kb = av.KeyboardOutput(style, 0.6, 30, scale=8.0, peaks=(3, 1.0, 5.0), peak_brightness=b)
            lv = np.full(34, 0.6)                         # high gamma: almost no bar
            frame = kb.render_sides(lv, lv, 0.0)[:, 0] if style == "mirror" else kb.render(lv)
            shown.append(int(frame.max()))
        assert shown[0] < shown[1] < shown[2], (style, shown)


def test_keyboard_outward():
    """Reversed: bars, scrolling and peaks start in the center, sides unchanged."""
    ns = _load()
    make = lambda style, **k: ns["KeyboardOutput"](style, 0.6, 30, direction="outward", **k)
    x = np.array(ns["key_stream"].POSITIONS)[:, 0]
    center = np.abs(x - 112) / 112                        # 0 = center, 1 = edge
    quiet, full = np.zeros(34), np.ones(34)

    kb = make("mirror")
    half = kb.render_sides(full * 0.5, full * 0.5, 0.0)[:, 0].astype(int)
    assert (half[center < 0.4] > 0).all() and (half[center > 0.6] == 0).all()
    left = kb.render_sides(full, quiet, 0.0)[:, 0]
    assert (left[x < 112] > 0).all() and (left[x >= 112] == 0).all()
    assert left[x < 112][np.argmin(center[x < 112])] == left.max()   # brightest in the center

    kb = make("scroll")
    frames = [kb.render_sides(full * (i == 0), full * (i == 0), 0.0)[:, 0] for i in range(19)]
    where = [center[f > 0].mean() for f in frames if f.any()]
    assert where == sorted(where) and where[0] < 0.1 and where[-1] > 0.9, where

    kb = make("mirror", peaks=(3, 1.0, 5.0))
    kb.render_sides(full, full, 0.0)
    where = [center[f > 0].mean() for f in (kb.render_sides(quiet, quiet, 0.0)[:, 0] for _ in range(20)) if f.any()]
    assert where == sorted(where, reverse=True) and where[0] > 0.9 and where[-1] < 0.1, where


def test_keyboard_freq_start():
    """The keyboard has its own setting, and follows the left panel without one."""
    import audio_viz as av
    bass = np.zeros(34); bass[0] = 1.0

    def bass_rows(panel, **kb):
        v = av.AudioVisualizer({"left_panel": panel, "keyboard": {"enabled": True, "peaks": True, **kb}})
        for _ in range(20):   # long enough for scroll to cross the keys
            frame = v._keyboard.render_sides(bass, bass, 0.0)[:, 0]
        return set(v._keyboard._row[frame > 0])

    bottom = {"freq_start": "bottom"}
    for style in ("mirror", "scroll"):
        for direction in ("inward", "outward"):
            k = dict(style=style, direction=direction)
            assert bass_rows({}, **k) == {0} and bass_rows(bottom, **k) == {5}
            assert bass_rows({}, freq_start="bottom", **k) == {5}
            assert bass_rows(bottom, freq_start="top", **k) == {0}


def test_panel_direction():
    """Two panels: config directions are used, and follow the side, not the opened port."""
    import unittest.mock as mock
    import audio_viz as av

    def sides(left, right, ports=("/dev/ttyACM0", "/dev/ttyACM3")):
        v = av.AudioVisualizer({"left_panel": {"port": "a", **left}, "right_panel": {"port": "b", **right}})
        for panel, port in zip(v._panels, ports):
            panel.port = port
        with mock.patch.object(av.Panel, "_send_config"):
            v._assign_sides()
        assert v._left_panel.port == "/dev/ttyACM0"
        return v._left_panel._flags, v._right_panel._flags

    swapped = ("/dev/ttyACM3", "/dev/ttyACM0")
    assert sides({}, {}) == (1, 0)                        # default
    a, b = {"direction": "left", "mirror": True}, {"direction": "right", "mirror": True}
    assert sides(a, b) == sides(a, b, swapped) == (1, 0)
    assert sides(b, a) == sides(b, a, swapped) == (0, 1)  # reversed
    assert sides({**a, "freq_start": "bottom"}, b, swapped) == (3, 0)


def test_keyboard_unplug():
    """Losing the keyboard must not stop the visualizer."""
    ns = _load()

    class Gone:
        def indexed(self, _): raise OSError("No such device")
        def __exit__(self, *_): raise OSError("No such device")

    kb = ns["KeyboardOutput"]("waterfall", 0.6, 30)
    kb._kb = Gone()
    kb.send(np.ones(34), np.ones(34), 1.0)
    assert kb._kb is None
    kb.send(np.ones(34), np.ones(34), 2.0)
    kb.close()


def test_auto_switch_avoids_mics():
    """A mic missed by one pactl read is never kept, and refreshes don't lose the current device."""
    import subprocess, threading, types
    ns = _load()
    out = lambda *names: types.SimpleNamespace(stdout="".join(
        f"Description: {n}\nMonitor of Sink: n/a\n" for n in names))
    orig, listed = subprocess.run, ["Headset"]
    subprocess.run = lambda *a, **k: out(*listed)
    ns["sd"] = types.SimpleNamespace(query_devices=lambda: [
        {"index": i, "name": n, "max_input_channels": 2, "max_output_channels": 2, "hostapi": 2}
        for i, n in enumerate(devices)])
    devices = ["Easy Effects Source", "Gone Sink", "Laptop Analog Stereo", "Output Level Meter"]

    def monitor(current, **k):
        probes = []
        for i, n in enumerate(devices):
            probes.append(ns["_ProbeDevice"](i, 48000, 1024)); probes[-1].name = n
        mon = ns["AudioMonitor"](probes, 0, 48000, probe_map={}, **k)
        mon._switch_event, mon._current_index = threading.Event(), current
        return mon
    try:
        ns["_pactl_capture_names"](max_age=0)
        assert not ns["_is_microphone"](devices[2])       # the race: not listed yet
        mon = monitor(2)
        assert not mon._leave_mic()
        listed[:] = ["Easy Effects Source", "Laptop Analog Stereo"]
        ns["_pactl_capture_names"](max_age=0)
        listed[:] = ["Headset"]                           # missing again: still known
        ns["_pactl_capture_names"](max_age=0)
        assert ns["_is_microphone"](devices[2])

        probed = []
        for p in mon._probes:
            p.probe = lambda n=p.name: probed.append(n)
        mon._current_index = 0
        mon._probe_all()
        assert probed == ["Gone Sink", "Output Level Meter"], probed

        mon._current_index = 2                            # stuck on the mic
        devices[1] = "Spectrum"                           # and a device goes away
        mon._refresh_devices({})
        assert mon._probes[mon._current_index].name == "Laptop Analog Stereo"
        assert mon._leave_mic() and mon._switch_event.is_set()
        assert mon._probes[mon._current_index].name == "Easy Effects Source"
        assert not mon._leave_mic()                       # stays there

        for i in range(3):                                # repeated refreshes are quiet
            mon = monitor(3) if i == 0 else mon
            changed, _ = mon._refresh_devices({})
            assert mon._probes[mon._current_index].name == "Output Level Meter"
            assert not changed or i == 0
        assert not monitor(2, allow_mics=True)._leave_mic()
        mon = monitor(2); mon._initial_device = 2         # audio.source names the mic
        assert not mon._leave_mic()
    finally:
        subprocess.run = orig


def test_failed_switch_recovers():
    """If the new device can't be opened, capture is rebuilt, and retried until it works."""
    import threading, types
    import audio_viz as av
    v = av.AudioVisualizer({"keyboard": {"enabled": False}, "left_panel": {}, "right_panel": {}})
    calls, clock = [], [100.0]
    probe = types.SimpleNamespace(device=5, name="Equalizer")
    event = threading.Event(); event.set()
    mon = types.SimpleNamespace(wait_for_switch=lambda timeout: event.is_set(), _switch_event=event,
                                _probes=[probe], current_index=0)
    v._keyboard = types.SimpleNamespace(try_connect=lambda: None, close=lambda: None)
    v._stream = types.SimpleNamespace(stop=lambda: None, close=lambda: None)
    v._get_default_sink = lambda: "sink"
    v._build_audio_capture = lambda: (0, mon, None, {})
    def switch(*a):
        calls.append("switch"); raise RuntimeError("gone")
    def reinit(old):
        calls.append("reinit")
        if len(calls) < 4:
            raise RuntimeError("still gone")
        return 0, None, None, {}
    def get(timeout):
        clock[0] += 1
        if clock[0] > 120:
            raise KeyboardInterrupt
        raise av.queue.Empty
    v._switch_device, v._reinit_audio = switch, reinit
    v._audio_q = types.SimpleNamespace(get=get)
    real, av.time = av.time, types.SimpleNamespace(monotonic=lambda: clock[0])
    try:
        v.run()
    finally:
        av.time = real
    assert calls == ["switch", "reinit", "reinit", "reinit"], calls


if __name__ == "__main__":
    test(); test_capture_filter(); test_fft_dbfs()
    test_stale_current_index(); test_pactl_cache_keeps_last_good(); test_auto_switch_avoids_mics(); test_failed_switch_recovers()
    test_keyboard_render(); test_keyboard_mirror(); test_keyboard_scroll(); test_keyboard_peaks(); test_peaks_separate(); test_peak_brightness(); test_keyboard_outward(); test_keyboard_freq_start(); test_panel_direction(); test_keyboard_unplug()
    print("ok")
