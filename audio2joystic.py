#!/usr/bin/env python3
"""Convert the PPM trainer/simulator signal of an RC transmitter (audio jack) into a virtual joystick.

The transmitter outputs a PPM frame: N short separator pulses followed by a long sync gap.
The time between the starts of two consecutive pulses is the channel value (~1000-2000 us).

The decoder:
  * thresholds the audio halfway between its low and high levels (so DC offset and gain don't matter),
  * detects the polarity automatically (the sync gap is the level held for a long time),
  * locates every pulse edge with sub-sample precision and measures pulse-to-pulse intervals,
  * writes each channel to a uinput joystick as soon as its closing edge has arrived.

Audio is captured through PipeWire's JACK interface with a small forced quantum (64 samples by default),
which keeps the time from the edge reaching the sound card to the joystick event at about 2 ms.

Original script by artgopi (https://github.com/artgopi/audio2joystic), based on
ppmadapter by nigelsim (https://github.com/nigelsim/ppmadapter). Rewritten by silvio2402.
"""

import argparse
import subprocess
import json
import math
import os
import sys
import time

import numpy as np


def _early_quantum():
    # PipeWire reads PIPEWIRE_QUANTUM when the JACK client is created, and PortAudio (imported by
    # sounddevice) creates it at import time, so it has to be set before that import.
    q = 64
    for i, a in enumerate(sys.argv):
        if a == "--quantum" and i + 1 < len(sys.argv):
            q = int(sys.argv[i + 1])
        elif a.startswith("--quantum="):
            q = int(a.split("=", 1)[1])
    if q > 0:
        os.environ.setdefault("PIPEWIRE_QUANTUM", f"{q}/48000")
    return q


QUANTUM = _early_quantum()
import queue  # noqa: E402
import sounddevice as sd  # noqa: E402

AXES_NAMES = ["ABS_X", "ABS_Y", "ABS_Z", "ABS_RX", "ABS_RY", "ABS_RZ", "ABS_THROTTLE", "ABS_RUDDER"]
SYNC_US = 3000  # an interval longer than this is the sync gap
AXIS_MAX = 32767
DEFAULT_CAL = os.path.join(os.path.expanduser("~"), ".config", "audio2joystick.json")


def list_devices():
    for i, d in enumerate(sd.query_devices()):
        if d["max_input_channels"] > 0:
            api = sd.query_hostapis(d["hostapi"])["name"]
            print(f"{i:3d}: [{api}] {d['name']} ({d['max_input_channels']} in)")


def pick_device(spec):
    """Device index: the given index/name, else the first JACK (PipeWire) capture device, else the default."""
    devs = sd.query_devices()
    if spec is not None:
        if spec.isdigit():
            return int(spec)
        for i, d in enumerate(devs):
            if spec.lower() in d["name"].lower() and d["max_input_channels"] > 0:
                return i
        sys.exit(f"No input device matching {spec!r} (see --list)")
    for i, d in enumerate(devs):
        api = sd.query_hostapis(d["hostapi"])["name"]
        if "JACK" in api and d["max_input_channels"] >= 1 and not d["name"].startswith(("PipeWire ALSA", "PortAudio")):
            return i
    print("JACK/PipeWire capture device not found, falling back to the default device (higher latency)", file=sys.stderr)
    return None


class AudioInput:
    """Callback-driven capture: blocks are handed over through a queue as soon as PortAudio delivers them."""

    def __init__(self, device, rate, blocksize):
        self.q = queue.Queue()
        self.xruns = 0
        info = sd.query_devices(device, "input")
        self.nch = min(2, info["max_input_channels"])
        self.stream = sd.InputStream(device=device, channels=self.nch, samplerate=rate, dtype="int16",
                                     blocksize=blocksize, latency="low", callback=self._cb)
        self.name = info["name"]

    def _cb(self, indata, frames, t, status):
        if status:
            self.xruns += 1
        # age of the newest sample in this block when the callback fired (from PortAudio's ADC timestamp)
        age = (t.currentTime - t.inputBufferAdcTime) - (frames - 1) / self.stream.samplerate
        self.q.put((indata.copy(), age, time.perf_counter()))

    def __enter__(self):
        self.stream.start()
        return self

    def __exit__(self, *a):
        self.stream.stop()
        self.stream.close()

    def read(self, timeout=1.0):
        """Returns (samples, age of the newest sample at callback time in s, perf_counter at callback) or None."""
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            return None


class PPMDecoder:
    """Streaming PPM decoder with sub-sample edge timing.

    Edge positions are computed from the area under the transition (sum of the normalized samples
    in a small window around the threshold crossing). For a band-limited edge this is accurate to a
    small fraction of a sample, unlike snapping to the threshold crossing. Keep the input gain low
    enough that the signal is not digitally clipped, or the edges become hard steps.
    """

    W = 3  # half window (samples) around each edge
    HIST = 2048  # samples of history used to estimate the signal levels

    def __init__(self, rate):
        self.rate = rate
        self.sync_samples = SYNC_US * 1e-6 * rate
        self.idle = None           # signal level between pulses
        self.pulse = None          # signal level during pulses
        self.pulse_high = None     # polarity: True if the separator pulses are the high level
        self.tail = np.zeros(0, np.float32)
        self.tail_start = 0        # absolute index of tail[0]
        self.last_edge = None      # absolute (fractional) sample index of the last pulse start
        self.channels = []
        self.in_frame = False
        self.clip_warned = False
        self.hist = np.zeros(0, np.float32)
        self.since_levels = 0
        self.thr = None
        self.edges = []            # closing edge of each channel of the current frame
        self.frame_edges = []      # closing edges of the frames returned by the last feed()
        self.updates = []          # (channel index, value us, absolute sample index of its closing edge) from the last feed()

    def _detect_polarity(self, bits):
        # The sync gap is the longest run of one level; pulses are the opposite level.
        edges = np.flatnonzero(np.diff(bits.astype(np.int8))) + 1
        if len(edges) < 4:
            return None
        runs = np.diff(edges)
        longest = np.argmax(runs)
        if runs[longest] < self.sync_samples:
            return None
        return not bits[edges[longest]]

    def _update_levels(self):
        """Estimate threshold, polarity and the idle/pulse levels from the history. False if there is no signal."""
        h = self.hist
        lo, hi = np.percentile(h, 2), np.percentile(h, 98)
        if hi - lo < 200:
            self.thr = None
            return False
        self.thr = (lo + hi) / 2
        bits = h > self.thr
        if self.pulse_high is None:
            if len(h) < self.HIST:
                return True
            self.pulse_high = self._detect_polarity(bits)
            if self.pulse_high is None:
                return True
            if not getattr(self, "quiet", False):
                print(f"Signal found, pulses are {'high' if self.pulse_high else 'low'}", file=sys.stderr)
        p = bits == self.pulse_high
        idle = np.median(h[~p]) if (~p).any() else lo
        pulse = np.median(h[p]) if p.any() else hi
        if self.idle is None:
            self.idle, self.pulse = idle, pulse
        else:
            self.idle += 0.5 * (idle - self.idle)
            self.pulse += 0.5 * (pulse - self.pulse)
        return True

    def _reset(self):
        self.last_edge = None
        self.channels = []
        self.in_frame = False

    def feed(self, x):
        """Feed int16 samples, return a list of complete frames (lists of channel values in microseconds)."""
        frames = []
        self.updates = []
        self.frame_edges = []
        if not self.clip_warned and np.count_nonzero(np.abs(x) >= 32000) > 8:
            print("Warning: input is clipping, lower the capture volume for better precision", file=sys.stderr)
            self.clip_warned = True
        buf = np.concatenate((self.tail, x.astype(np.float32)))
        start = self.tail_start
        W = self.W
        keep = 2 * W + 1
        self.tail, self.tail_start = buf[-keep:], start + len(buf) - keep

        # Signal levels come from a rolling history (a small chunk may contain no edge at all) and are
        # recomputed about every 1024 samples, so tiny low-latency chunks stay cheap.
        self.hist = np.concatenate((self.hist, x))[-self.HIST:]
        self.since_levels += len(x)
        if self.thr is None or self.since_levels >= 1024:
            self.since_levels = 0
            if not self._update_levels():
                self._reset()
                return frames
        if self.thr is None or self.pulse_high is None:
            return frames
        thr = self.thr
        p = (buf > thr) == self.pulse_high

        # pulse starts whose full window lies in buf and that weren't handled in the previous call
        idx = np.flatnonzero(p[1:] & ~p[:-1]) + 1
        idx = idx[(idx >= W) & (idx <= len(buf) - W)]
        if self.last_edge is not None:
            idx = idx[idx + start > self.last_edge + 1]
        if len(idx) == 0:
            return frames
        u = np.clip((buf - self.idle) / (self.pulse - self.idle), 0.0, 1.0)
        win = np.stack([u[idx + k] for k in range(-W, W)], axis=1)
        edges = idx + W - win.sum(axis=1) + start

        for e in edges:
            if self.last_edge is not None:
                dt = e - self.last_edge
                us = dt * 1e6 / self.rate
                if dt > self.sync_samples:
                    # sync gap: this pulse starts a new frame (the previous one is complete)
                    if self.in_frame and len(self.channels) >= 4:
                        frames.append(self.channels)
                        self.frame_edges.append(self.edges)
                    self.channels = []
                    self.edges = []
                    self.in_frame = True
                elif self.in_frame:
                    if 500 <= us <= 2600:
                        self.updates.append((len(self.channels), us, e))
                        self.channels.append(us)
                        self.edges.append(e)
                    else:  # glitch: drop frame
                        self.channels = []
                        self.edges = []
                        self.in_frame = False
            self.last_edge = e
        return frames


class OneEuroFilter:
    """Adaptive low-pass: strong smoothing when still (kills jitter), little lag when moving fast.
    See https://gery.casiez.net/1euro/"""

    def __init__(self, min_cutoff=1.0, beta=0.05, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = self.dx = self.t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.t is None or t <= self.t:
            self.x, self.dx, self.t = x, 0.0, t
            return x
        dt = t - self.t
        self.t = t
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx += a_d * ((x - self.x) / dt - self.dx)
        cutoff = self.min_cutoff + self.beta * abs(self.dx)
        self.x += self._alpha(cutoff, dt) * (x - self.x)
        return self.x


class ChannelMap:
    """Maps a channel in microseconds to -1..1 using calibrated min/center/max."""

    def __init__(self, lo=1000.0, hi=2000.0, center=None, deadzone=0.0):
        self.lo, self.hi, self.center, self.deadzone = lo, hi, center, deadzone

    def __call__(self, us):
        if self.center is None:  # non-centering channel (throttle, switches): plain linear
            v = 2 * (us - self.lo) / (self.hi - self.lo) - 1
        elif us >= self.center:
            v = (us - self.center) / (self.hi - self.center)
        else:
            v = (us - self.center) / (self.center - self.lo)
        v = max(-1.0, min(1.0, v))
        if self.deadzone and self.center is not None:
            m = abs(v)
            v = 0.0 if m < self.deadzone else math.copysign((m - self.deadzone) / (1 - self.deadzone), v)
        return v


def setup_input(args, quiet=False):
    """Select the PulseAudio/PipeWire input port and gain (the desktop may switch them back on its own)."""
    if not args.port:
        return
    src = args.source or subprocess.run(["pactl", "get-default-source"], capture_output=True, text=True).stdout.strip()
    cmds = [["pactl", "set-source-port", src, args.port], ["pactl", "set-source-mute", src, "0"]]
    if args.volume:
        cmds.append(["pactl", "set-source-volume", src, args.volume])
    for c in cmds:
        r = subprocess.run(c, capture_output=True, text=True)
        if r.returncode and not quiet:
            print(f"Warning: {' '.join(c)} failed: {r.stderr.strip()}", file=sys.stderr)
    if not quiet:
        print(f"Input: {src} port {args.port}" + (f" volume {args.volume}" if args.volume else ""), file=sys.stderr)


def pick_channel(audio, rate, seconds=1.0):
    """The combo jack can deliver the PPM signal on either channel (the other one may carry a
    differentiated copy); use the one that decodes the most frames."""
    if audio.nch == 1:
        return 0
    blocks, n = [], 0
    while n < rate * seconds:
        b = audio.read()
        if b is None:
            break
        blocks.append(b[0])
        n += len(b[0])
    if not blocks:
        return 0
    data = np.concatenate(blocks)
    counts = []
    for ch in range(audio.nch):
        dec = PPMDecoder(rate)
        dec.quiet = True
        counts.append(sum(len(dec.feed(data[i:i + 256, ch])) for i in range(0, len(data), 256)))
    best = int(np.argmax(counts))
    print(f"Using input channel {best + 1} ({counts} frames per channel)", file=sys.stderr)
    return best


def decode_blocks(audio, dec, ch, args=None):
    """Yield (updates, frames, timing) for every audio block; re-select the input port if the signal disappears.
    timing = (absolute index of the newest sample, its age at callback time, perf_counter at callback)."""
    last_signal = time.monotonic()
    n_total = 0
    while True:
        b = audio.read()
        now = time.monotonic()
        if b is not None:
            x, age, t_cb = b
            n_total += len(x)
            frames = dec.feed(x[:, ch])
            if dec.updates:
                last_signal = now
            yield dec.updates, frames, (n_total - 1, age, t_cb)
        if args is not None and args.port and now - last_signal > 2:
            print("\nNo PPM signal for 2s, re-selecting input port...", file=sys.stderr)
            setup_input(args, quiet=True)
            last_signal = now


def frames_only(blocks):
    for _, frames, _ in blocks:
        yield from frames


def calibrate(frames, path, seconds):
    def collect(duration, msg):
        print(msg, file=sys.stderr)
        out, end = [], time.monotonic() + duration
        for f in frames:
            out.append(f)
            left = end - time.monotonic()
            print(f"\r  {max(left, 0):4.1f}s  " + " ".join(f"{int(v):5d}" for v in f), end="", file=sys.stderr, flush=True)
            if left <= 0:
                break
        print(file=sys.stderr)
        n = max(set(map(len, out)), key=[len(f) for f in out].count)
        return np.array([f for f in out if len(f) == n])

    for i in range(3, 0, -1):
        print(f"Center the sticks, throttle down. Starting in {i}...", file=sys.stderr)
        time.sleep(1)
    rest = collect(2, "Hold still: measuring center...")
    moved = collect(seconds, f"Now move ALL sticks and switches to their full extremes, in circles, for {seconds}s...")
    n = min(rest.shape[1], moved.shape[1])
    cal = []
    for i in range(n):
        c = float(np.median(rest[:, i]))
        allv = np.concatenate([rest[:, i], moved[:, i]])
        lo, hi = float(np.percentile(allv, 0.5)), float(np.percentile(allv, 99.5))
        span = hi - lo
        if span < 200:
            print(f"  ch{i + 1}: barely moved ({lo:.0f}-{hi:.0f}), keeping default 1000-2000", file=sys.stderr)
            lo, hi, center = 1000.0, 2000.0, None
        else:
            # self-centering if the resting point is well inside the range
            center = c if 0.25 < (c - lo) / span < 0.75 else None
        cal.append({"min": round(lo, 1), "max": round(hi, 1), "center": None if center is None else round(center, 1)})
        kind = f"center {center:.0f}" if center is not None else "linear"
        print(f"  ch{i + 1} ({AXES_NAMES[i]}): {lo:.0f} - {hi:.0f}, {kind}", file=sys.stderr)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fh:
        json.dump({"channels": cal}, fh, indent=2)
    print(f"Saved calibration to {path}", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--device", help="input device index or name (default: PipeWire's JACK capture device)")
    ap.add_argument("--quantum", type=int, default=64,
                    help="PipeWire quantum in samples to force while running (default 64 = 1.3 ms); 0 = don't force")
    ap.add_argument("--channel", type=int, help="input channel 1/2 carrying the signal (default: auto)")
    ap.add_argument("-l", "--list", action="store_true", help="list input devices and exit")
    ap.add_argument("--source", help="PipeWire/PulseAudio source name (default: the default source)")
    ap.add_argument("--port", default="analog-input-headphone-mic",
                    help="input port to select, '' to leave it alone (default analog-input-headphone-mic)")
    ap.add_argument("--volume", default="8%", help="input volume to set (default 8%%); too high clips and costs precision")
    ap.add_argument("-r", "--rate", type=int, default=48000, help="sample rate (default 48000)")
    ap.add_argument("-c", "--calibrate", action="store_true", help="run timed calibration and save it")
    ap.add_argument("--cal-time", type=float, default=10, help="seconds to move the sticks during calibration")
    ap.add_argument("--cal-file", default=DEFAULT_CAL, help=f"calibration file (default {DEFAULT_CAL})")
    ap.add_argument("--deadzone", type=float, default=0.02, help="center deadzone for centering sticks, 0-1 (default 0.02)")
    ap.add_argument("--smooth", type=float, default=0,
                    help="1-euro filter min cutoff in Hz, e.g. 1.0; lower = smoother at rest but adds lag on slow "
                         "moves (default 0 = off)")
    ap.add_argument("--beta", type=float, default=0.05, help="1-euro speed coefficient: higher = less lag on fast moves")
    ap.add_argument("-n", "--dry-run", action="store_true", help="don't create a joystick, only print values")
    ap.add_argument("-v", "--verbose", action="store_true", help="print values")
    ap.add_argument("--stats", type=float, metavar="SECONDS",
                    help="measure latency (edge at the ADC -> joystick event sent) for SECONDS, print it and exit")
    args = ap.parse_args()

    if args.list:
        list_devices()
        return

    setup_input(args)
    out = None if args.calibrate else setup_output(args)
    device = pick_device(args.device)
    audio = AudioInput(device, args.rate, QUANTUM if QUANTUM > 0 else 0)
    with audio:
        print(f"Audio: {audio.name}, quantum {os.environ.get('PIPEWIRE_QUANTUM', 'default')}", file=sys.stderr)
        ch = args.channel - 1 if args.channel else pick_channel(audio, args.rate)
        dec = PPMDecoder(args.rate)
        blocks = decode_blocks(audio, dec, ch, args)
        if args.calibrate:
            calibrate(frames_only(blocks), args.cal_file, args.cal_time)
            return
        run(args, blocks, out)


def report_latency(lat, args):
    lat = np.array(lat) * 1000
    print(f"\nLatency from a channel's closing edge at the ADC to the joystick event "
          f"({len(lat)} values in {args.stats:.0f}s):", file=sys.stderr)
    print(f"  mean {lat.mean():.2f} ms   median {np.median(lat):.2f} ms   p99 {np.percentile(lat, 99):.2f} ms"
          f"   max {lat.max():.2f} ms", file=sys.stderr)


def setup_output(args):
    """Axis mapping, filters and the uinput device (created before audio starts, so no audio queues up meanwhile)."""
    maps = [ChannelMap(deadzone=args.deadzone) for _ in AXES_NAMES]
    if os.path.exists(args.cal_file):
        with open(args.cal_file) as fh:
            for m, c in zip(maps, json.load(fh)["channels"]):
                m.lo, m.hi, m.center = c["min"], c["max"], c["center"]
        print(f"Loaded calibration from {args.cal_file}", file=sys.stderr)
    else:
        print("No calibration found, using 1000-2000us. Run with --calibrate for best results.", file=sys.stderr)
    filters = [OneEuroFilter(args.smooth, args.beta) for _ in AXES_NAMES]

    ui = None
    if not args.dry_run:
        from evdev import AbsInfo, UInput, ecodes
        axes = [getattr(ecodes, n) for n in AXES_NAMES]
        info = AbsInfo(value=0, min=-AXIS_MAX, max=AXIS_MAX, fuzz=0, flat=0, resolution=0)
        try:
            ui = UInput({ecodes.EV_ABS: [(a, info) for a in axes],
                         ecodes.EV_KEY: [ecodes.BTN_TRIGGER, ecodes.BTN_THUMB]},
                        name="audio2joystick", vendor=0x1209, product=0x0001, version=1)
        except PermissionError:
            sys.exit("No permission for /dev/uinput. Run with sudo, or install the udev rule from the README.")
        print(f"Virtual joystick created: {ui.device.path}", file=sys.stderr)
    else:
        axes = ecodes = None
    return maps, filters, ui, axes, ecodes


def run(args, blocks, out):
    maps, filters, ui, axes, ecodes = out
    print("Listening... (Ctrl+C to stop)", file=sys.stderr)
    n_axes = len(AXES_NAMES)
    last_n, last_out, shown = None, [None] * n_axes, [0] * n_axes
    last_print = 0.0
    try:
        lat, t_stop = [], (time.monotonic() + args.stats) if args.stats else None
        for updates, frames, (last_idx, age, t_cb) in blocks:
            for f in frames:
                if len(f) != last_n:
                    last_n = len(f)
                    print(f"\nDecoding {last_n} channels", file=sys.stderr)
            # every channel goes out as soon as its closing edge has been decoded
            changed = False
            t = time.monotonic()
            for i, us, _ in updates:
                if i >= n_axes:
                    continue
                if args.smooth > 0:
                    us = filters[i](us, t)
                v = int(round(maps[i](us) * AXIS_MAX))
                shown[i] = v
                if ui and v != last_out[i]:
                    ui.write(ecodes.EV_ABS, axes[i], v)
                    last_out[i] = v
                    changed = True
            if changed:
                ui.syn()
            if t_stop:
                t_sent = time.perf_counter()
                lat += [(last_idx - e) / args.rate + age + (t_sent - t_cb) for _, _, e in updates]
                if time.monotonic() > t_stop:
                    report_latency(lat, args)
                    return
            if (args.verbose or args.dry_run) and updates and t - last_print > 0.05:
                last_print = t
                print("\r" + " ".join(f"{v:6d}" for v in shown), end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if ui:
            ui.close()

if __name__ == "__main__":
    main()
