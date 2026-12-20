#!/usr/bin/env python3
"""Convert the PPM trainer/simulator signal of an RC transmitter (audio jack) into a virtual joystick.

The transmitter outputs a PPM frame: N short separator pulses followed by a long sync gap.
The time between the starts of two consecutive pulses is the channel value (~1000-2000 us).

The decoder:
  * thresholds the audio halfway between its low and high levels (so DC offset and gain don't matter),
  * detects the polarity automatically (the sync gap is the level held for a long time),
  * measures pulse-to-pulse intervals in samples and converts them to microseconds,
  * writes each complete frame to a uinput joystick.

Originally based on https://github.com/nigelsim/ppmadapter.
"""

import argparse
import subprocess
import json
import math
import os
import sys
import time

import numpy as np
import pyaudio

AXES_NAMES = ["ABS_X", "ABS_Y", "ABS_Z", "ABS_RX", "ABS_RY", "ABS_RZ", "ABS_THROTTLE", "ABS_RUDDER"]
SYNC_US = 3000  # an interval longer than this is the sync gap
AXIS_MAX = 32767
DEFAULT_CAL = os.path.join(os.path.expanduser("~"), ".config", "audio2joystick.json")


def list_devices(pa):
    for i in range(pa.get_device_count()):
        d = pa.get_device_info_by_index(i)
        if d["maxInputChannels"] > 0:
            print(f"{i:3d}: {d['name']}  ({int(d['defaultSampleRate'])} Hz)")


class PPMDecoder:
    """Streaming PPM decoder with sub-sample edge timing.

    Edge positions are computed from the area under the transition (sum of the normalized samples
    in a small window around the threshold crossing). For a band-limited edge this is accurate to a
    small fraction of a sample, unlike snapping to the threshold crossing. Keep the input gain low
    enough that the signal is not digitally clipped, or the edges become hard steps.
    """

    W = 3  # half window (samples) around each edge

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

    def _reset(self):
        self.last_edge = None
        self.channels = []
        self.in_frame = False

    def feed(self, x):
        """Feed int16 samples, return a list of complete frames (lists of channel values in microseconds)."""
        frames = []
        if not self.clip_warned and np.count_nonzero(np.abs(x) >= 32000) > 8:
            print("Warning: input is clipping, lower the capture volume for better precision", file=sys.stderr)
            self.clip_warned = True
        buf = np.concatenate((self.tail, x.astype(np.float32)))
        start = self.tail_start
        W = self.W
        keep = 2 * W + 1
        self.tail, self.tail_start = buf[-keep:], start + len(buf) - keep

        lo, hi = np.percentile(x, 2), np.percentile(x, 98)
        if hi - lo < 200:  # no signal
            self._reset()
            return frames
        thr = (lo + hi) / 2
        bits = buf > thr

        if self.pulse_high is None:
            self.pulse_high = self._detect_polarity(bits)
            if self.pulse_high is None:
                return frames
            print(f"Signal found, pulses are {'high' if self.pulse_high else 'low'}", file=sys.stderr)

        p = bits == self.pulse_high
        # levels: median of each state, smoothed across chunks
        idle, pulse = np.median(buf[~p]) if (~p).any() else lo, np.median(buf[p]) if p.any() else hi
        if self.idle is None:
            self.idle, self.pulse = idle, pulse
        else:
            self.idle += 0.3 * (idle - self.idle)
            self.pulse += 0.3 * (pulse - self.pulse)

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
                    self.channels = []
                    self.in_frame = True
                elif self.in_frame:
                    if 500 <= us <= 2600:
                        self.channels.append(us)
                    else:  # glitch: drop frame
                        self.channels = []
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


def frames_from(stream, dec, chunk, args=None):
    rate = dec.rate
    last_frame = time.monotonic()
    while True:
        data = np.frombuffer(stream.read(chunk, exception_on_overflow=False), dtype=np.int16)
        got = dec.feed(data)
        now = time.monotonic()
        if got:
            last_frame = now
            yield from got
        elif args is not None and args.port and now - last_frame > 2:
            print("\nNo PPM signal for 2s, re-selecting input port...", file=sys.stderr)
            setup_input(args, quiet=True)
            last_frame = now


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
    ap.add_argument("-d", "--device", type=int, help="PyAudio input device index (default: system default)")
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
    ap.add_argument("--smooth", type=float, default=1.0,
                    help="1-euro min cutoff in Hz: lower = smoother at rest, 0 disables filtering (default 1.0)")
    ap.add_argument("--beta", type=float, default=0.05, help="1-euro speed coefficient: higher = less lag on fast moves")
    ap.add_argument("-n", "--dry-run", action="store_true", help="don't create a joystick, only print values")
    ap.add_argument("-v", "--verbose", action="store_true", help="print values")
    args = ap.parse_args()

    pa = pyaudio.PyAudio()
    if args.list:
        list_devices(pa)
        return

    setup_input(args)
    chunk = 1024
    stream = pa.open(format=pyaudio.paInt16, channels=1, rate=args.rate, input=True,
                     frames_per_buffer=chunk, input_device_index=args.device)
    dec = PPMDecoder(args.rate)
    frames = frames_from(stream, dec, chunk, args)

    if args.calibrate:
        try:
            calibrate(frames, args.cal_file, args.cal_time)
        finally:
            stream.close()
            pa.terminate()
        return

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

    print("Listening... (Ctrl+C to stop)", file=sys.stderr)
    last_n, last_out = None, [None] * len(AXES_NAMES)
    try:
        for frame in frames:
            if len(frame) != last_n:
                last_n = len(frame)
                print(f"\nDecoding {last_n} channels", file=sys.stderr)
            t = time.monotonic()
            out = []
            for i, us in enumerate(frame[:len(AXES_NAMES)]):
                if args.smooth > 0:
                    us = filters[i](us, t)
                out.append(int(round(maps[i](us) * AXIS_MAX)))
            if ui:
                changed = False
                for i, v in enumerate(out):
                    if v != last_out[i]:
                        ui.write(ecodes.EV_ABS, axes[i], v)
                        last_out[i] = v
                        changed = True
                if changed:
                    ui.syn()
            if args.verbose or args.dry_run:
                print("\r" + " ".join(f"{v:6d}" for v in out), end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        pa.terminate()
        if ui:
            ui.close()


if __name__ == "__main__":
    main()
