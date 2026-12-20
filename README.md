# audio2joystic
Convert audio sent by remote RC to virtual joystick.

I use this script to convert the signal sent by my remote controller that have as audio output used to simulator
The audio is available through a 3.5mm jack, that I connect to my computer using a 3.5 to 3.5 audio cable.

I just test it with my remote and with Linux.

I use it to practice in the excellent RC Quadcopter Racing Simulator - https://fpv-freerider.itch.io/fpv-freerider

This code is based on the work from https://github.com/nigelsim/ppmadapter, but as been substential modified, to
 be more reliable and reduce CPU usage.
 
Using an oscilloscope I check that my controller output a signal simillar to:

```
___  ___  ___  ___  _____________________
  
   __   __   __   __
```
   
 Where the top space varies when the stick are moved.

## Setup (Linux)

```sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt   # sounddevice needs the portaudio system package
# low latency needs PipeWire's JACK interface (Arch: pipewire-jack); without it the default device is used

# allow your user to create virtual joysticks (once)
echo uinput | sudo tee /etc/modules-load.d/uinput.conf && sudo modprobe uinput
echo 'KERNEL=="uinput", SUBSYSTEM=="misc", TAG+="uaccess", OPTIONS+="static_node=uinput"' | sudo tee /etc/udev/rules.d/60-uinput-joystick.rules
sudo udevadm control --reload && sudo udevadm trigger /dev/uinput
```

## Usage

```sh
.venv/bin/python audio2joystic.py             # create the virtual joystick
.venv/bin/python audio2joystic.py -n          # dry run: print decoded channel values (us) only
.venv/bin/python audio2joystic.py --calibrate # measure stick min/center/max (saved to ~/.config/audio2joystick.json)
.venv/bin/python audio2joystic.py --list      # list input devices, use -d N (or a name) to pick one
.venv/bin/python audio2joystic.py --stats 10  # measure the latency for 10 s
```

The joystick appears as "audio2joystick" (`/dev/input/js*`). Channels map to
X, Y, Z, RX, RY, RZ, THROTTLE, RUDDER with a range of -32767..32767.

### Audio input

On startup the script selects the input port and gain through PipeWire/PulseAudio (`pactl`),
because desktops tend to switch back to the internal mic. If the signal disappears for 2 s it
selects them again. Defaults: `--port analog-input-headphone-mic --volume 8%` (Realtek combo
jack); pass `--port ''` to leave the input alone.

Keep the gain low. If the signal clips, every edge turns into a hard step and the timing can
only be resolved to whole samples (~21 us at 48 kHz, about 48 steps over the stick travel), which
feels like jumpy sticks. The script warns when the input clips.

The combo jack may carry the signal on either stereo channel (here channel 2; channel 1 had a
differentiated copy). The channel that decodes the most frames is selected at startup, or use `--channel`.

### Latency

Audio is captured through PipeWire's JACK interface with a forced 64-sample quantum (`--quantum`).
Each channel is sent as soon as its closing edge has been decoded, without waiting for the end of
the frame. Measured from a channel's closing edge at the ADC (PortAudio's timestamp) to the
joystick event having been sent:

| Version | Mean | p99 |
|---|---|---|
| Before (PyAudio/ALSA, 1024-sample buffers, output per frame) | 48.9 ms | 62.3 ms |
| Now (JACK, quantum 64, output per channel) | **1.7 ms** | 2.4 ms |

That is about 28x faster. 100x (< 0.5 ms) is not possible on this hardware:

- **Fixed capture latency of the sound card path: 0.67 ms.** PipeWire/PortAudio report this for
  any quantum, so it alone is above 0.49 ms. It doesn't include the codec's ADC filter delay.
- **Smaller quanta lose data.** At 32 samples the mean is 1.13 ms, at 16 samples 0.95 ms (the
  measured floor), but 20-25% of the values are lost to overruns. 64 is the smallest without loss.
- **The decoder** needs 3 samples after an edge (0.06 ms), and processing takes about 0.15 ms.

The transmitter adds far more than all of the above, and no software on the computer can change it:

- **It sends a new frame every 20.00 ms (50 Hz).** A stick movement waits 10 ms on average (up to
  20 ms) until the next frame.
- **Channels 1-4 (the sticks) finish 1.5 / 3.0 / 4.0 / 5.5 ms after the frame starts.**

So from stick movement to joystick event, the total is roughly 10 + 3.5 + 1.7 ≈ 15 ms on average
(before: ≈ 63 ms). Over 13 ms of that is set by the PPM protocol of the transmitter.

### How the decoding works

- The audio is thresholded halfway between its two levels. The polarity is detected from the
  sync gap, and the channel count is taken from the frame.
- Each pulse edge is located with sub-sample precision from the area under the transition, which
  gives about 1 us of noise at rest.
- Channel value = time between two pulse starts. A gap > 3 ms is the frame sync.
- Noise at rest is about 1 us (0.2% of a stick's half travel), so smoothing is off by default. The
  1-euro filter would add tens of ms of lag on slow movements.

### Tuning

| Option | Default | Effect |
|---|---|---|
| `--smooth` | 0 (off) | 1-euro filter min cutoff (Hz), e.g. 1.0. Steadier at rest, but adds lag on slow moves |
| `--beta` | 0.05 | 1-euro speed coefficient. Higher = less lag on fast moves |
| `--deadzone` | 0.02 | center deadzone for self-centering sticks (fraction of travel) |
| `--calibrate` | | timed routine: keep the sticks centered, then move everything to its extremes |

Without a calibration file every channel is mapped linearly from 1000–2000 us (the standard PPM
range, so 1500 us = center) and no deadzone is applied. Calibration finds out which channels are
self-centering sticks, maps them around their measured center and applies the deadzone to them.
