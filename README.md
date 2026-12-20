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
.venv/bin/pip install -r requirements.txt   # pyaudio needs the portaudio system package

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
.venv/bin/python audio2joystic.py --list      # list input devices, use -d N to pick one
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

### How the decoding works

- The audio is thresholded halfway between its two levels. The polarity is detected from the
  sync gap, and the channel count is taken from the frame.
- Each pulse edge is located with sub-sample precision from the area under the transition, which
  gives about 1 us of noise at rest.
- Channel value = time between two pulse starts. A gap > 3 ms is the frame sync.

### Tuning

| Option | Default | Effect |
|---|---|---|
| `--smooth` | 1.0 | 1-euro filter min cutoff (Hz). Lower = steadier at rest, 0 = off |
| `--beta` | 0.05 | 1-euro speed coefficient. Higher = less lag on fast moves |
| `--deadzone` | 0.02 | center deadzone for self-centering sticks (fraction of travel) |
| `--calibrate` | | timed routine: keep the sticks centered, then move everything to its extremes |

Without a calibration file every channel is mapped linearly from 1000–2000 us (the standard PPM
range, so 1500 us = center) and no deadzone is applied. Calibration finds out which channels are
self-centering sticks, maps them around their measured center and applies the deadzone to them.
