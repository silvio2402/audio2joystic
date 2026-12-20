# audio2joystic

Plug your RC remote into your computer's headphone/mic jack. Your games see it as a joystick.

That's it.

## What you need

- An RC remote with a "simulator" or "trainer" output (a 3.5 mm jack)
- A 3.5 mm to 3.5 mm audio cable
- A Linux computer

## Install (do this once)

Copy and paste these into a terminal, inside this folder.

**1. Install the stuff it needs:**

```sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

If that fails, install `portaudio` with your system's package manager and try again.

**2. Let it make a joystick:** (asks for your password)

```sh
echo uinput | sudo tee /etc/modules-load.d/uinput.conf
sudo modprobe uinput
echo 'KERNEL=="uinput", SUBSYSTEM=="misc", TAG+="uaccess", OPTIONS+="static_node=uinput"' | sudo tee /etc/udev/rules.d/60-uinput-joystick.rules
sudo udevadm control --reload && sudo udevadm trigger /dev/uinput
```

## Use it

1. Plug the cable into the remote and into the computer.
2. Turn the remote on.
3. Run:

```sh
.venv/bin/python audio2joystic.py
```

4. Open your game. Pick the joystick called **audio2joystick**.
5. Press `Ctrl+C` to stop.

## It doesn't work

| Problem | Try this |
|---|---|
| "No PPM signal" | Is the remote on? Is the cable pushed all the way in? |
| "No permission for /dev/uinput" | Do step 2 of Install again |
| "Failed to open the device '/dev/uinput': No such device" | Run `sudo modprobe uinput` |
| Sticks jump around | You might have turned the input volume up. Don't. The program sets it to 8% by itself |
| Sticks are backwards or wrong | Fix it in your game's controller settings |
| Your laptop mic stopped working | The program switched the input to the jack. Switch it back in your sound settings |

## Check it's working

Print the stick numbers instead of making a joystick:

```sh
.venv/bin/python audio2joystic.py -n
```

Wiggle the sticks. The numbers should move.

## Extra buttons (you don't need these)

| Add this | What it does |
|---|---|
| `--calibrate` | Teaches it how far your sticks go. Follow what it says on screen |
| `--stats 10` | Measures how fast it is for 10 seconds |
| `--smooth 1` | Makes the sticks calmer, but a bit slower |
| `--list` | Shows your sound devices |
| `--help` | Shows everything |

## How fast is it?

About 2 ms from the cable to your game. Before this version it was about 49 ms.

Your remote only sends stick positions 50 times a second, so a stick movement can take up to
20 ms to even reach the cable. That part is the remote's fault, and no program can fix it.

## How does it work?

Your remote sends the stick positions as beeps. Each stick is one gap between two beeps, and a
longer gap means the stick is further over. The program listens through the mic jack, measures the
gaps, and moves a fake joystick to match.

## Credits

- Original script by [artgopi](https://github.com/artgopi/audio2joystic)
- Based on [ppmadapter](https://github.com/nigelsim/ppmadapter) by nigelsim
- Rewritten by [silvio2402](https://github.com/silvio2402)

## License

[GPL-3.0](LICENSE), the same license as [ppmadapter](https://github.com/nigelsim/ppmadapter), which this is based on.
