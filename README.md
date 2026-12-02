# HeadONE turntable control

Small Python scripts that rotate an edelkrone HeadONE V2 used as a turntable,
through the [edelkrone Python SDK](https://pypi.org/project/edelkrone/) over
Bluetooth Low Energy.

## Setup

The macOS system Python (3.9) is too old; the SDK needs Python 3.11+. The
project uses a virtual environment created with `uv`:

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -U edelkrone
```

Bluetooth access must be allowed for the terminal app that runs the scripts
(here, Ghostty). Close the edelkrone phone app first: a unit connected to
another program does not advertise and cannot be found.

## How the turntable is controlled

- The unit reports layout `tilt_only`, so its single motor is the SDK's
  **`tilt`** axis. Rotation is `device.move.joystick(tilt=speed)`; `pan` is
  ignored.
- `speed` is a fraction of maximum speed, from -1 to 1, and must be re-sent
  about every 100 ms.
- **Positive speed turns the platform counter-clockwise** seen from above and
  increases the reported angle.
- Measured: speed 0.1 for 3 s turned the platform about 7.2 degrees (about
  2.4 degrees/s per 10% speed). Linearity at other speeds is not verified.
- The reported angle is the unit's own reference. The unit reports
  `calibrated: False`, so 0 degrees is not a physical mark on the platform.
- The SDK has no "move to angle" command, only stored poses.

## Scripts

All commands are run from this directory. Both scripts move the equipment.
Clear the platform first and keep the unit's stop button within reach. Each
script stops the motor on any exit, including Ctrl+C.

### `rotate.py SPEED SECONDS`

Rotates at a fixed speed for a fixed time.

```bash
.venv/bin/python rotate.py 0.1 3     # counter-clockwise, 10% speed, 3 s
.venv/bin/python rotate.py -0.1 3    # clockwise
```

Limits: `0 < |SPEED| <= 0.5`, `0 < SECONDS <= 30`.

### `goto.py TARGET_DEG [MAX_SPEED]`

Turns to an absolute angle as the unit reports it. It drives the joystick,
reads the angle every 100 ms and slows down near the target.

```bash
.venv/bin/python goto.py 0           # go to 0 degrees at up to 10% speed
.venv/bin/python goto.py 90 0.15     # up to 15% speed
```

Stops when within 1 degree of the target, after 45 s, or if the angle stops
changing for 3 s (a limit or a blockage). `MAX_SPEED` must be in `(0, 0.2]`;
the default is 0.1.

## Checking the connection without moving anything

```bash
.venv/bin/python -m edelkrone.examples.read_device
```

Lists units in range and prints identity, firmware, capabilities and live
readings. Nothing moves.

## Device

| | |
|---|---|
| Model | HeadONE V2 |
| Address | `F8:B3:B7:A9:57:94` (set as `MAC` in each script) |
| Firmware | 1.10 (radio 0.36) |
| SDK | `edelkrone` 0.1.4 |

If you use a different unit, change `MAC` at the top of `rotate.py` and
`goto.py`.

## Safety

- Describe the motion and confirm it before running it.
- Keep the path clear of people, cables and objects.
- Never work around the SDK's or the firmware's speed or travel limits.
- Do not leave motion code running unattended.
- Stop with Ctrl+C or the stop button on the unit.
