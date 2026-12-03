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

On Windows the virtual environment's Python is `.venv\Scripts\python.exe`; use
it wherever `.venv/bin/python` appears below.

Bluetooth access must be allowed for the terminal app that runs the scripts
(here, Ghostty). Close the edelkrone phone app first: a unit connected to
another program does not advertise and cannot be found.

## How the turntable is controlled

- The unit's single motor is the SDK's **`pan`** or **`tilt`** axis, depending
  on the layout it reports (`device.info.axes`: `pan_only` or `tilt_only`). The
  unit decides that at power-on from its orientation (lying on its side it
  reported `tilt_only`, flat it reported `pan_only`). Rotation is
  `device.move.joystick(<axis>=speed)` and the angle is
  `device.status.pose.<axis>_deg`; an axis that is not in the layout is
  ignored. Both scripts take the axis from the connected unit and refuse to
  move unless it reports exactly one pan or tilt rotation axis.
- `speed` is a fraction of maximum speed, from -1 to 1, and must be re-sent
  about every 100 ms.
- **Positive speed increases the reported angle** (measured for both layouts).
  Which way that turns the platform seen from above depends on how the unit
  sits and which axis it reports; do not assume counter-clockwise.
- Measured: the steady rate is about 3.1 degrees/s per 10% speed, linear from
  0.05 to 0.20 and the same in both directions. Motion starts 0.3-0.5 s after
  the command, takes about 2 s to reach speed, and coasts 0.5-2.6 degrees after
  a stop, so a short timed move such as 0.1 for 3 s gives only about 7 degrees
  and varies by about +-1-2 degrees. Details: [CALIBRATION.md](CALIBRATION.md).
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
.venv/bin/python rotate.py 0.1 3     # 10% speed, 3 s, in the direction of increasing reported angle
.venv/bin/python rotate.py -0.1 3    # the other way
```

Limits: `0 < |SPEED| <= 0.5`, `0 < SECONDS <= 30`.

### `goto.py TARGET_DEG [MAX_SPEED]`

Turns to an absolute angle as the unit reports it. It drives the joystick,
reads the angle every 100 ms and slows down near the target.

```bash
.venv/bin/python goto.py 0           # go to 0 degrees at up to 10% speed
.venv/bin/python goto.py 90 0.15     # up to 15% speed
```

Stops when within 1 degree of the target, after 45 s, if the angle stops
changing for 3 s (a limit or a blockage), or if the angle moves the wrong way
by more than 2 degrees. `MAX_SPEED` must be in `(0, 0.2]`; the default is 0.1.

## Checking the connection without moving anything

```bash
.venv/bin/python -m edelkrone.examples.read_device
```

Lists units in range and prints identity, firmware, capabilities and live
readings. Nothing moves.

## Measuring the unit with a VIVE tracker

`trackcal.py` measures how accurately the HeadONE turns and reports its angle. A VIVE tracker screwed to the
turning part is the independent angle reference: the tool reads its orientation 100 times a second through
OpenVR (as a background application, it never starts SteamVR), computes how far it turned about the real
rotation axis, and compares that with the angle the HeadONE reports, at standstill. Each run writes a CSV and
a JSON file to `runs/` (not in git); `analyze.py` recomputes every number from them.

What it needs:

- SteamVR running headless with the tracker switched on and seen by two base stations. The
  [SteamVR-OSC](https://github.com/mnaganov/SteamVR-OSC) repository sets that up (no headset, no Steam).
- `openvr==2.12.1401` in the virtual environment: `uv pip install --python .venv/bin/python openvr==2.12.1401`.
- The tracker serial (`--serial`, default `LHR-3642A33E`) and the unit's address (`--mac`, default
  `F8:B3:B7:A9:57:94`). `--hone-axis pan|tilt` forces the axis; by default it is the layout's single axis.

Subcommands (`.venv/bin/python trackcal.py <subcommand> -h` lists the options):

| subcommand | what it does | moves the unit |
|---|---|---|
| `check` | 10 s of tracker and HeadONE noise and update rates (`--duration`, `--no-hone`) | no |
| `direction` | joystick `+speed` then `-speed` (default 0.1 for 3 s): the sign between joystick, reported angle and tracker | yes |
| `steps` | a full turn in 30° steps and back, speed up to 0.1, standstill averages at every stop: scale, error pattern, backlash, return error (`--step`, `--turns`, `--align-grid`) | yes |
| `repeat` | stores poses A (here) and B (A + 45°), then arrives 5 round trips by stored-pose moves and 5 by the goto loop; clears the two slots it used | yes |
| `speeds` | joystick 0.05, 0.10, 0.15, 0.20 for 5 s each, forward then back: rate, start latency, ramp, stop, linearity | yes |

The moving subcommands cap the joystick at 0.2 (0.1 for `steps` and `repeat`) and a move at 30 s, stop the
motor on any exit including Ctrl+C, and abort on the first sign of trouble (lost tracking, no motion, wrong way).
`steps`, `repeat` and `speeds` need the signs that `direction` measures: `--relation` (reported angle =
relation x tracker angle, default -1) and, for `steps`, `--drive-sign` (default +1).

```bash
.venv/bin/python trackcal.py check
.venv/bin/python trackcal.py direction
.venv/bin/python analyze.py                          # the newest log in runs/
.venv/bin/python analyze.py runs/<log>.csv
.venv/bin/python analyze.py --compare-steps NEW.csv OLD.csv [OLD2.csv ...]   # error pattern: HeadONE or tracker?
.venv/bin/python -B test_trackcal.py                 # self-test, no hardware needed
```

The results of the measurements are in [CALIBRATION.md](CALIBRATION.md). In short: stored-pose moves repeat to
about 0.01°; the reported angle has a systematic, angle-dependent error of about ±0.5 to 0.7° that belongs to the
HeadONE, not to the tracker; and the reported angle restarts at about -90° at every power-on.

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
