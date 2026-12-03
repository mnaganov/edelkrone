# HeadONE V2 rotation accuracy measured with a VIVE tracker

## What I did

I used a VIVE Tracker 3.0 as an independent angle reference and measured how accurately the HeadONE turns and reports its angle.

**Setup (temporary):**
- **HeadONE V2:** firmware 1.10, edelkrone SDK 0.1.4. It lay upside down, with the camera plate on the table and the normally fixed part turning on top.
- **Tracker:** screwed to the part that turns, wireless, seen by two base stations. SteamVR ran without a headset.
- **Load:** none. The HeadONE carried only the tracker.

**How the angle is measured:**
- The script `trackcal.py` reads the tracker's orientation 100 times a second.
- It computes how far the tracker has turned about the actual rotation axis since the start. This doesn't depend on how the tracker is mounted.
- It reads the HeadONE's own reported angle about 4 times a second.
- Positions are compared only while both are standing still, averaged over 1 s.
- `analyze.py` recomputes every result from the logs in `runs/`.

**Measurement noise:**
- The tracker at rest: 0.008° standard deviation (0.05° peak-to-peak). Averaged over 1 s it is steady within 0.005°.
- The HeadONE's reading: 0.001° resolution, stable within 0.002°.
- In about 100,000 tracker readings across all tests, none was invalid.

## Results

### 1. Accuracy of the reported angle
Three full-turn runs, each in 30° steps there and back.

| | Result |
|---|---|
| Over a full turn | The HeadONE over-reports by **0.15–0.21°** (0.04–0.06%). At 360° the tracker is back in its starting orientation, which makes it an exact reference for this check. |
| Error depending on angle | **±0.5°, worst 0.6–0.7°** (0.28–0.30° on average). It follows a smooth pattern that **repeats within 0.07°** at the same platform angle (correlation 0.975). |
| Direction of arrival | Arriving backward ends about **0.2° further** than arriving forward at the same reported angle, up to 0.43°. This looks like backlash. |
| Range | The reading has no wrap at 360° and no end stop; it ran continuously up to 735°. |

The 1.5% difference seen on the first short 7° moves was not a scale error. It is part of the ±0.5° angle-dependent error.

### 2. Where the ±0.5° error comes from
I turned the whole HeadONE by about 96° on the table and repeated the test.
- **If it came from the tracker**, the pattern would have moved by the tracker's change in direction. That fits badly: rms difference 0.54°, and the pattern is reversed.
- **What fits:** the same pattern came back unchanged in shape and size (rms difference 0.085°, about the 0.07° the earlier runs differ by among themselves).

So **the error is in the HeadONE's mechanism** (gearing or angle sensor), not in the tracker.

One open point: the pattern came back about 37° away from where I expected it. The most likely cause is that the turning part slipped about 37° relative to the base while the unit was switched off and moved by hand. That is a hypothesis; I couldn't test it.

### 3. Returning to the same position (repeatability)

| Method | Spread at each target |
|---|---|
| **Firmware stored poses** (`poses.move_to`, speed 0.1) | **0.011°** (range 0.027°): at the tracker's own noise. The firmware lands within 0.003° of the stored reading. It overshoots 0.06–0.10° before settling. |
| `goto.py` method (drive until within 1°) | 0.10–0.14° (range up to 0.37°). The 1° stop rule and overshoot cause this. Landings were within 0.2–0.5° of the target. |
| Timed moves (`rotate.py`) | The same 0.1-speed, 3-second command produced 6.7° to 7.5°, so expect about ±1–2°. |

### 4. Speed and timing (joystick)
- **Speed:** **3.1°/s per 10% speed**, from 0.05 up to 0.20, the same in both directions within about 4%.
  - Even 0.05 moves (1.6°/s).
  - The README's earlier 2.4°/s figure was averaged over a short move that included the speed-up.
- **Starting:** the platform starts moving 0.3–0.5 s after the command and takes about 2 s to reach 90% speed. It is still speeding up slightly after 5 s.
- **Stopping:** it slows down 0.2–0.3 s after the stop command, then coasts **0.5–2.6°**.
- **SDK delays:** each joystick call waits about 0.24 s for the device to answer, and each stop call about 1 s. So the joystick can be updated only about 4 times a second, and a stop can arrive up to 0.25 s late.
- **Direction:** positive speed always raises the reported angle. Which way that turns in the room depends on the mode:
  - In tilt mode the platform turned **clockwise seen from above**.
  - In pan mode it turned **counter-clockwise**, although the unit lay the same way.

### 5. Rotation axis
- **Tilt from vertical:** 0.46–0.92°, different from run to run.
- **Wobble while turning:** up to about 0.7–0.8°. Within a run the wobble repeats, but its size changed between runs. I don't know the cause; candidates are the table surface, the bearing or the mounting.

### 6. Power cycles and pan/tilt mode
- **Mode:** the HeadONE decides at power-on whether its single motor is *pan* or *tilt*, from how it is lying (a vertical axis means pan). It keeps that until the next power cycle; turning it over doesn't change it.
- **Angle after power-on:** the reported angle **restarts at about −90°** (pan mode) wherever the platform is. A power cycle with nobody touching the unit moved the platform only 0.14°, but the reading jumped by 14.85°.
- **Consequence:** any absolute angle, such as a `goto` target or a correction table, is valid only until the next power cycle. Whether stored poses survive a power cycle is untested.
- **Battery gauge:** it showed 93% before and 73% after the power cycle.

## Recommendations
- **For precise, repeatable positions,** use the firmware's stored poses (`poses.move_to`): about 0.01°.
- **For absolute angles,** expect ±0.5–0.7° from the reported angle alone. A correction table built from one tracker full turn could largely remove this, because the pattern is stable. It would need re-aligning after every power cycle, using a quick tracker turn or a physical index mark.
- **`goto.py` is good to about 0.4°.** Approaching each target from the same direction avoids the ~0.2° direction difference.
- **Avoid timed moves** where accuracy matters.
- **Switch the HeadONE on in its final orientation,** so the motor is named correctly (pan when it lies flat).
- **Re-test with the KU-100 on it.** These results are all unloaded, and the load will likely change speed-up, coasting and backlash. The tools can repeat every test unchanged.

## What this exploration didn't cover
- Only one tracker. Except for the full-turn check, its accuracy over large angles isn't independently verified.
- The 30° steps resolve only the broad shape of the error pattern, not fine detail.
- The 37° slip and the run-to-run wobble differences are unexplained.
- Only one undisturbed power cycle was observed, and stored poses weren't tested across power cycles.

## Tools and settings
- **Measuring tools in this repo:** `trackcal.py` (`check`/`direction`/`steps`/`repeat`/`speeds`) and `analyze.py`, with a self-test (`test_trackcal.py`). `goto.py`/`rotate.py` use the unit's own pan or tilt motor, and `goto.py` stops if the angle moves the wrong way.
- **Run logs:** kept locally in `runs/`, not in git.
- **SteamVR:** the tracker's automatic power-off is set to "Never" (`power.turnOffControllersTimeout = 0`); without it SteamVR, running without a headset, switches the tracker off when it goes into standby. The SteamVR-OSC repo's setup applies this setting.
