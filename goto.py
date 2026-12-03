"""Turn the HeadONE turntable to an absolute angle as the device reports it.
Usage: goto.py TARGET_DEG [MAX_SPEED]

The SDK has no "move to angle" command (only stored poses), so this drives the
joystick and watches the reported angle, slowing near the target. The axis is
the unit's own single rotation axis (pan or tilt, decided by the unit at
power-on from its orientation); with anything else it refuses before moving.
Positive speed raises the reported angle (measured for both layouts). It stops
on arrival (within TOL degrees), after MAX_SECONDS, if the angle stops
changing, or if it moves the wrong way by more than WRONG_WAY_DEG.
"""
import sys
import time

import edelkrone

MAC = "F8:B3:B7:A9:57:94"
TOL = 1.0
MIN_SPEED = 0.03
MAX_SECONDS = 45.0
STALL_SECONDS = 3.0
WRONG_WAY_DEG = 2.0

target = float(sys.argv[1])
max_speed = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
if not 0 < max_speed <= 0.2:
    sys.exit("refusing: MAX_SPEED must be in (0, 0.2]")

device = edelkrone.connect(mac=MAC, timeout=8.0)
rotation = [a.name.lower() for a in device.info.axes if a.angular]
if len(rotation) != 1 or rotation[0] not in ("pan", "tilt"):
    device.disconnect()
    sys.exit(f"refusing: expected exactly one pan or tilt rotation axis, the unit reports {rotation or 'none'}")
axis = rotation[0]


def read_angle():
    return getattr(device.status.pose, f"{axis}_deg")


try:
    angle = read_angle()
    print(f"axis {axis}, start {angle:.1f} deg, target {target:.1f} deg")
    start = last_change = time.monotonic()
    start_angle = last_angle = angle
    direction = 1 if target > angle else -1
    while True:
        angle = read_angle()
        err = target - angle
        if abs(err) <= TOL:
            print("arrived")
            break
        now = time.monotonic()
        if now - start > MAX_SECONDS:
            print("timeout, stopping")
            break
        if (angle - start_angle) * direction < -WRONG_WAY_DEG:
            print(f"angle moved the wrong way ({angle - start_angle:+.1f} deg since the start), stopping")
            break
        if abs(angle - last_angle) > 0.2:
            last_angle, last_change = angle, now
        elif now - last_change > STALL_SECONDS:
            print("angle not changing (limit or blocked?), stopping")
            break
        speed = max(MIN_SPEED, min(max_speed, abs(err) / 60)) * (1 if err > 0 else -1)
        device.move.joystick(**{axis: speed})
        time.sleep(0.1)
finally:
    device.move.stop()
    print(f"stopped at {read_angle():.1f} deg")
    device.disconnect()
