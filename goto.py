"""Turn the HeadONE turntable to an absolute angle as the device reports it.
Usage: goto.py TARGET_DEG [MAX_SPEED]

The SDK has no "move to angle" command (only stored poses), so this drives the
joystick and watches the reported angle, slowing near the target. Positive
speed raises the angle (counter-clockwise seen from above). It stops on arrival
(within TOL degrees), after MAX_SECONDS, or if the angle stops changing.
"""
import sys
import time

import edelkrone

MAC = "F8:B3:B7:A9:57:94"
TOL = 1.0
MIN_SPEED = 0.03
MAX_SECONDS = 45.0
STALL_SECONDS = 3.0

target = float(sys.argv[1])
max_speed = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
if not 0 < max_speed <= 0.2:
    sys.exit("refusing: MAX_SPEED must be in (0, 0.2]")

device = edelkrone.connect(mac=MAC, timeout=8.0)
try:
    angle = device.status.pose.tilt_deg
    print(f"start {angle:.1f} deg, target {target:.1f} deg")
    start = last_change = time.monotonic()
    last_angle = angle
    while True:
        angle = device.status.pose.tilt_deg
        err = target - angle
        if abs(err) <= TOL:
            print("arrived")
            break
        now = time.monotonic()
        if now - start > MAX_SECONDS:
            print("timeout, stopping")
            break
        if abs(angle - last_angle) > 0.2:
            last_angle, last_change = angle, now
        elif now - last_change > STALL_SECONDS:
            print("angle not changing (limit or blocked?), stopping")
            break
        speed = max(MIN_SPEED, min(max_speed, abs(err) / 60)) * (1 if err > 0 else -1)
        device.move.joystick(tilt=speed)
        time.sleep(0.1)
finally:
    device.move.stop()
    print(f"stopped at {device.status.pose.tilt_deg:.1f} deg")
    device.disconnect()
