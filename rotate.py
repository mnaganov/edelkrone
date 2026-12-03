"""Rotate the HeadONE turntable. Usage: rotate.py SPEED SECONDS
SPEED is a fraction of max speed, -1..1 (sign = direction). Ctrl+C stops.
The axis is the unit's own single rotation axis (pan or tilt, decided by the unit
at power-on from its orientation); with anything else it refuses before moving."""
import sys, time
import edelkrone

MAC = "F8:B3:B7:A9:57:94"
speed, seconds = float(sys.argv[1]), float(sys.argv[2])
if not (0 < abs(speed) <= 0.5) or not (0 < seconds <= 30):
    sys.exit("refusing: |speed| must be in (0, 0.5] and seconds in (0, 30]")

device = edelkrone.connect(mac=MAC, timeout=8.0)
rotation = [a.name.lower() for a in device.info.axes if a.angular]
if len(rotation) != 1 or rotation[0] not in ("pan", "tilt"):
    device.disconnect()
    sys.exit(f"refusing: expected exactly one pan or tilt rotation axis, the unit reports {rotation or 'none'}")
axis = rotation[0]


def angle():
    return getattr(device.status.pose, f"{axis}_deg")


try:
    print(f"connected to {device.info.name}; {axis} start {angle()} deg")
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        device.move.joystick(**{axis: speed})
        time.sleep(0.1)
finally:
    device.move.stop()
    print(f"stopped; {axis} end {angle()} deg")
    device.disconnect()
