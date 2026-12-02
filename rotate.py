"""Rotate the HeadONE turntable. Usage: rotate.py SPEED SECONDS
SPEED is a fraction of max speed, -1..1 (sign = direction). Ctrl+C stops."""
import sys, time
import edelkrone

MAC = "F8:B3:B7:A9:57:94"
speed, seconds = float(sys.argv[1]), float(sys.argv[2])
if not (0 < abs(speed) <= 0.5) or not (0 < seconds <= 30):
    sys.exit("refusing: |speed| must be in (0, 0.5] and seconds in (0, 30]")

device = edelkrone.connect(mac=MAC, timeout=8.0)
try:
    print(f"connected to {device.info.name}; tilt start {device.status.pose.tilt_deg} deg")
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        device.move.joystick(tilt=speed)
        time.sleep(0.1)
finally:
    device.move.stop()
    print(f"stopped; tilt end {device.status.pose.tilt_deg} deg")
    device.disconnect()
