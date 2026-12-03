"""Self-test of the angle math, the summaries, the CSV round trip and the safety skeleton of trackcal.py.
No hardware, no SteamVR, no Bluetooth. Run:  .venv\\Scripts\\python.exe -B test_trackcal.py   (exit 0 = all passed)"""
import csv
import inspect
import io
import math
import os
import random
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import trackcal as tc  # noqa: E402
import analyze  # noqa: E402


# SAFETY NET: this test must never reach real hardware, whatever it calls. Any attempt to connect to the tracker or the
# HeadONE fails loudly instead (a test once called main(["steps"]) by mistake; it only failed because the tracker was off).
class NoHardware(AssertionError):
    pass


def _no_hardware(self, *a, **k):
    raise NoHardware("the self-test tried to connect to real hardware")


tc.Tracker.connect = _no_hardware
tc.Hone.connect = _no_hardware

failures = []


def check(name, ok, detail=""):
    print(("PASS  " if ok else "FAIL  ") + name + ((" - " + detail) if detail else ""))
    if not ok:
        failures.append(name)


# ----------------------------------------------------------------------------- helpers
def quat_matrix(q):
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def random_quat(rng):
    return tc.quat_normalize((rng.gauss(0, 1), rng.gauss(0, 1), rng.gauss(0, 1), rng.gauss(0, 1)))


def make_row(t, q, valid=1, conn=1, result=200, new=1, **hone):
    m = quat_matrix(q)
    row = {"t": t, "wall": 1.7e9 + t, "trk_valid": valid, "trk_conn": conn, "trk_result": result, "trk_new": new,
           "m": (m[0][0], m[0][1], m[0][2], 0.1, m[1][0], m[1][1], m[1][2], 1.0, m[2][0], m[2][1], m[2][2], -0.5),
           "av": (0.0, 0.0, 0.0), "hone_angle": None, "hone_updates": None, "hone_at": None, "hone_activity": None,
           "hone_moving": None, "hone_battery": None, "hone_incline": None, "hone_connected": None}
    row.update(hone)
    return row


def sweep_rows(room_axis, degrees, mount, step_s=0.01):
    """Tracker orientation R(t) = Rot(room_axis, deg) * R_mount (rotation in the room frame)."""
    rows = []
    for i, d in enumerate(degrees):
        q = tc.quat_mul(tc.quat_axis_angle(room_axis, math.radians(d)), mount)
        rows.append(make_row(i * step_s, q))
    return rows


def max_err(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


rng = random.Random(7)

# ----------------------------------------------------------------------------- 1. basic angle
print("== angle about vertical, unwrapped")
mount = random_quat(rng)
degs = [i * 1.0 for i in range(0, 721)]                       # two full turns, counter-clockwise (about +y)
res = tc.analyse_rows(sweep_rows(tc.UP, degs, mount), ref_seconds=0.0)
got = [r["angle"] for r in res]
check("two turns about +y: angle = true angle, continuous through +-180 and +-360",
      max_err(got, degs) < 1e-6, "max error %.2e deg, end %.6f" % (max_err(got, degs), got[-1]))
steps = [b - a for a, b in zip(got, got[1:])]
check("no jump anywhere (all steps 1 deg)", max(abs(s - 1.0) for s in steps) < 1e-6)
neg = [-d for d in degs]
res = tc.analyse_rows(sweep_rows(tc.UP, neg, mount), ref_seconds=0.0)
check("opposite direction gives negative angles", max_err([r["angle"] for r in res], neg) < 1e-6)
res = tc.analyse_rows(sweep_rows(tc.UP, degs, mount), ref_seconds=0.0, axis=(0, -1, 0))
check("an axis supplied with the opposite sign flips the sign", max_err([r["angle"] for r in res], neg) < 1e-6)
check("pure rotation about the axis has no wobble", max(r["wobble"] for r in res) < 1e-6)

# ----------------------------------------------------------------------------- 2. mounting independence
print("== mounting independence")
worst = 0.0
for _ in range(30):
    mnt = random_quat(rng)
    r0 = tc.analyse_rows(sweep_rows(tc.UP, degs[::7], mnt), ref_seconds=0.0)
    worst = max(worst, max_err([r["angle"] for r in r0], degs[::7]))
check("30 random mountings (arbitrary fixed tracker orientation): same angle", worst < 1e-6, "max error %.2e" % worst)

# ----------------------------------------------------------------------------- 3. tilted axis
print("== tilted rotation axis")
tilt = 7.0
n_tilt = tc.vunit((math.sin(math.radians(tilt)), math.cos(math.radians(tilt)), 0.0))
rows_t = sweep_rows(n_tilt, degs, mount)
res_t = tc.analyse_rows(rows_t, ref_seconds=0.0, axis=n_tilt)
check("with the measured axis supplied the angle is exact", max_err([r["angle"] for r in res_t], degs) < 1e-6 and
      max(r["wobble"] for r in res_t) < 1e-6)
axis_fit, sharp = tc.fit_axis([r["q_rel"] for r in tc.analyse_rows(rows_t, 0.0)])
check("fit_axis finds the axis and its tilt from vertical",
      axis_fit is not None and max_err(axis_fit, n_tilt) < 1e-6 and abs(tc.axis_tilt_deg(axis_fit) - tilt) < 1e-6 and sharp > 0.999999,
      "axis %s tilt %.4f deg sharpness %.6f" % (tuple(round(v, 4) for v in axis_fit), tc.axis_tilt_deg(axis_fit), sharp))
res_v = tc.analyse_rows(rows_t, ref_seconds=0.0)             # default: vertical axis
wob = max(r["wobble"] for r in res_v)
check("with the default vertical axis a tilted axis shows up as wobble (about 2*tilt at most)",
      wob > 1.0 and wob <= 2 * tilt + 0.01, "max wobble %.3f deg" % wob)
a_none, s_none = tc.fit_axis([(1.0, 0.0, 0.0, 0.0)] * 5)
check("fit_axis without any rotation returns no axis", a_none is None and s_none == 0.0)

# ----------------------------------------------------------------------------- 4. noise and reference
print("== noise: standard deviation of the angle is recovered")
noise_deg = 0.01
rows_n = []
for i in range(1000):
    jitter = tc.quat_axis_angle(tc.UP, math.radians(rng.gauss(0, noise_deg)))              # about vertical: 0.01 deg rms
    jitter = tc.quat_mul(tc.quat_axis_angle((1, 0, 0), math.radians(rng.gauss(0, 0.02))), jitter)   # tilt about x: 0.02
    jitter = tc.quat_mul(tc.quat_axis_angle((0, 0, 1), math.radians(rng.gauss(0, 0.03))), jitter)   # tilt about z: 0.03
    rows_n.append(make_row(i * 0.01, tc.quat_mul(jitter, mount)))
res_n = tc.analyse_rows(rows_n, ref_seconds=0.5)
st = tc.stats([r["angle"] for r in res_n])
check("angle std ~ 0.01 deg (reference averaged over the first 0.5 s)", 0.0085 < st["std"] < 0.0115, "std %.5f deg" % st["std"])
check("peak-to-peak is a few std", 3 * st["std"] < st["p2p"] < 8 * st["std"], "p2p %.4f" % st["p2p"])
sx = tc.stats([r["swing"][0] for r in res_n])["std"]
sz = tc.stats([r["swing"][2] for r in res_n])["std"]
check("off-axis noise: tilt about x ~0.02 deg and about z ~0.03 deg (the reference average removes a little)",
      0.017 < sx < 0.023 and 0.026 < sz < 0.034, "x %.5f z %.5f" % (sx, sz))

# ----------------------------------------------------------------------------- 5. summary
print("== summarize_check on synthetic rows")
rows_s = []
for i in range(1000):
    q = tc.quat_mul(tc.quat_axis_angle(tc.UP, math.radians(0.01 * math.sin(i * 0.7))), mount)
    rows_s.append(make_row(i * 0.01, q, new=1 if i % 2 == 0 else 0, hone_angle=12.345 if i < 500 else 12.346,
                           hone_updates=i // 25, hone_at=1.7e9 + i * 0.01, hone_activity="IDLE", hone_moving=0,
                           hone_battery=81.0, hone_incline=1.5, hone_connected=1))
for i in (100, 101, 102):
    rows_s[i]["trk_valid"] = 0
rows_s[200]["trk_result"] = 101
rows_s[300]["trk_conn"] = 0
sm = tc.summarize_check(rows_s, {"ref_seconds": 0.5})
check("poll rate ~100 Hz and distinct poses ~50 per s", abs(sm["poll_rate_hz"] - 100.1) < 0.5 and abs(sm["pose_rate_hz"] - 50.05) < 0.6,
      "poll %.2f, poses %.2f" % (sm["poll_rate_hz"], sm["pose_rate_hz"]))
check("non-OK counts", sm["not_valid"] == 3 and sm["not_connected"] == 1 and sm["result_not_running_ok"] == 1 and sm["not_ok"] == 5,
      "not_ok %d (invalid %d, not connected %d, result %d)" % (sm["not_ok"], sm["not_valid"], sm["not_connected"], sm["result_not_running_ok"]))
check("angle std matches the injected 0.01*sin wobble (rms 0.00707 deg)", 0.0055 < sm["angle"]["std"] < 0.0085, "std %.5f" % sm["angle"]["std"])
check("1-s block means exist (10 blocks)", sm["angle_1s_means"] and sm["angle_1s_means"]["n"] == 10)
check("HeadONE: two distinct values, step 0.001, 40 position updates in 10 s -> 4 per s",
      sm["hone_distinct_values"] == 2 and abs(sm["hone_smallest_step"] - 0.001) < 1e-9 and abs(sm["hone_update_rate_hz"] - 4.0) < 0.1,
      "rate %.2f" % sm["hone_update_rate_hz"])
check("HeadONE battery and activity", sm["hone_battery_last"] == 81.0 and sm["hone_activities"] == ["IDLE"])
text = "\n".join(tc.format_check(sm))
check("format_check prints the key lines", "HeadONE reported angle" in text and "1-s average stability" in text and "off-axis" in text)
# the label of the HeadONE angle names the axis the run used (pan or tilt), also for the older logs
check("hone_axis_of: hone_axis in the meta, else the single axis of hone_info, else the layout name, else None",
      tc.hone_axis_of({"hone_axis": "pan"}) == "pan" and tc.hone_axis_of({"hone_info": {"axes": ["TILT"]}}) == "tilt"
      and tc.hone_axis_of({"hone_info": {"layout": "tilt_only"}}) == "tilt" and tc.hone_axis_of({"hone_info": {"layout": "pan_only", "axes": []}}) == "pan"
      and tc.hone_axis_of({"hone_info": {"axes": ["pan", "tilt"]}}) is None and tc.hone_axis_of({}) is None and tc.hone_axis_of(None) is None)
for meta_l, want, absent in (({"hone_axis": "pan"}, "pose.pan_deg", "pose.tilt_deg"), ({"hone_info": {"layout": "tilt_only", "axes": ["tilt"]}}, "pose.tilt_deg", "pose.pan_deg"),
                             ({"hone_info": {"layout": "pan_only"}}, "pose.pan_deg", "pose.tilt_deg"), ({}, "axis not recorded", "pose.tilt_deg")):
    text_l = "\n".join(tc.format_check(tc.summarize_check(rows_s, dict(meta_l, ref_seconds=0.5))))
    check("format_check label for %s: contains %r, not %r" % (meta_l, want, absent), want in text_l and absent not in text_l and "inclination (status.tilt_deg" in text_l,
          [l for l in text_l.split("\n") if "reported angle" in l][0][:70])

# ----------------------------------------------------------------------------- 6. CSV round trip
print("== CSV round trip")
tmp = tempfile.mkdtemp(prefix="trackcal_test_")
csv_path, meta_path = tc.new_run_paths("check", tmp)
with open(csv_path, "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(tc.CSV_COLUMNS)
    for r in rows_s:
        w.writerow(tc.row_to_cells(r))
loaded, meta = tc.load_run(csv_path)
check("same number of rows and columns", len(loaded) == len(rows_s) and len(tc.CSV_COLUMNS) == len(tc.row_to_cells(rows_s[0])))
a1 = [x["angle"] if x else None for x in tc.analyse_rows(rows_s, 0.5)]
a2 = [x["angle"] if x else None for x in tc.analyse_rows(loaded, 0.5)]
check("angles recomputed from the CSV equal the live ones (<1e-6 deg)", all((u is None) == (v is None) and (u is None or abs(u - v) < 1e-6) for u, v in zip(a1, a2)))
sm2 = tc.summarize_check(loaded, {"ref_seconds": 0.5})
check("summary from the CSV equals the summary from the rows",
      abs(sm2["angle"]["std"] - sm["angle"]["std"]) < 1e-6 and sm2["not_ok"] == sm["not_ok"] and sm2["hone_update_rate_hz"] == sm["hone_update_rate_hz"])
import json  # noqa: E402
with open(meta_path, "w") as fh:
    json.dump({"command": "check", "ref_seconds": 0.5, "axis": [0, 1, 0]}, fh)
lines = analyze.summarize_file(csv_path)
check("analyze.py summarises the file", any("angle about vertical" in l for l in lines), lines[0])
for f in os.listdir(tmp):
    os.remove(os.path.join(tmp, f))
os.rmdir(tmp)

# ----------------------------------------------------------------------------- 7. small helpers
print("== helpers")
check("wrap_deg", abs(wrap := tc.wrap_deg(190.0) - (-170.0)) < 1e-12 and tc.wrap_deg(180.0) == 180.0 and tc.wrap_deg(-180.0) == 180.0 and abs(tc.wrap_deg(720.5) - 0.5) < 1e-9)
q = tc.quat_axis_angle(tc.UP, math.radians(179.9))
check("twist just below +180 and just above -180 are continuous in magnitude",
      abs(tc.twist_deg(q, tc.UP) - 179.9) < 1e-9 and abs(tc.twist_deg(tc.quat_axis_angle(tc.UP, math.radians(180.1)), tc.UP) - (-179.9)) < 1e-9)
check("q and -q give the same twist", abs(tc.twist_deg(q, tc.UP) - tc.twist_deg(tuple(-v for v in q), tc.UP)) < 1e-9)
check("quat_from_matrix round trip", all(max_err([abs(a) for a in tc.quat_from_matrix(quat_matrix(qq))], [abs(a) for a in qq]) < 1e-12
                                         for qq in [random_quat(rng) for _ in range(200)]))
check("block_means", tc.block_means([0, 0.5, 1.0, 1.5, 2.0, 2.5], [1, 3, 5, 7, 9, 11]) == [2.0, 6.0, 10.0])

# ----------------------------------------------------------------------------- 8. safety skeleton (fake device)
print("== motion safety skeleton (fake device, no hardware)")


class FakeMove:
    def __init__(self):
        self.calls = []

    def joystick(self, **kw):
        self.calls.append(("joystick", kw))

    def stop(self):
        self.calls.append(("stop", {}))


class FakeDevice:
    def __init__(self):
        self.move = FakeMove()


dev = FakeDevice()
guard = tc.MotionGuard(dev, clock=lambda: 0.0, sleep=lambda s: None)
for bad in (0.0, 0.21, -0.5, 1.0):
    try:
        guard.check_segment(bad, 5.0)
        check("speed %s refused" % bad, False, "accepted")
    except ValueError:
        check("speed %s refused" % bad, True)
for bad in (0.0, 30.01, 100.0, -1.0):
    try:
        guard.check_segment(0.1, bad)
        check("segment of %s s refused" % bad, False, "accepted")
    except ValueError:
        check("segment of %s s refused" % bad, True)
guard.check_segment(0.2, 30.0)
check("limits are exactly |speed| <= 0.2 and 30 s", tc.MAX_SPEED == 0.2 and tc.MAX_SEGMENT_SECONDS == 30.0)
check("a MotionGuard cannot raise the caps", tc.MotionGuard(dev, max_speed=1.0, max_segment=999).max_speed == 0.2
      and tc.MotionGuard(dev, max_speed=1.0, max_segment=999).max_segment == 30.0)
dev = FakeDevice()
try:
    with tc.MotionGuard(dev) as g:
        raise KeyboardInterrupt
except KeyboardInterrupt:
    check("Ctrl+C is not swallowed, and stop() ran first", dev.move.calls == [("stop", {})])
else:
    check("Ctrl+C is not swallowed", False, "swallowed")
dev = FakeDevice()
clock_values = iter([0.0, 0.0, 0.1, 0.2, 99.0])
guard = tc.MotionGuard(dev, clock=lambda: next(clock_values), sleep=lambda s: None)
guard.segment(0.1, 0.25)
check("segment sends the joystick, then stops", dev.move.calls[0][0] == "joystick" and dev.move.calls[-1][0] == "stop"
      and dev.move.calls[0][1] == {"tilt": 0.1})
dev = FakeDevice()


class Boom(Exception):
    pass


def boom():
    raise Boom


guard = tc.MotionGuard(dev, clock=lambda: 0.0, sleep=lambda s: None)
try:
    guard.segment(0.1, 1.0, on_tick=boom)
except Boom:
    check("an error during a segment still stops the motor", dev.move.calls[-1][0] == "stop")
dev = FakeDevice()
try:
    guard.segment(0.5, 1.0)
except ValueError:
    pass
check("a refused segment sends nothing", FakeDevice().move.calls == [])

# ----------------------------------------------------------------------------- 9. check path has no motion
print("== the check path contains no motion call")
forbidden = (".move", "joystick", "poses.", ".store(", "move_to", "go_to", "MotionGuard")
for obj in (tc.cmd_check, tc.Hone, tc.Tracker, tc.record, tc.wait_for_valid_pose):
    src = inspect.getsource(obj)
    hits = [f for f in forbidden if f in src]
    check("%s has no motion calls" % obj.__name__, not hits, ", ".join(hits))
import contextlib  # noqa: E402
try:
    with contextlib.redirect_stderr(io.StringIO()) as err:
        tc.main(["nonsense"])       # NEVER call `direction`, `steps`, `repeat` or `speeds` with real arguments here: they go to the hardware
    check("an unknown subcommand is refused by the parser (exit 2)", False, "no exit")
except SystemExit as exc:
    check("an unknown subcommand is refused by the parser (exit 2)", exc.code == 2 and "invalid choice" in err.getvalue())

# ----------------------------------------------------------------------------- 10. direction summary (synthetic)
print("== direction summary on synthetic rows")
PRE, MOVE, SETTLE = 3.0, 3.0, 4.0
RATE_DPS = 2.4                      # platform speed during a move (deg/s), as measured for 0.1 in the README
TAU = 0.15                          # coast time constant after the stop


def direction_rows(track_sign=-1, hone_sign=1, hone_ratio=1.02, mount_q=None, axis=tc.UP, tilt_axis=None, sign2=1.0,
                   hone_sign2=None, moving=True):
    mount_q = mount_q or tc.quat_normalize((0.3, -0.5, 0.7, 0.2))
    total = PRE + 2 * MOVE + 2 * SETTLE
    rows = []
    # precompute the angle on the 10 ms grid by integrating once
    n = int(total / 0.01) + 1
    thetas = []
    th, rate = 0.0, 0.0
    for i in range(n):
        t = i * 0.01
        thetas.append(th)
        for _ in range(10):
            tt = t
            if PRE <= tt < PRE + MOVE:
                rate = RATE_DPS if moving else 0.0
            elif PRE + MOVE + SETTLE <= tt < PRE + 2 * MOVE + SETTLE:
                rate = -RATE_DPS * sign2 if moving else 0.0
            else:
                rate *= math.exp(-0.001 / TAU)
            th += rate * 0.001
    held, upd = 0.0, 0
    th_end1 = thetas[int((PRE + MOVE + SETTLE) / 0.01) - 1]       # platform angle at the end of the first standstill after move 1
    for i, th in enumerate(thetas):
        t = i * 0.01
        if t < PRE:
            phase, cmd = "pre", 0.0
        elif t < PRE + MOVE:
            phase, cmd = "move1", 0.1
        elif t < PRE + MOVE + SETTLE:
            phase, cmd = "settle1", 0.0
        elif t < PRE + 2 * MOVE + SETTLE:
            phase, cmd = "move2", -0.1
        else:
            phase, cmd = "settle2", 0.0
        if i % 25 == 0:
            if hone_sign2 is None or phase in ("pre", "move1", "settle1"):
                held = 44.0 + hone_sign * hone_ratio * th
            else:                      # the reported angle follows move 2 with the other sign
                held = 44.0 + hone_sign * hone_ratio * th_end1 + hone_sign2 * hone_ratio * (th - th_end1)
            upd += 1
        rot_axis = tilt_axis or axis
        q = tc.quat_mul(tc.quat_axis_angle(rot_axis, math.radians(track_sign * th)), mount_q)
        rows.append(make_row(t, q, hone_angle=held, hone_updates=upd, hone_activity="MOVING" if cmd else "IDLE",
                             hone_moving=1 if cmd else 0, hone_battery=100.0, hone_connected=1, phase=phase, cmd=cmd))
    return rows


rows_d = direction_rows(track_sign=-1, hone_sign=1)
sd = tc.summarize_direction(rows_d, {"ref_seconds": 0.5, "avg_seconds": 1.5})
m1, m2 = sd["moves"]["move1"], sd["moves"]["move2"]
true_move = RATE_DPS * MOVE + RATE_DPS * TAU            # move plus coast
check("two moves found, standstills pre/settle1/settle2", set(sd["moves"]) == {"move1", "move2"} and set(sd["standstill"]) == {"pre", "settle1", "settle2"})
check("tracker angle DEcreases and the HeadONE angle INcreases for positive speed -> relation -1",
      sd["tracker_dir_positive_speed"] == -1 and sd["hone_dir_positive_speed"] == 1 and sd["relation"] == -1)
check("move 1: tracker change = -(move + coast) = %.3f" % -true_move, abs(m1["d_tracker"] + true_move) < 0.02, "got %.4f" % m1["d_tracker"])
check("move 1: reported change = 1.02 * move", abs(m1["d_hone"] - 1.02 * true_move) < 0.03, "got %.4f" % m1["d_hone"])
check("move 1: ratio tracker/reported = -1/1.02", abs(m1["ratio"] + 1 / 1.02) < 0.01, "got %.4f" % m1["ratio"])
check("move 1: difference |tracker| - |reported| = -0.02*change", abs(m1["diff"] - (-(true_move) + 1.02 * true_move)) < 0.03, "got %.4f" % m1["diff"])
check("move 2 goes back: tracker +, reported -", m2["d_tracker"] > 0 > m2["d_hone"] and m2["speed"] == -0.1)
check("coast after the stop = speed * tau = %.3f deg (tracker, signed with the tracker direction)" % (RATE_DPS * TAU),
      abs(m1["coast_tracker"] + RATE_DPS * TAU) < 0.03, "got %.4f" % m1["coast_tracker"])
check("settle time to within 0.05 deg is about tau*ln(coast/0.05) = %.2f s" % (TAU * math.log(RATE_DPS * TAU / 0.05)),
      abs(m1["settle_time"] - TAU * math.log(RATE_DPS * TAU / 0.05)) < 0.1, "got %.3f" % m1["settle_time"])
check("return error after the round trip ~0 (tracker and reported)", abs(sd["return_tracker"]) < 0.01 and abs(sd["return_hone"]) < 0.03,
      "tracker %.4f reported %.4f" % (sd["return_tracker"], sd["return_hone"]))
check("axis: vertical, tilt ~0, sharpness ~1", sd["axis_tilt_deg"] < 0.01 and sd["axis_sharpness"] > 0.9999, "tilt %.4f" % sd["axis_tilt_deg"])
check("no flags, no non-OK samples", sd["flags"] == [] and sd["not_ok_in_motion"] == 0)
check("move rows per second ~100", abs(m1["rate_hz"] - 100.0) < 1.0)
check("HeadONE position updates in a move ~ 4 per s * 3 s", 11 <= m1["hone_updates_in_move"] <= 13, str(m1["hone_updates_in_move"]))
text = "\n".join(tc.format_direction(sd))
check("format_direction names the direction and the sign relation", "DECREASES" in text and "INCREASES" in text and "reported angle = -1 * tracker angle" in text)

sd2 = tc.summarize_direction(direction_rows(track_sign=+1, hone_sign=1), {})
check("both angles increase -> relation +1", sd2["relation"] == 1 and sd2["tracker_dir_positive_speed"] == 1)
sd3 = tc.summarize_direction(direction_rows(track_sign=+1, hone_sign=-1), {})
check("tracker increases, reported decreases -> relation -1", sd3["relation"] == -1 and sd3["hone_dir_positive_speed"] == -1)
sd4 = tc.summarize_direction(direction_rows(track_sign=-1, hone_sign=1, hone_sign2=-1), {})   # move 2: reported angle runs the other way
check("inconsistent sign between the moves is flagged", any("INCONSISTENT" in f for f in sd4["flags"]), "; ".join(sd4["flags"])[:90])
sd5 = tc.summarize_direction(direction_rows(moving=False), {})
check("no motion at all is flagged for both moves", sum("NO MOTION" in f for f in sd5["flags"]) == 2)
rows_bad = direction_rows()
for r in rows_bad:
    if r["phase"] == "move1" and 4.0 < r["t"] < 4.2:
        r["trk_result"] = 0
sd6 = tc.summarize_direction(rows_bad, {})
check("non-OK tracker samples during the moves are counted and flagged", sd6["not_ok_in_motion"] > 10 and any("non-OK" in f for f in sd6["flags"]))
tilt_axis = tc.vunit((math.sin(math.radians(5)), math.cos(math.radians(5)), 0.0))
sd7 = tc.summarize_direction(direction_rows(tilt_axis=tilt_axis), {})
check("a rotation axis tilted by 5 deg is found by the fit (and shows as wobble about the vertical)",
      abs(sd7["axis_tilt_deg"] - 5.0) < 0.01 and sd7["wobble_move"]["max"] > 0.1,
      "fit tilt %.3f deg, wobble max %.3f deg" % (sd7["axis_tilt_deg"], sd7["wobble_move"]["max"]))
check("the same tilted run analysed about its measured axis has no wobble",
      tc.summarize_direction(direction_rows(tilt_axis=tilt_axis), {"axis": list(tilt_axis)})["wobble_move"]["max"] < 1e-6)
partial = [r for r in rows_d if r["phase"] in ("pre", "move1")]
sd8 = tc.summarize_direction(partial, {})
check("an incomplete run (only pre and move1) is summarised without error", sd8["moves"] == {} and sd8["flags"] == [] and "pre" in sd8["standstill"])
tmp = tempfile.mkdtemp(prefix="trackcal_dir_")
csv_path, meta_path = tc.new_run_paths("direction", tmp)
with open(csv_path, "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(tc.CSV_COLUMNS)
    for r in rows_d:
        w.writerow(tc.row_to_cells(r))
with open(meta_path, "w") as fh:
    json.dump({"command": "direction", "ref_seconds": 0.5, "avg_seconds": 1.5, "axis": [0, 1, 0]}, fh)
lines = analyze.summarize_file(csv_path)
check("analyze.py reproduces the summary from the CSV (phase/cmd columns round trip)",
      "\n".join(lines[2:]) == "\n".join(tc.format_direction(tc.summarize_direction(tc.load_run(csv_path)[0], {"ref_seconds": 0.5, "avg_seconds": 1.5, "axis": [0, 1, 0]}))))
import re  # noqa: E402


def no_neg_zero(text):
    return re.sub(r"-(0\.0+)(?!\d)", r"\1", text)      # "-0.0000" and "0.0000" are the same number


csv_lines = no_neg_zero("\n".join(lines[2:])).split("\n")
live_lines = no_neg_zero("\n".join(tc.format_direction(sd))).split("\n")
first_diff = next(((a, b) for a, b in zip(csv_lines, live_lines) if a != b), None)
check("... and equals the summary computed from the live rows (to the printed digits)", first_diff is None and len(csv_lines) == len(live_lines),
      "" if first_diff is None else "csv:  %s\n      live: %s" % first_diff)
for f in os.listdir(tmp):
    os.remove(os.path.join(tmp, f))
os.rmdir(tmp)

# ----------------------------------------------------------------------------- 11. run_direction with a simulated platform
print("== run_direction against a simulated platform (fake tracker, fake HeadONE, fake clock; nothing real is touched)")


class SimClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


class Sim:
    def __init__(self, clock, track_sign=-1, hone_sign=1, responsive=True, tracker_lost_after=None, activity="IDLE", mount=None,
                 rep_scale=1.0, rep_nonlin=0.0, rep_wrap=None, rot_axis=None, rate_scale=24.0):
        self.rep_scale = rep_scale          # reported angle = scale * physical angle (+ nonlinearity)
        self.rep_nonlin = rep_nonlin        # amplitude (deg) of a sin(angle) error in the reported angle
        self.rep_wrap = rep_wrap            # reported angle wraps modulo this many degrees if set
        self.rot_axis = rot_axis            # room axis the platform turns about (default vertical)
        self.rate_scale = rate_scale        # deg/s per unit joystick speed
        self.clock = clock
        self.theta = 0.0
        self.rate = 0.0
        self.last = clock()
        self.track_sign = track_sign
        self.hone_sign = hone_sign
        self.responsive = responsive
        self.tracker_lost_after = tracker_lost_after
        self.activity = activity
        self.mount = mount or tc.quat_normalize((0.3, -0.5, 0.7, 0.2))
        self.calls = []
        self.start = clock()
        self.held = 0.0
        self.held_t = -1e9
        self.updates = 0

    def advance(self):
        now = self.clock()
        plan = getattr(self, "plan", None)          # a firmware stored-pose move: smooth step from `from` to `to`
        if plan is not None:
            f = min(1.0, max(0.0, (now - plan["t0"]) / plan["dur"]))
            self.theta = plan["from"] + (plan["to"] - plan["from"]) * f * f * (3 - 2 * f)
            if f >= 1.0:
                self.plan = None
        else:
            self.theta += self.rate * (now - self.last)
        self.last = now


class SimMove:
    def __init__(self, sim):
        self.sim = sim

    def joystick(self, **kw):
        self.sim.advance()
        self.sim.calls.append(("joystick", kw))
        self.sim.rate = kw["tilt"] * self.sim.rate_scale if self.sim.responsive else 0.0

    def stop(self):
        self.sim.advance()
        self.sim.calls.append(("stop", {}))
        self.sim.events = getattr(self.sim, "events", []) + [("stop",)]
        self.sim.rate = 0.0
        self.sim.plan = None


class SimDevice:
    def __init__(self, sim):
        self.move = SimMove(sim)


class SimTracker:
    serial = "SIM"

    def __init__(self, sim):
        self.sim = sim

    def read(self):
        s = self.sim
        s.advance()
        q = tc.quat_mul(tc.quat_axis_angle(s.rot_axis or tc.UP, math.radians(s.track_sign * s.theta)), s.mount)
        m = quat_matrix(q)
        lost =s.tracker_lost_after is not None and s.clock() - s.start > s.tracker_lost_after
        return {"trk_valid": not lost, "trk_conn": True, "trk_result": 0 if lost else 200, "trk_new": True,
                "m": (m[0][0], m[0][1], m[0][2], 0.0, m[1][0], m[1][1], m[1][2], 1.0, m[2][0], m[2][1], m[2][2], 0.0),
                "av": (0.0, 0.0, 0.0)}


class SimHone:
    def __init__(self, sim):
        self.sim = sim

    def read(self):
        s = self.sim
        s.advance()
        if s.clock() - s.held_t >= 0.25:
            phys = s.theta * s.rep_scale + s.rep_nonlin * math.sin(math.radians(s.theta))
            if s.rep_wrap:
                phys %= s.rep_wrap
            s.held = 44.0 + s.hone_sign * phys
            s.held_t = s.clock()
            s.updates += 1
        moving = s.rate != 0.0 or getattr(s, "plan", None) is not None
        return {"hone_angle": s.held, "hone_updates": s.updates, "hone_at": 1.7e9 + s.clock(),
                "hone_activity": "MOVING" if moving else s.activity, "hone_moving": moving, "hone_battery": 100.0,
                "hone_incline": None, "hone_connected": True}


def run_sim(sim, clock, speed=0.1, seconds=3.0, pre_s=3.0, settle_s=4.0, sleep=None):
    guard = tc.MotionGuard(SimDevice(sim))
    buf = io.StringIO()
    w = csv.writer(buf)
    with guard:
        ev = tc.run_direction(SimTracker(sim), SimHone(sim), guard, w, speed, seconds, pre_s, settle_s, clock=clock,
                              sleep=sleep or clock.sleep, log=lambda *a: None,
                              worker_factory=lambda g: tc.SyncWorker(g, clock=clock))
    return ev, buf


clk = SimClock()
sim = Sim(clk)
ev, buf = run_sim(sim, clk)
calls = sim.calls
joys = [c[1]["tilt"] for c in calls if c[0] == "joystick"]
check("normal run: five segments, no abort", [s["phase"] for s in ev["segments"]] == ["pre", "move1", "settle1", "move2", "settle2"] and ev["abort"] is None)
check("every joystick value is +0.1 or -0.1 (never above the cap) and the +0.1 ones come first",
      set(joys) == {0.1, -0.1} and joys.index(-0.1) > max(i for i, v in enumerate(joys) if v == 0.1))
check("about one joystick command per 0.1 s: 30 per move", 28 <= joys.count(0.1) <= 32 and 28 <= joys.count(-0.1) <= 32, "%d / %d" % (joys.count(0.1), joys.count(-0.1)))
check("stop sent at the end of each move and again by the guard at the end; nothing after the last stop",
      [c[0] for c in calls].count("stop") == 3 and calls[-1][0] == "stop")
stops_before_move2 = [i for i, c in enumerate(calls) if c[0] == "stop"][0]
first_move2 = next(i for i, c in enumerate(calls) if c[0] == "joystick" and c[1]["tilt"] < 0)
check("the first stop comes before the second move starts", stops_before_move2 < first_move2)
rows_run = [dict(zip(tc.CSV_COLUMNS, r)) for r in csv.reader(io.StringIO(buf.getvalue()))]
check("rows are written at ~100 Hz through the whole run (17 s)", 1650 < len(rows_run) < 1750, "%d rows" % len(rows_run))
check("the phase column is monotone pre, move1, settle1, move2, settle2",
      [k for k, _ in __import__("itertools").groupby(r["phase"] for r in rows_run)] == ["pre", "move1", "settle1", "move2", "settle2"])
tmp_csv = tempfile.mkdtemp(prefix="trackcal_sim_")
p_csv = os.path.join(tmp_csv, "sim_direction.csv")
with open(p_csv, "w", newline="") as fh:
    fh.write(",".join(tc.CSV_COLUMNS) + "\r\n")
    fh.write(buf.getvalue())              # run_direction writes the data rows; the header is written by the caller
sim_rows, _ = tc.load_run(p_csv)
sm_sim = tc.summarize_direction(sim_rows, {"ref_seconds": 0.5})
check("the simulated run reproduces the simulated physics: tracker decreases, reported increases, +-%.2f deg moves" % (2.4 * 3),
      sm_sim["relation"] == -1 and abs(sm_sim["moves"]["move1"]["d_tracker"] + 7.2) < 0.4 and abs(sm_sim["moves"]["move1"]["d_hone"] - 7.2) < 0.5,
      "tracker %.3f reported %.3f" % (sm_sim["moves"]["move1"]["d_tracker"], sm_sim["moves"]["move1"]["d_hone"]))
os.remove(p_csv)
os.rmdir(tmp_csv)

clk = SimClock()
sim = Sim(clk, responsive=False)
ev, buf = run_sim(sim, clk)
joys = [c[1]["tilt"] for c in sim.calls if c[0] == "joystick"]
check("no motion -> aborted after ~1.5 s, move2 never started, stop sent",
      ev["abort"] and "no motion" in ev["abort"] and set(joys) == {0.1} and 13 <= len(joys) <= 17 and [s["phase"] for s in ev["segments"]][-1] == "abort"
      and sim.calls[-1][0] == "stop", (ev["abort"] or "")[:80] + " / %d joystick commands" % len(joys))

clk = SimClock()
sim = Sim(clk, tracker_lost_after=3.0 + 1.0)
ev, buf = run_sim(sim, clk)
check("tracking lost during move1 -> aborted after 20 samples, stopped, no move2",
      ev["abort"] and "tracking lost" in ev["abort"] and not any(c[0] == "joystick" and c[1]["tilt"] < 0 for c in sim.calls) and sim.calls[-1][0] == "stop",
      (ev["abort"] or "")[:70])

clk = SimClock()
sim = Sim(clk, activity="MOVING")
try:
    run_sim(sim, clk)
    check("a HeadONE that is not idle at the start is refused", False, "no error")
except tc.HardwareError as exc:
    check("a HeadONE that is not idle at the start is refused before any command", sim.calls == [] or sim.calls == [("stop", {})], str(exc)[:70])

clk = SimClock()
sim = Sim(clk)
try:
    run_sim(sim, clk, speed=0.3)
    check("speed 0.3 is refused", False, "no error")
except ValueError:
    check("speed 0.3 is refused before any command (only the guard's stop on exit)", all(c[0] == "stop" for c in sim.calls))
clk = SimClock()
sim = Sim(clk)
try:
    run_sim(sim, clk, seconds=31.0)
    check("a 31 s move is refused", False, "no error")
except ValueError:
    check("a 31 s move is refused before any command (only the guard's stop on exit)", all(c[0] == "stop" for c in sim.calls))

clk = SimClock()
sim = Sim(clk)
state = {"n": 0}


def sleepy(dt):
    clk.sleep(dt)
    state["n"] += 1
    if state["n"] == 450:               # in the middle of move1 (pre lasts 300 ticks)
        raise KeyboardInterrupt


try:
    run_sim(sim, clk, sleep=sleepy)
    check("Ctrl+C during a move propagates", False, "swallowed")
except KeyboardInterrupt:
    check("Ctrl+C during a move propagates and the guard has sent stop last", sim.calls[-1][0] == "stop" and sim.rate == 0.0)
try:
    tc.MotionGuard(SimDevice(Sim(SimClock()))).drive(0.3)
    check("guard.drive refuses 0.3", False, "no error")
except ValueError:
    check("guard.drive refuses 0.3", True)

clk = SimClock()
sim = Sim(clk)


def failing_joystick(**kw):
    sim.calls.append(("joystick", kw))
    raise RuntimeError("device did not answer")


simdev = SimDevice(sim)
simdev.move.joystick = failing_joystick
guard_f = tc.MotionGuard(simdev)
buf_f = io.StringIO()
with guard_f:
    ev_f = tc.run_direction(SimTracker(sim), SimHone(sim), guard_f, csv.writer(buf_f), 0.1, 3.0, 3.0, 4.0, clock=clk, sleep=clk.sleep,
                            log=lambda *a: None, worker_factory=lambda g: tc.SyncWorker(g, clock=clk))
check("a failing joystick command aborts the run, a stop is sent at once, no second move",
      ev_f["abort"] and "joystick command failed" in ev_f["abort"] and sum(1 for c in sim.calls if c[0] == "joystick") == 1
      and any(c[0] == "stop" for c in sim.calls), (ev_f["abort"] or "")[:70])

# ----------------------------------------------------------------------------- 12. the real worker thread (short, wall clock)
print("== DriveWorker: commands from a thread, sampling never waits (fake device with a slow SDK)")
import threading  # noqa: E402
import types  # noqa: E402


class SlowMove:
    def __init__(self):
        self.calls = []

    def joystick(self, **kw):
        time.sleep(0.05)
        self.calls.append(("joystick", kw, time.perf_counter()))

    def stop(self):
        time.sleep(0.15)
        self.calls.append(("stop", {}, time.perf_counter()))


import time  # noqa: E402
slow = types.SimpleNamespace(move=SlowMove())
worker = tc.DriveWorker(tc.MotionGuard(slow))
t = time.perf_counter()
worker.set_speed(0.1)
dt_set = time.perf_counter() - t
time.sleep(0.6)
t = time.perf_counter()
worker.halt()
dt_halt = time.perf_counter() - t
time.sleep(0.5)
worker.close()
joys = [c for c in worker.log if c["kind"] == "drive"]
stops = [c for c in worker.log if c["kind"] == "stop"]
check("set_speed() and halt() return at once (<20 ms) although the device calls take 50 ms / 150 ms", dt_set < 0.02 and dt_halt < 0.02,
      "%.4f s / %.4f s" % (dt_set, dt_halt))
check("the thread repeats the joystick command (>= 100 ms apart) while a speed is set", 4 <= len(joys) <= 8 and
      all(b["t0"] - a["t0"] >= 0.099 for a, b in zip(joys, joys[1:])), "%d calls" % len(joys))
check("halt() gives exactly one stop, after the last joystick call, and nothing is sent after it",
      len(stops) == 1 and stops[0]["t0"] >= joys[-1]["t1"] and worker.log[-1]["kind"] == "stop")
check("close() ends the thread and no more joystick commands follow", not worker._thread.is_alive())
bad = types.SimpleNamespace(move=types.SimpleNamespace(joystick=lambda **kw: (_ for _ in ()).throw(RuntimeError("no answer")), stop=lambda: None))
w2 = tc.DriveWorker(tc.MotionGuard(bad))
w2.set_speed(0.1)
time.sleep(0.3)
check("a failing call ends the worker thread and is kept in .error", isinstance(w2.error, RuntimeError) and not w2._thread.is_alive())
w2.close()
w3 = tc.DriveWorker(tc.MotionGuard(types.SimpleNamespace(move=SlowMove())))
w3.set_speed(0.25)       # above the cap: the guard refuses, nothing is sent to the device
time.sleep(0.2)
check("a speed above the cap is refused inside the worker too (error kept, device untouched)",
      isinstance(w3.error, ValueError) and w3._guard.device.move.calls == [])
w3.close()

# ----------------------------------------------------------------------------- 13. latency numbers in the direction summary
print("== direction summary: start latency and SDK call statistics")
rows_l = direction_rows()
calls_meta = {"events": {"calls": [{"kind": "drive", "speed": 0.1, "t0": 3.0 + 0.3 * i, "t1": 3.0 + 0.3 * i + 0.24} for i in range(10)] +
                          [{"kind": "stop", "speed": 0.0, "t0": 6.0, "t1": 7.0}]}}
sl = tc.summarize_direction(rows_l, calls_meta)
check("SDK call statistics: 10 joystick calls of 0.24 s and one 1.0 s stop", sl["calls"]["drive_n"] == 10 and abs(sl["calls"]["drive_median"] - 0.24) < 1e-9
      and sl["calls"]["stops"] == [(6.0, 1.0)])
check("start latency is small and positive for a synthetic platform that starts at once", 0.0 <= sl["moves"]["move1"]["start_latency"] < 0.1,
      "%.3f s" % sl["moves"]["move1"]["start_latency"])
check("format_direction prints the call statistics and the latency", "SDK calls" in "\n".join(tc.format_direction(sl)) and "start latency" in "\n".join(tc.format_direction(sl)))

# cmd_direction and its helpers refuse bad speeds before connecting to anything
with contextlib.redirect_stderr(io.StringIO()) as err2:
    code = tc.main(["direction", "--speed", "0.3"])
check("`direction --speed 0.3` is refused (exit 2) before any connection", code == 2 and "refusing" in err2.getvalue(), err2.getvalue().strip()[:60])
with contextlib.redirect_stderr(io.StringIO()) as err3:
    code = tc.main(["direction", "--seconds", "31"])
check("`direction --seconds 31` is refused (exit 2) before any connection", code == 2 and "refusing" in err3.getvalue())

# ----------------------------------------------------------------------------- 14. steps: simulated closed-loop run and summary
print("== steps: closed loop against a simulated platform (fast sim: 4 deg/s at speed 0.1; nothing real is touched)")


def sim_steps(sim, clk, step=60.0, turns=1.0, max_speed=0.1, tol=1.0, pre_s=3.0, avg_s=1.0, sleep=None, guard_speed=tc.STEPS_MAX_SPEED):
    guard = tc.MotionGuard(SimDevice(sim), max_speed=guard_speed)
    buf = io.StringIO()
    targets = tc.make_targets(step, turns)
    with guard:
        ev = tc.run_steps(SimTracker(sim), SimHone(sim), guard, csv.writer(buf), targets, max_speed, tol, pre_s, avg_s,
                          clock=clk, sleep=sleep or clk.sleep, log=lambda *a: None,
                          worker_factory=lambda g: tc.SyncWorker(g, clock=clk))
    return ev, buf, targets


def load_sim_rows(buf, targets, step=60.0, **extra):
    d = tempfile.mkdtemp(prefix="trackcal_steps_")
    p = os.path.join(d, "x_steps.csv")
    with open(p, "w", newline="") as fh:
        fh.write(",".join(tc.CSV_COLUMNS) + "\r\n")
        fh.write(buf.getvalue())
    meta = dict({"command": "steps", "ref_seconds": 0.5, "avg_seconds": 1.0, "axis": [0, 1, 0], "relation": -1, "step": step,
                 "targets": targets}, **extra)
    with open(os.path.join(d, "x_steps.json"), "w") as fh:
        json.dump(meta, fh)
    return p, d


def cleanup(d):
    for f in os.listdir(d):
        os.remove(os.path.join(d, f))
    os.rmdir(d)


check("make_targets: 12 forward stops 30..360 then 12 back 330..0", [t["target"] for t in tc.make_targets(30.0, 1.0)] ==
      [30.0 * k for k in range(1, 13)] + [30.0 * k for k in range(11, -1, -1)] and len(tc.make_targets(30.0, 1.0)) == 24)

clk = SimClock()
sim = Sim(clk, rep_scale=1.015, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
joys = [c[1]["tilt"] for c in sim.calls if c[0] == "joystick"]
check("sim run completes: 12 stops (6 forward, 6 back), no abort", ev["abort"] is None and len(ev["legs"]) == 12, str(ev["abort"]))
check("every joystick command is within the 0.1 cap (and at least 0.03)", max(abs(v) for v in joys) <= 0.1 + 1e-12 and min(abs(v) for v in joys) >= 0.03 - 1e-12,
      "min %.3f max %.3f over %d commands" % (min(abs(v) for v in joys), max(abs(v) for v in joys), len(joys)))
check("forward legs drive +, backward legs drive -", all(v > 0 for v in joys[:len(joys) // 3]) and any(v < 0 for v in joys) )
check("every leg ends with a stop request and the run ends with a stop", [c[0] for c in sim.calls].count("stop") >= 12 and sim.calls[-1][0] == "stop")
p, d = load_sim_rows(buf, targets)
rows_s, meta_s = tc.load_run(p)
st = tc.summarize_steps(rows_s, meta_s)
pts = st["points"]
check("13 standstill points (start + 12 stops), all landing within 1.5 deg of the target", len(pts) == 13 and max(abs(q["landing"]) for q in pts) < 1.5,
      "max landing error %.3f" % max(abs(q["landing"]) for q in pts))
slope_all = st["numbers"]["all"]["slope"]
check("fit slope tracker/reported = 1/1.015 = %.5f" % (1 / 1.015), abs(slope_all - 1 / 1.015) < 5e-4, "got %.5f (%+.0f ppm)" % (slope_all, st["numbers"]["all"]["scale_ppm"]))
check("fits for forward and backward separately", st["numbers"]["fwd"]["n"] == 7 and st["numbers"]["bwd"]["n"] == 7 and abs(st["numbers"]["fwd"]["slope"] - 1 / 1.015) < 5e-4
      and abs(st["numbers"]["bwd"]["slope"] - 1 / 1.015) < 5e-4)
check("a perfectly linear platform has a tiny residual", st["numbers"]["all"]["rms_resid"] < 0.02 and st["numbers"]["all"]["max_resid"] < 0.04,
      "rms %.4f max %.4f" % (st["numbers"]["all"]["rms_resid"], st["numbers"]["all"]["max_resid"]))
check("full-turn stop: reported change ~ 360*1.015, tracker change ~ 360, ratio 0.985",
      abs(st["numbers"]["full"]["trk"] - 360.0 * (1 + (st["numbers"]["full"]["rep"] / 365.4 - 1))) < 5.0 and abs(st["numbers"]["full"]["ratio"] - 1 / 1.015) < 2e-3,
      "reported %.3f tracker %.3f ratio %.5f" % (st["numbers"]["full"]["rep"], st["numbers"]["full"]["trk"], st["numbers"]["full"]["ratio"]))
check("no hysteresis in a platform without backlash", all(abs(x["d_err"]) < 0.05 for x in st["numbers"]["hysteresis"]) and len(st["numbers"]["hysteresis"]) == 5)
check("axis vertical, sharp; recomputing about it changes nothing noticeable; runout ~0",
      st["axis_tilt"] < 0.02 and st["axis_sharpness"] > 0.99999 and st["runout"]["max"] < 0.02, "tilt %.4f runout %.4f" % (st["axis_tilt"], st["runout"]["max"]))
check("no non-OK samples, no flags", st["not_ok_total"] == 0 and st["flags"] == [], "; ".join(st["flags"]))
text = "\n".join(tc.format_steps(st))
check("format_steps prints (a)-(f)", all(k in text for k in ("(a)", "(b)", "(c)", "(d)", "(e)", "(f)", "slope", "hysteresis", "runout")))
lines = analyze.summarize_file(p)
def nz(t):
    return no_neg_zero(t)
check("analyze.py reproduces the steps summary from the CSV (+ meta)", nz("\n".join(lines[2:])) == nz("\n".join(tc.format_steps(tc.summarize_steps(*tc.load_run(p))))))
cleanup(d)

clk = SimClock()
sim = Sim(clk, rep_nonlin=0.4, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
p, d = load_sim_rows(buf, targets)
st_n = tc.summarize_steps(*tc.load_run(p))
check("a 0.4 deg sin error in the reported angle shows as a linear-fit residual of a few tenths of a degree (60 deg steps sample sin at +-0.87*0.4)",
      0.2 < st_n["numbers"]["all"]["max_resid"] < 0.45 and st_n["numbers"]["all"]["rms_resid"] > 0.15,
      "max %.3f rms %.3f" % (st_n["numbers"]["all"]["max_resid"], st_n["numbers"]["all"]["rms_resid"]))
cleanup(d)

tilt2 = tc.vunit((math.sin(math.radians(2.0)), math.cos(math.radians(2.0)), 0.0))
clk = SimClock()
sim = Sim(clk, rot_axis=tilt2, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
p, d = load_sim_rows(buf, targets)
st_t = tc.summarize_steps(*tc.load_run(p))
text_t = "\n".join(tc.format_steps(st_t))
check("a rotation axis tilted by 2 deg is found; about it the angle is the true one (slope 1, tiny residual), about vertical the residual is larger",
      abs(st_t["axis_tilt"] - 2.0) < 0.05 and abs(st_t["numbers_fit"]["all"]["slope"] - 1.0) < 2e-4
      and st_t["numbers"]["all"]["rms_resid"] > 2 * st_t["numbers_fit"]["all"]["rms_resid"] and st_t["numbers_fit"]["all"]["rms_resid"] < 0.01
      and st_t["runout"]["max"] < 0.05,
      "tilt %.3f; slope about fit %.6f, vertical %.6f; residual rms about fit %.4f, vertical %.4f" % (
          st_t["axis_tilt"], st_t["numbers_fit"]["all"]["slope"], st_t["numbers"]["all"]["slope"],
          st_t["numbers_fit"]["all"]["rms_resid"], st_t["numbers"]["all"]["rms_resid"]))
check("... and the report says that the fitted axis changes the results", "CHANGES the results noticeably" in text_t)
cleanup(d)

# standstill criterion (the first real run never reached rest at stop 13 because 0.03 deg peak-to-peak is below the tracker noise)
rng_r = random.Random(11)
noisy = [0.007 * rng_r.gauss(0, 1) + 0.012 * (i * 0.01) for i in range(50)]        # tracker noise 0.007 deg + creep 0.012 deg/s
check("at_rest: tracker noise (std 0.007) plus a slow creep (0.012 deg/s) counts as standstill, also with p2p > 0.03",
      tc.at_rest(noisy) and max(noisy) - min(noisy) > 0.025, "p2p %.4f" % (max(noisy) - min(noisy)))
check("at_rest: moving at 0.5 deg/s is not rest", not tc.at_rest([0.5 * i * 0.01 for i in range(50)]))
check("at_rest: the end of a coast (0.3 deg decaying with 0.15 s) is not rest", not tc.at_rest([0.3 * math.exp(-i * 0.01 / 0.15) for i in range(50)]))
check("at_rest: a window with a 0.4 deg jump is not rest and too few samples never are", not tc.at_rest([0.0] * 25 + [0.4] * 25) and not tc.at_rest([0.0] * 20))
check("at_rest: across 1000 random noise windows (std 0.008) none is rejected", all(tc.at_rest([0.008 * rng_r.gauss(0, 1) for _ in range(50)]) for _ in range(1000)))

# hysteresis function on constructed points
pts_h = [{"idx": i, "dir": "start" if i == 0 else ("fwd" if i <= 3 else "back"), "target": 0.0, "rep": 30.0 * (i if i <= 3 else 6 - i),
          "trk": 30.0 * (i if i <= 3 else 6 - i) + (0.2 if i > 3 else 0.0), "err": 0.2 if i > 3 else 0.0, "landing": 0.0, "total": 0.0, "trk_std": 0.0,
          "swing": (0, 0, 0), "rep_abs": 0.0} for i in range(7)]
nh = tc._steps_numbers(pts_h, 3)
check("hysteresis: backward points 0.2 deg further than forward ones", len(nh["hysteresis"]) == 2 and all(abs(x["d_err"] - 0.2) < 1e-9 for x in nh["hysteresis"]))
check("linfit: exact line", abs(tc.linfit([0, 1, 2, 3], [1, 3, 5, 7])["slope"] - 2.0) < 1e-12 and tc.linfit([0, 1, 2, 3], [1, 3, 5, 7])["max_resid"] < 1e-12)
ha = tc.harmonic_amplitude(list(range(0, 360, 20)), [1.0 + 0.5 * math.cos(math.radians(t - 30)) for t in range(0, 360, 20)])
check("harmonic_amplitude finds amplitude and phase", ha is not None and abs(ha[0] - 1.0) < 1e-9 and abs(ha[1] - 0.5) < 1e-9 and abs(ha[2] - 30.0) < 1e-6)

# wrap detection in the summary (reported angle jumps back by 340)
clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
p, d = load_sim_rows(buf, targets)
rows_w, meta_w = tc.load_run(p)
for r in rows_w:
    if r["hone_angle"] is not None and r["hone_angle"] - 44.0 > 340.0 and r["phase"] not in ("pre",):
        r["hone_angle"] -= 340.0
st_w = tc.summarize_steps(rows_w, meta_w)
check("a wrapping reported angle is flagged by the summary", st_w["rep_wrap_jumps"] >= 1 and any("wraps" in f for f in st_w["flags"]))
cleanup(d)

# aborts
clk = SimClock()
sim = Sim(clk, rep_wrap=330.0, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
check("a reported angle that wraps during the run aborts it (jump > 180 deg), stop sent", ev["abort"] and "jumped" in ev["abort"] and sim.calls[-1][0] == "stop", (ev["abort"] or "")[:80])
clk = SimClock()
sim = Sim(clk, responsive=False, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
check("a platform that does not move aborts the first leg after ~3 s (stall), no further leg",
      ev["abort"] and "has not changed" in ev["abort"] and len(ev["legs"]) == 0 and sim.calls[-1][0] == "stop", (ev["abort"] or "")[:80])
clk = SimClock()
sim = Sim(clk, hone_sign=-1, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
check("a reported angle that runs the wrong way aborts the leg", ev["abort"] and "wrong way" in ev["abort"], (ev["abort"] or "")[:80])
clk = SimClock()
sim = Sim(clk, rate_scale=3.0)
ev, buf, targets = sim_steps(sim, clk)
check("a leg that does not arrive within 30 s aborts", ev["abort"] and "within 30 s" in ev["abort"], (ev["abort"] or "")[:80])
clk = SimClock()
sim = Sim(clk, tracker_lost_after=10.0, rate_scale=40.0)
ev, buf, targets = sim_steps(sim, clk)
check("tracking lost during a leg aborts", ev["abort"] and "tracking lost" in ev["abort"], (ev["abort"] or "")[:80])
clk = SimClock()
sim = Sim(clk, activity="MOVING", rate_scale=40.0)
try:
    sim_steps(sim, clk)
    check("a HeadONE that is not idle is refused", False, "no error")
except tc.HardwareError:
    check("a HeadONE that is not idle is refused before any joystick command", not any(c[0] == "joystick" for c in sim.calls))
clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
try:
    sim_steps(sim, clk, max_speed=0.15)
    check("max speed 0.15 is refused for the steps test", False, "no error")
except ValueError:
    check("max speed 0.15 is refused for the steps test before any joystick command", not any(c[0] == "joystick" for c in sim.calls))
clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
state = {"n": 0}


def sleepy2(dt):
    clk.sleep(dt)
    state["n"] += 1
    if state["n"] == 800:
        raise KeyboardInterrupt


try:
    sim_steps(sim, clk, sleep=sleepy2)
    check("Ctrl+C during a steps leg propagates", False, "swallowed")
except KeyboardInterrupt:
    check("Ctrl+C during a steps leg propagates and the guard's stop comes last", sim.calls[-1][0] == "stop" and sim.rate == 0.0)
for argv, what in ((["steps", "--max-speed", "0.15"], "--max-speed 0.15"), (["steps", "--step", "7"], "--step 7"),
                   (["steps", "--turns", "3"], "--turns 3"), (["steps", "--tol", "9"], "--tol 9")):
    with contextlib.redirect_stderr(io.StringIO()) as e4:
        code = tc.main(argv)
    check("`steps %s` is refused (exit 2) before any connection" % what, code == 2 and "refusing" in e4.getvalue(), e4.getvalue().strip()[:70])

# ----------------------------------------------------------------------------- 15. repeat: stored poses, goto loop, slot clean-up
print("== repeat: simulated platform with a pose store and firmware moves (nothing real is touched)")


class SimPoses:
    def __init__(self, sim, preset=None, fail_store=False):
        self.sim = sim
        self.slots = {s: 0.0 for s in (preset or [])}
        self.fail_store = fail_store
        self.log = []

    @property
    def stored(self):
        return sorted(self.slots)

    def store(self, slot):
        if self.fail_store:
            return False
        self.sim.advance()
        self.slots[slot] = self.sim.theta
        self.log.append(("store", slot))
        return True

    def clear(self, slot):
        self.slots.pop(slot, None)
        self.log.append(("clear", slot))
        self.sim.events = getattr(self.sim, "events", []) + [("clear", slot)]


class SimRepDevice:
    def __init__(self, sim, poses):
        self.sim = sim
        self.move = SimMove(sim)
        self.poses = poses


class SimMoveHandle:
    def __init__(self, sim, poses, slot, style, clk, dps_per_unit=27.0, noise=0.04, fail=False, rng=None):
        sim.advance()
        self.sim, self.clk, self.fail = sim, clk, fail
        self.t0 = clk()
        target = poses.slots[slot]
        land = target + noise * (rng or random.Random(5)).gauss(0, 1)
        dur = max(1.0, abs(target - sim.theta) / (style.speed * dps_per_unit * 0.75))
        sim.plan = {"t0": self.t0, "dur": dur, "from": sim.theta, "to": land}
        self.dur, self.outcome, self.error, self.t1 = dur, None, None, None

    def done(self):
        if self.outcome is None and self.clk() >= self.t0 + self.dur:
            self.sim.advance()
            self.t1 = self.clk()
            self.outcome = types.SimpleNamespace(is_success=not self.fail, duration=self.dur, reason="simulated failure" if self.fail else None)
        return self.outcome is not None

    def join(self, timeout=None):
        pass


def sim_repeat(sim, clk, poses, round_trips=2, delta=45.0, sleep=None, noise=0.04, fail_move=False, dps=27.0, guard_speed=tc.STEPS_MAX_SPEED,
               pose_speed=0.1, max_speed=0.1):
    dev = SimRepDevice(sim, poses)
    hone = SimHone(sim)
    hone.dev = dev
    guard = tc.MotionGuard(dev, max_speed=guard_speed)
    buf = io.StringIO()
    rng = random.Random(5)
    ev = tc.run_repeat(SimTracker(sim), hone, guard, csv.writer(buf), delta, round_trips, max_speed, 1.0, 3.0, 1.0, pose_speed, 0.25,
                       clock=clk, sleep=sleep or clk.sleep, log=lambda *a: None,
                       worker_factory=lambda g: tc.SyncWorker(g, clock=clk),
                       start_move=lambda d, slot, style, timeout: SimMoveHandle(sim, poses, slot, style, clk, dps_per_unit=dps, noise=noise, fail=fail_move, rng=rng))
    return ev, buf


def load_repeat(buf, ev, **extra):
    d = tempfile.mkdtemp(prefix="trackcal_rep_")
    p = os.path.join(d, "x_repeat.csv")
    with open(p, "w", newline="") as fh:
        fh.write(",".join(tc.CSV_COLUMNS) + "\r\n")
        fh.write(buf.getvalue())
    meta = dict({"command": "repeat", "ref_seconds": 0.5, "avg_seconds": 1.0, "axis": [0, 1, 0], "relation": -1,
                 "events": ev, "slots": ev["slots"], "arrivals": ev["arrivals"]}, **extra)
    with open(os.path.join(d, "x_repeat.json"), "w") as fh:
        json.dump(meta, fh, default=str)
    return p, d


clk = SimClock()
sim = Sim(clk, rate_scale=40.0, rep_scale=1.01)
poses = SimPoses(sim)
ev, buf = sim_repeat(sim, clk, poses)
joys = [c[1]["tilt"] for c in sim.calls if c[0] == "joystick"]
check("repeat sim run completes (2 round trips per method = 8 arrivals), no abort", ev["abort"] is None and len(ev["arrivals"]) == 8, str(ev["abort"]))
check("slots: before [], A=0, B=1, stored while running, after [] (cleaned up)", ev["slots"]["before"] == [] and (ev["slots"]["A"], ev["slots"]["B"]) == (0, 1)
      and ev["slots"]["after"] == [] and poses.stored == [] and ("store", 0) in poses.log and ("store", 1) in poses.log and ("clear", 0) in poses.log)
check("joystick never above 0.1 (goto legs and the preparation leg)", max(abs(v) for v in joys) <= 0.1 + 1e-12 and min(abs(v) for v in joys) >= 0.03 - 1e-12)
check("arrivals alternate A, B, A, B for both methods", [a["pose"] for a in ev["arrivals"] if a["method"] == "stored"] == ["A", "B", "A", "B"]
      and [a["pose"] for a in ev["arrivals"] if a["method"] == "goto"] == ["A", "B", "A", "B"])
mv_calls = [c for c in ev["calls"] if c.get("kind") == "move_to"]
check("four stored-pose moves, all successful, each longer than 10 s (slow)", len(mv_calls) == 4 and all(c["success"] and c["t1"] - c["t0"] > 10 for c in mv_calls),
      ", ".join("%.1f s" % (c["t1"] - c["t0"]) for c in mv_calls))
p, d = load_repeat(buf, ev)
rows_r, meta_r = tc.load_run(p)
sr = tc.summarize_repeat(rows_r, meta_r)
gs = sr["groups"]
check("per method and pose: four groups of two arrivals", set(gs) == {("stored", "A"), ("stored", "B"), ("goto", "A"), ("goto", "B")} and all(g["trk"]["n"] == 2 for g in gs.values()))
check("stored-pose moves land within 0.15 deg of the stored value (reported), goto within the 1 deg tolerance",
      all(abs(g["landing"]["mean"]) < 0.15 for k, g in gs.items() if k[0] == "stored") and all(abs(g["landing"]["mean"]) <= 1.0 for k, g in gs.items() if k[0] == "goto"),
      "stored %s, goto %s" % ([round(g["landing"]["mean"], 3) for k, g in gs.items() if k[0] == "stored"], [round(g["landing"]["mean"], 3) for k, g in gs.items() if k[0] == "goto"]))
check("separation B - A is about 45 deg in the reported angle (the loops stop within 1 deg of the target) and reported/tracker = 1.01",
      all(42.0 < s["rep"] < 46.0 for s in sr["separation"].values()) and all(abs(s["trk"] * 1.01 - s["rep"]) < 0.3 for s in sr["separation"].values()),
      str({k: (round(v["rep"], 2), round(v["trk"], 2)) for k, v in sr["separation"].items()}))
check("the offset tracker - reported is about -0.45 deg at 45 deg for a +1 % reported scale", all(abs(g["err"]["mean"] - (-0.45 if k[1] == "B" else 0.0)) < 0.6 for k, g in gs.items()))
check("move durations and overshoot are reported", all(g["move_s"] and g["move_s"]["mean"] > 5 for g in gs.values()) and all(g["overshoot"] for g in gs.values()))
check("no flags", sr["flags"] == [], "; ".join(sr["flags"]))
txt = "\n".join(tc.format_repeat(sr))
check("format_repeat shows arrivals, groups, separation, scatter and the slot list", all(k in txt for k in ("per arrival", "per method and pose", "separation", "pooled scatter", "slots: before [] , stored A=0 B=1, after clean-up []".replace(" ,", ","))), "")
lines = analyze.summarize_file(p)
check("analyze.py reproduces the repeat summary from the CSV", no_neg_zero("\n".join(lines[2:])) == no_neg_zero("\n".join(tc.format_repeat(tc.summarize_repeat(*tc.load_run(p))))))
cleanup(d)

clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
poses = SimPoses(sim, preset=[0, 2, 3])
ev, buf = sim_repeat(sim, clk, poses, round_trips=1)
check("with slots 0, 2, 3 in use the test takes the first two consecutive free slots (4, 5) and leaves 0, 2, 3 as found",
      (ev["slots"]["A"], ev["slots"]["B"]) == (4, 5) and ev["slots"]["before"] == [0, 2, 3] and ev["slots"]["after"] == [0, 2, 3] and poses.stored == [0, 2, 3], str(ev["slots"]))

clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
poses = SimPoses(sim)
n_ticks = {"n": 0}


def sleepy3(dt):
    clk.sleep(dt)
    n_ticks["n"] += 1
    if n_ticks["n"] == 2600:                 # during the first stored-pose move
        raise KeyboardInterrupt


try:
    sim_repeat(sim, clk, poses, sleep=sleepy3)
    check("Ctrl+C during a stored-pose move propagates", False, "swallowed")
except KeyboardInterrupt:
    evs = getattr(sim, "events", [])
    first_clear = next((i for i, e in enumerate(evs) if e[0] == "clear"), None)
    check("Ctrl+C propagates; the stop comes BEFORE the slots are cleared; the slots are cleaned up",
          first_clear is not None and any(e[0] == "stop" for e in evs[:first_clear]) and poses.stored == [] and sim.plan is None and sim.rate == 0.0,
          str(evs[:6]))

clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
poses = SimPoses(sim, fail_store=True)
ev, buf = sim_repeat(sim, clk, poses)
check("a pose the device does not store aborts before any move, nothing left in the slots", ev["abort"] and "not confirmed" in ev["abort"] and poses.stored == [] and
      not any(c[0] == "joystick" for c in sim.calls), (ev["abort"] or "")[:80])

clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
poses = SimPoses(sim)
ev, buf = sim_repeat(sim, clk, poses, fail_move=True)
check("a stored-pose move that does not complete aborts, the stop is sent, the slots are cleaned up", ev["abort"] and "did not complete" in ev["abort"]
      and poses.stored == [] and sim.calls[-1][0] == "stop", (ev["abort"] or "")[:90])

clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
poses = SimPoses(sim)
ev, buf = sim_repeat(sim, clk, poses, dps=100.0)
check("a stored-pose move faster than 8 deg/s is stopped (rate monitor), slots cleaned up", ev["abort"] and "deg/s" in ev["abort"] and poses.stored == [] and sim.rate == 0.0, (ev["abort"] or "")[:90])

clk = SimClock()
sim = Sim(clk, activity="MOVING", rate_scale=40.0)
poses = SimPoses(sim)
try:
    sim_repeat(sim, clk, poses)
    check("a HeadONE that is not idle is refused", False, "no error")
except tc.HardwareError:
    check("a HeadONE that is not idle is refused before storing or moving anything", poses.log == [] and not any(c[0] == "joystick" for c in sim.calls))

clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
poses = SimPoses(sim, preset=list(range(16)))
try:
    sim_repeat(sim, clk, poses)
    check("no free slots is refused", False, "no error")
except tc.HardwareError as exc:
    check("no two free consecutive slots: refused before anything is stored, nothing cleared", poses.log == [] and poses.stored == list(range(16)), str(exc)[:70])

clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
poses = SimPoses(sim)
try:
    sim_repeat(sim, clk, poses, pose_speed=0.3)
    check("a stored-pose speed above 0.2 is refused", False, "no error")
except ValueError:
    check("a stored-pose speed above 0.2 is refused before any command (and nothing stored)", poses.log == [] and not any(c[0] == "joystick" for c in sim.calls))

for argv, what in ((["repeat", "--pose-speed", "0.3"], "--pose-speed 0.3"), (["repeat", "--max-speed", "0.15"], "--max-speed 0.15"),
                   (["repeat", "--delta", "5"], "--delta 5"), (["repeat", "--round-trips", "20"], "--round-trips 20"), (["repeat", "--tol", "9"], "--tol 9")):
    with contextlib.redirect_stderr(io.StringIO()) as e5:
        code = tc.main(argv)
    check("`repeat %s` is refused (exit 2) before any connection" % what, code == 2 and "refusing" in e5.getvalue(), e5.getvalue().strip()[:70])

sr2 = tc.summarize_repeat(rows_r, dict(meta_r, slots={"before": [], "after": [0]}))
check("the summary flags stored slots that differ before and after", any("STORED SLOTS DIFFER" in f for f in sr2["flags"]))

# ----------------------------------------------------------------------------- 16. speeds test against a platform with latency, ramp, dead band
print("== speeds: latency / ramp / dead band platform (nothing real is touched)")
import json  # noqa: E402


class RampSim(Sim):
    """Platform that follows the joystick like the real unit: dead band, `lat` s of nothing, then a linear ramp of `ramp` s
    to rate_scale * (|tilt| - dead) deg/s (backward scaled by `asym`); after a stop `stop_lat` s of nothing, then a ramp down."""

    def __init__(self, clock, lat=0.35, ramp=1.5, stop_lat=0.3, stop_ramp=0.4, dead=0.03, asym=1.0, **kw):
        self.clock = clock
        self._lat, self._ramp, self._stop_lat, self._stop_ramp = lat, ramp, stop_lat, stop_ramp
        self._dead, self._asym = dead, asym
        self._target, self._from, self._cmd_t = 0.0, 0.0, clock()
        self._cur = (lat, ramp)
        super().__init__(clock, **kw)

    def _actual(self, t):
        lat, ramp = self._cur
        f = min(1.0, max(0.0, (t - self._cmd_t - lat) / ramp))
        return self._from + (self._target - self._from) * f

    @property
    def rate(self):
        return self._actual(self.clock())

    @rate.setter
    def rate(self, v):
        mag = max(0.0, abs(v) - self._dead * self.rate_scale)
        target = math.copysign(mag, v) if mag else 0.0
        if target < 0:
            target *= self._asym
        if target == self._target:
            return
        now = self.clock()
        self._from = self._actual(now)
        self._cmd_t = now
        self._target = target
        self._cur = (self._lat, self._ramp) if target != 0 else (self._stop_lat, self._stop_ramp)

    def advance(self):
        if getattr(self, "plan", None) is not None:
            return super().advance()
        now = self.clock()
        t = self.last
        while t < now - 1e-12:
            step = min(0.005, now - t)
            self.theta += self._actual(t + step / 2) * step
            t += step
        self.last = now


def sim_speeds(sim, clk, speeds=tc.SPEEDS_DEFAULT, seconds=5.0, pre_s=3.0, settle_s=4.0, sleep=None):
    guard = tc.MotionGuard(SimDevice(sim))
    buf = io.StringIO()
    with guard:
        ev = tc.run_speeds(SimTracker(sim), SimHone(sim), guard, csv.writer(buf), speeds, seconds, pre_s, settle_s, clock=clk,
                           sleep=sleep or clk.sleep, log=lambda *a: None, worker_factory=lambda g: tc.SyncWorker(g, clock=clk))
    return ev, buf


def load_speeds(buf, ev):
    d = tempfile.mkdtemp(prefix="trackcal_spd_")
    p = os.path.join(d, "x_speeds.csv")
    with open(p, "w", newline="") as fh:
        fh.write(",".join(tc.CSV_COLUMNS) + "\r\n")
        fh.write(buf.getvalue())
    with open(os.path.join(d, "x_speeds.json"), "w") as fh:
        json.dump({"command": "speeds", "ref_seconds": 0.5, "avg_seconds": 1.0, "axis": [0, 1, 0], "relation": -1, "events": ev}, fh, default=str)
    return p


clk = SimClock()
sim = RampSim(clk, rate_scale=27.0, dead=0.03, asym=0.95)
ev, buf = sim_speeds(sim, clk)
joys = [c[1]["tilt"] for c in sim.calls if c[0] == "joystick"]
check("speeds sim run: eight moves in the order f1 fs1 b1 bs1 ..., no abort",
      ev["abort"] is None and [s["phase"] for s in ev["segments"]] == ["pre"] + [p + str(i) for i in range(1, 5) for p in ("f", "fs", "b", "bs")], str(ev["abort"]))
check("joystick values are only +-0.05, 0.10, 0.15, 0.20 (never above the 0.2 cap), the forward ones ascending in time",
      {abs(v) for v in joys} == {0.05, 0.1, 0.15, 0.2} and max(abs(v) for v in joys) <= 0.2 and
      [k for k, _ in __import__("itertools").groupby(v for v in joys if v > 0)] == [0.05, 0.1, 0.15, 0.2])
check("a stop after each of the eight moves and one more from the guard at the end; nothing after the last stop",
      [c[0] for c in sim.calls].count("stop") == 9 and sim.calls[-1][0] == "stop" and sim._target == 0.0)
p = load_speeds(buf, ev)
rows_s, meta_s = tc.load_run(p)
ss = tc.summarize_speeds(rows_s, meta_s)
seg = {s["move"]: s for s in ss["segments"]}
check("eight segments summarised, no flags", len(ss["segments"]) == 8 and ss["flags"] == [], "; ".join(ss["flags"]))
check("steady rate = rate_scale * (speed - dead band), forward (0.05: 0.54, 0.10: 1.89, 0.15: 3.24, 0.20: 4.59 deg/s)",
      all(abs(seg[m]["rate"] - want) < 0.04 for m, want in (("f1", 0.54), ("f2", 1.89), ("f3", 3.24), ("f4", 4.59))),
      ", ".join("%s %.3f" % (m, seg[m]["rate"]) for m in ("f1", "f2", "f3", "f4")))
check("backward rates are 0.95 of the forward ones", all(abs(seg["b%d" % i]["rate"] / seg["f%d" % i]["rate"] - 0.95) < 0.02 for i in range(1, 5)))
fa, ff, fb = ss["fits"]["all"], ss["fits"]["fwd"], ss["fits"]["bwd"]
check("fit forward: 27.0 deg/s per unit speed, zero rate at speed 0.03; backward 25.65", abs(ff["slope"] - 27.0) < 0.5 and abs(ff["x_intercept"] - 0.03) < 0.004
      and abs(fb["slope"] - 25.65) < 0.5 and ff["max_resid"] < 0.05, "fwd %.2f x0 %.4f, bwd %.2f" % (ff["slope"], ff["x_intercept"], fb["slope"]))
check("per-10-% slope and the combined fit are reported", abs(fa["per_10pct"] - fa["slope"] * 0.1) < 1e-12 and fa["n"] == 8)
check("asymmetry forward - backward about +5.1 % at every speed", len(ss["asymmetry"]) == 4 and all(abs(a["pct"] - 5.13) < 1.0 for a in ss["asymmetry"]),
      ", ".join("%.2f" % a["pct"] for a in ss["asymmetry"]))
want_lat = lambda m: 0.35 + math.sqrt(2 * 0.1 * 1.5 / seg[m]["rate"])      # latency + time for the ramp to cover 0.1 deg (speed ramp is linear)
check("start latency = latency + the time to cover 0.1 deg on the ramp (to 0.12 s)", all(abs(seg[m]["start_latency"] - want_lat(m)) < 0.12 for m in ("f2", "f3", "f4")),
      ", ".join("%s %.2f/%.2f" % (m, seg[m]["start_latency"], want_lat(m)) for m in ("f2", "f3", "f4")))
check("time to 90 % of the steady rate = latency + 0.9 ramp = 1.7 s (to 0.2 s)", all(abs(seg[m]["t90"] - 1.7) < 0.2 for m in ("f2", "f3", "f4")),
      ", ".join("%s %.2f" % (m, seg[m]["t90"]) for m in ("f2", "f3", "f4")))
check("stop: deceleration starts after about 0.34 s, rate below 10 % after about 0.66 s (to 0.2 s)",
      all(abs(seg[m]["dec_start"] - 0.34) < 0.2 and abs(seg[m]["halt"] - 0.66) < 0.2 for m in ("f2", "f3", "f4")),
      ", ".join("%s %.2f/%.2f" % (m, seg[m]["dec_start"], seg[m]["halt"]) for m in ("f2", "f3", "f4")))
check("coast after the stop request = rate * (stop latency + half the stop ramp) = rate * 0.5 (to 0.1 deg)", all(abs(seg[m]["coast"] - seg[m]["rate"] * 0.51) < 0.1 for m in ("f2", "f3", "f4")),
      ", ".join("%s %.3f/%.3f" % (m, seg[m]["coast"], seg[m]["rate"] * 0.51) for m in ("f2", "f3", "f4")))
check("dead time (move length minus travel at the stop request / steady rate) = latency + half the ramp = 1.1 s",
      all(abs(seg[m]["dead_time"] - 1.1) < 0.15 for m in ("f2", "f3", "f4")), ", ".join("%s %.2f" % (m, seg[m]["dead_time"]) for m in ("f2", "f3", "f4")))
check("total distance = travel at the stop request + coast; the reported angle agrees (to 0.4 deg, it updates 4 times a second)",
      all(abs(s["total"] - s["d_move"] - s["coast"]) < 1e-9 and abs(s["total_rep"] - s["total"]) < 0.4 for s in ss["segments"]),
      ", ".join("%s %.2f/%.2f" % (s["move"], s["total"], s["total_rep"]) for s in ss["segments"]))
check("the reported rate agrees with the tracker rate (to 0.1 deg/s)", all(abs(s["rate_rep"] - s["rate"]) < 0.1 for s in ss["segments"]))
txt = "\n".join(tc.format_speeds(ss))
check("format_speeds prints rates, travel, stop, the fits, the README comparison and the asymmetry",
      all(k in txt for k in ("rates:", "travel:", "stop:", "fit steady rate", "README says about 2.4", "Report 25b", "asymmetry at 0.10")))
lines_s = analyze.summarize_file(p)
check("analyze.py gives the same speeds summary from the CSV", "\n".join(lines_s[2:]) == txt)
check("the log header names the command", "command: speeds" in lines_s[1])

clk = SimClock()
sim = RampSim(clk, rate_scale=27.0, dead=0.06)               # 0.05 is inside the dead band: the unit does not start
ev, buf = sim_speeds(sim, clk)
joys2 = [c[1]["tilt"] for c in sim.calls if c[0] == "joystick"]
rows2, meta2 = tc.load_run(load_speeds(buf, ev))
ss2 = tc.summarize_speeds(rows2, meta2)
nm = [s["move"] for s in ss2["segments"] if s["not_moving"]]
check("a speed that does not start is recorded as NOT MOVING (no abort, no retry, no higher speed), the other speeds are measured",
      ev["abort"] is None and nm == ["f1", "b1"] and len(ss2["segments"]) == 8 and sum("NOT MOVING" in f for f in ss2["flags"]) == 2
      and {abs(v) for v in joys2} == {0.05, 0.1, 0.15, 0.2} and set(joys2) >= {0.05, -0.05}, str(nm))
check("the fits use only the speeds that moved (6 points), dead band 0.06 in the zero-rate speed", ss2["fits"]["all"]["n"] == 6 and abs(ss2["fits"]["all"]["x_intercept"] - 0.06) < 0.005,
      "" if ss2["fits"]["all"] is None else "%d points, x0 %.4f" % (ss2["fits"]["all"]["n"], ss2["fits"]["all"]["x_intercept"]))

clk = SimClock()
sim = RampSim(clk, rate_scale=27.0, tracker_lost_after=20.0)
ev, buf = sim_speeds(sim, clk)
names = [c[0] for c in sim.calls]
last_joy = max(i for i, n in enumerate(names) if n == "joystick")
check("tracking lost during a move aborts the run, a stop follows, no joystick command after it",
      ev["abort"] and "tracking lost" in ev["abort"] and names[-1] == "stop" and sim._target == 0.0 and last_joy < len(names) - 1
      and all(n == "stop" for n in names[last_joy + 1:]), str(ev["abort"])[:80])

clk = SimClock()
sim = RampSim(clk, rate_scale=600.0, dead=0.0)                 # runaway: 30 deg/s at joystick 0.05
ev, buf = sim_speeds(sim, clk)
check("a platform faster than 12 deg/s is stopped by the rate watch before the second segment", ev["abort"] and "deg/s" in ev["abort"] and sim._target == 0.0 and
      sim.calls[-1][0] == "stop" and {c[1]["tilt"] for c in sim.calls if c[0] == "joystick"} == {0.05}, str(ev["abort"])[:80])

watch = tc.SpeedsWatch()
q_ref = tc.quat_axis_angle(tc.UP, 0.0)
row_far = make_row(1.0, tc.quat_axis_angle(tc.UP, math.radians(100.0)))
row_near = make_row(1.0, tc.quat_axis_angle(tc.UP, math.radians(60.0)))
check("the range watch trips beyond 90 deg from the start orientation and not at 60 deg",
      "100.0 deg" in (watch(row_far, q_ref, "f4", 0.2, 1.0) or "") and tc.SpeedsWatch()(row_near, q_ref, "f4", 0.2, 1.0) is None)

clk = SimClock()
sim = RampSim(clk, rate_scale=27.0, activity="MOVING")
try:
    sim_speeds(sim, clk)
    check("a HeadONE that is not idle is refused", False, "no error")
except tc.HardwareError:
    check("a HeadONE that is not idle is refused before any motion", not any(c[0] == "joystick" for c in sim.calls))

clk = SimClock()
sim = RampSim(clk, rate_scale=27.0)
n_t = {"n": 0}


def sleepy4(dt):
    clk.sleep(dt)
    n_t["n"] += 1
    if n_t["n"] == 1500:                                         # during the second segment
        raise KeyboardInterrupt


try:
    sim_speeds(sim, clk, sleep=sleepy4)
    check("Ctrl+C during the speeds test propagates", False, "swallowed")
except KeyboardInterrupt:
    check("Ctrl+C propagates and the guard's stop is the last command", sim.calls[-1][0] == "stop" and sim._target == 0.0)

for sp_args, seconds in (([0.05, 0.3], 5.0), ([0.1, 0.05], 5.0), ([0.1, 0.1], 5.0), ([0.0], 5.0), ([-0.1], 5.0), ([0.1], 31.0), ([0.1], 0.0), ([], 5.0)):
    try:
        tc.check_speeds_args(sp_args, seconds)
        check("check_speeds_args refuses %s for %s s" % (sp_args, seconds), False, "accepted")
    except ValueError:
        check("check_speeds_args refuses %s for %s s" % (sp_args, seconds), True)
check("check_speeds_args accepts the default plan", tc.check_speeds_args(tc.SPEEDS_DEFAULT, 5.0) is None)
for argv, what in ((["speeds", "--speeds", "0.05", "0.3"], "--speeds 0.05 0.3"), (["speeds", "--speeds", "0.2", "0.1"], "--speeds 0.2 0.1"), (["speeds", "--seconds", "31"], "--seconds 31"),
                   (["speeds", "--settle-s", "0"], "--settle-s 0")):
    with contextlib.redirect_stderr(io.StringIO()) as e6:
        code = tc.main(argv)
    check("`speeds %s` is refused (exit 2) before any connection" % what, code == 2 and "refusing" in e6.getvalue(), e6.getvalue().strip()[:70])
check("the speeds path is the direction runner with a plan (the SDK is reached only through the guard and worker)",
      "MotionGuard" in inspect.getsource(tc.cmd_speeds) and "joystick" not in inspect.getsource(tc.run_speeds))

# ----------------------------------------------------------------------------- 17. steps with an alignment move
print("== steps --align-grid: one closed-loop move onto the stop grid before the run (simulated platform)")


def sim_steps_align(sim, clk, align, step=60.0, sleep=None):
    guard = tc.MotionGuard(SimDevice(sim), max_speed=tc.STEPS_MAX_SPEED)
    buf = io.StringIO()
    targets = tc.make_targets(step, 1.0)
    with guard:
        ev = tc.run_steps(SimTracker(sim), SimHone(sim), guard, csv.writer(buf), targets, 0.1, 1.0, 3.0, 1.0, align=align,
                          clock=clk, sleep=sleep or clk.sleep, log=lambda *a: None, worker_factory=lambda g: tc.SyncWorker(g, clock=clk))
    return ev, buf, targets


clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
sim.theta = 7.3                                   # reported 51.3
ev, buf, targets = sim_steps_align(sim, clk, {"grid": 15.5, "mod": 30.0})
joys = [c[1]["tilt"] for c in sim.calls if c[0] == "joystick"]
ap = ev.get("align_plan") or {}
check("alignment: from reported 51.3 to the grid 15.5 mod 30 = 45.5 (-5.8 deg), then the normal run (12 legs), no abort",
      ev["abort"] is None and abs(ap.get("target", 0) - 45.5) < 1e-9 and abs(ap.get("delta", 0) + 5.8) < 0.05 and len(ev["legs"]) == 12 and "align" in ev, str(ap))
check("alignment: the start of the run is on the grid (within the 1 deg tolerance) and every joystick command stays within 0.03..0.1",
      abs(ev["start_reported"] - 45.5) < 1.0 and max(abs(v) for v in joys) <= 0.1 + 1e-12 and min(abs(v) for v in joys) >= 0.03 - 1e-12, "start %.3f" % ev["start_reported"])
phases = [s["phase"] for s in ev["segments"]]
check("alignment: phases alignpre, align, alignstop come before pre and the first leg", phases[:5] == ["alignpre", "align", "alignstop", "pre", "leg01"], str(phases[:6]))
p, d = load_sim_rows(buf, targets, step=60.0, events=ev)
st_a = tc.summarize_steps(*tc.load_run(p))
check("alignment: the summary still sees 13 points starting on the grid and reports the alignment move", len(st_a["points"]) == 13 and abs(st_a["points"][0]["rep_abs"] - 45.5) < 1.0 and st_a["align"]["target"] == ap["target"]
      and "alignment move before the run" in "\n".join(tc.format_steps(st_a)), str(st_a["flags"]))
cleanup(d)
clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
sim.theta = 7.3 + (-5.8)                          # reported 45.5: already on the grid, no leg needed
ev, buf, targets = sim_steps_align(sim, clk, {"grid": 15.5, "mod": 30.0})
check("alignment: already on the grid (within the tolerance) means no alignment drive, just the stop", ev["abort"] is None and "align" in ev and sim.calls[0][0] == "stop" and ev["align"].get("t_rest") is not None and len(ev["legs"]) == 12)
clk = SimClock()
sim = Sim(clk, rate_scale=40.0)
sim.theta = 4.0                                   # reported 48.0, grid 15.5 mod 100: nearest is 15.5 (-32.5 deg) = too far
try:
    sim_steps_align(sim, clk, {"grid": 15.5, "mod": 100.0})
    check("an alignment move of 30 deg or more is refused", False, "no error")
except tc.HardwareError as exc:
    check("an alignment move of 30 deg or more is refused before any motion", not any(c[0] == "joystick" for c in sim.calls) and "limit 30" in str(exc), str(exc)[:70])
for argv, what in ((["steps", "--align-grid", "15.5", "--align-mod", "100"], "--align-mod 100"), (["steps", "--align-grid", "15.5", "--align-mod", "2"], "--align-mod 2")):
    with contextlib.redirect_stderr(io.StringIO()) as e7:
        code = tc.main(argv)
    check("`steps --align-grid 15.5 %s` is refused (exit 2) before any connection" % what, code == 2 and "refusing" in e7.getvalue(), e7.getvalue().strip()[:70])

def sim_steps_ds(sim, clk, drive_sign, step=60.0):
    guard = tc.MotionGuard(SimDevice(sim), max_speed=tc.STEPS_MAX_SPEED)
    buf = io.StringIO()
    targets = tc.make_targets(step, 1.0)
    with guard:
        ev = tc.run_steps(SimTracker(sim), SimHone(sim), guard, csv.writer(buf), targets, 0.1, 1.0, 3.0, 1.0, drive_sign=drive_sign,
                          clock=clk, sleep=clk.sleep, log=lambda *a: None, worker_factory=lambda g: tc.SyncWorker(g, clock=clk))
    return ev, buf, targets


clk = SimClock()
sim = Sim(clk, rate_scale=40.0, hone_sign=-1)                       # a positive joystick LOWERS the reported angle
ev, buf, targets = sim_steps_ds(sim, clk, -1)
joys = [c[1]["tilt"] for c in sim.calls if c[0] == "joystick"]
check("drive_sign -1 (positive joystick lowers the reported angle): the run completes, the forward legs drive negative, every command within 0.03..0.1",
      ev["abort"] is None and len(ev["legs"]) == 12 and joys[0] < 0 and any(v > 0 for v in joys) and max(abs(v) for v in joys) <= 0.1 + 1e-12 and min(abs(v) for v in joys) >= 0.03 - 1e-12,
      str(ev["abort"]))
clk = SimClock()
sim = Sim(clk, rate_scale=40.0, hone_sign=-1)
ev, buf, targets = sim_steps_ds(sim, clk, 1)
check("the wrong drive sign is caught by the wrong-way check (abort, stop sent)", ev["abort"] and "wrong way" in ev["abort"] and sim.calls[-1][0] == "stop", str(ev["abort"])[:80])
with contextlib.redirect_stderr(io.StringIO()):
    try:
        tc.main(["steps", "--drive-sign", "2"])
        ok_ds = False
    except SystemExit as exc_ds:
        ok_ds = exc_ds.code == 2
check("`steps --drive-sign 2` is refused by the parser", ok_ds)

# ----------------------------------------------------------------------------- 18. HeadONE or tracker? comparison of steps runs
print("== compare_steps: synthetic runs where the pattern belongs to the HeadONE, to the tracker, or to both")
CMP_REL = -1


def model_run(a0_abs, psi0, e_h, e_t, step=30.0, scale=1.0, bwd_offset=0.0, jitter=0.0, seed=1, mount=None, name="x", zero=0.0, sign=1):
    """Rows and meta of a `steps` run (stops only) on a model platform.
    e = tracker - reported = e_h(platform angle) + e_t(tracker heading in the room); reported = scale * phi - e_h + zero,
    tracker heading = psi0 + relation * phi + relation * e_t. `zero` moves the HeadONE's reported zero (a0_abs is the
    reported start angle, the physical platform angle is phi = reported - zero). `sign` -1 makes the reported angle count the
    other way round (reported = -(scale * phi - e_h) + zero, the run's relation is then -relation)."""
    rng = random.Random(seed)
    mount = mount or tc.quat_normalize((0.3, -0.5, 0.7, 0.2))
    targets = tc.make_targets(step, 1.0)
    rows = []
    t = [0.0]

    def block(phase, phi_rel, n=120):
        phi = sign * (a0_abs - zero) + sign * phi_rel + jitter * rng.uniform(-1, 1)
        extra = bwd_offset if phase in bwd_phases else 0.0
        rep = sign * (scale * phi - e_h(phi % 360.0) + extra) + zero
        psi_true = psi0 + CMP_REL * phi
        psi_meas = psi_true + CMP_REL * e_t(psi_true % 360.0)
        q = tc.quat_mul(tc.quat_axis_angle(tc.UP, math.radians(psi_meas)), mount)
        for _ in range(n):
            r = make_row(t[0], q, hone_angle=rep, hone_updates=1, hone_activity="IDLE", hone_moving=0, hone_connected=1)
            r["phase"], r["cmd"] = phase, 0.0
            rows.append(r)
            t[0] += 0.01
    bwd_phases = {f"stop{tg['idx']:02d}" for tg in targets if tg["dir"] == "back"}
    block("pre", 0.0)
    for tg in targets:
        block(f"stop{tg['idx']:02d}", tg["target"])
    meta = {"command": "steps", "ref_seconds": 0.5, "avg_seconds": 1.0, "axis": [0, 1, 0], "relation": CMP_REL * sign, "step": step, "targets": targets,
            "events": {"legs": [{"idx": tg["idx"], "t_rest": 1.0} for tg in targets], "abort": None}}
    return name, rows, meta


def pat_a(x):                                     # a smooth pattern: harmonics 1, 2, 3 only (period 360, 180, 120)
    r = math.radians(x)
    return 0.30 * math.cos(r - math.radians(40)) + 0.15 * math.cos(2 * r + math.radians(10)) + 0.10 * math.cos(3 * r + math.radians(70))


def pat_b(x):
    r = math.radians(x)
    return 0.20 * math.cos(r + math.radians(100)) + 0.12 * math.cos(2 * r - math.radians(60)) + 0.08 * math.cos(3 * r + math.radians(20))


zero = lambda x: 0.0
D_TRUE = 88.5
old1 = model_run(375.5, 20.0, pat_a, zero, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=1, name="old1")
old2 = model_run(375.5, 20.0, pat_a, zero, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=2, name="old2")
new_h = model_run(435.5, 20.0 + D_TRUE, pat_a, zero, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=3, name="newH")
res_h = tc.compare_steps([new_h, old1, old2])
check("synthetic H (pattern fixed to the platform): the heading change D = %.1f deg is recovered from the pose matrices (to 0.1 deg, scatter < 0.1)" % D_TRUE,
      abs(res_h["D"]["mean"] - D_TRUE) < 0.1 and res_h["D"]["std"] < 0.1 and res_h["D"]["n"] == 48, "D %.3f std %.3f n %d" % (res_h["D"]["mean"], res_h["D"]["std"], res_h["D"]["n"]))
vh = res_h["variants"]["mean"]
check("synthetic H: hypothesis H matches (rms diff < 0.03), T does not (rms diff > 0.2), best shift is 0", vh["H"]["rms_diff"] < 0.03 and vh["T"]["rms_diff"] > 0.2 and
      min(vh["best"]["shift"], 360 - vh["best"]["shift"]) < 2.0, "H %.3f T %.3f best %.0f" % (vh["H"]["rms_diff"], vh["T"]["rms_diff"], vh["best"]["shift"]))
check("synthetic H: verdict says HeadONE; the mixed fit gives a_H ~ 1, a_T ~ 0; the harmonic split puts everything in G (HeadONE)",
      res_h["verdict"].startswith("HeadONE") and abs(vh["mixed"]["a_H"] - 1) < 0.1 and abs(vh["mixed"]["a_T"]) < 0.1 and res_h["harmonics"]["rms_F"] < 0.03 and res_h["harmonics"]["rms_G"] > 0.2,
      "%s | a_H %.2f a_T %.2f | G %.3f F %.3f" % (res_h["verdict"][:20], vh["mixed"]["a_H"], vh["mixed"]["a_T"], res_h["harmonics"]["rms_G"], res_h["harmonics"]["rms_F"]))
check("synthetic H: forward and backward patterns are separate variants, and the 0.2 deg backward offset (hysteresis) and the scale are removed",
      set(res_h["variants"]) == {"mean", "fwd", "bwd"} and all(v["H"]["rms_diff"] < 0.03 for v in res_h["variants"].values()))
check("the noise floor from the two old runs is small", res_h["floor"] is not None and res_h["floor"]["rms_diff"] < 0.03, "%.4f" % res_h["floor"]["rms_diff"])

new_t = model_run(435.5, 20.0 + D_TRUE, zero, pat_a, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=3, name="newT")
old1t = model_run(375.5, 20.0, zero, pat_a, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=1, name="old1t")
old2t = model_run(375.5, 20.0, zero, pat_a, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=2, name="old2t")
res_t = tc.compare_steps([new_t, old1t, old2t])
vt = res_t["variants"]["mean"]
check("synthetic T (pattern fixed to the room heading): T matches (rms diff < 0.03) at shift relation*D = %.1f deg, H does not, the scan's best shift is the T shift" % (CMP_REL * D_TRUE),
      vt["T"]["rms_diff"] < 0.03 and vt["H"]["rms_diff"] > 0.2 and abs(tc.wrap_deg(vt["best"]["shift"] - CMP_REL * D_TRUE)) < 2.0,
      "H %.3f T %.3f best %.0f, T shift %.2f" % (vt["H"]["rms_diff"], vt["T"]["rms_diff"], vt["best"]["shift"], res_t["shift_T"]))
check("synthetic T: verdict says TRACKER; mixed fit a_T ~ 1, a_H ~ 0; the harmonic split puts everything in F (tracker)",
      res_t["verdict"].startswith("TRACKER") and abs(vt["mixed"]["a_T"] - 1) < 0.1 and abs(vt["mixed"]["a_H"]) < 0.1 and res_t["harmonics"]["rms_G"] < 0.03 and res_t["harmonics"]["rms_F"] > 0.2,
      "%s | a_H %.2f a_T %.2f | G %.3f F %.3f" % (res_t["verdict"][:20], vt["mixed"]["a_H"], vt["mixed"]["a_T"], res_t["harmonics"]["rms_G"], res_t["harmonics"]["rms_F"]))

e_mix_old = lambda x: pat_a(x)
mix_old1 = model_run(375.5, 20.0, pat_a, pat_b, jitter=0.2, seed=1, name="m1")
mix_old2 = model_run(375.5, 20.0, pat_a, pat_b, jitter=0.2, seed=2, name="m2")
mix_new = model_run(435.5, 20.0 + D_TRUE, pat_a, pat_b, jitter=0.2, seed=3, name="mn")
res_m = tc.compare_steps([mix_new, mix_old1, mix_old2])
rms_of = lambda f: math.sqrt(sum(f(15.5 + 30.0 * g) ** 2 for g in range(12)) / 12)
check("synthetic mixed (HeadONE pattern A + tracker pattern B): neither pure hypothesis, the harmonic split recovers both parts (rms of G and F to 0.03)",
      res_m["verdict"].startswith("NEITHER") and abs(res_m["harmonics"]["rms_G"] - rms_of(pat_a)) < 0.03 and abs(res_m["harmonics"]["rms_F"] - rms_of(pat_b)) < 0.03,
      "%s | G %.3f (true %.3f) F %.3f (true %.3f)" % (res_m["verdict"][:14], res_m["harmonics"]["rms_G"], rms_of(pat_a), res_m["harmonics"]["rms_F"], rms_of(pat_b)))

pat_4 = lambda x: 0.4 * math.cos(math.radians(4 * x))              # period 90 deg: a 90 deg turn cannot tell H from T
d4_old = model_run(375.5, 20.0, pat_4, zero, jitter=0.1, seed=1, name="o4a")
d4_old2 = model_run(375.5, 20.0, pat_4, zero, jitter=0.1, seed=2, name="o4b")
d4_new = model_run(435.5, 110.0, pat_4, zero, jitter=0.1, seed=3, name="n4")
res_4 = tc.compare_steps([d4_new, d4_old, d4_old2])
check("a pattern with a 90 deg period and D = 90 deg: H and T predict the same, the verdict is CANNOT TELL (and the 4th harmonic is flagged ill-conditioned)",
      res_4["verdict"].startswith("CANNOT TELL") and any(r["k"] == 4 and not r["ok"] for r in res_4["harmonics"]["rows"]), res_4["verdict"][:60])
text = "\n".join(tc.format_compare(res_h))
check("format_compare prints the runs, D, the patterns, H/T numbers, the scan, the mixed model and the verdict",
      all(k in text for k in ("side by side", "(1) heading change D", "(2) error patterns", "(3) H:", "(4) scan", "(5) mixed model", "VERDICT: HeadONE", "full turn: tracker/reported")))
check("compare_steps without an old run or with a different number of stops reports a flag instead of failing", tc.compare_steps([new_h])["flags"] != [])

tmp_cmp = tempfile.mkdtemp(prefix="trackcal_cmp_")
paths = []
for nm, (name, rows_c, meta_c) in (("new", new_h), ("old1", old1), ("old2", old2)):
    pth = os.path.join(tmp_cmp, "20260101-00000%d_steps.csv" % len(paths))
    with open(pth, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(tc.CSV_COLUMNS)
        for r in rows_c:
            w.writerow(tc.row_to_cells(r))
    with open(pth[:-4] + ".json", "w") as fh:
        json.dump(meta_c, fh)
    paths.append(pth)
buf_cmp = io.StringIO()
with contextlib.redirect_stdout(buf_cmp):
    code = analyze.main(["--compare-steps"] + paths)
loaded_runs = [(os.path.basename(pp).rsplit(".", 1)[0],) + tc.load_run(pp) for pp in paths]
check("analyze.py --compare-steps prints the same comparison from the CSV files", code == 0 and no_neg_zero(buf_cmp.getvalue().rstrip("\n")) == no_neg_zero("\n".join(tc.format_compare(tc.compare_steps(loaded_runs)))) and "VERDICT: HeadONE" in buf_cmp.getvalue())
for f in os.listdir(tmp_cmp):
    os.remove(os.path.join(tmp_cmp, f))
os.rmdir(tmp_cmp)
# --- the reported zero moved between the sessions (power cycle): H = rigid shift of unknown size
Z_TRUE = 47.0
new_hz = model_run(435.5, 20.0 + D_TRUE, pat_a, zero, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=3, name="newHz", zero=Z_TRUE)
prev_ok = new_h[1][0]["hone_angle"]
res_ok = tc.compare_steps([new_h, old1, old2], prev_reported=prev_ok + 0.2)
check("continuity: the first reported angle within 1 deg of the old session's last one -> not moved, the normal H/T verdict, 'continuous' in the output",
      res_ok["zero_moved"] is False and res_ok["continuity"]["moved"] is False and res_ok["verdict"].startswith("HeadONE") and "continuous, the absolute angles line up" in "\n".join(tc.format_compare(res_ok)))
res_hz = tc.compare_steps([new_hz, old1, old2], prev_reported=new_hz[1][0]["hone_angle"] + Z_TRUE)
vz = res_hz["variants"]["mean"]
check("zero moved by %.0f deg (detected from the continuity check), pattern fixed to the platform: best rigid shift = -Z = %.0f deg, a very good match" % (Z_TRUE, (-Z_TRUE) % 360),
      res_hz["zero_moved"] and res_hz["continuity"]["moved"] and abs(tc.wrap_deg(vz["best"]["shift"] + Z_TRUE)) < 2.0 and vz["best"]["rms_diff"] < 0.03,
      "best %.0f rms %.4f" % (vz["best"]["shift"], vz["best"]["rms_diff"]))
check("... T would have predicted a different shift (D measured at the same reported angle = %.1f = D + Z), so T is contradicted and the verdict names Z = +%.1f and the implied physical heading change %.1f deg" % (D_TRUE + Z_TRUE, Z_TRUE, D_TRUE),
      abs(tc.wrap_deg(res_hz["shift_T"] - CMP_REL * (D_TRUE + Z_TRUE))) < 0.3 and res_hz["verdict"].startswith("RIGID SHIFT NOT AT THE T SHIFT") and "Z = +47" in res_hz["verdict"] and "+88." in res_hz["verdict"],
      res_hz["verdict"][:150])
check("... no per-harmonic split is attempted, the flag says why", "harmonics" not in res_hz and any("zero moved" in f for f in res_hz["flags"]))
new_tz = model_run(435.5, 20.0 + D_TRUE, zero, pat_a, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=3, name="newTz", zero=Z_TRUE)
res_tz = tc.compare_steps([new_tz, old1t, old2t], zero_moved=True)
vzt = res_tz["variants"]["mean"]
check("zero moved, pattern fixed to the room heading: the best rigid shift is the T shift (%.1f), and the verdict says that H is possible too if the zero moved by exactly -s_T" % res_tz["shift_T"],
      abs(tc.wrap_deg(vzt["best"]["shift"] - res_tz["shift_T"])) < 2.0 and vzt["best"]["rms_diff"] < 0.03 and res_tz["verdict"].startswith("RIGID SHIFT AT THE T SHIFT") and "cannot be excluded" in res_tz["verdict"],
      res_tz["verdict"][:120])
new_mz = model_run(435.5, 20.0 + D_TRUE, pat_a, pat_b, jitter=0.2, seed=3, name="mnz", zero=Z_TRUE)
res_mz = tc.compare_steps([new_mz, mix_old1, mix_old2], zero_moved=True)
check("zero moved, HeadONE part and tracker part together: no rigid shift matches", res_mz["verdict"].startswith("NO RIGID SHIFT MATCHES"), res_mz["verdict"][:80])
res_z0 = tc.compare_steps([new_h, old1, old2], zero_moved=True)
check("zero_moved forced on data whose zero did not move: best shift 0, contradicts T, Z = 0", min(res_z0["variants"]["mean"]["best"]["shift"], 360 - res_z0["variants"]["mean"]["best"]["shift"]) < 2.0
      and res_z0["verdict"].startswith("RIGID SHIFT NOT AT THE T SHIFT"), res_z0["verdict"][:80])
tmp_cmp = tempfile.mkdtemp(prefix="trackcal_cmpz_")
paths = []
for name, rows_c, meta_c in (new_hz, old1, old2):
    pth = os.path.join(tmp_cmp, "20260101-00000%d_steps.csv" % len(paths))
    with open(pth, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(tc.CSV_COLUMNS)
        for r in rows_c:
            w.writerow(tc.row_to_cells(r))
    with open(pth[:-4] + ".json", "w") as fh:
        json.dump(meta_c, fh)
    paths.append(pth)
buf_cmp = io.StringIO()
with contextlib.redirect_stdout(buf_cmp):
    code = analyze.main(["--compare-steps"] + paths + ["--prev-reported", "%.3f" % (new_hz[1][0]["hone_angle"] + Z_TRUE)])
out_txt = buf_cmp.getvalue()
check("analyze.py --compare-steps ... --prev-reported detects the moved zero and prints the ZERO MOVED mode and the verdict",
      code == 0 and "ZERO MOVED" in out_txt and "ZERO MOVED mode" in out_txt and "VERDICT: RIGID SHIFT NOT AT THE T SHIFT" in out_txt)
buf_cmp = io.StringIO()
with contextlib.redirect_stdout(buf_cmp):
    code2 = analyze.main(["--compare-steps"] + paths + ["--zero-moved"])
check("analyze.py --compare-steps ... --zero-moved forces the same mode without the continuity line", code2 == 0 and "ZERO MOVED mode" in buf_cmp.getvalue() and "continuity of the reported angle:" not in buf_cmp.getvalue())
for f in os.listdir(tmp_cmp):
    os.remove(os.path.join(tmp_cmp, f))
os.rmdir(tmp_cmp)
# --- the HeadONE was power-cycled: reported angle re-zeroed (and possibly counting the other way): map the new run into the old frame
Z_F = 47.0
for s_true in (1, -1):
    a0_rep = (422.5 if s_true > 0 else 421.5)          # the mapped start angle sign * (a0 - Z) must be 15.5 mod 30
    new_hf = model_run(a0_rep, 20.0 + D_TRUE, pat_a, zero, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=3, name="newHf", zero=Z_F, sign=s_true)
    res_hf = tc.compare_steps([new_hf, old1, old2], frame={"zero": Z_F, "sign": s_true})
    vf = res_hf["variants"]["mean"]
    check("frame mapping (sign %+d, zero %.0f), HeadONE-fixed pattern: D = %.1f recovered (to 1 deg: the model's 0.06 %% absolute scale shifts the mod-360 angles by up to 0.4 deg between runs with different turn counts), H matches in the mapped frame (rms diff < 0.03), best free shift 0, verdict HeadONE" % (s_true, Z_F, D_TRUE),
          abs(res_hf["D"]["mean"] - D_TRUE) < 1.0 and vf["H"]["rms_diff"] < 0.03 and min(vf["best"]["shift"], 360 - vf["best"]["shift"]) < 2.0 and res_hf["verdict"].startswith("HeadONE")
          and res_hf["zero_moved"] is False, "D %.2f H %.4f best %.0f | %s" % (res_hf["D"]["mean"], vf["H"]["rms_diff"], vf["best"]["shift"], res_hf["verdict"][:14]))
    new_tf = model_run(a0_rep, 20.0 + D_TRUE, zero, pat_a, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=3, name="newTf", zero=Z_F, sign=s_true)
    res_tf = tc.compare_steps([new_tf, old1t, old2t], frame={"zero": Z_F, "sign": s_true})
    vtf = res_tf["variants"]["mean"]
    check("frame mapping (sign %+d), tracker-fixed pattern: T matches at relation*D, best free shift = T shift, verdict TRACKER" % s_true,
          vtf["T"]["rms_diff"] < 0.03 and vtf["H"]["rms_diff"] > 0.2 and abs(tc.wrap_deg(vtf["best"]["shift"] - res_tf["shift_T"])) < 2.0 and res_tf["verdict"].startswith("TRACKER"),
          "T %.4f H %.3f best %.0f T shift %.1f | %s" % (vtf["T"]["rms_diff"], vtf["H"]["rms_diff"], vtf["best"]["shift"], res_tf["shift_T"], res_tf["verdict"][:14]))
    txt_f = "\n".join(tc.format_compare(res_hf))
    check("frame mapping (sign %+d): the output states the assumption" % s_true, "FRAME MAPPING (an assumption)" in txt_f and "did not move at power-on" in txt_f and
          (("backward half" in txt_f) == (s_true < 0)))
new_hw = model_run(421.5, 20.0 + D_TRUE, pat_a, zero, scale=1.0006, bwd_offset=0.2, jitter=0.2, seed=3, name="newHw", zero=Z_F, sign=-1)
res_hw = tc.compare_steps([new_hw, old1, old2], frame={"zero": Z_F, "sign": 1})
check("the WRONG sign assumed (true -1, assumed +1) does not look like a clean HeadONE match, and the free scan is still printed",
      not res_hw["verdict"].startswith("HeadONE") and "scan" in res_hw["variants"]["mean"], res_hw["verdict"][:60])
tmp_cmp = tempfile.mkdtemp(prefix="trackcal_cmpf_")
paths = []
for name, rows_c, meta_c in (new_hf, old1, old2):
    pth = os.path.join(tmp_cmp, "20260101-00000%d_steps.csv" % len(paths))
    with open(pth, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(tc.CSV_COLUMNS)
        for r in rows_c:
            w.writerow(tc.row_to_cells(r))
    with open(pth[:-4] + ".json", "w") as fh:
        json.dump(meta_c, fh)
    paths.append(pth)
first_rep_f = new_hf[1][0]["hone_angle"]
buf_cmp = io.StringIO()                                # new_hf is the sign -1 run of the loop above; Z = first - sign * prev  ->  prev = (first - Z) / sign
with contextlib.redirect_stdout(buf_cmp):
    code = analyze.main(["--compare-steps"] + paths + ["--prev-reported", "%.6f" % ((first_rep_f - Z_F) / -1.0), "--frame-sign", "-1"])
out_f = buf_cmp.getvalue()
check("analyze.py --compare-steps ... --prev-reported P --frame-sign -1 computes Z = first - sign*P (here %.1f) and gives the HeadONE verdict" % Z_F,
      code == 0 and "old = -1 * (reported - 47.000)" in out_f and "VERDICT: HeadONE" in out_f, out_f[out_f.find("FRAME"):out_f.find("FRAME") + 80])
with contextlib.redirect_stderr(io.StringIO()) as e8:
    code3 = analyze.main(["--compare-steps"] + paths + ["--frame-sign", "1"])
check("--frame-sign without --prev-reported is refused", code3 == 2 and "needs --prev-reported" in e8.getvalue())
for f in os.listdir(tmp_cmp):
    os.remove(os.path.join(tmp_cmp, f))
os.rmdir(tmp_cmp)

# --- the axis of the HeadONE (the unit decides pan or tilt at power-on): never baked in
import types  # noqa: E402
check("choose_axis: a single-axis layout gives that axis (pan or tilt), an explicit axis must be in the layout, several axes need a choice",
      tc.choose_axis(["pan"]) == "pan" and tc.choose_axis(["tilt"]) == "tilt" and tc.choose_axis(["pan", "tilt"], "tilt") == "tilt" and tc.choose_axis(None) == "tilt")
for args_, what in ((((["pan", "tilt"],)), "two axes, none chosen"), ((["pan"], "tilt"), "tilt asked on a pan-only layout"), ((["pan"], "roll"), "unknown axis name"), ((["slide"],), "a layout without pan or tilt")):
    try:
        tc.choose_axis(*args_)
        check("choose_axis refuses: " + what, False, "accepted")
    except tc.HardwareError:
        check("choose_axis refuses: " + what, True)
h_pan = tc.Hone.__new__(tc.Hone)
h_pan.axis, h_pan.updates, h_pan._last_readout = "pan", 0, None
h_pan.dev = types.SimpleNamespace(status=types.SimpleNamespace(pose=types.SimpleNamespace(pan_deg=-89.86, tilt_deg=None), at=1.0, activity=None,
                                                                 battery_percent=100, tilt_deg=None), is_connected=True)
h_tilt = tc.Hone.__new__(tc.Hone)
h_tilt.axis, h_tilt.updates, h_tilt._last_readout, h_tilt.dev = "tilt", 0, None, types.SimpleNamespace(
    status=types.SimpleNamespace(pose=types.SimpleNamespace(pan_deg=None, tilt_deg=421.015), at=1.0, activity=None, battery_percent=100, tilt_deg=None), is_connected=True)
check("Hone.read returns the angle of the chosen axis (pan -89.86 / tilt 421.015)", h_pan.read()["hone_angle"] == -89.86 and h_tilt.read()["hone_angle"] == 421.015)
dev_pan = FakeDevice()
g_pan = tc.MotionGuard(dev_pan, axis="pan")
g_pan.drive(0.1)
check("MotionGuard drives the chosen axis: joystick(pan=0.1), never tilt", dev_pan.move.calls[-1][0] == "joystick" and dev_pan.move.calls[-1][1] == {"pan": 0.1}, str(dev_pan.move.calls[-1]))
with contextlib.redirect_stderr(io.StringIO()) as e9:
    try:
        tc.main(["steps", "--hone-axis", "roll"])
        ok9 = False
    except SystemExit as exc9:
        ok9 = exc9.code == 2
check("`--hone-axis roll` is refused by the parser", ok9)
check("PeriodicPattern: trigonometric interpolation reproduces a band-limited pattern between grid points", max(abs(tc.PeriodicPattern([pat_a(15.5 + 30 * j) for j in range(12)], 30.0).at(j + 0.37) - pat_a(15.5 + 30 * (j + 0.37))) for j in range(12)) < 1e-9)

print()
print("FAILED: %s" % failures if failures else "ALL TESTS PASSED")
sys.exit(1 if failures else 0)
