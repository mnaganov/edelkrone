"""trackcal - measure the rotation precision of an edelkrone HeadONE turntable with a VIVE tracker.

The tracker (read through OpenVR as a Background application, so SteamVR is never started by this
tool) is mounted on the rotating part. Its rotation relative to a reference orientation, expressed in
the room frame, gives the angle the platform really turned, whatever the mounting of the tracker:

    R_rel(t) = R(t) * R_ref^T            (rotation of the tracker in the room frame since the reference)

The signed angle is the twist of R_rel about an axis (room vertical +y until an axis has been
measured), unwrapped so it is continuous across +-180 degrees. The swing (how far the axis itself
moves, "wobble") and the total rotation angle are logged as well. Nothing here assumes a direction,
a sign or a mounting.

Subcommands
    check      10 s with nothing moving: tracker and HeadONE noise, update rates (no motion at all)
    direction  MOVES the unit: joystick +speed then -speed for a few seconds (default 0.1, 3 s, caps 0.2 / 30 s),
               measures the sign between joystick, HeadONE reported angle and tracker angle
    steps      MOVES the unit: closed loop on the reported angle through a full turn in steps (default 30 deg) and
               back, speed <= 0.1, standstill averages at every stop: scale, non-linearity, hysteresis, full-turn check
    repeat     MOVES the unit: stores pose A (here) and B (A + 45 deg), arrives 10 times by firmware stored-pose moves and 10
               times by the goto loop, standstill averages at every arrival; clears the slots it stored at the end
    speeds     MOVES the unit: joystick 0.05, 0.10, 0.15, 0.20 (caps 0.2 / 30 s), each 5 s forward then 5 s back, standstill between:
               steady rate, start latency, ramp, stop latency, coast, linearity and forward/back asymmetry of the open loop

Each run writes runs/<timestamp>_<command>.csv (raw rows: tracker pose matrix, flags, HeadONE fields)
and a .json file next to it with the settings, from which `analyze.py` recomputes every number.

Run with the project's virtual environment (it has the edelkrone SDK and openvr):
    .venv\\Scripts\\python.exe trackcal.py check
"""
from __future__ import annotations

import argparse
import cmath
import csv
import datetime as dt
import json
import math
import os
import statistics
import sys
import time

DEFAULT_MAC = "F8:B3:B7:A9:57:94"          # from goto.py / rotate.py
DEFAULT_SERIAL = "LHR-3642A33E"
MAX_SPEED = 0.2                            # hard cap for joystick speed in any motion segment
MAX_SEGMENT_SECONDS = 30.0                 # hard cap for one motion segment
TRACKING_RUNNING_OK = 200                  # openvr.TrackingResult_Running_OK
TICK_SECONDS = 0.01                        # ~100 Hz sampling
UP = (0.0, 1.0, 0.0)                       # room vertical in the OpenVR tracking space (+y is up)
RUNS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs")

CSV_COLUMNS = (
    ["t", "wall", "trk_valid", "trk_conn", "trk_result", "trk_new"]
    + [f"m{r}{c}" for r in range(3) for c in range(4)]
    + ["av_x", "av_y", "av_z"]
    + ["hone_angle", "hone_updates", "hone_at", "hone_activity", "hone_moving", "hone_battery",
       "hone_incline", "hone_connected"]
    + ["phase", "cmd"]            # phase label of the run and the joystick speed commanded at that moment
)


# ============================================================================== math (pure)
def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def vnorm(a):
    return math.sqrt(vdot(a, a))


def vunit(a):
    n = vnorm(a)
    return (a[0] / n, a[1] / n, a[2] / n)


def mat_from_rows12(m12):
    """3x3 rotation (rows) from the first three columns of the 3x4 OpenVR pose, given row by row (12 values)."""
    return ((m12[0], m12[1], m12[2]), (m12[4], m12[5], m12[6]), (m12[8], m12[9], m12[10]))


def quat_normalize(q):
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def quat_from_matrix(r):
    """Unit quaternion (w, x, y, z) of a rotation matrix given as rows."""
    t = r[0][0] + r[1][1] + r[2][2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = (0.25 * s, (r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s)
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        q = ((r[2][1] - r[1][2]) / s, 0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s)
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        q = ((r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s)
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        q = ((r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s)
    return quat_normalize(q)


def quat_mul(a, b):
    return (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])


def quat_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_rotate(q, v):
    """Rotate vector v by unit quaternion q."""
    u = (q[1], q[2], q[3])
    t = vcross(u, v)
    t = (2 * t[0], 2 * t[1], 2 * t[2])
    c = vcross(u, t)
    return (v[0] + q[0] * t[0] + c[0], v[1] + q[0] * t[1] + c[1], v[2] + q[0] * t[2] + c[2])


def quat_axis_angle(axis, angle_rad):
    s = math.sin(angle_rad / 2.0)
    n = vunit(axis)
    return (math.cos(angle_rad / 2.0), n[0] * s, n[1] * s, n[2] * s)


def quat_mean(quats):
    """Normalised mean of unit quaternions (signs aligned to the first); fine for a tight cluster."""
    ref = quats[0]
    acc = [0.0, 0.0, 0.0, 0.0]
    for q in quats:
        sign = 1.0 if sum(a * b for a, b in zip(q, ref)) >= 0.0 else -1.0
        for i in range(4):
            acc[i] += sign * q[i]
    return quat_normalize(tuple(acc))


def wrap_deg(a):
    """Wrap an angle to (-180, 180]."""
    a = math.fmod(a, 360.0)
    if a > 180.0:
        a -= 360.0
    elif a <= -180.0:
        a += 360.0
    return a


def twist_deg(q, axis):
    """Signed rotation of q about the unit `axis` (twist part of the swing-twist split), in (-180, 180]."""
    p = q[1] * axis[0] + q[2] * axis[1] + q[3] * axis[2]
    return wrap_deg(math.degrees(2.0 * math.atan2(p, q[0])))


def swing_vector_deg(q, axis):
    """Axis-angle vector (degrees, room frame) of the minimal rotation that takes `axis` to q*axis.

    Its length is the wobble: how far the rotation axis itself has moved. For axis = +y the
    components are the tilt about room x and room z (the y component is 0)."""
    m = quat_rotate(q, axis)
    s = vcross(axis, m)
    sl = vnorm(s)
    ang = math.degrees(math.atan2(sl, vdot(axis, m)))
    if sl < 1e-15:
        return (0.0, 0.0, 0.0)
    k = ang / sl
    return (s[0] * k, s[1] * k, s[2] * k)


def total_rotation_deg(q):
    """Total rotation angle of q in [0, 180] degrees."""
    return math.degrees(2.0 * math.atan2(math.sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), abs(q[0])))


def fit_axis(rel_quats, up=UP):
    """Estimate the fixed rotation axis of a series of relative rotations.

    Dominant eigenvector of sum(v v^T) over the vector parts v = sin(theta/2) n; it does not depend
    on the sign of the quaternions or of the angle. The returned axis points upward (n . up >= 0) and
    `sharpness` (largest eigenvalue / trace, 1 = a perfect fixed axis) tells how well one axis fits.
    Returns (axis, sharpness) or (None, 0.0) if there is no rotation at all."""
    c = [[0.0] * 3 for _ in range(3)]
    for q in rel_quats:
        v = (q[1], q[2], q[3])
        for i in range(3):
            for j in range(3):
                c[i][j] += v[i] * v[j]
    trace = c[0][0] + c[1][1] + c[2][2]
    if trace <= 1e-18:
        return None, 0.0
    x = (1.0, 0.7, 0.3)
    for _ in range(200):
        y = (c[0][0] * x[0] + c[0][1] * x[1] + c[0][2] * x[2],
             c[1][0] * x[0] + c[1][1] * x[1] + c[1][2] * x[2],
             c[2][0] * x[0] + c[2][1] * x[1] + c[2][2] * x[2])
        n = vnorm(y)
        if n == 0.0:
            return None, 0.0
        x = (y[0] / n, y[1] / n, y[2] / n)
    lam = vdot(x, (c[0][0] * x[0] + c[0][1] * x[1] + c[0][2] * x[2],
                   c[1][0] * x[0] + c[1][1] * x[1] + c[1][2] * x[2],
                   c[2][0] * x[0] + c[2][1] * x[1] + c[2][2] * x[2]))
    if vdot(x, up) < 0.0:
        x = (-x[0], -x[1], -x[2])
    return x, lam / trace


def axis_tilt_deg(axis, up=UP):
    """Angle between an axis and room vertical, 0..90 degrees (the sign of the axis does not matter)."""
    return math.degrees(math.atan2(vnorm(vcross(axis, up)), abs(vdot(axis, up))))


# ------------------------------------------------------------------------------ series from rows
def row_ok(row):
    return bool(row["trk_valid"]) and bool(row["trk_conn"]) and int(row["trk_result"]) == TRACKING_RUNNING_OK


def reference_quat(rows, ref_seconds):
    """Reference orientation: mean orientation of the OK rows in the first `ref_seconds` after the first OK row."""
    ok = [r for r in rows if row_ok(r)]
    if not ok:
        return None
    t0 = ok[0]["t"]
    quats = [quat_from_matrix(mat_from_rows12(r["m"])) for r in ok if r["t"] - t0 <= ref_seconds]
    return quat_mean(quats)


def analyse_rows(rows, ref_seconds=0.5, axis=UP, ref=None):
    """Per-row angle series. Returns a list parallel to `rows` of dicts (None for rows that are not OK):
    angle (unwrapped twist about `axis`, degrees), swing (x, y, z degrees), wobble (deg), total (deg),
    q_rel (relative rotation quaternion)."""
    axis = vunit(axis)
    if ref is None:
        ref = reference_quat(rows, ref_seconds)
    out = []
    last_wrapped = None
    unwrapped = 0.0
    for row in rows:
        if ref is None or not row_ok(row):
            out.append(None)
            continue
        q = quat_from_matrix(mat_from_rows12(row["m"]))
        rel = quat_mul(q, quat_conj(ref))
        wrapped = twist_deg(rel, axis)
        if last_wrapped is None:
            unwrapped = wrapped
        else:
            unwrapped += wrap_deg(wrapped - last_wrapped)
        last_wrapped = wrapped
        sw = swing_vector_deg(rel, axis)
        out.append({"angle": unwrapped, "swing": sw, "wobble": vnorm(sw),
                    "total": total_rotation_deg(rel), "q_rel": rel})
    return out


def stats(values):
    """mean, std (sample), peak-to-peak, min, max of a list; None entries if too short."""
    n = len(values)
    if n == 0:
        return {"n": 0, "mean": None, "std": None, "p2p": None, "min": None, "max": None}
    return {"n": n, "mean": statistics.fmean(values), "std": statistics.stdev(values) if n > 1 else 0.0,
            "p2p": max(values) - min(values), "min": min(values), "max": max(values)}


def block_means(times, values, block=1.0):
    """Means of `values` over consecutive blocks of `block` seconds (blocks with at least 2 samples)."""
    if not times:
        return []
    t0 = times[0]
    bins = {}
    for t, v in zip(times, values):
        bins.setdefault(int((t - t0) // block), []).append(v)
    return [statistics.fmean(vs) for _, vs in sorted(bins.items()) if len(vs) >= 2]


def hone_axis_of(meta):
    """The HeadONE axis ("pan" or "tilt") a run read its angle from: meta['hone_axis'] (runs since the axis selection), else the
    single axis in meta['hone_info']['axes'], else the layout name (`tilt_only`, `pan_only`) of the older logs, else None."""
    meta = meta or {}
    if meta.get("hone_axis") in ("pan", "tilt"):
        return meta["hone_axis"]
    info = meta.get("hone_info") or {}
    axes = [str(a).lower() for a in (info.get("axes") or [])]
    if len(axes) == 1 and axes[0] in ("pan", "tilt"):
        return axes[0]
    layout = str(info.get("layout") or "").lower()
    for name in ("pan", "tilt"):
        if layout == f"{name}_only":
            return name
    return None


def summarize_check(rows, meta=None):
    """Numbers of a no-motion run (the `check` output). Returns a dict; `format_check` prints it."""
    meta = meta or {}
    ref_seconds = meta.get("ref_seconds", 0.5)
    axis = tuple(meta.get("axis", UP))
    res = {"rows": len(rows), "hone_axis": hone_axis_of(meta)}
    if not rows:
        return res
    duration = rows[-1]["t"] - rows[0]["t"]
    res["duration_s"] = duration
    res["poll_rate_hz"] = (len(rows) - 1) / duration if duration > 0 else None
    new = [r for r in rows if r["trk_new"]]
    res["pose_rate_hz"] = (len(new) - 1) / duration if duration > 0 and new else None
    res["not_ok"] = sum(1 for r in rows if not row_ok(r))
    res["not_valid"] = sum(1 for r in rows if not r["trk_valid"])
    res["not_connected"] = sum(1 for r in rows if not r["trk_conn"])
    res["result_not_running_ok"] = sum(1 for r in rows if int(r["trk_result"]) != TRACKING_RUNNING_OK)
    series = analyse_rows(rows, ref_seconds, axis)
    sel = [(r, s) for r, s in zip(rows, series) if s is not None and r["trk_new"]]
    times = [r["t"] for r, _ in sel]
    ang = [s["angle"] for _, s in sel]
    res["angle_samples"] = len(sel)
    res["angle"] = stats(ang)
    means = block_means(times, ang, 1.0)
    res["angle_1s_means"] = stats(means) if means else None
    res["swing_x"] = stats([s["swing"][0] for _, s in sel])
    res["swing_z"] = stats([s["swing"][2] for _, s in sel])
    res["wobble"] = stats([s["wobble"] for _, s in sel])
    # HeadONE
    hv = [r for r in rows if r["hone_angle"] is not None]
    if hv:
        angles = [r["hone_angle"] for r in hv]
        res["hone_angle"] = stats(angles)
        res["hone_distinct_values"] = len(set(angles))
        diffs = sorted({abs(b - a) for a, b in zip(angles, angles[1:]) if b != a})
        res["hone_smallest_step"] = diffs[0] if diffs else None
        counters = [r["hone_updates"] for r in hv if r["hone_updates"] is not None]
        if counters and duration > 0:
            res["hone_position_updates"] = counters[-1] - counters[0]
            res["hone_update_rate_hz"] = (counters[-1] - counters[0]) / (hv[-1]["t"] - hv[0]["t"])
        res["hone_activities"] = sorted({r["hone_activity"] for r in hv if r["hone_activity"]})
        res["hone_moving_rows"] = sum(1 for r in hv if r["hone_moving"])
        batt = [r["hone_battery"] for r in hv if r["hone_battery"] is not None]
        res["hone_battery_first"] = batt[0] if batt else None
        res["hone_battery_last"] = batt[-1] if batt else None
        inc = [r["hone_incline"] for r in hv if r["hone_incline"] is not None]
        res["hone_incline"] = stats(inc) if inc else None
        res["hone_disconnected_rows"] = sum(1 for r in hv if r["hone_connected"] is not None and not r["hone_connected"])
    return res


def _fmt(v, nd=4):
    return "n/a" if v is None else f"{v:.{nd}f}"


def format_check(res):
    lines = []
    if res.get("rows", 0) == 0:
        return ["no rows"]
    lines.append(f"duration            {res['duration_s']:.2f} s, {res['rows']} rows")
    lines.append(f"tracker poll rate   {_fmt(res['poll_rate_hz'], 1)} Hz;  distinct poses {_fmt(res['pose_rate_hz'], 1)} per s")
    lines.append(f"non-OK samples      {res['not_ok']}  (pose invalid {res['not_valid']}, not connected {res['not_connected']}, "
                 f"tracking result != Running_OK {res['result_not_running_ok']})")
    a = res["angle"]
    lines.append(f"angle about vertical (tracker, {res['angle_samples']} distinct poses): "
                 f"std {_fmt(a['std'], 4)} deg, peak-to-peak {_fmt(a['p2p'], 4)} deg, mean {_fmt(a['mean'], 4)} deg")
    m = res["angle_1s_means"]
    lines.append("1-s average stability: " + ("n/a" if m is None else
                 f"std of the 1-s means {_fmt(m['std'], 4)} deg, range {_fmt(m['p2p'], 4)} deg over {m['n']} blocks"))
    lines.append(f"off-axis (wobble)   tilt about room x: std {_fmt(res['swing_x']['std'], 4)} deg, p2p {_fmt(res['swing_x']['p2p'], 4)} deg;  "
                 f"about room z: std {_fmt(res['swing_z']['std'], 4)} deg, p2p {_fmt(res['swing_z']['p2p'], 4)} deg;  "
                 f"magnitude mean {_fmt(res['wobble']['mean'], 4)} deg, max {_fmt(res['wobble']['max'], 4)} deg")
    if "hone_angle" in res:
        h = res["hone_angle"]
        ax = res.get("hone_axis")
        label = f"pose.{ax}_deg" if ax else "pose angle of the unit's axis, axis not recorded in the log"
        lines.append(f"HeadONE reported angle ({label}): mean {_fmt(h['mean'], 3)} deg, std {_fmt(h['std'], 4)} deg, "
                     f"p2p {_fmt(h['p2p'], 4)} deg, {res['hone_distinct_values']} distinct value(s), smallest step "
                     f"{_fmt(res.get('hone_smallest_step'), 4)} deg")
        if "hone_update_rate_hz" in res:
            lines.append(f"HeadONE position updates: {res['hone_position_updates']} in the run = "
                         f"{_fmt(res['hone_update_rate_hz'], 2)} per s")
        lines.append(f"HeadONE activity    {', '.join(res['hone_activities']) or 'n/a'};  rows reporting moving: {res['hone_moving_rows']};  "
                     f"disconnected rows: {res['hone_disconnected_rows']}")
        lines.append(f"HeadONE battery     {_fmt(res['hone_battery_first'], 0)} % -> {_fmt(res['hone_battery_last'], 0)} %")
        if res.get("hone_incline"):
            lines.append(f"HeadONE inclination (status.tilt_deg, from level): mean {_fmt(res['hone_incline']['mean'], 2)} deg, "
                         f"std {_fmt(res['hone_incline']['std'], 3)} deg")
    else:
        lines.append("HeadONE             not read in this run")
    return lines


# ------------------------------------------------------------------------------ direction test
def _sgn(x):
    return 1 if x > 0 else (-1 if x < 0 else 0)


def _mean(values):
    return statistics.fmean(values) if values else None


def summarize_direction(rows, meta=None):
    """Numbers of a `direction` run: standstill, move 1 (+speed), standstill, move 2 (-speed), standstill.

    Phases come from the `phase` column of the rows ('pre', 'move1', 'settle1', 'move2', 'settle2';
    'abort' after an aborted run). Standstill values are averages over the last `avg_seconds` of the
    standstill phase before/after a move. All angles are degrees; the tracker angle is the unwrapped
    twist about `axis` (room vertical +y by default, positive = counter-clockwise seen from above)."""
    meta = meta or {}
    axis = tuple(meta.get("axis", UP))
    ref_seconds = meta.get("ref_seconds", 0.5)
    avg_s = meta.get("avg_seconds", 1.5)
    series = analyse_rows(rows, ref_seconds, axis)
    by = {}
    order = []
    for r, s in zip(rows, series):
        ph = r.get("phase")
        if ph not in by:
            by[ph] = []
            order.append(ph)
        by[ph].append((r, s))
    res = {"rows": len(rows), "phases": order, "axis": axis, "avg_seconds": avg_s, "flags": []}

    def stand(ph):
        entries = by.get(ph)
        if not entries:
            return None
        t_end = entries[-1][0]["t"]
        win = [(r, s) for r, s in entries if r["t"] >= t_end - avg_s]
        tr = [s["angle"] for r, s in win if s is not None]
        hv = [r["hone_angle"] for r, s in win if r["hone_angle"] is not None]
        if not tr:
            return None
        return {"tracker": _mean(tr), "hone": _mean(hv), "n": len(tr), "tracker_std": stats(tr)["std"],
                "hone_std": stats(hv)["std"] if hv else None}

    res["standstill"] = {ph: stand(ph) for ph in ("pre", "settle1", "settle2", "abort") if ph in by}
    res["standstill"] = {k: v for k, v in res["standstill"].items() if v is not None}

    # non-OK samples per phase
    res["not_ok_by_phase"] = {ph: sum(1 for r, _ in by[ph] if not row_ok(r)) for ph in order}
    res["not_ok_in_motion"] = sum(res["not_ok_by_phase"].get(ph, 0) for ph in ("move1", "move2"))

    moves = {}
    for mv, before, after in (("move1", "pre", "settle1"), ("move2", "settle1", "settle2")):
        entries = by.get(mv)
        b = res["standstill"].get(before)
        a = res["standstill"].get(after)
        if not entries or b is None or a is None:
            continue
        t_start = entries[0][0]["t"]
        t_stop = by[after][0][0]["t"]                       # first row after the move = the moment of the stop command
        speed = entries[0][0].get("cmd")
        ok_entries = [(r, s) for r, s in entries if s is not None]
        last_r, last_s = ok_entries[-1] if ok_entries else (entries[-1][0], None)
        d_tr = a["tracker"] - b["tracker"]
        d_h = None if a["hone"] is None or b["hone"] is None else a["hone"] - b["hone"]
        mv_res = {"speed": speed, "t_start": t_start, "t_stop": t_stop, "duration": t_stop - t_start,
                  "d_tracker": d_tr, "d_hone": d_h,
                  "diff": (d_tr - _sgn(d_tr * d_h) * d_h) if (d_h is not None and d_tr * d_h != 0) else None,
                  "ratio": None if not d_h else d_tr / d_h,
                  "mean_rate_dps": None if last_s is None else (last_s["angle"] - b["tracker"]) / (t_stop - t_start),
                  "angle_at_stop": None if last_s is None else last_s["angle"],
                  "rows": len(entries), "rate_hz": (len(entries) - 1) / (entries[-1][0]["t"] - t_start) if len(entries) > 1 else None}
        mv_res["coast_tracker"] = None if last_s is None else a["tracker"] - last_s["angle"]
        mv_res["coast_hone"] = None if a["hone"] is None or last_r["hone_angle"] is None else a["hone"] - last_r["hone_angle"]
        # time after the stop until the tracker angle stays within 0.05 deg of its standstill value
        band = 0.05
        outside = [r["t"] for r, s in by[after] if s is not None and abs(s["angle"] - a["tracker"]) > band]
        mv_res["settle_time"] = (max(outside) - t_stop) if outside else 0.0
        counters = [r["hone_updates"] for r, _ in entries if r["hone_updates"] is not None]
        mv_res["hone_updates_in_move"] = (counters[-1] - counters[0]) if counters else None
        # time from the start of the move (first joystick request) until the tracker angle has left its standstill value by 0.05 deg
        moved = [r["t"] for r, s in entries if s is not None and abs(s["angle"] - b["tracker"]) > band]
        mv_res["start_latency"] = (moved[0] - t_start) if moved else None
        moves[mv] = mv_res
    res["moves"] = moves
    calls = (meta.get("events") or {}).get("calls") or []
    drive = [c["t1"] - c["t0"] for c in calls if c["kind"] == "drive"]
    stops = [(c["t0"], c["t1"] - c["t0"]) for c in calls if c["kind"] == "stop"]
    res["calls"] = {"drive_n": len(drive), "drive_median": statistics.median(drive) if drive else None,
                    "drive_max": max(drive) if drive else None, "stops": stops}

    # direction signs for POSITIVE joystick speed
    tr_votes = [mv["d_tracker"] * _sgn(mv["speed"]) for mv in moves.values() if mv["speed"]]
    ho_votes = [mv["d_hone"] * _sgn(mv["speed"]) for mv in moves.values() if mv["speed"] and mv["d_hone"] is not None]
    res["tracker_dir_positive_speed"] = _sgn(sum(tr_votes)) if tr_votes else None
    res["hone_dir_positive_speed"] = _sgn(sum(ho_votes)) if ho_votes else None
    if res["tracker_dir_positive_speed"] and res["hone_dir_positive_speed"]:
        res["relation"] = res["tracker_dir_positive_speed"] * res["hone_dir_positive_speed"]
    else:
        res["relation"] = None
    for name, mv in moves.items():
        if mv["speed"] and mv["d_hone"] is not None and mv["d_tracker"] * mv["d_hone"] != 0:
            mv["relation"] = _sgn(mv["d_tracker"] * mv["d_hone"])
    if len({mv.get("relation") for mv in moves.values() if mv.get("relation")}) > 1:
        res["flags"].append("INCONSISTENT: the sign between the HeadONE's reported angle and the tracker angle differs between the moves")
    if len({_sgn(mv["d_tracker"]) * _sgn(mv["speed"]) for mv in moves.values() if mv["speed"] and mv["d_tracker"]}) > 1:
        res["flags"].append("INCONSISTENT: the tracker angle direction for positive speed differs between the moves")
    for name, mv in moves.items():
        if abs(mv["d_tracker"]) < 0.3 and (mv["d_hone"] is None or abs(mv["d_hone"]) < 0.3):
            res["flags"].append(f"NO MOTION in {name}: tracker {mv['d_tracker']:.3f} deg, HeadONE {mv['d_hone']} deg")
    if res["not_ok_in_motion"]:
        res["flags"].append(f"{res['not_ok_in_motion']} non-OK tracker sample(s) during the moves")

    # return error after the round trip
    s0, s2 = res["standstill"].get("pre"), res["standstill"].get("settle2")
    if s0 and s2:
        res["return_tracker"] = s2["tracker"] - s0["tracker"]
        res["return_hone"] = None if s0["hone"] is None or s2["hone"] is None else s2["hone"] - s0["hone"]

    # rotation axis over the motion rows, and wobble
    moving = [s for ph in order if ph in ("move1", "settle1", "move2", "settle2", "abort") for r, s in by[ph] if s is not None]
    axis_fit, sharp = fit_axis([s["q_rel"] for s in moving]) if moving else (None, 0.0)
    res["axis_fit"] = axis_fit
    res["axis_sharpness"] = sharp
    res["axis_tilt_deg"] = None if axis_fit is None else axis_tilt_deg(axis_fit)
    mv_s = [s for ph in ("move1", "move2") for r, s in by.get(ph, []) if s is not None]
    pre_s = [s for r, s in by.get("pre", []) if s is not None]
    res["wobble_move"] = stats([s["wobble"] for s in mv_s]) if mv_s else None
    res["wobble_pre"] = stats([s["wobble"] for s in pre_s]) if pre_s else None
    res["swing_x_move"] = stats([s["swing"][0] for s in mv_s]) if mv_s else None
    res["swing_z_move"] = stats([s["swing"][2] for s in mv_s]) if mv_s else None
    return res


def _dir_word(sign):
    return {1: "INCREASES", -1: "DECREASES", 0: "does not change", None: "unknown"}[sign]


def format_direction(res):
    L = []
    L.append(f"rows {res['rows']}, phases {', '.join(str(p) for p in res['phases'])}; angle axis {tuple(round(float(v), 3) for v in res['axis'])} "
             f"(positive = counter-clockwise seen from above for +y); standstill = mean of the last {res['avg_seconds']} s")
    for ph, v in res["standstill"].items():
        L.append(f"standstill {ph:8s} tracker {_fmt(v['tracker'], 4)} deg (std {_fmt(v['tracker_std'], 4)}), "
                 f"HeadONE reported {_fmt(v['hone'], 3)} deg")
    for name, mv in res["moves"].items():
        L.append(f"{name}: joystick {mv['speed']:+.3f} for {mv['duration']:.2f} s ({mv['rows']} rows, {_fmt(mv['rate_hz'], 1)} rows/s, "
                 f"{mv['hone_updates_in_move']} HeadONE position updates)")
        L.append(f"    tracker change {_fmt(mv['d_tracker'], 4)} deg  ({_fmt(mv['mean_rate_dps'], 3)} deg/s mean);  HeadONE reported change {_fmt(mv['d_hone'], 3)} deg")
        L.append(f"    difference (tracker - sign*reported) {_fmt(mv['diff'], 4)} deg;  ratio tracker/reported {_fmt(mv['ratio'], 4)}")
        L.append(f"    start latency (first joystick request -> tracker moved 0.05 deg) {_fmt(mv['start_latency'], 2)} s")
        L.append(f"    coast after the stop request: tracker {_fmt(mv['coast_tracker'], 4)} deg, reported {_fmt(mv['coast_hone'], 3)} deg "
                 f"(the reported value at the stop can be up to 0.25 s old); tracker within 0.05 deg of rest after {_fmt(mv['settle_time'], 2)} s")
    c = res.get("calls") or {}
    if c.get("drive_n"):
        L.append(f"SDK calls (from the worker thread): {c['drive_n']} joystick calls took median {_fmt(c['drive_median'], 3)} s, max {_fmt(c['drive_max'], 3)} s; "
                 "stop calls: " + ", ".join(f"at t={t:.2f} s took {d:.2f} s" for t, d in c["stops"]))
    L.append("DIRECTION for POSITIVE joystick speed: tracker angle about +y " + _dir_word(res["tracker_dir_positive_speed"]) +
             "; HeadONE reported angle " + _dir_word(res["hone_dir_positive_speed"]))
    if res["relation"] is not None:
        L.append("  => reported angle = " + ("+" if res["relation"] > 0 else "-") + "1 * tracker angle about +y (sign between reported and tracker angle: "
                 + ("same" if res["relation"] > 0 else "opposite") + ")")
    if "return_tracker" in res:
        L.append(f"return error after the round trip: tracker {_fmt(res['return_tracker'], 4)} deg, reported {_fmt(res.get('return_hone'), 3)} deg")
    if res["axis_fit"] is not None:
        L.append(f"fitted rotation axis (room frame) {tuple(round(v, 4) for v in res['axis_fit'])}: tilt from vertical {_fmt(res['axis_tilt_deg'], 3)} deg, "
                 f"sharpness {_fmt(res['axis_sharpness'], 6)}  (a move of only a few degrees is a weak basis for the axis)")
    if res["wobble_move"]:
        w, wp = res["wobble_move"], res["wobble_pre"]
        L.append(f"wobble (swing of the vertical axis) during the moves: max {_fmt(w['max'], 4)} deg, mean {_fmt(w['mean'], 4)} deg, "
                 f"x std {_fmt(res['swing_x_move']['std'], 4)} z std {_fmt(res['swing_z_move']['std'], 4)};  at rest before: max {_fmt(wp['max'] if wp else None, 4)} deg")
    L.append("non-OK tracker samples by phase: " + ", ".join(f"{k} {v}" for k, v in res["not_ok_by_phase"].items()))
    for f in res["flags"]:
        L.append("FLAG: " + f)
    return L


# ------------------------------------------------------------------------------ steps test
def linfit(xs, ys):
    """Least-squares line y = a + b*x. Returns dict(slope, intercept, max_resid, rms_resid, n)."""
    n = len(xs)
    if n < 2:
        return {"slope": None, "intercept": None, "max_resid": None, "rms_resid": None, "n": n}
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    b = sxy / sxx if sxx else None
    if b is None:
        return {"slope": None, "intercept": None, "max_resid": None, "rms_resid": None, "n": n}
    a = my - b * mx
    res = [y - (a + b * x) for x, y in zip(xs, ys)]
    return {"slope": b, "intercept": a, "max_resid": max(abs(r) for r in res),
            "rms_resid": math.sqrt(sum(r * r for r in res) / n), "n": n}


def harmonic_amplitude(theta_deg, values):
    """Fit values = c + A cos(theta) + B sin(theta); returns (c, amplitude, phase_deg) or None."""
    n = len(values)
    if n < 4:
        return None
    rows = [(1.0, math.cos(math.radians(t)), math.sin(math.radians(t))) for t in theta_deg]
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
    atb = [sum(r[i] * v for r, v in zip(rows, values)) for i in range(3)]
    for col in range(3):                                  # Gaussian elimination with partial pivoting
        piv = max(range(col, 3), key=lambda r: abs(ata[r][col]))
        if abs(ata[piv][col]) < 1e-12:
            return None
        ata[col], ata[piv] = ata[piv], ata[col]
        atb[col], atb[piv] = atb[piv], atb[col]
        for r in range(col + 1, 3):
            f = ata[r][col] / ata[col][col]
            for k in range(col, 3):
                ata[r][k] -= f * ata[col][k]
            atb[r] -= f * atb[col]
    x = [0.0, 0.0, 0.0]
    for r in (2, 1, 0):
        x[r] = (atb[r] - sum(ata[r][k] * x[k] for k in range(r + 1, 3))) / ata[r][r]
    return x[0], math.hypot(x[1], x[2]), math.degrees(math.atan2(x[2], x[1]))


def _steps_points(rows, series, meta):
    """Standstill points of a `steps` run: the start and every stop (mean of the last `avg_seconds` of its phase)."""
    avg_s = meta.get("avg_seconds", 1.0)
    relation = meta.get("relation", -1)
    by = {}
    for r, s in zip(rows, series):
        by.setdefault(r.get("phase"), []).append((r, s))

    def window(phase):
        entries = by.get(phase)
        if not entries:
            return []
        t_end = entries[-1][0]["t"]
        return [(r, s) for r, s in entries if r["t"] >= t_end - avg_s and s is not None]

    pre = window("pre")
    if not pre:
        return []
    pre_trk = statistics.fmean(s["angle"] for _, s in pre)
    hv = [r["hone_angle"] for r, _ in pre if r["hone_angle"] is not None]
    if not hv:
        return []
    pre_rep = statistics.fmean(hv)
    def q_abs(win):
        return quat_mean([quat_from_matrix(mat_from_rows12(r["m"])) for r, _ in win])

    points = [{"idx": 0, "dir": "start", "target": 0.0, "rep": 0.0, "trk": 0.0, "rep_abs": pre_rep, "landing": 0.0, "err": 0.0,
               "trk_std": statistics.stdev([s["angle"] for _, s in pre]) if len(pre) > 1 else 0.0,
               "swing": (0.0, 0.0, 0.0), "total": 0.0, "q_abs": q_abs(pre)}]
    for tgt in meta.get("targets", []):
        win = window(f"stop{tgt['idx']:02d}")
        hv = [r["hone_angle"] for r, _ in win if r["hone_angle"] is not None]
        if not win or not hv:
            break
        ang = [s["angle"] for _, s in win]
        rep = statistics.fmean(hv) - pre_rep
        trk = relation * (statistics.fmean(ang) - pre_trk)
        sw = tuple(statistics.fmean(s["swing"][i] for _, s in win) for i in range(3))
        points.append({"idx": tgt["idx"], "dir": tgt["dir"], "target": tgt["target"], "rep": rep, "trk": trk,
                       "rep_abs": statistics.fmean(hv), "landing": rep - tgt["target"], "err": trk - rep,
                       "trk_std": statistics.stdev(ang) if len(ang) > 1 else 0.0,
                       "swing": sw, "total": statistics.fmean(s["total"] for _, s in win), "q_abs": q_abs(win)})
    return points


def _steps_numbers(points, n_half):
    """Fits, hysteresis and the full-turn check from the standstill points."""
    out = {}
    fwd = [p for p in points if p["idx"] <= n_half]                     # start + forward stops
    bwd = [p for p in points if p["idx"] >= n_half and p["dir"] != "start"]   # turn-around stop + backward stops
    for name, pts in (("all", points), ("fwd", fwd), ("bwd", bwd)):
        f = linfit([p["rep"] for p in pts], [p["trk"] for p in pts])
        f["scale_pct"] = None if f["slope"] is None else (f["slope"] - 1.0) * 100.0
        f["scale_ppm"] = None if f["slope"] is None else (f["slope"] - 1.0) * 1e6
        out[name] = f
    hyst = []
    for p in points:
        if 1 <= p["idx"] < n_half:
            q = next((c for c in points if c["idx"] == 2 * n_half - p["idx"]), None)
            if q is not None:
                hyst.append({"target": p["target"], "d_trk": q["trk"] - p["trk"], "d_rep": q["rep"] - p["rep"],
                             "d_err": q["err"] - p["err"]})
    out["hysteresis"] = hyst
    full = next((p for p in points if p["idx"] == n_half), None)
    if full is not None:
        out["full"] = {"rep": full["rep"], "trk": full["trk"], "target": full["target"],
                       "ratio": full["trk"] / full["rep"] if full["rep"] else None,
                       "orientation_residual": full["total"], "trk_std": full["trk_std"]}
    end = next((p for p in points if p["idx"] == 2 * n_half), None)
    if end is not None:
        out["return"] = {"rep": end["rep"], "trk": end["trk"]}
    return out


def summarize_steps(rows, meta=None):
    """Numbers of a `steps` run (forward in steps to a full turn, then back to the start, standstill at every stop)."""
    meta = meta or {}
    axis = tuple(meta.get("axis", UP))
    ref_seconds = meta.get("ref_seconds", 0.5)
    targets = meta.get("targets", [])
    n_half = len(targets) // 2 if targets else 0
    res = {"rows": len(rows), "axis": axis, "flags": [], "n_half": n_half, "step": meta.get("step"), "relation": meta.get("relation", -1)}
    if not rows:
        return res
    series = analyse_rows(rows, ref_seconds, axis)
    points = _steps_points(rows, series, meta)
    res["points"] = points
    res["duration"] = rows[-1]["t"] - rows[0]["t"]
    res["not_ok_total"] = sum(1 for r in rows if not row_ok(r))
    res["not_ok_motion"] = sum(1 for r in rows if not row_ok(r) and str(r.get("phase", "")).startswith("leg"))
    res["stops_done"] = max([p["idx"] for p in points], default=0)
    if res["not_ok_total"]:
        res["flags"].append(f"{res['not_ok_total']} non-OK tracker sample(s) ({res['not_ok_motion']} during legs)")
    ev = meta.get("events") or {}
    if ev.get("abort"):
        res["flags"].append("RUN ABORTED: " + ev["abort"])
    if ev.get("align_plan"):
        res["align"] = ev["align_plan"]
    # behaviour of the reported angle
    hv = [(r["t"], r["hone_angle"]) for r in rows if r["hone_angle"] is not None]
    if hv and points:
        rel = [a - points[0]["rep_abs"] for _, a in hv]
        res["rep_min"], res["rep_max"] = min(rel), max(rel)
        jumps = sum(1 for (_, a), (_, b) in zip(hv, hv[1:]) if abs(b - a) > 180.0)
        res["rep_wrap_jumps"] = jumps
        if jumps:
            res["flags"].append(f"the reported angle jumped by more than 180 deg {jumps} time(s): it wraps")
    if len(points) > 2 and n_half:
        nums = _steps_numbers(points, n_half)
        res["numbers"] = nums
        if nums["all"]["slope"] is not None and nums["all"]["slope"] < 0:
            res["flags"].append("the fitted slope tracker/reported is negative: the relation sign in the meta does not match the data")
        # axis from the whole turn
        qs = [s["q_rel"] for r, s in zip(rows, series) if s is not None and str(r.get("phase", "")).startswith(("leg", "stop"))]
        axis_fit, sharp = fit_axis(qs) if qs else (None, 0.0)
        res["axis_fit"], res["axis_sharpness"] = axis_fit, sharp
        res["axis_tilt"] = None if axis_fit is None else axis_tilt_deg(axis_fit)
        if axis_fit is not None:
            series_f = analyse_rows(rows, ref_seconds, axis_fit)
            pts_f = _steps_points(rows, series_f, meta)
            if len(pts_f) > 2:
                res["points_fit"] = pts_f
                res["numbers_fit"] = _steps_numbers(pts_f, n_half)
                # swing relative to the fitted axis (analysed about that axis): its size at each stop
                mags = [vnorm(p["swing"]) for p in pts_f]
                res["runout"] = {"max": max(mags), "rms": math.sqrt(sum(m * m for m in mags) / len(mags)),
                                 "harmonic": harmonic_amplitude([p["trk"] for p in pts_f], mags)}
    return res


def _steps_table(points):
    L = ["  stop dir     target  reported  landing   tracker     error (tracker - reported)  trk std"]
    for p in points:
        L.append(f"  {p['idx']:3d}  {p['dir'][:5]:5s} {p['target']:8.1f} {p['rep']:9.3f} {p['landing']:8.3f} {p['trk']:9.3f}   {p['err']:+9.3f}"
                 f"                  {p['trk_std']:.4f}")
    return L


def format_steps(res):
    L = []
    L.append(f"steps run: {res.get('stops_done', 0)} stop(s) measured of {2 * res.get('n_half', 0)}, step {res.get('step')} deg, "
             f"duration {_fmt(res.get('duration'), 1)} s, relation reported = {res['relation']:+d} * tracker (tracker values below are sign-corrected)")
    al = res.get("align")
    if al:
        L.append(f"alignment move before the run: reported {al['reported_before']:.3f} -> {al['target']:.3f} deg ({al['delta']:+.2f} deg; "
                 f"grid {al['grid']:g} mod {al['mod']:g}); the run starts at reported {res['points'][0]['rep_abs']:.3f}" if res.get("points") else
                 f"alignment move before the run: reported {al['reported_before']:.3f} -> {al['target']:.3f} deg")
    pts = res.get("points") or []
    if not pts:
        return L + ["no standstill points"] + ["FLAG: " + f for f in res["flags"]]
    L.append("(a) per stop, angles relative to the start (degrees; error = tracker - reported; landing = reported - target):")
    L += _steps_table(pts)
    nums = res.get("numbers")
    if nums:
        L.append("(b) linear fit tracker = offset + slope * reported:")
        for name in ("fwd", "bwd", "all"):
            f = nums[name]
            if f["slope"] is None:
                L.append(f"    {name:3s}: not enough points")
                continue
            L.append(f"    {name:3s}: slope {f['slope']:.6f} (scale {f['scale_pct']:+.3f} %, {f['scale_ppm']:+.0f} ppm), offset {f['intercept']:+.4f} deg, "
                     f"residual max {f['max_resid']:.4f} deg, rms {f['rms_resid']:.4f} deg  ({f['n']} points)")
        h = nums["hysteresis"]
        if h:
            L.append("(c) hysteresis (backward minus forward at the same target):")
            L.append("    target   d_tracker  d_reported  d_error")
            for x in h:
                L.append(f"    {x['target']:6.1f}   {x['d_trk']:+8.3f}  {x['d_rep']:+9.3f}  {x['d_err']:+8.3f}")
            L.append(f"    mean d_error {statistics.fmean(x['d_err'] for x in h):+.4f} deg, max |d_error| {max(abs(x['d_err']) for x in h):.4f} deg; "
                     f"mean d_tracker {statistics.fmean(x['d_trk'] for x in h):+.4f}, mean d_reported {statistics.fmean(x['d_rep'] for x in h):+.4f}")
        if "full" in nums:
            f = nums["full"]
            L.append(f"(d) full-turn stop (target {f['target']:.0f} deg): reported change {f['rep']:.4f} deg, tracker change {f['trk']:.4f} deg "
                     f"(ratio tracker/reported {_fmt(f['ratio'], 5)}); tracker orientation vs start at that stop: {f['orientation_residual']:.4f} deg "
                     f"away from the start orientation (0 would be exactly one full turn); tracker std {f['trk_std']:.4f} deg")
        if "return" in nums:
            r = nums["return"]
            L.append(f"(f) return error at the end: tracker {r['trk']:+.4f} deg, reported {r['rep']:+.4f} deg")
    if res.get("axis_fit") is not None:
        L.append(f"(e) rotation axis fitted from the whole turn: {tuple(round(v, 4) for v in res['axis_fit'])}, tilt from vertical "
                 f"{_fmt(res['axis_tilt'], 3)} deg, sharpness {_fmt(res['axis_sharpness'], 6)}")
        nf = res.get("numbers_fit")
        if nf and nums:
            a0, a1 = nums["all"], nf["all"]
            L.append(f"    recomputed about the fitted axis: slope {a1['slope']:.6f} ({a1['scale_ppm']:+.0f} ppm) vs {a0['slope']:.6f} ({a0['scale_ppm']:+.0f} ppm) about vertical; "
                     f"residual rms {a1['rms_resid']:.4f} vs {a0['rms_resid']:.4f} deg, max {a1['max_resid']:.4f} vs {a0['max_resid']:.4f}")
            if "full" in nf and "full" in nums:
                L.append(f"    full-turn tracker change {nf['full']['trk']:.4f} deg (about vertical {nums['full']['trk']:.4f}); "
                         f"change of scale {a1['scale_ppm'] - a0['scale_ppm']:+.0f} ppm, change of rms residual {a1['rms_resid'] - a0['rms_resid']:+.4f} deg")
            changed = abs(a1["scale_ppm"] - a0["scale_ppm"]) > 100 or abs(a1["rms_resid"] - a0["rms_resid"]) > 0.2 * max(a0["rms_resid"], 1e-9)
            L.append("    => using the fitted axis " + ("CHANGES the results noticeably (scale by more than 100 ppm or rms by more than 20 %)"
                                                      if changed else "does not change the results noticeably (scale within 100 ppm, rms within 20 %)"))
        ro = res.get("runout")
        if ro:
            hm = ro["harmonic"]
            L.append(f"    runout (swing of the fitted axis at the stops): max {ro['max']:.4f} deg, rms {ro['rms']:.4f} deg"
                     + ("" if hm is None else f"; first harmonic of the runout versus angle: amplitude {hm[1]:.4f} deg"))
    if "rep_max" in res:
        L.append(f"reported angle relative to the start: min {res['rep_min']:.3f}, max {res['rep_max']:.3f} deg; jumps > 180 deg: {res['rep_wrap_jumps']}")
    L.append(f"non-OK tracker samples: {res['not_ok_total']} in total, {res['not_ok_motion']} during legs")
    for f in res["flags"]:
        L.append("FLAG: " + f)
    return L


# ------------------------------------------------------------------------------ steps comparison: HeadONE or tracker?
COMPARE_GRID_DEG = 15.5           # stops of the earlier runs: reported angle = 15.5 mod 30 (within about 0.3 deg)
COMPARE_ILL_COND = 2.5            # a harmonic whose shift leaves |e^{ik s} - 1| below 1/2.5 is called ill-conditioned


def steps_points_of(rows, meta):
    """Standstill points of a `steps` run, without the stop that was running when the run aborted."""
    series = analyse_rows(rows, meta.get("ref_seconds", 0.5), tuple(meta.get("axis", UP)))
    pts = _steps_points(rows, series, meta)
    ev = meta.get("events") or {}
    if "legs" in ev:
        done = {leg["idx"] for leg in ev["legs"] if leg.get("t_rest") is not None}
        pts = [p for p in pts if p["idx"] == 0 or p["idx"] in done]
    return pts


def direction_patterns(pts, n_half, grid=COMPARE_GRID_DEG, detrend="ends"):
    """Error pattern per direction on the stop grid.

    For the forward half (stops 0..n_half) and the backward half (n_half..2*n_half) separately a linear term
    error = offset + scale * reported (reported angle relative to the run's start) is removed; what is left, e(g), is the
    periodic part of (tracker - reported) at the platform angle grid + g*step (g = 0..n_half-1, the angle being the
    absolute reported angle modulo 360, so runs that started at different turns line up). The first stop and the full-turn
    stop are at the same platform angle, so `detrend="ends"` takes the scale from them (error difference over reported
    difference) and uses that one scale for both directions (the backward stop of the same target has the same reported
    angle; the hysteresis between the directions is a constant that drops out with the offset). This does not depend on
    where in the pattern a run starts. `detrend="line"` fits a line per direction instead, which leaks part of the pattern
    into the line (differently for different start angles).
    Returns {"fwd"/"bwd": {"pattern": {g: {...}}, "slope", "intercept", "off_grid", "collisions"}}."""
    out = {}
    if n_half < 4:
        return out
    step = 360.0 / n_half
    for name, lo, use in (("fwd", 0, range(0, n_half)), ("bwd", n_half, range(n_half + 1, 2 * n_half + 1))):
        sel = [p for p in pts if lo <= p["idx"] <= lo + n_half]
        if len(sel) < 4:
            continue
        if detrend == "ends":
            a_pt = next((p for p in pts if p["idx"] == 0), None)
            b_pt = next((p for p in pts if p["idx"] == n_half), None)
            if a_pt is None or b_pt is None or b_pt["rep"] == a_pt["rep"]:
                continue                                    # no complete forward half: no scale, no pattern
            slope = (b_pt["err"] - a_pt["err"]) / (b_pt["rep"] - a_pt["rep"])
            body = [p for p in sel if p["idx"] in use]
            mean0 = statistics.fmean(p["err"] - slope * p["rep"] for p in body)
            f = {"slope": slope, "intercept": mean0}
        else:
            f = linfit([p["rep"] for p in sel], [p["err"] for p in sel])
        if f["slope"] is None:
            continue
        pat, off_grid, coll = {}, 0.0, 0
        for p in sel:
            if p["idx"] not in use:
                continue
            x = ((p["rep_abs"] % 360.0) - grid) / step
            g = int(round(x)) % n_half
            off_grid = max(off_grid, abs(x - round(x)) * step)
            coll += g in pat
            pat[g] = {"e": p["err"] - (f["intercept"] + f["slope"] * p["rep"]), "err": p["err"], "q": p["q_abs"], "idx": p["idx"],
                      "rep_abs": p["rep_abs"]}
        out[name] = {"pattern": pat, "slope": f["slope"], "intercept": f["intercept"], "off_grid": off_grid, "collisions": coll}
    return out


class PeriodicPattern:
    """Values on a periodic grid of N points (index j = platform angle grid + j*step), with trigonometric interpolation."""

    def __init__(self, vals, step):
        self.vals, self.step, self.n = list(vals), step, len(vals)
        n = self.n
        self.c = {k: sum(v * cmath.exp(-2j * math.pi * k * j / n) for j, v in enumerate(self.vals)) / n for k in range(0, n // 2 + 1)}
        self.nyq = self.c[n // 2].real if n % 2 == 0 else 0.0

    def at(self, u):
        """Interpolated value at index position u (u = (angle - grid) / step), harmonics up to N/2 - 1 and the Nyquist cosine."""
        n = self.n
        total = self.c[0].real
        for k in range(1, (n + 1) // 2 if n % 2 else n // 2):
            total += 2.0 * (self.c[k] * cmath.exp(2j * math.pi * k * u / n)).real
        if n % 2 == 0:
            total += self.nyq * math.cos(math.pi * u)
        return total

    def shifted(self, shift_deg):
        """Values at the grid angles + shift_deg: e_old(theta + shift)."""
        return [self.at(j + shift_deg / self.step) for j in range(self.n)]


def pattern_stats(a, b):
    """New pattern a against prediction b (same length): rms of a, rms of b, rms difference, correlation, explained fraction."""
    n = len(a)
    if n < 3:
        return None
    ma, mb = statistics.fmean(a), statistics.fmean(b)
    saa = sum((x - ma) ** 2 for x in a)
    sbb = sum((y - mb) ** 2 for y in b)
    sab = sum((x - ma) * (y - mb) for x, y in zip(a, b))
    sdd = sum((x - y) ** 2 for x, y in zip(a, b))
    return {"n": n, "rms_a": math.sqrt(sum(x * x for x in a) / n), "rms_b": math.sqrt(sum(y * y for y in b) / n),
            "rms_diff": math.sqrt(sdd / n), "corr": sab / math.sqrt(saa * sbb) if saa > 0 and sbb > 0 else None,
            "explained": None if sum(x * x for x in a) == 0 else 1.0 - sdd / sum(x * x for x in a)}


def heading_shift(new_pats, old_pats, relation=-1, axis=UP):
    """D: how far the tracker's orientation in the room, about `axis`, differs between the new and an old run at the
    same platform angle (same stop grid index, same direction). From the mean stored pose matrices of the stops."""
    items = []
    for d in ("fwd", "bwd"):
        if d not in new_pats or d not in old_pats:
            continue
        for g, pn in new_pats[d]["pattern"].items():
            po = old_pats[d]["pattern"].get(g)
            if po is None:
                continue
            rel = quat_mul(pn["q"], quat_conj(po["q"]))
            # the two stops are at the same grid angle only to within the landing tolerance: take out the part of the
            # twist that is just the difference of the reported angles (tracker angle = relation * reported + heading offset)
            rep_diff = wrap_deg(pn["rep_abs"] - po["rep_abs"])
            items.append({"dir": d, "g": g, "D": wrap_deg(twist_deg(rel, axis) - relation * rep_diff), "twist": twist_deg(rel, axis),
                          "rep_diff": rep_diff, "total": total_rotation_deg(rel), "swing": vnorm(swing_vector_deg(rel, axis))})
    if not items:
        return None
    s = sum(math.sin(math.radians(i["D"])) for i in items)
    c = sum(math.cos(math.radians(i["D"])) for i in items)
    mean = math.degrees(math.atan2(s, c))
    dev = [wrap_deg(i["D"] - mean) for i in items]
    return {"mean": mean, "std": statistics.stdev(dev) if len(dev) > 1 else 0.0, "min": min(dev) + mean, "max": max(dev) + mean,
            "n": len(items), "items": items, "swing_mean": statistics.fmean(i["swing"] for i in items),
            "total_mean": statistics.fmean(i["total"] for i in items)}


def _vec(pat, n):
    return [pat[g]["e"] for g in range(n)] if all(g in pat for g in range(n)) else None


def _mean_vecs(vecs):
    vecs = [v for v in vecs if v is not None]
    return [statistics.fmean(col) for col in zip(*vecs)] if vecs else None


def _pattern_numbers(res_steps):
    """Key numbers of one steps run, for the side-by-side table."""
    n = res_steps.get("numbers") or {}
    out = {"stops": res_steps.get("stops_done"), "axis tilt (deg)": res_steps.get("axis_tilt")}
    if "full" in n:
        out["full turn: reported change (deg)"] = n["full"]["rep"]
        out["full turn: tracker change (deg)"] = n["full"]["trk"]
        out["full turn: reported - tracker (deg)"] = n["full"]["rep"] - n["full"]["trk"]
        out["full turn: tracker/reported"] = n["full"]["ratio"]
    for k in ("fwd", "bwd", "all"):
        if k in n and n[k]["slope"] is not None:
            out[f"scale {k} (ppm)"] = n[k]["scale_ppm"]
            out[f"fit residual rms {k} (deg)"] = n[k]["rms_resid"]
            out[f"fit residual max {k} (deg)"] = n[k]["max_resid"]
    h = n.get("hysteresis")
    if h:
        out["hysteresis mean d_error (deg)"] = statistics.fmean(x["d_err"] for x in h)
        out["hysteresis max |d_error| (deg)"] = max(abs(x["d_err"]) for x in h)
    if "return" in n:
        out["return error tracker (deg)"] = n["return"]["trk"]
        out["return error reported (deg)"] = n["return"]["rep"]
    ro = res_steps.get("runout")
    if ro:
        out["runout max (deg)"] = ro["max"]
        out["runout rms (deg)"] = ro["rms"]
    return out


CONTINUITY_TOL_DEG = 1.0          # the reported angle of a new session may differ this much from the last one of the old session


def map_points_to_old_frame(pts, frame):
    """Points of the NEW run expressed in the frame of the OLD runs, for a reported angle that was re-zeroed (and possibly counts
    the other way round) by a power cycle: reported_new = sign * reported_old + zero, with sign = relation_new / relation_old.
    The angles become sign * (reported - zero); the tracker-minus-reported error is then sign * error (both counted in the old
    convention); the stop order is unchanged (so with sign -1 the new forward half is an old backward half)."""
    z, s = frame["zero"], frame["sign"]
    out = []
    for p in pts:
        q = dict(p)
        q["rep_abs"] = s * (p["rep_abs"] - z)
        q["rep"] = s * p["rep"]
        q["trk"] = s * p["trk"]
        q["err"] = s * p["err"]
        out.append(q)
    return out


def compare_steps(runs, relation=None, scan_step=1.0, detrend="ends", prev_reported=None, zero_moved=None, frame=None):
    """Is the error pattern of a `steps` run a property of the HeadONE or of the tracker?

    `runs` = [(name, rows, meta), ...]: the first is the NEW run (after the HeadONE was turned about the vertical on the
    table), the others are OLD runs. At the same platform angle the error e = tracker - reported (offset and scale
    removed per direction) is compared under two hypotheses, with D the measured change of the tracker's heading in the
    room (from the stored pose matrices):
      H (HeadONE): e_new(theta) = e_old(theta)
      T (tracker, an error that depends on the heading in the room): e_new(theta) = e_old(theta + relation * D)
    plus a scan over all shifts and a mixed model e = G(theta) + F(heading), solved harmonic by harmonic.

    The comparison assumes that the HeadONE's reported angle means the same platform angle in all runs. If the reported
    zero moved between the sessions (a power cycle may do that), pass `prev_reported` (the last reported angle of the old
    session: it is compared with the first reported angle of the new run, tolerance CONTINUITY_TOL_DEG) or
    `zero_moved=True`. Then H becomes "the pattern is a rigid copy of the old one, shifted by an unknown Z" (the best
    shift of the scan), T keeps its prediction relation * D (D is measured at the same reported angle, so it needs no
    zero), and the per-harmonic split is not possible (Z is a free parameter).

    `frame` = {"zero": Z, "sign": s} states the assumed mapping of the new run's reported angle into the old frame
    (reported_new = s * reported_old + Z; see map_points_to_old_frame). With it H means e_new = e_old in the mapped frame
    (shift 0), T the shift relation * D, and the free scan is printed next to both. `relation` is then the OLD relation."""
    new_name, new_rows, new_meta = runs[0]
    if relation is None:
        relation = (runs[1][2] if len(runs) > 1 else new_meta).get("relation", -1)
    res = {"relation": relation, "runs": [], "flags": [], "variants": {}, "frame": frame}
    first_rep = next((r["hone_angle"] for r in new_rows if r["hone_angle"] is not None), None)
    cont = None
    if prev_reported is not None and first_rep is not None:
        cont = {"prev": prev_reported, "first": first_rep, "diff": first_rep - prev_reported, "tolerance": CONTINUITY_TOL_DEG,
                "moved": abs(first_rep - prev_reported) > CONTINUITY_TOL_DEG}
        if zero_moved is None:
            zero_moved = cont["moved"]
    res["continuity"] = cont
    res["zero_moved"] = bool(zero_moved)
    infos = []
    for i_run, (name, rows, meta) in enumerate(runs):
        n_half = len(meta.get("targets", [])) // 2
        pts = steps_points_of(rows, meta)
        if frame and i_run == 0:
            pts = map_points_to_old_frame(pts, frame)
        pats = direction_patterns(pts, n_half, detrend=detrend)
        if frame and i_run == 0 and frame["sign"] < 0:
            pats = {("bwd" if k == "fwd" else "fwd"): v for k, v in pats.items()}      # the new forward half is an old backward half
        info = {"name": name, "meta": meta, "n_half": n_half, "points": pts, "pats": pats,
                "steps": summarize_steps(rows, meta)}
        infos.append(info)
        res["runs"].append({"name": name, "numbers": _pattern_numbers(info["steps"]), "stops": len(pts), "pats": sorted(info["pats"]),
                            "start_abs": pts[0]["rep_abs"] if pts else None, "align": (meta.get("events") or {}).get("align_plan"),
                            "off_grid": max([p["off_grid"] for p in info["pats"].values()] or [0.0]),
                            "collisions": sum(p["collisions"] for p in info["pats"].values())})
    new, olds = infos[0], infos[1:]
    n = new["n_half"]
    res["n"] = n
    if n < 4 or not olds or any(o["n_half"] != n for o in olds):
        res["flags"].append("the runs need at least one old run with the same number of stops per half (and >= 4)")
        return res
    step = 360.0 / n
    res["step"] = step
    # heading change D, per old run and overall
    shifts = []
    for o in olds:
        d = heading_shift(new["pats"], o["pats"], relation)
        shifts.append((o["name"], d))
    allitems = [i for _, d in shifts if d for i in d["items"]]
    if not allitems:
        res["flags"].append("no stop of the new run matches a stop of an old run (same direction and platform angle)")
        return res
    sx = sum(math.sin(math.radians(i["D"])) for i in allitems)
    cx = sum(math.cos(math.radians(i["D"])) for i in allitems)
    dmean = math.degrees(math.atan2(sx, cx))
    dev = [wrap_deg(i["D"] - dmean) for i in allitems]
    res["D"] = {"mean": dmean, "std": statistics.stdev(dev) if len(dev) > 1 else 0.0, "min": min(dev) + dmean, "max": max(dev) + dmean,
                "n": len(allitems), "per_run": shifts, "swing_mean": statistics.fmean(i["swing"] for i in allitems),
                "total_mean": statistics.fmean(i["total"] for i in allitems)}
    s_t = wrap_deg(relation * dmean)
    res["shift_T"] = s_t
    # patterns
    res["grid"] = [COMPARE_GRID_DEG + step * g for g in range(n)]
    pat = {}
    for d in ("fwd", "bwd"):
        pat[("new", d)] = _vec(new["pats"].get(d, {}).get("pattern", {}), n)
        pat[("old", d)] = _mean_vecs([_vec(o["pats"].get(d, {}).get("pattern", {}), n) for o in olds])
    def both_mean(info):        # forward and backward pattern averaged (hysteresis cancels); None unless both are complete
        f = _vec(info["pats"].get("fwd", {}).get("pattern", {}), n)
        b = _vec(info["pats"].get("bwd", {}).get("pattern", {}), n)
        return None if f is None or b is None else [(x + y) / 2 for x, y in zip(f, b)]
    pat[("new", "mean")] = both_mean(new)
    pat[("old", "mean")] = _mean_vecs([both_mean(o) for o in olds])      # old runs that have both directions, averaged
    res["patterns"] = {f"{tag}_{d}": v for (tag, d), v in pat.items()}
    # noise floor: two old runs under the same conditions, forward pattern
    floor = None
    fw = [_vec(o["pats"].get("fwd", {}).get("pattern", {}), n) for o in olds]
    fw = [v for v in fw if v is not None]
    if len(fw) >= 2:
        floor = pattern_stats(fw[0], fw[1])
    res["floor"] = floor
    # hypotheses
    for variant in ("mean", "fwd", "bwd"):
        a, b = pat[("new", variant)], pat[("old", variant)]
        if a is None or b is None:
            continue
        old = PeriodicPattern(b, step)
        v = {"H": pattern_stats(a, b), "T": pattern_stats(a, old.shifted(s_t)),
             "separation": pattern_stats(old.shifted(s_t), b)}
        scan = []
        k = 0.0
        while k < 360.0 - 1e-9:
            st = pattern_stats(a, old.shifted(k))
            scan.append({"shift": k, **st})
            k += scan_step
        v["scan"] = scan
        v["best"] = min(scan, key=lambda x: x["rms_diff"])
        far = [x for x in scan if abs(wrap_deg(x["shift"] - v["best"]["shift"])) > 30.0]
        v["runner_up"] = min(far, key=lambda x: x["rms_diff"]) if far else None       # best match more than 30 deg away from the best
        v["zero"] = pattern_stats(a, old.shifted(0.0))
        # simple mixed regression: e_new = a_H * e_old(theta) + a_T * e_old(theta + s_T)
        bt = old.shifted(s_t)
        sbb, stt, sbt = sum(x * x for x in b), sum(x * x for x in bt), sum(x * y for x, y in zip(b, bt))
        sab, sat = sum(x * y for x, y in zip(a, b)), sum(x * y for x, y in zip(a, bt))
        det = sbb * stt - sbt * sbt
        if sbb > 0 and stt > 0 and abs(sbt) / math.sqrt(sbb * stt) < 0.98:
            ah, at_ = (sab * stt - sat * sbt) / det, (sat * sbb - sab * sbt) / det
            resid = [x - ah * y - at_ * z for x, y, z in zip(a, b, bt)]
            v["mixed"] = {"a_H": ah, "a_T": at_, "rms_resid": math.sqrt(sum(r * r for r in resid) / len(resid)),
                          "cond": sbt / math.sqrt(sbb * stt)}
        else:
            v["mixed"] = None
        res["variants"][variant] = v
    # harmonic decomposition e = G(theta) + F(heading): c_new_k = G_k + F_k e^{i k s_T}, c_old_k = G_k + F_k
    a, b = pat[("new", "mean")], pat[("old", "mean")]
    if res["zero_moved"]:
        res["flags"].append("the reported angle's zero moved between the sessions: no per-harmonic split (the zero shift Z is a free parameter)")
    if a is not None and b is not None and not res["zero_moved"]:
        pn, po = PeriodicPattern(a, step), PeriodicPattern(b, step)
        rows_h = []
        var = {"G": 0.0, "F": 0.0, "G_ok": 0.0, "F_ok": 0.0}
        for k in range(1, n // 2 + 1):
            w = 1.0 if (n % 2 == 0 and k == n // 2) else 2.0           # variance weight of harmonic k of a real signal
            ph = cmath.exp(1j * math.radians(k * s_t))
            denom = ph - 1.0
            cond = None if abs(denom) < 1e-9 else 1.0 / abs(denom)
            if cond is None:
                rows_h.append({"k": k, "old": abs(po.c[k]), "new": abs(pn.c[k]), "G": None, "F": None, "cond": None, "ok": False})
                continue
            f_k = (pn.c[k] - po.c[k]) / denom
            g_k = po.c[k] - f_k
            ok = cond <= COMPARE_ILL_COND
            rows_h.append({"k": k, "old": abs(po.c[k]), "new": abs(pn.c[k]), "G": abs(g_k), "F": abs(f_k), "cond": cond, "ok": ok})
            var["G"] += w * abs(g_k) ** 2
            var["F"] += w * abs(f_k) ** 2
            if ok:
                var["G_ok"] += w * abs(g_k) ** 2
                var["F_ok"] += w * abs(f_k) ** 2
        res["harmonics"] = {"rows": rows_h, "rms_G": math.sqrt(var["G"]), "rms_F": math.sqrt(var["F"]),
                            "rms_G_ok": math.sqrt(var["G_ok"]), "rms_F_ok": math.sqrt(var["F_ok"])}
    res["verdict"] = _compare_verdict_zero(res) if res["zero_moved"] else _compare_verdict(res)
    return res


def _match_limit(res, v):
    floor = (res.get("floor") or {}).get("rms_diff")
    amp = v["H"]["rms_b"]
    return max(1.5 * floor if floor else 0.0, 0.25 * amp, 0.03), floor, amp


def _compare_verdict_zero(res):
    """Verdict when the reported zero is not known to be the same: a rigid shift of the old pattern is the HeadONE signature
    (with an unknown zero shift Z = -shift); the tracker signature is a shift of relation * D."""
    v = res["variants"].get("mean") or next(iter(res["variants"].values()), None)
    if v is None:
        return "no complete pattern to compare"
    limit, floor, amp = _match_limit(res, v)
    best, t, s_t = v["best"], v["T"]["rms_diff"], res["shift_T"]
    ru = v.get("runner_up")
    dh = wrap_deg(res["D"]["mean"] - res["relation"] * best["shift"])        # heading change the tracker would have had physically if H holds
    txt = (f"best rigid shift of the old pattern {best['shift']:.0f} deg (rms difference {best['rms_diff']:.3f}, correlation {_fmt(best['corr'], 3)}); "
           f"T predicts {s_t:+.1f} deg (rms difference {t:.3f}); matching means below {limit:.3f} deg (larger of 1.5 x repeat-to-repeat {_fmt(floor, 3)}, 25 % of the pattern rms {amp:.3f}, 0.03)"
           + ("" if ru is None else f"; best match more than 30 deg away from the best: {ru['rms_diff']:.3f} at {ru['shift']:.0f} deg"))
    ambiguous = ru is not None and ru["rms_diff"] < 1.5 * best["rms_diff"] + 0.02
    if best["rms_diff"] > limit:
        return ("NO RIGID SHIFT MATCHES (the pattern changed shape, so neither a pure HeadONE error nor a pure tracker error; the zero shift is unknown, "
                "so nothing finer can be said): " + txt)
    if abs(wrap_deg(best["shift"] - s_t)) <= 15.0:
        return ("RIGID SHIFT AT THE T SHIFT: consistent with a tracker error tied to the room heading. It is equally consistent with a HeadONE error if the "
                f"reported zero moved by exactly Z = {wrap_deg(-s_t):+.1f} deg, which cannot be excluded without an independent measurement of the zero shift: " + txt)
    return ("RIGID SHIFT NOT AT THE T SHIFT" + (" (AMBIGUOUS: a second shift matches almost as well)" if ambiguous else "") +
            ": T is contradicted. Consistent with a HeadONE error whose reported zero moved by Z = " + f"{wrap_deg(-best['shift']):+.1f} deg "
            f"(then the tracker's physical heading change would be {dh:+.1f} deg, to compare with what was done to the unit): " + txt)


def _compare_verdict(res):
    v = res["variants"].get("mean") or next(iter(res["variants"].values()), None)
    if v is None:
        return "no complete pattern to compare"
    limit, floor, amp = _match_limit(res, v)
    h, t = v["H"]["rms_diff"], v["T"]["rms_diff"]
    sep = v["separation"]["rms_diff"]
    txt = (f"rms difference new vs old pattern: H {h:.3f}, T {t:.3f} deg (shift {res['shift_T']:+.1f} deg); a hypothesis counts as matching below "
           f"{limit:.3f} deg (the larger of 1.5 x the repeat-to-repeat difference {_fmt(floor, 3)}, 25 % of the old pattern's rms {amp:.3f}, 0.03)")
    if sep < 0.5 * limit:
        return "CANNOT TELL: " + txt + f"; H and T predict nearly the same pattern (rms difference {sep:.3f} deg)"
    if h <= limit and t > 2 * h and t > limit:
        return "HeadONE (H): " + txt
    if t <= limit and h > 2 * t and h > limit:
        return "TRACKER (T): " + txt
    if h <= limit and t <= limit:
        return "BOTH MATCH: " + txt
    return "NEITHER pure hypothesis matches (mixed or something else): " + txt


def format_compare(res):
    L = []
    runs = res["runs"]
    L.append("steps comparison: " + " | ".join(f"{r['name']} ({r['stops']} stops)" for r in runs) + "; the first is the NEW run")
    L.append(f"relation reported = {res['relation']:+d} * tracker; error = tracker - reported with offset and scale removed per direction (so what is left is periodic); "
             f"patterns are on the stop grid {COMPARE_GRID_DEG:g} mod {res.get('step', 30.0):g} deg of the absolute reported angle (mod 360)")
    fr = res.get("frame")
    if fr:
        L.append(f"FRAME MAPPING (an assumption): the new run's reported angles are mapped into the old frame as old = {fr['sign']:+d} * (reported - {fr['zero']:.3f}); "
                 "it assumes the platform did not move at power-on and was not turned by hand, and that the reported angle then counts "
                 f"{'the same way' if fr['sign'] > 0 else 'the other way'} (the angle scale is taken as equal). Angles, starts and errors below are in the old frame"
                 + ("; the new forward half is compared with the old backward half" if fr["sign"] < 0 else "") + ". H = same pattern (shift 0 in that frame), T = shift relation * D; "
                 "the free scan in (3)/(4) shows where the best match really is.")
    c = res.get("continuity")
    if c:
        L.append(f"continuity of the reported angle: last value of the old session {c['prev']:.3f}, first value of the new run {c['first']:.3f} "
                 f"(difference {c['diff']:+.3f} deg, tolerance {c['tolerance']:g}) -> " + ("ZERO MOVED" if c["moved"] else "continuous, the absolute angles line up"))
    elif not res.get("zero_moved"):
        L.append("continuity of the reported angle was not checked here (no --prev-reported): the absolute-angle alignment of the runs is assumed")
    if res.get("zero_moved"):
        L.append("ZERO MOVED mode: the reported angle may not mean the same platform angle in the new run. H = the pattern is a rigid copy of the old one shifted by an "
                 "unknown Z (the best shift of the scan); T = shifted by relation * D (D is measured at the same reported angle, so it needs no zero); "
                 "the shift 0 'H' test and the per-harmonic split do not apply.")
    L.append("start (absolute reported angle) / alignment move / worst distance of a stop from the grid / grid collisions:")
    for r in runs:
        al = r["align"]
        L.append(f"  {r['name']}: start {_fmt(r['start_abs'], 3)}; " + ("no alignment move" if not al else f"alignment {al['reported_before']:.3f} -> {al['target']:.3f} ({al['delta']:+.2f})")
                 + f"; off grid max {r['off_grid']:.2f} deg; collisions {r['collisions']}")
    # side by side
    keys = []
    for r in runs:
        for k in r["numbers"]:
            if k not in keys:
                keys.append(k)
    L.append("side by side:" + "".join(f"  {r['name'][-18:]:>18s}" for r in runs))
    for k in keys:
        cells = []
        for r in runs:
            v = r["numbers"].get(k)
            cells.append(f"{'n/a':>18s}" if v is None else (f"{v:18d}" if isinstance(v, int) else f"{v:18.4f}"))
        L.append(f"  {k:38s}" + "  ".join(cells))
    for f in res["flags"]:
        L.append("FLAG: " + f)
    if "D" not in res:
        return L
    D = res["D"]
    L.append(f"(1) heading change D of the tracker in the room about +y, new minus old, at the same platform angle and direction: mean {D['mean']:+.3f} deg, "
             f"std {D['std']:.3f}, range {D['min']:+.3f} .. {D['max']:+.3f} ({D['n']} stops); the rotation between the two stored poses has total angle {D['total_mean']:.3f} deg on average, "
             f"of which the swing (axis not vertical) is {D['swing_mean']:.3f} deg")
    for name, d in D["per_run"]:
        if d:
            L.append(f"    vs {name}: D {d['mean']:+.3f} (std {d['std']:.3f}, {d['n']} stops); " + "fwd " + " ".join(f"{i['D']:+.2f}" for i in d["items"] if i["dir"] == "fwd")
                     + "; bwd " + " ".join(f"{i['D']:+.2f}" for i in d["items"] if i["dir"] == "bwd"))
    L.append(f"    hypothesis T therefore predicts e_new(theta) = e_old(theta + ({res['relation']:+d}) * D) = e_old(theta {res['shift_T']:+.2f} deg)")
    pats = res["patterns"]
    L.append("(2) error patterns e(theta) in degrees (offset and scale removed); old = mean of the old runs:")
    L.append("    theta    old fwd   new fwd   old bwd   new bwd   old mean  new mean")
    for g, th in enumerate(res["grid"]):
        cells = []
        for key in ("old_fwd", "new_fwd", "old_bwd", "new_bwd", "old_mean", "new_mean"):
            v = pats.get(key)
            cells.append(f"{'n/a':>8s}" if v is None else f"{v[g]:+8.3f}")
        L.append(f"   {th:6.1f}  " + "  ".join(cells))
    fl = res.get("floor")
    if fl:
        L.append(f"    repeat-to-repeat (two old runs, forward pattern, same conditions): rms difference {fl['rms_diff']:.3f} deg, correlation {_fmt(fl['corr'], 3)} (pattern rms {fl['rms_a']:.3f})")
    L.append("(3) H: e_new(theta) = e_old(theta);  T: e_new(theta) = e_old(theta + shift);  best = best shift found by the scan (trigonometric interpolation of the old pattern):")
    for variant, v in res["variants"].items():
        h, t, b, z = v["H"], v["T"], v["best"], v["zero"]
        L.append(f"  {variant:4s}  new rms {h['rms_a']:.3f}, old rms {h['rms_b']:.3f};  "
                 f"H: rms diff {h['rms_diff']:.3f}, corr {_fmt(h['corr'], 3)}, explained {_fmt(h['explained'], 2)};  "
                 f"T (shift {res['shift_T']:+.1f}): rms diff {t['rms_diff']:.3f}, corr {_fmt(t['corr'], 3)}, explained {_fmt(t['explained'], 2)};  "
                 f"best shift {b['shift']:.0f}: rms diff {b['rms_diff']:.3f}, corr {_fmt(b['corr'], 3)};  "
                 f"H and T predictions differ by rms {v['separation']['rms_diff']:.3f}")
        m = v["mixed"]
        if m:
            L.append(f"        regression e_new = a_H * e_old(theta) + a_T * e_old(theta + shift_T): a_H {m['a_H']:+.2f}, a_T {m['a_T']:+.2f}, residual rms {m['rms_resid']:.3f} "
                     f"(correlation of the two predictions {m['cond']:+.2f})")
        else:
            L.append("        regression not possible: the H and T predictions are (nearly) the same pattern")
    v = res["variants"].get("mean")
    if v:
        L.append("(4) scan of the shift s (e_new(theta) against e_old(theta + s)), mean pattern; * marks the shift closest to 0 (H) and to the T shift:")
        L.append("    shift   rms diff   corr")
        marks = {int(round(res["shift_T"] % 360.0)) % 360: "T"}
        if not res.get("zero_moved"):
            marks[0] = "H"
        for x in v["scan"]:
            s = int(round(x["shift"]))
            if s % 15 == 0 or s in marks or s == int(round(v["best"]["shift"])):
                tag = ("  <- " + marks[s] + " " + ("(H: no shift)" if marks[s] == "H" else f"(T: {res['shift_T']:+.1f})")) if s in marks else ""
                tag += "  <- BEST" if s == int(round(v["best"]["shift"])) else ""
                L.append(f"    {x['shift']:5.0f}   {x['rms_diff']:8.3f}  {_fmt(x['corr'], 3):>6s}{tag}")
    hm = res.get("harmonics")
    if hm:
        L.append("(5) mixed model e = G(theta) [HeadONE part, fixed to the platform angle] + F(heading) [tracker part, fixed to the room heading], solved per harmonic k from "
                 "c_new = G + F e^{i k s_T}, c_old = G + F  (amplitudes in deg; cond = 1/|e^{i k s_T} - 1| is the noise gain, > %.1f = ill-conditioned):" % COMPARE_ILL_COND)
        L.append("    k  period deg   |old|   |new|     |G|     |F|    cond")
        for r in hm["rows"]:
            L.append(f"   {r['k']:2d}  {360.0 / r['k']:9.1f}  {r['old']:6.3f}  {r['new']:6.3f}  {_fmt(r['G'], 3):>6s}  {_fmt(r['F'], 3):>6s}  {_fmt(r['cond'], 2):>6s}{'' if r['ok'] else '  ill-conditioned'}")
        L.append(f"    rms of the HeadONE part G {hm['rms_G']:.3f} deg (well-conditioned harmonics only {hm['rms_G_ok']:.3f}); rms of the tracker part F {hm['rms_F']:.3f} deg "
                 f"(well-conditioned only {hm['rms_F_ok']:.3f})")
    L.append("VERDICT: " + res["verdict"])
    return L


# ------------------------------------------------------------------------------ repeat test
def _group_stats(values):
    n = len(values)
    if n == 0:
        return None
    return {"n": n, "mean": statistics.fmean(values), "std": statistics.stdev(values) if n > 1 else 0.0,
            "range": max(values) - min(values), "max": max(values)}


def summarize_repeat(rows, meta=None):
    """Numbers of a `repeat` run: arrivals at pose A and pose B by stored-pose moves and by the goto loop.

    Each arrival is a standstill phase (`rest_phase` in meta['arrivals']); its value is the mean of the last
    `avg_seconds`. Tracker angles are sign-corrected with meta['relation'] and relative to the start (pose A at the
    start); reported angles are relative to the start too, landing errors are against the stored pose's reported value."""
    meta = meta or {}
    axis = tuple(meta.get("axis", UP))
    avg_s = meta.get("avg_seconds", 1.0)
    relation = meta.get("relation", -1)
    ev = meta.get("events") or {}
    arrivals = meta.get("arrivals_done") or ev.get("arrivals") or meta.get("arrivals") or []
    series = analyse_rows(rows, meta.get("ref_seconds", 0.5), axis)
    by = {}
    for r, s in zip(rows, series):
        by.setdefault(r.get("phase"), []).append((r, s))
    res = {"rows": len(rows), "flags": [], "relation": relation, "arrivals": [], "groups": {}}
    if not rows:
        return res

    def window(phase):
        entries = by.get(phase)
        if not entries:
            return []
        t_end = entries[-1][0]["t"]
        return [(r, s) for r, s in entries if r["t"] >= t_end - avg_s and s is not None]

    pre = window("pre")
    if not pre or not any(r["hone_angle"] is not None for r, _ in pre):
        res["flags"].append("no standstill at the start")
        return res
    trk0 = statistics.fmean(s["angle"] for _, s in pre)
    rep0 = statistics.fmean(r["hone_angle"] for r, _ in pre if r["hone_angle"] is not None)
    res["start_reported"] = rep0
    pose_rep = {"A": ev.get("A_rep"), "B": ev.get("B_rep")}
    res["pose_reported"] = pose_rep
    for a in arrivals:
        win = window(a["rest_phase"])
        hv = [r["hone_angle"] for r, _ in win if r["hone_angle"] is not None]
        if not win or not hv:
            continue
        ang = statistics.fmean(s["angle"] for _, s in win)
        rep_abs = statistics.fmean(hv)
        item = {"method": a["method"], "j": a["j"], "pose": a["pose"], "trk": relation * (ang - trk0), "rep": rep_abs - rep0,
                "rep_abs": rep_abs, "trk_std": statistics.stdev([s["angle"] for _, s in win]) if len(win) > 1 else 0.0}
        item["err"] = item["trk"] - item["rep"]
        target = pose_rep.get(a["pose"])
        item["landing"] = None if target is None else rep_abs - target
        # duration of the move (first row of the move phase to the first row of the standstill) and overshoot of the tracker trace
        mv = by.get(a["move_phase"]) or []
        rs = by.get(a["rest_phase"]) or []
        if mv and rs:
            item["move_s"] = rs[0][0]["t"] - mv[0][0]["t"]
            trace = [s["angle"] for r, s in mv + [e for e in rs if e[0]["t"] <= rs[0][0]["t"] + 1.5] if s is not None]
            if trace:
                direction = _sgn(ang - trace[0])
                item["overshoot"] = max(0.0, max(direction * (v - ang) for v in trace)) if direction else 0.0
        res["arrivals"].append(item)
    for key in sorted({(i["method"], i["pose"]) for i in res["arrivals"]}):
        items = [i for i in res["arrivals"] if (i["method"], i["pose"]) == key]
        g = {"trk": _group_stats([i["trk"] for i in items]), "rep": _group_stats([i["rep"] for i in items]),
             "err": _group_stats([i["err"] for i in items]),
             "landing": _group_stats([i["landing"] for i in items if i["landing"] is not None]),
             "move_s": _group_stats([i["move_s"] for i in items if "move_s" in i]),
             "overshoot": _group_stats([i["overshoot"] for i in items if "overshoot" in i])}
        res["groups"][key] = g
    for method in sorted({i["method"] for i in res["arrivals"]}):
        a = res["groups"].get((method, "A"))
        b = res["groups"].get((method, "B"))
        if a and b:
            res.setdefault("separation", {})[method] = {"trk": b["trk"]["mean"] - a["trk"]["mean"], "rep": b["rep"]["mean"] - a["rep"]["mean"]}
    res["calls"] = ev.get("calls", [])
    res["slots"] = ev.get("slots") or meta.get("slots")
    res["not_ok_total"] = sum(1 for r in rows if not row_ok(r))
    if res["not_ok_total"]:
        res["flags"].append(f"{res['not_ok_total']} non-OK tracker sample(s)")
    if ev.get("abort"):
        res["flags"].append("RUN ABORTED: " + ev["abort"])
    if meta.get("slots") and meta["slots"].get("before") != meta["slots"].get("after"):
        res["flags"].append(f"STORED SLOTS DIFFER: before {meta['slots'].get('before')}, after {meta['slots'].get('after')}")
    res["duration"] = rows[-1]["t"] - rows[0]["t"]
    return res


def format_repeat(res):
    L = []
    L.append(f"repeat run: {len(res['arrivals'])} arrival(s), duration {_fmt(res.get('duration'), 1)} s; tracker values sign-corrected "
             f"(reported = {res['relation']:+d} * tracker), relative to the start (pose A at the start, reported {_fmt(res.get('start_reported'), 3)} deg)")
    pr = res.get("pose_reported") or {}
    L.append(f"stored poses (reported angle when stored): A {_fmt(pr.get('A'), 3)}, B {_fmt(pr.get('B'), 3)} deg")
    L.append("per arrival:  method  j pose  tracker   reported  err(trk-rep)  landing vs stored  move s  overshoot  trk std")
    for i in res["arrivals"]:
        L.append(f"             {i['method']:6s} {i['j']:2d}  {i['pose']}  {i['trk']:9.4f} {i['rep']:9.4f} {i['err']:+9.4f}   "
                 f"{_fmt(i['landing'], 4):>9s}          {_fmt(i.get('move_s'), 1):>5s}  {_fmt(i.get('overshoot'), 3):>7s}   {i['trk_std']:.4f}")
    L.append("per method and pose (n, tracker mean/std/range, reported mean/std/range, offset tracker-reported mean/std, landing mean/std/range):")
    for (method, pose), g in res["groups"].items():
        t, r, e, ld = g["trk"], g["rep"], g["err"], g["landing"]
        L.append(f"  {method:6s} pose {pose}: n={t['n']}  tracker {t['mean']:+.4f} / {t['std']:.4f} / {t['range']:.4f}   reported {r['mean']:+.4f} / {r['std']:.4f} / {r['range']:.4f}   "
                 f"offset {e['mean']:+.4f} / {e['std']:.4f}   landing " + ("n/a" if ld is None else f"{ld['mean']:+.4f} / {ld['std']:.4f} / {ld['range']:.4f}")
                 + ("" if not g["move_s"] else f"   move {g['move_s']['mean']:.1f} s")
                 + ("" if not g["overshoot"] else f"   overshoot mean {g['overshoot']['mean']:.3f} max {g['overshoot']['max']:.3f}"))
    for method, s in (res.get("separation") or {}).items():
        L.append(f"  {method}: separation B - A: tracker {s['trk']:+.4f} deg, reported {s['rep']:+.4f} deg")
    pooled = {}
    for method in sorted({i["method"] for i in res["arrivals"]}):
        for fld in ("trk", "rep"):
            vals = []
            for pose in ("A", "B"):
                g = res["groups"].get((method, pose))
                if g:
                    m = g[fld]["mean"]
                    vals += [i[fld] - m for i in res["arrivals"] if i["method"] == method and i["pose"] == pose]
            pooled[(method, fld)] = math.sqrt(sum(v * v for v in vals) / max(1, len(vals) - 2)) if len(vals) > 2 else None
    for method in sorted({i["method"] for i in res["arrivals"]}):
        L.append(f"  {method}: pooled scatter about the per-pose mean (A and B together): tracker {_fmt(pooled.get((method, 'trk')), 4)} deg, reported {_fmt(pooled.get((method, 'rep')), 4)} deg")
    c = res.get("calls") or []
    if c:
        mv = [x for x in c if x.get("kind") == "move_to"]
        if mv:
            L.append("stored-pose moves (SDK): " + ", ".join(f"{x['slot']}:{x['t1'] - x['t0']:.1f}s{'' if x.get('success', True) else '!'}" for x in mv))
    sl = res.get("slots")
    if sl:
        L.append(f"slots: before {sl.get('before')}, stored A={sl.get('A')} B={sl.get('B')}, after clean-up {sl.get('after')}")
    for f in res["flags"]:
        L.append("FLAG: " + f)
    return L


# ------------------------------------------------------------------------------ speeds test
SPEEDS_DEFAULT = (0.05, 0.10, 0.15, 0.20)
SPEEDS_RATE_LIMIT_DPS = 12.0      # abort if the tracker turns faster than this (0.3 s mean); about 5.5 deg/s is expected at 0.2
SPEEDS_RANGE_LIMIT_DEG = 90.0     # abort if the tracker orientation is ever this far from its start orientation
SPEEDS_RATE_WINDOW = 0.3          # s, window of the sliding slope used for ramp and stop timing
SPEEDS_STEADY_SECONDS = 2.0       # steady rate = slope of the angle over the last 2 s of a move (before the stop request)
SPEEDS_BAND_DEG = 0.1             # start latency: the angle has left its standstill value by this much in the commanded direction
SPEEDS_MOVING_DPS = 0.15          # below this steady rate (and < 0.3 deg travelled) a segment counts as "not moving"
README_DPS_PER_10PCT = 2.4        # README.md: about 2.4 deg/s per 10 % speed


def speeds_plan(speeds, seconds, pre_s, settle_s):
    """Phases of the speeds test: pre, then for every speed i: f<i> (+speed), fs<i>, b<i> (-speed), bs<i>."""
    plan = [("pre", pre_s, 0.0)]
    for i, sp in enumerate(speeds, 1):
        plan += [(f"f{i}", seconds, sp), (f"fs{i}", settle_s, 0.0), (f"b{i}", seconds, -sp), (f"bs{i}", settle_s, 0.0)]
    return plan


class SpeedsWatch:
    """Per-sample safety test of the speeds test (see `_run_direction(check=...)`): the platform must stay within
    SPEEDS_RANGE_LIMIT_DEG of its start orientation and must not turn faster than SPEEDS_RATE_LIMIT_DPS."""

    def __init__(self, rate_limit=SPEEDS_RATE_LIMIT_DPS, range_limit=SPEEDS_RANGE_LIMIT_DEG, window=0.3):
        self.rate_limit = rate_limit
        self.range_limit = range_limit
        self.window = window
        self.hist = []
        self.phase = None

    def __call__(self, row, ref, phase, speed, now):
        if ref is None or not row_ok(row):
            return None
        total = total_rotation_deg(quat_mul(quat_from_matrix(mat_from_rows12(row["m"])), quat_conj(ref)))
        if total > self.range_limit:
            return f"the platform is {total:.1f} deg from its start orientation (limit {self.range_limit:g}) during {phase}"
        if phase != self.phase:
            self.phase = phase
            self.hist = []
        self.hist.append((row["t"], total))
        while self.hist and row["t"] - self.hist[0][0] > self.window:
            self.hist.pop(0)
        span = self.hist[-1][0] - self.hist[0][0]
        if len(self.hist) >= 20 and span >= 0.8 * self.window:
            rate = abs(self.hist[-1][1] - self.hist[0][1]) / span
            if rate > self.rate_limit:
                return f"the platform turns at {rate:.1f} deg/s during {phase} (limit {self.rate_limit:g}): stopped"
        return None


def rate_series(ts, vals, win=SPEEDS_RATE_WINDOW):
    """Centred least-squares slope of vals(t) over [t - win/2, t + win/2] at every sample (None with < 5 points)."""
    out = []
    n = len(ts)
    lo = hi = 0
    for i in range(n):
        while ts[lo] < ts[i] - win / 2:
            lo += 1
        while hi < n and ts[hi] <= ts[i] + win / 2:
            hi += 1
        out.append(linfit(ts[lo:hi], vals[lo:hi])["slope"] if hi - lo >= 5 else None)
    return out


def _stand_mean(entries, sgn, relation, avg_s):
    """(tracker, reported) mean over the last avg_s of a standstill phase, both in the direction `sgn` (None if no data)."""
    if not entries:
        return None
    t_end = entries[-1][0]["t"]
    win = [(r, s) for r, s in entries if r["t"] >= t_end - avg_s]
    tr = [sgn * relation * s["angle"] for r, s in win if s is not None]
    hv = [sgn * r["hone_angle"] for r, s in win if r["hone_angle"] is not None]
    if not tr:
        return None
    return {"trk": statistics.fmean(tr), "rep": statistics.fmean(hv) if hv else None}


def _speeds_segment(by, move_ph, before_ph, after_ph, speed, relation, avg_s, steady_s=SPEEDS_STEADY_SECONDS):
    """Numbers of one move (phase `move_ph`) between the standstill `before_ph` and `after_ph`.

    All distances and rates are in the commanded direction (tracker: sign from `relation`; reported: a positive
    joystick speed is taken to increase the reported angle). The rate series is a 0.3 s sliding slope, so ramp and
    stop times are smeared by about +-0.15 s."""
    move, before, after = by.get(move_ph), by.get(before_ph), by.get(after_ph)
    sgn = _sgn(speed)
    b = _stand_mean(before, sgn, relation, avg_s)
    a = _stand_mean(after, sgn, relation, avg_s)
    if not move or b is None or a is None or not sgn:
        return None
    mv = [(r["t"], sgn * relation * s["angle"], None if r["hone_angle"] is None else sgn * r["hone_angle"])
          for r, s in move if s is not None]
    if len(mv) < 20:
        return None
    t_start = move[0][0]["t"]
    t_stop = after[0][0]["t"]
    dur = t_stop - t_start
    out = {"move": move_ph, "speed": speed, "dir": "fwd" if sgn > 0 else "bwd", "seconds": dur,
           "flags": [], "rows": len(move)}
    t_w = t_stop - steady_s if dur >= steady_s + 1.0 else t_start + dur / 2
    win = [x for x in mv if x[0] >= t_w]
    fit = linfit([x[0] for x in win], [x[1] for x in win])
    out["rate"] = fit["slope"]
    half = (t_w + t_stop) / 2
    h1 = linfit([x[0] for x in win if x[0] < half], [x[1] for x in win if x[0] < half])["slope"]
    h2 = linfit([x[0] for x in win if x[0] >= half], [x[1] for x in win if x[0] >= half])["slope"]
    out["rate_drift"] = None if h1 is None or h2 is None else h2 - h1
    rwin = [x for x in win if x[2] is not None]
    out["rate_rep"] = linfit([x[0] for x in rwin], [x[2] for x in rwin])["slope"] if len(rwin) > 10 else None
    last = mv[-1]
    out["d_move"] = last[1] - b["trk"]
    out["coast"] = a["trk"] - last[1]
    out["total"] = a["trk"] - b["trk"]
    if b["rep"] is not None and a["rep"] is not None and last[2] is not None:
        out["d_move_rep"] = last[2] - b["rep"]
        out["coast_rep"] = a["rep"] - last[2]
        out["total_rep"] = a["rep"] - b["rep"]
    else:
        out["d_move_rep"] = out["coast_rep"] = out["total_rep"] = None
    out["gain_total"] = out["total"] / (abs(speed) * dur) if dur > 0 else None      # deg per (speed unit * second)
    out["not_moving"] = (out["rate"] is None or out["rate"] < SPEEDS_MOVING_DPS) and abs(out["total"]) < 0.3
    if out["rate"] is not None and out["rate_drift"] is not None and out["rate"] > 0 and abs(out["rate_drift"]) > 0.05 * out["rate"]:
        out["flags"].append(f"{move_ph}: the steady window is not flat (rate changes by {out['rate_drift']:+.3f} deg/s between its halves)")
    if out["total_rep"] is not None and out["total"] * out["total_rep"] < 0:
        out["flags"].append(f"{move_ph}: tracker and reported angle moved in opposite directions (check --relation)")
    # start latency: first moment the tracker is 0.1 deg away from the standstill value in the commanded direction
    moved = [x[0] for x in mv if x[1] - b["trk"] > SPEEDS_BAND_DEG]
    out["start_latency"] = (moved[0] - t_start) if moved else None
    if out["not_moving"]:
        out["flags"].append(f"{move_ph}: NOT MOVING at joystick {speed:+.3f} (steady rate {_fmt(out['rate'], 3)} deg/s, travel {out['total']:+.3f} deg tracker, "
                            f"{_fmt(out['total_rep'], 3)} deg reported)")
        for k in ("t10", "t90", "dec_start", "halt", "settle", "dead_time", "deficit"):
            out[k] = None
        return out
    # rate series over the move and the following standstill
    seq = [(r["t"], sgn * relation * s["angle"]) for r, s in move + after if s is not None]
    ts = [x[0] for x in seq]
    rs = rate_series(ts, [x[1] for x in seq])
    steady = out["rate"]

    def first(pred, t_from, t_to=None):
        for t, v in zip(ts, rs):
            if v is not None and t >= t_from and (t_to is None or t < t_to) and pred(v):
                return t
        return None
    t10 = first(lambda v: v >= 0.1 * steady, t_start, t_stop)
    t90 = first(lambda v: v >= 0.9 * steady, t_start, t_stop)
    out["t10"] = None if t10 is None else t10 - t_start
    out["t90"] = None if t90 is None else t90 - t_start
    d = first(lambda v: v < 0.9 * steady, t_stop)
    h = first(lambda v: v < 0.1 * steady, t_stop)
    out["dec_start"] = None if d is None else d - t_stop
    out["halt"] = None if h is None else h - t_stop
    outside = [r["t"] for r, s in after if s is not None and abs(sgn * relation * s["angle"] - a["trk"]) > 0.05]
    out["settle"] = (max(outside) - t_stop) if outside else 0.0
    out["dead_time"] = dur - out["d_move"] / steady             # the move behaves like a rectangle of `steady` rate that starts this late
    out["deficit"] = steady * dur - out["d_move"]
    return out


def _speeds_fit(points):
    """Fit rate = intercept + slope * speed through (speed, rate) points (>= 2 different speeds), with the speed at zero rate."""
    pts = [(x, y) for x, y in points if y is not None]
    if len({x for x, _ in pts}) < 2:
        return None
    f = linfit([x for x, _ in pts], [y for _, y in pts])
    f["x_intercept"] = None if not f["slope"] else -f["intercept"] / f["slope"]
    f["per_10pct"] = f["slope"] * 0.1
    return f


def summarize_speeds(rows, meta=None):
    """Numbers of a `speeds` run: phases f<i>/fs<i>/b<i>/bs<i> for every speed i (see `speeds_plan`)."""
    meta = meta or {}
    axis = tuple(meta.get("axis", UP))
    relation = meta.get("relation", -1)
    avg_s = meta.get("avg_seconds", 1.0)
    series = analyse_rows(rows, meta.get("ref_seconds", 0.5), axis)
    by = {}
    for r, s in zip(rows, series):
        by.setdefault(r.get("phase"), []).append((r, s))
    res = {"rows": len(rows), "relation": relation, "flags": [], "segments": [], "avg_seconds": avg_s}
    if not rows:
        return res
    res["duration"] = rows[-1]["t"] - rows[0]["t"]
    i = 1
    prev = "pre"
    while f"f{i}" in by:
        for mph, aph in ((f"f{i}", f"fs{i}"), (f"b{i}", f"bs{i}")):
            ent = by.get(mph)
            speed = ent[0][0].get("cmd") if ent else None
            seg = None if not speed else _speeds_segment(by, mph, prev, aph, speed, relation, avg_s)
            if seg is not None:
                res["segments"].append(seg)
                res["flags"] += seg["flags"]
            prev = aph
        i += 1
    segs = res["segments"]
    moving = [s for s in segs if not s["not_moving"]]
    res["fits"] = {"all": _speeds_fit([(abs(s["speed"]), s["rate"]) for s in moving]),
                   "fwd": _speeds_fit([(abs(s["speed"]), s["rate"]) for s in moving if s["dir"] == "fwd"]),
                   "bwd": _speeds_fit([(abs(s["speed"]), s["rate"]) for s in moving if s["dir"] == "bwd"]),
                   "reported": _speeds_fit([(abs(s["speed"]), s["rate_rep"]) for s in moving])}
    res["asymmetry"] = []
    for sp in sorted({abs(s["speed"]) for s in moving}):
        f = [s["rate"] for s in moving if abs(s["speed"]) == sp and s["dir"] == "fwd"]
        b = [s["rate"] for s in moving if abs(s["speed"]) == sp and s["dir"] == "bwd"]
        if f and b:
            res["asymmetry"].append({"speed": sp, "fwd": f[0], "bwd": b[0], "pct": 100.0 * (f[0] - b[0]) / ((f[0] + b[0]) / 2)})
    res["not_ok_total"] = sum(1 for r in rows if not row_ok(r))
    res["not_ok_in_motion"] = sum(1 for ph, ent in by.items() if ph and ph[0] in "fb" and ph[1:].isdigit() for r, _ in ent if not row_ok(r))
    if res["not_ok_total"]:
        res["flags"].append(f"{res['not_ok_total']} non-OK tracker sample(s) in the run ({res['not_ok_in_motion']} during moves)")
    ev = meta.get("events") or {}
    if ev.get("abort"):
        res["flags"].append("RUN ABORTED: " + ev["abort"])
    calls = ev.get("calls") or []
    drive = [c["t1"] - c["t0"] for c in calls if c["kind"] == "drive"]
    res["calls"] = {"drive_n": len(drive), "drive_median": statistics.median(drive) if drive else None,
                    "drive_max": max(drive) if drive else None,
                    "stops": [c["t1"] - c["t0"] for c in calls if c["kind"] == "stop"]}
    return res


def format_speeds(res):
    L = []
    L.append(f"speeds run: {len(res['segments'])} move(s), duration {_fmt(res.get('duration'), 1)} s; tracker values sign-corrected "
             f"(reported = {res['relation']:+d} * tracker); distances and rates are in the commanded direction; "
             f"standstill = mean of the last {res['avg_seconds']:g} s")
    L.append("steady rate = slope of the tracker angle over the last 2 s of the move; ramp/stop times come from a 0.3 s sliding slope (about +-0.15 s)")
    L.append("rates:  move   joystick  steady trk deg/s  per unit  reported deg/s  drift in window  start latency s  t10% s  t90% s")
    for s in res["segments"]:
        L.append(f"        {s['move']:5s}  {s['speed']:+.3f}   {_fmt(s['rate'], 3):>14s}  {_fmt(None if s['rate'] is None else s['rate'] / abs(s['speed']), 2):>8s}  "
                 f"{_fmt(s['rate_rep'], 3):>14s}  {_fmt(s['rate_drift'], 3):>15s}  {_fmt(s['start_latency'], 2):>15s}  {_fmt(s['t10'], 2):>6s}  {_fmt(s['t90'], 2):>6s}")
    L.append("travel: move   joystick  seconds  at stop request trk  coast trk  total trk  total reported  gain deg/(unit s)  dead time s  deficit deg")
    for s in res["segments"]:
        L.append(f"        {s['move']:5s}  {s['speed']:+.3f}   {s['seconds']:6.2f}  {s['d_move']:19.3f}  {s['coast']:9.3f}  {s['total']:9.3f}  {_fmt(s['total_rep'], 3):>14s}  "
                 f"{_fmt(s['gain_total'], 2):>17s}  {_fmt(s['dead_time'], 2):>11s}  {_fmt(s['deficit'], 3):>11s}")
    L.append("stop:   move   joystick  deceleration starts s  rate < 10% s  tracker within 0.05 deg of rest s  coast reported deg")
    for s in res["segments"]:
        L.append(f"        {s['move']:5s}  {s['speed']:+.3f}   {_fmt(s['dec_start'], 2):>20s}  {_fmt(s['halt'], 2):>12s}  {_fmt(s['settle'], 2):>33s}  {_fmt(s['coast_rep'], 3):>18s}")
    fits = res.get("fits") or {}
    for key, name in (("all", "tracker, both directions"), ("fwd", "tracker, forward (+)"), ("bwd", "tracker, backward (-)"), ("reported", "reported angle, both directions")):
        f = fits.get(key)
        if f:
            L.append(f"fit steady rate = a + b * speed ({name}, {f['n']} points): b = {f['slope']:.3f} deg/s per unit speed ({f['per_10pct']:.3f} deg/s per 10 %), "
                     f"a = {f['intercept']:+.3f} deg/s (zero rate at speed {_fmt(f['x_intercept'], 4)}), residual max {f['max_resid']:.3f} / rms {f['rms_resid']:.3f} deg/s")
    f = fits.get("all")
    if f:
        L.append(f"comparison: README says about {README_DPS_PER_10PCT} deg/s per 10 %; the fit gives {f['per_10pct']:.3f} per 10 % ({f['per_10pct'] / README_DPS_PER_10PCT:.3f} x the README)")
        at_01 = [s["rate"] for s in res["segments"] if abs(abs(s["speed"]) - 0.1) < 1e-9 and not s["not_moving"]]
        if at_01:
            L.append("comparison: steady rate at 0.1 " + ", ".join(f"{v:.3f}" for v in at_01) + " deg/s (Report 25b: 2.6 to 2.9 deg/s)")
    for a in res.get("asymmetry") or []:
        L.append(f"asymmetry at {a['speed']:.2f}: forward {a['fwd']:.3f}, backward {a['bwd']:.3f} deg/s (forward - backward = {a['pct']:+.2f} % of their mean)")
    c = res.get("calls") or {}
    if c.get("drive_n"):
        L.append(f"SDK calls (worker thread): {c['drive_n']} joystick calls, median {_fmt(c['drive_median'], 3)} s, max {_fmt(c['drive_max'], 3)} s; "
                 f"{len(c['stops'])} stop calls: " + ", ".join(f"{d:.2f} s" for d in c["stops"]))
    for f in res["flags"]:
        L.append("FLAG: " + f)
    return L


# ============================================================================== run files
def new_run_paths(command, runs_dir=RUNS_DIR, now=None):
    os.makedirs(runs_dir, exist_ok=True)
    stamp = (now or dt.datetime.now()).strftime("%Y%m%d-%H%M%S")
    base = os.path.join(runs_dir, f"{stamp}_{command}")
    return base + ".csv", base + ".json"


def fmt_cell(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return f"{v:.9g}"
    return str(v)


def row_to_cells(row):
    """Row dict (as produced by the sampler) -> list of CSV cells in CSV_COLUMNS order."""
    m = row["m"]
    cells = [row["t"], row["wall"], int(row["trk_valid"]), int(row["trk_conn"]), int(row["trk_result"]), int(row["trk_new"])]
    cells += list(m) + list(row["av"])
    cells += [row.get("hone_angle"), row.get("hone_updates"), row.get("hone_at"), row.get("hone_activity"),
              None if row.get("hone_moving") is None else int(row["hone_moving"]), row.get("hone_battery"),
              row.get("hone_incline"), None if row.get("hone_connected") is None else int(row["hone_connected"]),
              row.get("phase"), row.get("cmd")]
    out = []
    for i, c in enumerate(cells):
        if isinstance(c, float) and c != c:
            c = None
        # t, wall and hone_at (columns 0, 1 and the HeadONE time) are clock values: keep microseconds
        if c is not None and CSV_COLUMNS[i] in ("t", "wall", "hone_at"):
            out.append(f"{c:.6f}")
        else:
            out.append(fmt_cell(c))
    return out


def _f(s):
    return None if s == "" else float(s)


def load_run(csv_path):
    """Read a run CSV (and its .json) back: returns (rows, meta); rows are dicts with typed fields."""
    rows = []
    with open(csv_path, newline="") as fh:
        for rec in csv.DictReader(fh):
            rows.append({
                "t": float(rec["t"]), "wall": float(rec["wall"]),
                "trk_valid": int(rec["trk_valid"]), "trk_conn": int(rec["trk_conn"]),
                "trk_result": int(rec["trk_result"]), "trk_new": int(rec["trk_new"]),
                "m": [float(rec[f"m{r}{c}"]) for r in range(3) for c in range(4)],
                "av": [float(rec["av_x"]), float(rec["av_y"]), float(rec["av_z"])],
                "hone_angle": _f(rec["hone_angle"]),
                "hone_updates": None if rec["hone_updates"] == "" else int(rec["hone_updates"]),
                "hone_at": _f(rec["hone_at"]),
                "hone_activity": rec["hone_activity"] or None,
                "hone_moving": None if rec["hone_moving"] == "" else int(rec["hone_moving"]),
                "hone_battery": _f(rec["hone_battery"]),
                "hone_incline": _f(rec["hone_incline"]),
                "hone_connected": None if rec["hone_connected"] == "" else int(rec["hone_connected"]),
                "phase": rec.get("phase") or None,                  # absent in logs written before `direction` existed
                "cmd": _f(rec.get("cmd") or ""),
            })
    meta_path = os.path.splitext(csv_path)[0] + ".json"
    meta = {}
    if os.path.exists(meta_path):
        with open(meta_path) as fh:
            meta = json.load(fh)
    return rows, meta


# ============================================================================== hardware
class HardwareError(RuntimeError):
    """A device could not be found or read; the message carries the evidence."""


class Tracker:
    """One VIVE tracker read through OpenVR (Background application: never starts SteamVR)."""

    def __init__(self, serial=DEFAULT_SERIAL):
        self.serial = serial
        self.vr = None
        self.index = None
        self._poses = None
        self._ov = None
        self._last_m = None
        self.found = []

    def connect(self):
        try:
            import openvr
        except ImportError as exc:
            raise HardwareError(f"openvr is not installed in this Python ({sys.executable}): {exc}")
        self._ov = openvr
        try:
            self.vr = openvr.init(openvr.VRApplication_Background)
        except Exception as exc:
            raise HardwareError(f"cannot connect to SteamVR as a background application ({exc}); is SteamVR running?")
        self._poses = (openvr.TrackedDevicePose_t * openvr.k_unMaxTrackedDeviceCount)()
        self.found = []
        for i in range(openvr.k_unMaxTrackedDeviceCount):
            if not self.vr.isTrackedDeviceConnected(i):
                continue
            cls = self.vr.getTrackedDeviceClass(i)
            serial = self.vr.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String)
            serial = serial.decode("utf-8") if isinstance(serial, bytes) else serial
            self.found.append((i, int(cls), serial))
            if cls == openvr.TrackedDeviceClass_GenericTracker and serial == self.serial and self.index is None:
                self.index = i
        if self.index is None:
            seen = "; ".join(f"index {i} class {c} serial {s}" for i, c, s in self.found) or "no device"
            self.close()
            raise HardwareError(f"tracker {self.serial} not found among the connected devices ({seen})")
        return self.index

    def read(self):
        """One pose sample as a dict (flags are raw; nothing is filtered)."""
        ov = self._ov
        self.vr.getDeviceToAbsoluteTrackingPose(ov.TrackingUniverseStanding, 0, self._poses)
        p = self._poses[self.index]
        mm = p.mDeviceToAbsoluteTracking.m
        m = tuple(float(mm[r][c]) for r in range(3) for c in range(4))
        av = p.vAngularVelocity.v
        new = m != self._last_m
        self._last_m = m
        return {"trk_valid": bool(p.bPoseIsValid), "trk_conn": bool(p.bDeviceIsConnected),
                "trk_result": int(p.eTrackingResult), "trk_new": new, "m": m,
                "av": (float(av[0]), float(av[1]), float(av[2]))}

    def close(self):
        if self.vr is not None and self._ov is not None:
            try:
                self._ov.shutdown()
            except Exception:
                pass
        self.vr = None


def choose_axis(axes, requested=None):
    """The HeadONE axis to read and drive: `requested` if it is in the layout, else the layout's single axis.
    (The unit decides pan or tilt at power-on from its orientation, so neither name is baked into the tool.)"""
    if requested is not None and requested not in ("pan", "tilt"):
        raise HardwareError(f"unknown axis {requested!r}: use pan or tilt")
    axes = [str(a) for a in axes] if axes else None
    if axes is None:
        return requested or "tilt"           # layout unknown (old SDK answer): the axis of the earlier sessions
    if requested is not None:
        if requested not in axes:
            raise HardwareError(f"the layout has the axes {axes}, not {requested!r}; nothing was moved")
        return requested
    if len(axes) == 1 and axes[0] in ("pan", "tilt"):
        return axes[0]
    raise HardwareError(f"the layout has the axes {axes}: choose one with --hone-axis; nothing was moved")


class Hone:
    """Read-only access to the HeadONE through the edelkrone SDK: never sends a motion command."""

    def __init__(self, mac=DEFAULT_MAC, timeout=8.0, poll_every=0.25, axis=None):
        self.mac = mac
        self.timeout = timeout
        self.poll_every = poll_every
        self.axis_request = axis      # "pan" or "tilt"; None = the one axis of the layout (the unit decides pan or tilt at power-on)
        self.axis = axis
        self.dev = None
        self.info = None
        self.updates = 0
        self._last_readout = None

    def connect(self):
        try:
            import edelkrone
        except ImportError as exc:
            raise HardwareError(f"the edelkrone SDK is not installed in this Python ({sys.executable}): {exc}")
        try:
            self.dev = edelkrone.connect(mac=self.mac, timeout=self.timeout)
        except Exception as exc:
            raise HardwareError(f"cannot connect to the HeadONE {self.mac}: {type(exc).__name__}: {exc} "
                                "(close the edelkrone phone app; a unit connected elsewhere does not advertise)")
        try:
            self.info = self.dev.info.to_dict()
        except Exception:
            self.info = {"name": str(self.dev.info)}
        try:
            self.axis = choose_axis(self.info.get("axes"), self.axis_request)
        except HardwareError:
            self.close()
            raise
        # status.pose is only refreshed by refresh() or by position polling (disabled by default)
        self.dev.refresh()
        self.dev.poll_position(every=self.poll_every)
        return self.info

    def read(self):
        st = self.dev.status
        readout = getattr(getattr(self.dev, "_session", None), "state", None)
        readout = getattr(readout, "numeric_readout", None)   # a new object for every live position answer
        if readout is not None and readout is not self._last_readout:
            self.updates += 1
            self._last_readout = readout
        activity = None if st.activity is None else st.activity.name
        return {"hone_angle": getattr(st.pose, f"{self.axis}_deg", None), "hone_updates": self.updates, "hone_at": st.at,
                "hone_activity": activity, "hone_moving": None if st.activity is None else st.is_moving,
                "hone_battery": st.battery_percent, "hone_incline": st.tilt_deg,
                "hone_connected": self.dev.is_connected}

    def close(self):
        """Stop the (read-only) position polling and disconnect. No motion command is involved."""
        if self.dev is None:
            return
        try:
            self.dev.poll_position(every=None)
        except Exception:
            pass
        try:
            self.dev.disconnect()
        finally:
            self.dev = None


# ============================================================================== motion safety skeleton
class MotionGuard:
    """Context manager for later motion subcommands (not used by `check`).

    * stops the device in a `finally` before anything else is closed,
    * refuses |speed| > MAX_SPEED and segments longer than MAX_SEGMENT_SECONDS,
    * never swallows exceptions (Ctrl+C included)."""

    def __init__(self, device, max_speed=MAX_SPEED, max_segment=MAX_SEGMENT_SECONDS,
                 clock=time.monotonic, sleep=time.sleep, axis="tilt"):
        self.device = device
        self.axis = axis                      # joystick keyword of the axis being driven (the HeadONE's one axis: pan or tilt)
        self.max_speed = min(max_speed, MAX_SPEED)
        self.max_segment = min(max_segment, MAX_SEGMENT_SECONDS)
        self.clock = clock
        self.sleep = sleep

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.device.move.stop()   # always first; if it raises, that error propagates too
        return False              # exceptions, KeyboardInterrupt included, propagate

    def check_segment(self, speed, seconds):
        if not (0.0 < abs(speed) <= self.max_speed):
            raise ValueError(f"refusing: |speed| must be in (0, {self.max_speed}], got {speed}")
        if not (0.0 < seconds <= self.max_segment):
            raise ValueError(f"refusing: a segment must last in (0, {self.max_segment}] s, got {seconds}")

    def drive(self, speed):
        """One joystick command (to be re-sent about every 0.1 s by the caller); refuses |speed| above the cap."""
        if not (0.0 < abs(speed) <= self.max_speed):
            raise ValueError(f"refusing: |speed| must be in (0, {self.max_speed}], got {speed}")
        self.device.move.joystick(**{self.axis: speed})

    def halt(self):
        self.device.move.stop()

    def segment(self, speed, seconds, on_tick=None, period=0.1):
        """Drive at `speed` for `seconds` (joystick re-sent every `period`), then stop."""
        self.check_segment(speed, seconds)
        end = self.clock() + seconds
        try:
            while self.clock() < end:
                self.device.move.joystick(**{self.axis: speed})
                if on_tick is not None:
                    on_tick()
                self.sleep(period)
        finally:
            self.device.move.stop()


# ============================================================================== commands
def record(tracker, hone, duration, csv_writer, period=TICK_SECONDS, clock=time.perf_counter, sleep=time.sleep,
           progress=None):
    """Sample tracker (+ HeadONE) for `duration` seconds at ~1/period Hz; one CSV row per tick."""
    t0 = clock()
    next_tick = t0
    n = 0
    while True:
        now = clock()
        t = now - t0
        if t > duration:
            break
        row = tracker.read()
        row["t"] = t
        row["wall"] = time.time()
        if hone is not None:
            row.update(hone.read())
        csv_writer.writerow(row_to_cells(row))
        n += 1
        if progress is not None and n % 100 == 0:
            progress(t)
        next_tick += period
        delay = next_tick - clock()
        if delay > 0:
            sleep(delay)
        elif delay < -5 * period:
            next_tick = clock()
    return n


def wait_for_valid_pose(tracker, timeout=15.0, clock=time.monotonic, sleep=time.sleep):
    end = clock() + timeout
    last = None
    while clock() < end:
        last = tracker.read()
        if last["trk_valid"] and last["trk_conn"] and last["trk_result"] == TRACKING_RUNNING_OK:
            return last
        sleep(0.05)
    raise HardwareError(f"tracker {tracker.serial} found but no valid, tracking-OK pose within {timeout:.0f} s "
                        f"(last sample: valid={last and last['trk_valid']}, connected={last and last['trk_conn']}, "
                        f"result={last and last['trk_result']}); switch it on and keep it in view of the base stations")


def versions():
    out = {"python": sys.version.split()[0], "trackcal": 1}
    for name in ("openvr", "edelkrone"):
        try:
            from importlib import metadata
            out[name] = metadata.version(name)
        except Exception:
            out[name] = None
    return out


def cmd_check(args):
    """Read-only measurement with nothing moving. No motion call exists in this code path."""
    tracker = Tracker(args.serial)
    hone = None if args.no_hone else Hone(args.mac, poll_every=args.poll_every, axis=args.hone_axis)
    csv_path, meta_path = new_run_paths("check", args.runs_dir)
    meta = {"command": "check", "started": dt.datetime.now().isoformat(timespec="seconds"), "duration_s": args.duration,
            "serial": args.serial, "mac": None if hone is None else args.mac, "ref_seconds": args.ref_seconds,
            "axis": list(args.axis), "tick_s": TICK_SECONDS, "poll_position_every_s": None if hone is None else args.poll_every,
            "versions": versions(), "csv": os.path.basename(csv_path)}
    try:
        tracker.connect()
        print(f"tracker {args.serial}: found at device index {tracker.index}")
        if hone is not None:
            meta["hone_info"] = hone.connect()
            meta["hone_axis"] = hone.axis
            print(f"HeadONE: {meta['hone_info'].get('name')} {meta['hone_info'].get('mac')} firmware "
                  f"{meta['hone_info'].get('firmware')} layout {meta['hone_info'].get('layout')}, axis used: {hone.axis}")
        wait_for_valid_pose(tracker)
        print(f"recording {args.duration:.0f} s, nothing is moved ...")
        with open(csv_path, "w", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(CSV_COLUMNS)
            rows = record(tracker, hone, args.duration, writer)
        meta["rows"] = rows
        meta["finished"] = dt.datetime.now().isoformat(timespec="seconds")
    finally:
        if hone is not None:
            hone.close()
        tracker.close()
        with open(meta_path, "w") as fh:
            json.dump(meta, fh, indent=2)
    loaded, meta2 = load_run(csv_path)
    print()
    print(f"log: {csv_path}")
    for line in format_check(summarize_check(loaded, meta2)):
        print(line)
    return 0


NO_MOTION_SECONDS = 1.5       # direction test: abort if neither the tracker nor the HeadONE moved this long after the start
NO_MOTION_DEGREES = 0.3
LOST_SAMPLES_LIMIT = 20       # direction test: abort after this many consecutive non-OK tracker samples in a move


class DriveWorker:
    """Sends the joystick/stop commands from its own thread, so that sampling never waits for the device.

    The SDK's joystick() and stop() block until the device answers (measured: about 0.24 s per joystick
    call and about 1 s for stop()). While a speed is set the thread repeats joystick(<axis>=speed) back to
    back (at least `period` apart); halt() makes it send one stop() and then stay idle. Every call is
    logged with start and end time; an exception ends the thread and is kept in `.error`."""

    def __init__(self, guard, clock=time.perf_counter, period=0.1):
        import threading
        self._guard = guard
        self._clock = clock
        self._period = period
        self._cv = threading.Condition()
        self._speed = 0.0
        self._stop_requested = False
        self._quit = False
        self.error = None
        self.log = []
        self._thread = threading.Thread(target=self._run, name="drive-worker", daemon=True)
        self._thread.start()

    def set_speed(self, speed):
        with self._cv:
            self._speed = speed
            self._stop_requested = False
            self._cv.notify_all()

    def halt(self):
        with self._cv:
            self._speed = 0.0
            self._stop_requested = True
            self._cv.notify_all()

    def tick(self, now):
        """Nothing to do: the thread repeats the command itself."""

    def close(self, timeout=10.0):
        """Stop repeating (no new joystick command after this) and wait for a call that is in flight."""
        with self._cv:
            self._speed = 0.0
            self._quit = True
            self._cv.notify_all()
        self._thread.join(timeout)

    def _run(self):
        while True:
            with self._cv:
                while not (self._quit or self._stop_requested or self._speed != 0.0):
                    self._cv.wait(0.05)
                if self._quit:
                    return
                if self._stop_requested:
                    self._stop_requested = False
                    kind, spd = "stop", 0.0
                else:
                    kind, spd = "drive", self._speed
            t0 = self._clock()
            try:
                if kind == "stop":
                    self._guard.halt()
                else:
                    self._guard.drive(spd)
            except BaseException as exc:      # kept for the main loop, which aborts the run
                self.error = exc
                return
            t1 = self._clock()
            self.log.append({"kind": kind, "speed": spd, "t0": t0, "t1": t1})
            if kind == "drive" and t1 - t0 < self._period:
                time.sleep(self._period - (t1 - t0))


class SyncWorker:
    """Same interface as DriveWorker but runs the commands in the caller's thread (used by the tests with a
    fake clock). `tick()` re-sends the joystick command every `period`."""

    def __init__(self, guard, clock=time.perf_counter, period=0.1):
        self._guard = guard
        self._clock = clock
        self._period = period
        self._speed = 0.0
        self._last = -1e9
        self.error = None
        self.log = []

    def _do(self, kind, spd):
        t0 = self._clock()
        try:
            self._guard.halt() if kind == "stop" else self._guard.drive(spd)
        except Exception as exc:
            self.error = exc
        self.log.append({"kind": kind, "speed": spd, "t0": t0, "t1": self._clock()})

    def set_speed(self, speed):
        self._speed = speed
        self._do("drive", speed)
        self._last = self._clock()

    def halt(self):
        self._speed = 0.0
        self._do("stop", 0.0)

    def tick(self, now):
        if self._speed and now - self._last >= self._period and self.error is None:
            self._do("drive", self._speed)
            self._last = now

    def close(self, timeout=None):
        self._speed = 0.0


def run_direction(tracker, hone, guard, writer, speed, seconds, pre_s, settle_s, ref_seconds=0.5, axis=UP,
                  worker_factory=None, **kw):
    """Run the direction plan with the joystick commands sent from a worker thread (see `_run_direction`).

    Returns the events dict (segments, stop requests, every SDK call with its start/end time, abort reason)."""
    worker = (worker_factory or DriveWorker)(guard)
    try:
        events = _run_direction(tracker, hone, guard, writer, speed, seconds, pre_s, settle_s, ref_seconds, axis,
                                worker=worker, **kw)
    finally:
        worker.close()
    base = events.get("clock_t0", 0.0)
    events["calls"] = [dict(c, t0=c["t0"] - base, t1=c["t1"] - base) for c in worker.log]   # seconds since the run's t=0
    if worker.error is not None and not events.get("abort"):
        events["abort"] = f"joystick command failed: {worker.error!r}"
    return events


def _run_direction(tracker, hone, guard, writer, speed, seconds, pre_s, settle_s, ref_seconds, axis, worker,
                   clock=time.perf_counter, sleep=time.sleep, period=TICK_SECONDS, log=print, plan=None, check=None):
    """Standstill, move at +speed, standstill, move at -speed, standstill, recording every tick.

    The stop command is sent at the start of each standstill phase after a move (and by the guard on any exit).
    Aborts (stop, then a short standstill recording, no further moves) if the HeadONE is not idle at the start,
    nothing moves after NO_MOTION_SECONDS, tracking is lost, or the HeadONE disconnects. Returns the events dict.

    `plan` (the `speeds` test) replaces the five fixed phases by a list of (phase, seconds, speed); the no-motion
    abort then does not apply (it only looks at a phase called "move1"). `check(row, ref, phase, speed, now)` is an
    extra per-sample safety test during a move; it returns an abort reason or None."""
    if plan is None:
        plan = [("pre", pre_s, 0.0), ("move1", seconds, speed), ("settle1", settle_s, 0.0),
                ("move2", seconds, -speed), ("settle2", settle_s, 0.0)]
    for _, dur, sp in plan:
        if sp:
            guard.check_segment(sp, dur)          # refuse before anything moves
    axis = vunit(axis)
    first = hone.read()
    if first["hone_activity"] != "IDLE":
        raise HardwareError(f"the HeadONE is not idle at the start (activity {first['hone_activity']}); nothing was moved")
    rows = []
    events = {"segments": [], "stops": [], "abort": None}
    t0 = clock()
    events["clock_t0"] = t0

    def sample(phase, cmd):
        row = tracker.read()
        row.update(hone.read())
        row["t"] = clock() - t0
        row["wall"] = time.time()
        row["phase"] = phase
        row["cmd"] = cmd
        writer.writerow(row_to_cells(row))
        rows.append(row)
        return row

    ref = None
    pre_hone = None
    idx = 0
    while idx < len(plan):
        phase, dur, sp = plan[idx]
        if sp == 0.0 and phase != "pre":
            worker.halt()                          # stop requested before the first row of the standstill (sent by the worker thread)
            events["stops"].append(clock() - t0)
        log(f"  phase {phase}: {'joystick %+.3f' % sp if sp else 'standstill'} for {dur:.1f} s")
        seg = {"phase": phase, "start": clock() - t0, "speed": sp}
        seg_start = clock()
        next_tick = seg_start
        lost_run = 0
        checked = False
        abort = None
        if sp:
            events.setdefault("starts", []).append({"phase": phase, "t": seg_start - t0, "speed": sp})
            worker.set_speed(sp)
        while clock() - seg_start < dur:
            now = clock()
            worker.tick(now)
            row = sample(phase, sp)
            if sp:
                lost_run = 0 if row_ok(row) else lost_run + 1
                if worker.error is not None:
                    abort = f"joystick command failed during {phase}: {worker.error!r}"
                elif lost_run >= LOST_SAMPLES_LIMIT:
                    abort = f"tracking lost: {lost_run} consecutive non-OK tracker samples during {phase}"
                elif row["hone_connected"] is not None and not row["hone_connected"]:
                    abort = f"the HeadONE disconnected during {phase}"
                elif check is not None and (reason := check(row, ref, phase, sp, now)):
                    abort = reason
                elif phase == "move1" and not checked and now - seg_start >= NO_MOTION_SECONDS and ref is not None:
                    checked = True
                    rel = quat_mul(quat_from_matrix(mat_from_rows12(row["m"])), quat_conj(ref)) if row_ok(row) else None
                    tr_moved = 0.0 if rel is None else total_rotation_deg(rel)
                    ho_moved = 0.0 if row["hone_angle"] is None or pre_hone is None else abs(row["hone_angle"] - pre_hone)
                    if tr_moved < NO_MOTION_DEGREES and ho_moved < NO_MOTION_DEGREES:
                        abort = (f"no motion {NO_MOTION_SECONDS} s after the start of {phase} at joystick {sp:+.3f}: tracker rotated "
                                 f"{tr_moved:.3f} deg, HeadONE reported {ho_moved:.3f} deg")
            if abort:
                break
            next_tick += period
            delay = next_tick - clock()
            if delay > 0:
                sleep(delay)
            elif delay < -5 * period:
                next_tick = clock()
        seg["end"] = clock() - t0
        events["segments"].append(seg)
        if phase == "pre":
            ref = reference_quat(rows, ref_seconds)
            hv = [r["hone_angle"] for r in rows if r["hone_angle"] is not None]
            pre_hone = statistics.fmean(hv) if hv else None
        if abort:
            events["abort"] = abort
            log(f"  ABORT: {abort}")
            if worker.error is not None:
                guard.halt()                       # the worker thread has died: send the stop from here, now
            else:
                worker.halt()
            events["stops"].append(clock() - t0)
            seg = {"phase": "abort", "start": clock() - t0, "speed": 0.0}
            seg_start = clock()
            next_tick = seg_start
            while clock() - seg_start < settle_s:
                sample("abort", 0.0)
                next_tick += period
                delay = next_tick - clock()
                if delay > 0:
                    sleep(delay)
            seg["end"] = clock() - t0
            events["segments"].append(seg)
            break
        idx += 1
    return events


def cmd_direction(args):
    """Move the HeadONE at +speed and -speed for `seconds` each and measure the direction with the tracker."""
    guard_check = MotionGuard(None)
    guard_check.check_segment(args.speed, args.seconds)       # refuses (ValueError) before any connection is made
    tracker = Tracker(args.serial)
    hone = Hone(args.mac, poll_every=args.poll_every, axis=args.hone_axis)
    csv_path, meta_path = new_run_paths("direction", args.runs_dir)
    meta = {"command": "direction", "started": dt.datetime.now().isoformat(timespec="seconds"),
            "serial": args.serial, "mac": args.mac, "ref_seconds": args.ref_seconds, "avg_seconds": args.avg_seconds,
            "axis": list(args.axis), "tick_s": TICK_SECONDS, "poll_position_every_s": args.poll_every,
            "speed": args.speed, "seconds": args.seconds, "pre_s": args.pre_s, "settle_s": args.settle_s,
            "caps": {"max_speed": MAX_SPEED, "max_segment_s": MAX_SEGMENT_SECONDS},
            "versions": versions(), "csv": os.path.basename(csv_path)}
    events = None
    error = None
    try:
        tracker.connect()
        print(f"tracker {args.serial}: found at device index {tracker.index}")
        meta["hone_info"] = hone.connect()
        meta["hone_axis"] = hone.axis
        print(f"HeadONE: {meta['hone_info'].get('name')} {meta['hone_info'].get('mac')} firmware "
              f"{meta['hone_info'].get('firmware')} layout {meta['hone_info'].get('layout')}, axis used: {hone.axis}")
        wait_for_valid_pose(tracker)
        print(f"direction test: +{args.speed} for {args.seconds} s, then -{args.speed} for {args.seconds} s; "
              f"watch the unit, Ctrl+C or the unit's stop button stops it")
        with open(csv_path, "w", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(CSV_COLUMNS)
            with MotionGuard(hone.dev, axis=hone.axis) as guard:
                events = run_direction(tracker, hone, guard, writer, args.speed, args.seconds, args.pre_s, args.settle_s,
                                       args.ref_seconds, args.axis)
        meta["events"] = events
        meta["finished"] = dt.datetime.now().isoformat(timespec="seconds")
    except BaseException as exc:
        error = f"{type(exc).__name__}: {exc}"
        meta["error"] = error
        raise
    finally:
        hone.close()
        tracker.close()
        with open(meta_path, "w") as fh:
            json.dump(meta, fh, indent=2)
    loaded, meta2 = load_run(csv_path)
    print()
    print(f"log: {csv_path}")
    for line in format_direction(summarize_direction(loaded, meta2)):
        print(line)
    if events and events.get("abort"):
        print(f"RUN ABORTED: {events['abort']}", file=sys.stderr)
        return 1
    return 0


STEPS_MAX_SPEED = 0.1             # speed cap of the steps test (lower than the global 0.2)
STEPS_MIN_SPEED = 0.03            # lowest speed of the closed loop (as in goto.py)
STEPS_STALL_SECONDS = 3.0
STEPS_REST_DRIFT_DEG = 0.03       # standstill: the two halves of the last STEPS_REST_SECONDS differ by less than this (mean angle)
STEPS_REST_MAX_RANGE_DEG = 0.15   # ... and the angle stays within this range (the tracker's own noise is 0.03 to 0.05 deg peak-to-peak)
STEPS_REST_SECONDS = 0.5
STEPS_REST_TIMEOUT = 8.0
STEPS_WRONG_WAY_DEG = 2.0         # abort if, 3 s into a leg, the reported angle went this far the wrong way
STEPS_RANGE_LIMIT_DEG = 400.0     # abort if the reported angle is ever this far from its start


def at_rest(values, drift_deg=STEPS_REST_DRIFT_DEG, max_range_deg=STEPS_REST_MAX_RANGE_DEG, min_n=40):
    """Standstill test on the recent tracker angles (about 0.5 s): the mean of the second half differs from the mean
    of the first half by less than `drift_deg` and the whole window stays within `max_range_deg`. (A plain
    peak-to-peak limit of 0.03 deg is below the tracker's own noise and never fired once: run 20261201-220104.)"""
    n = len(values)
    if n < min_n:
        return False
    h = n // 2
    return (abs(statistics.fmean(values[h:]) - statistics.fmean(values[:h])) < drift_deg
            and max(values) - min(values) < max_range_deg)


def make_targets(step_deg, turns):
    """Forward stops step, 2*step, ... (turns*360) relative to the start, then back down to 0."""
    n = int(round(360.0 * turns / step_deg))
    fwd = [{"idx": k, "dir": "fwd", "target": k * step_deg} for k in range(1, n + 1)]
    back = [{"idx": n + j, "dir": "back", "target": (n - j) * step_deg} for j in range(1, n + 1)]
    return fwd + back


def run_steps(tracker, hone, guard, writer, targets, max_speed, tol, pre_s, avg_s, ref_seconds=0.5, axis=UP,
              worker_factory=None, **kw):
    """Closed-loop run through `targets` (see make_targets) with the commands sent from a worker thread."""
    worker = (worker_factory or DriveWorker)(guard)
    try:
        events = _run_steps(tracker, hone, guard, writer, targets, max_speed, tol, pre_s, avg_s, ref_seconds, axis,
                            worker=worker, **kw)
    finally:
        worker.close()
    base = events.get("clock_t0", 0.0)
    events["calls"] = [dict(c, t0=c["t0"] - base, t1=c["t1"] - base) for c in worker.log]
    if worker.error is not None and not events.get("abort"):
        events["abort"] = f"joystick command failed: {worker.error!r}"
    return events


ALIGN_PRE_S = 1.5                 # steps --align-grid: standstill recorded before the alignment move
ALIGN_MAX_DEG = 30.0              # the alignment move must be shorter than this


def _run_steps(tracker, hone, guard, writer, targets, max_speed, tol, pre_s, avg_s, ref_seconds, axis, worker,
               clock=time.perf_counter, sleep=time.sleep, period=TICK_SECONDS, log=print, align=None, drive_sign=1):
    import collections
    axis = vunit(axis)
    guard.check_segment(max_speed, MAX_SEGMENT_SECONDS)        # refuse before anything moves
    first = hone.read()
    if first["hone_activity"] != "IDLE":
        raise HardwareError(f"the HeadONE is not idle at the start (activity {first['hone_activity']}); nothing was moved")
    rows = []
    events = {"segments": [], "stops": [], "legs": [], "abort": None}
    t0 = clock()
    events["clock_t0"] = t0
    live = {"ref": None, "last": None, "angle": None}
    hist = collections.deque()

    def sample(phase, cmd):
        row = tracker.read()
        row.update(hone.read())
        row["t"] = clock() - t0
        row["wall"] = time.time()
        row["phase"] = phase
        row["cmd"] = cmd
        writer.writerow(row_to_cells(row))
        rows.append(row)
        if live["ref"] is not None and row_ok(row):
            rel = quat_mul(quat_from_matrix(mat_from_rows12(row["m"])), quat_conj(live["ref"]))
            w = twist_deg(rel, axis)
            live["angle"] = w if live["last"] is None else live["angle"] + wrap_deg(w - live["last"])
            live["last"] = w
            hist.append((row["t"], live["angle"]))
            while hist and hist[0][0] < row["t"] - STEPS_REST_SECONDS - 0.1:
                hist.popleft()
        return row

    def pace(next_tick):
        next_tick += period
        delay = next_tick - clock()
        if delay > 0:
            sleep(delay)
        elif delay < -5 * period:
            next_tick = clock()
        return next_tick

    def abort_run(reason):
        events["abort"] = reason
        log(f"  ABORT: {reason}")
        if worker.error is not None:
            guard.halt()
        else:
            worker.halt()
        events["stops"].append(clock() - t0)
        seg = {"phase": "abort", "start": clock() - t0, "speed": 0.0}
        start = clock()
        nt = start
        while clock() - start < 4.0:
            sample("abort", 0.0)
            nt = pace(nt)
        seg["end"] = clock() - t0
        events["segments"].append(seg)
        return events

    def standstill(phase, seconds):
        log(f"  phase {phase}: standstill for {seconds:.1f} s")
        seg = {"phase": phase, "start": clock() - t0, "speed": 0.0}
        start = clock()
        nt = start
        while clock() - start < seconds:
            sample(phase, 0.0)
            nt = pace(nt)
        seg["end"] = clock() - t0
        events["segments"].append(seg)

    def goto_stop(idx, phase, stop_phase, target_abs, label, a0, align=False):
        """Closed-loop leg to the reported angle `target_abs` (stop within `tol`), stop, wait for standstill and record
        `avg_s` of it. Returns None, or the events dict of an aborted run."""
        rep = rows[-1]["hone_angle"]
        err = target_abs - rep
        leg = {"idx": idx, "target_abs": target_abs, "t_start": clock() - t0}
        if abs(err) > tol:
            dsign = 1 if err > 0 else -1
            log(f"  {phase}: to {label} (reported {target_abs:.2f}), now {rep:.2f}")
            seg_start = clock()
            nt = seg_start
            cmd = 0.0
            rep_start = rep
            last_rep, last_change = rep, seg_start
            lost_run = 0
            prev_rep = rep
            while True:
                now = clock()
                worker.tick(now)
                row = sample(phase, cmd)
                rep = row["hone_angle"]
                jumped = abs(rep - prev_rep) > 180.0
                prev_rep = rep
                lost_run = 0 if row_ok(row) else lost_run + 1
                reason = None
                if jumped:
                    reason = f"{phase}: the reported angle jumped by more than 180 deg in one reading (wrap?) to {rep:.2f}"
                elif worker.error is not None:
                    reason = f"joystick command failed during {phase}: {worker.error!r}"
                elif lost_run >= LOST_SAMPLES_LIMIT:
                    reason = f"tracking lost: {lost_run} consecutive non-OK tracker samples during {phase}"
                elif row["hone_connected"] is not None and not row["hone_connected"]:
                    reason = f"the HeadONE disconnected during {phase}"
                elif now - seg_start >= MAX_SEGMENT_SECONDS:
                    reason = f"{phase} did not reach the target within {MAX_SEGMENT_SECONDS:.0f} s (reported {rep:.2f}, target {target_abs:.2f})"
                elif abs(rep - a0) > STEPS_RANGE_LIMIT_DEG:
                    reason = f"the reported angle is {rep - a0:+.1f} deg from its start (limit {STEPS_RANGE_LIMIT_DEG:.0f})"
                elif now - seg_start >= 3.0 and (rep - rep_start) * dsign < -STEPS_WRONG_WAY_DEG:
                    reason = f"{phase}: the reported angle went the wrong way ({rep - rep_start:+.2f} deg since the start of the leg)"
                else:
                    if abs(rep - last_rep) > 0.2:
                        last_rep, last_change = rep, now
                    elif now - last_change > STEPS_STALL_SECONDS:
                        reason = (f"{phase}: the reported angle has not changed for {STEPS_STALL_SECONDS:.0f} s while driving "
                                  f"(limit or blocked?) at {rep:.2f}")
                if reason:
                    events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": cmd})
                    return abort_run(reason)
                err = target_abs - rep
                if (1 if err > 0 else -1) != dsign or abs(err) <= tol:
                    break
                # drive_sign: +1 if a positive joystick raises the reported angle, -1 if it lowers it (measured by `direction`)
                speed = drive_sign * dsign * max(STEPS_MIN_SPEED, min(max_speed, abs(err) / 60.0))
                if abs(speed - cmd) > 0.004:
                    worker.set_speed(speed)
                    cmd = speed
                nt = pace(nt)
            events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": cmd})
        leg["t_stop_request"] = clock() - t0
        leg["reported_at_stop_request"] = rows[-1]["hone_angle"]
        if align:
            events["align"] = leg
        else:
            events["legs"].append(leg)
        # stop and wait for standstill (tracker), then keep recording avg_s of standstill
        worker.halt()
        events["stops"].append(clock() - t0)
        phase = stop_phase
        seg_start = clock()
        nt = seg_start
        rest_since = None
        while True:
            now = clock()
            row = sample(phase, 0.0)
            reason = None
            if worker.error is not None:
                reason = f"joystick command failed during {phase}: {worker.error!r}"
            elif row["hone_connected"] is not None and not row["hone_connected"]:
                reason = f"the HeadONE disconnected during {phase}"
            elif now - seg_start > STEPS_REST_TIMEOUT:
                reason = f"{phase}: the platform did not come to rest within {STEPS_REST_TIMEOUT:.0f} s"
            if reason:
                events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": 0.0})
                return abort_run(reason)
            if now - seg_start >= 1.2 and len(hist) >= 40:
                recent = [v for tt, v in hist if tt >= row["t"] - STEPS_REST_SECONDS]
                if at_rest(recent):
                    rest_since = rest_since if rest_since is not None else now
                else:
                    rest_since = None
            if rest_since is not None and now - rest_since >= avg_s:
                break
            nt = pace(nt)
        events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": 0.0})
        leg["t_rest"] = (rest_since - t0) if rest_since is not None else None
        return None

    if align:
        standstill("alignpre", ALIGN_PRE_S)
        live["ref"] = reference_quat(rows, ref_seconds)
        t_end = rows[-1]["t"]
        rep0 = statistics.fmean(r["hone_angle"] for r in rows if r["t"] >= t_end - 1.0 and r["hone_angle"] is not None)
        target = align["grid"] + round((rep0 - align["grid"]) / align["mod"]) * align["mod"]
        events["align_plan"] = {"grid": align["grid"], "mod": align["mod"], "reported_before": rep0, "target": target, "delta": target - rep0}
        if abs(target - rep0) >= ALIGN_MAX_DEG:
            raise HardwareError(f"the alignment move would be {target - rep0:+.2f} deg (limit {ALIGN_MAX_DEG:g}); nothing was moved")
        log(f"  alignment: reported {rep0:.3f}, grid {align['grid']:g} mod {align['mod']:g} -> target {target:.3f} ({target - rep0:+.2f} deg)")
        out = goto_stop(0, "align", "alignstop", target, f"grid angle {target:.2f}", rep0, align=True)
        if out is not None:
            return out

    # standstill at the start: reference orientation and the start of the reported angle
    standstill("pre", pre_s)
    live["ref"] = reference_quat(rows, ref_seconds)
    t_end = rows[-1]["t"]
    a0 = statistics.fmean(r["hone_angle"] for r in rows if r["t"] >= t_end - avg_s and r["hone_angle"] is not None)
    events["start_reported"] = a0

    for tgt in targets:
        idx = tgt["idx"]
        out = goto_stop(idx, f"leg{idx:02d}", f"stop{idx:02d}", a0 + tgt["target"], f"{tgt['target']:.1f} deg", a0)
        if out is not None:
            return out
    return events


def cmd_steps(args):
    """Closed-loop run: 0 -> 360 deg in steps and back, <= 0.1 speed, standstill at each stop."""
    if not (STEPS_MIN_SPEED <= args.max_speed <= STEPS_MAX_SPEED):
        raise ValueError(f"refusing: --max-speed must be in [{STEPS_MIN_SPEED}, {STEPS_MAX_SPEED}] for the steps test, got {args.max_speed}")
    MotionGuard(None, max_speed=STEPS_MAX_SPEED).check_segment(args.max_speed, MAX_SEGMENT_SECONDS)
    if not (5.0 <= args.step <= 90.0) or not (0.0 < args.turns <= 2.0) or abs(360.0 * args.turns / args.step - round(360.0 * args.turns / args.step)) > 1e-9:
        raise ValueError("refusing: --step must be in [5, 90] and 360*turns/step a whole number (turns in (0, 2])")
    align = None
    if args.align_grid is not None:
        if not (5.0 <= args.align_mod <= 60.0):
            raise ValueError("refusing: --align-mod must be in [5, 60] degrees (the alignment move is at most half of it, always < 30)")
        align = {"grid": args.align_grid, "mod": args.align_mod}
    targets = make_targets(args.step, args.turns)
    tracker = Tracker(args.serial)
    hone = Hone(args.mac, poll_every=args.poll_every, axis=args.hone_axis)
    csv_path, meta_path = new_run_paths("steps", args.runs_dir)
    meta = {"command": "steps", "started": dt.datetime.now().isoformat(timespec="seconds"),
            "serial": args.serial, "mac": args.mac, "ref_seconds": args.ref_seconds, "avg_seconds": args.avg_seconds,
            "axis": list(args.axis), "tick_s": TICK_SECONDS, "poll_position_every_s": args.poll_every,
            "step": args.step, "turns": args.turns, "max_speed": args.max_speed, "tol": args.tol, "pre_s": args.pre_s,
            "relation": args.relation, "drive_sign": args.drive_sign, "targets": targets, "align": align,
            "caps": {"max_speed": STEPS_MAX_SPEED, "max_segment_s": MAX_SEGMENT_SECONDS},
            "versions": versions(), "csv": os.path.basename(csv_path)}
    events = None
    try:
        tracker.connect()
        print(f"tracker {args.serial}: found at device index {tracker.index}")
        meta["hone_info"] = hone.connect()
        meta["hone_axis"] = hone.axis
        print(f"HeadONE: {meta['hone_info'].get('name')} {meta['hone_info'].get('mac')} firmware "
              f"{meta['hone_info'].get('firmware')} layout {meta['hone_info'].get('layout')}, axis used: {hone.axis}")
        wait_for_valid_pose(tracker)
        print(f"steps test: {len(targets)} stops ({args.step:g} deg steps, {args.turns:g} turn forward then back), speed <= {args.max_speed}; "
              + ("" if align is None else f"first one alignment move to the reported-angle grid {align['grid']:g} mod {align['mod']:g} (< {ALIGN_MAX_DEG:g} deg); ")
              + "watch the unit, Ctrl+C or the unit's stop button stops it")
        with open(csv_path, "w", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(CSV_COLUMNS)
            with MotionGuard(hone.dev, max_speed=STEPS_MAX_SPEED, axis=hone.axis) as guard:
                events = run_steps(tracker, hone, guard, writer, targets, args.max_speed, args.tol, args.pre_s, args.avg_seconds,
                                   args.ref_seconds, args.axis, align=align, drive_sign=args.drive_sign)
        meta["events"] = events
        meta["finished"] = dt.datetime.now().isoformat(timespec="seconds")
    except BaseException as exc:
        meta["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        hone.close()
        tracker.close()
        with open(meta_path, "w") as fh:
            json.dump(meta, fh, indent=2)
    loaded, meta2 = load_run(csv_path)
    print()
    print(f"log: {csv_path}")
    for line in format_steps(summarize_steps(loaded, meta2)):
        print(line)
    if events and events.get("abort"):
        print(f"RUN ABORTED: {events['abort']}", file=sys.stderr)
        return 1
    return 0


POSE_RATE_LIMIT_DPS = 8.0         # repeat test: a stored-pose move faster than this (tracker, 0.3 s mean) is stopped
POSE_MOVE_TIMEOUT = 60.0
POSE_MAX_SPEED = 0.2              # MoveStyle speed cap of the repeat test
POSE_SLOTS = 16                   # the protocol carries 16 slots on a head; the firmware decides how many it stores


class ThreadMove:
    """`poses.move_to(slot, chain=False, style=...)` in a thread, so that sampling goes on while it blocks."""

    def __init__(self, dev, slot, style, timeout, clock=time.perf_counter):
        import threading
        self._dev, self._slot, self._style, self._timeout, self._clock = dev, slot, style, timeout, clock
        self.outcome = None
        self.error = None
        self.t0 = self.t1 = None
        self._thread = threading.Thread(target=self._run, name="move-to", daemon=True)
        self._thread.start()

    def _run(self):
        self.t0 = self._clock()
        try:
            self.outcome = self._dev.poses.move_to(self._slot, chain=False, style=self._style, timeout=self._timeout)
        except BaseException as exc:
            self.error = exc
        self.t1 = self._clock()

    def done(self):
        return not self._thread.is_alive()

    def join(self, timeout=None):
        self._thread.join(timeout)


def run_repeat(tracker, hone, guard, writer, delta, round_trips, max_speed, tol, pre_s, avg_s, pose_speed, pose_accel,
               ref_seconds=0.5, axis=UP, worker_factory=None, start_move=None, **kw):
    """Store poses A (here) and B (A + delta), then 2*round_trips arrivals by stored-pose moves and by the goto loop.

    The stored slots are cleared in a finally path (after the platform has been stopped), whatever happens."""
    worker = (worker_factory or DriveWorker)(guard)
    events = {"segments": [], "stops": [], "abort": None, "calls": [], "stored_slots": [], "slots": {}, "arrivals": []}
    state = {"handle": None}
    try:
        _run_repeat(tracker, hone, guard, writer, delta, round_trips, max_speed, tol, pre_s, avg_s, pose_speed, pose_accel,
                    ref_seconds, axis, worker, start_move or ThreadMove, events, state, **kw)
    finally:
        worker.close()
        try:
            guard.halt()                   # the platform is stopped before anything else is sent
        except Exception as exc:
            events["halt_error"] = repr(exc)
        if state["handle"] is not None:
            state["handle"].join(15.0)
        _cleanup_poses(hone, events)
    base = events.get("clock_t0", 0.0)
    events["calls"] = events["calls"] + [dict(c, t0=c["t0"] - base, t1=c["t1"] - base) for c in worker.log]
    if worker.error is not None and not events.get("abort"):
        events["abort"] = f"joystick command failed: {worker.error!r}"
    return events


def _cleanup_poses(hone, events):
    """Clear exactly the slots this run stored, then record the list of stored slots."""
    slots = events["slots"]
    try:
        poses = hone.dev.poses
        for s in list(events["stored_slots"]):
            poses.clear(s)
            events["stored_slots"].remove(s)
        slots["after"] = list(poses.stored)
    except BaseException as exc:
        events["cleanup_error"] = repr(exc)
        try:
            slots["after"] = list(hone.dev.poses.stored)
        except Exception:
            pass


def _run_repeat(tracker, hone, guard, writer, delta, round_trips, max_speed, tol, pre_s, avg_s, pose_speed, pose_accel,
                ref_seconds, axis, worker, start_move, events, state,
                clock=time.perf_counter, sleep=time.sleep, period=TICK_SECONDS, log=print):
    import collections
    axis = vunit(axis)
    guard.check_segment(max_speed, MAX_SEGMENT_SECONDS)
    if not (0.0 < pose_speed <= POSE_MAX_SPEED and 0.0 <= pose_accel <= 1.0):
        raise ValueError(f"refusing: the stored-pose speed must be in (0, {POSE_MAX_SPEED}] and acceleration in [0, 1]")
    first = hone.read()
    if first["hone_activity"] != "IDLE":
        raise HardwareError(f"the HeadONE is not idle at the start (activity {first['hone_activity']}); nothing was moved")
    poses = hone.dev.poses
    before = list(poses.stored)
    events["slots"]["before"] = before
    free = [s for s in range(POSE_SLOTS - 1) if s not in before and s + 1 not in before]
    if not free:
        raise HardwareError(f"no two consecutive free pose slots (stored slots: {before}); nothing was stored or moved")
    slot_a, slot_b = free[0], free[0] + 1
    events["slots"]["A"], events["slots"]["B"] = slot_a, slot_b
    try:
        from edelkrone import MoveStyle
        style = MoveStyle(speed=pose_speed, acceleration=pose_accel)
    except ImportError:                      # tests without the SDK installed
        style = types_style(pose_speed, pose_accel)
    rows = []
    t0 = clock()
    events["clock_t0"] = t0
    live = {"ref": None, "last": None, "angle": None}
    hist = collections.deque()

    def sample(phase, cmd):
        row = tracker.read()
        row.update(hone.read())
        row["t"] = clock() - t0
        row["wall"] = time.time()
        row["phase"] = phase
        row["cmd"] = cmd
        writer.writerow(row_to_cells(row))
        rows.append(row)
        if live["ref"] is not None and row_ok(row):
            rel = quat_mul(quat_from_matrix(mat_from_rows12(row["m"])), quat_conj(live["ref"]))
            w = twist_deg(rel, axis)
            live["angle"] = w if live["last"] is None else live["angle"] + wrap_deg(w - live["last"])
            live["last"] = w
            hist.append((row["t"], live["angle"]))
            while hist and hist[0][0] < row["t"] - STEPS_REST_SECONDS - 0.1:
                hist.popleft()
        return row

    def pace(next_tick):
        next_tick += period
        delay = next_tick - clock()
        if delay > 0:
            sleep(delay)
        elif delay < -5 * period:
            next_tick = clock()
        return next_tick

    def abort_run(reason):
        events["abort"] = reason
        log(f"  ABORT: {reason}")
        try:
            if worker.error is not None:
                guard.halt()
            else:
                worker.halt()
                guard.halt()
        finally:
            events["stops"].append(clock() - t0)
        start = clock()
        nt = start
        while clock() - start < 4.0:
            sample("abort", 0.0)
            nt = pace(nt)
        return events

    def common_abort(row, lost_run):
        if worker.error is not None:
            return f"joystick command failed: {worker.error!r}"
        if lost_run >= LOST_SAMPLES_LIMIT:
            return f"tracking lost: {lost_run} consecutive non-OK tracker samples"
        if row["hone_connected"] is not None and not row["hone_connected"]:
            return "the HeadONE disconnected"
        return None

    def rest(phase):
        """Record until the tracker is at rest, then avg_s more; returns an abort reason or None."""
        start = clock()
        nt = start
        rest_since = None
        while True:
            now = clock()
            row = sample(phase, 0.0)
            reason = common_abort(row, 0)
            if reason is None and now - start > STEPS_REST_TIMEOUT:
                reason = f"{phase}: the platform did not come to rest within {STEPS_REST_TIMEOUT:.0f} s"
            if reason:
                return f"{phase}: {reason}"
            if now - start >= 1.2 and len(hist) >= 40:
                recent = [v for tt, v in hist if tt >= row["t"] - STEPS_REST_SECONDS]
                if at_rest(recent):
                    rest_since = rest_since if rest_since is not None else now
                else:
                    rest_since = None
            if rest_since is not None and now - rest_since >= avg_s:
                events["segments"].append({"phase": phase, "start": start - t0, "end": clock() - t0, "speed": 0.0})
                return None
            nt = pace(nt)

    def goto(phase, target_abs):
        """Closed loop on the reported angle (as in `steps`); returns an abort reason or None."""
        rep = rows[-1]["hone_angle"]
        err = target_abs - rep
        if abs(err) <= tol:
            return None
        dsign = 1 if err > 0 else -1
        log(f"  {phase}: to reported {target_abs:.2f}, now {rep:.2f}")
        seg_start = clock()
        nt = seg_start
        cmd = 0.0
        rep_start = rep
        last_rep, last_change = rep, seg_start
        lost_run = 0
        prev_rep = rep
        while True:
            now = clock()
            worker.tick(now)
            row = sample(phase, cmd)
            rep = row["hone_angle"]
            jumped = abs(rep - prev_rep) > 180.0
            prev_rep = rep
            lost_run = 0 if row_ok(row) else lost_run + 1
            reason = common_abort(row, lost_run)
            if reason is None:
                if jumped:
                    reason = "the reported angle jumped by more than 180 deg in one reading"
                elif now - seg_start >= MAX_SEGMENT_SECONDS:
                    reason = f"did not reach the target within {MAX_SEGMENT_SECONDS:.0f} s (reported {rep:.2f}, target {target_abs:.2f})"
                elif now - seg_start >= 3.0 and (rep - rep_start) * dsign < -STEPS_WRONG_WAY_DEG:
                    reason = f"the reported angle went the wrong way ({rep - rep_start:+.2f} deg since the start of the leg)"
                else:
                    if abs(rep - last_rep) > 0.2:
                        last_rep, last_change = rep, now
                    elif now - last_change > STEPS_STALL_SECONDS:
                        reason = f"the reported angle has not changed for {STEPS_STALL_SECONDS:.0f} s while driving (limit or blocked?) at {rep:.2f}"
            if reason:
                events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": cmd})
                return f"{phase}: {reason}"
            err = target_abs - rep
            if (1 if err > 0 else -1) != dsign or abs(err) <= tol:
                break
            speed = dsign * max(STEPS_MIN_SPEED, min(max_speed, abs(err) / 60.0))
            if abs(speed - cmd) > 0.004:
                worker.set_speed(speed)
                cmd = speed
            nt = pace(nt)
        events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": cmd})
        worker.halt()
        events["stops"].append(clock() - t0)
        return None

    def wait_idle(timeout=6.0):
        start = clock()
        nt = start
        while True:
            row = sample("idle_wait", 0.0)
            if row["hone_activity"] == "IDLE":
                return None
            if clock() - start > timeout:
                return f"the HeadONE did not report idle within {timeout:.0f} s (activity {row['hone_activity']})"
            nt = pace(nt)

    def stored_move(n, slot, direction_sign):
        """One stored-pose move in a thread, monitored; returns an abort reason or None."""
        phase = f"s_mv{n:02d}"
        reason = wait_idle()
        if reason:
            return reason
        log(f"  {phase}: move_to slot {slot} (speed {pose_speed}, acceleration {pose_accel})")
        seg_start = clock()
        handle = start_move(hone.dev, slot, style, POSE_MOVE_TIMEOUT)
        state["handle"] = handle
        nt = seg_start
        lost_run = 0
        while not handle.done():
            now = clock()
            row = sample(phase, direction_sign * pose_speed)
            lost_run = 0 if row_ok(row) else lost_run + 1
            reason = common_abort(row, lost_run)
            if reason is None and now - seg_start > POSE_MOVE_TIMEOUT + 5.0:
                reason = f"the stored-pose move did not finish within {POSE_MOVE_TIMEOUT + 5:.0f} s"
            if reason is None and now - seg_start > 0.8 and len(hist) >= 30:
                old = [v for tt, v in hist if tt <= row["t"] - 0.3]
                if old:
                    rate = abs(hist[-1][1] - old[-1]) / 0.3
                    if rate > POSE_RATE_LIMIT_DPS:
                        reason = f"the stored-pose move runs at {rate:.1f} deg/s (limit {POSE_RATE_LIMIT_DPS}): stopped"
            if reason:
                events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": direction_sign * pose_speed})
                return f"{phase}: {reason}"
            nt = pace(nt)
        events["segments"].append({"phase": phase, "start": seg_start - t0, "end": clock() - t0, "speed": direction_sign * pose_speed})
        out, err = handle.outcome, handle.error
        call = {"kind": "move_to", "slot": slot, "t0": (handle.t0 or seg_start) - t0, "t1": (handle.t1 or clock()) - t0,
                "success": bool(out is not None and out.is_success), "sdk_duration": None if out is None else out.duration,
                "reason": None if out is None else out.reason, "error": None if err is None else repr(err)}
        events["calls"].append(call)
        if err is not None:
            return f"{phase}: move_to raised {err!r}"
        if not out.is_success:
            return f"{phase}: the stored-pose move did not complete: {out}"
        return None

    # --- start: standstill, reference, store A
    log(f"  phase pre: standstill for {pre_s:.1f} s")
    start = clock()
    nt = start
    while clock() - start < pre_s:
        sample("pre", 0.0)
        nt = pace(nt)
    events["segments"].append({"phase": "pre", "start": 0.0, "end": clock() - t0, "speed": 0.0})
    live["ref"] = reference_quat(rows, ref_seconds)
    t_end = rows[-1]["t"]
    a0 = statistics.fmean(r["hone_angle"] for r in rows if r["t"] >= t_end - avg_s and r["hone_angle"] is not None)
    events["A_rep"] = a0

    def store(slot, label):
        c0 = clock()
        ok = poses.store(slot)
        events["calls"].append({"kind": "store", "slot": slot, "t0": c0 - t0, "t1": clock() - t0, "ok": bool(ok)})
        if ok:
            events["stored_slots"].append(slot)
        return bool(ok) and slot in poses.stored

    log(f"  store pose A in slot {slot_a} (reported {a0:.3f})")
    if not store(slot_a, "A"):
        return abort_run(f"poses.store({slot_a}) was not confirmed by the device (stored: {list(poses.stored)})")
    # --- drive to B (A + delta) with the goto loop and store B there
    reason = goto("prep_leg", a0 + delta)
    if reason:
        return abort_run(reason)
    reason = rest("prep_rest")
    if reason:
        return abort_run(reason)
    t_end = rows[-1]["t"]
    b_rep = statistics.fmean(r["hone_angle"] for r in rows if r["t"] >= t_end - avg_s and r["hone_angle"] is not None)
    events["B_rep"] = b_rep
    log(f"  store pose B in slot {slot_b} (reported {b_rep:.3f}, {b_rep - a0:+.3f} deg from A)")
    if not store(slot_b, "B"):
        return abort_run(f"poses.store({slot_b}) was not confirmed by the device (stored: {list(poses.stored)})")
    # --- method 1: stored-pose moves, A first (we are at B)
    n_arr = 2 * round_trips
    for n in range(1, n_arr + 1):
        pose = "A" if n % 2 == 1 else "B"
        events["arrivals"].append({"method": "stored", "j": n, "pose": pose, "move_phase": f"s_mv{n:02d}", "rest_phase": f"s_rest{n:02d}"})
    for n in range(1, n_arr + 1):
        pose = "A" if n % 2 == 1 else "B"
        reason = stored_move(n, slot_a if pose == "A" else slot_b, -1 if pose == "A" else 1)
        if reason:
            return abort_run(reason)
        reason = rest(f"s_rest{n:02d}")
        if reason:
            return abort_run(reason)
    # --- method 2: the goto loop to the same reported angles, A first (we are at B)
    for n in range(1, n_arr + 1):
        pose = "A" if n % 2 == 1 else "B"
        events["arrivals"].append({"method": "goto", "j": n, "pose": pose, "move_phase": f"g_leg{n:02d}", "rest_phase": f"g_rest{n:02d}"})
    for n in range(1, n_arr + 1):
        pose = "A" if n % 2 == 1 else "B"
        reason = goto(f"g_leg{n:02d}", events["A_rep"] if pose == "A" else events["B_rep"])
        if reason:
            return abort_run(reason)
        reason = rest(f"g_rest{n:02d}")
        if reason:
            return abort_run(reason)
    return events


def types_style(speed, acceleration):
    import types
    return types.SimpleNamespace(speed=speed, acceleration=acceleration, loop=False)


def cmd_repeat(args):
    """Store poses A and B (A + delta), then move between them by stored-pose moves and by the goto loop."""
    if not (STEPS_MIN_SPEED <= args.max_speed <= STEPS_MAX_SPEED):
        raise ValueError(f"refusing: --max-speed must be in [{STEPS_MIN_SPEED}, {STEPS_MAX_SPEED}], got {args.max_speed}")
    MotionGuard(None, max_speed=STEPS_MAX_SPEED).check_segment(args.max_speed, MAX_SEGMENT_SECONDS)
    if not (0.0 < args.pose_speed <= POSE_MAX_SPEED and 0.0 <= args.pose_accel <= 1.0):
        raise ValueError(f"refusing: --pose-speed must be in (0, {POSE_MAX_SPEED}] and --pose-accel in [0, 1]")
    if not (10.0 <= args.delta <= 90.0) or not (1 <= args.round_trips <= 10):
        raise ValueError("refusing: --delta must be in [10, 90] degrees and --round-trips in [1, 10]")
    tracker = Tracker(args.serial)
    hone = Hone(args.mac, poll_every=args.poll_every, axis=args.hone_axis)
    csv_path, meta_path = new_run_paths("repeat", args.runs_dir)
    meta = {"command": "repeat", "started": dt.datetime.now().isoformat(timespec="seconds"),
            "serial": args.serial, "mac": args.mac, "ref_seconds": args.ref_seconds, "avg_seconds": args.avg_seconds,
            "axis": list(args.axis), "tick_s": TICK_SECONDS, "poll_position_every_s": args.poll_every,
            "delta": args.delta, "round_trips": args.round_trips, "max_speed": args.max_speed, "tol": args.tol, "pre_s": args.pre_s,
            "pose_speed": args.pose_speed, "pose_accel": args.pose_accel, "relation": args.relation,
            "caps": {"max_speed": STEPS_MAX_SPEED, "max_segment_s": MAX_SEGMENT_SECONDS, "pose_speed": POSE_MAX_SPEED,
                     "pose_rate_limit_dps": POSE_RATE_LIMIT_DPS},
            "versions": versions(), "csv": os.path.basename(csv_path)}
    events = None
    try:
        tracker.connect()
        print(f"tracker {args.serial}: found at device index {tracker.index}")
        meta["hone_info"] = hone.connect()
        meta["hone_axis"] = hone.axis
        print(f"HeadONE: {meta['hone_info'].get('name')} {meta['hone_info'].get('mac')} firmware "
              f"{meta['hone_info'].get('firmware')} layout {meta['hone_info'].get('layout')}, axis used: {hone.axis}")
        print(f"stored poses on the device before: {list(hone.dev.poses.stored)}")
        wait_for_valid_pose(tracker)
        print(f"repeat test: store A here, B = A + {args.delta:g} deg; {args.round_trips} round trips by stored-pose moves "
              f"(speed {args.pose_speed}, acceleration {args.pose_accel}), then {args.round_trips} by the goto loop (<= {args.max_speed}); "
              f"watch the unit, Ctrl+C or the unit's stop button stops it")
        with open(csv_path, "w", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(CSV_COLUMNS)
            with MotionGuard(hone.dev, max_speed=STEPS_MAX_SPEED, axis=hone.axis) as guard:
                events = run_repeat(tracker, hone, guard, writer, args.delta, args.round_trips, args.max_speed, args.tol, args.pre_s,
                                    args.avg_seconds, args.pose_speed, args.pose_accel, args.ref_seconds, args.axis)
        meta["events"] = events
        meta["slots"] = events["slots"]
        meta["arrivals"] = events["arrivals"]
        meta["finished"] = dt.datetime.now().isoformat(timespec="seconds")
    except BaseException as exc:
        meta["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        try:
            if hone.dev is not None:
                meta["stored_poses_after"] = list(hone.dev.poses.stored)
        except Exception:
            pass
        hone.close()
        tracker.close()
        with open(meta_path, "w") as fh:
            json.dump(meta, fh, indent=2, default=str)
    print(f"stored poses on the device after: {meta.get('stored_poses_after')}")
    loaded, meta2 = load_run(csv_path)
    print()
    print(f"log: {csv_path}")
    for line in format_repeat(summarize_repeat(loaded, meta2)):
        print(line)
    if events and events.get("abort"):
        print(f"RUN ABORTED: {events['abort']}", file=sys.stderr)
        return 1
    if events and (events.get("cleanup_error") or events["slots"].get("before") != events["slots"].get("after")):
        print("WARNING: the stored slots after the run differ from before, or the clean-up failed", file=sys.stderr)
        return 1
    return 0


def run_speeds(tracker, hone, guard, writer, speeds, seconds, pre_s, settle_s, ref_seconds=0.5, axis=UP, **kw):
    """The speeds plan (see `speeds_plan`) through the direction runner, with the extra safety watch.

    The caller must have refused bad speeds/seconds (`check_speeds_args`); the guard checks every segment again."""
    return run_direction(tracker, hone, guard, writer, 0.0, 0.0, pre_s, settle_s, ref_seconds, axis,
                         plan=speeds_plan(speeds, seconds, pre_s, settle_s), check=SpeedsWatch(), **kw)


def check_speeds_args(speeds, seconds):
    """Refuse (ValueError) before anything is connected: speeds ascending, each 0 < s <= MAX_SPEED, at most 8; seconds in (0, 30]."""
    if not (1 <= len(speeds) <= 8):
        raise ValueError("refusing: give 1 to 8 speeds")
    if any(b <= a for a, b in zip(speeds, speeds[1:])):
        raise ValueError(f"refusing: the speeds must be strictly ascending, got {list(speeds)}")
    if any(sp <= 0 for sp in speeds):
        raise ValueError(f"refusing: the speeds are positive (each is run forward, then backward), got {list(speeds)}")
    guard = MotionGuard(None)
    for sp in speeds:
        guard.check_segment(sp, seconds)


def cmd_speeds(args):
    """Joystick at each speed for `seconds` forward then back (ascending speeds, standstill between), measure the open loop."""
    check_speeds_args(args.speeds, args.seconds)
    tracker = Tracker(args.serial)
    hone = Hone(args.mac, poll_every=args.poll_every, axis=args.hone_axis)
    csv_path, meta_path = new_run_paths("speeds", args.runs_dir)
    meta = {"command": "speeds", "started": dt.datetime.now().isoformat(timespec="seconds"),
            "serial": args.serial, "mac": args.mac, "ref_seconds": args.ref_seconds, "avg_seconds": args.avg_seconds,
            "axis": list(args.axis), "tick_s": TICK_SECONDS, "poll_position_every_s": args.poll_every,
            "speeds": list(args.speeds), "seconds": args.seconds, "pre_s": args.pre_s, "settle_s": args.settle_s,
            "relation": args.relation,
            "caps": {"max_speed": MAX_SPEED, "max_segment_s": MAX_SEGMENT_SECONDS, "rate_limit_dps": SPEEDS_RATE_LIMIT_DPS,
                     "range_limit_deg": SPEEDS_RANGE_LIMIT_DEG},
            "versions": versions(), "csv": os.path.basename(csv_path)}
    events = None
    try:
        tracker.connect()
        print(f"tracker {args.serial}: found at device index {tracker.index}")
        meta["hone_info"] = hone.connect()
        meta["hone_axis"] = hone.axis
        print(f"HeadONE: {meta['hone_info'].get('name')} {meta['hone_info'].get('mac')} firmware "
              f"{meta['hone_info'].get('firmware')} layout {meta['hone_info'].get('layout')}, axis used: {hone.axis}")
        wait_for_valid_pose(tracker)
        print("speeds test: joystick " + ", ".join(f"{s:g}" for s in args.speeds) + f", each +speed for {args.seconds:g} s then -speed for "
              f"{args.seconds:g} s with {args.settle_s:g} s standstill after each move; watch the unit, Ctrl+C or the unit's stop button stops it")
        with open(csv_path, "w", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(CSV_COLUMNS)
            with MotionGuard(hone.dev, axis=hone.axis) as guard:
                events = run_speeds(tracker, hone, guard, writer, args.speeds, args.seconds, args.pre_s, args.settle_s,
                                    args.ref_seconds, args.axis)
        meta["events"] = events
        meta["finished"] = dt.datetime.now().isoformat(timespec="seconds")
    except BaseException as exc:
        meta["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        hone.close()
        tracker.close()
        with open(meta_path, "w") as fh:
            json.dump(meta, fh, indent=2, default=str)
    loaded, meta2 = load_run(csv_path)
    print()
    print(f"log: {csv_path}")
    for line in format_speeds(summarize_speeds(loaded, meta2)):
        print(line)
    if events and events.get("abort"):
        print(f"RUN ABORTED: {events['abort']}", file=sys.stderr)
        return 1
    return 0


def build_parser():
    p = argparse.ArgumentParser(prog="trackcal", description=__doc__.split("\n\n")[0])
    sub = p.add_subparsers(dest="command", required=True)
    c = sub.add_parser("check", help="10 s with nothing moving: tracker and HeadONE noise")
    c.add_argument("--duration", type=float, default=10.0, help="seconds to record (default 10, max 120)")
    c.add_argument("--serial", default=DEFAULT_SERIAL, help=f"tracker serial (default {DEFAULT_SERIAL})")
    c.add_argument("--mac", default=DEFAULT_MAC, help=f"HeadONE address (default {DEFAULT_MAC})")
    c.add_argument("--no-hone", action="store_true", help="do not connect to the HeadONE")
    c.add_argument("--hone-axis", choices=("pan", "tilt"), default=None, help="HeadONE axis to read (default: the layout's single axis)")
    c.add_argument("--poll-every", type=float, default=0.25, help="HeadONE position polling interval in s (default 0.25)")
    c.add_argument("--ref-seconds", type=float, default=0.5, help="seconds averaged for the reference orientation")
    c.add_argument("--axis", type=float, nargs=3, default=list(UP), metavar=("X", "Y", "Z"),
                   help="rotation axis in the room frame (default: vertical 0 1 0)")
    c.add_argument("--runs-dir", default=RUNS_DIR, help="folder for the logs (default runs/)")
    d = sub.add_parser("direction", help="MOVES the unit: +speed then -speed for a few seconds, measures the direction sign")
    d.add_argument("--speed", type=float, default=0.1, help=f"joystick speed fraction, 0 < |speed| <= {MAX_SPEED} (default 0.1)")
    d.add_argument("--seconds", type=float, default=3.0, help=f"seconds per move, 0 < s <= {MAX_SEGMENT_SECONDS:.0f} (default 3)")
    d.add_argument("--pre-s", type=float, default=3.0, help="standstill recorded before the first move (default 3 s)")
    d.add_argument("--settle-s", type=float, default=4.0, help="standstill recorded after each move (default 4 s)")
    d.add_argument("--avg-seconds", type=float, default=1.5, help="length of the standstill average (default 1.5 s)")
    d.add_argument("--serial", default=DEFAULT_SERIAL)
    d.add_argument("--mac", default=DEFAULT_MAC)
    d.add_argument("--hone-axis", choices=("pan", "tilt"), default=None, help="HeadONE axis to read and drive (default: the layout's single axis)")
    d.add_argument("--poll-every", type=float, default=0.25)
    d.add_argument("--ref-seconds", type=float, default=0.5)
    d.add_argument("--axis", type=float, nargs=3, default=list(UP), metavar=("X", "Y", "Z"))
    d.add_argument("--runs-dir", default=RUNS_DIR)
    st = sub.add_parser("steps", help="MOVES the unit: a full turn in steps and back (closed loop on the reported angle), standstill at each stop")
    st.add_argument("--step", type=float, default=30.0, help="degrees per stop (default 30)")
    st.add_argument("--turns", type=float, default=1.0, help="turns forward, then the same back (default 1)")
    st.add_argument("--max-speed", type=float, default=STEPS_MAX_SPEED, help=f"top joystick speed, {STEPS_MIN_SPEED} to {STEPS_MAX_SPEED} (default {STEPS_MAX_SPEED})")
    st.add_argument("--tol", type=float, default=1.0, help="stop within this many degrees of the target (reported angle, default 1)")
    st.add_argument("--pre-s", type=float, default=3.0, help="standstill recorded before the first leg (default 3 s)")
    st.add_argument("--avg-seconds", type=float, default=1.0, help="standstill average at each stop (default 1 s)")
    st.add_argument("--relation", type=int, choices=(-1, 1), default=-1,
                    help="measured sign: reported angle = relation * tracker angle about +y (default -1, from the direction test)")
    st.add_argument("--drive-sign", type=int, choices=(-1, 1), default=1,
                    help="measured by `direction`: +1 if a positive joystick raises the reported angle, -1 if it lowers it (default +1)")
    st.add_argument("--align-grid", type=float, default=None, metavar="ANGLE",
                    help="before the run, one closed-loop move (< 30 deg, speed <= max-speed) to the nearest reported angle = ANGLE mod --align-mod, "
                         "so that the stops of this run coincide with those of an earlier run")
    st.add_argument("--align-mod", type=float, default=30.0, help="period of the --align-grid angles (default 30, same as --step)")
    st.add_argument("--serial", default=DEFAULT_SERIAL)
    st.add_argument("--mac", default=DEFAULT_MAC)
    st.add_argument("--hone-axis", choices=("pan", "tilt"), default=None, help="HeadONE axis to read and drive (default: the layout's single axis)")
    st.add_argument("--poll-every", type=float, default=0.25)
    st.add_argument("--ref-seconds", type=float, default=0.5)
    st.add_argument("--axis", type=float, nargs=3, default=list(UP), metavar=("X", "Y", "Z"))
    st.add_argument("--runs-dir", default=RUNS_DIR)
    rp = sub.add_parser("repeat", help="MOVES the unit: store poses A (here) and B (A + delta), arrive 10 times by stored-pose moves and 10 times by the goto loop")
    rp.add_argument("--delta", type=float, default=45.0, help="degrees from A to B (default 45)")
    rp.add_argument("--round-trips", type=int, default=5, help="round trips per method (default 5: 10 arrivals each)")
    rp.add_argument("--max-speed", type=float, default=STEPS_MAX_SPEED, help=f"top joystick speed of the goto loop, {STEPS_MIN_SPEED} to {STEPS_MAX_SPEED}")
    rp.add_argument("--pose-speed", type=float, default=0.1, help=f"MoveStyle speed of the stored-pose moves, 0 < s <= {POSE_MAX_SPEED} (default 0.1)")
    rp.add_argument("--pose-accel", type=float, default=0.25, help="MoveStyle acceleration of the stored-pose moves, 0 to 1 (default 0.25)")
    rp.add_argument("--tol", type=float, default=1.0, help="goto loop: stop within this many degrees (reported angle)")
    rp.add_argument("--pre-s", type=float, default=3.0)
    rp.add_argument("--avg-seconds", type=float, default=1.0)
    rp.add_argument("--relation", type=int, choices=(-1, 1), default=-1,
                    help="measured sign: reported angle = relation * tracker angle about +y (default -1)")
    rp.add_argument("--serial", default=DEFAULT_SERIAL)
    rp.add_argument("--mac", default=DEFAULT_MAC)
    rp.add_argument("--hone-axis", choices=("pan", "tilt"), default=None, help="HeadONE axis to read and drive (default: the layout's single axis)")
    rp.add_argument("--poll-every", type=float, default=0.25)
    rp.add_argument("--ref-seconds", type=float, default=0.5)
    rp.add_argument("--axis", type=float, nargs=3, default=list(UP), metavar=("X", "Y", "Z"))
    rp.add_argument("--runs-dir", default=RUNS_DIR)
    sp = sub.add_parser("speeds", help="MOVES the unit: joystick at ascending speeds, each forward then back, measures rate, latency, ramp, stop")
    sp.add_argument("--speeds", type=float, nargs="+", default=list(SPEEDS_DEFAULT),
                    help=f"ascending joystick speeds, each 0 < s <= {MAX_SPEED} (default {' '.join(f'{v:g}' for v in SPEEDS_DEFAULT)})")
    sp.add_argument("--seconds", type=float, default=5.0, help=f"seconds per move, 0 < s <= {MAX_SEGMENT_SECONDS:.0f} (default 5)")
    sp.add_argument("--pre-s", type=float, default=3.0, help="standstill recorded before the first move (default 3 s)")
    sp.add_argument("--settle-s", type=float, default=4.0, help="standstill recorded after each move (default 4 s)")
    sp.add_argument("--avg-seconds", type=float, default=1.0, help="length of the standstill average (default 1 s)")
    sp.add_argument("--relation", type=int, choices=(-1, 1), default=-1,
                    help="measured sign: reported angle = relation * tracker angle about +y (default -1, from the direction test)")
    sp.add_argument("--serial", default=DEFAULT_SERIAL)
    sp.add_argument("--mac", default=DEFAULT_MAC)
    sp.add_argument("--hone-axis", choices=("pan", "tilt"), default=None, help="HeadONE axis to read and drive (default: the layout's single axis)")
    sp.add_argument("--poll-every", type=float, default=0.25)
    sp.add_argument("--ref-seconds", type=float, default=0.5)
    sp.add_argument("--axis", type=float, nargs=3, default=list(UP), metavar=("X", "Y", "Z"))
    sp.add_argument("--runs-dir", default=RUNS_DIR)
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.poll_every <= 0 or vnorm(args.axis) == 0:
        print("refusing: --poll-every must be > 0 and --axis not zero", file=sys.stderr)
        return 2
    args.axis = vunit(args.axis)
    try:
        if args.command == "speeds":
            if not (0 <= args.pre_s <= 60 and 0 < args.settle_s <= 60 and 0 < args.avg_seconds <= min(args.pre_s, args.settle_s)):
                print("refusing: --pre-s and --settle-s must be in range and --avg-seconds must not exceed them", file=sys.stderr)
                return 2
            return cmd_speeds(args)
        if args.command == "repeat":
            if not (0 <= args.pre_s <= 60 and 0 < args.avg_seconds <= 5 and 0 < args.tol <= 5 and args.avg_seconds <= args.pre_s):
                print("refusing: --pre-s, --avg-seconds (<= --pre-s, <= 5) or --tol out of range", file=sys.stderr)
                return 2
            return cmd_repeat(args)
        if args.command == "steps":
            if not (0 <= args.pre_s <= 60 and 0 < args.avg_seconds <= 5 and 0 < args.tol <= 5 and args.avg_seconds <= args.pre_s):
                print("refusing: --pre-s, --avg-seconds (<= --pre-s, <= 5) or --tol out of range", file=sys.stderr)
                return 2
            return cmd_steps(args)
        if args.command == "direction":
            if not (0 <= args.pre_s <= 60 and 0 < args.settle_s <= 60 and 0 < args.avg_seconds <= min(args.pre_s, args.settle_s)):
                print("refusing: --pre-s and --settle-s must be in range and --avg-seconds must not exceed them", file=sys.stderr)
                return 2
            return cmd_direction(args)
        if not (0 < args.duration <= 120):
            print("refusing: --duration must be in (0, 120]", file=sys.stderr)
            return 2
        return cmd_check(args)
    except ValueError as exc:                     # a refused speed or segment length from MotionGuard
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except HardwareError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
