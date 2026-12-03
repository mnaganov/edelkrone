"""Summarise trackcal logs: recompute every number from the CSV rows (no hardware needed).

Usage
    python analyze.py                      # the newest log in runs/
    python analyze.py runs\\20260101-120000_check.csv [more.csv ...]
    python analyze.py --axis 0 1 0 FILE    # use another rotation axis (room frame) than the one in the log
    python analyze.py --compare-steps NEW.csv OLD1.csv [OLD2.csv ...]   # HeadONE or tracker? (steps logs)
        add --prev-reported 421.015 (last reported angle before the HeadONE was turned) to check that the reported zero did not move,
        or --zero-moved to assume it did (then H = a rigid shift of unknown size, see the output); with --prev-reported 421.015
        --frame-sign 1 (or -1) the new run is mapped into the old frame (HeadONE power-cycled, platform not moved at power-on)

`check`, `direction`, `steps`, `repeat` and `speeds` logs are summarised.
"""
from __future__ import annotations

import argparse
import glob
import os
import sys

import trackcal as tc


def newest_log(runs_dir=tc.RUNS_DIR):
    files = sorted(glob.glob(os.path.join(runs_dir, "*.csv")), key=os.path.getmtime)
    return files[-1] if files else None


def summarize_file(path, axis=None):
    rows, meta = tc.load_run(path)
    if axis is not None:
        meta = dict(meta, axis=list(tc.vunit(axis)))
    command = meta.get("command") or os.path.basename(path).split("_", 1)[-1].rsplit(".", 1)[0]
    lines = [f"log: {path}", f"command: {command}   started: {meta.get('started', '?')}   "
             f"tracker: {meta.get('serial', '?')}   HeadONE: {meta.get('mac')}"]
    if command == "check":
        lines += tc.format_check(tc.summarize_check(rows, meta))
    elif command == "speeds":
        lines += tc.format_speeds(tc.summarize_speeds(rows, meta))
        if meta.get("error"):
            lines.append("RUN ERROR: " + meta["error"])
    elif command == "repeat":
        lines += tc.format_repeat(tc.summarize_repeat(rows, meta))
        if meta.get("error"):
            lines.append("RUN ERROR: " + meta["error"])
    elif command == "steps":
        lines += tc.format_steps(tc.summarize_steps(rows, meta))
        if meta.get("error"):
            lines.append("RUN ERROR: " + meta["error"])
    elif command == "direction":
        lines += tc.format_direction(tc.summarize_direction(rows, meta))
        if meta.get("events", {}).get("abort"):
            lines.append("RUN ABORTED: " + meta["events"]["abort"])
        if meta.get("error"):
            lines.append("RUN ERROR: " + meta["error"])
    else:
        lines.append(f"(no summary for `{command}` logs yet; {len(rows)} rows)")
    return lines


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("files", nargs="*", help="CSV logs (default: the newest in runs/)")
    p.add_argument("--axis", type=float, nargs=3, metavar=("X", "Y", "Z"), help="rotation axis in the room frame")
    p.add_argument("--compare-steps", nargs="+", metavar="CSV",
                   help="compare `steps` logs: the first is the NEW run (HeadONE turned on the table), the others are OLD runs; "
                        "asks whether the error pattern belongs to the HeadONE or to the tracker")
    p.add_argument("--prev-reported", type=float, default=None, metavar="DEG",
                   help="with --compare-steps: the last reported HeadONE angle of the old session; if the new run's first reported angle differs by "
                        f"more than {tc.CONTINUITY_TOL_DEG:g} deg the reported zero is taken as moved (H becomes a rigid shift of unknown size)")
    p.add_argument("--zero-moved", action="store_true", help="with --compare-steps: treat the reported zero as moved (see --prev-reported)")
    p.add_argument("--frame-sign", type=int, choices=(-1, 1), default=None,
                   help="with --compare-steps and --prev-reported: map the new run's reported angle into the old frame, reported_new = SIGN * reported_old + Z, "
                        "Z = (first reported angle of the new run) - SIGN * PREV (the platform is assumed not to have moved at power-on)")
    args = p.parse_args(argv)
    if args.compare_steps:
        runs = []
        for f in args.compare_steps:
            rows, meta = tc.load_run(f)
            runs.append((os.path.basename(f).rsplit(".", 1)[0], rows, meta))
        frame = None
        if args.frame_sign is not None:
            first = next((r["hone_angle"] for r in runs[0][1] if r["hone_angle"] is not None), None)
            if args.prev_reported is None or first is None:
                print("--frame-sign needs --prev-reported and a reported angle in the new run", file=sys.stderr)
                return 2
            frame = {"zero": first - args.frame_sign * args.prev_reported, "sign": args.frame_sign, "first": first, "prev": args.prev_reported}
        for line in tc.format_compare(tc.compare_steps(runs, relation=None, prev_reported=None if frame else args.prev_reported,
                                                       zero_moved=True if args.zero_moved else None, frame=frame)):
            print(line)
        return 0
    files = args.files or [newest_log()]
    if files == [None]:
        print("no logs in runs/", file=sys.stderr)
        return 1
    for i, f in enumerate(files):
        if i:
            print()
        for line in summarize_file(f, args.axis):
            print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
