"""Compare time-aligned SE(2) traces with constant velocity commands."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

# body linear velocity [m/s], yaw rate [rad/s]
CASES = {"straight": (0.20, 0.0), "reverse": (-0.15, 0.0),
         "spin": (0.0, 0.60), "arc": (0.18, 0.40)}
DURATION = 3.0
HEADER = "t,odom_x,odom_y,odom_yaw,truth_x,truth_y,truth_yaw".split(",")
LIMITS = {"motion_m": 0.06, "motion_rad": 0.12,
          "drift_m": 0.045, "drift_rad": 0.10}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def expected(case, t):
    v, w = CASES[case]
    if w == 0:
        return v*t, 0.0, 0.0
    return v*math.sin(w*t)/w, v*(1-math.cos(w*t))/w, w*t


def local(pose, origin):
    dx, dy = pose[0]-origin[0], pose[1]-origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return c*dx+s*dy, -s*dx+c*dy, wrap(pose[2]-origin[2])


def save(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        writer.writerows(rows)


def synthetic(case, fault):
    for i in range(151):
        t = i/50
        x, y, a = expected(case, t)
        truth = (x, y, a)
        odom = (x + (0.04*t if fault else 0), y, a)
        yield (t, *odom, *truth)


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f, strict=True)
        if next(reader, None) != HEADER:
            raise ValueError("expected header " + ",".join(HEADER))
        for line, row in enumerate(reader, 2):
            values = tuple(map(float, row))
            if len(values) != 7 or not all(math.isfinite(v) and abs(v) < 1e9 for v in values):
                raise ValueError(f"invalid fields on row {line}")
            yield values


def evaluate(case, rows):
    peaks = dict.fromkeys(LIMITS, 0.0)
    times = dict.fromkeys(LIMITS, 0.0)
    last = None
    for samples, row in enumerate(rows, 1):
        t, odom, truth = row[0], row[1:4], row[4:]
        if last is None:
            if abs(t) > 1e-6:
                raise ValueError("first timestamp must be zero")
            o0, g0 = odom, truth
        elif not 0 < t-last <= 0.100001:
            raise ValueError(f"timestamps out of order or gap above 100 ms at {t}")
        last = t
        o, g = local(odom, o0), local(truth, g0)
        ref = expected(case, t)
        errors = dict(motion_m=math.dist(g[:2], ref[:2]),
                      motion_rad=abs(wrap(g[2]-ref[2])),
                      drift_m=math.dist(o[:2], g[:2]),
                      drift_rad=abs(wrap(o[2]-g[2])))
        for key, error in errors.items():
            if error > peaks[key]:
                peaks[key], times[key] = error, t
    if last is None or abs(last-DURATION) > 0.050001:
        raise ValueError("expected a 3 s trace within 50 ms")
    failures = [k for k in peaks if peaks[k] > LIMITS[k]]
    return dict(case=case, samples=samples, duration_s=last, peaks=peaks,
                peak_time_s=times, limits=LIMITS, failed=failures)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="operation", required=True)
    demo = sub.add_parser("demo", help="write ideal synthetic traces into a new directory")
    demo.add_argument("directory", type=Path)
    demo.add_argument("--fault", action="store_true", help="inject 4 cm/s odometry bias")
    check = sub.add_parser("check", help="score one synchronized trace")
    check.add_argument("case", choices=CASES)
    check.add_argument("csv", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.operation == "demo":
            args.directory.mkdir(parents=True)
            for case in CASES:
                save(args.directory / f"{case}.csv", synthetic(case, args.fault))
            print("Synthetic CSV only:", args.directory)
            return 0
        result = evaluate(args.case, read(args.csv))
        print(json.dumps(result, allow_nan=False))
        return int(bool(result["failed"]))
    except (ValueError, OSError, csv.Error) as exc:
        print("Input error:", exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
