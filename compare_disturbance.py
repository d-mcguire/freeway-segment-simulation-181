"""Compare matched braking/no-braking runs using detector time series.

Example:
  python compare_disturbance.py --with-braking results_with_braking \
      --without-braking results_without_braking --out disturbance_comparison

Positive speed deficit = speed in no-braking run minus speed in braking run.
Do not interpret as a perfectly isolated causal effect: vehicle trajectories
and populations can diverge even when demand seeds are paired.
"""
import argparse
import csv
from pathlib import Path


def read_csv(path):
    with path.open(newline="") as handle:
        return list(csv.DictReader(handle))


def write_csv(path, rows, fields):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def number(v):
    if v is None or v == "":
        return None
    return float(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--with-braking", default="results_with_braking")
    ap.add_argument("--without-braking", default="results_without_braking")
    ap.add_argument("--out", default="disturbance_comparison")
    ap.add_argument("--interval", type=int, choices=[5, 30], default=30)
    args = ap.parse_args()
    detector_file = "detectors_5s.csv" if args.interval == 5 else "detectors.csv"

    with_root = Path(args.with_braking)
    without_root = Path(args.without_braking)

    with_runs = read_csv(with_root / "runs_summary.csv")
    without_runs = read_csv(without_root / "runs_summary.csv")

    baselines = {
        (r["ramp_control"], r["cv_penetration"], r["seed"]): r
        for r in without_runs
        if r.get("disturbance") in ("False", "0", "0.0")
    }

    details, summaries = [], []

    for run in with_runs:
        if run.get("disturbance") not in ("True", "1", "1.0"):
            continue

        key = (
            run["ramp_control"],
            run["cv_penetration"],
            run["seed"]
        )

        baseline = baselines.get(key)

        if baseline is None:
            print("Skipping unmatched scenario:", key)
            continue

        wpath = (
            with_root
            / run["scenario_id"]
            / f"seed_{run['seed']}"
            / detector_file
        )

        bpath = (
            without_root
            / baseline["scenario_id"]
            / f"seed_{baseline['seed']}"
            / detector_file
        )

        if not wpath.exists() or not bpath.exists():
            raise FileNotFoundError(f"Missing detector data: {wpath} or {bpath}")

        bdet = {
            (r["sensor_id"], r["time_s"]): r
            for r in read_csv(bpath)
        }
