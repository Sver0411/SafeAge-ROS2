#!/usr/bin/env python3
"""Probe bottleneck geometry and outage duration on paired bursty traces."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import hashlib
import itertools
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.simulation import METHODS, simulate
from run_experiments import digest, prepare_kernels, seedlist, verify_kernels
from statistics_report import METRICS, interval

OPENINGS = (1.22, .95, .72)
BLACKOUTS = (0., .4, 1.2)
CORRIDOR_BLACKOUTS = (0., .4, 1.2, 4., 8., 14.)
ONSET = 3.5


def trial(spec):
    opening, blackout, seed = spec
    scene = "corridor" if opening is None else "bottleneck"
    return simulate(scene, "bursty", seed, METHODS[0], opening_m=opening,
                    blackout_start_s=ONSET, blackout_s=blackout)


def write(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=seedlist, default=seedlist("1:20"))
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--output-dir", type=Path, default=ROOT/"results"/"boundary")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    evaluation, sources, binaries = prepare_kernels()
    scripts = {f"scripts/{name}": digest(ROOT/"scripts"/name) for name in
               ("run_boundary.py", "statistics_report.py")}
    cells = [*itertools.product(OPENINGS, BLACKOUTS),
             *((None, blackout) for blackout in CORRIDOR_BLACKOUTS)]
    specs = [(opening, blackout, seed) for opening, blackout in cells for seed in args.seeds]
    if args.jobs > 1:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            rows = list(pool.map(trial, specs))
    else:
        rows = list(map(trial, specs))
    verify_kernels(evaluation, sources, binaries)
    for scene in ("bottleneck", "corridor"):
        exports = [row for row in rows if row["scene"]==scene]
        dest = args.output_dir if scene=="bottleneck" else args.output_dir/"corridor"
        summarize(scene, exports, args.seeds, dest, {**sources, **scripts}, binaries)


def summarize(scene, rows, seeds, dest, sources, binaries):
    estimates = []
    for opening, blackout in dict.fromkeys((r["opening_m"], r["blackout_s"]) for r in rows):
        block = [r for r in rows if (r["opening_m"], r["blackout_s"]) == (opening, blackout)]
        for metric, (_, scale) in METRICS.items():
            values = [r[metric]*scale for r in block]
            mean, low, high = interval(values)
            estimates.append(dict(opening_m=opening, blackout_s=blackout, n_seeds=len(values),
                                  metric=metric, mean=mean, ci_low=low, ci_high=high))
    dest.mkdir(parents=True, exist_ok=True)
    write(dest/"runs.csv", rows)
    write(dest/"estimates.csv", estimates)
    digest = hashlib.sha256((dest/"runs.csv").read_bytes()).hexdigest()
    (dest/"metadata.json").write_text(json.dumps(dict(
        method=METHODS[0], scene=scene, regime="bursty", seeds=seeds,
        openings_m=OPENINGS if scene=="bottleneck" else [], onset_s=ONSET,
        blackout_durations_s=BLACKOUTS if scene=="bottleneck" else CORRIDOR_BLACKOUTS,
        protocol="Same 25 Hz, 24 s main protocol and counterfactual RF tape. In the bottleneck the "
                 "opening is the distance between opposing obstacle surfaces. Set every selected ACK "
                 "to zero on slots whose closing time lies in [onset, onset + duration).",
        design="The corridor duration sweep was added after observing no full-fleet completions in "
               "the bottleneck grid, to examine sustained outages where ordinary service permits completion.",
        blackout_suppressed_acks="Selected active slots inside the imposed blackout whose latent tape "
                                  "would otherwise permit delivery under this run's grant sequence.",
        matched_control="At standard geometry and zero imposed blackout, every main metric matches.",
        csv_sha256=digest, source_sha256=sources, binary_sha256=binaries), indent=2) + "\n")
    print(f"{len(rows)} {scene} boundary runs → {dest}; SHA-256 {digest}")


if __name__ == "__main__":
    main()
