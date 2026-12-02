"""Replay the fixed primary and development grids and fit a scene-only comparator."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import os
import tempfile
import hashlib
import itertools
import json
from pathlib import Path
from statistics import fmean
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from statistics_report import write_csv

DESIGN = ROOT / "experiments/final_design.json"


def dispatch(task):
    from experiments.final_simulation import run
    scene, regime, seed, policy = task
    return run(scene, regime, seed, policy)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def controller_hashes():
    paths = [p for pattern in ("experiments/*.py", "experiments/*.cpp", "experiments/final_design.json",
                               "native/*.py", "native/safeage*.cpp", "native/safeage*.hpp", "native/safeage*.h",
                               "native/final_kernel.cpp", "native/final_kernel.h")
             for p in ROOT.glob(pattern)]
    paths += [Path(__file__), ROOT/"scripts/build_native.py"]
    return {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(paths)}


def train_switch(rows, scenes, methods, budget):
    choices = {}
    for scene in scenes:
        ranking = []
        for method in methods:
            subset = [r for r in rows if r["scene"] == scene and r["policy"] == method]
            risk = fmean(r["violation"] for r in subset)
            uses = fmean(r["throughput_agents_min"] for r in subset)
            completions = fmean(r["safe_completed"] for r in subset)
            ranking.append((max(0., risk-budget), -uses, -completions, method))
        choices[scene] = min(ranking)[-1]
    return choices


def main():
    from experiments.final_simulation import POLICIES
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--output-dir", type=Path, default=ROOT/"results/final")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("positive jobs required")
    from run_experiments import prepare_kernels
    prepare_kernels()
    spec = json.loads(DESIGN.read_text())
    methods = list(POLICIES)
    full = spec["full"]
    if full not in methods:
        raise ValueError("missing full policy")
    sensitivity = [m for m in methods if m.startswith(("Local-", "Oracle-"))]
    competitors = [m for m in methods if m != full and m not in sensitivity]
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    inputs = controller_hashes()
    with tempfile.TemporaryDirectory(dir=out,prefix=".trial-") as temp, ProcessPoolExecutor(max_workers=args.jobs) as pool:
        staging = Path(temp)
        def grid(seeds, arms, label):
            # Keep all arms on a cell in one worker to reuse only immutable tape/geometry.
            tasks = itertools.product(spec["scenes"], spec["regimes"], seeds, arms)
            rows = list(pool.map(dispatch, tasks, chunksize=len(arms)))
            write_csv(staging / (label+".csv"), rows)
            print(f"{label}: {len(rows)} closed-loop episodes", flush=True)
            return rows
        dev = grid(spec["development_seeds_for_scene_switch"], competitors, "development")
        choices = train_switch(dev, spec["scenes"], competitors, spec["primary_population_risk_budget"])
        test = grid(spec["held_out_seeds"], methods, "runs")
        if controller_hashes() != inputs:
            raise RuntimeError("controller sources changed during replay")
        selected = [dict(row, policy=spec["scene_switch"], selected_policy=row["policy"]) for row in test
                    if choices[row["scene"]] == row["policy"]]
        write_csv(staging/"switch.csv", selected)
        record = {"protocol": spec, "evaluated": methods, "telemetry_comparators": competitors+[spec["scene_switch"]],
                  "sensitivity_only": sensitivity, "policy_parameters": {m:asdict(POLICIES[m]) for m in methods}, "development_scene_choices": choices, "sources": inputs,
                  "digests": {p: digest(staging/p) for p in ("runs.csv", "switch.csv", "development.csv")}}
        (staging/"registry.json").write_text(json.dumps(record, indent=2, sort_keys=True, allow_nan=False)+"\n")
        for name in ("runs.csv","development.csv","switch.csv","registry.json"):
            os.replace(staging/name, out/name)


if __name__ == "__main__":
    main()
