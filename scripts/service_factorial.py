#!/usr/bin/env python3
"""Pair a fixed B route planner with B and D grant scores, forecast and repair."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import hashlib
from itertools import product
import json
from pathlib import Path
from statistics import fmean
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.final_simulation import POLICIES, run
from synthesis.d_port import DPort
from statistics_report import write_csv


class ImportedGrant:
    """Use the imported D grant on the original B planner and retry gate."""
    def __init__(self):
        self.choose = DPort().choose

    def compound(self, _world):
        return True

    def permit_copy(self, _frame, _now, _remaining):
        return True


def episode(job):
    seed, scene, regime, grant, forecast, repair = job
    policy = replace(POLICIES["B-Full"], forecast=forecast, copy="selective" if repair else "off")
    result = run(scene, regime, seed, policy, tail_mode="retain",
                 service=ImportedGrant() if grant == "D" else None)
    return dict(seed=seed, scene=scene, regime=regime, grant=grant, forecast=int(forecast), repair=int(repair),
                **{name:result[name] for name in ("safe_completed","throughput_agents_min","violation",
                                                    "copy_attempts","tx_attempts","command_applied")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--output-dir", type=Path, default=ROOT/"results/service-factorial")
    args = parser.parse_args()
    design = json.loads((ROOT/"synthesis/service_factorial.json").read_text())
    for path, pin in design["source_sha256"].items():
        if hashlib.sha256((ROOT/path).read_bytes()).hexdigest() != pin:
            raise ValueError(f"Changed frozen factorial input {path}")
    configs = list(product(("B","D"),(False,True),(False,True)))
    tasks = [(z,s,r,*arm) for z,s,r in product(design["seeds"],design["scenes"],design["regimes"]) for arm in configs]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(episode,tasks,chunksize=len(configs)))
    args.output_dir.mkdir(parents=True,exist_ok=True)
    write_csv(args.output_dir/"runs.csv",rows)
    means = []
    for arm in configs:
        sample = [r for r in rows if tuple(r[k] for k in ("grant","forecast","repair")) == arm]
        means.append(dict(grant=arm[0],forecast=int(arm[1]),repair=int(arm[2]),episodes=len(sample),
                          throughput=fmean(r["throughput_agents_min"] for r in sample),
                          safe_completed=sum(r["safe_completed"] for r in sample), events=sum(r["violation"] for r in sample)))
    (args.output_dir/"means.json").write_text(json.dumps(means,indent=2,allow_nan=False)+"\n")
    print(f"Fixed-planner factorial: {len(rows)} episodes",flush=True)


if __name__ == "__main__":
    main()
