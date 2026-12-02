#!/usr/bin/env python3
"""Run the frozen paired B and D reference-stack challenge."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache
import csv
import hashlib
from itertools import product
import json
import math
from pathlib import Path
from statistics import fmean
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.final_simulation import POLICIES, run
from synthesis.policy import Service
from synthesis.track_d import reference_stack as d
from statistics_report import write_csv

SPEC = ROOT / "synthesis" / "stack_challenge.json"
RESULTS = ROOT / "results" / "stack-challenge"
SUITE = "common25"


@lru_cache(maxsize=1)
def d_stack():
    policy_type, simulator = d.initialize()
    model = json.loads((d.UPSTREAM / "results/finalist/model.json").read_text())[SUITE]
    selection = json.loads((d.UPSTREAM / "results/progress_revision/selection.json").read_text())
    return policy_type, simulator, model, selection["plan"][SUITE], selection["scores"][SUITE]["robust"]


def pair(task):
    seed, scene, regime, stratum = task
    local = stratum == "ideal-local"
    b = run(scene, regime, seed, replace(POLICIES["B-Full"], local=local), service=Service(), tail_mode="retain")
    policy_type, simulate, model, plan, (weight, switch) = d_stack()
    ref = simulate(SUITE, scene, regime, seed, "ideal" if local else "radio-only", "progress-robust", model,
                   policy=policy_type("robust", model, plan[scene], weight, switch))
    key = dict(seed=seed, scene=scene, regime=regime, stratum=stratum)
    return [
        dict(key, stack="B", throughput_agents_min=b["throughput_agents_min"], completed_agents=b["completed_agents"],
             safe_completed=b["safe_completed"], violation=b["violation"], min_clearance_m=b["min_clearance"],
             score_time_s=b["censored_time_s"], stop_tail_s=round(b["rest_s"]-b["censored_time_s"], 5),
             unresolved_occupancy=b["remaining_overlays"], terminal_stall=b["deadlock"],
             slots=b["tx_attempts"], tx_bytes=b["tx_bytes"], reserved_bytes=b["reserved_bytes"]),
        dict(key, stack="D", throughput_agents_min=ref["throughput_agents_min"], completed_agents=ref["completed_agents"],
             safe_completed=ref["safe_completed"], violation=ref["violation"], min_clearance_m=ref["min_clearance_m"],
             score_time_s=ref["elapsed_s"], stop_tail_s=ref["post_cap_braking_s"],
             unresolved_occupancy=int(ref["holder"]>=0), terminal_stall=ref["deadlock"],
             slots=ref["slots"], tx_bytes=ref["tx_bytes"], reserved_bytes=ref["budget_bytes"]),
    ]


def risk_upper(events, n, alpha):
    lo, hi = events / n, 1.0
    for _ in range(54):
        p = (lo + hi) / 2
        cdf = sum(math.comb(n, k) * p**k * (1-p)**(n-k) for k in range(events+1))
        if cdf > alpha:
            lo = p
        else:
            hi = p
    return hi


def summarize(rows, spec):
    keys = [(z, s, r) for z, s, r in product(spec["seeds"], spec["scenes"], spec["regimes"])]
    by_key = {(int(row["seed"]), row["scene"], row["regime"], row["stratum"], row["stack"]):row for row in rows}
    assert len(by_key) == len(rows) == len(keys)*len(spec["strata"])*2
    limit = spec["slot_ceiling_bytes"]
    alpha = spec["alpha"] / (6*len(spec["strata"]))
    n = len(spec["seeds"])
    report = {}
    for stratum in spec["strata"]:
        def groups(arm):
            return [[by_key[z,s,r,stratum,arm] for s,r in product(spec["scenes"], spec["regimes"])] for z in spec["seeds"]]

        left, right = groups("B"), groups("D")
        outcome = {}
        for arm, cohort in zip(("B", "D"), (left, right)):
            data = [row for g in cohort for row in g]
            assert all(0 <= int(row["tx_bytes"]) <= int(row["reserved_bytes"]) <= limit*int(row["slots"])
                       for row in data)
            events = sum(any(int(row["violation"]) for row in g) for g in cohort)
            outcome[arm] = dict(episodes=len(data), throughput=fmean(float(row["throughput_agents_min"]) for row in data),
                                safe_completions=sum(int(row["safe_completed"]) for row in data),
                                event_episodes=sum(int(row["violation"]) for row in data), event_bundles=events,
                                population_risk_upper=risk_upper(events, n, alpha),
                                unresolved_episodes=sum(int(row["unresolved_occupancy"])>0 for row in data),
                                terminal_stalls=sum(int(row["terminal_stall"]) for row in data),
                                tx_bytes=sum(int(row["tx_bytes"]) for row in data),
                                reserved_bytes=sum(int(row["reserved_bytes"]) for row in data))
        paired = {}
        for field, width in (("throughput_agents_min", 80), ("safe_completed", 2)):
            delta = [fmean(float(a[field])-float(b[field]) for a,b in zip(g,h)) for g,h in zip(left,right)]
            # B enforces >=6 s earliest release/route time for all four completions.
            # Check the registered outcome range for both reference implementations.
            assert all(-width/2 <= x <= width/2 for x in delta)
            margin = width*math.sqrt(math.log(1/alpha)/(2*n))
            paired[field] = dict(delta=fmean(delta), lower=fmean(delta)-margin, upper=fmean(delta)+margin,
                                 wins=sum(x>0 for x in delta), ties=sum(x==0 for x in delta), losses=sum(x<0 for x in delta))
        report[stratum] = dict(arms=outcome, paired_B_minus_D=paired)
    return dict(seed_bundles=n, alpha_per_bound=alpha, strata=report)


def pins(spec):
    for path, digest in spec["source_sha256"].items():
        if hashlib.sha256((ROOT/path).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Challenge source changed: {path}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--output-dir", type=Path, default=RESULTS)
    p.add_argument("--verify-rows", type=Path)
    args = p.parse_args()
    spec = json.loads(SPEC.read_text())
    pins(spec)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    if args.verify_rows:
        with args.verify_rows.open(newline="") as f:
            rows = list(csv.DictReader(f))
    else:
        tasks = product(spec["seeds"], spec["scenes"], spec["regimes"], spec["strata"])
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            rows = [row for group in pool.map(pair, tasks, chunksize=8) for row in group]
        write_csv(args.output_dir/"runs.csv", rows)
    summary = summarize(rows, spec)
    (args.output_dir/"summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    print(f"Paired reference-stack challenge: {len(rows)} rows, {summary['seed_bundles']} seed bundles", flush=True)


if __name__ == "__main__":
    main()
