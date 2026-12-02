#!/usr/bin/env python3
"""Check the committed primary/boundary registries and replay representative cells."""
from collections import Counter
import csv
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.navigation import CLEARANCE, DT, HORIZON, SCENES
from experiments.simulation import METHODS, simulate
from experiments.wireless import REGIMES
from run_boundary import BLACKOUTS, CORRIDOR_BLACKOUTS, ONSET, OPENINGS
from statistics_report import METRICS, holm


def read_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def check(condition, message):
    if not condition:
        raise ValueError(message)


def archive(path):
    meta = json.loads((path/"metadata.json").read_text())
    registry = path/"runs.csv"
    check(hashlib.sha256(registry.read_bytes()).hexdigest() == meta["csv_sha256"], f"CSV hash for {path}")
    for key, sha in meta["source_sha256"].items():
        check(hashlib.sha256((ROOT/key).read_bytes()).hexdigest()==sha, f"Source hash for {key}")
    return read_csv(registry)


def verify_row(r):
    vals = {k:float(r[k]) for k in (*METRICS, "steps", "n_agents", "tx_attempts", "rx_success",
                                      "coverage_trials", "coverage_misses", "coverage_miss_bound",
                                      "braking_steps", "full_backup_steps", "completed_agents")}
    check(all(math.isfinite(v) for v in vals.values()), "Nonfinite trial")
    m, steps, n = r["method"], int(vals["steps"]), int(vals["n_agents"])
    check(n==4 and 1<=steps<=round(HORIZON/DT), "Plant settings")
    check(int(r["collision"])==(vals["min_clearance"] < -1e-9), "Swept collision score")
    check(int(r["violation"])==(vals["min_clearance"] < CLEARANCE-1e-9), "Swept margin score")
    check(vals["min_clearance"]<=vals["min_pair_clearance_m"]+1e-9, "Pair/overall minima")
    check(vals["tx_attempts"]==(0 if m=="Oracle-ZeroDelay" else steps-1), "Grant budget")
    check(0<=vals["rx_success"]<=vals["tx_attempts"], "ACK conservation")
    check(vals["coverage_trials"]==n+(n*(steps-1) if m=="Oracle-ZeroDelay" else vals["rx_success"]),
          "Delivery tickets were not drained")
    check(vals["coverage_misses"]<=vals["coverage_miss_bound"]+1e-8, "Prefix miss bound")
    check(abs(vals["emergency_fraction"]-vals["braking_steps"]/steps)<=5.1e-10, "Emergency count")
    check(abs(vals["safe_stop_fraction"]-vals["full_backup_steps"]/steps)<=5.1e-10, "Full backup count")
    check(vals["safe_stop_fraction"]>=vals["emergency_fraction"], "Full backup/fallback ordering")
    check(vals["all_completed"]==(vals["completed_agents"]==n), "Completion count")
    check(bool(r["completion_time_s"])==bool(vals["all_completed"]), "Censoring")
    check(vals["all_completed"] or vals["censored_time_s"]==HORIZON, "Censor horizon")
    check(not (vals["all_completed"] and vals["deadlock"]), "Completed fleet labeled deadlocked")
    check(abs(vals["throughput_agents_min"]-60*vals["completed_agents"]/vals["censored_time_s"])<=1e-8,
          "Throughput definition")


def replay(row, **kwargs):
    repeated = simulate(row["scene"], row["regime"], int(row["seed"]), row["method"], **kwargs)
    mismatches = [k for k in repeated if str(repeated[k]) != row[k]]
    check(not mismatches, f"Replay diverged for {row['scene']}/{row['method']}/{row['seed']} in {mismatches}")


def main():
    main_dir = ROOT/"results"/"experiments"
    rows = archive(main_dir)
    seeds = range(1,21)
    key = lambda r: (r["scene"], r["regime"], r["method"], int(r["seed"]))
    table = {key(r):r for r in rows}
    check(len(table)==len(rows) and set(table)==set(product(SCENES, REGIMES, METHODS, seeds)),
          "Incomplete or duplicated primary cluster")
    for row in rows:
        verify_row(row)
    for method in METHODS:
        replay(table["bottleneck","shifted-multipath",method,5])
    boundary_count = 0
    matches = 0
    for scene in ("bottleneck", "corridor"):
        path = ROOT/"results"/"boundary"
        bounds = archive(path if scene=="bottleneck" else path/"corridor")
        openings = OPENINGS if scene=="bottleneck" else (None,)
        durations = BLACKOUTS if scene=="bottleneck" else CORRIDOR_BLACKOUTS
        combinations = Counter((float(r["opening_m"]) if r["opening_m"] else None,
                                float(r["blackout_s"]), int(r["seed"])) for r in bounds)
        check(combinations==Counter(product(openings,durations,seeds)), "Boundary grid pairing")
        for row in bounds:
            verify_row(row)
            opening = float(row["opening_m"]) if row["opening_m"] else None
            blackout = float(row["blackout_s"])
            check(float(row["blackout_start_s"])==ONSET, "Blackout onset")
            check(0<=int(row["blackout_suppressed_acks"])<=int(row["blackout_grants"]), "Lost ACK count")
            if blackout==0 and opening in (None,1.22):
                control = table[key(row)]
                check(all(control[k]==row[k] for k in control if k!="suite"), "Control-corner mismatch")
                matches+=1
            if int(row["seed"])==3 and blackout==max(durations) and opening==openings[-1]:
                replay(row,opening_m=opening,blackout_s=blackout,blackout_start_s=ONSET)
        boundary_count+=len(bounds)
    stats_dir = ROOT/"results"/"statistics"
    paired = read_csv(stats_dir/"paired_effects.csv")
    families = {(r["scene"],r["regime"]) for r in paired}
    for group in families:
        block = [r for r in paired if (r["scene"],r["regime"])==group]
        check(len(block)==len(METRICS)*(len(METHODS)-1), "Holm family size")
        adjusted = holm([float(r["p_raw"]) for r in block])
        check(all(p==float(r["p_holm"]) for p,r in zip(adjusted,block)), "Holm correction")
    print(f"Verified {len(rows)} primary trials, {boundary_count} interventions, {matches} matched "
          f"controls, 10 deterministic replays, and {len(families)} Holm families.")


if __name__ == "__main__":
    main()
