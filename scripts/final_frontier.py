"""Equal-risk frontiers and paired inference for the registered reservation trial."""
import argparse
from collections import defaultdict
import csv
from itertools import product
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path
from statistics import fmean

from statistics_report import bootstrap_draws, holm, interval, sign_test, write_csv

ROOT = Path(__file__).resolve().parents[1]
PRIMARY = ("safe_completed", "throughput_agents_min")
MEASURES = (*PRIMARY, "violation", "collision", "deadlock", "min_clearance",
            "min_pair_clearance_m", "stopped_fraction", "tx_bytes", "starvation", "max_wait_s")


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def frontier(points, budget):
    """LP with normalization and one risk constraint has support of size <= 2."""
    feasible = [(y, a, "", 1.) for a, (x, y) in points.items() if x <= budget]
    low = [(a, x, y) for a, (x, y) in points.items() if x < budget]
    for b, (xb, yb) in points.items():
        if xb <= budget:
            continue
        for a, xa, ya in low:
            wa = (xb-budget)/(xb-xa)
            feasible.append((wa*ya + (1-wa)*yb, a, b, wa))
    return max(feasible, default=None)


def quantile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    x = (len(ordered)-1)*fraction
    low = math.floor(x)
    return ordered[low] + (x-low)*(ordered[math.ceil(x)]-ordered[low])


def exact_upper(k, n, alpha):
    """Invert the binomial lower tail. k counts bundles with any violation."""
    if k == n:
        return 1.
    lo, hi = 0., 1.
    for _ in range(70):
        p = (lo+hi)/2
        tail = sum(math.comb(n,j)*p**j*(1-p)**(n-j) for j in range(k+1))
        if tail > alpha:
            lo = p
        else:
            hi = p
    return hi


DIRECT = ("B-NoConf", "B-NoSched", "B-NoReservation")


def checked_rows(directory, meta):
    design = meta["protocol"]
    if design != json.loads((ROOT/"experiments/final_design.json").read_text()):
        raise ValueError("trial protocol differs from registered design")
    methods = [*meta["evaluated"], *DIRECT, design["scene_switch"]]
    rows = read(directory/"runs.csv") + read(directory/"switch.csv") + read(directory/"direct.csv")
    keys = [(r["policy"], r["scene"], r["regime"], int(r["seed"])) for r in rows]
    expected = set(product(methods, design["scenes"], design["regimes"], design["held_out_seeds"]))
    if len(keys) != len(expected) or set(keys) != expected:
        raise ValueError("incomplete or duplicate held-out cells")
    for r in rows:
        if not all(math.isfinite(float(r[k])) for k in MEASURES):
            raise ValueError(f"nonfinite episode endpoint in {r}")
        steps = int(r["steps"])
        successes = int(r["rx_success"])
        actual = int(r["tx_bytes"])
        if not (1 <= steps <= 600 and 0 <= int(r["command_applied"]) <= successes <= steps
                and successes == int(r["command_sent"])
                and steps == int(r["primary_attempts"]) + int(r["copy_attempts"])
                and int(r["tx_slots"]) == 3*steps and int(r["reserved_bytes"]) == 336*steps
                and actual == 112*(2*steps+successes)
                and abs(float(r["throughput_agents_min"])-60*int(r["completed_agents"])/(steps*.04))<1e-8):
            raise ValueError(f"radio or mission accounting failed for {r}")
        pair_min = min(float(v) for k,v in r.items() if k.startswith("min_pair_") and k!="min_pair_clearance_m")
        if pair_min != float(r["min_pair_clearance_m"]):
            raise ValueError("pairwise swept minima inconsistent")
        if (int(r["safe_completed"]) != (bool(int(r["all_completed"])) and not int(r["violation"]))
                or int(r["all_completed"]) != (int(r["completed_agents"]) == design["plant"]["robots"])
                or int(r["violation"]) != (float(r["min_clearance"]) < design["plant"]["surface_reserve_m"]-1e-9)
                or int(r["collision"]) != (float(r["min_clearance"]) < -1e-9)
                or not 0 <= float(r["throughput_agents_min"]) <= design["throughput_bound_agents_min"]):
            raise ValueError(f"inconsistent outcome in {r}")
    return rows


def compute(directory):
    meta = json.loads((directory/"registry.json").read_text())
    spec = meta["protocol"]
    rows = checked_rows(directory, meta)
    methods = [*meta["evaluated"], *DIRECT, spec["scene_switch"]]
    comparators = [*meta["telemetry_comparators"], *DIRECT]
    full = spec["full"]
    seeds = spec["held_out_seeds"]
    groups = defaultdict(lambda: defaultdict(lambda: defaultdict(list)))
    for r in rows:
        for cell in [("ALL","ALL"), (r["scene"],r["regime"]), (r["scene"],"ALL"), ("ALL",r["regime"])]:
            groups[cell][r["policy"]][int(r["seed"])].append(r)
    effects, summary, hull, visible = [], [], [], []
    pooled = None
    for (scene, regime), per_method in groups.items():
        scope = {"scene":scene, "regime":regime}
        block = {}
        for m in methods:
            data = per_method[m]
            block[m] = {k: tuple(fmean(float(r[k]) for r in data[s]) for s in seeds) for k in MEASURES}
            summary.append(dict(**scope, policy=m, n=sum(len(v) for v in data.values()),
                                **{k:fmean(v) for k,v in block[m].items()}))
        for m in comparators:
            for k in PRIMARY:
                differences = tuple(x-y for x,y in zip(block[full][k], block[m][k]))
                # Pooled contrasts are the registered family. Retain descriptive cell signs.
                if (scene,regime) == ("ALL","ALL"):
                    d,lo,hi = interval(differences)
                    effects.append(dict(comparator=m, metric=k, delta=d, ci_low=lo, ci_high=hi,
                                        positive=sum(x>0 for x in differences),
                                        negative=sum(x<0 for x in differences), p=sign_test(differences)))
        points = {m:(fmean(block[m]["violation"]), fmean(block[m]["throughput_agents_min"])) for m in methods}
        candidates = {m:points[m] for m in comparators}
        completion_points = {m:(points[m][0],fmean(block[m]["safe_completed"])) for m in comparators}
        eps = points[full][0]
        for label, budget in [("equal-observed", eps), *(("fixed",v) for v in spec["descriptive_risk_budgets"])]:
            best = frontier(candidates, budget)
            y, a, b, w = best if best is not None else ("","","","")
            safe = frontier(completion_points,budget)
            hull.append(dict(**scope, safe_completion_frontier=safe[0] if safe else "",
                             safe_completion_policy_a=safe[1] if safe else "", safe_completion_policy_b=safe[2] if safe else "",
                             safe_completion_weight_a=safe[3] if safe else "", budget_kind=label, risk_budget=budget, full_risk=eps,
                             full_throughput=points[full][1], baseline_frontier=y,
                             full_feasible=int(eps<=budget),
                             gap=points[full][1]-y if best and eps<=budget else "",
                             policy_a=a, policy_b=b, weight_a=w))
        if {"Local-B-Full", "Local-FIFO"} <= set(methods):
            local_full, local_fifo = block["Local-B-Full"], block["Local-FIFO"]
            for metric in (*PRIMARY, "violation"):
                delta = tuple(x-y for x,y in zip(local_full[metric], local_fifo[metric]))
                d,lo,hi = interval(delta)
                visible.append(dict(**scope, metric=metric, full=fmean(local_full[metric]),
                                    fifo=fmean(local_fifo[metric]), delta=d, low=lo, high=hi))
        if (scene,regime) == ("ALL","ALL"):
            pooled = block
    for r,p in zip(effects, holm([r["p"] for r in effects])):
        r["p_holm"] = p
    if visible:
        write_csv(directory/"visible.csv", visible)
    write_csv(directory/"paired.csv", effects)
    write_csv(directory/"summary.csv", summary)
    write_csv(directory/"frontier.csv", hull)
    n = len(seeds)
    budgets = [("equal-observed", None), *((str(e),e) for e in spec["descriptive_risk_budgets"])]
    samples = {label:[] for label,_ in budgets}
    for draw in bootstrap_draws(n):
        points = {m:(fmean(draw(pooled[m]["violation"])), fmean(draw(pooled[m]["throughput_agents_min"])))
                  for m in [full,*comparators]}
        risk, y = points.pop(full)
        for label,e in budgets:
            budget = risk if e is None else e
            best = frontier(points,budget)
            if best and risk <= budget:
                samples[label].append(y-best[0])
    # For a joint claim, allocate one tail each for full risk and throughput,
    # and one optimistic risk and throughput endpoint per comparator.
    alpha = .05/(2*(len(comparators)+1))
    width = math.sqrt(math.log(1/alpha)/(2*n))
    cap = spec["throughput_bound_agents_min"]
    eps = spec["primary_population_risk_budget"]
    optimistic = {m:(max(0.,fmean(pooled[m]["violation"])-width),
                     min(cap,fmean(pooled[m]["throughput_agents_min"])+cap*width)) for m in comparators}
    upper_mixture = frontier(optimistic,eps)
    low_y = max(0., fmean(pooled[full]["throughput_agents_min"])-cap*width)
    events = sum(v>0 for v in pooled[full]["violation"])
    upper_risk = exact_upper(events,n,alpha)
    test = dict(direct_ablations=list(DIRECT), direct_csv_sha256=hashlib.sha256((directory/"direct.csv").read_bytes()).hexdigest(),
                family_alpha=.05, one_sided_alpha_per_bound=alpha, risk_budget=eps,
                seed_bundles=n, bundles_with_any_event=events, bundle_risk_upper_95=exact_upper(events,n,.05),
                full_episode_risk_simultaneous_upper=upper_risk, full_throughput_simultaneous_lower=low_y,
                optimistic_frontier_upper=upper_mixture[0] if upper_mixture else None,
                certified_dominance=bool(upper_risk<=eps and upper_mixture and low_y>upper_mixture[0]),
                bootstrap_draws=spec["bootstrap_draws"],
                bootstrap_hull_gap={label:dict(feasible_draws=len(v), low=quantile(v,.025), high=quantile(v,.975))
                                    for label,v in samples.items()})
    (directory/"inference.json").write_text(json.dumps(test,indent=2,allow_nan=False)+"\n")


def self_check():
    # A strict interior optimum, duplicate risks, an infeasible budget, and a
    # downside-risk endpoint. A pure-arm-only comparison fails the first case.
    result = frontier({"safe": (0., 2.), "tied": (0., 1.), "fast": (.5, 10.)}, .25)
    if result != (6., "safe", "fast", .5) or frontier({"x": (.1,1)}, 0) is not None:
        raise AssertionError("mixture LP")
    if abs(exact_upper(0,20,.05) - (1-.05**(1/20))) > 1e-14:
        raise AssertionError("zero-event exact bound")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", type=Path, default=ROOT/"results/final")
    parser.add_argument("--use-existing-direct", action="store_true",help="read the supplied clean-ablation registry; default regenerates it")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if not args.use_existing_direct:
        subprocess.run([sys.executable,ROOT/"scripts/direct_ablations.py","--jobs",str(args.jobs),
                        "--output",args.dir/"direct.csv","--primary-dir",args.dir],check=True)
    self_check()
    compute(args.dir)
