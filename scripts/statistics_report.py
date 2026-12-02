"""Seed-clustered descriptive estimates and paired inference from the trial registry."""
import argparse
import csv
from collections import defaultdict
from functools import lru_cache
import json
import math
from operator import itemgetter
from pathlib import Path
import random
from statistics import mean

ROOT = Path(__file__).resolve().parents[1]
METHODS = ("SafeAge-ROS2", "Vanilla-CBF+FIFO", "Vanilla-CBF+EDF", "Vanilla-CBF+MaxWeight-AoI",
           "Static-WorstCase-CBF", "SafeAge-NoConf", "SafeAge-NoSched", "Oracle-ZeroDelay")
OURS = METHODS[0]
# The constant factor converts fractions to percentage points where appropriate.
METRICS = {
    "violation": ("Violation (%)", 100),
    "collision": ("Collision (%)", 100),
    "min_pair_clearance_m": ("Min. pair gap (m)", 1),
    "min_clearance": ("Min. geometric gap (m)", 1),
    "censored_time_s": ("Capped time (s)", 1),
    "all_completed": ("Fleet completion (%)", 100),
    "throughput_agents_min": ("Throughput (robots/min)", 1),
    "deadlock": ("Deadlock (%)", 100),
    "control_effort": ("Effort", 1),
    "emergency_fraction": ("Fallback ticks (%)", 100),
    "safe_stop_fraction": ("Full backup orders (%)", 100),
    "stopped_fraction": ("Stopped robot-ticks (%)", 100),
}
BOOTSTRAPS = 4096
BOOTSTRAP_SEED = 41031


def read_trials(path):
    with Path(path).open(newline="") as f:
        rows = list(csv.DictReader(f))
    keys = set()
    for row in rows:
        key = tuple(row[k] for k in ("suite", "scene", "regime", "method", "seed"))
        if key in keys:
            raise ValueError(f"duplicate trial {key}")
        keys.add(key)
        if row["method"] not in METHODS:
            raise ValueError(f"unknown method {key}")
        for m in METRICS:
            if not math.isfinite(float(row[m])):
                raise ValueError(f"invalid {m} in {key}")
        for m in ("collision", "violation", "deadlock", "all_completed"):
            if float(row[m]) not in (0.0, 1.0):
                raise ValueError(f"invalid incidence {m}")
        if not 0 <= float(row["emergency_fraction"]) <= 1:
            raise ValueError("invalid fallback fraction")
    if not rows:
        raise ValueError("empty trial archive")
    return rows


@lru_cache(maxsize=16)
def bootstrap_draws(n):
    rng = random.Random(BOOTSTRAP_SEED)
    return tuple(itemgetter(*(rng.randrange(n) for _ in range(n))) for _ in range(BOOTSTRAPS))


def interval(values):
    """Type-7 percentile interval for a seed-cluster mean."""
    center = mean(values)
    if min(values) == max(values):
        return center, center, center
    n = len(values)
    boot = sorted(sum(draw(values)) / n for draw in bootstrap_draws(n))
    def quantile(q):
        x = (len(boot) - 1) * q
        i = int(x)
        return boot[i] + (x - i) * (boot[i + 1] - boot[i])
    return center, quantile(0.025), quantile(0.975)


def sign_test(values):
    """Two-sided exact conditional sign test. Remove exactly tied pairs."""
    wins = sum(v > 0 for v in values)
    losses = sum(v < 0 for v in values)
    n = wins + losses
    return min(1., 2. * sum(math.comb(n, j) for j in range(min(wins, losses) + 1)) / (2 ** n))


def holm(values):
    adjusted = [0.] * len(values)
    prev = 0.
    for i, j in enumerate(sorted(range(len(values)), key=values.__getitem__)):
        prev = max(prev, min(1., (len(values) - i) * values[j]))
        adjusted[j] = prev
    return adjusted


def summarize(rows):
    groups = defaultdict(list)
    for r in rows:
        groups[r["suite"], r["scene"], r["regime"]].append(r)
        if r["suite"] == "main":
            groups["main", "ALL", "ALL"].append(r)
    estimates, effects = [], []
    for (suite, scene, regime), subset in sorted(groups.items()):
        by_method = defaultdict(lambda: defaultdict(list))
        for r in subset:
            by_method[r["method"]][int(r["seed"])].append(r)
        methods = [m for m in METHODS if m in by_method]
        if suite == "main" and methods != list(METHODS):
            raise ValueError(f"incomplete method block {scene}/{regime}")
        if OURS not in methods:
            raise ValueError("missing proposed method")
        seeds = sorted(by_method[OURS])
        cells = {(r["scene"], r["regime"]) for r in subset}
        for m in methods:
            if sorted(by_method[m]) != seeds or any(
                    {(r["scene"], r["regime"]) for r in by_method[m][s]} != cells for s in seeds):
                raise ValueError(f"incomplete paired cells {m}/{scene}/{regime}")
        local = []
        for metric, (_, scale) in METRICS.items():
            reference = None
            for m in methods:
                vals = tuple(mean(float(r[metric]) * scale for r in by_method[m][s]) for s in seeds)
                if m == OURS:
                    reference = vals
                scope = dict(suite=suite, scene=scene, regime=regime, metric=metric,
                             method=m, n_seeds=len(seeds), n_runs=len(seeds)*len(cells))
                avg, lo, hi = interval(vals)
                estimates.append(dict(**scope, mean=avg, ci_low=lo, ci_high=hi))
                if m != OURS:
                    delta = tuple(a-b for a,b in zip(reference, vals))
                    diff, lo, hi = interval(delta)
                    local.append(dict(**scope, difference=diff, ci_low=lo, ci_high=hi,
                                      p_raw=sign_test(delta), n_nonzero=sum(x != 0 for x in delta)))
        for e, p in zip(local, holm([e["p_raw"] for e in local])):
            e["p_holm"] = p
        effects.extend(local)
    return estimates, effects


def write_csv(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def generate(path, out):
    rows = read_trials(path)
    stats, effects = summarize(rows)
    out.mkdir(parents=True, exist_ok=True)
    write_csv(out/"estimates.csv", stats)
    write_csv(out/"paired_effects.csv", effects)
    result = dict(trials=len(rows), independent_seed_ids=len({r["seed"] for r in rows}),
                  bootstrap_draws=BOOTSTRAPS, bootstrap_seed=BOOTSTRAP_SEED,
                  metrics={k:v[0] for k,v in METRICS.items()}, estimates=stats, comparisons=effects)
    (out/"summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=Path, default=ROOT/"results/experiments/runs.csv")
    parser.add_argument("--output-dir", type=Path, default=ROOT/"results/statistics")
    args = parser.parse_args()
    generate(args.trials, args.output_dir)
