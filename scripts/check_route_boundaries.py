"""Finite blackout interventions and offset metamorphic checks on the primary path."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from experiments.navigation import DT, HORIZON, SCENES
from statistics_report import write_csv

HORIZON_TICKS = round(HORIZON/DT)
# No intervention, an interruption on approach, one across the choke, permanent loss.
BLACKOUTS = ((0,0), (88,118), (88,188), (88,438), (0,HORIZON_TICKS+1))
SEEDS = (41,42,43,44)


def trial(spec):
    from experiments.final_simulation import run
    scene,seed,blackout,offset = spec
    row = run(scene, "bursty", seed, "B-Full", blackout_ticks=blackout, clock_offset_s=offset)
    return dict(start_tick=blackout[0], end_tick=blackout[1], offset_s=offset, **row)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--output", type=Path, default=ROOT/"results/final/boundary.csv")
    args = p.parse_args()
    specs = list(product(SCENES, SEEDS, BLACKOUTS, (0,)))
    specs += list(product(SCENES, SEEDS[:1], (BLACKOUTS[0], BLACKOUTS[2]), (30,-30)))
    specs += list(product(("order-swap",), SEEDS, (BLACKOUTS[0],), (0,)))
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(trial,specs))
    zero = {(r["scene"],r["seed"],r["start_tick"],r["end_tick"]):r for r in rows if r["offset_s"] == 0}
    for r in rows:
        if r["violation"] or r["collision"]:
            raise ValueError(f"protected reserve breach {r}")
        if (r["start_tick"],r["end_tick"]) == (0,HORIZON_TICKS+1) and r["completed_agents"]:
            raise ValueError("completed without initial authorization")
        if r["scene"]=="order-swap" and r["all_completed"]:
            raise ValueError("impossible lane interchange reported complete")
        if r["offset_s"]:
            ref = zero[r["scene"],r["seed"],r["start_tick"],r["end_tick"]]
            for k in ("all_completed", "safe_completed", "completed_agents", "min_clearance",
                      "min_pair_clearance_m", "deadlock", "throughput_agents_min", "tx_bytes"):
                if r[k] != ref[k]:
                    raise ValueError(f"offset changed {k} on {r['scene']}")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    write_csv(args.output,rows)
    print(f"{len(rows)} primary-route interventions and offset cases passed",flush=True)


if __name__ == "__main__":
    main()
