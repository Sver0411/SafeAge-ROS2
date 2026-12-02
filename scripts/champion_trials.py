#!/usr/bin/env python3
"""Freeze and replay paired seed bundles for the champion simulation contract."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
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
from synthesis.policy import Service, ordered_lane_certificate
from synthesis.d_port import DPort
from experiments.final_routes import world
from statistics_report import write_csv

DIR = ROOT/"results/champion"
SPEC = ROOT/"synthesis/registration.json"
INPUTS = ("scripts/champion_trials.py", "experiments/final_simulation.py",
          "experiments/final_routes.py", "experiments/final_score.py", "experiments/final_score.cpp",
          "experiments/evaluation.cpp", "experiments/wireless.py", "experiments/navigation.py",
          "experiments/calibration.py", "native/final_kernel.cpp", "native/final_kernel.py",
          "native/protocol.py", "synthesis/policy.py", "synthesis/d_port.py",
          "synthesis/track_d/progress_policy.py", "synthesis/track_d/reservation.py",
          "synthesis/track_d/model.json", "synthesis/track_d/reference.py")


def inputs():
    return {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in INPUTS}


def dispatch(task):
    scene, regime, seed, named, chosen = task
    full = POLICIES["B-Full"]
    service = None
    if chosen == "Champion":
        policy, service = full, Service()
    elif chosen == "Champion-FIFO":
        policy, service = full, Service(fifo=True)
    elif chosen == "D-CommonPort":
        policy, service = replace(full, forecast=False, copy="off"), DPort()
    elif chosen == "B-NoConf":
        policy = replace(full, forecast=False)
    elif chosen == "B-NoSched":
        policy = replace(full, critical=False)
    elif chosen == "B-NoCopy":
        policy = replace(full, copy="off")
    elif chosen == "B-NoReservation":
        policy = replace(full, reserve=False)
    else:
        policy = chosen
    row = run(scene, regime, seed, policy, service=service, tail_mode="retain")
    return dict(row, policy=named, method=named, chosen=chosen,
                directed_departure_order=int(ordered_lane_certificate(world(scene,seed,"native"))))


def summaries(rows, spec):
    arms = spec["arms"]
    bundles = spec["seeds"]
    by_key = {(r["policy"],r["scene"],r["regime"],r["seed"]):r for r in rows}
    cells = list(product(spec["scenes"], spec["regimes"]))
    assert len(by_key) == len(rows) == len(arms)*len(bundles)*len(cells)
    clusters = {a: [[by_key[a,s,r,z] for s,r in cells] for z in bundles] for a in arms}
    n = len(bundles)
    alpha = .05/(3*len(arms)-2)
    out = {}
    def upper(events):
        lo, hi = events/n, 1.
        for _ in range(58):
            p = (lo+hi)/2
            cdf = sum(math.comb(n,k)*p**k*(1-p)**(n-k) for k in range(events+1))
            if cdf > alpha:
                lo = p
            else:
                hi = p
        return hi
    for arm, groups in clusters.items():
        events = sum(any(r["violation"] for r in group) for group in groups)
        out[arm] = dict(episodes=n*len(cells), throughput=fmean(r["throughput_agents_min"] for g in groups for r in g),
                        safe_completions=sum(r["safe_completed"] for g in groups for r in g),
                        event_episodes=sum(r["violation"] for g in groups for r in g),
                        event_bundles=events, population_risk_upper=upper(events))
    key = "Champion"
    comparisons = {}
    for arm in arms[1:]:
        pair = {}
        for metric, width in (("throughput_agents_min", 80), ("safe_completed", 2)):
            d = [fmean(a[metric]-b[metric] for a,b in zip(g,h))
                 for g,h in zip(clusters[key],clusters[arm])]
            # One-sided simultaneous paired Hoeffding, on independent seed bundles.
            pair[metric] = dict(delta=fmean(d), lower=fmean(d)-width*math.sqrt(math.log(1/alpha)/(2*n)),
                                wins=sum(x>0 for x in d), losses=sum(x<0 for x in d), ties=d.count(0))
        comparisons[arm] = pair
    # One inequality plus normalization implies at most two nonzero weights.
    choices = [(out[a]["throughput"],a,1.,"") for a in arms[1:]
               if out[a]["event_episodes"]/out[a]["episodes"]<=spec["risk_budget"]]
    for a,b in product(arms[1:],repeat=2):
        ra=out[a]["event_episodes"]/out[a]["episodes"]
        rb=out[b]["event_episodes"]/out[b]["episodes"]
        if ra < spec["risk_budget"] < rb:
            weight=(rb-spec["risk_budget"])/(rb-ra)
            choices.append((weight*out[a]["throughput"]+(1-weight)*out[b]["throughput"],a,weight,b))
    optimum=max(choices, default=None)
    feasible_completion=max((w*out[a]["safe_completions"]+(1-w)*out[b]["safe_completions"]
                             if b else out[a]["safe_completions"] for _,a,w,b in choices),default=None)
    passed=(out[key]["population_risk_upper"] <= spec["risk_budget"] and
            all(d["throughput_agents_min"]["lower"] > spec["throughput_margin"]
                and d["safe_completed"]["lower"] > -spec["completion_margin"] for d in comparisons.values()))
    return dict(bundles=n, cells_per_bundle=len(cells), alpha_per_bound=alpha, arms=out,
                paired=comparisons, empirical_throughput_hull=optimum, empirical_safe_completion_hull_count=feasible_completion,
                population_dominance=passed,
                geometry_scope_by_scene={s:sum(ordered_lane_certificate(world(s,z,"native")) for z in bundles)
                                         for s in spec["scenes"]})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs",type=int,default=6)
    parser.add_argument("--output",type=Path,default=DIR)
    parser.add_argument("--dev",action="store_true")
    args=parser.parse_args()
    spec=json.loads(SPEC.read_text())
    if not args.dev and inputs()!=spec["source_sha256"]:
        parser.error("frozen policy or scorer source changed")
    args.output.mkdir(parents=True,exist_ok=True)
    seeds=spec["development"] if args.dev else spec["seeds"]
    arms=spec["arms"]
    def grid(seeds, arms, choices):
        tasks=[(s,r,z,a,choices.get(s,a) if a=="Scene-Switch-Retuned" else
                spec["original_switch"].get(s,a) if a=="Scene-Switch-Original" else a)
               for z,s,r,a in product(seeds,spec["scenes"],spec["regimes"],arms)]
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            return list(pool.map(dispatch,tasks,chunksize=len(arms)))

    if args.dev:
        dev_arms=[a for a in arms if a not in ("Champion","Scene-Switch-Retuned","Scene-Switch-Original")]
        dev=grid(seeds,dev_arms,{})
        switches={}
        for s in spec["scenes"]:
            def score(a):
                group=[r for r in dev if r["scene"]==s and r["policy"]==a]
                return (max(0,fmean(r["violation"] for r in group)-spec["risk_budget"]),
                        -fmean(r["throughput_agents_min"] for r in group),
                        -fmean(r["safe_completed"] for r in group),a)
            switches[s]=min(dev_arms,key=score)
        write_csv(args.output/"development.csv",dev)
        (args.output/"switch.json").write_text(json.dumps(switches,indent=2)+"\n")
        print(switches,flush=True)
        return
    rows=grid(seeds,arms,spec["retuned_switch"])
    write_csv(args.output/"paired.csv",rows)
    late=[run("bottleneck","outage",seed,"B-Full",tail_mode="retain") for seed in (105,109,116)]
    write_csv(args.output/"late_replay.csv",late)
    summary=summaries(rows,spec)
    (args.output/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
    print(f"{len(rows)} episodes in {len(seeds)} paired bundles",flush=True)


if __name__=="__main__":
    main()
