#!/usr/bin/env python3
"""Stress-test registered margins using development-only variability and hypothetical risk."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
import math
from pathlib import Path
from random import Random
from statistics import fmean

from champion_trials import ROOT, dispatch

ARMS = ("Champion", "Scene-Switch-Original", "Scene-Switch-Retuned")
METRICS = ("throughput_agents_min", "safe_completed")
WIDTHS = (80, 2)
DRAWS = 512


def development(spec, jobs):
    tasks = [(s,r,z,a,switch.get(s,a)) for z,s,r in product(spec["development"],spec["scenes"],spec["regimes"])
             for a,switch in zip(ARMS,({},spec["original_switch"],spec["retuned_switch"]))]
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        rows=list(pool.map(dispatch,tasks,chunksize=len(ARMS)))
    outcome = {(r["seed"],r["scene"],r["regime"],r["policy"]):r for r in rows}
    differences = [[fmean(outcome[z,s,r,ARMS[0]][m]-outcome[z,s,r,a][m]
                         for s,r in product(spec["scenes"],spec["regimes"]))
                    for a,m in product(ARMS[1:],METRICS)] for z in spec["development"]]
    means = [fmean(col) for col in zip(*differences)]
    centered = [[x-m for x,m in zip(row,means)] for row in differences]
    return means, centered


def risk_cutoffs(n, limit, alpha):
    log_odds=math.log(limit/(1-limit))
    terms=[math.exp(math.lgamma(n+1)-math.lgamma(i+1)-math.lgamma(n-i+1)
                    +n*math.log1p(-limit)+i*log_odds) for i in range(n+1)]
    cumulative=0.
    certified=-1
    excluded=n+1
    for i,value in enumerate(terms):
        if 1-cumulative<alpha and excluded==n+1:
            excluded=i
        cumulative+=value
        if cumulative<=alpha:
            certified=i
    return certified,excluded


def binomial(n, p, rng):
    return sum(rng.random()<p for _ in range(n)) if p else 0


def planning(spec, centered):
    rng=Random(4150912)
    alpha=.05/(3*len(spec["arms"])-2)
    design=(
        ("rare-event",.15,.00,0.,.00,.01),
        ("correlated-near-budget",.15,.00,.01,.03,.04),
        ("large-progress-effect",4.,.10,.005,.005,.045),
    )
    output=[]
    for n,(label,advance,completion,common,own,comparator) in product((144,512,2048),design):
        risk_max, excluded=risk_cutoffs(n,spec["risk_budget"],alpha)
        noise_scale=1/math.sqrt((len(centered)-1)*n)
        method_limits=(spec["throughput_margin"],-spec["completion_margin"])
        halfwidth=[width*math.sqrt(math.log(1/alpha)/(2*n)) for width in WIDTHS]
        certified=pair_win=joint=excluded_control=0
        for _ in range(DRAWS):
            # A shared event uses up every arm's same bundle draw. The
            # conditional residual rates apply only outside that event.
            shared=binomial(n,common,rng)
            risk=shared+binomial(n-shared,own,rng)
            contender=shared+binomial(n-shared,comparator,rng)
            weights=[rng.gauss(0.,1.)*noise_scale for _ in centered]
            observed=[true+sum(w*r[i] for w,r in zip(weights,centered))
                      for i,true in enumerate((advance,completion)*2)]
            progress=all(value-halfwidth[i%2]>method_limits[i%2] for i,value in enumerate(observed))
            certified+=risk<=risk_max
            pair_win+=progress
            joint+=(risk<=risk_max and progress)
            excluded_control+=contender>=excluded
        output.append(dict(bundles=n,scenario=label,assumed_throughput_delta=advance,assumed_completion_delta=completion,
                           assumed_shared_event_probability=common,conditional_B_event_probability=own,
                           conditional_comparator_event_probability=comparator,draws=DRAWS,
                           risk_passes=certified,paired_progress_passes=pair_win,joint_passes=joint,
                           near_budget_comparator_excluded=excluded_control))
    return output


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs",type=int,default=2)
    parser.add_argument("--output",type=Path,default=ROOT/"results/champion/design-sensitivity.json")
    args=parser.parse_args()
    spec=json.loads((ROOT/"synthesis/registration.json").read_text())
    means,centered=development(spec,args.jobs)
    data=dict(scope="Supplemental design sensitivity. Centered Gaussian bundle means preserve the development "
                    "covariance between rate and completion and between the two switches. Hypothetical events "
                    "share a cross-arm bundle shock. The power model assumes event/progress independence.",
              development_seeds=spec["development"],contrasts=ARMS[1:],metrics=METRICS,
              development_means=means,scenarios=planning(spec,centered))
    args.output.write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
