#!/usr/bin/env python3
"""Check whether retained simulator authority can restart after first joint rest."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from functools import lru_cache
import json
from pathlib import Path
import sys
from types import ModuleType
from unittest.mock import patch

import champion_trials

ROOT = champion_trials.ROOT
SCORER = ROOT/"experiments/final_simulation.py"
LOOP = "        while any(vi>0 for vi in v):"
STRICT = """        def can_resume():
            next_ns=(decisions+tail_steps+1)*DT_NS
            for i,p in enumerate(paths):
                local=lambda t:round(t*(1+drift[i]))+off[i]
                if receivers[i].covers(local(next_ns),local(next_ns+DT_NS)):
                    k=p.segment(q[i])
                    room=min(p.knots[k+1],endpoint[i]*.001)-q[i]
                    if kernel.speed_step(0.,room,vcap[i]*.001,A,DT)>0:
                        return True
            return False

        while any(vi>0 for vi in v) or (tail_mode=="retain" and can_resume()):"""
KEYS = ("policy","scene","regime","seed")
OUTCOMES = ("tail_ticks","rest_s","safe_completed","violation","min_clearance")


@lru_cache(maxsize=1)
def sensitivity_replay():
    # A stationary state with no next eligible positive step remains
    # stationary because no later packet can extend its local lease.
    source = SCORER.read_text()
    if source.count(LOOP) != 1:
        raise ValueError("frozen simulator tail seam differs")
    name = "experiments.terminal_quiescence"
    module = ModuleType(name)
    module.__file__ = str(SCORER)
    module.__package__ = "experiments"
    sys.modules[name] = module
    exec(compile(source.replace(LOOP,STRICT),str(SCORER),"exec"),module.__dict__)
    return module.run


def replay(row):
    task = (row["scene"],row["regime"],int(row["seed"]),row["policy"],row["chosen"])
    with patch.object(champion_trials,"run",sensitivity_replay()):
        actual = champion_trials.dispatch(task)
    changes = {m:dict(registered=float(row[m]),quiescent=actual[m]) for m in OUTCOMES
               if abs(float(row[m])-float(actual[m]))>1e-9}
    return dict(key={k:row[k] for k in KEYS},changes=changes) if changes else None


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs",type=int,default=2)
    parser.add_argument("--output",type=Path,default=ROOT/"results/champion/terminal-quiescence.json")
    args=parser.parse_args()
    with (ROOT/"results/champion/paired.csv").open(newline="") as f:
        rows=[row for row in csv.DictReader(f) if row["all_completed"]=="0"]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        changes=[item for item in pool.map(replay,rows,chunksize=12) if item]
    result=dict(scope="All incomplete episodes in the preregistered extended evaluation. Diagnostic extends any first joint rest "
                      "that can resume within already-installed authority, without dispatch or mission credit.",
                incomplete_episodes=len(rows),changed_tail_episodes=len(changes),
                changed_clearance_episodes=sum("min_clearance" in row["changes"] for row in changes),
                changed_safety_episodes=sum("violation" in row["changes"] for row in changes),
                changed_completion_episodes=sum("safe_completed" in row["changes"] for row in changes),changes=changes)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print(f"{len(rows)} incomplete episodes, {len(changes)} revised tails",flush=True)
