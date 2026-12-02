"""Enumerate feasible entrance-to-goal orders on the actual initial/staged primary maps."""
import argparse
from collections import Counter
from functools import lru_cache
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from experiments.final_routes import CELL_MM, world
from experiments.navigation import SCENES


def enumerate_orders(w):
    # Stage the lane leaders before their followers. A stopped vehicle may
    # occupy a finite cell behind the nominal bay shared by a following route.
    parked=[0]*4
    for i in range(4):
        parked[i]=w.safety.authorize(i,parked,parked,w.bay_mm[i],w.bay_mm[i])
    # At each subset of cleared routes, cars are either at their staged
    # position or their terminal goal. Certify each possible next car from
    # its staging place all the way to goal, including the reserved exit.
    stuck=[]
    @lru_cache(maxsize=16)
    def paths(mask):
        if mask==15:
            return [()]
        low=[math.floor(1000*w.paths[i].length) if mask&(1<<i) else parked[i] for i in range(4)]
        high=[w.paths[i].last_mm if mask&(1<<i) else parked[i] for i in range(4)]
        orders=[]
        enabled=0
        for i in range(4):
            if mask&(1<<i):
                continue
            end=w.paths[i].last_mm
            if w.safety.authorize(i,low,high,end,end)>=end:
                enabled+=1
                orders.extend((i,)+rest for rest in paths(mask|1<<i))
        if not enabled:
            stuck.append(mask)
        return orders
    complete=paths(0)
    return parked,complete,stuck


def certificate():
    result={"scope":"Static departure-order feasibility on frozen 40-mm route map. Development seeds 0..19.",
            "staging_order":[0,1,2,3],"cell_mm":CELL_MM,"scenes":{}}
    for scene in SCENES:
        counts=Counter()
        staged=0
        worst=0
        witness=[]
        stalled_subsets=0
        for seed in range(20):
            w=world(scene,seed,"native")
            parked,routes,stuck=enumerate_orders(w)
            stalled_subsets+=len(stuck)
            if not routes:
                raise AssertionError((scene,seed,parked))
            counts[len(routes)]+=1
            staged+=sum(p==b for p,b in zip(parked,w.bay_mm))
            worst=max(worst,max(b-p for p,b in zip(parked,w.bay_mm)))
            witness.append("".join(map(str,routes[0])))
        result["scenes"][scene]={"maps_with_complete_order":sum(counts.values()),
            "number_of_complete_orders_histogram":dict(sorted(counts.items())),
            "reachable_nonterminal_subsets_with_no_departure":stalled_subsets,
            "first_valid_order_by_seed":witness,"actors_reaching_nominal_bay":staged,
            "max_follower_setback_mm":worst}
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"results/final/feasible_orders.json")
    args=parser.parse_args()
    result=certificate()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result["scenes"]))


if __name__=="__main__":
    main()
