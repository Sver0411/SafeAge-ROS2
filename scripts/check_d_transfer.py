"""Check the comparator's shared-plant rules against an independent exact oracle."""
import argparse
from fractions import Fraction
import json
import math
from pathlib import Path
import random
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from experiments.d_lead import TailLead, TrackDService


def check():
    rng=random.Random(41921)
    estimator=TailLead(4)
    scheduler=TrackDService(4)
    history=[[] for _ in range(4)]
    queues=[0]*4
    count=0
    for tick in range(1,4097):
        i=rng.randrange(4)
        elapsed=rng.randrange(1,50)
        estimator.delivery(i,elapsed)
        samples=history[i]
        samples.append(max(0,min(560,40*elapsed)-160))
        sample=sorted(samples[-16:])
        n=len(sample)
        rank=math.ceil(Fraction(3*(n+1),4))
        if rank>n:
            expected=14
        else:
            # Four copies of each empirical order statistic permit an exact
            # upper-quarter tail with atoms and a fractional final observation.
            tail=sum(sorted(sample*4,reverse=True)[:n])
            expected=min(14,math.ceil(Fraction(160+max(sample[rank-1],math.ceil(Fraction(tail,n))+16),40)))
        state=[(0.,0.,rng.uniform(-.5,.5),rng.uniform(-.5,.5)) for _ in range(4)]
        ages=[rng.randrange(200)*.04 for _ in range(4)]
        prob=[rng.random() for _ in range(4)]
        gaps=[rng.uniform(-.2,4.) for _ in range(4)]
        chosen=scheduler.grant(state,ages,[0]*4,prob,gaps)
        gains=[]
        costs=[]
        for j in range(4):
            a=40+round(1000*ages[j])
            cost=min(60,max(1,round(a/(15*(.25+max(0.,gaps[j]))))))
            gain=round(prob[j]*a*(.20+math.hypot(*state[j][2:])))
            gains.append(8*gain+queues[j]*round(prob[j]*cost))
            costs.append(cost)
        ok=rng.randrange(2)
        scheduler.feedback(chosen,ok)
        queues=[max(0,q+(0 if ok and j==chosen else costs[j])-6) for j,q in enumerate(queues)]
        if estimator.lead[i]!=expected or chosen!=gains.index(max(gains)) or queues!=scheduler.queues:
            raise ValueError(f"Shared-plant comparator mismatch at tick {tick}")
        count+=1
    return dict(lead_updates=count,grant_and_queue_updates=count,seed=41921)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,default=ROOT/"results/final/d_transfer.json")
    path=p.parse_args().output
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(check(),indent=2)+"\n")
