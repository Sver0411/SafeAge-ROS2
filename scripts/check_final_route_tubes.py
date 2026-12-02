"""Independently integrate each applied hold and audit the claimed live arc intervals."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from experiments.final_simulation import DT, Stream, run
from experiments.final_routes import A, world
from experiments.navigation import SCENES
from experiments.wireless import REGIMES


def check_case(scene,regime,seed,policy,counts,**kwargs):
    paths=world(scene,seed,"native").paths
    position=[0.]*4
    velocity=[0.]*4
    actors={}
    original_init=Stream.__init__
    original_window=Stream.reachable
    def register(self,kernel):
        actors[self]=len(actors)
        original_init(self,kernel)
    def check_window(self,tick):
        lower,upper=original_window(self,tick)
        i=actors[self]
        s,v=position[i],velocity[i]
        # Explicitly integrate the independent maximal grid brake, without
        # the algebraic stop-distance formula used in the controller.
        stop=s
        while v>1.e-12:
            w=max(0.,v-A*DT)
            stop+=(v+w)*DT/2
            v=w
        if lower>1000*s+1.e-5 or upper<1000*stop-1.e-5:
            raise AssertionError((scene,regime,seed,policy,tick,i,lower,1000*s,1000*stop,upper))
        counts["realized states inside interval"]+=1
        counts["full discrete brake inside interval"]+=1
        return lower,upper
    def integrate(row):
        _,_,_,_,_,_,ends,_,_,_,_,actions,*_=row
        for i,((ax,ay),p) in enumerate(zip(actions,paths)):
            s,v=position[i],velocity[i]
            dx,dy=p.unit[p.segment(s)]
            a=ax*dx+ay*dy
            w=max(0.,v+a*DT)
            position[i]=s+(v+w)*DT/2
            velocity[i]=w
            if (math.hypot(ax,ay)>A+1.e-8 or position[i]*1000>ends[i]+1.e-5
                    or abs(ax*dy-ay*dx)>1.e-7):
                raise AssertionError(("invalid applied hold",scene,regime,seed,policy,row[0],i))
            counts["applied endpoint and acceleration checks"]+=1
    with patch.object(Stream,"__init__",register),patch.object(Stream,"reachable",check_window):
        result=run(scene,regime,seed,policy,audit=integrate,**kwargs)
    if result["violation"] or result["collision"]:
        raise AssertionError(result)
    counts["rollouts"]+=1


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"results/final/route_tubes.json")
    args=parser.parse_args()
    counts=Counter()
    for scene in SCENES:
        for regime in REGIMES:
            check_case(scene,regime,3,"B-Full",counts)
            check_case(scene,regime,4,"R0-F0-FIFO",counts)
        check_case(scene,"bursty",2,"B-BlindCopy",counts,blackout_ticks=(100,10**6),clock_offset_s=-30)
        check_case(scene,"outage",2,"Local-B-Full",counts,clock_offset_s=30)
    record={"scope":"Development routes. Independent true arclength and full brake at every estimator call.",**counts}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(record,indent=2)+"\n")
    print(record)


if __name__=="__main__":
    main()
