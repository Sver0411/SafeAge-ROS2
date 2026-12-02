#!/usr/bin/env python3
"""Export the champion route collision rows and route identities for the C++ chain."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.final_routes import Path as Route, cell_geometry, conflicts_for, world
from synthesis.policy import ordered_lane_certificate


def course(scene, seed, dense):
    if dense:
        # Intersecting approaches create many entries while all 64 starts
        # remain independently occupiable. This commissioned load is separate
        # from the synthetic all-peer historical timing fixture.
        routes = tuple(Route([(r*math.cos(2*math.pi*i/64),r*math.sin(2*math.pi*i/64))
                              for r in (6.2,-.8)]) for i in range(64))
        return routes, [], (-8.,8.,-8.,8.), [4200]*64, [5700]*64, False
    w = world(scene,seed,"python")
    return w.paths,w.obstacles,w.bounds,w.bay_mm,w.exit_mm,ordered_lane_certificate(w)


def export(path, scene, seed, dense=False):
    routes, obstacles, bounds, bays, exits, ordered = course(scene,seed,dense)
    centers = [cell_geometry(r) for r in routes]
    payload = dict(points=[r.points for r in routes],obstacles=obstacles,bounds=bounds,
                   bays=bays,exits=exits,ordered=ordered)
    fingerprint = hashlib.sha256(json.dumps(payload,sort_keys=True).encode()).digest()
    with path.open("w") as f:
        print("SAB-ROUTE-1",len(routes),int(ordered),file=f)
        for i,p in enumerate(routes):
            tag = int.from_bytes(hashlib.sha256(fingerprint+bytes([i])).digest()[:4],"big") & 0x7fffffff
            if not tag:
                raise ValueError("zero commissioning identity")
            print(tag,math.ceil(1000*p.length),bays[i],exits[i],len(p.points),file=f)
            for xy in p.points:
                print(*xy,file=f)
            for row in conflicts_for(i,centers,obstacles,bounds):
                print(len(row),*(a for triple in row for a in triple),file=f)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output",type=Path)
    ap.add_argument("--scene",default="crossing",choices=("crossing","corridor","bottleneck"))
    ap.add_argument("--seed",type=int,default=4)
    ap.add_argument("--dense",action="store_true")
    args=ap.parse_args()
    export(args.output,args.scene,args.seed,args.dense)
