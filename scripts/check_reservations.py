"""Exercise the live compound arbiter and independently check continuous cell clearances."""
import argparse
from collections import Counter
import itertools
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from check_final_bays import certificate
from experiments.final_routes import CELL_MM, Reservation, TRACK, cell_geometry, conflicts_for, world
from experiments.navigation import RADIUS, SCENES


def norm_to_segment(p, a, b):
    dx,dy = b[0]-a[0],b[1]-a[1]
    denom = dx*dx+dy*dy
    t = min(1.,max(0.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/denom)) if denom else 0.
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def orientation(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def separation(a,b,c,d):
    if (orientation(a,b,c)*orientation(a,b,d)<0 and orientation(c,d,a)*orientation(c,d,b)<0):
        return 0.
    return min(norm_to_segment(a,c,d),norm_to_segment(b,c,d),norm_to_segment(c,a,b),norm_to_segment(d,a,b))


def pieces(path):
    cells=[]
    for k in range(path.last_mm//CELL_MM+1):
        start=min(path.length,k*CELL_MM/1000)
        end=min(path.length,(k+1)*CELL_MM/1000)
        points=[path.position(s) for s in [start,*(v for v in path.knots if start<v<end),end]]
        cells.append(list(zip(points,points[1:])))
    return cells


def check_geometry(w, counts):
    pts=[cell_geometry(p) for p in w.paths]
    parts=[pieces(p) for p in w.paths]
    required=2*RADIUS+TRACK.reference_clearance
    for i,path in enumerate(w.paths):
        table=conflicts_for(i,pts,w.obstacles,w.bounds)
        for k,segments in enumerate(parts[i]):
            forbidden={peer:(lo,hi) for peer,lo,hi in table[k]}
            if len(w.paths) not in forbidden:
                for a,b in segments:
                    if min(min(p[0]-w.bounds[0],w.bounds[1]-p[0],p[1]-w.bounds[2],w.bounds[3]-p[1])
                           for p in (a,b)) < RADIUS+TRACK.reference_clearance:
                        raise AssertionError("unsafe wall cell")
                    if any(norm_to_segment((x,y),a,b)<r+RADIUS+TRACK.reference_clearance for x,y,r in w.obstacles):
                        raise AssertionError("unsafe obstacle cell")
                counts["continuous static cells"]+=1
            for j in range(i):
                low,high=forbidden.get(j,(1,0))
                for l,others in enumerate(parts[j]):
                    if low<=l<=high:
                        continue
                    # Axis-aligned bounding boxes give an independent cheap bound.
                    for a,b in segments:
                        for c,d in others:
                            if (min(a[0],b[0])-max(c[0],d[0])>required or
                                min(c[0],d[0])-max(a[0],b[0])>required or
                                min(a[1],b[1])-max(c[1],d[1])>required or
                                min(c[1],d[1])-max(a[1],b[1])>required):
                                continue
                            if separation(a,b,c,d) < required:
                                raise AssertionError("admitted overlapping continuous cell pair")
                    counts["continuous pair cells"]+=1


def check_latch(scene, w, counts):
    kernel=w.safety.kernel
    # Group zero is staged at the bay. Group one is upstream. Hold radio or
    # duplicate either peer's event, give either side of the release band, or
    # certify its exit. Exhaust three successive observations per active peer.
    low=[*w.bay_mm[:2],0,0]
    high=low.copy()
    for actions in itertools.product(range(4),repeat=6):
        token=Reservation(scene,w,groups=((0,1),(2,3)))
        token.step(0,low,high,kernel)
        if token.owner!=0:
            raise AssertionError(f"bay/compound exit infeasible for {scene}")
        good=[0,0]
        last=[0,0]
        released=False
        for t,action in enumerate(actions,1):
            actor=(t-1)%2
            seq=last[actor] if action==1 else t
            q=w.exit_mm[actor]+(39 if action==2 else 40)
            if action:
                token.observe(actor,seq,q)
                if seq>last[actor]:
                    last[actor]=seq
                    good[actor]=good[actor]+1 if action==3 else 0
            released=released or min(good)>=2
            token.step(t,low,high,kernel)
            if (token.status[0]=="done")!=released or (not released and token.owner!=0):
                raise AssertionError(f"premature/unobserved release {scene} {actions}")
            counts["arbiter transition prefixes"]+=1
    # No-message ticks can be arbitrarily repeated: after a year without
    # either exit observation the token must still be owned.
    t=Reservation(scene,w,groups=((0,1),(2,3)))
    t.step(0,low,high,kernel)
    t.step(25*3600*24*365,low,high,kernel)
    if t.owner!=0:
        raise AssertionError("timeout vacated occupancy")
    counts["unresolved outage retains occupancy"]+=1



def check_on_route_owners(scene,w,counts):
    token=Reservation(scene,w)
    low=list(w.bay_mm) if scene=="crossing" else [*w.bay_mm[:2],0,0]
    hi=low.copy()
    token.step(1,low,hi,w.safety.kernel)
    if set(token.active_owners)!={0,1}:
        raise AssertionError(f"parallel disjoint grants or crossing exclusion failed on {scene}")
    for i in (0,1):
        for j in (0,1):
            if i==j:
                continue
            # Through the two independent end planes the certified authority
            # must be available even with both agents braking at arbitrary phases.
            floor,ceiling=token.footprint(low,hi)
            target=w.exit_mm[i]+60
            if w.safety.authorize(i,floor,ceiling,target,target)<target:
                raise AssertionError("concurrent reservations overlap")
            counts["live disjoint exit pairs"]+=1
    for i in (0,1):
        token.observe(i,2,w.exit_mm[i]+100)
        token.observe(i,2,w.exit_mm[i]+100)
    token.step(10,low,hi,w.safety.kernel)
    if set(token.active_owners)!={0,1}:
        raise AssertionError("duplicate release")
    for i in (0,1):
        low[i]=hi[i]=w.exit_mm[i]+1100
        token.observe(i,11,low[i])
    token.step(12,low,hi,w.safety.kernel)
    if token.last_exit!=12 or any(token.status[i]!="done" for i in (0,1)):
        raise AssertionError("qualified observations did not clear ownership")
    if scene=="crossing" and set(token.active_owners)!={2,3}:
        raise AssertionError("fair crossing handover")
    counts["production ownership histories"]+=1


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,default=ROOT/"results/final/reservations.json")
    path=p.parse_args().output
    counts=Counter()
    for scene in SCENES:
        w=world(scene,41,"native")
        check_geometry(w,counts)
        check_latch(scene,w,counts)
        check_on_route_owners(scene,w,counts)
    orders=certificate()
    reference=ROOT/"results/final/feasible_orders.json"
    if json.dumps(orders,indent=2)+"\n" != reference.read_text():
        raise ValueError("feasible departure orders differ from archived certificate")
    record=dict(scenes=SCENES, geometry_seed=41, checks=dict(counts), total=sum(counts.values()))
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(record,indent=2)+"\n")
    print(record)


if __name__=="__main__":
    main()
