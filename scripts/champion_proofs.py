"""Finite release regressions supplementary to the continuous proof."""
from fractions import Fraction as F
from itertools import product
from pathlib import Path
import json
import math
import shlex
import subprocess
import os
import tempfile

from synthesis.contracts import Job, edf, motion_increment, response_bound, traversal_bound
from synthesis.information import exact_game
from native.final_kernel import Kernel
from experiments.final_routes import world
from synthesis.policy import ordered_lane_certificate
from commission_route import export
from statistics_report import write_csv

ROOT=Path(__file__).resolve().parents[1]


def edf_oracle(jobs,t=0,left=None):
    remaining=left if left is not None else tuple(j.attempts for j in jobs)
    if not any(remaining):
        return True
    if any(units and j.deadline<=t for j,units in zip(jobs,remaining)):
        return False
    for i, j in enumerate(jobs):
        if remaining[i] and j.release<=t:
            parts=remaining[:i]+(remaining[i]-1,)+remaining[i+1:]
            if edf_oracle(jobs,t+1,parts):
                return True
    return edf_oracle(jobs,t+1,remaining)


def checks(output):
    work=tuple(Job(a,b,k) for a,b,k in product(range(3),range(1,5),(1,2)) if a<b)
    schedules=0
    for jobs in product(work,repeat=3):
        assert (edf(jobs) is not None)==edf_oracle(jobs),jobs
        schedules+=1
    delta=motion_increment(1200,0,200_000_000,35)
    assert delta==24 and traversal_bound(120,delta,10,8)==68
    assert response_bound(100,100,[(100,1000,0)],100,100,100)==600
    assert response_bound(100,100,[(1001,1000,0)],100,100,100,5000) is None
    geometric=0
    for i in (0,4,8,12,16):
        for layout,required in (("crossing",False),("corridor",True),("bottleneck",True),("order-swap",False)):
            assert ordered_lane_certificate(world(layout,i,"native"))==required
            geometric+=1

    # Exact rational brake staircase. The historical scalar returns maximal
    # braking on infeasible input; count those cases instead of granting them.
    k=Kernel()
    speed_cases=infeasible=0
    h,a=F(1,25),F(5,4)
    for i, perturbation, pad in product(range(21),(-1,0,1),(-2,0,2,1000)):
        v=max(F(0),i*a*h+perturbation*F(1,10**10))
        def brake(w):
            w=max(F(0),w)
            total=F(0)
            while w:
                nxt=max(F(0),w-a*h)
                total+=h*(w+nxt)/2
                w=nxt
            return total
        nxt=max(F(0),v-a*h)
        distance=h*(v+nxt)/2+brake(nxt)+F(pad,10**9)
        chosen=k.speed_step(float(v),float(distance),.9,float(a),float(h))
        if pad<0:
            assert distance<h*(v+nxt)/2+brake(nxt)
            infeasible+=1
        else:
            w=F(chosen)
            assert h*(v+w)/2+brake(w)<=distance+F(1,10**13)
        speed_cases+=1

    # Observable/hidden outcomes on separate sticky authority records.
    states=set()
    transitions=0
    for old, new, delay, cut, dropped, first, second, reboot in product(range(3),range(3),range(3),
              range(4),range(2),range(3),range(3),range(2)):
        if new<old:
            continue
        q=0
        for event in range(5):
            alternatives=[old]
            if event>=delay and not dropped:
                alternatives+=[new]
            if reboot and event>=cut:
                reserved=new
            else:
                reserved=max(old,new)
            # No authority branch can exceed the footprint. A dropped
            # command contributes to occupancy until expiry-and-brake proof.
            q=min(q+1,max(alternatives))
            assert q<=reserved
            # The restart fence discards pre-incarnation observations.
            fresh_exit=(first==2 and second==2 and not reboot and event>=cut)
            if fresh_exit:
                assert event>=cut and first==second==2
            states.add((q,reserved,fresh_exit,event>=cut))
            transitions+=1
    rows=exact_game()
    write_csv(output/"paid-information.csv",rows)
    with tempfile.TemporaryDirectory(prefix="safeage-oracle-") as tmp:
        directory=Path(tmp)
        map_path=directory/"route.map"
        export(map_path,"crossing",4)
        exe=directory/"oracle"
        compiler=shlex.split(os.environ.get("CXX","c++"))
        subprocess.run([*compiler,"-std=c++17","-Wall","-Wextra","-Werror","-O2","-pthread",
                        "-I"+str(ROOT/"native"),"-I"+str(ROOT/"ros2_bridge/include"),
                        ROOT/"ros2_bridge/tests/champion_oracle.cpp","-o",exe],check=True)
        c, cells, epochs=map(int,subprocess.check_output([exe,map_path,directory/"incarnation"],text=True).strip().split(","))
    record=dict(bidirectional_clock_worlds=c, integer_cell_checks=cells, epoch_checks=epochs,
                rational_grid_brake_cases=speed_cases, infeasible_grid_inputs=infeasible,
                hybrid_abstract_states=len(states), hybrid_abstract_events=transitions,
                standalone_edf_job_sets=schedules, geometry_development_checks=geometric,
                paid_information_conditions=len(rows))
    (output/"proofs.json").write_text(json.dumps(record,indent=2)+"\n")
    return record
