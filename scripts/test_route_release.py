#!/usr/bin/env python3
"""Measure the commissioned mode-one chain and check synthetic drive safety."""
import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import shlex
import subprocess
import sys
import tarfile
import tempfile

from test_bridge import ROOT, TESTS, FLAGS, PIN, lwip_build
from commission_route import export
from synthesis.contracts import response_bound
from experiments.evaluation import Evaluation
from experiments.final_routes import world
from experiments.navigation import RADIUS, CLEARANCE

ACCEL = 1.35-(1+4/math.e)*.02


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def describe(values, deadline=None):
    values=sorted(values)
    return dict(n=len(values), p50_ns=values[(len(values)-1)//2] if values else None,
                p95_ns=values[math.ceil(.95*len(values))-1] if values else None,
                p99_ns=values[math.ceil(.99*len(values))-1] if values else None,
                p999_ns=values[math.ceil(.999*len(values))-1] if values else None,
                max_ns=values[-1] if values else None, deadline_ns=deadline,
                misses=sum(x>deadline for x in values) if deadline is not None else None)


def swept(programs, beginnings, start, end):
    model=Evaluation()
    points={start,end}
    events=[]
    for records in programs:
        times=[]
        for at,h,q,v,speed,a,segment in records:
            ramp=min(h,abs(speed-v)/ACCEL)
            after=max(0.,v+a*ramp)
            points.update((at,at+ramp,at+h,at+h+after/ACCEL))
            times.append(at)
        events.append(times)
    def state(i,t):
        k=bisect_right(events[i],t)-1
        route=beginnings.paths[i]
        if k<0:
            return (*route.points[0],0.,0.), (0.,0.)
        at,h,q,v,speed,a,seg=programs[i][k]
        elapsed=t-at
        hold=min(elapsed,h)
        ramp_limit=min(h,abs(speed-v)/ACCEL)
        ramp=min(hold,ramp_limit)
        v1=max(0.,v+a*ramp)
        extra=max(0.,elapsed-hold)
        brake=min(extra,v1/ACCEL)
        q+=(v+.5*a*ramp)*ramp+v1*(hold-ramp)+(v1-.5*ACCEL*brake)*brake
        velocity=max(0.,v1-ACCEL*brake)
        component=a if elapsed<ramp_limit else 0. if elapsed<h else -ACCEL if extra<v1/ACCEL else 0.
        dx,dy=route.unit[seg]
        return (*route.position(q,seg),velocity*dx,velocity*dy),(component*dx,component*dy)
    ordered=sorted(t for t in points if start<=t<=end)
    result=[float("inf")]*2
    for t0,t1 in zip(ordered,ordered[1:]):
        snapshot,actuation=zip(*(state(i,t0) for i in range(4)))
        values=model.swept(snapshot,actuation,beginnings.obstacles,beginnings.bounds,RADIUS,t1-t0)
        result=[min(p,v) for p,v in zip(result,values)]
    # Budget both actors' rest-only tangent snap and reconstruction roundoff.
    return [v-5e-8 for v in result]


def profile(folder, name):
    slots=read(folder/(name+"-route-slots.csv"))
    end=read(folder/(name+"-route-status.csv"))[0]
    commits=read(folder/(name+"-commits.csv"))
    reference=int(slots[0]["probe_ns"])
    horizon=(int(end["scored_to_ns"])-reference)*1e-9
    histories=[[] for _ in range(4)]
    for row in read(folder/(name+"-programs.csv")):
        at=int(row["at_ns"])
        histories[int(row["robot"])].append(((at-reference)*1e-9,(int(row["cut_ns"])-at)*1e-9,
             *(float(row[key]) for key in ("q_m","v_m_s","target_m_s","a_m_s2")),int(row["segment"])))
    clear,pair=swept(histories,world("crossing",4,"native"),0.,horizon)
    def deltas(end, start, subset=commits):
        return [int(r[end])-int(r[start]) for r in subset if int(r[end]) and int(r[start])]
    wake=deltas("timer_wake_ns","cut_ns")
    expiry=deltas("brake_ns","expiry_ns")
    admission=describe(deltas("admission_ns","received_ns"),1_000_000)
    first=describe(deltas("first_positive_ns","received_ns"),1_000_000)
    brake=describe(expiry,0)
    full=describe(deltas("finished_ns","probe_ns",slots),40_000_000)
    semantic=all(int(end[k]) for k in ("mixed_stop","occupied_restart","stale_fenced"))
    safety=clear>=CLEARANCE
    release=semantic and safety and admission["misses"]==first["misses"]==brake["misses"]==0
    return dict(slots=len(slots), installs=len(commits), faults=end, min_swept_clearance_m=clear,
                min_swept_pair_clearance_m=pair, slot_from_probe=full,
                sample_to_install=describe(deltas("first_positive_ns","sample_ns")),
                receive_to_admission=admission, receive_to_install=first, brake_from_lease_expiry=brake,
                wake_from_program_cut=describe(wake,2_000_000),
                position_domain="independent reconstruction of programmed host trajectories through rest",
                process_allocations=sum(int(r["heap_calls"]) for r in slots),
                committed_model_release=release, physical_release_qualified=False)


def call(argv, env=None):
    return subprocess.run(argv,env=env,text=True,capture_output=True,timeout=45)


def checked(result):
    if result.returncode:
        raise RuntimeError(f"{result.args!r} exited {result.returncode}\n{result.stdout}{result.stderr}")
    return result.stdout


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"results/champion/route-release.json")
    parser.add_argument("--workers",type=int,default=8)
    parser.add_argument("--require-host-udp",action="store_true")
    parser.add_argument("--require-physical-release",action="store_true")
    args=parser.parse_args()
    if not 1<=args.workers<=16:
        parser.error("load between 1 and 16 workers")
    args.output.parent.mkdir(exist_ok=True,parents=True)
    folder=args.output.parent/"route-traces"
    folder.mkdir(exist_ok=True)
    compiler=shlex.split(os.environ.get("CXX","c++"))
    cmd=[*compiler,*FLAGS,"-I"+str(ROOT/"native"),"-I"+str(ROOT/"ros2_bridge/include")]
    probe=ROOT/"native/heap_probe.cpp"
    result=dict(host=platform.platform(), compiler=subprocess.check_output([*compiler,"--version"],text=True).splitlines()[0],
                load_threads=args.workers, pinned_lwip_sha256=PIN, profiles={}, dense={},
                full_physical_release_qualified=False)
    with tempfile.TemporaryDirectory(prefix="safeage-route-") as temp:
        base=Path(temp)
        commissioned=base/"crossing.map"
        export(commissioned,"crossing",4)
        result["commissioned_map_sha256"]=hashlib.sha256(commissioned.read_bytes()).hexdigest()
        exe=base/"datagrams"
        darwin=sys.platform=="darwin"
        heap=base/("heap.dylib" if darwin else "heap.so")
        checked(call([*cmd,"-fPIC","-dynamiclib" if darwin else "-shared",probe,"-o",heap]))
        heap_env={**os.environ,("DYLD_INSERT_LIBRARIES" if darwin else "LD_PRELOAD"):str(heap)}
        sources=[ROOT/"native/safeage_core.cpp",ROOT/"native/final_kernel.cpp"]
        checked(call([*cmd,*sources,TESTS/"datagrams.cpp","-o",exe]))
        archive=ROOT/"ros2_bridge/vendor/lwip-1.3.2-avr1.8.8.tar.gz"
        if hashlib.sha256(archive.read_bytes()).hexdigest()!=PIN:
            raise ValueError("lwIP source pin changed")
        src=base/"vendor"
        with tarfile.open(archive) as tar:
            for member in tar:
                relative=Path(member.name)
                if not member.isfile() or relative.is_absolute() or ".." in relative.parts:
                    raise ValueError("unexpected lwIP archive member")
                entry=src/relative
                entry.parent.mkdir(parents=True,exist_ok=True)
                entry.write_bytes(tar.extractfile(member).read())
        lwip=lwip_build(src,[*cmd,*sources],base)
        for name, argv in (("local",[exe,"local"]),("lwip",[lwip]),("udp",[exe,"udp"])):
            for workers in (0,args.workers):
                env={**heap_env,"SAB_LIVE_MAP":str(commissioned),"SAB_TRACE_DIR":str(folder),
                     "SAB_CONTEND":str(workers)}
                attempt=call(argv,env)
                if name=="udp" and attempt.returncode==77:
                    result["host_ipv4_udp"]={"status":"permission_denied","reason":attempt.stderr.strip()}
                    break
                checked(attempt)
                stem=name+("-loaded" if workers else "-idle")
                result["profiles"][stem]=profile(folder,stem)
                if name=="udp":
                    result["host_ipv4_udp"]={"status":"passed"}
                print(stem,result["profiles"][stem]["committed_model_release"],flush=True)
        process=base/"failstop"
        checked(call([*cmd,TESTS/"route_failstop.cpp","-o",process]))
        moving,rest,killed=map(int,checked(call([process,commissioned])).strip().split(","))
        result["sigkill"]={"independent_host_actuators_moving":moving,"at_rest":rest,"gateway_sigkill":bool(killed)}
        dense_map=base/"dense.map"
        export(dense_map,"crossing",4,True)
        dense=base/"dense"
        checked(call([*cmd,TESTS/"route_dense.cpp","-o",dense]))
        for workers in (0,args.workers):
            profile_name="loaded" if workers else "idle"
            meta,*data=checked(call([dense,dense_map,str(workers)],heap_env)).splitlines()
            fields=("map_load_ns","actuator_launch_ns","conflict_entries","map_bytes","gateway_bytes",
                    "per_actuator_bytes","peak_process_rss_bytes")
            measure=dict(zip(fields,map(int,meta.split(","))))
            rows=list(csv.DictReader(data))
            measure.update({k:describe([int(row[k]) for row in rows],40_000_000 if k=="scheduled_chain_ns" else None)
                            for k in rows[0] if k.endswith("_ns")})
            measure.update(transactions=len(rows), issued=sum(int(row["issued"]) for row in rows),
                           allocator_calls=sum(int(row["heap_calls"]) for row in rows),
                           requested_heap_bytes=sum(int(row["heap_bytes"]) for row in rows),
                           logical_saved_conflict_bytes=measure["conflict_entries"],
                           scope="64 live timer objects and commissioned codec, route gateway and actuator callbacks in one process")
            result["dense"][profile_name]=measure
            (folder/("dense-"+profile_name+".csv")).write_text("\n".join(data)+"\n")
    result["timing_budget"]={"source_cut_lead_ns":2_000_204,"budget_ns":2_000_000,
                             "host_rta_example_ns":response_bound(120000,40000,[(50000,500000,40000)],
                                                                  100000,150000,1000000),
                             "rta_example_inputs":"illustrative, no host/platform WCET or motor input claimed"}
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    if not all(p["committed_model_release"] for p in result["profiles"].values()):
        raise SystemExit("programmed host reference release gate failed")
    if args.require_host_udp and result["host_ipv4_udp"]["status"]!="passed":
        raise SystemExit("host IPv4 required")
    if args.require_physical_release:
        raise SystemExit("calibrated motor onset and target-platform response bounds required")


if __name__=="__main__":
    main()
