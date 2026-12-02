#!/usr/bin/env python3
"""Replay complete final-controller traces and measure the hot native decision path."""
import argparse
import array
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import random
import re
import shlex
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from native.build_identity import FLAGS
from native.final_kernel import Kernel, Interval
from experiments.final_simulation import run
from experiments.final_routes import world
from final_minimax import run as minimax

DEADLINE_NS = 1_000_000


def dump(value,path):
    path.write_text(json.dumps(value,indent=2,sort_keys=True,allow_nan=False)+"\n")


def units():
    rng = random.Random(56213)
    cpp,py = Kernel(),Kernel("python")
    checked = 0
    for case in range(500):
        n = [1,4,8,64][case%4]
        last = [rng.randint(-10,12) for _ in range(n)]
        reward = [rng.choice((0,5,2147483647)) for _ in range(n)]
        eligible = [rng.random()>.35 for _ in range(n)]
        first = [rng.randrange(255) for _ in range(n)]
        for critical in (False,True):
            args = last,reward,eligible,12,critical
            assert cpp.grant(*args) == py.grant(*args)
            checked += 1
        assert cpp.token(first,eligible)==py.token(first,eligible)
        for mode in ("off","selective","blind"):
            args = (*rng.choices((0,1,1000,2147483647),k=2),*rng.choices((0,500,1000),k=2),mode)
            assert cpp.copy(*args)==py.copy(*args)
        checked += 4
        paths = []
        for i in range(12):
            paths.append([(rng.randrange(n),x,x+rng.randrange(20)) for x in rng.sample(range(40),rng.randrange(4))])
        opts = [k.prepare_conflicts(paths) for k in (cpp,py)]
        lo = [rng.randrange(40) for _ in range(n)]
        hi = [x+rng.randrange(-2,8) for x in lo]
        positions = sorted(rng.sample(range(120),2))
        args = (*positions,positions[1]+5,10,lo,hi)
        a,b = [k.authorize(*args,o) for k,o in zip((cpp,py),opts)]
        collides = lambda c: any(max(start,lo[p])<=min(end,hi[p]) for p,start,end in paths[c])
        permitted = [x for x in range(positions[0],positions[1]+1)
                     if all(not collides(c) for c in range(positions[0]//10,x//10+1))]
        assert a==b==max(permitted,default=positions[0])
        checked += 1
        legal = rng.random()
        accel,dt = 1.25,.04
        # Synthesize a recoverable starting point, then explicitly integrate
        # the requested command and every independently timed brake tick.
        def tail(v):
            s=0.
            while v>0:
                w=max(0.,v-accel*dt)
                s+=.5*(v+w)*dt
                v=w
            return s
        d = tail(legal) + rng.choice((0.,1e-13,.04,1.))
        for cap in (0.,.4,.84):
            args = legal,d,cap,accel,dt
            w=cpp.speed_step(*args)
            assert w==py.speed_step(*args)
            assert abs(w-legal)<=accel*dt+1e-13 and (legal+w)*dt/2+tail(w)<=d+2e-12
            checked += 2
        v = rng.uniform(0,.84)
        loage,hiage = sorted((rng.random(),rng.random()))
        rem = rng.random()/2
        args = 300,v,8000,loage,hiage,rem,accel,.84,dt
        low,upper = cpp.reachable(*args)
        assert (low,upper)==py.reachable(*args)
        # Integrate extremal histories as trapezoids over the two actual
        # ramp/coast pieces, then sum every grid-braking tick.
        v0,v1 = max(0.,v-.002), min(.84,v+.002)
        tb=min(loage,v0/accel)
        lower_true=.3+tb*(v0+max(0.,v0-accel*tb))*.5
        horizon=hiage+rem
        tr=min(horizon,(.84-v1)/accel)
        terminal=min(.84,v1+accel*horizon)
        upper_true=.301+.5*(v1+terminal)*tr+.84*(horizon-tr)+tail(terminal)
        assert low/1000 <= lower_true+1e-12 and upper/1000>=upper_true-1e-12
        checked += 2
        ar = (rng.randrange(60),rng.randrange(15),rng.randrange(800000000),rng.randrange(800),
              bool(case%2),False,.84,40000000)
        assert cpp.progress_value(*ar)==py.progress_value(*ar)
        checked += 1
    return checked


def closed_loop(seeds):
    cases=[]
    for si,scene in enumerate(("crossing","corridor","bottleneck")):
        for ri,regime in enumerate(("light","bursty","outage","shifted-multipath")):
            for seed in seeds:
                # The baseline changes only on this parity subset. Cover the
                # full controller on every scene, channel, and selected seed.
                other=("B-BlindCopy","R0-F0-FIFO","R1-F0-Critical","SafeAge-NoConf")[(si+ri)%4]
                for name in ("B-Full",other):
                    cases.append((scene,regime,seed,name,0,None))
    for offset in (-30,30):
        for loss in ((5,45),(1,700)):
            cases.append(("crossing","outage",seeds[0],"B-Full",offset,loss))
    records=[]
    for scene,regime,seed,arm,offset,loss in cases:
        logs=[]
        rows=[]
        kwargs=dict(clock_offset_s=offset,blackout_ticks=loss,wire_roundtrip=True)
        for backend in ("native","python"):
            trace=[]
            rows.append(run(scene,regime,seed,arm,backend=backend,audit=trace.append,**kwargs))
            logs.append(trace)
        if rows[0] != rows[1] or logs[0] != logs[1]:
            first=next((i for i,(a,b) in enumerate(zip(*logs)) if a!=b),None)
            raise AssertionError((scene,regime,seed,arm,"first mismatching tick",first))
        trace=logs[0]
        # Hash JSON floats with their round-trip representation; tuple equality
        # above checks native host binary64 values before serialization.
        digest=hashlib.sha256(json.dumps(trace,separators=(",",":"),allow_nan=False).encode()).hexdigest()
        records.append(dict(scene=scene,regime=regime,seed=seed,policy=arm,offset=offset,blackout=loss,
                            ticks=len(trace),outcome_fields=len(rows[0]),sha256=digest,
                            copied=sum(x[2] for x in trace),expiry_mask_ticks=sum(bool(x[5]) for x in trace),
                            partial_delivery_ticks=sum(bool(x[9] and not x[10]) for x in trace),
                            accelerations=8*len(trace)))
    assert any(r["copied"] for r in records) and any(r["partial_delivery_ticks"] for r in records)
    return records


def map_data(n):
    u32=lambda rows:array.array("I",rows).tobytes()
    u16=lambda rows:array.array("H",rows).tobytes()
    parts=[array.array("i",[n]).tobytes()]
    if n==4:
        paths=world("bottleneck",3,"python").safety.conflicts
    else:
        # Every route has 192 cells, and every cell references all 63 other
        # actors. The map is synthetic and deliberately dense.
        paths=([[(j,120+(j+c)%32,160+(j+c)%32) for j in range(n) if j!=i]
               for c in range(192)] for i in range(n))
    for path in paths:
        offsets=[0]
        for cell in path:
            offsets.append(offsets[-1]+len(cell))
        parts.extend((u32((len(path),offsets[-1])),u32(offsets),
                      u16(a for cell in path for edge in cell for a in edge)))
    return b"".join(parts)


def section(obj):
    darwin=platform.system()=="Darwin"
    args=["size","-m" if darwin else "-A",str(obj)]
    report=subprocess.check_output(args,text=True)
    match=re.search(r"Section (?:__text|\(__TEXT, __text\)):\s*(\d+)" if darwin
                    else r"^\.text\s+(\d+)",report,re.M)
    if not match:
        raise ValueError(report)
    return int(match[1])


def measure(out,iterations):
    compiler=shlex.split(os.environ.get("CXX","c++"))
    darwin=platform.system()=="Darwin"
    shared="-dynamiclib" if darwin else "-shared"
    suffix=".dylib" if darwin else ".so"
    build=ROOT/"build/final_native"
    build.mkdir(parents=True,exist_ok=True)
    timing=[]
    application=[]
    with tempfile.TemporaryDirectory(dir=build) as tmp:
        tmp=Path(tmp)
        def compile(*args): subprocess.run([*compiler,*FLAGS,*map(str,args)],check=True,cwd=ROOT)
        def image(name): return tmp/(name+suffix)
        obj=tmp/"final_kernel.o"
        compile("-fstack-usage","-c","native/final_kernel.cpp","-o",obj)
        compile(shared,obj,"-o",image("final"))
        compile(shared,"native/safeage_core.cpp","native/safeage_services.cpp","-o",image("base"))
        compile(shared,"native/safeage_core.cpp","native/safeage_services.cpp",obj,"-o",image("combined"))
        compile("native/final_bench.cpp",obj,*([] if darwin else ["-ldl"]),"-o",tmp/"bench")
        compile(shared,"native/heap_probe.cpp","-o",image("heap"))
        env={**os.environ,("DYLD_INSERT_LIBRARIES" if darwin else "LD_PRELOAD"):str(image("heap"))}
        maps={n:map_data(n) for n in (4,64)}
        profiles=[]
        for loaded in (False,True):
            load=[]
            try:
                if loaded:
                    load=[subprocess.Popen([str(tmp/"bench"),"--load"]) for _ in range(2)]
                for n,fixture in maps.items():
                    stdout=subprocess.check_output([str(tmp/"bench"),str(iterations)],input=fixture,env=env).decode()
                    calibration,state,*lines=stdout.splitlines()
                    _,c_calls,c_bytes=calibration.split(",")
                    _,state_bytes,map_bytes,events,requested,checksum=state.split(",")
                    raw=list(map(int,lines))
                    assert len(raw)==iterations+1
                    p="competing_two_busy_processes" if loaded else "ambient"
                    timing.extend((p,n,k,t) for k,t in enumerate(raw))
                    hot=sorted(raw[1:])
                    percentile=lambda q:hot[math.ceil(q*len(hot))-1]
                    profiles.append(dict(profile=p,n=n,timed_hot=len(hot),cold_ns=raw[0],
                        p50_ns=percentile(.5),p95_ns=percentile(.95),p99_ns=percentile(.99),max_ns=max(raw),
                        budget_ns=DEADLINE_NS,deadline_misses=sum(t>DEADLINE_NS for t in raw),
                        calibration_calls=int(c_calls),calibration_bytes=int(c_bytes),heap_calls=int(events),
                        heap_bytes=int(requested),caller_bytes_including_map=int(state_bytes),
                        map_bytes=int(map_bytes),checksum=int(checksum)))
                for scene in ("crossing","corridor","bottleneck"):
                    # Warm the immutable route map before measuring the active
                    # Python/C++ loop. Timing includes byte codec, sensor and
                    # controller simulation, accelerations, sweep scorer and callback.
                    world(scene,3,"native")
                    stamps=[time.perf_counter_ns()]
                    run(scene,"bursty",3,"B-Full",wire_roundtrip=True,
                        audit=lambda row:stamps.append(time.perf_counter_ns()))
                    samples=[b-a for a,b in zip(stamps,stamps[1:])]
                    application.extend((p,scene,k+1,t) for k,t in enumerate(samples))
            finally:
                for child in load: child.terminate()
                for child in load: child.wait()
        with (out/"latency.csv").open("w",newline="") as f:
            writer=csv.writer(f)
            writer.writerow(("profile","n","iteration_zero_is_cold","duration_ns"))
            writer.writerows(timing)
        with (out/"application_latency.csv").open("w",newline="") as f:
            writer=csv.writer(f)
            writer.writerow(("profile","scene","tick","duration_ns"))
            writer.writerows(application)
        app_stats=[]
        for p,scene in sorted({(r[0],r[1]) for r in application}):
            samples=sorted(t for ctx,s,k,t in application if (p,scene)==(ctx,s))
            app_stats.append(dict(profile=p,scene=scene,ticks=len(samples),budget_ns=40000000,
                                  p99_ns=samples[math.ceil(.99*len(samples))-1],max_ns=max(samples),
                                  deadline_misses=sum(t>40000000 for t in samples)))
        sections={name:section(image(name)) for name in ("base","final","combined")}
        return dict(compiler=subprocess.check_output([*compiler,"--version"],text=True).strip(),
                    host=platform.platform(),flags=FLAGS,profiles=profiles,linked_text_bytes=sections,
                    final_object_text_bytes=section(obj),size_of_conflict_entry=__import__("ctypes").sizeof(Interval),
                    incremental_linked_text=sections["combined"]-sections["base"],
                    stack_usage_compiler_report=obj.with_suffix(".su").read_text().splitlines(),
                    scope="route scheduler, reachable intervals, reservation admission and all scalar servos; "
                          "three route checks per measured tick; excludes IO, offline maps, Python and hardware",
                    period_ns=40000000,application_profiles=app_stats,
                    application_scope="Python closed-loop dispatch including codec, watchdog, simulated plant and swept scorer "
                                      "between tick-end callbacks; three seed-3 bursty routes, immutable map warmed, first "
                                      "sample includes fresh episode setup. No physical transmission or actuator.")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir",type=Path,default=ROOT/"results/final/native")
    parser.add_argument("--iterations",type=int,default=2000)
    parser.add_argument("--development",action="store_true",help="smoke-test seeds 3/4 instead of registered held-out seeds")
    args=parser.parse_args()
    if not 1<=args.iterations<=100000: parser.error("iterations must be in [1,100000]")
    out=args.output_dir
    out.mkdir(parents=True,exist_ok=True)
    checks=units()
    records=closed_loop((3,4) if args.development else (101,120))
    dump(dict(component_checks=checks,rollouts=records,episodes=len(records),ticks=sum(r["ticks"] for r in records),
              outcome_fields=sum(r["outcome_fields"] for r in records)),out/"parity.json")
    rows=minimax(out/"minimax.csv")
    dump(measure(out,args.iterations),out/"validation.json")
    print(f"{checks} component checks, {len(records)} paired trajectories, {len(rows)} minimax rows; see {out}")


if __name__=="__main__":
    main()
