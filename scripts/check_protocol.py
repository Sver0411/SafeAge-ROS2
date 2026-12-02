"""Cross-check v2 protocol, conditional mixed-mode safety, C++ epochs and hot path."""
import argparse
import ctypes as C
from fractions import Fraction
import json
import math
import os
from pathlib import Path
import random
import shlex
import subprocess
import sys
import tempfile
from xml.etree import ElementTree

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from native.protocol import (Frame, PROBE, STATE, COMMAND, BRAKE, NS, age_upper_ns,
                             mixed_ok, LeaseReceiver, MAX_LEASE_NS)

T=ROOT/"ros2_bridge/tests"


def require(value,why):
    if not value: raise ValueError(why)


def clock_check(lib,rng):
    checked=0
    for off in (-30*NS,0,30*NS):
        for r in (-100_000,0,100_000):
            for s in (-100_000,0,100_000):
                rc=lambda t:(t*(NS+r))//NS
                sc=lambda t:(t*(NS+s))//NS+off
                for _ in range(100):
                    p0=rng.randrange(2*NS,4*NS)
                    p1=p0+rng.randrange(4000000)
                    p2=p1+rng.randrange(1000000)
                    p3=p2+rng.randrange(4000000)
                    sample=p1+rng.randint(-NS,NS)
                    arrival=sample+rng.randrange(12000000)
                    now=max(arrival,p3)+rng.randrange(5*NS)
                    q=(rc(p0),sc(p1),sc(p2),rc(p3),sc(sample),rc(arrival),rc(now),100_000)
                    a,b=age_upper_ns(*q),lib.test_age(*q)
                    require(a is not None and a==b and b>=now-sample,"causal age escaped")
                    checked+=1
    for q in ((10,20,19,11,20,11,11,0),(10,20,21,9,21,11,11,0),
              (10,1,200000,12,200000,12,12,0),(10,1,1,12,1,15,12,0)):
        require(age_upper_ns(*q) is None and lib.test_age(*q)<0,"invalid clock accepted")
    return checked


def check_wire(lib,rng):
    fields="kind robot flags controller_epoch robot_epoch seq ack t0 s1 s2 valid_until x y vx vy ax ay endpoint_mm segment speed_limit_mm_s progress_mm".split()
    out=C.create_string_buffer(112);ints=(C.c_int64*21)()
    for i in range(384):
        k=(PROBE,STATE,COMMAND,BRAKE)[i%4];start=rng.randrange(-30*NS,30*NS)
        f=Frame(k,i%64,3,5,i+1,ack=i,t0=start-NS,s1=0 if k==PROBE else start,
                s2=0 if k==PROBE else start+1,valid_until=start+2900 if k in (BRAKE,COMMAND) else 0,
                x=rng.randint(-30000,30000),y=rng.randint(-30000,30000),
                vx=rng.randint(-850,850),vy=rng.randint(-850,850),segment=i,
                speed_limit_mm_s=850,endpoint_mm=983,progress_mm=190,flags=i%2)
        b=f.encode()
        require(lib.test_wire(b,len(b),out,ints) and out.raw==b and Frame.decode(b)==f and
                list(ints)==[getattr(f,key) for key in fields],"fieldwise wire parity")
        corrupt=bytearray(b);corrupt[i%112]^=1
        require(not lib.test_wire(bytes(corrupt),112,out,ints) and not lib.test_wire(b,111,out,ints),
                "corruption or truncation accepted")
    schema=(ROOT/"ros2_bridge/safeage_interfaces/msg/Frame.msg").read_text().splitlines()
    require(len(schema)==23 and {l.split()[1] for l in schema}==set(fields)|{"version","checksum"}
            and all(l.split()[0] in {"uint8","int32","uint32","uint16","int64","uint64"} for l in schema),
            "fixed typed interface field mismatch")
    for path in (ROOT/"ros2_bridge").glob("*/package.xml"):ElementTree.parse(path)
    return 384


def check_modes(lib,rng):
    checked=0
    for _ in range(1200):
        vx,vy=rng.randint(-850,850),rng.randint(-850,850)
        age,h=rng.randrange(0,800),rng.randrange(0,1005)
        t=Fraction(age+h,1000)
        v=min(860,math.isqrt(vx*vx+vy*vy)+int(math.isqrt(vx*vx+vy*vy)**2<vx*vx+vy*vy)+1)
        w=min(860,v+math.ceil(1350*t))
        cap=164+math.ceil(min(860*t,v*t+1350*t*t/2))+math.ceil(Fraction(w*w,2700))
        require(cap==lib.test_radius(vx,vy,age,h),"outward swept radius")
        for delta in (-1,0,1):
            d=cap+123+60+delta
            require(lib.test_gap(cap,123,d,0,60)==int(delta>=0),"1 mm margin sign")
        checked+=1
    # True 1-D mixed motion in the review. The continuous crossing time is sqrt(.2).
    D=.38; hi=D+.1
    require(not mixed_ok([(0.,0.,1.,0.),(hi,0.,1.,0.)],[0.,0.],[],[-8,8,-8,8],
                         1.,1.,.16,.06,hold=1,lag=0,error=0),"review counterexample admitted")
    # A separated opening must permit actual mixed motion to avoid a vacuous gate.
    require(mixed_ok([(-2.,0.,.5,0.),(2.,0.,-.5,0.)],[.04,.04],[],[-8,8,-8,8],
              1.,1.,.16,.06,hold=.8,lag=.002),"nominal disjoint opening")
    receiver=LeaseReceiver(1,2)
    m=Frame(STATE,1,4,2,8,t0=0,s1=10,s2=12,flags=1)
    cmd=Frame(COMMAND,1,4,2,8,t0=0,s1=10,s2=12,valid_until=12+MAX_LEASE_NS,flags=1)
    require(receiver.offer(m) and receiver.offer(m,13) and receiver.apply(cmd,14)
            and not receiver.apply(cmd,16) and receiver.covers(17,40),"duplicate handling")
    require(not receiver.covers(18,cmd.valid_until+1) and receiver.covers(18,cmd.valid_until)
            and not receiver.covers(cmd.valid_until,cmd.valid_until),"expiry boundary")
    require(not receiver.covers(13,14) and receiver.clock_fault,"clock reset fencing")
    return checked


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,default=ROOT/"results/actuation/protocol.json")
    p.add_argument("--stack-output",type=Path,help="save compiler-specific stack evidence separately")
    args=p.parse_args()
    cxx=shlex.split(os.environ.get("CXX","c++"))
    flags=["-std=c++17","-O3","-Wall","-Wextra","-Werror","-ffp-contract=off",
           "-I"+str(ROOT/"native"),"-I"+str(ROOT/"ros2_bridge/include")]
    rng=random.Random(20261202)
    with tempfile.TemporaryDirectory(prefix="sab-protocol-") as td:
        b=Path(td);lib=b/"test.so";model=b/"model"
        subprocess.run([*cxx,*flags,("-dynamiclib" if sys.platform=="darwin" else "-shared"),
                        "-fPIC",T/"protocol_oracle.cpp","-o",lib],check=True)
        objects=[]
        for unit in (T/"model_check.cpp",ROOT/"native/safeage_core.cpp",ROOT/"native/final_kernel.cpp"):
            obj=b/(unit.stem+".o");objects.append(obj)
            subprocess.run([*cxx,*flags,"-fstack-usage","-c",unit,"-o",obj],check=True)
        subprocess.run([*cxx,*objects,"-o",model],check=True)
        evidence=json.loads(subprocess.check_output([model],text=True))
        processes=b/"processes"
        subprocess.run([*cxx,*flags,T/"process_watchdog.cpp",objects[1],"-o",processes],check=True)
        evidence["unix_process_fail_stop"]=json.loads(subprocess.check_output([processes],text=True,timeout=12))
        dll=C.CDLL(str(lib));dll.test_age.argtypes=[C.c_int64]*8;dll.test_age.restype=C.c_int64
        dll.test_wire.argtypes=[C.c_void_p,C.c_size_t,C.c_void_p,C.c_void_p]
        dll.test_radius.argtypes=[C.c_int32,C.c_int32,C.c_int64,C.c_int64]
        dll.test_radius.restype=C.c_int64;dll.test_gap.argtypes=[C.c_int64]*5
        evidence.update(clock_oracle_cases=clock_check(dll,rng),invalid_clock_cases=4,
                        wire_frames=check_wire(dll,rng),mixed_disk_cases=check_modes(dll,rng),
                        margin_sign_cases=3600,clock_offsets_s=[-30,0,30],
                        review_mixed_crossing_s=math.sqrt(.2),review_mixed_grant=False)
        tape=b/"primary-frame.json"
        subprocess.run([sys.executable,T/"route_fixture.py",tape],check=True)
        require(tape.read_bytes()==(ROOT/"results/actuation/route_frame.json").read_bytes(),
                "primary route wire fixture changed")
        evidence["primary_route_transaction_reproduced"]=True
        if args.stack_output:
            report={"compiler":subprocess.check_output([*cxx,"--version"],text=True).splitlines()[0],
                    "individual_static_stack_frames":{}}
            for f in b.glob("*.su"):
                report["individual_static_stack_frames"][f.name]=[
                    line.split("/")[-1] if "/" in line else line for line in f.read_text().splitlines()]
            args.stack_output.parent.mkdir(parents=True,exist_ok=True)
            args.stack_output.write_text(json.dumps(report,indent=2)+"\n")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(evidence,indent=2)+"\n");print(evidence)
if __name__=="__main__":main()
