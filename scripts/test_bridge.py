"""Rebuild legacy and version-2 transport tests and report each transport separately."""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import tarfile
import tempfile

ROOT=Path(__file__).resolve().parents[1]
TESTS=ROOT/"ros2_bridge/tests"
FLAGS=["-std=c++17","-O3","-Wall","-Wextra","-Werror","-ffp-contract=off","-pthread"]
LWIP_UNITS=("core/init","core/mem","core/memp","core/pbuf","core/netif","core/udp",
            "core/ipv4/ip","core/ipv4/inet","core/ipv4/inet_chksum","core/ipv4/ip_addr",
            "netif/loopif")
PIN="28a30be50357485569f12d23d617665d55e3ecc5e22c877deb15f4a264722f15"


def lwip_build(src,cmd,b):
    include=["-I"+str(TESTS/"lwip"),"-isystem",src/"include","-isystem",src/"include/ipv4"]
    objects=[]
    for u in LWIP_UNITS:
        obj=b/(u.replace("/","_")+".o")
        subprocess.run([*shlex.split(os.environ.get("CC","cc")),"-std=c99","-O2","-Wno-empty-body",
                        *include,"-c",src/(u+".c"),"-o",obj],check=True)
        objects.append(obj)
    exe=b/"loopback_lwip"
    subprocess.run([*cmd,*include,TESTS/"lwip_datagrams.cpp",*objects,"-o",exe],check=True)
    return exe


def profile(path):
    rows=list(csv.DictReader(path.open()))
    def measure(deltas,target,extra=0):
        deltas=sorted(deltas)
        return {"observations":len(deltas),"deadline_ns":target,
                "misses":sum(v>target for v in deltas)+extra,
                "p50_ns":deltas[(len(deltas)-1)//2] if deltas else None,
                "p99_ns":deltas[math.ceil(.99*len(deltas))-1] if deltas else None,
                "max_ns":deltas[-1] if deltas else None}
    accepted=[r for r in rows if r["outcome"]=="applied"]
    late=sum(r["outcome"]=="expired_on_delivery" for r in rows)
    lost=sum(r["outcome"]=="watchdog_unobserved" for r in rows)
    return {"transactions":len(rows),"certificate_brakes":sum(r["outcome"]=="certificate_brake" for r in rows),
            "expired_on_delivery":late,"watchdog_unobserved":lost,
            "generation_to_accept":measure([int(r["accept_ns"])-int(r["gen_ns"]) for r in accepted],1000000,late),
            "generation_to_first_drive":measure([int(r["first_drive_ns"])-int(r["gen_ns"])
                       for r in accepted if int(r["first_drive_ns"])],1000000,
                       late+sum(not int(r["first_drive_ns"]) for r in accepted)),
            "generation_to_expiry_observed":measure([int(r["brake_ns"])-int(r["gen_ns"]) for r in accepted],5000000,lost),
            "watchdog_lateness":measure([int(r["brake_ns"])-int(r["valid_until_ns"]) for r in accepted],2000000,lost)}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--require-host-udp","--require-udp",action="store_true")
    p.add_argument("--require-rmw",action="store_true",help="require independent live DDS and Zenoh passes")
    p.add_argument("--lwip-src",type=Path,default=os.environ.get("LWIP_SRC"))
    p.add_argument("--output",type=Path,default=ROOT/"build/bridge-replay/transport.json")
    p.add_argument("--trace-dir",type=Path)
    p.add_argument("--workers",type=int,default=min(8,os.cpu_count() or 1))
    args=p.parse_args()
    if not 1<=args.workers<=32: p.error("workers must be in [1,32]")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    traces=args.trace_dir or args.output.parent/"transport_traces"
    traces.mkdir(parents=True,exist_ok=True)
    r={"robots":4,"frame_bytes_v2":112,"contention_workers":args.workers}
    with tempfile.TemporaryDirectory(prefix="sab-bridge-") as td:
        b=Path(td)
        cmd=[*shlex.split(os.environ.get("CXX","c++")),*FLAGS,"-I"+str(ROOT/"native"),
             "-I"+str(ROOT/"ros2_bridge/include"),ROOT/"native/safeage_core.cpp",ROOT/"native/final_kernel.cpp"]
        exe=b/"datagrams"
        subprocess.run([*cmd,TESTS/"datagrams.cpp","-o",exe],check=True)
        src=args.lwip_src
        if not src:
            archive=ROOT/"ros2_bridge/vendor/lwip-1.3.2-avr1.8.8.tar.gz"
            if hashlib.sha256(archive.read_bytes()).hexdigest()!=PIN:
                raise ValueError("lwIP source pin mismatch")
            src=b/"lwip"
            with tarfile.open(archive) as tar:
                # Archive identity is checked above; also require regular, relative paths.
                for member in tar:
                    path=Path(member.name)
                    if not member.isfile() or path.is_absolute() or ".." in path.parts:
                        raise ValueError("unexpected archive member")
                    target=src/path;target.parent.mkdir(parents=True,exist_ok=True)
                    target.write_bytes(tar.extractfile(member).read())
        r["lwip_source"]="user-supplied" if args.lwip_src else PIN
        lwip=lwip_build(src,cmd,b)
        fixture=json.loads((ROOT/"results/actuation/route_frame.json").read_text())
        tape=b/"route-tape.txt"
        tape.write_text(str(len(fixture["points"]))+"\n"+"".join(f"{x!r} {y!r}\n" for x,y in fixture["points"])+
                        "\n".join(fixture[k] for k in ("probe","state","command"))+"\n")
        r["route_fixture"]={k:fixture[k] for k in ("scene","regime","seed","policy","robot")}
        r["profiles"]={}
        for name,argv,key in (("local",[exe,"local"],"unix_datagram"),
                              ("udp",[exe,"udp"],"host_ipv4_udp"),
                              ("lwip",[lwip],"lwip_ipv4_udp")):
            for load in (0,args.workers):
                env={**os.environ,"SAB_CONTEND":str(load),"SAB_TRACE_DIR":str(traces),"SAB_ROUTE_FIXTURE":str(tape)}
                run=subprocess.run(argv,env=env,text=True,capture_output=True)
                print(run.stdout+run.stderr,end="",flush=True)
                if name=="udp" and run.returncode==77:
                    r[key]="permission_denied";r[key+"_detail"]=run.stderr.strip();break
                run.check_returncode();r[key]="passed"
                stem=name+("-loaded" if load else "-idle")
                r["profiles"][stem]=profile(traces/(stem+".csv"))
                route=list(csv.DictReader((traces/(stem+"-route.csv")).open()))[0]
                r["profiles"][stem]["primary_route_replay"]={
                    "endpoint_mm":int(route["endpoint_mm"]),"stopped_progress_mm":float(route["progress_at_stop_mm"]),
                    "generation_to_first_drive_ns":int(route["first_drive_ns"])-int(route["gen_ns"]),
                    "expiry_poll_lag_ns":int(route["brake_ns"])-int(route["valid_until_ns"]),
                    "generation_to_rest_ns":int(route["stopped_ns"])-int(route["gen_ns"]),
                    "drive_deadline_ns":1_000_000,"watchdog_lag_budget_ns":2_000_000,
                    "drive_miss":int(route["first_drive_ns"])-int(route["gen_ns"])>1_000_000,
                    "expiry_miss":int(route["brake_ns"])-int(route["valid_until_ns"])>2_000_000}
        spec=importlib.util.spec_from_file_location("rmw_test",TESTS/"run_middleware.py")
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        ros=b/"ros";ros.mkdir()
        r["middleware"]=module.probe_ros(ROOT,ros)
        if any(v["status"]!="unavailable" for v in r["middleware"].values()):
            for f in ros.glob("*.log"): (traces/f.name).write_bytes(f.read_bytes())
    args.output.write_text(json.dumps(r,indent=2)+"\n")
    if args.require_host_udp and r["host_ipv4_udp"]!="passed":raise SystemExit("host UDP required")
    if any(v["status"] in ("failed","blocked_by_build") for v in r["middleware"].values()):
        raise SystemExit("installed ROS middleware failed; inspect logs")
    if args.require_rmw and any(r["middleware"][k]["status"]!="passed" or
                                not r["middleware"][k].get("model_timing_pass") for k in ("dds","zenoh")):
        raise SystemExit("live DDS and Zenoh route integration and host-model timing required")
    print(f"Wrote {args.output}")

if __name__=="__main__":main()
