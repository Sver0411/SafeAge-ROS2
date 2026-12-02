#!/usr/bin/env python3
"""Run the deterministic paired fleet experiment or export one trajectory."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import hashlib
import itertools
import json
import os
import platform
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from experiments import navigation as nav
from experiments.evaluation import build
from experiments.simulation import METHODS, simulate
from experiments.wireless import REGIMES
from native.build_identity import MANIFEST
from native.safeage import Kernel, LIB


def work(spec):
    return simulate(*spec)


def seedlist(value):
    try:
        vals=[]
        for term in value.split(","):
            if ":" in term:
                start,end=map(int,term.split(":"))
                if start>end:
                    raise ValueError
                vals.extend(range(start,end+1))
            else:
                vals.append(int(term))
        if not vals or len(set(vals))!=len(vals) or min(vals)<0:
            raise ValueError
        return vals
    except ValueError as err:
        raise argparse.ArgumentTypeError("use unique nonnegative seeds, e.g. 1:20 or 2,8") from err


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_hashes():
    paths = [ROOT/"experiments"/name for name in
             ("calibration.py", "evaluation.cpp", "evaluation.py", "navigation.py", "simulation.py", "wireless.py")]
    paths += [ROOT/"scripts"/name for name in ("run_experiments.py", "build_native.py")]
    paths.append(ROOT/"native"/"build_identity.py")
    paths += [p for p in (ROOT/"native").glob("safeage*")
              if p.suffix in (".h", ".hpp", ".cpp", ".py")]
    return {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(paths)}


def prepare_kernels():
    # The simulator should always measure the binaries corresponding to its source archive.
    subprocess.run([sys.executable, str(ROOT/"scripts"/"build_native.py"), "--build-only", "--if-stale"],
                   check=True)
    evaluation = build()
    library = Path(Kernel().library_path)
    controller = digest(library)
    if controller != json.loads(MANIFEST.read_text())["binary_sha256"]:
        raise RuntimeError("Loaded library differs from its build manifest")
    return evaluation, source_hashes(), {"controller": controller, "scorer": digest(evaluation)}


def verify_kernels(evaluation, sources, binaries):
    if sources != source_hashes() or binaries != {"controller": digest(LIB), "scorer": digest(evaluation)}:
        raise RuntimeError("Benchmark inputs changed during execution. Rerun with stable sources.")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds",type=seedlist,default=seedlist("1:20"),help="inclusive start:end or comma list")
    parser.add_argument("--scenes",nargs="+",choices=nav.SCENES,default=list(nav.SCENES))
    parser.add_argument("--regimes",nargs="+",choices=REGIMES,default=list(REGIMES))
    parser.add_argument("--methods",nargs="+",choices=METHODS,default=list(METHODS))
    parser.add_argument("--jobs",type=int,default=min(4,os.cpu_count() or 1))
    parser.add_argument("--output-dir",type=Path,default=ROOT/"results"/"experiments")
    parser.add_argument("--trace",action="store_true",help="write trajectory.csv for exactly one cell")
    parser.add_argument("--hz",type=float,choices=(12.5,25.),default=25.,
                        help="25 Hz is the primary protocol; 12.5 Hz is a lower-rate diagnostic")
    args=parser.parse_args()
    import experiments.simulation as sim
    nav.DT=sim.DT=1./args.hz
    specs=list(itertools.product(args.scenes,args.regimes,args.seeds,args.methods))
    if args.jobs<1 or len(set(specs))!=len(specs):
        parser.error("positive jobs and unique experimental cells required")
    if args.trace and len(specs)!=1:
        parser.error("--trace requires one seed, method, scene and regime")
    dest=args.output_dir
    dest.mkdir(exist_ok=True,parents=True)
    evaluation, sources, binaries=prepare_kernels()
    if args.trace:
        with (dest/"trajectory.csv").open("w",newline="") as f:
            writer=csv.writer(f,lineterminator="\n")
            writer.writerow(("tick","robot","t_end_s","x","y","vx","vy","ax","ay","grant","ack","age_ticks",
                             "next_gap_upper_ticks","filter_blend","filter_slack","swept_clearance_m",
                             "swept_pair_clearance_m"))
            rows=[simulate(*specs[0],trace=writer)]
    elif args.jobs==1:
        rows=map(work,specs)
    else:
        # Child startup uses an explicit configuration even on spawn platforms.
        pool=ProcessPoolExecutor(max_workers=args.jobs,initializer=set_frequency,initargs=(args.hz,))
        rows=pool.map(work,specs,chunksize=8)
    target=dest/"runs.csv"
    temp=dest/f".runs-{os.getpid()}.csv"
    try:
        with temp.open("w",newline="") as f:
            writer=None
            for row in rows:
                if writer is None:
                    writer=csv.DictWriter(f,fieldnames=row,lineterminator="\n")
                    writer.writeheader()
                writer.writerow(row)
        verify_kernels(evaluation, sources, binaries)
        temp.replace(target)
    finally:
        if not args.trace and args.jobs>1:
            pool.shutdown()
        temp.unlink(missing_ok=True)
    params={k:getattr(nav,k) for k in ("DT","ACCEL","SPEED","RADIUS","CLEARANCE","HORIZON","MAX_DELAY",
                                      "ALPHA","CLOCK_BIAS","DRIFT")}
    meta=dict(format_version=1,settings=params,channel_regimes=REGIMES,seeds=args.seeds,
              scenes=args.scenes,regimes=args.regimes,methods=args.methods,runs=len(specs),
              seed_policy="Simultaneous paired counterfactual outcomes at every (slot,link). Primary seeds 1..20; seed 0 reserved for smoke checks.",
              csv_sha256=digest(target), source_sha256=sources, binary_sha256=binaries,
              python=platform.python_version(),system=platform.system(),machine=platform.machine(),
              reference_hocbf_lambda=2.,ack_ewma_update=.12,initial_ack_probability=.8,
              clearance_units="physical surface separation, meters; simultaneous swept minima over the full hold",
              calibration="capped time in ticks to next delivery (overflow = MAX_DELAY+1); one ticket per link, issued at receipt, all forecasts drained",
              scheduling="one keep-last packet per slot; grant computed using prior boundary estimates; freshly sampled at closing boundary and received at that boundary when successful",
              shifted_model="two complex circular Gaussian AR(1) Rayleigh taps; spatially shared and independent link components; coherent two-tap sum at a fixed frequency; held-out threshold shift at 12s",
              baselines={"Static-WorstCase-CBF":"same sensitivity scheduler; fixed 14-tick guard plus actual clock-bounded age",
                         "SafeAge-NoConf":"same sensitivity scheduler; realized clock-bounded age only",
                         "SafeAge-NoSched":"same native safety filter and guard; FIFO grants",
                         "Oracle-ZeroDelay":"same native safety filter, current state of every vehicle every step; zero clock error",
                         "Vanilla":"central HOCBF QP, same point predictor, no tube inflation; exact Euclidean input and endpoint speed bounds"},
              definitions={
                  "collision":"any physical penetration >1e-9 m", "violation":"any clearance below requested margin minus 1e-9 m",
                  "completion_time_s":"time when every robot has first reached within .15 m of goal at speed <=.22 m/s; blank if censored",
                  "censored_time_s":"min(all-completion time, horizon)", "throughput_agents_min":"60*completed_agents/censored_time_s",
                  "deadlock":"incomplete at horizon and each unfinished robot displaced <.12 m from its position at start of final 3 s throughout that window",
                  "control_effort":"integral of squared acceleration divided by initial robot count [m²/s³]",
                  "emergency_fraction":"fraction of control steps with a negative robust backup slack (<-1e-9) or a failed vanilla QP",
                  "safe_stop_fraction":"fraction of control steps that order the full synchronous backup (blend exactly zero) or the vanilla QP fallback brake",
                  "stopped_fraction":"fraction of all robot-steps at endpoint speed below .05 m/s (includes completed robots)",
                  "rx_success":"successful shared-slot receptions; oracle has zero transmitted packets",
                  "coverage_misses":"capped labels strictly above the issued upper; a timeout/overflow class accepted by an overflow forecast is counted covered",
                  "coverage_trials":"all resolved forecasts, including terminal drain; calibrator tracked diagnostically in every arm",
                  "timeout_labels":"capped inter-delivery labels equal to the overflow class",
                  "overflow_forecasts":"forecast issued with upper equal to overflow (accepts all capped gaps)",
                  "coverage_miss_bound":"sum over four devices of the delayed prefix upper bound on the miss count",
                  "mean_blend_loss":"mean of 1 minus native scalar blend; missing for vanilla QP"},
              )
    (dest/"metadata.json").write_text(json.dumps(meta,indent=2,sort_keys=True)+"\n")
    print(f"{len(specs)} runs → {target}; SHA-256 {meta['csv_sha256']}",flush=True)


def set_frequency(hz):
    import experiments.simulation as sim
    nav.DT=sim.DT=1./hz


if __name__=="__main__":
    main()
