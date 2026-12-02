#!/usr/bin/env python3
"""Rebuild and replay the SafeAge-ROS2 artifact against the published evidence."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT/"results"
PYTHON = sys.executable


def require(condition, message):
    if not condition:
        raise ValueError(message)


def run(script, *args, python=PYTHON):
    subprocess.run([python, ROOT/"scripts"/script, *map(str,args)], cwd=ROOT, check=True)


def compare(left, right):
    require(left.is_file() and right.is_file(), f"Missing {left.name} or its reference")
    require(left.read_bytes() == right.read_bytes(), f"Reproduction differs for {left}")


def json_file(path):
    return json.loads(path.read_text())


def compare_v2_registry(archive, replay, *, direct=False):
    """Check v2 provenance and allow the named opt-in v3 replay seam."""
    old, new = json_file(archive), json_file(replay)
    seam = "experiments/final_simulation.py"
    require(old["sources"].pop(seam) == "ab2a7dbbd9c42fe31985caf841cae68d7e6e9a0999f55ed448840e95e1613747",
            "v2 archival simulator identity differs")
    require(new["sources"].pop(seam) == json_file(ROOT/"synthesis/registration.json")["source_sha256"][seam],
            "v2 replay used an unregistered simulator")
    if direct:
        require(old.pop("driver_sha256") == "da63d48abc6e4d2082bc483676cd1e1210504dee310c85d4899abc16c28d74cf",
                "v2 archival direct driver identity differs")
        require(new.pop("driver_sha256") == hashlib.sha256((ROOT/"scripts/direct_ablations.py").read_bytes()).hexdigest(),
                "v2 replay direct driver identity differs")
    require(old == new, f"v2 replay provenance differs beyond registered seams in {archive.name}")


def check_route_release(path):
    from test_route_release import profile, read, describe
    result = json_file(path)
    traces = path.parent/"route-traces"
    require(result["sigkill"] == {"independent_host_actuators_moving":4,"at_rest":4,"gateway_sigkill":True},
            "Four-actuator process fail-stop was not exercised")
    require(result["profiles"].keys() >= {"local-idle","local-loaded","lwip-idle","lwip-loaded"},
            "Missing carrier/load profile")
    for name, reported in result["profiles"].items():
        observed = profile(traces, name)
        require(observed == reported and observed["committed_model_release"], f"Route capture differs: {name}")
        require(int(observed["faults"]["recovered_slot"]) > int(observed["faults"]["restart_slot"]) >= 0,
                f"No occupied restart recovery: {name}")
    for name in ("idle", "loaded"):
        data = read(traces/f"dense-{name}.csv")
        dense = result["dense"][name]
        require(dense["transactions"] == len(data) == 160 and dense["issued"] == sum(int(r["issued"]) for r in data),
                f"Incomplete dense trace: {name}")
        require(dense["allocator_calls"] == sum(int(r["heap_calls"]) for r in data) == 0,
                f"Allocation in the dense callback path: {name}")
        for key in data[0]:
            if key.endswith("_ns"):
                allowance = 40_000_000 if key == "scheduled_chain_ns" else None
                require(dense[key] == describe([int(r[key]) for r in data], allowance), f"Dense timing mismatch: {name}/{key}")
    return result


def check_native(folder):
    with (folder/"benchmark.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    require([int(r["n"]) for r in rows] == [4,8,16,32,64], "Missing fleet sizes")
    for r in rows:
        times = tuple(float(r[f"{s}_us"]) for s in ("min","p50","p95","p99","max"))
        require(tuple(sorted(times)) == times and all(math.isfinite(t) and t>0 for t in times),
                "Invalid latency sample summary")
        require(int(r["heap_events"]) == int(r["heap_requested_bytes"]) == 0, "Runtime allocation")
        require(int(r["iterations"]) >= 1000 and int(r["caller_state_bytes"])>=int(r["workspace_bytes"])>0,
                "Missing measurement or memory accounting")
    meta = json_file(folder/"validation.json")
    require(meta["text_bytes"]>0 and meta["compiler_stack_usage"], "Missing section or stack measurement")
    require(meta["independent_control_bit_exact"]["cases"]>0 and meta["independent_wire_bit_exact_cases"]>0,
            "Missing independent binary parity")
    require(all(meta["independent_control_bit_exact"]["classifications"].values()), "Untested control mode")
    require(meta["services_parity"]["calibration_level_bit_exact"], "Calibration parity")
    return max(float(r["p99_us"]) for r in rows)


def figure_python():
    candidates = [os.environ.get("FIGURE_PYTHON"), PYTHON,
                  Path.home()/".cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3.12"]
    for exe in candidates:
        if exe and Path(exe).is_file() and subprocess.run(
                [exe,"-c","from reportlab.graphics import renderSVG"],capture_output=True).returncode == 0:
            return exe
    raise RuntimeError("SVG regeneration requires ReportLab. Set FIGURE_PYTHON to a Python with reportlab.")


def check_paper(tmp):
    run("report_results.py","--output",tmp/"RESULTS.md")
    compare(ROOT/"docs/RESULTS.md",tmp/"RESULTS.md")
    run("make_figures.py","--output-dir",tmp/"figures",python=figure_python())
    svgs = list((ROOT/"assets").glob("*.svg"))
    require(len(svgs) >= 4, "Missing scientific figures")
    for path in svgs:
        compare(path,tmp/"figures"/path.name)
        svg = ElementTree.parse(path).getroot()
        require(svg.find("{*}title") is not None and svg.find("{*}desc") is not None,
                f"Missing accessible caption in {path}")
    for path in (ROOT/"README.md", *sorted((ROOT/"docs").glob("*.md")),
                 *sorted((ROOT/"ros2_bridge").rglob("*.md"))):
        for dest in re.findall(r"\]\(([^)\s]+)\)",path.read_text()):
            if "://" not in dest and not dest.startswith("#"):
                require((path.parent/dest.split("#")[0]).is_file(),f"Broken link {dest} in {path}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--jobs",type=int,default=min(8,os.cpu_count() or 1),help="parallel simulation workers")
    p.add_argument("--require-host-udp",action="store_true")
    p.add_argument("--require-rmw",action="store_true",help="require live ROS build, DDS and Zenoh transports")
    p.add_argument("--require-physical-release",action="store_true",help="require target motor and hardware timing evidence")
    p.add_argument("--report", type=Path, default=ROOT/"build/audit.json",help="path for the completed audit record")
    p.add_argument("--reference-trials",type=Path,help="also replay the vanilla comparison against a supplied reference runs.csv")
    args = p.parse_args()
    if args.jobs < 1:
        p.error("jobs must be positive")
    if not __debug__ or os.environ.get("PYTHONOPTIMIZE","") not in ("","0"):
        p.error("run without -O or PYTHONOPTIMIZE to execute every certificate assertion")
    checks = []
    def done(label):
        checks.append(label)
        print(f"PASS  {label}",flush=True)

    with tempfile.TemporaryDirectory(prefix="safeage-audit-") as name:
        tmp=Path(name)
        run("build_native.py","--results-dir",tmp/"native")
        live_p99=check_native(tmp/"native")
        with (tmp/"native/benchmark.csv").open(newline="") as f:
            live_timings=list(csv.DictReader(f))
        saved_p99=check_native(RESULTS/"native")
        require(saved_p99 < 1000, "Primary archived p99 exceeds 1 ms")
        # Latency on a different host/load is a new observation, outside the archived claim.
        print(f"Maximum p99 across fleet sizes, live {live_p99:g} µs and archived {saved_p99:g} µs.")
        done("Native rebuild, allocation probe, footprint, control and wire parity")
        champion = tmp/"champion"
        run("verify_theorems.py","--output",tmp/"theorems.json","--champion-dir",champion)
        compare(RESULTS/"theorems.json",tmp/"theorems.json")
        for name in ("proofs.json","paid-information.csv"):
            compare(RESULTS/"champion"/name,champion/name)
        done("Theorem checks and archived certificate counts")
        run("test_bridge.py","--output",tmp/"transport.json",*(["--require-host-udp"] if args.require_host_udp else []),
            *(["--require-rmw"] if args.require_rmw else []))
        transport=json_file(tmp/"transport.json")
        require(transport["host_ipv4_udp"]=="passed" or transport["lwip_ipv4_udp"]=="passed",
                "Successful IPv4/UDP loopback required")
        require(transport["lwip_ipv4_udp"]==transport["unix_datagram"]=="passed", "Unix and lwIP required")
        for name in ("local-idle", "local-loaded", "lwip-idle", "lwip-loaded"):
            require(transport["profiles"][name]["transactions"]>0, f"No transactions in {name}")
        done("Legacy and typed four-robot Unix/lwIP exchanges, watchdog and interference profiles")
        checked_release = check_route_release(RESULTS/"champion/route-release.json")
        route_record = tmp/"route/route-release.json"
        route_flags = ["--require-host-udp"] if args.require_host_udp else []
        run("test_route_release.py","--output",route_record,*route_flags)
        live_route = check_route_release(route_record)
        if args.require_physical_release:
            require(live_route["full_physical_release_qualified"], "Target-platform timing and calibrated motor response are open")
        done("Mode-one route transport, occupied restart, four-actuator SIGKILL, dense replay and raw timing summaries")
        run("verify_experiments.py")
        shared = RESULTS/"experiments/comparability.json"
        identity = json_file(shared)
        require(identity["local_csv_sha256"] == hashlib.sha256((RESULTS/"experiments/runs.csv").read_bytes()).hexdigest()
                and identity["passed"] and identity["equal_records"] == 720
                and identity["equal_field_values"] == identity["field_comparisons"] == 25200,
                "Shared-baseline evidence does not match the primary archive")
        if args.reference_trials:
            run("compare_baselines.py",args.reference_trials.resolve(),"--output",tmp/"comparability.json")
            compare(shared,tmp/"comparability.json")
        done("Pairing, provenance, shared baselines, coverage and incident definitions")
        run("run_experiments.py","--jobs",args.jobs,"--output-dir",tmp/"main")
        compare(RESULTS/"experiments/runs.csv",tmp/"main/runs.csv")
        done("Complete replay of all primary trials")
        run("run_boundary.py","--jobs",args.jobs,"--output-dir",tmp/"boundary")
        for rel in ("runs.csv","estimates.csv","corridor/runs.csv","corridor/estimates.csv"):
            compare(RESULTS/"boundary"/rel,tmp/"boundary"/rel)
        done("Complete replay of both failure-boundary sweeps")
        run("statistics_report.py","--trials",tmp/"main/runs.csv","--output-dir",tmp/"stats")
        for file in ("estimates.csv","paired_effects.csv","summary.json"):
            compare(RESULTS/"statistics"/file,tmp/"stats"/file)
        done("Regenerated bootstrap CIs and Holm-adjusted comparisons")
        run("check_protocol.py","--output",tmp/"protocol.json")
        compare(RESULTS/"actuation/protocol.json",tmp/"protocol.json")
        done("Four-stamp clocks, typed frame contract, mixed commands, lost ACKs and epochs")
        run("check_d_transfer.py","--output",tmp/"d_transfer.json")
        compare(RESULTS/"final/d_transfer.json",tmp/"d_transfer.json")
        run("check_tracking.py","--output",tmp/"tracking.json")
        compare(RESULTS/"final/tracking.json",tmp/"tracking.json")
        run("check_final_route_tubes.py","--output",tmp/"route_tubes.json")
        compare(RESULTS/"final/route_tubes.json",tmp/"route_tubes.json")
        run("check_reservations.py","--output",tmp/"reservations.json")
        compare(RESULTS/"final/reservations.json",tmp/"reservations.json")
        done("Independent continuous route-cell checks, compound token releases and tracking headroom")
        run("check_final_native.py","--output-dir",tmp/"final_native")
        for name in ("parity.json","minimax.csv"):
            compare(RESULTS/"final/native"/name,tmp/"final_native"/name)
        final_native_live=json_file(tmp/"final_native/validation.json")
        done("Closed-loop native decisions, paid minimax replay, allocation and deadline measurements")
        final_dir = tmp/"final"
        run("run_final_trials.py","--jobs",args.jobs,"--output-dir",final_dir)
        for name in ("runs.csv","switch.csv","development.csv"):
            compare(RESULTS/"final"/name,final_dir/name)
        compare_v2_registry(RESULTS/"final/registry.json",final_dir/"registry.json")
        done("Complete v2 primary replay, fixed airtime and development-trained scene switch")
        run("final_frontier.py","--dir",final_dir,"--jobs",args.jobs)
        for name in ("direct.csv","summary.csv","paired.csv","frontier.csv","visible.csv","inference.json"):
            compare(RESULTS/"final"/name,final_dir/name)
        compare_v2_registry(RESULTS/"final/direct.registry.json",final_dir/"direct.registry.json",direct=True)
        done("Held-out paired contrasts, equal-risk feasible mixtures and simultaneous population bounds")
        run("check_route_boundaries.py","--jobs",args.jobs,"--output",final_dir/"boundary.csv")
        compare(RESULTS/"final/boundary.csv",final_dir/"boundary.csv")
        done("Primary-route outage interventions and clock-offset invariance")
        run("champion_trials.py","--dev","--jobs",args.jobs,"--output",champion)
        run("champion_trials.py","--jobs",args.jobs,"--output",champion)
        for name in ("paired.csv","late_replay.csv","summary.json","development.csv","switch.json"):
            compare(RESULTS/"champion"/name,champion/name)
        done("Extended evaluation, development switch, paired inference and cutoff-through-rest replay")
        run("check_swept_interval.py","--output",champion/"swept-interval.json")
        run("check_service_reliability.py","--output",champion)
        for name in ("swept-interval.json","development-ticket-reliability.csv","development-selected-link.csv"):
            compare(RESULTS/"champion"/name,champion/name)
        done("Independent swept-distance enclosures and age-stratified development service accounting")
        challenge_dir = tmp/"stack-challenge"
        run("stack_challenge.py","--jobs",args.jobs,"--output-dir",challenge_dir)
        for name in ("runs.csv","summary.json"):
            compare(RESULTS/"stack-challenge"/name,challenge_dir/name)
        done("Prospective cross-stack benchmark, matched sensing strata and charged byte ceilings")
        factorial_dir = tmp/"service-factorial"
        run("service_factorial.py","--jobs",args.jobs,"--output-dir",factorial_dir)
        for name in ("runs.csv","means.json"):
            compare(RESULTS/"service-factorial"/name,factorial_dir/name)
        done("Fixed-planner paired grant, forecast and repair factorial")
        check_paper(tmp)
        done("Regenerated paper tables, SVG figures and verified artifact links")
        run("release_manifest.py","--check")
        done("Release source, data and figure SHA-256 integrity")
    record = {"status":"passed", "gates":checks, "live_native_timings":live_timings,
              "theorem_checks":json_file(RESULTS/"theorems.json")["checks"],
              "reference_csv_compared_in_this_run":bool(args.reference_trials),
              "finished_utc":datetime.now(timezone.utc).isoformat(), "python":sys.version.split()[0],
              "transport":transport, "live_max_across_fleet_p99_us":live_p99,
              "live_route":live_route,"archived_route_release":checked_release["full_physical_release_qualified"],
              "archived_max_across_fleet_p99_us":saved_p99,
              "final_heldout_trials":sum(1 for _ in (RESULTS/"final/runs.csv").open())-1,
              "direct_ablation_trials":sum(1 for _ in (RESULTS/"final/direct.csv").open())-1,
              "development_trials":sum(1 for _ in (RESULTS/"final/development.csv").open())-1,
              "final_trial_sha256":hashlib.sha256((RESULTS/"final/runs.csv").read_bytes()).hexdigest(),
              "deployment_requirements":{"host_ipv4":args.require_host_udp,"live_rmw":args.require_rmw},
              "final_native_live":final_native_live,
              "trial_sha256":hashlib.sha256((RESULTS/"experiments/runs.csv").read_bytes()).hexdigest()}
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(record,indent=2)+"\n")
    print(f"Audit passed · {len(checks)}/{len(checks)} gates",flush=True)


if __name__=="__main__":
    main()
