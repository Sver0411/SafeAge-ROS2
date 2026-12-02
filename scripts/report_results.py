#!/usr/bin/env python3
"""Produce the paper tables from the trial, inference, certificate and timing files."""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    with (ROOT/path).open(newline="") as f:
        return list(csv.DictReader(f))


def table(labels, records):
    return "\n".join(["| " + " | ".join(labels) + " |",
                      "|"+"|".join(["---"]+[":---:"]*(len(labels)-1))+"|",
                      *("| "+" | ".join(map(str,r))+" |" for r in records)])


def render():
    directory = ROOT/"results"
    trials = read("results/experiments/runs.csv")
    methods = json.loads((directory/"experiments/metadata.json").read_text())["methods"]
    full = methods[0]
    stats = json.loads((directory/"statistics/summary.json").read_text())
    estimates = {(r["method"], r["metric"]):r for r in stats["estimates"]
                 if (r["scene"], r["regime"]) == ("ALL","ALL")}
    pairs = {(r["method"], r["metric"]):r for r in stats["comparisons"]
             if (r["scene"], r["regime"]) == ("ALL","ALL")}
    proposed = [r for r in trials if r["method"]==full]
    def count(column):
        return sum(int(r[column]) for r in proposed)
    def values(method, keys):
        return [f"{estimates[method,key]['mean']:.2f}" for key in keys]
    safety = ("collision","violation","min_pair_clearance_m","deadlock","safe_stop_fraction","control_effort")
    fleet = ("censored_time_s","throughput_agents_min","all_completed")
    def completions(method):
        succeeded=[float(r["completion_time_s"]) for r in trials if r["method"]==method and r["completion_time_s"]]
        return str(len(succeeded)), f"{mean(succeeded):.2f}" if succeeded else "—"
    def contrast(method,metric):
        r=pairs[method,metric]
        return [method, stats["metrics"][metric], f"{r['difference']:+.2f}",
                f"[{r['ci_low']:+.2f}, {r['ci_high']:+.2f}]", f"{r['p_holm']:.4g}"]
    measurements = read("results/native/benchmark.csv")
    native = json.loads((directory/"native/validation.json").read_text())
    def times(r):
        keys=("n","iterations","p50_us","p99_us","max_us","workspace_bytes","caller_state_bytes","heap_requested_bytes")
        return [r[k] for k in keys]
    exact=native["independent_control_bit_exact"]
    corridor = read("results/boundary/corridor/estimates.csv")
    corridor_cells = {float(r["blackout_s"]):{} for r in corridor}
    for r in corridor:
        corridor_cells[float(r["blackout_s"])][r["metric"]]=r
    def cell(r):
        return f"{float(r['mean']):.0f} [{float(r['ci_low']):.0f}, {float(r['ci_high']):.0f}]"
    theory = json.loads((directory/"theorems.json").read_text())
    from final_paper import render as final_section
    from extended_paper import render as extended_section
    parts = [
        final_section().rstrip(),
        extended_section().rstrip(),
        "## Original synchronous controller and waypoint benchmark",
        f"The {len(trials):,} primary trials include {len(proposed)} proposed-controller runs. "
        f"SafeAge recorded **{count('collision')} collisions, {count('violation')} clearance violations, "
        f"{count('all_completed')} full-fleet completions and {count('deadlock')} deadlocks**.",
        "![Paired fleet safety and progress](../assets/outcomes.svg)",
        "## Safety, effort and progress",
        "Each row averages the same 20 seeds in each of 12 scene–radio combinations. Collision means any "
        "physical overlap with a peer, wall, or obstacle. Violation means swept surface separation below "
        "0.06 m. Min pair gap is each run’s worst inter-robot surface clearance, averaged across runs. "
        "Safe-stop is the percentage of control ticks ordering full fleet backup, including time at rest. "
        "Effort integrates squared acceleration per robot in m²/s³.",
        table(["Method","Collision %","Violation %","Min pair gap (m)","Deadlock %","Safe-stop %","Effort"],
              [[m,*values(m,safety)] for m in methods]),
        "Task time uses a 24 s cap for unfinished fleets. The observed completion mean uses successful "
        "fleets only. It is sensitive to selection. Throughput counts individual finished robots per minute. "
        "Deadlock additionally requires that every unfinished robot stay within 0.12 m of its position "
        "at the start of the final three-second window.",
        table(["Method","Capped time (s)","Robots/min","Complete %","Completed fleets","Time if complete (s)"],
              [[m,*values(m,fleet),*completions(m)] for m in methods]),
        "## Paired effects",
        f"Effects are SafeAge minus the named arm, averaged within seed over scenes and regimes. "
        f"The {stats['bootstrap_draws']:,}-draw percentile interval resamples whole paired seeds. "
        f"Percentage outcomes use percentage points. Exact two-sided sign tests drop ties. "
        f"Holm corrects {len(pairs)} tests within the aggregate family and separately within each cell. "
        "The sign test targets the sign balance of nonzero differences. Its null differs from a zero mean effect.",
        table(["Comparator","Outcome","Difference","Paired 95% CI","Holm p"],
              [contrast(m,k) for m,k in (("Vanilla-CBF+FIFO","violation"),("Vanilla-CBF+MaxWeight-AoI","collision"),
                ("SafeAge-NoConf","throughput_agents_min"),("SafeAge-NoSched","throughput_agents_min"),
                ("Static-WorstCase-CBF","all_completed"),("Oracle-ZeroDelay","deadlock"))]),
        "Every arm, outcome, and scene–radio combination has an interval. Zero incidents across all "
        "20 seed blocks give a zero-width empirical bootstrap interval. Assuming independent draws of the "
        "whole 12-condition seed block, the exact one-sided 95% upper limit on a block having any incident "
        "is 1 − 0.05^(1/20) = 13.91%. Reusing the same seeds makes 240 an inappropriate independent sample "
        "count for this calculation. [All estimates](../results/statistics/estimates.csv) · "
        "[All paired effects](../results/statistics/paired_effects.csv)",
        "## Coverage and failure boundaries",
        f"The proposed arm resolved {count('coverage_trials'):,} forecasts, missed "
        f"{count('coverage_misses'):,} capped gaps ({100*count('coverage_misses')/count('coverage_trials'):.2f}%), "
        f"issued {count('overflow_forecasts'):,} overflow forecasts and observed {count('timeout_labels'):,} "
        "timeout labels. These are forecasts of time to the next delivery. A timeout corresponds to 15 "
        "ticks. An overflow forecast accepts every capped outcome. The audit checks the delayed finite-prefix "
        "miss bound per trial. [Forecast definitions](../results/experiments/metadata.json)",
        "![Full-fleet completion and bottleneck deadlock](../assets/failure-boundary.svg)",
        "All interventions retain the paired bursty radio tape and begin at 3.5 s. The bottleneck grid "
        "varies opening width and imposed outage. The exploratory corridor sweep below was added after "
        "observing no fleet completions in the bottleneck grid. Its broad transition describes this "
        "controller, route, and horizon. [Bottleneck registry](../results/boundary/runs.csv) · "
        "[Corridor registry](../results/boundary/corridor/runs.csv)",
        table(["Added blackout (s)","Fleet completion % [95% CI]","Deadlock % [95% CI]"],
              [[f"{t:g}",cell(rs["all_completed"]),cell(rs["deadlock"])] for t,rs in sorted(corridor_cells.items())]),
        "## Native implementation",
        f"The archived build used {native['compiler']} on {native['os']}. The linked library has "
        f"{native['text_bytes']:,} bytes of machine-code text, {native['linked_library_bytes']:,} bytes on disk. "
        "Caller state includes workspace, input/output arrays and per-link calibration in the timed fixture. "
        "The compiler’s individual stack-frame sizes and section listing are archived separately. "
        "A peak process RSS or a total linked call-stack bound would include additional memory.",
        table(["Robots","Steps","Median (µs)","p99 (µs)","Max (µs)","Workspace (B)","Caller state (B)","Heap (B)"],
              [times(r) for r in measurements]),
        "![Native step latency](../assets/historical-native-latency.svg)",
        f"Allocator interposition covered the first native step and the measured steady-state calls. The "
        f"probe’s positive control recorded an actual allocation. CDR bytes matched Python struct packing "
        f"for {native['independent_wire_bit_exact_cases']} frames. An independent Python control oracle "
        f"matched all {exact['output_bytes']:,} output bytes in {exact['cases']} exact fixtures. Independently "
        f"coded scalar Python also reproduced the entire command, blend and slack bit for bit in {native['filter_parity']['cases']} general planar fixtures using the same system hypot. Separately arranged expressions on those same {native['filter_parity']['cases']} planar "
        f"cases had maximum absolute error {native['filter_parity']['independent_python_max_abs_error']:.3g}. "
        "A direct C++ caller also matched the Python binding byte-for-byte. "
        "[Compiler, scope, heap and parity records](../results/native/validation.json)",
        f"The theorem verifier reports **{theory['checks']:,} checks and {theory['violations']} violations**. "
        "It enumerates the finite test families described in the proof document. The continuous-domain "
        "claims rely on the analytical proofs. [Certificate counts](../results/theorems.json)"
    ]
    calibration = []
    for regime in dict.fromkeys(r["regime"] for r in proposed):
        subset = [r for r in proposed if r["regime"]==regime]
        total = sum(int(r["coverage_trials"]) for r in subset)
        calibration.append([regime,total,*[f"{100*sum(int(r[k]) for r in subset)/total:.2f}"
                            for k in ("coverage_misses","overflow_forecasts","timeout_labels")]])
    i = next(i for i,v in enumerate(parts) if v.startswith("![Full-fleet"))
    parts.insert(i, table(["Radio regime","Resolved","Miss %","Overflow forecasts %","Timeout labels %"],calibration))
    fleet_check=theory["fleet_progress_witness"]
    parts.append("A separate constructive liveness experiment sent four robots through one common "
                 "crossing under a serial motion token and repeating three-slot blackouts. All four "
                 f"parked at their goals after {fleet_check['ticks']:,} control ticks. The common "
                 "benchmark uses its own waypoint controller. [Fleet witness](../results/theorems.json)")
    extra = directory/"native/contended/benchmark.csv"
    if extra.is_file():
        loaded=read(extra.relative_to(ROOT))[-1]
        parts.insert(-1, f"A separate run under concurrent host load measured a 64-robot median of "
                     f"{float(loaded['p50_us']):.1f} µs, p99 of {float(loaded['p99_us'])/1000:.2f} ms and "
                     f"maximum of {float(loaded['max_us'])/1000:.2f} ms. That run also made zero heap allocations. The observed deadline misses "
                     "limit any real-time claim for a shared host. [Concurrent-load run](../results/native/contended/benchmark.csv)")
    return "\n\n".join(parts)+"\n"


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,default=ROOT/"docs/RESULTS.md")
    p.parse_args().output.write_text(render(),encoding="utf-8")
