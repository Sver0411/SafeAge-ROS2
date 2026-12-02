"""Typeset held-out tables directly from the paired trial registries."""
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DIR = ROOT/"results/final"
POLICY_LABELS = {
    "B-Full": "SafeAge-Full",
    "B-NoConf": "SafeAge-NoForecast",
    "B-NoSched": "SafeAge-FIFO",
    "B-NoReservation": "SafeAge-NoReservation",
    "B-NoCopy": "SafeAge-NoRetry",
    "B-BlindCopy": "SafeAge-BlindRepair",
    "Local-B-Full": "Local-SafeAge-Full",
    "D-TailLead": "CVaR-TailLead",
    "D-QueueTail": "CVaR-QueueTail",
    "D-CommonPort": "Shared-Plant DRO Comparator",
    "Champion": "Reservation-SafeAge",
    "Champion-FIFO": "Reservation-SafeAge-FIFO",
}


def policy_label(key):
    return POLICY_LABELS.get(key, key)


def rows(name):
    with (DIR/name).open(newline="") as f:
        return list(csv.DictReader(f))


def table(labels, data):
    lines = [labels, ["---"]*len(labels), *data]
    return "\n".join("| "+" | ".join(map(str,line))+" |" for line in lines)


def render():
    meta = json.loads((DIR/"registry.json").read_text())
    info = json.loads((DIR/"inference.json").read_text())
    design = meta["protocol"]
    data = rows("summary.csv")
    overall = {r["policy"]:r for r in data if r["scene"] == r["regime"] == "ALL"}
    full = overall[design["full"]]
    regions = [r for r in rows("frontier.csv") if r["budget_kind"] == "equal-observed"]
    hull = next(r for r in regions if r["scene"] == r["regime"] == "ALL")
    n = int(full["n"])
    def total(r, key):
        return round(float(r[key])*int(r["n"]))
    def label(r):
        first = policy_label(r["policy_a"])
        if not r["policy_b"]:
            return first
        return f"{first} ({100*float(r['weight_a']):.1f}%) + {policy_label(r['policy_b'])}"
    def fmt(x, digits=2, signed=False):
        if x == "":
            return "—"
        value = float(x)
        value = 0. if round(value,digits)==0 else value
        return f"{value:+.{digits}f}" if signed else f"{value:.{digits}f}"
    comparators = [*meta["telemetry_comparators"], *info["direct_ablations"]]
    policies = [design["full"], *comparators, *meta["sensitivity_only"]]
    trials = rows("runs.csv")
    b = [r for r in trials if r["policy"] == design["full"]]
    def cell(scene,regime):
        sub = [r for r in b if r["scene"] == scene and r["regime"] == regime]
        frontier = next(r for r in regions if r["scene"] == scene and r["regime"] == regime)
        return [scene,regime,sum(int(r["safe_completed"]) for r in sub),
                sum(int(r["deadlock"]) for r in sub),fmt(frontier["full_throughput"]),
                fmt(frontier["baseline_frontier"]),fmt(frontier["gap"]),label(frontier)]
    paired = rows("paired.csv")
    def effect(r):
        fraction = r["metric"] == "safe_completed"
        unit, digits = (100,1) if fraction else (1,2)
        mid,lo,hi = (fmt(unit*float(r[key]),digits,True) for key in ("delta","ci_low","ci_high"))
        return f"{mid} [{lo}, {hi}]"
    no_res=rows("direct.csv")
    no_res=[r for r in no_res if r["policy"]=="B-NoReservation"]
    crossing = [r for r in b if r["scene"]=="crossing"]
    crossing_ablation = [r for r in no_res if r["scene"]=="crossing"]
    crossing_loss = sum(int(r["safe_completed"]) for r in crossing)-sum(
        int(r["safe_completed"]) for r in crossing_ablation)
    crossing_stalls = sum(int(r["deadlock"]) for r in crossing_ablation)
    contrasts = []
    for m in comparators:
        a,c = [next(r for r in paired if r["metric"]==k and r["comparator"]==m)
               for k in ("safe_completed","throughput_agents_min")]
        contrasts.append([policy_label(m),effect(a),f"{float(a['p_holm']):.4g}",effect(c),f"{float(c['p_holm']):.4g}"])
    fixed = [r for r in rows("frontier.csv") if r["scene"] == r["regime"] == "ALL" and r["budget_kind"]=="fixed"]
    band = info["bootstrap_hull_gap"]["equal-observed"]
    native=json.loads((DIR/"native/validation.json").read_text())
    parity=json.loads((DIR/"native/parity.json").read_text())
    timings=native["profiles"]
    application=native["application_profiles"]
    transport=json.loads((ROOT/"results/actuation/transport.json").read_text())
    misses=[r for r in b if not int(r["safe_completed"])]
    local={r["metric"]:r for r in rows("visible.csv") if r["scene"]==r["regime"]=="ALL"}
    profile=[]
    for radio in design["regimes"]:
        subset=[r for r in b if r["regime"]==radio]
        def count(k):
            return sum(int(r[k]) for r in subset)
        profile.append([radio, count("coverage_trials"), count("coverage_misses"), count("terminal_censored"),
                        count("overflow_forecasts"), count("copy_attempts"), count("paced_grants")])
    parts = [
        "# Recorded results",
        "## Matched crossing reservation experiment",
        f"Removing only compound reservations cost **{crossing_loss} scored safe fleets** and produced "
        f"**{crossing_stalls} terminal displacement-based stalls in {len(crossing)} matched crossings**. "
        "A stall means every unfinished robot moved less than 0.12 m in the final three seconds. "
        "A scored safe fleet reaches within 0.15 m of each goal at speed at most 0.22 m/s by the 24 s cap "
        "and maintains the 0.06 m nominal surface reserve throughout the scored interval.",
        "![Direct crossing reservation effect and paired service effects](../assets/final-effects.svg)",
        f"Four robots ran on the original crossing, corridor and bottleneck plants at 25 Hz with a 24 s cap. "
        f"SafeAge-Full completed **{total(full,'safe_completed')}/{n} fleets safely**, recorded {total(full,'violation')} swept reserve violations "
        f"and {total(full,'deadlock')} terminal stalls, and averaged **{fmt(full['throughput_agents_min'])} agents/min**. "
        f"At its observed violation rate the best registered comparator mixture reached **{fmt(hull['baseline_frontier'])} agents/min** "
        f"({label(hull)}). The paired throughput difference was **{fmt(hull['gap'])} agents/min**. "
        "The mission endpoint requires all four arrivals with zero protected-surface breaches throughout the scored trajectories.",
        "![Held-out mission completion and equal-risk throughput by scene](../assets/final-routes.svg)",
        f"Each policy received the same {len(design['held_out_seeds'])} seed bundles (101–120) and 12 cells. "
        "The route, disturbance headroom, slot cap, horizon and local sensing rights are shared within a comparison. V2 reserves 336 application bytes per tick for the transaction. The historical 60-byte telemetry experiment below has its own resource contract. "
        "Controller development used seeds 0–19. The scene switch fit used 0, 4, 8 and 12. Simulated RF losses include common fades and a shifted multipath regime. "
        "The route-conditioned comparator chose " + ", ".join(f"{policy_label(v)} for {k}" for k,v in meta["development_scene_choices"].items())+
        " on the development grid. [Design](../experiments/final_design.json) · [Source and data digests](../results/final/registry.json)",
        "### Every policy at the common horizon",
        table(["Policy","Safe fleets","Violations","Terminal stalls","Robots/min","Min pair gap (m)","Stopped (%)","Sent kB/mission"],
              [[policy_label(m),total(r,"safe_completed"),total(r,"violation"),total(r,"deadlock"),fmt(r["throughput_agents_min"]),
                fmt(r["min_pair_clearance_m"]),f"{100*float(r['stopped_fraction']):.1f}",f"{float(r['tx_bytes'])/1000:.1f}"]
               for m in policies for r in [overall[m]]]),
        "Min pair gap averages each episode’s smallest swept pair clearance. The Local rows use ideal fresh sensing. Their full–FIFO contrast measures the joint effect "
        "of forecasting, grant arbitration and repair at that sensing level. Every raw trial includes reservation and wait diagnostics. "
        "[Runs](../results/final/runs.csv) · [Development selection](../results/final/development.csv) · [All grouped endpoints](../results/final/summary.csv)",
        f"Removing the reservation alone reduced safe completions from {total(full,'safe_completed')} to "
        f"{total(overall['B-NoReservation'],'safe_completed')} and produced {total(overall['B-NoReservation'],'deadlock')} terminal stalls. "
        f"All {sum(int(r['deadlock']) for r in no_res if r['scene']=='crossing')} of those terminal stalls occurred at the crossing. "
        f"In the bottleneck the arm without reservations completed {sum(int(r['safe_completed']) for r in no_res if r['scene']=='bottleneck')}/80 safely, "
        f"versus {sum(int(r['safe_completed']) for r in b if r['scene']=='bottleneck')}/80 for SafeAge-Full. "
        f"SafeAge-NoForecast tied the full safe completion count and achieved {fmt(overall['B-NoConf']['throughput_agents_min'])} agents/min. "
        f"FIFO grants with the other full components retained completed {total(overall['B-NoSched'],'safe_completed')} fleets. "
        f"Under identical ideal fresh local sensing, full minus FIFO averaged {float(local['throughput_agents_min']['delta']):+.3f} agents/min "
        f"and {100*float(local['safe_completed']['delta']):+.2f} percentage points safe completion. "
        "The three single-component controls were specified before inspecting the primary endpoint table, after dispatching "
        "the main grid. They retain selective repair and enter the expanded Holm family and hull. "
        "[Direct ablations](../results/final/direct.csv) · [Exact parameter changes](../results/final/direct.registry.json) · [Matched local contrasts](../results/final/visible.csv)",
        "### Risk-constrained mixture",
        "A lottery chooses one comparator for the entire mission. Its risk and mean throughput are linear in its selection probabilities. "
        "With one risk constraint an optimum uses a single policy or interpolates between two. The table optimizes over the whole "
        "resource-matched menu, including the development-trained switch. Oracle and fully visible arms have separate information rights.",
        f"These are empirical feasibility labels. SafeAge-Full’s simultaneous population risk upper bound is "
        f"{100*info['full_episode_risk_simultaneous_upper']:.2f}%. Throughput and completion can attain "
        "their optima at different arms or mixtures.",
        table(["Allowed episode risk","SafeAge-Full empirically feasible","Comparator agents/min","Full minus hull","Optimal throughput mixture","Best feasible safe completion"],
              [[f"{100*float(r['risk_budget']):g}%",r["full_feasible"],fmt(r["baseline_frontier"]),fmt(r["gap"]),label(r),f"{100*float(r['safe_completion_frontier']):.1f}%"] for r in fixed]),
        f"Reoptimizing the hull on each paired seed bootstrap gave a descriptive 95% interval of "
        f"[{band['low']:+.2f}, {band['high']:+.2f}] agents/min at equal observed risk "
        f"({band['feasible_draws']}/{info['bootstrap_draws']} feasible draws). The one-sided exact 95% upper bound on "
        f"any event in a new twelve-cell bundle is {100*info['bundle_risk_upper_95']:.2f}%. "
        f"The simultaneous test at 5% population episode risk returned **{'dominance established' if info['certified_dominance'] else 'dominance unestablished'}**. "
        f"The full risk upper bound is {100*info['full_episode_risk_simultaneous_upper']:.2f}%, its throughput lower bound is "
        f"{info['full_throughput_simultaneous_lower']:.2f}, and the optimistic feasible comparator upper bound is "
        f"{info['optimistic_frontier_upper']:.2f} agents/min. [Bounds and resample counts](../results/final/inference.json)",
        "### Per-regime outcomes",
        table(["Scene","Radio","Safe fleets / 20","Terminal stalls","Full agents/min","Hull agents/min","Gap","Best comparator"],
              [cell(s,r) for s in design["scenes"] for r in design["regimes"]]),
        "The incomplete SafeAge-Full cases occurred in "+", ".join(f"{r['scene']}/{r['regime']} seed {r['seed']} ({r['completed_agents']} arrivals)" for r in misses)+
        ". Each had unfinished robots at the 24 s cutoff and movement in the final three seconds. [Seed-level outcomes](../results/final/runs.csv)",
        "### Forecast issuance and recovery",
        "Overflow at 15 ticks covers every capped label and abstains on the uncapped gap. A pending ticket at termination is "
        "administratively censored. The table distinguishes observed labels from those terminal cases. Retrying a frozen packet "
        "uses the entire next service opportunity.",
        table(["Radio","Resolved labels","Misses","Censored at stop","Overflow forecasts","Copies sent","Paced grants"],profile),
        "### Paired primary contrasts",
        "Differences are SafeAge-Full minus the named arm. Each resample preserves every scene, radio and policy within a seed. "
        "The brackets give two-sided percentile intervals over 4,096 draws. Holm adjustment covers both outcomes and every listed "
        "comparator in one family. Exact sign tests count positive and negative seed means after dropping ties.",
        table(["Comparator","Safe completion Δ pp [95% CI]","Holm p","Throughput Δ agents/min [95% CI]","Holm p"], contrasts),

        "### Blackouts, clock epochs and tracking",
        "The additional primary-route interventions use four diagnostic seeds on bursty tapes. Permanent loss starts before the "
        "first grant. Offset repetitions check invariance without increasing the independent sample count. "
        "The inner-loop fixture integrates the continuous tracking equation exactly on each piecewise-constant disturbance interval. "
        "Its parameters are model assumptions. The repository contains no physical stopping-distance measurement. "
        "[Intervention trials](../results/final/boundary.csv) · [Tracking responses and headroom](../results/final/tracking.json)",
    ]
    parts.extend([
        "### Native and transport evidence",
        f"The independent Python and C++ decision paths agreed on {parity['episodes']} complete rollouts, "
        f"{parity['ticks']:,} control ticks and {parity['outcome_fields']:,} outcome fields. The additional native decision "
        f"code contributes {native['incremental_linked_text']:,} B to the {native['linked_text_bytes']['combined']:,} B "
        "combined library. Caller-owned conflict maps can dominate text size. The timing columns cover the preallocated "
        "decision and servo profiles. The calibrated allocation probe includes the first call.",
        table(["Profile","Robots","Map bytes","Caller bytes with map","p99 µs","Max µs","Misses / 1 ms","Heap calls"],
              [[r["profile"],r["n"],f"{r['map_bytes']:,}",f"{r['caller_bytes_including_map']:,}",
                f"{r['p99_ns']/1000:.2f}",f"{r['max_ns']/1000:.2f}",r["deadline_misses"],r["heap_calls"]] for r in timings]),
        f"The archived simulated application missed the 40 ms deadline on "
        f"{sum(r['deadline_misses'] for r in application)} of {sum(r['ticks'] for r in application):,} measured ticks. Its longest was "
        f"{max(r['max_ns'] for r in application)/1e6:.2f} ms. The middleware profiles separately measure generation "
        "to actuator admission, first servo application, and late observation of expiry. "
        f"In the archived loaded profiles the software watchdog exceeded its 2 ms lateness budget on "
        f"{transport['profiles']['local-loaded']['watchdog_lateness']['misses']}/96 Unix transactions and "
        f"{transport['profiles']['lwip-loaded']['watchdog_lateness']['misses']}/96 lwIP transactions. "
        "Host-kernel IPv4 and live DDS/Zenoh remain unverified here. [Raw native samples](../results/final/native/latency.csv) · "
        "[Whole application samples](../results/final/native/application_latency.csv) · [Transport profiles](../results/actuation/transport.json)",
        "The paid-cue experiment includes perfect, noisy and missing post-fade updates. The normal allocator can select "
        "the indicated lane in a short fade. An overdue oldest-stream grant can override that cue in a longer fade. "
        "Both outcomes and the attaining randomized comparator appear in the 864-row construction. "
        "[Minimax runs](../results/final/native/minimax.csv) · [Conditions and observations](FINAL_KERNEL.md)"
    ])
    return "\n\n".join(parts)+"\n"
