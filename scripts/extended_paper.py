"""Render the extended evaluation and host measurements from archived evidence."""
import csv
import json
from pathlib import Path
from final_paper import policy_label, table

RESULTS = Path(__file__).resolve().parents[1] / "results"
STACK_LABELS = {"B": "Reservation-SafeAge", "D": "DRO-Stack"}


def read(path):
    return json.loads((RESULTS/path).read_text())


def rows(path):
    with (RESULTS/path).open(newline="") as source:
        return list(csv.DictReader(source))


def render():
    summary = read("champion/summary.json")
    route = read("champion/route-release.json")
    accounting = read("champion/command-accounting.json")
    challenge = read("stack-challenge/summary.json")
    factorial = read("service-factorial/means.json")
    arms = summary["arms"]
    cutoff = rows("champion/late_replay.csv")
    proof = read("champion/proofs.json")
    swept = read("champion/swept-interval.json")
    stability = read("champion/terminal-quiescence.json")
    late = [[r["seed"], i, f"{float(r[f'cutoff_goal_gap_{i}_m'])*1000:.2f}",
             f"{float(r[f'cutoff_speed_{i}_m_s']):.3f}", r[f"arrival_{i}_s"], r[f"rest_{i}_s"]]
            for r in cutoff for i in range(4) if float(r[f"arrival_{i}_s"])>24]
    forecasts = rows("champion/paired.csv")
    forecasts = [r for r in forecasts if r["policy"]=="Champion"]
    def ns(value):
        return f"{value/1e6:.3f}" if value is not None else "—"
    def nmiss(data):
        return f"{data['misses']}/{data['n']}"

    contrasts = []
    for stratum, outcome in challenge["strata"].items():
        a,b = [outcome["arms"][k] for k in ("B","D")]
        t = outcome["paired_B_minus_D"]["throughput_agents_min"]
        c = outcome["paired_B_minus_D"]["safe_completed"]
        contrasts.append([stratum, f"{a['safe_completions']}/{a['episodes']}",
                          f"{b['safe_completions']}/{b['episodes']}",f"{a['throughput']:.3f}",
                          f"{b['throughput']:.3f}",f"{t['delta']:+.3f} [{t['lower']:+.2f}, {t['upper']:+.2f}]",
                          f"{100*c['delta']:+.2f} [{100*c['lower']:+.2f}, {100*c['upper']:+.2f}]",
                          f"{100*a['population_risk_upper']:.2f}% / {100*b['population_risk_upper']:.2f}%"])
    return "\n\n".join([
        "## Extended Evaluation Through Reference Rest",
        f"Every arm ran {arms['Champion']['episodes']:,} episodes on {summary['bundles']} independent synthetic seed "
        "bundles. One bundle contains all 12 scene–radio cells. Radio and mission credit stop at the first "
        "fleet-wide completion or 24 s. Stored leases can continue after the scoring cutoff. The registered "
        "clearance score ends at first joint reference rest. Reservation-SafeAge adds ordered-lane handling "
        "and revised radio scheduling to the earlier SafeAge-Full configuration.",
        table(["Arm","Scored safe fleets","Agents/min","Event bundles","Simultaneous risk upper"],
              [[policy_label(name),f"{r['safe_completions']}/{r['episodes']}",f"{r['throughput']:.3f}",r["event_bundles"],
                f"{100*r['population_risk_upper']:.2f}%"] for name,r in arms.items()]),
        "The original scene switch attained the largest empirical throughput. The retuned switch attained "
        "the largest empirical completion count. Reservation-SafeAge’s simultaneous risk bound cleared the "
        "registered 5% synthetic-bundle threshold. The paired throughput and completion bounds leave joint "
        "dominance unresolved. The Shared-Plant DRO Comparator transfers the grant and reservation components "
        "to the SafeAge plant and receiver. "
        "[Registration](../synthesis/registration.json) · [Paired bounds and full frontier](../results/champion/summary.json)",
        "### Cutoff diagnostic",
        table(["Seed","Robot","Goal gap at 24 s (mm)","Speed at cap (m/s)","Arrival (s)","Rest (s)"],late),
        "![Diagnostic arrival and rest after cutoff](../assets/cutoff-rest.svg)",
        "The four late robots retained motion after the 24 s cutoff. The diagnostic retains all original "
        "pre-cutoff outcomes and disables all later traffic. These inspected seeds are development evidence. "
        "[Recorded tail states](../results/champion/late_replay.csv)",
        f"A sustained-rest sensitivity replayed all {stability['incomplete_episodes']} incomplete extended-evaluation "
        f"episodes. In {stability['changed_tail_episodes']} Shared-Plant DRO Comparator episodes, a live held authority could "
        "restart after the first joint rest. The extended replay left minimum clearance, violation and "
        "within-cap completion unchanged. [Sustained-rest sensitivity](../results/champion/terminal-quiescence.json)",
        "### Forecast accounting",
        table(["Radio","Issued","Resolved","Terminal censored","Timeout labels","Overflow issued"],
              [[regime, sum(int(r["coverage_trials"])+int(r["terminal_censored"]) for r in subset),
                *[sum(int(r[key]) for r in subset) for key in ("coverage_trials","terminal_censored",
                                                              "timeout_labels","overflow_forecasts")]]
               for regime in dict.fromkeys(r["regime"] for r in forecasts)
               for subset in [[r for r in forecasts if r["regime"]==regime]]]),
        f"The paid-cue regression checked {proof['paid_information_conditions']} exact conditions with the typed "
        "receiver and a common charged terminal commitment. The capped label and uncapped abstention have "
        "different scope. Development tapes report age-stratified ticket counts with and without overflow, "
        "plus joint report delivery and installation for selected actions. Selected-action reliability is "
        "descriptive under the emulator. [Exact game rows](../results/champion/paid-information.csv) · "
        "[Development ticket counts](../results/champion/development-ticket-reliability.csv) · "
        "[Development selected-link counts](../results/champion/development-selected-link.csv)",
        "## Prospective Cross-Stack Benchmark",
        f"Each stratum pairs {challenge['seed_bundles']} synthetic seed bundles across all three maps and four radio "
        "regimes. The common 40 ms channel allows one paid report opportunity and up to 1,120 application bytes "
        "per slot. Reservation-SafeAge reserves three frames. DRO-Stack reserves ten to preserve its four "
        "command/acknowledgment paths. The DRO-Stack reference receives a successful sample one tick later, "
        "while Reservation-SafeAge uses subslot "
        "stamps. Each reference stack keeps its own geometry admission, age logic, reservation and local brake. "
        "The test models link opportunities and does not measure serialization, middleware airtime or hardware performance.",
        "The paired effects subtract DRO-Stack outcomes from Reservation-SafeAge outcomes. "
        "Risk bounds appear in the same controller order as the completion and throughput columns.",
        table(["Stratum","Reservation-SafeAge safe fleets","DRO-Stack safe fleets","Reservation-SafeAge agents/min",
               "DRO-Stack agents/min","Paired Δ agents/min [simultaneous interval]",
               "Paired Δ completion pp [simultaneous interval]","Simultaneous risk upper bounds"],contrasts),
        "The interval endpoints leave both the +0.05 agents/min superiority margin and the −2 pp completion "
        "noninferiority margin unresolved. The event risk bounds concern independent simulated bundles. "
        "[Frozen design](../synthesis/stack_challenge.json) · [Rows](../results/stack-challenge/runs.csv) · "
        "[Inference](../results/stack-challenge/summary.json) · [Comparator source provenance](../synthesis/track_d/upstream/provenance.json)",
        "### Fixed-planner service factorial",
        "An orthogonal test kept the SafeAge route planner, reservation, receiver and brake fixed. It crossed "
        "the SafeAge and DRO-Stack grant scores with adaptive forecasting and selective repair. Each of the eight arms received the same "
        "24 bundles. Repair changed mean throughput in opposite directions under the two grant scores.",
        table(["Grant","Forecast","Selective repair","Scored safe fleets","Agents/min","Events"],
              [[STACK_LABELS[r["grant"]],"on" if r["forecast"] else "off","on" if r["repair"] else "off",
                f"{r['safe_completed']}/{r['episodes']}", f"{r['throughput']:.3f}",r["events"]] for r in factorial]),
        "[Frozen factorial](../synthesis/service_factorial.json) · [Per-episode rows](../results/service-factorial/runs.csv)",
        "## Commissioned host route measurements",
        "Mode-one callbacks were exercised over Unix datagrams and pinned lwIP. An occupied restart, stale "
        "command replay and an isolated braking peer were observed in every carrier/load profile. A separate "
        "gateway SIGKILL left four independently moving host reference actuators at rest. An independent "
        "reconstruction of the programmed path scores nominal trajectories through rest.",
        table(["Carrier/load","Installs / command callbacks","Min clearance (m)","Receive→install max (ms)",
               "Install >1 ms","Modeled brake after expiry","Timer wake >2 ms","Timer wake max (ms)"],
              [[name,f"{p['installs']}/{accounting[name]['delivered_command_callbacks']}",
                f"{p['min_swept_clearance_m']:.3f}",ns(p["receive_to_install"]["max_ns"]),
                nmiss(p["receive_to_install"]),nmiss(p["brake_from_lease_expiry"]),nmiss(p["wake_from_program_cut"]),
                ns(p["wake_from_program_cut"]["max_ns"])] for name,p in route["profiles"].items()]),
        "Install latency covers accepted positive drive programs. The ledger reports every delivered callback "
        "without an observed positive program. Replaced commits can lack an expiry observation. Wakes are "
        "measurements of the reporting timer. The independently precommitted "
        "program defines the reference brake onset. Physical brake onset and host response under a bounded "
        "interference model remain open. [Command and brake accounting](../results/champion/command-accounting.json)",
        table(["64-robot profile","Slots","Load/parse (ms)","Map (bytes)","Gateway (bytes)","Per actuator (bytes)",
               "Callback chain p99 (ms)","Max (ms)","Over 40 ms","Allocator calls on measured thread"],
              [[name,p["transactions"],ns(p["map_load_ns"]),f"{p['map_bytes']:,}",f"{p['gateway_bytes']:,}",
                f"{p['per_actuator_bytes']:,}",ns(p["scheduled_chain_ns"]["p99_ns"]),
                ns(p["scheduled_chain_ns"]["max_ns"]),nmiss(p["scheduled_chain_ns"]),p["allocator_calls"]]
               for name,p in route["dense"].items()]),
        "![Commissioned dense callback latency](../assets/native-latency.svg)",
        "The 64-robot fixture uses a radial conflict map in one process. Host-kernel IPv4 bind was denied "
        "by the sandbox, and ROS 2, DDS and Zenoh were unavailable. "
        "[Host route release measurements and compiler identity](../results/champion/route-release.json) · "
        "[Source and capture digests](../results/champion/route-build.json) · "
        "[Actuation contract](ACTUATION.md) · [Native accounting](FINAL_KERNEL.md)",
        f"An independent rational Bernstein enclosure checked the native swept scorer on {swept['fixtures']} "
        "near-tangent pair paths, including repeated stationary roots. These fixtures supplement the cell and "
        "program invariants. [Interval fixtures](../results/champion/swept-interval.json)",
    ])+"\n"
