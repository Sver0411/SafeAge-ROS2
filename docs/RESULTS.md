# Recorded results

## Matched crossing reservation experiment

Removing only compound reservations cost **48 scored safe fleets** and produced **48 terminal displacement-based stalls in 80 matched crossings**. A stall means every unfinished robot moved less than 0.12 m in the final three seconds. A scored safe fleet reaches within 0.15 m of each goal at speed at most 0.22 m/s by the 24 s cap and maintains the 0.06 m nominal surface reserve throughout the scored interval.

![Direct crossing reservation effect and paired service effects](../assets/final-effects.svg)

Four robots ran on the original crossing, corridor and bottleneck plants at 25 Hz with a 24 s cap. SafeAge-Full completed **237/240 fleets safely**, recorded 0 swept reserve violations and 0 terminal stalls, and averaged **18.14 agents/min**. At its observed violation rate the best registered comparator mixture reached **18.43 agents/min** (Dev-SceneSwitch). The paired throughput difference was **-0.29 agents/min**. The mission endpoint requires all four arrivals with zero protected-surface breaches throughout the scored trajectories.

![Held-out mission completion and equal-risk throughput by scene](../assets/final-routes.svg)

Each policy received the same 20 seed bundles (101–120) and 12 cells. The route, disturbance headroom, slot cap, horizon and local sensing rights are shared within a comparison. V2 reserves 336 application bytes per tick for the transaction. The historical 60-byte telemetry experiment below has its own resource contract. Controller development used seeds 0–19. The scene switch fit used 0, 4, 8 and 12. Simulated RF losses include common fades and a shifted multipath regime. The route-conditioned comparator chose R0-F0-Critical for bottleneck, Lead-10 for corridor, CVaR-TailLead for crossing on the development grid. [Design](../experiments/final_design.json) · [Source and data digests](../results/final/registry.json)

### Every policy at the common horizon

| Policy | Safe fleets | Violations | Terminal stalls | Robots/min | Min pair gap (m) | Stopped (%) | Sent kB/mission |
| --- | --- | --- | --- | --- | --- | --- | --- |
| SafeAge-Full | 237 | 0 | 0 | 18.14 | 0.37 | 18.5 | 100.2 |
| R0-F0-FIFO | 194 | 0 | 44 | 15.31 | 0.35 | 25.8 | 114.8 |
| R0-F0-Critical | 190 | 0 | 49 | 15.20 | 0.35 | 26.2 | 114.9 |
| R0-F1-FIFO | 194 | 0 | 44 | 15.28 | 0.35 | 25.7 | 114.9 |
| R0-F1-Critical | 198 | 0 | 40 | 15.83 | 0.35 | 24.3 | 112.3 |
| R1-F0-FIFO | 236 | 0 | 0 | 17.86 | 0.36 | 19.7 | 102.7 |
| R1-F0-Critical | 239 | 0 | 0 | 18.23 | 0.37 | 18.6 | 99.9 |
| R1-F1-FIFO | 236 | 0 | 0 | 17.86 | 0.36 | 19.6 | 102.7 |
| R1-F1-Critical | 239 | 0 | 0 | 18.14 | 0.37 | 18.8 | 100.5 |
| SafeAge-BlindRepair | 240 | 0 | 0 | 18.16 | 0.37 | 18.8 | 100.3 |
| CVaR-TailLead | 240 | 0 | 0 | 18.17 | 0.36 | 18.5 | 100.4 |
| CVaR-QueueTail | 235 | 0 | 0 | 17.98 | 0.38 | 18.8 | 101.5 |
| Lead-0 | 239 | 0 | 0 | 18.23 | 0.37 | 18.6 | 99.9 |
| Lead-4 | 238 | 0 | 0 | 18.26 | 0.37 | 18.4 | 99.7 |
| Lead-10 | 238 | 0 | 0 | 18.23 | 0.37 | 18.1 | 99.7 |
| SafeAge-ROS2 | 44 | 0 | 192 | 3.45 | 0.64 | 66.6 | 159.0 |
| SafeAge-NoConf | 100 | 0 | 99 | 7.87 | 0.34 | 40.9 | 144.0 |
| SafeAge-NoSched | 45 | 0 | 191 | 3.57 | 0.68 | 66.7 | 157.6 |
| Static-WorstCase-CBF | 0 | 0 | 240 | 0.00 | 1.05 | 93.1 | 174.4 |
| Vanilla-CBF+FIFO | 183 | 0 | 43 | 14.27 | 0.36 | 24.7 | 119.1 |
| Vanilla-CBF+EDF | 193 | 0 | 33 | 14.98 | 0.36 | 22.2 | 115.6 |
| Vanilla-CBF+MaxWeight-AoI | 188 | 0 | 39 | 14.43 | 0.35 | 24.5 | 119.3 |
| Dev-SceneSwitch | 239 | 0 | 0 | 18.43 | 0.37 | 17.4 | 98.5 |
| SafeAge-NoForecast | 237 | 0 | 0 | 18.16 | 0.37 | 18.6 | 100.2 |
| SafeAge-FIFO | 240 | 0 | 0 | 18.07 | 0.36 | 19.0 | 101.3 |
| SafeAge-NoReservation | 191 | 0 | 48 | 15.24 | 0.36 | 25.7 | 114.3 |
| Local-SafeAge-Full | 240 | 0 | 0 | 18.36 | 0.36 | 17.9 | 99.2 |
| Local-FIFO | 238 | 0 | 0 | 18.03 | 0.35 | 19.2 | 101.8 |
| Oracle-ZeroDelay | 178 | 0 | 41 | 13.46 | 0.34 | 26.2 | 123.6 |

Min pair gap averages each episode’s smallest swept pair clearance. The Local rows use ideal fresh sensing. Their full–FIFO contrast measures the joint effect of forecasting, grant arbitration and repair at that sensing level. Every raw trial includes reservation and wait diagnostics. [Runs](../results/final/runs.csv) · [Development selection](../results/final/development.csv) · [All grouped endpoints](../results/final/summary.csv)

Removing the reservation alone reduced safe completions from 237 to 191 and produced 48 terminal stalls. All 48 of those terminal stalls occurred at the crossing. In the bottleneck the arm without reservations completed 79/80 safely, versus 77/80 for SafeAge-Full. SafeAge-NoForecast tied the full safe completion count and achieved 18.16 agents/min. FIFO grants with the other full components retained completed 240 fleets. Under identical ideal fresh local sensing, full minus FIFO averaged +0.329 agents/min and +0.83 percentage points safe completion. The three single-component controls were specified before inspecting the primary endpoint table, after dispatching the main grid. They retain selective repair and enter the expanded Holm family and hull. [Direct ablations](../results/final/direct.csv) · [Exact parameter changes](../results/final/direct.registry.json) · [Matched local contrasts](../results/final/visible.csv)

### Risk-constrained mixture

A lottery chooses one comparator for the entire mission. Its risk and mean throughput are linear in its selection probabilities. With one risk constraint an optimum uses a single policy or interpolates between two. The table optimizes over the whole resource-matched menu, including the development-trained switch. Oracle and fully visible arms have separate information rights.

These are empirical feasibility labels. SafeAge-Full’s simultaneous population risk upper bound is 29.34%. Throughput and completion can attain their optima at different arms or mixtures.

| Allowed episode risk | SafeAge-Full empirically feasible | Comparator agents/min | Full minus hull | Optimal throughput mixture | Best feasible safe completion |
| --- | --- | --- | --- | --- | --- |
| 0% | 1 | 18.43 | -0.29 | Dev-SceneSwitch | 100.0% |
| 1% | 1 | 18.43 | -0.29 | Dev-SceneSwitch | 100.0% |
| 5% | 1 | 18.43 | -0.29 | Dev-SceneSwitch | 100.0% |
| 15% | 1 | 18.43 | -0.29 | Dev-SceneSwitch | 100.0% |

Reoptimizing the hull on each paired seed bootstrap gave a descriptive 95% interval of [-0.40, -0.17] agents/min at equal observed risk (4096/4096 feasible draws). The one-sided exact 95% upper bound on any event in a new twelve-cell bundle is 13.91%. The simultaneous test at 5% population episode risk returned **dominance unestablished**. The full risk upper bound is 29.34%, its throughput lower bound is 1.47, and the optimistic feasible comparator upper bound is 35.10 agents/min. [Bounds and resample counts](../results/final/inference.json)

### Per-regime outcomes

| Scene | Radio | Safe fleets / 20 | Terminal stalls | Full agents/min | Hull agents/min | Gap | Best comparator |
| --- | --- | --- | --- | --- | --- | --- | --- |
| crossing | light | 20 | 0 | 21.69 | 21.71 | -0.03 | Lead-10 |
| crossing | bursty | 20 | 0 | 21.27 | 21.51 | -0.24 | SafeAge-NoForecast |
| crossing | outage | 20 | 0 | 16.26 | 17.01 | -0.75 | Lead-4 |
| crossing | shifted-multipath | 20 | 0 | 21.27 | 21.45 | -0.17 | R1-F0-Critical |
| corridor | light | 20 | 0 | 21.12 | 21.13 | -0.01 | R1-F0-FIFO |
| corridor | bursty | 20 | 0 | 21.11 | 21.11 | 0.00 | SafeAge-NoReservation |
| corridor | outage | 20 | 0 | 14.90 | 15.51 | -0.61 | Lead-4 |
| corridor | shifted-multipath | 20 | 0 | 21.02 | 21.07 | -0.06 | CVaR-QueueTail |
| bottleneck | light | 20 | 0 | 16.24 | 17.00 | -0.75 | R0-F1-FIFO |
| bottleneck | bursty | 20 | 0 | 16.10 | 16.93 | -0.83 | SafeAge-NoReservation |
| bottleneck | outage | 17 | 0 | 11.24 | 11.86 | -0.61 | SafeAge-NoReservation |
| bottleneck | shifted-multipath | 20 | 0 | 15.48 | 16.41 | -0.94 | R0-F0-Critical |

The incomplete SafeAge-Full cases occurred in bottleneck/outage seed 105 (2 arrivals), bottleneck/outage seed 109 (3 arrivals), bottleneck/outage seed 116 (3 arrivals). Each had unfinished robots at the 24 s cutoff and movement in the final three seconds. [Seed-level outcomes](../results/final/runs.csv)

### Forecast issuance and recovery

Overflow at 15 ticks covers every capped label and abstains on the uncapped gap. A pending ticket at termination is administratively censored. The table distinguishes observed labels from those terminal cases. Retrying a frozen packet uses the entire next service opportunity.

| Radio | Resolved labels | Misses | Censored at stop | Overflow forecasts | Copies sent | Paced grants |
| --- | --- | --- | --- | --- | --- | --- |
| light | 17895 | 1928 | 149 | 975 | 0 | 538 |
| bursty | 13104 | 1739 | 145 | 1470 | 917 | 545 |
| outage | 7438 | 401 | 89 | 6275 | 4946 | 54 |
| shifted-multipath | 11898 | 1693 | 138 | 1765 | 1521 | 472 |

### Paired primary contrasts

Differences are SafeAge-Full minus the named arm. Each resample preserves every scene, radio and policy within a seed. The brackets give two-sided percentile intervals over 4,096 draws. Holm adjustment covers both outcomes and every listed comparator in one family. Exact sign tests count positive and negative seed means after dropping ties.

| Comparator | Safe completion Δ pp [95% CI] | Holm p | Throughput Δ agents/min [95% CI] | Holm p |
| --- | --- | --- | --- | --- |
| R0-F0-FIFO | +17.9 [+12.1, +23.8] | 0.009064 | +2.83 [+1.54, +4.05] | 1 |
| R0-F0-Critical | +19.6 [+14.2, +24.6] | 0.0006104 | +2.94 [+1.77, +4.04] | 1 |
| R0-F1-FIFO | +17.9 [+12.1, +23.8] | 0.009064 | +2.86 [+1.58, +4.07] | 1 |
| R0-F1-Critical | +16.2 [+11.2, +20.8] | 0.00116 | +2.31 [+1.20, +3.37] | 1 |
| R1-F0-FIFO | +0.4 [-0.8, +1.7] | 1 | +0.28 [+0.14, +0.41] | 0.01248 |
| R1-F0-Critical | -0.8 [-2.1, +0.0] | 1 | -0.08 [-0.18, +0.01] | 1 |
| R1-F1-FIFO | +0.4 [-0.8, +1.7] | 1 | +0.29 [+0.14, +0.42] | 0.0773 |
| R1-F1-Critical | -0.8 [-2.1, +0.0] | 1 | +0.00 [-0.12, +0.12] | 1 |
| SafeAge-BlindRepair | -1.3 [-2.5, +0.0] | 1 | -0.01 [-0.15, +0.11] | 1 |
| CVaR-TailLead | -1.3 [-2.5, +0.0] | 1 | -0.03 [-0.14, +0.08] | 1 |
| CVaR-QueueTail | +0.8 [-1.3, +3.3] | 1 | +0.16 [+0.00, +0.32] | 1 |
| Lead-0 | -0.8 [-2.1, +0.0] | 1 | -0.08 [-0.18, +0.01] | 1 |
| Lead-4 | -0.4 [-1.7, +0.8] | 1 | -0.12 [-0.25, +0.01] | 1 |
| Lead-10 | -0.4 [-2.1, +0.8] | 1 | -0.09 [-0.20, +0.01] | 1 |
| SafeAge-ROS2 | +80.4 [+77.9, +82.9] | 9.537e-05 | +14.70 [+14.23, +15.13] | 9.537e-05 |
| SafeAge-NoConf | +57.1 [+53.8, +60.0] | 9.537e-05 | +10.27 [+10.01, +10.53] | 9.537e-05 |
| SafeAge-NoSched | +80.0 [+77.1, +82.9] | 9.537e-05 | +14.57 [+14.10, +15.06] | 9.537e-05 |
| Static-WorstCase-CBF | +98.8 [+97.5, +100.0] | 9.537e-05 | +18.14 [+17.94, +18.32] | 9.537e-05 |
| Vanilla-CBF+FIFO | +22.5 [+17.1, +27.9] | 0.0001602 | +3.87 [+2.63, +5.12] | 0.001482 |
| Vanilla-CBF+EDF | +18.3 [+12.9, +24.2] | 0.0006104 | +3.16 [+1.93, +4.46] | 0.001482 |
| Vanilla-CBF+MaxWeight-AoI | +20.4 [+15.4, +25.4] | 0.0001602 | +3.71 [+2.55, +4.90] | 0.001482 |
| Dev-SceneSwitch | -0.8 [-2.1, +0.0] | 1 | -0.29 [-0.40, -0.17] | 0.0773 |
| SafeAge-NoForecast | +0.0 [+0.0, +0.0] | 1 | -0.02 [-0.07, +0.04] | 1 |
| SafeAge-FIFO | -1.3 [-2.5, +0.0] | 1 | +0.08 [-0.04, +0.19] | 1 |
| SafeAge-NoReservation | +19.2 [+13.3, +24.6] | 0.004929 | +2.90 [+1.65, +4.07] | 0.3309 |

### Blackouts, clock epochs and tracking

The additional primary-route interventions use four diagnostic seeds on bursty tapes. Permanent loss starts before the first grant. Offset repetitions check invariance without increasing the independent sample count. The inner-loop fixture integrates the continuous tracking equation exactly on each piecewise-constant disturbance interval. Its parameters are model assumptions. The repository contains no physical stopping-distance measurement. [Intervention trials](../results/final/boundary.csv) · [Tracking responses and headroom](../results/final/tracking.json)

### Native and transport evidence

The independent Python and C++ decision paths agreed on 52 complete rollouts, 19,996 control ticks and 3,120 outcome fields. The additional native decision code contributes 2,128 B to the 10,512 B combined library. Caller-owned conflict maps can dominate text size. The timing columns cover the preallocated decision and servo profiles. The calibrated allocation probe includes the first call.

| Profile | Robots | Map bytes | Caller bytes with map | p99 µs | Max µs | Misses / 1 ms | Heap calls |
| --- | --- | --- | --- | --- | --- | --- | --- |
| ambient | 4 | 7,752 | 8,268 | 2.08 | 86.38 | 0 | 0 |
| ambient | 64 | 4,694,272 | 4,699,408 | 77.83 | 103.12 | 0 | 0 |
| competing_two_busy_processes | 4 | 7,752 | 8,268 | 1.12 | 1.83 | 0 | 0 |
| competing_two_busy_processes | 64 | 4,694,272 | 4,699,408 | 96.42 | 781.46 | 0 | 0 |

The archived simulated application missed the 40 ms deadline on 1 of 1,958 measured ticks. Its longest was 43.15 ms. The middleware profiles separately measure generation to actuator admission, first servo application, and late observation of expiry. In the archived loaded profiles the software watchdog exceeded its 2 ms lateness budget on 15/96 Unix transactions and 2/96 lwIP transactions. Host-kernel IPv4 and live DDS/Zenoh remain unverified here. [Raw native samples](../results/final/native/latency.csv) · [Whole application samples](../results/final/native/application_latency.csv) · [Transport profiles](../results/actuation/transport.json)

The paid-cue experiment includes perfect, noisy and missing post-fade updates. The normal allocator can select the indicated lane in a short fade. An overdue oldest-stream grant can override that cue in a longer fade. Both outcomes and the attaining randomized comparator appear in the 864-row construction. [Minimax runs](../results/final/native/minimax.csv) · [Conditions and observations](FINAL_KERNEL.md)

## Extended Evaluation Through Reference Rest

Every arm ran 1,728 episodes on 144 independent synthetic seed bundles. One bundle contains all 12 scene–radio cells. Radio and mission credit stop at the first fleet-wide completion or 24 s. Stored leases can continue after the scoring cutoff. The registered clearance score ends at first joint reference rest. Reservation-SafeAge adds ordered-lane handling and revised radio scheduling to the earlier SafeAge-Full configuration.

| Arm | Scored safe fleets | Agents/min | Event bundles | Simultaneous risk upper |
| --- | --- | --- | --- | --- |
| Reservation-SafeAge | 1717/1728 | 18.206 | 0 | 4.37% |
| Scene-Switch-Original | 1723/1728 | 18.353 | 0 | 4.37% |
| Scene-Switch-Retuned | 1724/1728 | 18.330 | 0 | 4.37% |
| Reservation-SafeAge-FIFO | 1718/1728 | 18.063 | 0 | 4.37% |
| SafeAge-Full | 1723/1728 | 18.093 | 0 | 4.37% |
| SafeAge-FIFO | 1709/1728 | 17.902 | 0 | 4.37% |
| SafeAge-NoForecast | 1722/1728 | 18.100 | 0 | 4.37% |
| SafeAge-NoRetry | 1722/1728 | 18.091 | 0 | 4.37% |
| SafeAge-BlindRepair | 1715/1728 | 17.997 | 0 | 4.37% |
| SafeAge-NoReservation | 1389/1728 | 15.379 | 0 | 4.37% |
| Shared-Plant DRO Comparator | 1441/1728 | 12.127 | 0 | 4.37% |

The original scene switch attained the largest empirical throughput. The retuned switch attained the largest empirical completion count. Reservation-SafeAge’s simultaneous risk bound cleared the registered 5% synthetic-bundle threshold. The paired throughput and completion bounds leave joint dominance unresolved. The Shared-Plant DRO Comparator transfers the grant and reservation components to the SafeAge plant and receiver. [Registration](../synthesis/registration.json) · [Paired bounds and full frontier](../results/champion/summary.json)

### Cutoff diagnostic

| Seed | Robot | Goal gap at 24 s (mm) | Speed at cap (m/s) | Arrival (s) | Rest (s) |
| --- | --- | --- | --- | --- | --- |
| 105 | 1 | 24.24 | 0.250 | 24.04 | 24.2 |
| 105 | 3 | 129.66 | 0.580 | 24.28 | 24.48 |
| 109 | 3 | 267.72 | 0.834 | 24.48 | 24.68 |
| 116 | 3 | 65.39 | 0.412 | 24.16 | 24.32 |

![Diagnostic arrival and rest after cutoff](../assets/cutoff-rest.svg)

The four late robots retained motion after the 24 s cutoff. The diagnostic retains all original pre-cutoff outcomes and disables all later traffic. These inspected seeds are development evidence. [Recorded tail states](../results/champion/late_replay.csv)

A sustained-rest sensitivity replayed all 705 incomplete extended-evaluation episodes. In 6 Shared-Plant DRO Comparator episodes, a live held authority could restart after the first joint rest. The extended replay left minimum clearance, violation and within-cap completion unchanged. [Sustained-rest sensitivity](../results/champion/terminal-quiescence.json)

### Forecast accounting

| Radio | Issued | Resolved | Terminal censored | Timeout labels | Overflow issued |
| --- | --- | --- | --- | --- | --- |
| light | 127277 | 125952 | 1325 | 410 | 7083 |
| bursty | 94038 | 92758 | 1280 | 2863 | 11603 |
| outage | 57070 | 56410 | 660 | 17109 | 45722 |
| shifted-multipath | 87070 | 85939 | 1131 | 4136 | 13053 |

The paid-cue regression checked 144 exact conditions with the typed receiver and a common charged terminal commitment. The capped label and uncapped abstention have different scope. Development tapes report age-stratified ticket counts with and without overflow, plus joint report delivery and installation for selected actions. Selected-action reliability is descriptive under the emulator. [Exact game rows](../results/champion/paid-information.csv) · [Development ticket counts](../results/champion/development-ticket-reliability.csv) · [Development selected-link counts](../results/champion/development-selected-link.csv)

## Prospective Cross-Stack Benchmark

Each stratum pairs 144 synthetic seed bundles across all three maps and four radio regimes. The common 40 ms channel allows one paid report opportunity and up to 1,120 application bytes per slot. Reservation-SafeAge reserves three frames. DRO-Stack reserves ten to preserve its four command/acknowledgment paths. The DRO-Stack reference receives a successful sample one tick later, while Reservation-SafeAge uses subslot stamps. Each reference stack keeps its own geometry admission, age logic, reservation and local brake. The test models link opportunities and does not measure serialization, middleware airtime or hardware performance.

The paired effects subtract DRO-Stack outcomes from Reservation-SafeAge outcomes. Risk bounds appear in the same controller order as the completion and throughput columns.

| Stratum | Reservation-SafeAge safe fleets | DRO-Stack safe fleets | Reservation-SafeAge agents/min | DRO-Stack agents/min | Paired Δ agents/min [simultaneous interval] | Paired Δ completion pp [simultaneous interval] | Simultaneous risk upper bounds |
| --- | --- | --- | --- | --- | --- | --- | --- |
| telemetry-only | 1722/1728 | 1727/1728 | 18.201 | 16.572 | +1.629 [-9.41, +12.67] | -0.29 [-27.88, +27.30] | 3.73% / 3.73% |
| ideal-local | 1726/1728 | 1728/1728 | 18.349 | 17.026 | +1.324 [-9.71, +12.36] | -0.12 [-27.71, +27.47] | 3.73% / 3.73% |

The interval endpoints leave both the +0.05 agents/min superiority margin and the −2 pp completion noninferiority margin unresolved. The event risk bounds concern independent simulated bundles. [Frozen design](../synthesis/stack_challenge.json) · [Rows](../results/stack-challenge/runs.csv) · [Inference](../results/stack-challenge/summary.json) · [Comparator source provenance](../synthesis/track_d/upstream/provenance.json)

### Fixed-planner service factorial

An orthogonal test kept the SafeAge route planner, reservation, receiver and brake fixed. It crossed the SafeAge and DRO-Stack grant scores with adaptive forecasting and selective repair. Each of the eight arms received the same 24 bundles. Repair changed mean throughput in opposite directions under the two grant scores.

| Grant | Forecast | Selective repair | Scored safe fleets | Agents/min | Events |
| --- | --- | --- | --- | --- | --- |
| Reservation-SafeAge | off | off | 287/288 | 18.112 | 0 |
| Reservation-SafeAge | off | on | 288/288 | 18.040 | 0 |
| Reservation-SafeAge | on | off | 288/288 | 18.166 | 0 |
| Reservation-SafeAge | on | on | 288/288 | 18.070 | 0 |
| DRO-Stack | off | off | 276/288 | 14.676 | 0 |
| DRO-Stack | off | on | 281/288 | 14.994 | 0 |
| DRO-Stack | on | off | 273/288 | 14.670 | 0 |
| DRO-Stack | on | on | 280/288 | 14.937 | 0 |

[Frozen factorial](../synthesis/service_factorial.json) · [Per-episode rows](../results/service-factorial/runs.csv)

## Commissioned host route measurements

Mode-one callbacks were exercised over Unix datagrams and pinned lwIP. An occupied restart, stale command replay and an isolated braking peer were observed in every carrier/load profile. A separate gateway SIGKILL left four independently moving host reference actuators at rest. An independent reconstruction of the programmed path scores nominal trajectories through rest.

| Carrier/load | Installs / command callbacks | Min clearance (m) | Receive→install max (ms) | Install >1 ms | Modeled brake after expiry | Timer wake >2 ms | Timer wake max (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| local-idle | 79/151 | 0.730 | 0.014 | 0/79 | 0/11 | 6/11 | 5.035 |
| local-loaded | 78/148 | 0.761 | 0.007 | 0/78 | 0/11 | 8/11 | 7.190 |
| lwip-idle | 76/117 | 0.761 | 0.009 | 0/76 | 0/9 | 5/9 | 5.057 |
| lwip-loaded | 78/148 | 0.761 | 0.017 | 0/78 | 0/11 | 7/11 | 10.890 |

Install latency covers accepted positive drive programs. The ledger reports every delivered callback without an observed positive program. Replaced commits can lack an expiry observation. Wakes are measurements of the reporting timer. The independently precommitted program defines the reference brake onset. Physical brake onset and host response under a bounded interference model remain open. [Command and brake accounting](../results/champion/command-accounting.json)

| 64-robot profile | Slots | Load/parse (ms) | Map (bytes) | Gateway (bytes) | Per actuator (bytes) | Callback chain p99 (ms) | Max (ms) | Over 40 ms | Allocator calls on measured thread |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| idle | 160 | 60.974 | 812,872 | 54,328 | 38,016 | 5.113 | 5.115 | 0/160 | 0 |
| loaded | 160 | 56.228 | 812,872 | 54,328 | 38,016 | 13.070 | 13.390 | 0/160 | 0 |

![Commissioned dense callback latency](../assets/native-latency.svg)

The 64-robot fixture uses a radial conflict map in one process. Host-kernel IPv4 bind was denied by the sandbox, and ROS 2, DDS and Zenoh were unavailable. [Host route release measurements and compiler identity](../results/champion/route-release.json) · [Source and capture digests](../results/champion/route-build.json) · [Actuation contract](ACTUATION.md) · [Native accounting](FINAL_KERNEL.md)

An independent rational Bernstein enclosure checked the native swept scorer on 45 near-tangent pair paths, including repeated stationary roots. These fixtures supplement the cell and program invariants. [Interval fixtures](../results/champion/swept-interval.json)

## Original synchronous controller and waypoint benchmark

The 1,920 primary trials include 240 proposed-controller runs. SafeAge recorded **0 collisions, 0 clearance violations, 43 full-fleet completions and 190 deadlocks**.

![Paired fleet safety and progress](../assets/outcomes.svg)

## Safety, effort and progress

Each row averages the same 20 seeds in each of 12 scene–radio combinations. Collision means any physical overlap with a peer, wall, or obstacle. Violation means swept surface separation below 0.06 m. Min pair gap is each run’s worst inter-robot surface clearance, averaged across runs. Safe-stop is the percentage of control ticks ordering full fleet backup, including time at rest. Effort integrates squared acceleration per robot in m²/s³.

| Method | Collision % | Violation % | Min pair gap (m) | Deadlock % | Safe-stop % | Effort |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| SafeAge-ROS2 | 0.00 | 0.00 | 0.76 | 79.17 | 67.94 | 2.11 |
| Vanilla-CBF+FIFO | 5.42 | 6.25 | 0.48 | 2.08 | 1.76 | 2.06 |
| Vanilla-CBF+EDF | 6.25 | 9.17 | 0.48 | 2.92 | 2.26 | 2.05 |
| Vanilla-CBF+MaxWeight-AoI | 7.08 | 9.58 | 0.48 | 2.50 | 2.21 | 2.05 |
| Static-WorstCase-CBF | 0.00 | 0.00 | 1.09 | 100.00 | 95.32 | 0.58 |
| SafeAge-NoConf | 0.00 | 0.00 | 0.39 | 32.50 | 42.63 | 4.57 |
| SafeAge-NoSched | 0.00 | 0.00 | 0.85 | 78.33 | 69.97 | 1.96 |
| Oracle-ZeroDelay | 0.00 | 0.00 | 0.36 | 30.00 | 4.47 | 1.99 |

Task time uses a 24 s cap for unfinished fleets. The observed completion mean uses successful fleets only. It is sensitive to selection. Throughput counts individual finished robots per minute. Deadlock additionally requires that every unfinished robot stay within 0.12 m of its position at the start of the final three-second window.

| Method | Capped time (s) | Robots/min | Complete % | Completed fleets | Time if complete (s) |
|---|:---:|:---:|:---:|:---:|:---:|
| SafeAge-ROS2 | 22.20 | 3.23 | 17.92 | 43 | 13.93 |
| Vanilla-CBF+FIFO | 12.52 | 19.24 | 97.92 | 235 | 12.27 |
| Vanilla-CBF+EDF | 12.55 | 19.15 | 97.08 | 233 | 12.20 |
| Vanilla-CBF+MaxWeight-AoI | 12.55 | 19.17 | 97.50 | 234 | 12.26 |
| Static-WorstCase-CBF | 24.00 | 0.00 | 0.00 | 0 | — |
| SafeAge-NoConf | 18.94 | 9.41 | 53.33 | 128 | 14.52 |
| SafeAge-NoSched | 22.02 | 3.51 | 19.58 | 47 | 13.87 |
| Oracle-ZeroDelay | 15.87 | 13.72 | 70.00 | 168 | 12.38 |

## Paired effects

Effects are SafeAge minus the named arm, averaged within seed over scenes and regimes. The 4,096-draw percentile interval resamples whole paired seeds. Percentage outcomes use percentage points. Exact two-sided sign tests drop ties. Holm corrects 84 tests within the aggregate family and separately within each cell. The sign test targets the sign balance of nonzero differences. Its null differs from a zero mean effect.

| Comparator | Outcome | Difference | Paired 95% CI | Holm p |
|---|:---:|:---:|:---:|:---:|
| Vanilla-CBF+FIFO | Violation (%) | -6.25 | [-8.33, -4.17] | 0.003052 |
| Vanilla-CBF+MaxWeight-AoI | Collision (%) | -7.08 | [-10.00, -4.58] | 0.003052 |
| SafeAge-NoConf | Throughput (robots/min) | -6.18 | [-7.65, -4.74] | 0.0001602 |
| SafeAge-NoSched | Throughput (robots/min) | -0.29 | [-0.68, +0.09] | 1 |
| Static-WorstCase-CBF | Fleet completion (%) | +17.92 | [+16.25, +19.58] | 0.0001602 |
| Oracle-ZeroDelay | Deadlock (%) | +49.17 | [+39.17, +58.75] | 0.0001602 |

Every arm, outcome, and scene–radio combination has an interval. Zero incidents across all 20 seed blocks give a zero-width empirical bootstrap interval. Assuming independent draws of the whole 12-condition seed block, the exact one-sided 95% upper limit on a block having any incident is 1 − 0.05^(1/20) = 13.91%. Reusing the same seeds makes 240 an inappropriate independent sample count for this calculation. [All estimates](../results/statistics/estimates.csv) · [All paired effects](../results/statistics/paired_effects.csv)

## Coverage and failure boundaries

The proposed arm resolved 78,582 forecasts, missed 9,938 capped gaps (12.65%), issued 15,550 overflow forecasts and observed 6,159 timeout labels. These are forecasts of time to the next delivery. A timeout corresponds to 15 ticks. An overflow forecast accepts every capped outcome. The audit checks the delayed finite-prefix miss bound per trial. [Forecast definitions](../results/experiments/metadata.json)

| Radio regime | Resolved | Miss % | Overflow forecasts % | Timeout labels % |
|---|:---:|:---:|:---:|:---:|
| light | 28560 | 11.81 | 3.54 | 0.00 |
| bursty | 22444 | 14.12 | 8.68 | 2.45 |
| outage | 10386 | 6.57 | 81.18 | 34.18 |
| shifted-multipath | 17192 | 15.79 | 24.19 | 11.98 |

![Full-fleet completion and bottleneck deadlock](../assets/failure-boundary.svg)

All interventions retain the paired bursty radio tape and begin at 3.5 s. The bottleneck grid varies opening width and imposed outage. The exploratory corridor sweep below was added after observing no fleet completions in the bottleneck grid. Its broad transition describes this controller, route, and horizon. [Bottleneck registry](../results/boundary/runs.csv) · [Corridor registry](../results/boundary/corridor/runs.csv)

| Added blackout (s) | Fleet completion % [95% CI] | Deadlock % [95% CI] |
|---|:---:|:---:|
| 0 | 95 [85, 100] | 0 [0, 0] |
| 0.4 | 95 [85, 100] | 5 [0, 15] |
| 1.2 | 90 [75, 100] | 5 [0, 15] |
| 4 | 80 [60, 95] | 0 [0, 0] |
| 8 | 25 [5, 45] | 5 [0, 15] |
| 14 | 0 [0, 0] | 100 [100, 100] |

## Native implementation

The archived build used Apple clang version 17.0.0 (clang-1700.0.13.5) on macOS-15.7.7-arm64-arm-64bit-Mach-O. The linked library has 8,384 bytes of machine-code text, 34,184 bytes on disk. Caller state includes workspace, input/output arrays and per-link calibration in the timed fixture. The compiler’s individual stack-frame sizes and section listing are archived separately. A peak process RSS or a total linked call-stack bound would include additional memory.

| Robots | Steps | Median (µs) | p99 (µs) | Max (µs) | Workspace (B) | Caller state (B) | Heap (B) |
|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 4 | 2000 | 1.542 | 1.708 | 1.750 | 832 | 3464 | 0 |
| 8 | 2000 | 3.833 | 12.166 | 87.375 | 1664 | 6616 | 0 |
| 16 | 2000 | 10.500 | 11.125 | 145.250 | 3328 | 12920 | 0 |
| 32 | 2000 | 33.666 | 35.000 | 53.167 | 6656 | 25528 | 0 |
| 64 | 2000 | 116.417 | 138.834 | 288.083 | 13312 | 50744 | 0 |

![Native step latency](../assets/historical-native-latency.svg)

Allocator interposition covered the first native step and the measured steady-state calls. The probe’s positive control recorded an actual allocation. CDR bytes matched Python struct packing for 512 frames. An independent Python control oracle matched all 43,008 output bytes in 768 exact fixtures. Independently coded scalar Python also reproduced the entire command, blend and slack bit for bit in 250 general planar fixtures using the same system hypot. Separately arranged expressions on those same 250 planar cases had maximum absolute error 8.42e-14. A direct C++ caller also matched the Python binding byte-for-byte. [Compiler, scope, heap and parity records](../results/native/validation.json)

The theorem verifier reports **39,103 checks and 0 violations**. It enumerates the finite test families described in the proof document. The continuous-domain claims rely on the analytical proofs. [Certificate counts](../results/theorems.json)

A separate run under concurrent host load measured a 64-robot median of 351.3 µs, p99 of 14.95 ms and maximum of 32.15 ms. That run also made zero heap allocations. The observed deadline misses limit any real-time claim for a shared host. [Concurrent-load run](../results/native/contended/benchmark.csv)

A separate constructive liveness experiment sent four robots through one common crossing under a serial motion token and repeating three-slot blackouts. All four parked at their goals after 8,320 control ticks. The common benchmark uses its own waypoint controller. [Fleet witness](../results/theorems.json)
