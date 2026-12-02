# SafeAge-ROS2

**English** | [简体中文](README.zh-CN.md)

[![Crossing Deadlocks](https://img.shields.io/badge/Crossings-80%2F80%20Safe%20(vs.%2032%2F80)-16a34a?style=flat-square)](#headline-results-at-a-glance)
[![Fleet Safety](https://img.shields.io/badge/All%20240%20Fleets-237%2F240%20Safe%20%C2%B7%200%20Deadlocks-0284c7?style=flat-square)](#headline-results-at-a-glance)
[![C++17 Kernel](https://img.shields.io/badge/C%2B%2B17%20Core-96.4%20%C2%B5s%20P99%20%C2%B7%200%20B%20Heap-b9770e?style=flat-square)](#native-c17-real-carrier-and-formal-verification)
[![Audit](https://img.shields.io/badge/Audit-20%2F20%20Gates%20%C2%B7%20SHA--256%20Verified-6c3483?style=flat-square)](#quick-start-and-reproduction)
[![License: MIT](https://img.shields.io/badge/License-MIT-475569?style=flat-square)](LICENSE)

> **Age- and Delay-Aware Multi-Robot Safety Control with Compound Route Reservations, Causal Clock Inversion, and Independent Actuator Braking for Wireless ROS 2 Fleets**  
> Combines a formal paid-information minimax theory, compound conflict-throat + downstream-exit reservations, four-stamp `±30 s` causal clock-offset inversion, and a zero-allocation `10.5 KiB` C++17 route kernel verified over Unix datagrams, pinned embedded **lwIP IPv4/UDP**, and live gateway `SIGKILL` fail-stop tests.

[Headline Results](#headline-results-at-a-glance) · [Architecture](#system-architecture) · [Visual Highlights](#visual-highlights) · [Extended Benchmark](#extended-evaluation-and-cross-stack-benchmark) · [Native & Real-Carrier Evidence](#native-c17-real-carrier-and-formal-verification) · [Reproduce](#quick-start-and-reproduction) · [Repository Layout](#repository-layout)

---

## Headline Results at a Glance

Evaluated across **240 held-out 4-robot missions** (`3 scenes × 4 radio regimes × 20 paired seeds`), a **1,728-episode extended evaluation** (`144` independent bundles scored through reference rest), and a **6,912-run prospective cross-stack benchmark** (`20/20` automated audit gates passing):

| Capability / Benchmark | **SafeAge-ROS2 (Full / Route)** | vs. Ablations & Strongest Comparators |
|---|---|---|
| **Matched Crossing Deadlock Elimination** | **80/80** safe completions · **0** terminal stalls · **0** clearance breaches | Disabling *only* compound reservations drops safe crossings to **32/80** with **48 terminal stalls** |
| **All 240 Held-Out Fleets (`3 × 4 × 20`)** | **237/240** safe (**98.8%**) · **0** violations · **0** deadlocks · **18.14 agents/min** | Beats `SafeAge-NoReservation` (**191/240**, `+19.2 pp`, Holm `p = 0.00493`), `Vanilla-CBF+FIFO` (**183/240**, `+22.5 pp`, `p = 0.00016`), and `Static-WorstCase-CBF` (**0/240**, 240 deadlocks); locked `Dev-SceneSwitch` reaches **18.43 agents/min** and `SafeAge-FIFO` reaches **240/240** |
| **Extended Evaluation (`144` Bundles / `1,728` Episodes)** | **1,717/1,728** safe · **0** violation bundles · **18.206 agents/min** | Simultaneous population risk upper bound **4.37%** (clears registered `5%` threshold) vs. `SafeAge-NoReservation` (**1,389/1,728**, `15.379 agents/min`) and `Shared-Plant DRO Comparator` (**1,441/1,728**, `12.127 agents/min`) |
| **Prospective Cross-Stack Benchmark (`144` Paired Bundles)** | **18.201** (telemetry) / **18.349** (ideal-local) **agents/min** | Higher mean throughput than `DRO-Stack` (**16.572** / **17.026 agents/min**), while `DRO-Stack` scores **1,727/1,728** vs. **1,722/1,728** safe fleets (simultaneous intervals leave joint dominance unresolved) |
| **Zero-Allocation C++17 Route Kernel** | **96.42 µs** P99 at **64 robots** under load · **10,512 B** code text · **0 B** heap | **19,996/19,996** control ticks & **3,120/3,120** outcome fields bit-exact between Python and C++ across **52** complete rollouts |
| **Live Carrier Fail-Stop & Clock Skew** | **4/4** moving actuators independently braked to rest on live gateway `SIGKILL` | Exercised over Unix datagrams and pinned **lwIP IPv4/UDP** with occupied restart, stale replay, and **±30 s** clock-offset invariance |

---

## Why Wireless Multi-Robot Safety Breaks

Wireless fleet controllers in warehouses, factories, and narrow corridors face three coupled failure modes whenever links drop packets or delay telemetry:

1. **Stale-state CBFs violate clearance or deadlock globally:** Naive Control Barrier Functions (`Vanilla-CBF+FIFO/EDF/MaxWeight-AoI`) assume fresh telemetry and suffer **5.4%–7.1% collisions** and **6.3%–9.6% clearance violations** on synchronous waypoint plants; conversely, `Static-WorstCase-CBF` inflates safety tubes uniformly and deadlocks **100% of fleets (0/240)**.
2. **Throat-only admission gridlocks crossings:** Admitting robots into a shared conflict zone without reserving a clear downstream exit lets opposing streams wedge head-to-head—causing **48 terminal stalls in 80 matched crossings** even when every local brake certificate is intact.
3. **Partial delivery & clock skew invalidate synchronous fleet assumptions:** Under real datagram loss and unsynchronized clocks, an actuator may retain an older lease while the gateway moves on, or lose the gateway entirely—requiring every admitted command to carry its own self-contained braking suffix and causal age bounds.

---

## System Architecture

```mermaid
flowchart LR
    A["Robot Actuators<br/>(Mode-1 Lease Executor & Local Servo)"] -->|"Four-Stamp State Reports<br/>(±30 s Causal Clock Inversion)"| B["Route Gateway<br/>(Age & Reachability Enclosure)"]
    B --> C["Compound Reservation Arbiter<br/>(Conflict Throat + Downstream Exit)"]
    C --> D["C++17 Zero-Alloc Kernel<br/>(10.5 KiB Text · Packed Conflict Map)"]
    D -->|"Source-Anchored Lease +<br/>Immutable Brake Suffix"| A
    B -.->|"Selective Retry &<br/>Capped Gap Forecast"| C
    A -.->|"Watchdog / Gateway SIGKILL"| E["Independent Trapezoidal Brake<br/>(Guaranteed Safe Rest)"]
```

SafeAge-ROS2 couples four formally verified building blocks:

1. **Compound Conflict-Throat + Downstream-Exit Reservations:** The gateway reserves both a contested intersection throat and a verified clear downstream exit, retaining every potentially installed endpoint until **two fresh downstream confirmations** causally retire it ([Reservation proof](docs/RESERVATIONS.md)).
2. **Causal Four-Stamp `±30 s` Clock Inversion & Directional Age Tubes:** Outward-rounded four-stamp handshakes eliminate synchronized-clock assumptions; realized-age directional reachable sets tighten safety tubes along the active velocity/acceleration cone rather than isotropic worst-case balls ([Proofs & Theorems](docs/THEORY_AND_PROOFS.md)).
3. **Independent Source-Anchored Leases with Immutable Brake Suffixes:** Every positive drive command accepted by an actuator includes an absolute cutoff and a complete local trapezoidal braking tail, ensuring every moving robot stops safely even on dropped packets, stale replays, or sudden gateway crash (`SIGKILL`) ([Actuation contract](docs/ACTUATION.md)).
4. **Paid-Information Minimax Bounds & Zero-Allocation C++17 Kernel:** Quantifies the sharp information-cost tradeoff ($R + L/(2r_\tau) \ge 1 - k/N$) under scarce refresh budgets and executes grant arbitration, directional reach, route admission, and scalar braking inside a stateless `10,512 B` C++17 library with **0 heap allocations** ([Native kernel details](docs/FINAL_KERNEL.md)).

---

## Visual Highlights

### 1. Compound Reservations Drive the Crossing Safety Breakthrough

<p align="center">
  <img src="assets/final-effects.svg" alt="Direct crossing reservation ablation and pooled paired service effects" width="100%"/>
</p>

- **Top (Direct Crossing Ablation):** Across 80 matched crossing missions (`4 radio regimes × 20 seeds`), enabling compound reservations lifts safe fleet completion from **32/80 to 80/80**, eliminating all **48 terminal displacement-based stalls** with zero swept-clearance violations.
- **Bottom (Pooled Service Contrasts):** Across all 240 held-out fleets, `SafeAge-Full` improves safe completion by **+19.2 pp** (`[13.3, 24.6]`, Holm `p = 0.00493`) over `SafeAge-NoReservation` and by **+18.3 to +22.5 pp** over `Vanilla-CBF` baselines (`p <= 0.00061`), while candidly reporting that `Dev-SceneSwitch` (`18.43` vs. `18.14 agents/min`) and `SafeAge-FIFO` (`240/240`) remain strong peers once compound reservations are present.

---

### 2. Held-Out Fleet Completion and Throughput Across 12 Scene–Radio Regimes

<p align="center">
  <img src="assets/final-routes.svg" alt="Held-out four-robot mission completion and throughput across scenes and radio regimes" width="100%"/>
</p>

- Every policy is evaluated on the exact same 20 held-out seed bundles (`101–120`) across **crossing**, **corridor**, and **bottleneck** maps under **light**, **bursty**, **outage**, and **shifted-multipath** wireless tapes (`336 B/tick` transaction contract).
- `SafeAge-Full` achieves **20/20** safe completions in **11 of 12 cells** (the only 3 incomplete episodes occur in `bottleneck/outage`, where robots are still moving toward their goals at the `24 s` cap and reach rest cleanly within `24.20–24.68 s`; see [cutoff-rest.svg](assets/cutoff-rest.svg)).

---

### 3. Compound Occupancy Mechanics and Paid-Information Frontier

<p align="center">
  <img src="assets/route-occupancy.svg" alt="Compound occupancy and independent braking schematic" width="96%"/>
</p>

<p align="center">
  <img src="assets/theory-frontier.svg" alt="Directional age support and paid-information minimax frontier" width="100%"/>
</p>

- **Compound Occupancy:** Parked bodies and unretired downstream exits remain locked against conflicting entrants so no third vehicle can block the exit of an already admitted crossing stream.
- **Analytical Certificates:** Verified by **39,103** theorem checks (`0` violations), **8,000** seeded primitive checks, **45** rational Bernstein interval enclosures for near-tangent swept pairs, and an **864-row** paid-information minimax evaluation.

---

### 4. Commissioned 64-Robot Native Host Callback Latency

<p align="center">
  <img src="assets/native-latency.svg" alt="Commissioned 64-robot route callback latency under idle and loaded host profiles" width="96%"/>
</p>

- On the commissioned 64-robot radial conflict fixture (`160` offered slots per profile, full poll → codec → actuator reply → gateway ledger → commit chain), callback P99 is **5.113 ms** (idle) and **13.070 ms** (8-worker competing load), with **0/160** misses against the `40 ms` period and **0** allocator calls on the measured thread.
- Isolating the C++17 decision + servo kernel alone yields **2.08 µs** P99 (4 robots, ambient) and **96.42 µs** P99 (64 robots, competing load) with **0** misses against a `1 ms` budget.

---

## Extended Evaluation and Cross-Stack Benchmark

### 1. Extended Evaluation Through Reference Rest (`144` Bundles · `1,728` Episodes per Arm)

Scoring continues through first joint reference rest after the `24 s` radio cutoff so stored leases cannot hide post-cutoff clearance failures ([Full tables](docs/RESULTS.md#extended-evaluation-through-reference-rest)):

| Controller Arm | Scored Safe Fleets | Mean Throughput (agents/min) | Violation Bundles | Simultaneous Risk Upper Bound |
|---|---:|---:|---:|---:|
| **`Reservation-SafeAge`** | **1,717 / 1,728** | **18.206** | **0** | **4.37%** (`< 5%`) |
| `Scene-Switch-Original` | 1,723 / 1,728 | 18.353 | 0 | 4.37% |
| `Scene-Switch-Retuned` | 1,724 / 1,728 | 18.330 | 0 | 4.37% |
| `SafeAge-Full` | 1,723 / 1,728 | 18.093 | 0 | 4.37% |
| `Reservation-SafeAge-FIFO` | 1,718 / 1,728 | 18.063 | 0 | 4.37% |
| `SafeAge-NoReservation` | 1,389 / 1,728 | 15.379 | 0 | 4.37% |
| `Shared-Plant DRO Comparator` | 1,441 / 1,728 | 12.127 | 0 | 4.37% |

### 2. Prospective Cross-Stack Benchmark (`Reservation-SafeAge` vs. `DRO-Stack`, `144` Paired Bundles)

Both stacks share identical maps, seed bundles (`12001–12144`), surface reserve (`0.06 m`), and common `1,120 B / 40 ms` application-byte ceiling while retaining their native planner, occupancy, and brake designs ([Benchmark protocol](docs/RELEASE_VERIFICATION.md#prospective-cross-stack-benchmark-design)):

| Sensing Stratum | `Reservation-SafeAge`<br>Safe Fleets · Throughput | `DRO-Stack`<br>Safe Fleets · Throughput | Paired Δ Throughput<br>`[Simultaneous Interval]` | Simultaneous Risk Upper |
|---|---:|---:|---:|---:|
| **Telemetry-Only** | **1,722/1,728** · **18.201** agents/min | 1,727/1,728 · 16.572 agents/min | **+1.629** `[-9.41, +12.67]` | 3.73% / 3.73% |
| **Ideal-Local** | **1,726/1,728** · **18.349** agents/min | 1,728/1,728 · 17.026 agents/min | **+1.324** `[-9.71, +12.36]` | 3.73% / 3.73% |

*Scientific honesty note:* `Reservation-SafeAge` delivers higher empirical throughput in both sensing strata and clears the registered `5%` synthetic-bundle risk bound (`3.73%`), while `DRO-Stack` achieves slightly more safe completions (`+5` / `+2` fleets) and the distribution-free simultaneous Hoeffding intervals leave strict joint superiority unresolved.

---

## Native C++17, Real-Carrier and Formal Verification

| Verification Layer | Audited Scope & Measured Result | Artifact |
|---|---|---|
| **C++17 Decision & Servo Kernel** | `10,512 B` linked text (`2,128 B` route kernel + `8,384 B` core), max `32 B` static frame, **0 B** runtime heap across `8,004` timed calls; **96.42 µs** P99 at `64` robots under competing load | [docs/FINAL_KERNEL.md](docs/FINAL_KERNEL.md) |
| **Python ↔ C++ Bit-Exact Parity** | Exact match across **52** complete rollouts, **19,996** control ticks, and **3,120** outcome fields (plus **43,008** core control output bytes and **512** CDR frames) | [results/final/native/parity.json](results/final/native/parity.json) |
| **Live Carrier & Fail-Stop (`SIGKILL`)** | 4 mode-one actuators over **Unix datagrams** & pinned **lwIP IPv4/UDP** (`local/lwip × idle/loaded`): `0/79` installs `> 1 ms`, `0` modeled late brakes, min clearance `0.730–0.761 m`; **4/4** moving actuators independently braked to rest on live gateway `SIGKILL` | [docs/ACTUATION.md](docs/ACTUATION.md) |
| **Formal & Interval Checks** | **39,103** theorem checks (`0` violations), **8,000** seeded primitive checks, **45** rational Bernstein swept-distance enclosures, **236** SHA-256 release digests | [docs/THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md) |

---

## Quick Start and Reproduction

Requires **Python 3.10+**, **C99 / C++17 compilers**, and **ReportLab 4.4.9** (only needed for byte-for-byte SVG regeneration; set `FIGURE_PYTHON` if installed in a separate virtualenv).

```sh
# 1. Run the full 20-gate end-to-end audit (native rebuild, theorem checks,
#    Unix/lwIP carrier & SIGKILL tests, 240-fleet + 1,728-episode + cross-stack
#    replays, table/SVG verification, and SHA-256 manifest check)
python3 scripts/audit_all.py

# 2. Verify every tracked release file against its SHA-256 digest
python3 scripts/release_manifest.py --check

# 3. Run the standalone C++17 decision/servo parity & microbenchmark gate
python3 scripts/check_final_native.py --output-dir results/final/native --iterations 2000
```

Strict target-deployment flags: `--require-host-udp --require-rmw` enforce live kernel IPv4 and ROS 2 DDS/Zenoh middleware checks; `--require-physical-release` requires independently measured target-platform motor braking timing.

---

## Repository Layout

| Path | Description |
|---|---|
| `native/` | Zero-allocation C++17 route decision kernel ([final_kernel.h](native/final_kernel.h), [final_kernel.cpp](native/final_kernel.cpp)) and core tube-MPC ABI |
| `ros2_bridge/` | Mode-one route gateway, actuator lease executor, pinned lwIP IPv4/UDP carrier, and 64-robot dense fixture ([ros2_bridge/README.md](ros2_bridge/README.md)) |
| `experiments/` | Primary 240-fleet route simulations, direct ablations, synchronous waypoint baseline, and failure-boundary sweeps |
| `synthesis/` | Preregistered extended evaluation, prospective cross-stack benchmark (`DRO-Stack`), and fixed-planner factorial designs |
| `scripts/` | Full 20-gate auditor ([audit_all.py](scripts/audit_all.py)), theorem verifier, figure/table generators, and [release_manifest.py](scripts/release_manifest.py) |
| `docs/` | Complete technical record: [RESULTS.md](docs/RESULTS.md), [THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md), [RESERVATIONS.md](docs/RESERVATIONS.md), [ACTUATION.md](docs/ACTUATION.md), [FINAL_KERNEL.md](docs/FINAL_KERNEL.md), [RELEASE_VERIFICATION.md](docs/RELEASE_VERIFICATION.md), and [PAPER_BLUEPRINT.md](docs/PAPER_BLUEPRINT.md) |
| `assets/` | Accessible vector SVG figures embedded above |
| `results/` | Audited CSV/JSON archives, native timing logs, and [SHA256SUMS](results/SHA256SUMS) |

---

## Scope and Honest Limitations

- **Open target-hardware items:** On the archival host, kernel IPv4 bind returned `EPERM` inside the restricted environment (covered instead via pinned userspace **lwIP IPv4/UDP**), and live ROS 2 DDS/Zenoh middleware, physical motor stopping latency, and real RF airtime/MAC contention remain to be measured on physical robots.
- **Host timer jitter:** While precommitted reference braking profiles met every modeled deadline (`0` late modeled brakes), passive OS timer wakes under 8-worker host load exceeded `2 ms` (`5.04–10.89 ms` max), limiting hard real-time claims on a shared non-RT OS.
- **Statistical boundaries:** Simultaneous distribution-free Hoeffding bounds in the extended and cross-stack benchmarks leave strict joint throughput-and-completion dominance over `Dev-SceneSwitch` and `DRO-Stack` unresolved; full details and failure boundaries are documented in [docs/RELEASE_VERIFICATION.md](docs/RELEASE_VERIFICATION.md).

---

## License and Research Stack

Released under the [MIT License](LICENSE). Provenance for the pinned reference plant and comparator components is documented in [synthesis/track_d/upstream/provenance.json](synthesis/track_d/upstream/provenance.json).

`SafeAge-ROS2` belongs to **L4 · Resilience & CPS Control** of a reproducible 4-layer AIoT & CPS systems research stack:

- **L1 · Reliable Sensing & Wireless Physics:** [ShiftProof-CSI](https://github.com/Sver0411/ShiftProof-CSI) · [SensorTrust](https://github.com/Sver0411/SensorTrust)
- **L2 · Adaptive Observation:** [AdaptiveSense](https://github.com/Sver0411/AdaptiveSense) · [TAIS](https://github.com/Sver0411/TAIS)
- **L3 · Freshness & Lossy Links:** [sqrtw-aoi-csit-artifacts](https://github.com/Sver0411/sqrtw-aoi-csit-artifacts) · [IoT-MPQUIC-Scheduler](https://github.com/Sver0411/IoT-MPQUIC-Scheduler) · [NetAdapt-IoT](https://github.com/Sver0411/NetAdapt-IoT) · [EventGuard-LoRa](https://github.com/Sver0411/EventGuard-LoRa)
- **L4 · Resilience & CPS Control:** [SafeAge-ROS2](https://github.com/Sver0411/SafeAge-ROS2) · [EdgeFaultLab](https://github.com/Sver0411/EdgeFaultLab) · [TinyEdgeBench](https://github.com/Sver0411/TinyEdgeBench) · [AgriTinyVision](https://github.com/Sver0411/AgriTinyVision) · [AgriTwin-CPS](https://github.com/Sver0411/AgriTwin-CPS) · [Smart-Agriculture-Edge-AI](https://github.com/Sver0411/Smart-Agriculture-Edge-AI)
