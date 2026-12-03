# SafeAge-ROS2

**English** | [简体中文](README.zh-CN.md)

[![Crossing Deadlocks](https://img.shields.io/badge/Crossings-80%2F80%20Safe%20(vs.%2032%2F80)-16a34a?style=flat-square)](#results)
[![Fleet Safety](https://img.shields.io/badge/All%20240%20Fleets-237%2F240%20Safe%20%C2%B7%200%20Deadlocks-0284c7?style=flat-square)](#results)
[![C++17 Kernel](https://img.shields.io/badge/C%2B%2B17%20Core-96.4%20%C2%B5s%20P99%20%C2%B7%200%20B%20Heap-b9770e?style=flat-square)](#results)
[![Audit](https://img.shields.io/badge/Offline%20Audit-20%2F20%20Gates%20Pass-6c3483?style=flat-square)](#reproduce)
[![License: MIT](https://img.shields.io/badge/License-MIT-475569?style=flat-square)](LICENSE)

**SafeAge-ROS2 keeps wireless multi-robot fleets collision-free and deadlock-free — even when packets drop, clocks drift (`±30 s`), or the central gateway crashes.**

[How It Works](#how-it-works) · [Results](#results) · [Reproduce](#reproduce) · [Scope & Hardware Roadmap](#scope--hardware-roadmap)

---

## Why This Matters

When warehouse or factory robots share narrow corridors and crossings over Wi-Fi, ordinary safety controllers run into three practical problems:

- **Delayed position reports force a bad trade-off.** Assuming telemetry is always fresh leads to collisions and clearance breaches, while inflating safety bubbles to worst-case size freezes the entire fleet in place (`0/240` missions finished).
- **Entering a crossing without checking the exit causes gridlock.** Even when every robot can brake safely, letting vehicles enter an intersection before their exit is clear stalls **48 out of 80** crossing runs head-to-head.
- **The gateway or radio can die mid-move.** If a command stream vanishes or clocks disagree between hosts, every moving robot still needs a guaranteed way to stop safely on its own.

---

## How It Works

SafeAge-ROS2 combines four straightforward safeguards inside a tiny, zero-allocation C++17 core:

- **"Don't block the box" reservations.** Before admitting a robot into a shared crossing, the gateway reserves both the intersection throat and a clear exit, holding that lock until fresh downstream confirmations prove the robot has left.
- **Clock-skew-safe reachability envelopes.** Four-timestamp exchanges bound how old a position report can be even when host clocks differ by `±30 s`, keeping safety margins tight instead of overly conservative.
- **Self-braking motion leases.** Every drive command carries an expiry time and a local braking profile. If packets drop or the gateway process dies (`SIGKILL`), each robot brakes to a safe stop independently.
- **Zero-allocation C++17 core.** All route checks, arbitration, and servo limits run in `10.5 KiB` of compiled code with **0 bytes** of runtime heap allocation, bit-exact with the Python reference model.

```mermaid
flowchart LR
    A["Robot Actuators<br/>(Local Servo & Brake Lease)"] -->|"1. Four-Stamp State Reports<br/>(±30 s Clock-Safe)"| B["Route Gateway<br/>(Age & Reachability Bounds)"]
    B -->|"2. Check Throat + Exit"| C["Compound Reservation Arbiter<br/>(No Blocking the Box)"]
    C -->|"3. Authorize Motion"| D["Zero-Alloc C++17 Core<br/>(10.5 KiB · 96.4 µs P99)"]
    D -->|"4. Timed Lease +<br/>Built-in Brake Tail"| A
    A -.->|"Radio Drop / Gateway SIGKILL"| E["Independent Safe Stop<br/>(4/4 Actuators Verified)"]
```

![Wireless multi-robot safety control: crossing deadlock elimination and 240-fleet performance](assets/fig_safety_and_throughput.png)

---

## Results

| Benchmark | SafeAge-ROS2 | Baseline / Ablation |
|---|---|---|
| **Shared crossings (80 runs)** | **80/80 safe** · **0** deadlocks | **32/80** safe without exit reservations (`48` deadlocks) |
| **All 240 held-out missions** | **237/240 safe (98.8%)** · **18.14 agents/min** · **0** collisions | `Vanilla-CBF+FIFO`: **183/240** · `Static-WorstCase`: **0/240** |
| **Extended evaluation (1,728 episodes)** | **1,717/1,728 safe** · **0** violation bundles · **18.21 agents/min** | Clears registered `< 5%` risk bound (`4.37%`) |
| **C++17 kernel footprint** | **96.4 µs** P99 at **64 robots** · **10.5 KiB** code · **0 B** heap | Bit-exact with Python across **52** full rollouts (`19,996` ticks) |
| **Live crash & clock resilience** | **4/4** moving actuators braked safely on live gateway `SIGKILL` | Verified over Unix datagrams & **lwIP IPv4/UDP** under `±30 s` skew |

Across all 12 map and wireless regimes, `SafeAge-ROS2` completes **20/20** missions in 11 of 12 cells (the remaining 3 episodes in heavy bottleneck outage simply reach rest cleanly right after the `24 s` cutoff). Detailed statistical tables and cross-stack comparisons are archived in [docs/RESULTS.md](docs/RESULTS.md) and [docs/THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md).

![Safe fleet completion across all 12 map and wireless regimes](assets/fig_scene_radio_matrix.png)

![Zero-allocation C++17 kernel latency and closed-loop dispatch performance](assets/fig_realtime_latency.png)

---

## Reproduce

Requires **Python 3.10+** and a **C99 / C++17** compiler.

```sh
# 1. Run the full 20-gate offline audit (C++17 build, theorem proofs, live
#    Unix/lwIP SIGKILL tests, 240-fleet + 1,728-episode replays, and SHA-256 check)
python3 scripts/audit_all.py

# 2. Verify every tracked release file against its SHA-256 digest
python3 scripts/release_manifest.py --check

# 3. Run the standalone C++17 decision/servo parity & microbenchmark gate
python3 scripts/check_final_native.py --output-dir results/final/native --iterations 2000
```

| Path | Contents |
|---|---|
| `native/` | Zero-allocation C++17 route kernel ([final_kernel.h](native/final_kernel.h), [final_kernel.cpp](native/final_kernel.cpp)) and tube-MPC core |
| `ros2_bridge/` | Route gateway, actuator lease executor, pinned lwIP IPv4/UDP carrier, and 64-robot fixture ([ros2_bridge/README.md](ros2_bridge/README.md)) |
| `experiments/` & `synthesis/` | 240-fleet replays, crossing ablations, 1,728-episode extended suite, and cross-stack benchmarks |
| `scripts/` | 20-gate auditor ([audit_all.py](scripts/audit_all.py)), theorem checker, matplotlib chart generator ([plot_readme_figures.py](scripts/plot_readme_figures.py)), and manifest verifier |
| `docs/` & `results/` | Proofs ([THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md)), reservation & actuation contracts ([RESERVATIONS.md](docs/RESERVATIONS.md), [ACTUATION.md](docs/ACTUATION.md)), CSV/JSON archives, and [SHA256SUMS](results/SHA256SUMS) |

---

## Scope & Hardware Roadmap

All simulations, formal checks (`39,103` theorem checks, `0` violations), C++17 parity runs, and live multi-process Unix/lwIP `SIGKILL` fail-stop tests are completely verified in this release. Live ROS 2 DDS/Zenoh middleware tests, physical robot wheel-braking delays, and over-the-air Wi-Fi contention measurements are straightforward deployment steps supported via `--require-host-udp --require-rmw --require-physical-release` ([docs/RELEASE_VERIFICATION.md](docs/RELEASE_VERIFICATION.md)).

---

## License & Research Stack

Released under the [MIT License](LICENSE).

Part of a 4-layer AIoT & CPS research stack: **L1** [ShiftProof-CSI](https://github.com/Sver0411/ShiftProof-CSI) · [SensorTrust](https://github.com/Sver0411/SensorTrust) | **L2** [TAIS](https://github.com/Sver0411/TAIS) · [AdaptiveSense](https://github.com/Sver0411/AdaptiveSense) | **L3** [PQ-Slipstream](https://github.com/Sver0411/PQ-Slipstream) · [IoT-MPQUIC-Scheduler](https://github.com/Sver0411/IoT-MPQUIC-Scheduler) · [NetAdapt-IoT](https://github.com/Sver0411/NetAdapt-IoT) · [sqrtw-aoi-csit-artifacts](https://github.com/Sver0411/sqrtw-aoi-csit-artifacts) | **L4** **SafeAge-ROS2** · [AgriTinyVision](https://github.com/Sver0411/AgriTinyVision) · [EdgeFaultLab](https://github.com/Sver0411/EdgeFaultLab)
