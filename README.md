# SafeAge-ROS2 · Compound reservations and independent route braking

**Compound reservations prevented 48 terminal displacement-based stalls in 80 matched simulated crossings.** With reservations, 80 of 80 fleets met the safe-completion criterion. Disabling only the reservation lowered that count to 32. Across all 240 fleets, the full route controller completed 237 safely, compared with 191 with reservations disabled. Full scored **18.143 agents/min**, the locked scene switch **18.429**, and direct FIFO grants completed **240/240**. [Recorded results](docs/RESULTS.md)

A scored safe fleet reaches within 0.15 m of every goal at no more than 0.22 m/s by 24 s and preserves 0.06 m of swept nominal clearance. A terminal displacement-based stall requires every unfinished robot to travel less than 0.12 m in the final three seconds. The extended evaluation carries the clearance score through reference rest with all post-cutoff radio disabled.

**Release status.** Four mode-one host actuators exercised occupied restart and mixed motion/braking over Unix datagrams and pinned lwIP. All four moved and stopped in the separate gateway SIGKILL run. Loaded host timer wakes exceeded 2 ms, while the precommitted reference profiles met their modeled brake deadlines. Physical motor timing, host-kernel IPv4, DDS and Zenoh are still open on this host. [Host release evidence](results/champion/route-release.json) · [Actuation contract](docs/ACTUATION.md)

![Direct reservation contrast and paired service effects](assets/final-effects.svg)

## Controller and evidence

Each vehicle follows a commissioned polyline. The gateway reserves a contested throat together with its downstream exit and retains each potentially installed endpoint until causal observations can retire it. The actuator accepts a source-anchored lease only with a complete local brake suffix. Two fresh downstream confirmations release the reservation. Parked bodies and unresolved occupancy continue to block conflicting admission requests. [Reservation proof](docs/RESERVATIONS.md) · [Mode-one gateway and actuator](ros2_bridge/README.md)

The preregistered extended evaluation covers 144 synthetic seed bundles and includes scene-switch, FIFO, retry and forecast controls. Reservation-SafeAge cleared the registered 5% synthetic-bundle risk threshold. The original scene switch achieved higher throughput, and the retuned switch completed more fleets. The prospective cross-stack benchmark paired Reservation-SafeAge and the DRO-Stack comparator on the same maps and link opportunities. Each used its own reference planner, occupancy logic and brake under a common application-byte ceiling. Reservation-SafeAge averaged higher throughput in both sensing strata, and DRO-Stack scored more safe completions. The preregistered simultaneous bounds leave superiority and noninferiority unresolved. [Extended evaluation](docs/RESULTS.md#extended-evaluation-through-reference-rest) · [Benchmark registration](synthesis/stack_challenge.json) · [Benchmark results](docs/RESULTS.md#prospective-cross-stack-benchmark)

The native release archive has four carrier/load route captures and a 64-actuator radial conflict fixture. The proof and results documents also cover the original synchronous filter, waypoint benchmark and information-class lower bound. [Native scope and measurements](docs/FINAL_KERNEL.md) · [Proofs and assumptions](docs/THEORY_AND_PROOFS.md) · [Release verification](docs/RELEASE_VERIFICATION.md) · [Paper blueprint](docs/PAPER_BLUEPRINT.md)

## Reproduction

Use Python 3.10+, C99 and C++17 compilers, and ReportLab 4.4.9 for byte-for-byte SVG reproduction. The audit writes fresh measurements and its gate record to `build/audit.json`. It replays both original experiment generations, the extended evaluation, the prospective cross-stack benchmark, the finite proofs and the commissioned local carrier tests. It also regenerates the paper tables and figures and verifies the release inventory.

```sh
python3 scripts/audit_all.py
python3 scripts/release_manifest.py --check
```

Set `FIGURE_PYTHON` if ReportLab is installed in a separate environment. The strict carrier options `--require-host-udp --require-rmw` require the target carrier and modeled timing checks. `--require-physical-release` requires independently measured target-platform motor timing. [Release inventory](results/SHA256SUMS) · [Historical v2 audit](results/audit.json)

The original MIT-licensed reference supplied the plant, geometry, radio tape, vanilla QP and legacy ABI. The controller incorporates a four-stamp lease design and uses the pinned comparator’s revised service and reservation components in the shared-plant ablation. [Comparator source provenance](synthesis/track_d/upstream/provenance.json) · [License](LICENSE)
