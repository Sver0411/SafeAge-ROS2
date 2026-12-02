# SafeAge-ROS2 · Paper blueprint

**Working title.** *Compound reservations and independent route braking for robot fleets under partial delivery*

The paper centers on compound reservations and their matched crossing experiment. Disabling only the compound reservation caused 48 terminal displacement-based stalls and cost 48 scored safe fleets in 80 crossings. The complete controller scored 237/240 safe fleets and 18.143 agents/min. The development-trained scene switch reached 18.429 agents/min, and direct FIFO completed 240/240. The prospective cross-stack benchmark evaluates the Reservation-SafeAge and DRO-Stack reference implementations on paired maps and link opportunities.

The theoretical contribution is the asynchronous occupancy product. Couple each vehicle's possible hold-and-brake suffixes with compound throat and downstream reservations. Clear ownership after two qualified observations while keeping parked bodies in the map. Position the held-brake construction with predictive safety filters. Frame paid observations as a service allocation problem. The indistinguishable-world theorem asks what geometry-aware information can recover within a charged deadline. The fleet experiment measures motion and completion on an explicit simulator and transport contract.

[Route proof](RESERVATIONS.md) · [Predictive safety filter](https://arxiv.org/abs/1812.05506) · [Recorded results](RESULTS.md)

## Original directional-filter argument

1. **Start with an indistinguishable pair.** Two obstacle histories produce the same last packet and end at rest on opposite sides of a nominal stopping boundary. A controller that misses the critical refresh must choose how much free distance to forgo. Identify the information available to the allocator *before* it grants the slot. Figure 1 puts a number on the cost of ignoring geometric slack. [Directional margin and minimax frontier](../assets/theory-frontier.svg)
2. **Derive the unit of uncertainty that enters a constraint.** Write the support in a fixed separating direction for a timestamp interval, integrate the projected velocity deficit, and keep the two endpoint branches through the scalar command-blend calculation. With a Euclidean speed cap the projected relaxation is exact on its collinear subfamily. Identify where certification loses tightness through separating normals, the Bézier hull, or extra forecast guard. [Theorem 1](THEORY_AND_PROOFS.md)
3. **Carry the certificate across a lost update.** Draw the held command, its terminal braking segment and the prior certified suffix. A fixed synchronous backup and local velocity feedback make a safe action available even after a new state estimate fails the acceptance test. Give the protected initial set and the holding-bay and route-clearance conditions that permit a finite four-robot crossing under a serial motion token. A narrow two-way passage supplies the counterexample to unconditional liveness. [Theorem 1 and the liveness corollary](THEORY_AND_PROOFS.md)
4. **Prove the information-class separation.** With one hidden critical stream among equally old candidates, a capacity of $k$ grants out of $N$ creates the sharp worst-world frontier $R+L/(2r_\tau)\ge1-k/N$. A uniformly randomized grant set achieves the comparator frontier. A geometry-aware grant and the specified service decision attain the origin when a post-fade update succeeds. Distinguish the lost-distance result from a jobs-per-second conclusion, which needs a recovery service model. At fixed speed the large-age distance term becomes linear. [Theorem 2](THEORY_AND_PROOFS.md)
5. **Separate the two roles of feedback.** The learned threshold predicts a capped inter-delivery gap and widens the physical guard. A deterministic error-count bound still applies to delayed, dependent feedback. A finite-sample rank probability additionally needs exchangeability after selection. The reciprocal-slack rule maximizes an additive one-slot gain under the specified success marginals. ACK estimation and action-dependent interference limit the claim in deployment. [Theorem 3](THEORY_AND_PROOFS.md)
6. **Test the hypothesis on actual closed-loop decisions.** Every arm sees the same potential fade/clock outcomes for its seed. Recompute the native control at each tick, then score simultaneous swept separation. Report violations alongside capped completion time, throughput, deadlocks, control effort and full-backup use. A zero-violation controller can lose badly on completion. [Numerical results](RESULTS.md) · [All paired effects](../results/statistics/paired_effects.csv)

## Original benchmark and falsification criteria

| Question | Comparison and unit | Evidence that narrows the conclusion |
|---|---|---|
| Does age inflation protect a swept geometric constraint? | Four disks on the same routes and seeds. Compare all three vanilla HOCBF schedulers and the robust controls. | A protected-distance breach in any run initialized with a valid backup requires an investigation of dynamics, clocks, simultaneous switching, and the certificate. |
| How much does the conservative guard cost? | Full method vs NoConf and the fixed design guard. Report full-fleet completion and censored time together. | An ablation that completes more fleets at the same measured collision count is evidence against an empirical dominance claim. |
| Does criticality translate into throughput? | Full method vs FIFO scheduling with the same filter and calibration. | One-slot envelope gain can improve while route progress falls. Report both paired signs and effect sizes. |
| Where does progress disappear? | Three bottleneck openings, imposed blackouts, and a separate corridor-duration sweep. | A sweep that already fails at zero added outage identifies a geometric or policy limitation. The corridor extension is exploratory. |
| How much compute is available at 64 robots? | One native scheduler/filter step with a fixed-size telemetry message, online calibration, all pairs and four obstacles. | Tail latency above 1 ms under host load limits deployment claims. Timing the RMW executor and certifying WCET require additional measurements. |

The raw registry keeps each seed as a block across arms and scenarios. The mean-difference interval targets an average effect. The exact paired sign test asks whether positive and negative differences are equiprobable after removing ties. Holm adjustment covers all metric-by-comparator tests within the stated family. Report a paired interval with its units and its sign-test p-value, even where the two answer different questions. A degenerate bootstrap interval for zero observed collisions is compatible with positive population risk. [Statistical methods and results](RESULTS.md)

## Positioning in the literature

- CBF-QP work connects admissible inputs with forward invariance. Predictive safety filters make backup feasibility an explicit part of a receding-horizon argument. SafeAge-ROS2 specializes these ideas to a sampled double integrator under stale observations and derives directional support and an executable terminal trajectory. [Ames et al.](https://arxiv.org/abs/1609.06408) · [Wabersich and Zeilinger](https://arxiv.org/abs/1812.05506)
- Age of information measures elapsed time since the generation of the newest update available to the receiver. The lower-bound experiment asks which information is lost when two streams with the same age face different geometric consequences. [Yates et al.](https://arxiv.org/abs/2007.08564)
- Adaptive conformal inference controls error frequency under shift. Nonexchangeable conformal prediction makes the effect of distribution and algorithm asymmetry explicit. Carry the prediction's frozen threshold through the reveal event, and name the capped label whenever reporting coverage. [Gibbs and Candès](https://proceedings.neurips.cc/paper/2021/hash/0d441de75945e5acbc865406fc9a2559-Abstract.html) · [Barber et al.](https://arxiv.org/abs/2202.13415)

## Venue-specific presentation

| Venue | Lead evidence and acceptance experiment |
|---|---|
| ICCPS | Present the asynchronous occupancy invariant and the 80 matched crossings. Include the switch throughput gap and direct FIFO completion result. Show one preserved brake inside a retained exit with a conflicting claimant waiting. |
| RTSS | Present a target-specific bounded command-to-motor chain. Partition release, callback, actuator transfer and motor response under IRQ, cache and memory pressure. Compare the maximum with the conservative analytical allowance. The current systems figure supplies host-stage evidence. |
| IEEE T-RO | Present mobile-robot passing and stop/hold measurements with independent pose and motor ground truth under measured RF and geometry shifts. Use the worst observed tracking reserve and blocked-exit counterexample to define the experimental scope. |

The two-minute host demonstration opens on a moving owner and a peer that brakes independently after a one-way drop. Freeze the overlay to show that the exit stays occupied after lease expiry. Restore the link and highlight the two distinct downstream reports before release. Close on the 80 matched crossings, the switch/FIFO results, and the observed host timing misses. Use the cutoff and native figures to distinguish simulated scoring, host reference motion and hardware evidence.

[Route diagram](../assets/route-occupancy.svg) · [Paired effects](../assets/final-effects.svg) · [Cutoff replay](../assets/cutoff-rest.svg) · [Host timings](../assets/native-latency.svg)

## Future Physical & Systems Validation Roadmap

| Validation area | Proposed experiment |
|---|---|
| End-to-end stop timing | Overlay independent body-pose measurements and certified stopping intervals in the ROS route demonstration. Synchronize pose, packet and motor timestamps across a link cut. |
| Asynchronous inner-loop control | Test whether a passivity-based distributed inner loop preserves the backup invariant when neighboring commands reach their actuators at different times. |
| Occlusion and occupied restart | Run a field-occlusion stop/restart scenario and overlay unresolved occupancy with the measured stopping margin under localization and radio disturbance. |
| Stochastic release service | Use the indistinguishable observation game and a tractable occupancy-state planner to derive a release-service bound under a specified observation process. |
| Mobile RF service and airtime | Log payload airtime, acknowledgments and channel state on a moving platform. Compare randomized fresh polls with charged repairs where their conditional delivery probabilities have overlapping support. |
