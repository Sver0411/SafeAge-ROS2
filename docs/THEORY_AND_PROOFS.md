# SafeAge-ROS2 – Tube-MPC certificates and limits

A stale packet can certify a new command while its directional uncertainty fits inside the available clearance. If that test fails, the fleet can continue a previously certified brake. Theorem 1 gives the reachable-set support, the terminal set, and the execution assumptions for that guarantee. Theorem 2 quantifies the price of allocating a scarce update without observing which stream limits motion. Theorem 3 gives separate finite-sample statements for gap forecasts and for one-slot scheduling.

## Held-out evaluation and scope of the guarantees

The original directional certificate below proves safety for a synchronous fleet blend followed by a specified joint brake. An independent actuator can retain an older decision. The final experiment therefore admits a new on-route movement only inside a certified interval that contains every still-possible endpoint and stopping suffix. The full protocol also needs a fresh observation to clear a conflict region and its downstream exit. Forecasts influence service and route progress. Only received information, conservative age inversion and actuator limits can narrow the hard position and stopping bounds. [Route membership and finite wait](RESERVATIONS.md) · [Clock inversion and partial delivery](ACTUATION.md)

### What the held-out hull measures

For each comparator let \(x_m\) be the probability of any protected-clearance violation in a uniformly sampled scene–radio cell and \(y_m\) its mean achieved throughput. A lottery at mission dispatch has coordinates \((\sum_m w_m x_m,\sum_m w_m y_m)\). Maximizing throughput under a single risk bound is a finite linear program on the simplex. At a vertex either one weight is positive or the risk constraint is active and at most two weights are positive. Test every individually feasible arm and every pair strictly straddling the budget. The same argument applies at zero risk and to repeated abscissae. Empty feasible sets have an undefined frontier. The development-trained, scene-conditioned comparator is a single policy in this calculation. [Executable frontier](../scripts/final_frontier.py)

For finite-sample inference take the whole twelve-cell seed bundle as one independent draw and allow arbitrary dependence inside it. The protected-event indicator of any event in a bundle dominates its mean episode risk. Inverting the binomial tail for that indicator gives a conservative upper bound on mean episode risk. The simulator has a uniform throughput cap of 40 agents/min. An incomplete mission has at most three arrivals in 24 s. A completed mission must traverse a straight-line displacement of more than 6 m even after initial jitter and goal tolerance, with speed bounded by 0.86 m/s, giving at most 34.4 agents/min. The larger bound is used in inference.

For \(M\) competitors allocate \(a=0.05/(2M+2)\) to each of the two endpoints for SafeAge-Full and each comparator. One-sided Hoeffding bounds for independent variables in \([0,b]\) have radius \(b\sqrt{\log(1/a)/(2n)}\). Give SafeAge-Full its binomial risk upper bound and a throughput lower bound. Give each comparator a risk lower and throughput upper bound. With probability at least 0.95 all these bounds hold simultaneously. Any genuinely feasible mixture remains feasible in the optimistic comparator program and its true throughput cannot exceed that program's optimum. A claim of strict population dominance requires both the SafeAge-Full risk bound to meet the budget and its throughput lower bound to exceed that optimum. The paired percentile bootstrap separately estimates variability at the empirical distribution. A zero-width bootstrap incident interval can coexist with a wide population bound. [Design and estimands](../experiments/final_design.json) · [Evaluated bounds](../results/final/inference.json)

## 1. Directional age inflation and recursive safety

### Dynamics, information and units

Let \(p_i,v_i\in\mathbb R^2\) be the center and velocity of disk \(i\), with \(\dot p_i=v_i\). Accelerations and distances use SI units. A held reference command has duration \(d>0\), \(\|\dot v_i\|\le A\) and \(\|v_i\|\le V\). The fleet uses a common \(d,A,V\). Walls are fixed halfspaces and fixed obstacles are disks. A protected distance is the sum of radii plus the required surface clearance. Walls use the robot radius plus clearance. Equality is allowed.

The latest accepted packet is an exact reference state \((p_s,v_s)\) at generation. Its age at decision time is \(r\) seconds. The locally computed age \(s=\max(0,\text{receiver time}-\text{sender stamp})\) obeys \(|r-s|\le\delta\), where \(\delta=\delta_{\rm clk}\) includes the two clocks' offset and accumulated drift uncertainty. Thus \(r\in[l,u]=[\max(0,s-\delta),s+\delta]\). Generation-to-decision age counts missed slots and time in transport. The nominal center is \(m=p_s+s v_s\). Dropping out-of-order generations preserves the meaning of the stored stamp.

### Theorem 1a. Exact acceleration support and a speed-limited tightening

Take a unit inward normal \(n\), write \(q=n^\top v_s\), and let \(\eta\ge0\) seconds. The historical quantity required by the control certificate is \(p+\eta v\). Its lower support relative to \(m+\eta v_s\) is the supremum of \(n^\top(m+\eta v_s-p-\eta v)\). Under the historical model \(\ddot p=a+w\), \(\|a\|\le a_{\max}\), \(\|w\|\le d_{\max}\), set \(B=a_{\max}+d_{\max}\).

With acceleration as the sole dynamic constraint, the **exact directional inflation** is

\[
 \boxed{\Delta_n(s,\eta)=\max_{r\in\{l,u\}}
 \left[(s-r)q+B\big(r^2/2+\eta r\big)\right].} \tag{1}
\]

At \(\eta=0\), the entire position set is \(\bigcup_{l\le r\le u}\{p_s+r v_s+\mathbb B(0,Br^2/2)\}\). Its smallest ball about the specified center \(m\) has radius \(\|v_s\|\delta+B(s+\delta)^2/2\).

**Proof.** At age \(r\) the joint remainder of position and velocity against their ballistic prediction is \(\int_0^r(r-t+\eta)(a+w)(t)\,dt\). The kernel is nonnegative. The projection attains its lower extreme when both inputs point along \(-n\) throughout the interval. The adverse remainder is exactly \(B(r^2/2+\eta r)\). The clock translation is \((s-r)q\). Their sum is convex in \(r\), hence its maximum is at an endpoint. Each point of the position ball is attained by a suitable constant acceleration split proportionally between the two input balls. The upper age endpoint and acceleration parallel to \(v_s\) attain the scalar ball radius, including the zero-velocity case using any direction. This also explains why the same acceleration history must be used for position and terminal velocity.

For independently bounded acceleration generators \(a+w=G_j\xi_j\), \(\|\xi_j\|_\infty\le1\) on interval \(I_j\), the exact fixed-age support contribution is \(\sum_j\|G_j^\top n\|_1\int_{I_j}(r-t+\eta)\,dt\). The signs of the coordinates of \(G_j^\top n\) select the extremal vertex. This is a zonotope form of the same calculation.

The implemented reference model also bounds speed. With \(B=A\), put
\[
 f=V+q,\quad D(h)=\min(Ah,f),\quad b=\min(h,f/A),\quad
 F(h)=\tfrac12 A b^2+f(h-b).
\]
Let \(g\) be the optional forecast guard in seconds, \(z=\max(0,g-u)\). The native core uses
\[
 \boxed{U_n(s,\eta,g)=
 \max_{r\in\{l,u\}}\big[(s-r)q+F(r+z)+\eta D(r+z)\big].} \tag{2}
\]
When the guard is inactive, (2) is exact for the scalar projected dynamics \(|n^\top v|\le V\). It is attained for a planar collinear initial velocity by accelerating to \(-Vn\) and then coasting. For an initial transverse velocity, the full vector speed ball can exclude that scalar extremizer. Equation (2) remains a sound outer support. Forecast widening is conservative by design.

**Proof.** At elapsed time \(t\), the projected velocity cannot fall below \(\max(-V,q-At)\). Its deficit relative to \(q\) is at most \(D(t)\). The integrated deficit is \(F(h)\). The scalar trajectory just described attains both bounds simultaneously. Widening the residual horizon by \(z\ge0\) can only increase them. Before the saturation point the expression in (2) is convex in \(r\). After saturation it is affine with slope \(f-q=V>0\). If the interval straddles saturation, its upper endpoint therefore dominates the kink, and the maximum over the entire interval is at an endpoint. With \(h=\max(g,u)\) a uniform envelope for (2) is
\[
 U_n\le V\delta+A(h^2/2+\eta h).
 \tag{3}
\]
For a pair, the two adverse directions are \(n\) and \(-n\). The sum of their supports is valid even for dependent histories and is sharp for independent extremizers in the acceleration-only model. Distinct directional errors within one body may also be correlated. Safety uses a separate valid inequality for each row.

### Theorem 1b. Invariant braking set and a feasible control at every tick

Define \(T=\max(d,V/A)\), \(K=T-d/2\). From physical reference state \((p,v)\), the ordinary synchronized brake applies \(-v/T\) for one tick and repeats using the new velocity. The next velocity is \((1-d/T)v\). The displacement is \(d(1-d/(2T))v\), and
\[
 p^++K v^+=p+Kv .
\]
Every robot follows its segment \(p_i+\sigma K v_i,\ 0\le\sigma\le1\) with the **same** time parameter \(\sigma\). This follows by integrating each held tick and summing the geometric series. The limiting endpoint is included by closedness. Define the terminal set explicitly as
\[
 \mathcal B=\{(p,v):\|v_i\|\le V,\ 
          (p_i+\sigma K v_i)_i\text{ satisfies every protected distance for all }\sigma\in[0,1]\}.
 \tag{4}
\]
This set admits direct finite tests. For each wall evaluate both segment endpoints. For a fixed disk or a pair, subtract the centers' segments so the relative center is \(a+\sigma b\). Its minimum norm is attained at \(\sigma=\operatorname{clip}(-a^\top b/\|b\|^2,0,1)\) for \(b\ne0\), or anywhere for \(b=0\). At the **next decision instant** the brake from \(x^+\) follows a suffix of the original joint segments. Thus \(\mathcal B\) is positively invariant under the sampled brake map. During a held tick the fleet stays in the protected geometry. Restarting the held-input schedule at off-grid time \(0<t<d\) would move the newly calculated limiting endpoint to \(p+Kv+t(d-t)v/(2T)\), which can exceed the original endpoint. For a continuous-time invariant backup description, augment the state with the tick phase and held input. At phase \(t\) admit the states and commands reached by holding the chosen backup from a decision state in \(\mathcal B\) for \(t\) seconds. This includes the finite terminal halt below when its speed threshold holds. The next scheduled reset returns to \(\mathcal B\) at phase zero.

The one-move tube MPC maximizes a common blend \(\lambda\in[0,1]\) along
\[
 a_i=-(1-\lambda)v_i/T+\lambda u_i ,
\]
with terminal policy given by (4). The kernel norm-limits the desired acceleration and projects the resulting endpoint velocity onto the speed ball to obtain \(u_i\). Projection onto this ball is nonexpansive and fixes the current velocity, giving \(\|u_i\|\le A\). Convexity of the acceleration and velocity balls bounds \(a_i\) and both endpoint velocities. Within the tick the velocity interpolates its endpoints.

For each robot the following points are of the form \(P=p+c v+b a\).

| Point in the joint trajectory | \(c\) | \(b\) |
|---|---:|---:|
| Start of command | \(0\) | \(0\) |
| Middle Bézier control point | \(d/2\) | \(0\) |
| End of command | \(d\) | \(d^2/2\) |
| Limiting endpoint of next backup | \(d+K\) | \(d T\) |

Put \(\eta=c-b(1-\lambda)/T\), which lies in \([0,T+d/2]\) for every row. The estimated point is \(m+\eta v_s+b\lambda u_i\). Subtract (2) from its inward projection. Use a common fixed normal for all four points of each obstacle or pair during one solve. Subtract protected distance, and for pairs use the sum of both supports. The nominal point is affine in \(\lambda\) and each support is a maximum of two affine functions, hence convex. For each historical age endpoint the support branch is affine. Requiring both endpoint inequalities is exactly equivalent to subtracting their maximum. A pair has at most four combinations of the two robots' age endpoints. A branch dominated at both ends of the blend interval can be dropped because its difference is affine. Each remaining lower clearance bound \(M(\lambda)=(1-\lambda)M(0)+\lambda M(1)\) is affine. The native solver intersects the intervals \(M(\lambda)\ge0\) and chooses their largest feasible blend. Negative backup and positive nominal endpoints create a lower bound on \(\lambda\), just as a negative nominal endpoint creates an upper bound. This scalar optimum is exact for the fixed normals, Bézier vertices, directional outer tubes and selected command family.

**Statement.** Assume an initial certificate \(x_0\in\mathcal B\), valid state/clock bounds, unchanged protected geometry, bounded commands, synchronous execution of the joint policy, and current local actuator velocities for the brake and clipping. At every tick the controller has an admissible safe action. Every continuous-time protected distance holds, including throughout arbitrarily long reception outages. A presently recomputed margin can be negative during that outage.

**Proof.** For an accepted command, at tick fraction \(\theta\) its first three points have convex Bézier weights \((1-\theta)^2,2\theta(1-\theta),\theta^2\). Pair differences share those weights. The whole interval therefore lies in every certified halfspace. The last two points certify the entire simultaneous braking segment from the successor, hence \(x^+\in\mathcal B\). If the fresh interval of feasible blends is empty, the preceding step or initialization already established \(x\in\mathcal B\). Taking its brake preserves that certificate without re-estimating the same tail from increasingly stale packets. Induction proves the claim. The associated sampled backup barrier is the minimum signed clearance along the segments (4), with a requirement that the successor barrier be nonnegative. The extra Bézier points protect the intersample motion.

For a pure brake with \(\max_i\|v_i\|\le Ad\), the fleet may jointly apply \(-v_i/d\). Every center then follows \(p_i+(t-t^2/(2d))v_i\) for \(t\in[0,d]\). Its endpoint parameter \(d/(2K)\le1\) truncates the previously certified joint path and leaves all vehicles at rest. For initial maximum speed \(v_*>Ad\) and \(T>d\), at most \(\lceil\log(Ad/v_*)/\log(1-d/T)\rceil\) ordinary ticks followed by one terminal tick suffice. When \(T=d\) all admissible velocities already satisfy the terminal threshold.

**Braking feasibility and route progress.** Two disks cannot swap their longitudinal order in a corridor whose allowed center-line width is smaller than their required separation. At a crossing of longitudinal coordinates the lateral separation would be too small. This obstruction persists with exact states and perfect communication. Thus bounded blackouts alone cannot prove zero mission deadlock. Similarly, a safe initial gap with excessive closing speed can lie outside (4). A guard, finite-sample forecast, or later packet cannot supply the missing initial certificate.

A constructive sufficient condition shows how much additional room can buy progress. Consider one robot, starting at rest in an obstacle-free rectangle with a straight route of length \(L>0\). Use successive two-tick pulses \(+a_j e,-a_j e\), with \(e\) the route direction. Take \(a_j\le a_*=\min(A,V/d)\) and \(a_j d^2\) equal to the smaller of \(a_*d^2\) and the remaining distance. For bounded \(h\le\bar h\) and \(\delta\le\bar\delta\), let \(M=V\bar\delta+A(\bar h^2/2+(T+d/2)\bar h)\). Suppose the start-to-goal segment extended by \(a_*d(T-d)\) beyond the goal, including its start, stays at least the protected distance plus \(2M\) inside every wall. On a pulse starting at \(p\), the first command's terminal vertex is \(p+a_j dT e\). At the second command all four full-nominal vertices lie between the pulse start and that extended endpoint. By (3), the difference between true and nominal projected vertices is bounded in either direction by \(M\), and subtracting the native support costs at most a further \(M\). Every full-nominal row passes. Consequently the filter accepts \(\lambda=1\) on both ticks, advances \(a_jd^2\), and returns to rest. The goal is reached in exactly \(2\lceil L/(a_*d^2)\rceil\) ticks. This result requires the stated pulse planner and clearance reserve. The benchmark uses its own waypoint policy, whose completions and deadlocks are measured outcomes.

### Theorem 1c. Fleet completion under a serial motion token

Fix a finite order of straight, positive-length route legs. Every robot begins at rest. Only the holder of a *motion token* drives, using the two-tick pulses above along its leg of length \(L_j\). All other robots wait at rest in their assigned bays. A completed leg releases the token at rest. A shared crossing is permitted when the previously selected order leaves the incoming route clear of all occupied bays, including already completed goals. The motion token and the network's grant are independent resources. The communication schedule must ensure the assumed effective-age bound for **every** robot, including parked robots.

Use the preceding \(M\) with common \(\bar h,\bar\delta\) bounds and define \(B_{\rm step}=(d+K)V+dTA\). For every nominal configuration as the active robot traverses its line segment and the others occupy their specified bays, require the following three positive clearance reserves, with \(D\) the relevant protected distance (including body radii). These are offline geometric tests. A segment-to-point minimum suffices for a parked robot or fixed disk, and endpoints suffice for a flat wall.

| True center distance on the specified token plan | Sufficient lower bound |
|---|---:|
| Wall distance | \(D+B_{\rm step}+2M\) |
| Range to a fixed disk center | \(D+B_{\rm step}+4M\) |
| Pairwise center range | \(D+B_{\rm step}+8M\) |

Under these conditions every full-nominal tick passes the actual native separating-normal test, every leg completes, and the final fleet is at rest. With immediate handoffs the completion time is exactly \(2\sum_j\lceil L_j/(a_*d^2)\rceil\) ticks. With at most \(W\) inserted all-stationary ticks before each of \(J\) legs, add at most \(JW\) ticks. A finite predetermined order bounds the wait of every admitted leg. Obstacles or occupied parking bays that violate these inequalities require a different order, route, or certificate.

**Proof.** At a decision on the planned trajectory, \(\|m_i-p_i\|\le M\) by applying (3) to every direction. For a pair let \(r=p_i-p_j\), \(\widehat r=m_i-m_j\), and \(n=\widehat r/\|\widehat r\|\), the native normal. Then \(\|r-\widehat r\|\le2M\) and \(n^\top r\ge\|\widehat r\|-\|r-\widehat r\|\ge\|r\|-4M\). The range reserve ensures \(\widehat r\ne0\). At full nominal, a true vertex \(p_i+c v_i+b u_i\) differs from its current center by at most \(cV+bA\le B_{\rm step}\). A parked robot with zero request has all its true vertices at its center. Thus a pair loses at most one \(B_{\rm step}\) in its projected range. For each robot the projected nominal vertex differs from the true vertex by at most \(M\), including either sign, by (3). Subtracting the adverse support in the native row costs at most another \(M\) per robot. The native lower bound for the pair is therefore at least \(\|r\|-D-B_{\rm step}-8M\). For a static obstacle, the analogous normal error costs at most \(2M\), and the single uncertain robot costs \(2M\) in the vertex test. A wall has a fixed normal and only the single-robot vertex cost. All full-nominal inequalities pass, hence the solver returns its largest blend, one. The issued actions reproduce the plan and the same argument applies at the next tick. An inserted stationary tick obeys the same bounds. Summing the pulses for the finite order gives the completion bound.

**Four-robot crossing witness.** Place each start at \(-R e_i\) and its goal at \(+R e_i\), with \(R=8.125\) m and direction vectors \((1,0),(0,1),(3/5,4/5),(-4/5,3/5)\). All four routes cross at the origin, all eight bays are distinct, and the token order is 1 through 4. For every other parked bay its distance to the active robot's entire supporting line is \(R|\sin\angle(e_i,e_j)|\ge0.6R=4.875\) m. The same bound holds between two parked robots. Take \(d=0.125\) s, \(A=1\) m/s², \(V=0.25\) m/s, radius 0.10 m and surface clearance 0.02 m. In a seven-slot cycle each of four streams gets one successful grant, followed by three consecutive slots in which every link is down. The true age at a control decision is at most 0.75 s, clock offsets are bounded by 0.0125 s, and guards are at most 0.5 s. Thus \(\bar h=0.775\) s, \(M=0.545625\) m, \(B_{\rm step}=0.109375\) m, and a pair requires \(4.694375\) m. The rectangular arena is \([-9.6,9.6]^2\) m, with a minimum center-wall distance of \(1.475\) m. The required distance is \(1.320625\) m. Each leg takes 1,040 pulses. The verifier replays all 8,320 ticks through the native kernel, checks every grant-age bound and full-blend decision, and records crossing and final-parking evidence in the JSON report. This constructed reservation policy is separate from the common benchmark's waypoint policy.

### Disturbance contract

Equation (1) includes arbitrary disturbances during *past* motion. A sustained unknown acceleration during the backup requires an inner tracking contract. For nominal reference \(p_r\), initialize \(e=p-p_r=\dot e=0\), use the continuous command \(a_r-2\omega\dot e-\omega^2e\), and suppose \(\|w\|\le d_{\max}\), \(\omega>0\). The tracking equation has impulse response \(k(t)=t e^{-\omega t}\). Its integrals give \(\int k=1/\omega^2\) and \(\int |k'|=2/(\mathrm e\,\omega)\). Thus \(\|e\|\le E=d_{\max}/\omega^2\), \(\|\dot e\|\le 2d_{\max}/(\mathrm e\,\omega)\), and feedback acceleration is bounded by \((1+4/\mathrm e)d_{\max}\). Reserve these speed and command budgets and add \(2E\) to uniform reference clearance, or \(E\) only for walls and static obstacles. A constraint on total physical acceleration needs a further disturbance reserve. The helper in [tracking.py](../native/tracking.py) performs the command-limit calculation. The inner loop remains active at a stopped reference. Physical exact rest under ongoing disturbance requires compensation or a brake. The reported benchmark integrates the undisturbed reference plant.

## 2. Minimax information lower bound under a burst fade

### The decision experiment

There are \(N\ge2\) streams and \(1\le k<N\) grants at the end of a blackout lasting \(\tau>0\). One granted packet per selected stream succeeds before the control commitment. All streams have identical age, link quality, and age-only history. Exactly one stream \(J\) limits a pending movement. Its identity is visible through geometric clearance to a geometry-aware scheduler. The comparison class includes every randomized allocator whose selected set \(S\) has conditional law independent of \(J\) and of the hidden displacement sign given that common history. This covers fixed open-loop grants and age-only policies on this family, including history-dependent tie breaking independent of geometry. We even permit their motion controller to learn \(J\) *after* allocating the grant.

The last packet of the limiting obstacle is compatible with two histories, both starting and ending at rest, with final center offsets \(+r_\tau\) and \(-r_\tau\). In the acceleration-only model choose acceleration \(+A\) for the first half and \(-A\) for the second, or the sign reversal. Under a fixed speed cap choose the ramp, coast, and brake durations so that
\[
 r_\tau=
 \begin{cases}
 A\tau^2/4,&\tau\le 2V/A,\\
 V(\tau-V/A),&\tau>2V/A .
 \end{cases} \tag{5}
\]
The second line uses ramps of length \(V/A\). Translate the nominalized obstacle position and subtract its protected distance so that the two safe advances in a one-way bottleneck are \(C_-=0\) and \(C_+=2r_\tau\). The other streams do not reveal this sign. During a committed service move, the limiting body stays still and the mover must choose its longitudinal advance \(X\in[0,2r_\tau]\) without another measurement. The event \(X>C\) is a protected-distance violation. The unused safe advance is \(L=(C-X)_+\), in metres. An advance may be implemented with bounded motion over sufficient time. Service-time assumptions for repeated work are specified separately below.

### Theorem 2. Sharp worst-world tradeoff

Let \(\mathcal R=\sup_{J,\pm}\Pr(X>C)\) and \(\mathcal L=\sup_{J,\pm}\mathbb E[L]\), with probabilities over a policy's own randomization. Every allocator in the comparison class and every admissible motion policy satisfy
\[
 \boxed{\mathcal R+\frac{\mathcal L}{2r_\tau}\ \ge\ 1-\frac{k}{N}.} \tag{6}
\]
For every point on this boundary there is a randomized age-only allocator and motion policy attaining it. With \(1-k/N\) bounded away from zero, a policy has either constant worst-case safety risk or worst-case lost advance of order \(r_\tau\). In particular the quadratic dependence follows in the acceleration-limited regime of (5).

**Proof.** Since \(\sum_j\Pr(j\in S)\le k\), choose a stream \(j\) with \(\Pr(j\notin S)=m\ge1-k/N\). Conditional on missing this stream, the control information and the distribution of \(X\) coincide in the two sign worlds. Write \(b=\Pr(X>0\mid j\notin S)\). The low world incurs risk at least \(mb\). In the high world the event \(X=0\) alone loses \(2r_\tau\) with probability \(m(1-b)\). Add the two normalized bounds. To attain the frontier, allocate a uniformly random \(k\)-subset. When \(J\in S\), take \(X=C\). Otherwise take \(X=2r_\tau\) with probability \(b\) and \(X=0\) with probability \(1-b\). Evaluation of the two signs gives equality, uniformly in \(J\). Under an independent uniform draw of \(J\) and a fair sign, the same argument gives the distributional bound \(2\Pr(X>C)+\mathbb E[L]/r_\tau\ge1-k/N\).

**Geometry-aware witness.** Give stream \(J\) strictly smaller nonnegative predicted slack than the others. For a geometric realization, separate the streams into widely spaced lanes, translate each hidden body longitudinally, and give the critical stream alone a smaller transverse gap to a static side wall. The wall cue is visible from the last sample and independent of the hidden longitudinal sign. The mover has local state and is outside the transmit candidates. Equal ages and positive equal success probabilities make the critical stream's reciprocal-slack score strictly largest. One grant therefore reveals the sign and the two worlds may choose \(X=C\), with zero risk and zero unused advance. This witnesses an information advantage for the SafeAge scheduler coupled to the stated service policy. The family's post-fade success opportunity and availability of the unchecked state only by packet are essential. A complete common outage prevents every allocator from obtaining the sign.

### When the loss converts into throughput

For a serial workload assume each unit of lost advance creates unfinished compulsory work that takes at least \(1/w\) seconds per metre to clear, with speed \(w>0\). Suppose the mean baseline service time is \(t_0>0\), extra time is additive, every cycle completes one job, and a fixed per-job policy restarts with independent, identically distributed cycles of finite mean duration. This describes, for example, a gate that serves the shortfall on a separate rate-limited recovery lane. By elementary renewal averaging the long-run completion rate \(\Theta\) in jobs/s is at most \((t_0+\mathbb E[L]/w)^{-1}\). With the uniform prior in Theorem 2, \(\Pr(X>C)\le(1-k/N)/4\) implies
\[
 \frac{\Theta_{\rm informed}}{\Theta}
 \ \ge\ 1+\frac{(1-k/N)r_\tau}{2w\,t_0},
 \qquad \Theta_{\rm informed}=1/t_0 , \tag{7}
\]
assuming the informed policy attains baseline service time. The slowdown factor or the additional time per job can therefore grow quadratically for an acceleration-limited family with fixed \(w,t_0\). Holding \(t_0\) fixed across growing \(\tau\) requires the capacity to pipeline both the blackout and the informed advance, or to count the gate's reservation service while a separate resource executes the move. In a serial physical vehicle execution from rest, advancing \(2r_\tau\) under mover acceleration limit \(A_e\) takes at least \(2\sqrt{r_\tau/A_e}\) seconds. With mover speed limit \(V_e\) it takes at least \(2r_\tau/V_e\) seconds as well. Since the high-capacity sign occurs half the time, the physical \(t_0\) must include at least half these times if they are on the serial service path. Equation (7) keeps that dependence explicit. The additive expected recovery time still has its stated bound.

The common simulator measures completed agents per minute by a finite horizon. Its geometry and service policy do not impose the serial recovery law of (7). Moreover, at fixed \(V\) the maximum displacement in a blackout is at most \(V\tau\). A quadratic time-asymptotic rate claim for that plant would require another mechanism. Straight disjoint routes with enough clearance and no interaction give a counterexample to a per-instance throughput claim. An open-loop schedule and a geometry-aware one can both finish safely at the same rate, even in a long outage. Equation (6) is a worst-instance result in explicitly identified information classes.

## 3. Finite-sample coverage and reciprocal-slack scheduling

### Theorem 3a. Forecast coverage with delayed feedback

Each stream issues a ticket after a successful update. For uncapped time to next success \(L_j\) in ticks and overflow marker \(H=D_0+1\), the label is \(Y_j=\min(L_j,H)\). A timeout reveals that label at \(H\) ticks even during continued loss. Each ticket freezes its upper threshold \(q_j\) when issued and reveals \(e_j=\mathbf1\{Y_j>q_j\}\) only after the label is known. An upper \(q_j=H\) covers every capped label and carries no finite bound on the uncapped gap. The benchmark counts these forecasts and drains outstanding tickets.

**Exchangeable fixed-level forecast.** Suppose the \(m\) revealed calibration scores and next test score are jointly exchangeable, including after any selection or delayed-reveal mechanism used to choose them. Use level \(\alpha\in(0,1)\) independent of these scores and \(k=\lceil(m+1)(1-\alpha)\rceil\). Select the \(k\)-th smallest calibration score, with \(H\) for \(k>m\). Among the \(m+1\) possible test indices at most \(m+1-k\) have a held-out value strictly exceeding this threshold. Ordering all values proves the count, including ties. Under exchangeability each index is equally likely, so test coverage is at least \(k/(m+1)\ge1-\alpha\). An empty calibration set uses \(H\) for this result. Outcome-dependent revelation or Gilbert–Elliott burst dependence requires a separate justification of exchangeability. [Lei et al., distribution-free predictive inference](https://arxiv.org/abs/1604.04173)

**Adaptive delayed-feedback forecast.** The implementation maintains a sliding window of revealed scores, \(\alpha\in(0,1)\), step size \(\gamma>0\), and level \(b_0=\alpha\). At positive \(b\) it uses the corrected rank with \(b\) in place of \(\alpha\), lower-bounding the rank by one. A configured warm start can supply its first threshold. At \(b\le0\) every forecast returns \(H\). On reveal, update \(b^+=\min(1,b+\gamma(\alpha-e_j))\) and append the revealed score. Let \(R\) be the number of reveals in any finite prefix, and \(P\) the greatest number of pending issued tickets at any point of that prefix. For *every* sequence of scores and reveals,
\[
 \boxed{\sum_{\rm revealed}e_j\le
 \min\big(R,\alpha R+b_0/\gamma+(1-\alpha)P\big).} \tag{8}
\]
A rate bound divides (8) by \(R>0\). With \(U\) unresolved tickets, add \(U\) to the count upper bound for all issued tickets, divide by \(R+U\), and clip at one. In the main experiment each stream has at most one pending ticket. Pooling independent calibrator instances sums their count bounds and incurs one initialization term per stream. Independence between streams is unnecessary. [Gibbs and Candès, adaptive conformal inference](https://proceedings.neurips.cc/paper_files/paper/2021/file/0d441de75945e5acbc865406fc9a2559-Paper.pdf)

**Proof.** At the start of any negative excursion, at most \(P\) potentially missing tickets remain, including the ticket whose reveal first crosses zero. Every new ticket issued at a nonpositive level covers its entire support. Each miss decreases the level by \(\gamma(1-\alpha)\), giving \(b_R\ge-\gamma(1-\alpha)P\). A hit moves the level up toward its upper clip and cannot deepen the excursion. Write \(c_j=\max(0,b+\gamma(\alpha-e_j)-1)\). Telescoping the exact update yields \(\sum e_j=\alpha R+(b_0-b_R-\sum c_j)/\gamma\). Substitute the lower bound for \(b_R\) and use \(c_j\ge0\). This pathwise argument allows overlapping, out-of-order feedback and a nonstationary channel. An abrupt switch into a bad state can still make the next short forecast miss with conditional probability one. The deterministic tube always includes the realized age, including ages beyond the forecast or configured timeout.

### Theorem 3b. One-slot scheduling dominance

Condition on the information at allocation, including the eligible streams. Freeze the predicted minimum body-surface gap \(s_i^{\rm geom}\) to walls, disks and peers in metres, and define \(c_i=(\epsilon_s+\max(0,s_i^{\rm geom}))^{-1}\). The experiment uses \(\epsilon_s=0.25\) m and extrapolates position at constant velocity for 0.5 s beyond the current estimate. The weight uses radii to compute surface gap. The control certificate additionally subtracts its required protective clearance. Using the uniform support envelope (3), define
\[
 \rho(h)=A h^2/2+(T+d/2)Ah,\qquad b_i=\rho(h_i^-)-\rho(h_i^+)\ge0 .
\]
Here \(h_i^-\) and \(h_i^+\) are the prospective effective ages without and with success. The benchmark's scheduler scores a prospective age surrogate with \(h_i^-=s_i+d+\delta\), \(h_i^+=\delta\), before imposing any extra forecast guard. A granted publisher samples at slot close. The score models that sample as having zero age before adding clock uncertainty. A signed sender clock offset can make its measured clipped age positive even on immediate delivery, so the actual native age bound can exceed \(h_i^+\). Changes in conformal guard, geometry and message content can also alter the actual next certificate. The common \(V\delta\) term cancels. Let \(p_i\) be the conditional success chance given a grant and assume that this marginal and its success gain \(b_i\) are independent of the identities of the other selected streams. Each grant has equal cost and at most \(k\) may be selected.

Then serving the \(k\) largest \(G_i=c_ib_ip_i\) maximizes expected one-slot reduction of the additive weighted support envelope \(\sum_i c_i\rho(h_i)\), dominating FIFO, EDF, unweighted AoI, fixed schedules, and any randomized grant allocation for this objective. Ties may give equality. This is a statement about the surrogate with predictable weights and true success probabilities.

**Proof.** Linearity of conditional expectation makes the gain of \(S\) equal to \(\sum_{i\in S}G_i\), even with correlated successes. Swapping an included lower score for an excluded higher score increases this sum. Finite exchanges produce a top-\(k\) set, and randomizing is averaging. In the two-stream case \(c=(4,1)\), \(b=(1,2)\), \(p=(0.9,0.5)\), selecting stream 1 gains \(3.6\) versus \(1\) for stream 2. If a common fade gives \(p_i=0\) on every link, all gains vanish.

The simulator estimates \(p_i\) from causal ACKs on granted streams. Let \(S^*,\widehat S\) maximize the true and plug-in scores, and \(\epsilon_i=c_ib_i|p_i-\widehat p_i|\). Then
\[
 0\le \sum_{S^*}G_i-\sum_{\widehat S}G_i
 \le\sum_{i\in S^*\triangle\widehat S}\epsilon_i
 \le 2\sum_{j=1}^{k}\epsilon_{(j)}
\]
where \(\epsilon_{(j)}\) are ordered from largest downward. Subtract the common intersection, insert the estimated sums, and use plug-in optimality to drop their nonpositive difference. Thus an inaccurate channel estimate can reverse the preferred grant. Selection-dependent interference, differing packet lengths, and multi-slot objectives require different optimization. In particular a win on this weighted envelope does not imply a pointwise win on completion time.

## Verification

Run the verifier from the repository root.

    python3 scripts/verify_theorems.py

The command writes [theorems.json](../results/theorems.json) with group counts and exits nonzero on the first failed claim. Rational finite enumerations check saturation, acceleration generators, the clock extremizers, the backup endpoint identity and the minimax witnesses. Numerical comparisons exercise the C++ blend, analytic continuous separation along wall, disk and pair test trajectories, finite stopping, the single-robot and fleet completion bounds, and the native scheduling ABI. The delayed-calibration test enumerates short tied-label sequences and out-of-order reveals. The scientific claims over continuous time and all possible histories rest on the proofs above. The enumerations cover the finite families specified in the script.

## Paid release information under an attempt deadline

Consider $n$ exchangeable stream identities. In two worlds the same hidden critical identity $J$ distinguishes a lost-advance commitment from a hazardous commitment. Only a delivered sample from $J$ or an independent local cue reveals the world before commitment. Let local reveal probability be $\nu$. Let a grant be useful by deadline with independent probability $p$, including freshness at receipt. Every probe or timestamp-preserving retry consumes an opportunity from the same remaining budget $k\le n$. The terminal commitment has an identically charged assured delivery for every arm. This is a single-deadline decision game. It fixes one loss unit $d$ when cautious in the free world.

Conditional on no local cue, follow any allocator along its no-informative-reply path. Given the other predeadline observations, no world-dependent decision is possible until a useful sample from $J$ occurs. If link successes are exposed on this path, each successful distinct stream excludes at most one candidate critical identity. The mean number of such identities is at most $kp$, including adaptive choice that may repeat after missing a sample. A uniform hidden identity bounds the expected hit probability by $kp/n$. Averaging the two worlds on the uninformative history leaves risk plus normalized lost advance at least $(1-\nu)(1-kp/n)$. The worst-world risks are no smaller than the corresponding averages. Choosing a uniformly randomized set of $k$ distinct streams, using the cue whenever available, and randomizing the commitment on the uninformative history attains the frontier. Symmetry makes the relevant no-information event equally likely for each critical identity. If $p=0$ and $\nu=0$, an adaptive schedule and any fixed queue tie on information. Correlated silence would change the probability and can carry information if its law depends on the hidden state.

The fixture enumerates both worlds and receiver admission decisions with the same charged terminal frame budget. It decodes a preserved retransmission with its original timestamp and checks a terminal speed commitment with the actual lease receiver. The pointwise frontier concerns loss of one commitment. Under independent identical scheduled windows that restore the observation state and reserve basis before the next trial, linearity of expectation converts an expected recovered advance $a$ per window of duration $T$ into mean gain $a/T$ in units of distance per time. A fleet service gain needs the renewal assumptions, downstream occupancy and usable installation guarantees separately. [Exact construction](../synthesis/information.py) · [Exhaustive rows](../results/champion/paid-information.csv) · [Conditional service](RESERVATIONS.md)
