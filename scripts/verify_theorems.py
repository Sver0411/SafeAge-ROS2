#!/usr/bin/env python3
"""Replay finite proof checks, including independent rational and native oracles."""

import argparse
from collections import Counter
from fractions import Fraction as Q
from itertools import combinations, product
import json
import math
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.calibration import DelayedCalibrator, rank_upper
from native.safeage import Kernel


class Checks:
    def __init__(self):
        self.counts = Counter()

    def require(self, group, condition, case=None):
        if not condition:
            raise AssertionError(f"{group} failed on {case!r}")
        self.counts[group] += 1


def directional_terms(h, q, speed, accel):
    floor_gap = speed + q
    duration = min(h, floor_gap / accel)
    deficit = min(accel * h, floor_gap)
    integrated = accel * duration ** 2 / 2 + floor_gap * (h - duration)
    return integrated, deficit


def at_age(r, s, shift, q, eta, speed, accel):
    f, dv = directional_terms(r + shift, q, speed, accel)
    return (s - r) * q + f + eta * dv


def support(s, delta, guard, q, eta, speed, accel):
    lo, hi = max(0, s - delta), s + delta
    shift = max(0, guard - hi)
    return max(at_age(r, s, shift, q, eta, speed, accel) for r in (lo, hi))


def reachable_checks(c):
    # All values in these two suites are rational, including interior test ages.
    speed, accel = Q(1), Q(2)
    levels = tuple(Q(j, 2) for j in range(-2, 3))
    for q, s, delta, guard, eta in product(
            levels, (Q(0), Q(1, 4), Q(1)), (Q(0), Q(1, 8), Q(1, 2)),
            (Q(0), Q(1, 2), Q(2)), (Q(0), Q(1, 3), Q(2))):
        lo, hi = max(0, s - delta), s + delta
        shift = max(0, guard - hi)
        endpoint = support(s, delta, guard, q, eta, speed, accel)
        r_sat = (speed + q) / accel - shift
        critical_ages = {lo, hi, min(hi, max(lo, r_sat))}
        critical_ages.update(lo + (hi - lo) * Q(k, 8) for k in range(1, 8))
        for r in critical_ages:
            actual = at_age(r, s, shift, q, eta, speed, accel)
            c.require("T1 exact clock endpoint support", actual <= endpoint)
        h = max(guard, hi)
        isotropic = speed * delta + accel * (h * h / 2 + eta * h)
        c.require("T1 guarded direction vs isotropic envelope", endpoint <= isotropic)

    # Enumerate all acceleration paths on a 1D lattice. A straight path clipped
    # at -V is an independent attainable lower witness when the grid hits -V.
    d = Q(1, 4)
    for q, ticks in product(levels, range(1, 5)):
        endpoints = []
        for inputs in product((-accel, Q(0), accel), repeat=ticks):
            x, v = Q(0), q
            for a in inputs:
                if abs(v + a * d) > speed:
                    break
                x, v = x + v * d + a * d * d / 2, v + a * d
            else:
                endpoints.append((x, v))
        age = ticks * d
        for eta in (Q(0), Q(1, 8), Q(1)):
            attainable = max((age + eta) * q - x - eta * v for x, v in endpoints)
            formula = support(age, Q(0), Q(0), q, eta, speed, accel)
            c.require("T1 attainable speed-capped supports on lattice", attainable == formula,
                      (q, ticks, eta))
    # Joint p + eta*v at arbitrary n has positive kernel. Exact rational
    # support of each finite product of independent box generators sums.
    for ticks, eta in product(range(1, 5), (Q(0), Q(1, 4), Q(3, 2))):
        generators = [(Q(ticks - j) - Q(1, 2)) * d * d + eta * d for j in range(ticks)]
        extrema = [sum(a * g for a, g in zip(seq, generators))
                   for seq in product((-accel, accel), repeat=ticks)]
        exact = accel * (Q(ticks * ticks) * d * d / 2 + eta * ticks * d)
        c.require("T1 independent acceleration zonotope vertices", max(extrema) == -min(extrema) == exact)


def feasible_blend(rows):
    lo, hi = 0., 1.
    for base, full in rows:
        if full < 0 and base < 0:
            return 0.
        if full < 0 <= base:
            hi = min(hi, base / (base - full))
        if base < 0 <= full:
            lo = max(lo, -base / (full - base))
    return hi if hi >= lo else 0.


def native_geometry_checks(c, core):
    # Reconstruct all (unpruned) corner rows for one wall or one pair.
    # Other walls sit far enough away that none can be active.
    d, a, v, radius = .25, 2., 1., .1
    T = max(d, v / a)
    K = T - d / 2
    coeff = ((0., 0.), (d / 2, 0.), (d, d*d/2), (d+K, d*T))
    strict_improvements = 0

    def check(x, vx, cmd, ages, errors, guard, normals, distance, bounds, group):
        nonlocal strict_improvements
        states = [(p, 0., w, 0.) for p, w in zip(x, vx)]
        samples = [(p-s*w, 0., w, 0.) for p, w, s in zip(x, vx, ages)]
        nominal = [(max(-v, min(v, w + d*u)) - w) / d for w, u in zip(vx, cmd)]
        exact_rows, chord_rows = [], []
        clocks = [(max(0., s-delta), s+delta) for s, delta in zip(ages, errors)]
        for C, b in coeff:
            branches = []
            for realization in product(*clocks):
                margins = []
                for blend in (0., 1.):
                    eta = C - b*(1-blend)/T
                    value = -distance
                    for i, r in enumerate(realization):
                        q = normals[i]*vx[i]
                        extra = max(0., guard[i] - clocks[i][1])
                        inflation = at_age(r, ages[i], extra, q, eta, v, a)
                        predicted = x[i] + eta*vx[i] + b*blend*nominal[i]
                        value += normals[i]*predicted - inflation
                    margins.append(value)
                branches.append(margins)
            exact_rows.extend(branches)
            chord_rows.append([min(left) for left in zip(*branches)])
        expected = feasible_blend(exact_rows)
        got = core.filter(states, samples, ages, [(u, 0.) for u in cmd], [], bounds,
                          d, a, v, radius, guard_ages=guard, clock_errors=errors)[1]
        c.require(group, abs(got - expected) < 2e-10,
                  (x, vx, cmd, ages, errors, guard, expected, got))
        if got > feasible_blend(chord_rows) + 1e-7:
            strict_improvements += 1

    for q, age, delta, guard, cmd, offset in product(
            (-.75, 0., .75), (0., .25, .75), (0., .125), (0., 1.),
            (-1., 1.), (.05, .32, .85, 2.1)):
        check([radius+offset], [q], [cmd], [age], [delta], [guard], [1.],
              radius, (0., 100., -100., 100.), "T1 native wall blend vs exact clock branches")
    for left, right, offset, age, guard in product(
            (.75, .9, 1.), (.75, .9, .95), (.08, .12, .16, .20, .25, .3),
            (.04, .08, .125), (0., .2)):
        check([0., 2*radius+offset], [left, right], [2., -2.], [age, age],
              [.035, .035], [0., guard], [-1., 1.], 2*radius,
              (-100., 100., -100., 100.), "T1 native pair blend vs four clock branches")
    c.require("T1 exact branches can strictly improve a chord", strict_improvements > 0)


def backup_checks(c, core):
    # Exact scalar segment composition and the finite stop prefix.
    for d, T, v0 in product((Q(1,8),Q(1,2)), (Q(1,2),Q(1),Q(2)),
                            (Q(-2),Q(0),Q(3,2))):
        k = T - d/2
        x1, v1 = d*(1-d/(2*T))*v0, (1-d/T)*v0
        c.require("T1 exact backup endpoint shift", x1+k*v1 == k*v0)
        for j in range(11):
            t = d*Q(j,10)
            regular = (t-t*t/(2*T))*v0
            halt = (t-t*t/(2*d))*v0
            restart_endpoint = regular + k*(1-t/T)*v0
            restart_offset = t*(d-t)*v0/(2*T)
            c.require("T1 brake prefixes and off-grid restart offset",
                      all(min(0,k*v0) <= x <= max(0,k*v0) for x in (regular,halt))
                      and restart_endpoint-k*v0 == restart_offset)

    # Sweep continuous wall/obstacle/pair distances exactly in collinear
    # scenarios through every tick until the complete fleet stops.
    d, a, v, rad, clearance = .2, 2., 2., .1, .02
    cases = [([3.4], [.5], [2.], []),
             ([-1.06], [.5], [2.], [(0., 0., .45)]),
             ([-.60, .60], [.48, -.48], [2., -2.], [])]
    for x, vx, req, obstacles in cases:
        x, vx = list(x), list(vx)
        samples = [(p, 0., w, 0.) for p,w in zip(x,vx)]
        for tick in range(80):
            n = len(x)
            current = [(p,0.,w,0.) for p,w in zip(x,vx)]
            cmds, blend, _ = core.filter(current, samples, [tick*d]*n, [(r,0.) for r in req],
                                         obstacles, (-4.,4.,-4.,4.), d,a,v,rad,clearance,
                                         guard_ages=[100. if tick else 0.]*n)
            c.require("T1 active native command then lost-link backup",
                      blend == 0 if tick else 0 < blend < 1, (tick, blend))
            acc = [cmd[0] for cmd in cmds]

            def range_over_tick(p, w, u):
                times = [0., d]
                if u != 0 and 0 < -w/u < d:
                    times.append(-w/u)
                path = [p+w*t+u*t*t/2 for t in times]
                return min(path), max(path)

            def distance_to_zero(lo, hi):
                return max(lo, -hi, 0.)

            for p, w, u in zip(x, vx, acc):
                lo, hi = range_over_tick(p,w,u)
                c.require("T1 analytic continuous wall separation",
                          min(lo+4,4-hi) >= rad+clearance-2e-10)
                for ox, _, R in obstacles:
                    c.require("T1 analytic continuous obstacle separation",
                              distance_to_zero(lo-ox, hi-ox) >= rad+R+clearance-2e-10)
            for i, j in combinations(range(n), 2):
                lo,hi = range_over_tick(x[i]-x[j], vx[i]-vx[j], acc[i]-acc[j])
                c.require("T1 analytic continuous pair separation",
                          distance_to_zero(lo,hi) >= 2*rad+clearance-2e-10)
            x = [p+d*w+d*d*u/2 for p,w,u in zip(x,vx,acc)]
            vx = [w+d*u for w,u in zip(vx,acc)]
            if max(map(abs,vx)) < 1e-13:
                c.require("T1 finite fleet stop", tick > 0)
                break
        else:
            raise AssertionError("certified fleet did not halt")


def corridor_checks(c, core):
    d, a, v, radius, clearance = .125, 1.5, .8, .1, .02
    T = max(d, v/a)
    pulse_limit = min(a, v/d)
    for period, delta, length in product((1, 3, 8), (0., .025), (.21, .375)):
        guard = .25
        maximum_age = max(guard, (period-1)*d + 2*delta)
        M = v*delta + a*(maximum_age**2/2 + (T+d/2)*maximum_age)
        pad = radius + clearance + 2*M + 1e-6
        extension = pulse_limit*d*(T-d)
        direction = complex(.6, .8)
        beyond = (length+extension)*direction
        bounds = (-pad, beyond.real+pad, -pad, beyond.imag+pad)
        position = velocity = 0j
        sample = (0., 0., 0., 0.)
        sample_tick = 0
        n = math.ceil(length/(pulse_limit*d*d))
        for pulse in range(n):
            remaining = length-pulse*pulse_limit*d*d
            pulse_a = min(pulse_limit, remaining/(d*d))
            for half, sign in enumerate((1, -1)):
                tick = 2*pulse+half
                current = (position.real, position.imag, velocity.real, velocity.imag)
                if tick % period == 0:
                    sample = current
                    sample_tick = tick
                age = max(0., (tick-sample_tick)*d+sign*delta)
                u = sign*pulse_a*direction
                cmd, blend, _ = core.filter([current], [sample], [age], [(u.real, u.imag)],
                                            [], bounds, d, a, v, radius, clearance,
                                            guard_ages=[guard], clock_errors=[delta])
                c.require("T1 bounded-blackout corridor full progress", blend == 1.,
                          (period, delta, length, tick))
                issued = complex(*cmd[0])
                position += d*velocity + d*d*issued/2
                velocity += d*issued
        c.require("T1 corridor rest-to-rest completion bound",
                  abs(position-length*direction)<2e-11 and abs(velocity)<2e-11,
                  (period, delta, length))


def fleet_crossing_checks(checks, core):
    """Replay an ordered four-robot crossing with an independent grant schedule."""
    directions = (1+0j, 1j, complex(.6, .8), complex(-.8, .6))
    n = len(directions)
    d, accel, speed = .125, 1., .25
    radius, clearance = .10, .02
    bay_radius, wall = 8.125, 9.6
    delta, forecast_guard = .0125, .5
    offsets = (-delta, delta/2, -delta/2, delta)
    good_slots, bad_slots = n, 3
    period = good_slots + bad_slots
    max_true_age = (period-1)*d
    h = max(forecast_guard, max_true_age + 2*delta)
    T = max(d, speed/accel)
    K = T-d/2
    margin = speed*delta + accel*(h*h/2 + (T+d/2)*h)
    step = (d+K)*speed + d*T*accel
    required_pair = 2*radius + clearance + step + 8*margin
    required_wall = radius + clearance + step + 2*margin
    checks.require("T1 fleet crossing offline range and wall reserves",
                   .6*bay_radius > required_pair and wall-bay_radius > required_wall)

    def state(p, v):
        return p.real, p.imag, v.real, v.imag

    def interval_distance(start, end):
        """Closest point to zero on this tick's relative line segment."""
        displacement = end-start
        norm_sq = displacement.real**2 + displacement.imag**2
        if norm_sq == 0.:
            return abs(start)
        fraction = -(start.conjugate()*displacement).real/norm_sq
        return abs(start + max(0., min(1., fraction))*displacement)

    starts = [-bay_radius*e for e in directions]
    goals = [bay_radius*e for e in directions]
    positions, velocities = starts.copy(), [0j]*n
    samples = [state(p, v) for p,v in zip(positions, velocities)]
    last_success = [0]*n
    crossing_ticks = []
    pulse_limit = min(accel, speed/d)
    pulses = math.ceil(2*bay_radius/(pulse_limit*d*d))
    observed_age = observed_skew = 0.
    minimum_pair = minimum_wall = math.inf
    longest_blackout = blackout = tick = 0
    for holder, direction in enumerate(directions):
        leg_crossing = []
        for pulse in range(pulses):
            remaining = 2*bay_radius - pulse*pulse_limit*d*d
            a = min(pulse_limit, remaining/(d*d))
            for sign in (1., -1.):
                current = [state(p, v) for p,v in zip(positions, velocities)]
                if tick:
                    slot = (tick-1) % period
                    if slot < good_slots:
                        # Only this stream's grant reveals a fresh state.
                        samples[slot] = current[slot]
                        last_success[slot] = tick
                        blackout = 0
                    else:
                        blackout += 1
                    longest_blackout = max(longest_blackout, blackout)
                true_ages = [(tick-last)*d for last in last_success]
                ages = [max(0., age-offset) for age,offset in zip(true_ages, offsets)]
                skew = max(abs(x-y) for x,y in zip(ages, true_ages))
                observed_age = max(observed_age, max(true_ages))
                observed_skew = max(observed_skew, skew)
                checks.require("T1 fleet crossing measured age and clock contract",
                               max(true_ages) <= max_true_age and skew <= delta+1e-12 and
                               max(max(ages)+delta, forecast_guard) <= h+1e-12, tick)
                requests = [0j]*n
                requests[holder] = sign*a*direction
                cmds, blend, _ = core.filter(
                    current, samples, ages, [(u.real,u.imag) for u in requests], [],
                    (-wall, wall, -wall, wall), d, accel, speed, radius, clearance,
                    guard_ages=[forecast_guard]*n, clock_errors=[delta]*n)
                commands = [complex(x,y) for x,y in cmds]
                checks.require("T1 fleet crossing native full command and token exclusivity",
                               blend == 1. and all(abs(x-y)<2e-12 for x,y in zip(commands,requests))
                               and all(abs(velocities[i])<2e-12 for i in range(n) if i != holder),
                               tick)
                new_positions = [p+d*v+d*d*u/2 for p,v,u in zip(positions,velocities,commands)]
                velocities = [v+d*u for v,u in zip(velocities,commands)]
                # All commands and moving velocities are along the route. The
                # nonnegative longitudinal speed makes endpoint segments exact.
                if interval_distance(positions[holder],new_positions[holder]) < 2e-10:
                    leg_crossing.append(tick)
                pair_range = min(interval_distance(positions[i]-positions[j],
                                                   new_positions[i]-new_positions[j])
                                 for i,j in combinations(range(n),2))
                wall_distance = min(wall-max(abs(p.real),abs(p.imag))
                                    for p in positions+new_positions)
                minimum_pair = min(minimum_pair, pair_range)
                minimum_wall = min(minimum_wall, wall_distance)
                checks.require("T1 fleet crossing continuous pair and wall reserves",
                               pair_range >= required_pair-2e-10 and
                               wall_distance >= required_wall-2e-10, tick)
                positions = new_positions
                tick += 1
        checks.require("T1 shared-center crossing and separated parking",
                       bool(leg_crossing) and abs(positions[holder]-goals[holder])<2e-9
                       and max(map(abs,velocities))<2e-12, holder)
        crossing_ticks.append(leg_crossing[0])
    checks.require("T1 four-robot timed completion with bounded grants",
                   tick == 2*n*pulses and longest_blackout == bad_slots and
                   abs(observed_age-max_true_age)<2e-12 and abs(observed_skew-delta)<2e-12 and
                   all(abs(p-g)<2e-9 for p,g in zip(positions,goals)))
    return {
        "robots": n, "completed": n, "ticks": tick, "control_period_s": d,
        "completion_s": tick*d, "first_center_contact_ticks": crossing_ticks,
        "longest_consecutive_failed_grants": longest_blackout,
        "max_true_age_s": observed_age, "max_observed_stamp_error_s": round(observed_skew,9),
        "minimum_swept_center_range_m": round(minimum_pair,9),
        "required_pair_range_for_full_progress_m": round(required_pair,9),
        "minimum_swept_wall_distance_m": round(minimum_wall,9),
        "required_wall_distance_for_full_progress_m": round(required_wall,9),
    }


def lower_bound_checks(c):
    # N=3, K=1: enumerate *all* deterministic grants and stale actions
    # for each labeled critical stream. Randomization is their convex hull.
    n, k, r = 3, 1, Q(3,2)
    for grant in combinations(range(n), k):
        for stale in product((Q(0), r, 2*r), repeat=n):
            risk, loss = [], []
            for j, sign in product(range(n), (-1,1)):
                capacity = 0 if sign < 0 else 2*r
                action = capacity if j in grant else stale[j]
                risk.append(int(action > capacity))
                loss.append(max(0, capacity-action))
            m = 1-Q(k,n)
            c.require("T2 all finite deterministic policies and worlds",
                      2*Q(sum(risk),2*n)+sum(loss)/(2*n*r) >= m)
    # Uniformly randomized grants and a randomized cautious/advance action
    # attain the minimax frontier (worst-world safety and worst-world loss).
    for n in range(2,7):
        for k in range(1,n):
            grants = list(combinations(range(n),k))
            for j, gamble in product(range(n), (Q(0),Q(1,4),Q(2,3),Q(1))):
                stale = Q(sum(j not in grant for grant in grants),len(grants))
                risk = stale*gamble
                loss = stale*(1-gamble)*2*r
                c.require("T2 sharp randomized minimax frontier",
                          risk+loss/(2*r) == 1-Q(k,n))
    # Bang/coast/brake histories end at rest and realize the claimed separation.
    a,V = Q(2),Q(1)
    for tau in (Q(1,8),Q(1,2),Q(1),Q(2),Q(8)):
        tb = min(tau/2,V/a)
        coast = tau-2*tb
        for sign in (-1,1):
            p=w=Q(0)
            for u,t in ((sign*a,tb),(0,coast),(-sign*a,tb)):
                p,w = p+w*t+u*t*t/2,w+u*t
                c.require("T2 hard-instance speed and acceleration admissibility",
                          abs(w)<=V and abs(u)<=a)
            shift = a*tau*tau/4 if tau<=2*V/a else V*(tau-V/a)
            c.require("T2 indistinguishable rest endpoint witnesses", p==sign*shift and w==0)


def conformal_checks(c):
    for labels in product((1,2,4), repeat=5):
        for alpha in (.1,.2,.5,.8,.9):
            misses = sum(held > rank_upper(labels[:j]+labels[j+1:],alpha,4)
                         for j,held in enumerate(labels))
            c.require("T3 all fixed-level held-out ranks including ties",
                      misses <= len(labels)*alpha + 1e-12)
        for reverse in (False, True):
            ctrl = DelayedCalibrator(.25, 3, window=3, step=.35, initial_upper=1)
            due = {}
            for t in range(10):
                batch = due.pop(t, [])
                if reverse:
                    batch.reverse()
                for ticket, label in batch:
                    ctrl.observe(ticket, label, tick=t)
                    r,b = ctrl.n_observed,ctrl.peak_pending
                    bound = min(r,ctrl.alpha*r+ctrl.alpha/ctrl.step+(1-ctrl.alpha)*b)
                    c.require("T3 delayed reveal prefix coverage and excursions",
                              ctrl.n_misses<=bound+1e-12 and
                              ctrl.level>=-ctrl.step*(1-ctrl.alpha)*b-1e-12)
                if t<len(labels):
                    ticket = ctrl.issue(t)
                    due.setdefault(t+labels[t],[]).append((ticket,labels[t]))
            c.require("T3 delayed labels drained",ctrl.n_observed==5 and ctrl.pending_count==0)
    ctrl = DelayedCalibrator(.15, 14, step=.05)
    t = 0
    for i, label in enumerate([1]*150+[15]*36+[1,2,5,15,15,1]*90):
        ticket = ctrl.issue(t)
        t += label
        missed = ctrl.observe(ticket, label, tick=t)
        if i==150:
            c.require("T3 changed channel can miss first forecast", missed and ticket.upper==1)
    c.require("T3 informative long-run bound",ctrl.miss_count_bound() < .16*ctrl.n_observed)


def scheduling_checks(c, core):
    # All combinations, including zeros, ties, empty grants, and incorrect
    # probability rankings. Each type is (clearance, age, true p, estimate).
    types = ((-.1,0.,1.,.25),(.25,.25,.25,.75),(1.,.5,.75,.25),(.25,1.,0.,1.))
    d,a,V,delta = .08,1.35,.86,.014
    scale = max(d,V/a)+d/2
    def rho(h):
        return a*h*(h/2+scale)
    for population in product(types, repeat=4):
        weights = [1/(.25+max(0.,s)) for s,_,_,_ in population]
        benefit = [rho(age+d+delta)-rho(delta) for _,age,_,_ in population]
        p = [t[2] for t in population]
        phat = [t[3] for t in population]
        scores = [w*b*prob for w,b,prob in zip(weights,benefit,p)]
        errors = [w*b*abs(x-y) for w,b,x,y in zip(weights,benefit,p,phat)]
        for k in range(5):
            pick = core.schedule(weights,benefit,p,k)
            estimated = core.schedule(weights,benefit,phat,k)
            gain = sum(scores[i] for i in pick)
            for alternative in combinations(range(4),k):
                c.require("T3 native ranking vs every feasible subset",
                          gain+1e-12>=sum(scores[i] for i in alternative))
            loss = gain-sum(scores[i] for i in estimated)
            budget = sum(errors[i] for i in set(pick)^set(estimated))
            c.require("T3 plug-in probability regret",
                      loss<=budget+1e-12 and budget<=2*sum(sorted(errors,reverse=True)[:k])+1e-12)
    c.require("T3 geometry-aware hard-instance grant", core.schedule([1.,4.],[1.,1.],[1.,1.])==[1])
    c.require("T3 shared-channel outage tie", core.schedule([1.,4.],[1.,1.],[0.,0.])==[0])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=ROOT/"results"/"theorems.json")
    p.add_argument("--champion-dir",type=Path,default=ROOT/"results/champion",
                   help="separate v3 finite release evidence")
    args = p.parse_args()
    checks = Checks()
    report = {
        "status": "passed",
        "violations": 0,
        "scope": "Finite enumerations and numerical implementation checks. Continuous-domain statements use the proofs.",
    }
    try:
        core = Kernel()
        reachable_checks(checks)
        native_geometry_checks(checks, core)
        backup_checks(checks, core)
        corridor_checks(checks, core)
        report["fleet_progress_witness"] = fleet_crossing_checks(checks, core)
        lower_bound_checks(checks)
        conformal_checks(checks)
        scheduling_checks(checks, core)
        from champion_proofs import checks as champion_checks
        args.champion_dir.mkdir(parents=True,exist_ok=True)
        print(champion_checks(args.champion_dir))
    except AssertionError as failure:
        report.update(status="failed", violations=1, first_failure=str(failure))
        raise
    except Exception as failure:
        report.update(status="error", violations=None, error=str(failure))
        raise
    finally:
        report.update(checks=sum(checks.counts.values()), counts=dict(checks.counts))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        serialized = json.dumps(report, indent=2) + "\n"
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=args.output.parent,
                                         delete=False) as output:
            output.write(serialized)
        Path(output.name).replace(args.output)
        print(serialized, end="")


if __name__ == "__main__":
    main()
