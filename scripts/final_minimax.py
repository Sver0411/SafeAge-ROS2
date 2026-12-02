#!/usr/bin/env python3
"""Paid-observation one-lane commitment through the fleet decision and actuator ABI."""
import argparse
import csv
from fractions import Fraction
from functools import lru_cache
from itertools import product
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from native.final_kernel import Kernel
from native.protocol import Frame, PROBE, STATE, COMMAND, FRAME_BYTES


@lru_cache(maxsize=100_000)
def transmit(frame):
    return Frame.decode(frame.encode())


def poll(actor, seq, x=0, y=0):
    query = transmit(Frame(PROBE, actor, 1, 1, seq))
    return transmit(Frame(STATE, actor, 1, 1, seq, ack=query.seq, x=x, y=y))


@lru_cache(None)
def conflict_table(kernel, cap):
    # Peer coordinate is available longitudinal advance after protected range
    # subtraction. Cell x is forbidden precisely when the peer can be at z<x.
    return kernel.prepare_conflicts([[]] + [[(0, 0, cell-1)] for cell in range(1,cap+1)])


@lru_cache(None)
def execute(kernel, ask, capacity_floor, gamble):
    if gamble:
        endpoint = kernel.limit(ask, ask)
    else:
        endpoint = kernel.authorize(0, ask, ask, 1, [capacity_floor], [ask], conflict_table(kernel,ask))
    # One signed endpoint, repeated watchdog refreshes are unnecessary for the
    # first 0.8 s of motion. For longer moves the finite lease ends at tick 20.
    # This service fixture issues faithful lease renewals before independent expiry,
    # and charges those application frames. No further peer observations occur.
    cmd = transmit(Frame(COMMAND, 0, 1, 1, 1, valid_until=800_000_000,
                         endpoint_mm=endpoint, speed_limit_mm_s=500))
    s = v = 0.
    commands = 1
    for tick in range(500):
        if tick and tick % 19 == 0:
            t = tick * 40_000_000
            cmd = transmit(Frame(COMMAND, 0, 1, 1, commands+1, s1=t, s2=t,
                                 valid_until=t+800_000_000, endpoint_mm=endpoint, speed_limit_mm_s=500))
            commands += 1
        remaining = cmd.endpoint_mm / 1000. - s
        w = kernel.speed_step(v,remaining,cmd.speed_limit_mm_s/1000.,1.,.04)
        s += .02*(v+w)
        v = w
        if abs(s-endpoint/1000.) < 1e-9 and v < 1e-9:
            if abs(s-endpoint/1000.) > 1e-10:
                raise AssertionError("execution outside scoring tolerance")
            return endpoint, tick+1, commands
    raise AssertionError("failed to stop at certified endpoint")


def radius_mm(blackout_ticks):
    tau = Fraction(blackout_ticks,25)
    # A=1 m/s^2, V=1/2 m/s. Bang/coast/brake and reflected histories end at rest.
    ramp = min(tau/2, Fraction(1,2))
    radius = 1000 * ramp * (tau-ramp)
    assert radius.denominator == 1
    return int(radius)


def grants(core, n, k, j, cue_error, tick, arm, center):
    # All N last packets describe equal age, nominal longitudinal clearance
    # and zero velocity. Lane pitch is 1000 mm. The cue is a separate station.
    last = [0] * n
    bootstrap = [poll(i, 1, center, 1000*i) for i in range(n)]
    cue = poll(n, 2, y=1000*j+cue_error)
    nearest = min(abs(s.y-cue.y) for s in bootstrap)
    # A receipt in the observed lane can release at most the requested motion.
    # All others have zero pending route work under this point-valued cue.
    pending = [2*center if abs(s.y-cue.y)==nearest else 0 for s in bootstrap]
    rewards = [core.progress_value(tick,0,0,gap,False,False,.5,40_000_000) for gap in pending]
    mask = [True]*n
    chosen = []
    for slot in range(k):
        actor = core.grant(last, rewards, mask, tick+slot, arm == "critical")
        assert actor >= 0 and actor not in chosen
        # Source-specific post-fade chance, with at most one look per stream.
        # Remove the granted source even on failure, before commitment.
        mask[actor] = False
        chosen.append(actor)
    return chosen


def advance(core, n, j, selected, cap, error, longitudinal_bias, ask, hit, gamble):
    # Local service knows its route at commit. Confirmation of the route index
    # is a separate paid response, identical in all arms and independent of sign.
    active = poll(n, 3, y=1000*j).y//1000
    assert active == j
    floor = 0
    for i in selected:
        # All selected sources attempt their response. Other links carry the
        # same data in the two sign worlds. They can be delivered in both.
        report = poll(i, 4, x=(cap+longitudinal_bias if i == active else ask//2))
        if i == active and hit:
            floor = max(0,min(ask,report.x-error))
    return execute(core, ask, floor, gamble and not hit)


def evaluate(core,n,k,ticks,error,p,arm):
    radius = radius_mm(ticks)
    ask = 2*radius
    chance = p/1000.
    risk = loss = max_bytes = max_steps = 0
    mean_bytes = mean_gain = weight = 0.
    min_hit = 1.
    # Take sup over sign, actor and admissible sensor-error endpoints; cue
    # distance ordering and capacity are monotone between the included cases.
    for j, cue_bias in product(range(n), sorted({-error,0,error})):
        if arm.startswith("uniform"):
            # Conditional membership is exactly k/N for a uniform k-subset.
            hit_rate = k/n * chance
        else:
            ids = grants(core,n,k,j,cue_bias,ticks,arm,radius)
            hit_rate = chance if j in ids else 0.
        min_hit = min(min_hit, hit_rate)
        for cap, longitudinal_bias in product((0, ask), sorted({-error,error})):
            world_risk = world_loss = 0.
            for hit,hit_weight in ((True,hit_rate),(False,1-hit_rate)):
                if not hit_weight:
                    continue
                wager = .5 if arm == "uniform-b0.5" and not hit else 0.
                for gamble,bet_weight in ((False,1-wager),(True,wager)):
                    if not bet_weight:
                        continue
                    prob = hit_weight*bet_weight
                    if arm.startswith("uniform"):
                        others = [i for i in range(n) if i != j]
                        ids = [j,*others[:k-1]] if hit else others[:k]
                    move, steps, commands = advance(core,n,j,ids,cap,error,longitudinal_bias,ask,hit,gamble)
                    # The post-fade poll+reply slots are reserved even when
                    # receivers miss the payload. Budget all peers, both cue
                    # exchanges, and a fixed worst-case number of command slots.
                    reserved_commands = execute(core, ask, ask, False)[2]
                    charged = FRAME_BYTES*(2*n+4+2*k+reserved_commands)
                    sent = FRAME_BYTES*(2*n+4+2*k+commands)
                    max_steps = max(max_steps,steps)
                    max_bytes = max(max_bytes,sent)
                    mean_gain += move*prob
                    mean_bytes += sent*prob
                    weight += prob
                    world_risk += (move>cap)*prob
                    world_loss += max(0,cap-move)*prob
            risk = max(risk,world_risk)
            loss = max(loss,world_loss)
    # Missing noncritical payloads factor out because the admissible sets at
    # commitment and the precommitted eligibility mask do not depend on them.
    if arm in ("critical","fifo","uniform-b0") and risk:
        raise AssertionError("protected-range violation")
    if arm.startswith("uniform") and not error:
        assert abs(risk+loss/ask-(1-k/n*chance))<1e-12
    return dict(n=n,k=k,k_over_n=k/n,blackout_ticks=ticks,blackout_s=ticks/25,radius_mm=radius,
                sensor_error_mm=error,grant_success=p/1000,arm=arm,worst_risk=risk,
                worst_lost_advance_mm=round(loss,9),normalized_risk_plus_loss=round(risk+loss/ask,9),
                worst_successful_critical_poll=round(min_hit,9),
                mean_advance_mm=round(mean_gain/weight,6),mean_bytes_sent=round(mean_bytes/weight,4),
                max_bytes_sent=max_bytes,reserved_bytes=charged,
                preallocation_cue_bytes=2*FRAME_BYTES,commit_confirmation_bytes=2*FRAME_BYTES,
                max_motion_ticks=max_steps)


def run(path):
    core = Kernel()
    rows = [evaluate(core,n,k,ticks,error,p,arm)
            for n in (4,8) for k in (1,n//2,n-1)
            for ticks,error,p,arm in product((5,10,25,50),(0,20,600),(0,500,1000),
                                             ("critical","fifo","uniform-b0","uniform-b0.5"))]
    assert any(r["arm"]=="critical" and r["worst_lost_advance_mm"]==0 for r in rows)
    assert any(r["arm"]=="critical" and r["worst_lost_advance_mm"]>0 for r in rows)
    path.parent.mkdir(exist_ok=True,parents=True)
    with path.open("w",newline="") as handle:
        writer = csv.DictWriter(handle,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=ROOT/"results/final/native/minimax.csv")
    print(len(run(parser.parse_args().out)), "controller and comparator rows")
