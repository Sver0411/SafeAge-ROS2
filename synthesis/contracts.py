"""Executable liveness and timing predicates with explicit environmental inputs."""
from dataclasses import dataclass
from fractions import Fraction
from math import ceil


@dataclass(frozen=True)
class Job:
    release: int
    deadline: int
    attempts: int = 1


def edf(jobs):
    """Construct the one-slot schedule or return None for infeasible demand."""
    if any(not (0 <= j.release < j.deadline and j.attempts > 0) for j in jobs):
        raise ValueError("invalid job")
    pending=list(enumerate(jobs))
    slots=[]
    for t in range(max((j.deadline for j in jobs),default=0)):
        if any(j.deadline<=t for _,j in pending):
            return None
        ready=[(j.deadline,i,k) for k,(i,j) in enumerate(pending) if j.release<=t]
        if not ready:
            slots.append(None)
            continue
        _,i,k=min(ready)
        slots.append(i)
        _,job=pending[k]
        if job.attempts==1:
            pending.pop(k)
        else:
            pending[k]=(i,Job(job.release,job.deadline,job.attempts-1))
    return None if pending else slots


def traversal_bound(length_mm, advance_mm, renewal_ticks, exit_ticks, setup_ticks=2):
    if min(length_mm,advance_mm,renewal_ticks,exit_ticks)<=0 or setup_ticks<0:
        raise ValueError("positive certificate terms and a finite setup are required")
    return renewal_ticks*((length_mm+advance_mm-1)//advance_mm)+2*exit_ticks+setup_ticks


def motion_increment(accel_floor_mm_s2, initial_speed_mm_s, hold_ns, guaranteed_free_mm):
    if min(accel_floor_mm_s2,hold_ns,guaranteed_free_mm)<=0 or initial_speed_mm_s<0:
        raise ValueError("invalid motion certificate")
    # Requires an actual installation and monotone, unsaturated motion for
    # this hold, with a separately validated braking suffix. Integer floor.
    h=Fraction(hold_ns,10**9)
    return min(guaranteed_free_mm, int(initial_speed_mm_s*h+accel_floor_mm_s2*h*h/2))


def response_bound(execution, blocking, higher_priority, release, bus, motor, limit=2_000_000):
    """Integer nanosecond fixed-priority response time, or None for a miss."""
    if min(execution,blocking,release,bus,motor,limit)<0 or any(
        min(c,j)<0 or t<=0 for c,t,j in higher_priority
    ):
        raise ValueError("invalid interference model")
    base=execution+blocking
    r=base
    while release+r+bus+motor<=limit:
        following=base+sum(ceil(Fraction(r+j,t))*c for c,t,j in higher_priority)
        if following==r:
            return release+r+bus+motor
        r=following
    return None
