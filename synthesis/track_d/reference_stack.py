"""Adapt the pinned D reference stack to the prospective common experiment.

The substitutions below are specific to revision 0995184 and fail if a seam
changes. Geometry, reachability, reservation, grant, and brake algorithms
come from D's original reference source. Adapters change experimental inputs,
the shared engineering limits, link outcomes, and scoring.
"""
import hashlib
import json
from pathlib import Path
import sys
import types

from experiments import final_simulation as b
from experiments.evaluation import Evaluation
from experiments.final_routes import A
from experiments.navigation import CLEARANCE, RADIUS

UPSTREAM = Path(__file__).resolve().parent / "upstream"
PREFIX = "synthesis.track_d.upstream"
V = b.SPEED_MM
BRAKE = int(A * 1000)
PROBE_PERIOD = 4


def replace(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f"D adapter expected one occurrence of {old!r}")
    return source.replace(old, new)


def load(name, changes):
    path = UPSTREAM / (name.replace(".", "/") + ".py")
    source = path.read_text()
    for old, new in changes:
        source = replace(source, old, new)
    module = types.ModuleType(f"{PREFIX}.{name}")
    module.__file__ = str(path)
    module.__package__ = module.__name__.rsplit(".", 1)[0]
    sys.modules[module.__name__] = module
    exec(compile(source, str(path), "exec"), module.__dict__)
    return module


def radio(_suite, regime, seed):
    tape, _, _ = b.tape(seed, regime, b.STEPS + b.MAX_DELAY + 4, 4, b.DT)
    return tape[1:b.STEPS + 1]


def tickets(*_args):
    # Forecast performance is evaluated on its own issued cohort.
    return ()


def initialize():
    pins = json.loads((UPSTREAM / "provenance.json").read_text())["sha256"]
    for path, digest in pins.items():
        if hashlib.sha256((UPSTREAM / path).read_bytes()).hexdigest() != digest:
            raise ValueError(f"D reference pin changed: {path}")

    load("finalist.geometry", [
        ("from safeage.scenes", "from ..safeage.scenes"),
        ("from comparison.reference.experiments.navigation import geometry",
         "from experiments.navigation import geometry"),
        ("160,60,60,860,40,600", f"{int(1000*RADIUS)},{int(1000*CLEARANCE)},"
         f"{int(1000*CLEARANCE)},{V},40,600"),
    ])
    load("native.finalist_reference", [
        ("from native.reference", "from .reference"),
    ])
    policy = load("finalist.progress_policy", [
        ("from native.reference", "from ..native.reference"),
    ])
    simulator = load("finalist.simulation", [
        ("from native import finalist_reference as core", "from ..native import finalist_reference as core"),
        ("from comparison.reference.experiments.evaluation import Evaluation",
         "from experiments.evaluation import Evaluation"),
        ("from .radio import CAP, PROBE_PERIOD, radio, tickets",
         "from synthesis.track_d.reference_stack import PROBE_PERIOD, radio, tickets, b as track_b, A\nCAP = 2000"),
        ("forward=ACCEL-HEADROOM+((17*t+31*i)% (2*HEADROOM+1))-HEADROOM", "forward=A*1000"),
        ("braking=[900+90*i for i in range(n)]", f"braking=[{BRAKE}]*n\n    delivery=track_b.downlink(seed,regime)"),
        ("    for t in range(h+TAIL_MS//dt):\n        in_horizon=t<h",
         "    mission_end=False\n    for t in range(h+TAIL_MS//dt):\n        in_horizon=t<h and not mission_end"),
        ("""                code=(seed*11+t*17+i*29)%97
                if code<3:
                    applied[i]=False
                    lost_commands+=1
                elif code==3:
                    applied[i]=False
                    expired_commands+=1
                else:
                    command_acks+=1""",
         """                if not delivery[t][i]:
                    applied[i]=False
                    lost_commands+=1
                else:
                    command_acks+=1"""),
        ("if done_at[i] is None and rt.length-ns<=1e-5 and nv<=1e-5:",
         "if done_at[i] is None and dist(rt.at(ns),rt.points[-1])<=150 and nv<=220:"),
        ("from math import ceil, floor, sqrt", "from math import ceil, dist, floor, sqrt"),
        ("if in_horizon and all(a is not None for a in done_at):\n            break",
         "if in_horizon and all(a is not None for a in done_at):\n            mission_end=True"),
    ])
    return policy.ProgressPolicy, simulator.run
