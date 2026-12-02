"""Exact interval solutions of the assumed inner tracking servo under test disturbances."""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from native.tracking import tracking_envelope
from experiments.navigation import ACCEL, CLEARANCE, DT, SPEED


def exact_step(e, v, w, h, omega):
    # Solution of e''+2 omega e'+omega² e=w for constant w over h.
    steady = w/omega**2
    a = e-steady
    b = v+omega*a
    decay = math.exp(-omega*h)
    return steady + (a+b*h)*decay, (v-omega*b*h)*decay


def check():
    disturbance, omega = .02, 4.
    envelope = tracking_envelope(SPEED, ACCEL, CLEARANCE, disturbance, omega)
    h = DT / 8
    cases = []
    for label in ("constant", "sign-flip", "rotating"):
        pos = (0.,0.)
        vel = (0.,0.)
        maxima = [0.]*3
        for step in range(round(8/h)):
            t = step*h
            if label == "constant":
                w = (disturbance,0.)
            elif label == "sign-flip":
                # k' changes sign at t=1/omega, close to attaining its L1 norm.
                w = ((-1 if t < 4.-1/omega else 1)*disturbance,0.)
            else:
                w = (disturbance*math.cos(3*t), disturbance*math.sin(3*t))
            pos,vel = zip(*(exact_step(e,v,d,h,omega) for e,v,d in zip(pos,vel,w)))
            feedback = math.hypot(*(omega**2*e+2*omega*v for e,v in zip(pos,vel)))
            maxima = list(map(max, maxima, [math.hypot(*pos),math.hypot(*vel),feedback]))
        bounds = [envelope.position_radius,envelope.velocity_radius,ACCEL-envelope.reference_accel]
        if any(x > limit + 1.e-12 for x,limit in zip(maxima,bounds)):
            raise ValueError(f"tracking bound exceeded in {label}")
        cases.append(dict(input=label, max_position_error_m=maxima[0], max_speed_error_m_s=maxima[1],
                          max_feedback_accel_m_s2=maxima[2]))
    return dict(model="continuous critically damped inner tracker, exact piecewise-constant input step",
                position_bound_m=envelope.position_radius, velocity_bound_m_s=envelope.velocity_radius,
                reference_speed_m_s=envelope.reference_speed, reference_accel_m_s2=envelope.reference_accel,
                reference_pair_surface_reserve_m=envelope.reference_clearance,
                disturbance_bound_m_s2=disturbance, omega_per_s=omega, sample_step_s=h,
                actuator_limit_is_command=True, cases=cases)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,default=ROOT/"results/final/tracking.json")
    path = p.parse_args().output
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(check(),indent=2,allow_nan=False)+"\n")
