#!/usr/bin/env python3
"""Enclose focused swept-distance fixtures independently of the cubic root solver."""
import argparse
from fractions import Fraction
from heapq import heappop, heappush
from itertools import product
import json
from math import comb
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.evaluation import Evaluation

F = Fraction


def squared_enclosure(p, v, a, horizon):
    # Convert the exact rational squared-distance polynomial on [0, 1]
    # to degree-four Bernstein coefficients. Their convex hull encloses it.
    coefficients = [F(0)] * 5
    for x, u, w in zip(p, v, a):
        direction = (F(x), F(u)*horizon, F(w)*horizon**2/2)
        for i, left in enumerate(direction):
            for j, right in enumerate(direction):
                coefficients[i+j] += left*right
    control = [sum(coefficients[j]*F(comb(i,j),comb(4,j)) for j in range(i+1)) for i in range(5)]
    upper = min(control[0], control[-1])
    pending = [(min(control), control)]
    while upper - pending[0][0] > F(1,10**25):
        _, branch = heappop(pending)
        levels = [branch]
        while len(levels[-1]) > 1:
            row = levels[-1]
            levels.append([(x+y)/2 for x,y in zip(row,row[1:])])
        left = [row[0] for row in levels]
        right = [row[-1] for row in reversed(levels)]
        upper = min(upper, left[-1])
        heappush(pending,(min(left),left))
        heappush(pending,(min(right),right))
    return max(F(0),pending[0][0]), upper


def checks():
    evaluation = Evaluation()
    radius = .16
    horizon = .04
    count = 0
    for t, level, split in product((0.,.007,.02,.039,.04),(-1e-12,0.,1e-12),(-1e-14,0.,1e-14)):
        # x(t) has a double zero when split is zero. Keeping the other
        # component constant gives a triple derivative root at that contact.
        p, v, a = (t*t+split,.38+level), (-2*t,0.), (2.,0.)
        lo, hi = squared_enclosure(p,v,a,F(horizon))
        minimum,pair = evaluation.swept([(*p,*v),(0.,0.,0.,0.)],
                                         [a,(0.,0.)],[],(-5.,5.,-5.,5.),radius,horizon)
        tol = F(1,10**15)
        distance = F(pair)+2*F(radius)
        assert minimum == pair and (distance+tol)**2 >= lo and (distance-tol)**2 <= hi
        count += 1
    return dict(fixtures=count,squared_enclosure_width_max_m2=1e-25,distance_comparison_allowance_m=1e-15,
                scope="Exact-rational Bernstein subdivision on selected near-tangent pair paths")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"results/champion/swept-interval.json")
    args=parser.parse_args()
    args.output.write_text(json.dumps(checks(),indent=2)+"\n")
