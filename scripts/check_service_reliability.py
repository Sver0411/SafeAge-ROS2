#!/usr/bin/env python3
"""Publish age-stratified capped tickets and selected-link service on development tapes."""
import argparse
from collections import Counter, defaultdict
from itertools import product
import json
from pathlib import Path
import sys
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.final_simulation import Stream, run
from synthesis.policy import Service
from statistics_report import write_csv


def age_stratum(ticks):
    return "0–4" if ticks<=4 else "5–8" if ticks<=8 else "9–14" if ticks<=14 else "15+"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"results/champion")
    args = parser.parse_args()
    spec = json.loads((ROOT/"synthesis/registration.json").read_text())
    tickets = defaultdict(Counter)
    selected = defaultdict(Counter)
    origin = Stream.ticket_event
    for seed, scene, regime in product(spec["development"],spec["scenes"],spec["regimes"]):
        pending = {}
        last = [0]*4
        ref = Counter()

        def issue(stream, tick, delivered, active=True):
            before = stream.ticket
            if tick==1:
                first = (regime, age_stratum(0), "finite")
                tickets[first]["issued"] += 1
                pending[stream] = first
            origin(stream,tick,delivered,active)
            after = stream.ticket
            if before is after:
                return
            if before is not None:
                key = pending.pop(stream)
                label = min(tick-before.tick,stream.cal.overflow)
                for metric, event in (("resolved",True),("missed",label>before.upper),
                                      ("timeouts",label==stream.cal.overflow)):
                    tickets[key][metric] += event
                    ref[metric] += event
            if after is not None:
                overflow = "overflow" if after.upper==stream.cal.overflow else "finite"
                key = (regime,age_stratum(tick-stream.success_tick),overflow)
                pending[stream] = key
                tickets[key]["issued"] += 1

        def observe(fields):
            tick, actor, retry = fields[:3]
            _, delivered, installed = fields[8:11]
            row = selected[regime,age_stratum(tick-last[actor]),"retry" if retry else "fresh"]
            row["attempts"] += 1
            row["reports"] += delivered
            row["joint_report_and_install"] += delivered*installed
            ref["attempts"] += 1
            ref["install"] += installed
            if delivered:
                last[actor] = tick

        with patch.object(Stream,"ticket_event",issue):
            row=run(scene,regime,seed,"B-Full",service=Service(),tail_mode="retain",audit=observe)
        assert ref["resolved"]==row["coverage_trials"] and ref["missed"]==row["coverage_misses"]
        assert ref["timeouts"]==row["timeout_labels"] and len(pending)==row["terminal_censored"]
        assert ref["attempts"]==row["tx_attempts"] and ref["install"]==row["command_applied"]
        for state in pending.values():
            tickets[state]["terminal_censored"] += 1

    args.output.mkdir(exist_ok=True,parents=True)
    strata = ("0–4","5–8","9–14","15+")
    t_fields=("issued","resolved","missed","timeouts","terminal_censored")
    rows=[]
    for regime, age, overflow in product(spec["regimes"],strata,("finite","overflow","all")):
        values=tickets[regime,age,overflow]
        if overflow=="all":
            values=tickets[regime,age,"finite"]+tickets[regime,age,"overflow"]
        assert values["issued"]==values["resolved"]+values["terminal_censored"]
        rows.append(dict(regime=regime,preceding_gap_ticks=age,forecast=overflow,
                         **{k:values[k] for k in t_fields}))
    write_csv(args.output/"development-ticket-reliability.csv",rows)
    a_fields=("attempts","reports","joint_report_and_install")
    write_csv(args.output/"development-selected-link.csv",[
        dict(regime=r,last_success_age_ticks=a,action=m,**{k:selected[r,a,m][k] for k in a_fields})
        for r,a,m in product(spec["regimes"],strata,("fresh","retry"))])


if __name__=="__main__":
    main()
