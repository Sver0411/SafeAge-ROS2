#!/usr/bin/env python3
"""Join archived mode-one commands to observed positive programs and brake records."""
import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path

from test_route_release import ROOT, read

OFFSETS = (-30_000_000_000, 30_000_000_000, 0, 0)


def check(directory, profile):
    slots = read(directory/f"{profile}-route-slots.csv")
    commits = read(directory/f"{profile}-commits.csv")
    programs = read(directory/f"{profile}-programs.csv")
    sent=[row for row in slots if int(row["command_ns"])]
    started=[int(row["probe_ns"]) for row in sent]
    installed=set()
    next_time = [[int(row["at_ns"]) for row in programs if int(row["robot"])==i] for i in range(4)]
    for times in next_time:
        assert times==sorted(times)
    result=Counter()
    for commit in commits:
        i=int(commit["robot"])
        offset=OFFSETS[i]
        received,admit,first=(int(commit[key])-offset for key
                              in ("received_ns","admission_ns","first_positive_ns"))
        index=bisect_right(started,received)-1
        assert 0 <= index < len(sent) and index not in installed
        row=sent[index]
        assert row["robot"]==commit["robot"] and row["seq"]==commit["seq"]
        assert started[index]<=received<=admit<=first<=int(row["command_ns"])<=int(row["finished_ns"])
        installed.add(index)
        expiry,cut,brake,rest=(int(commit[key]) for key in ("expiry_ns","cut_ns","brake_ns","rest_ns"))
        assert admit<=cut-offset<=expiry-offset
        result["receipt_to_drive_misses"] += first-received>1_000_000
        result["admission_to_drive_misses"] += first-admit>1_000_000
        if brake:
            result["brake_observed"] += 1
            result["brake_after_expiry"] += brake>expiry
            assert not rest or rest>=brake
        else:
            following=bisect_right(next_time[i],admit)
            assert following<len(next_time[i]) and next_time[i][following]<cut-offset
            result["replaced_before_brake"] += 1
        result["rest_observed"] += bool(rest)
    return dict(delivered_command_callbacks=len(sent), observed_positive_programs=len(installed),
                no_positive_program=len(sent)-len(installed),
                **{key:result[key] for key in ("receipt_to_drive_misses","admission_to_drive_misses",
                                               "brake_observed","brake_after_expiry",
                                               "replaced_before_brake","rest_observed")})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release",type=Path,default=ROOT/"results/champion/route-release.json")
    parser.add_argument("--output",type=Path,default=ROOT/"results/champion/command-accounting.json")
    args=parser.parse_args()
    release=json.loads(args.release.read_text())
    data={name:check(args.release.parent/"route-traces",name) for name in release["profiles"]}
    args.output.write_text(json.dumps(data,indent=2)+"\n")


if __name__=="__main__":
    main()
