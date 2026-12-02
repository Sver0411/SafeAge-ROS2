"""Replay direct one-component ablations of B-Full with the frozen primary controller."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict, replace
from itertools import product
import json
import os
from pathlib import Path
import tempfile

from run_final_trials import ROOT, DESIGN, controller_hashes, digest
from statistics_report import write_csv
from experiments.final_simulation import POLICIES, Policy, run

DISABLED = {"B-NoConf": "forecast", "B-NoSched": "critical", "B-NoReservation": "reserve"}
BASE = Policy(reserve=True, forecast=True, critical=True, copy="selective")
ARMS = {name: replace(BASE, **{setting: False}) for name, setting in DISABLED.items()}


def episode(task):
    scene, regime, seed, name = task
    config = ARMS[name]
    row = run(scene, regime, seed, config)
    if (row["policy"], row["method"], row["scene"], row["regime"], row["seed"]) != (
            config, config, scene, regime, seed):
        raise AssertionError("simulation metadata disagrees with dispatch")
    return dict(row, policy=name, method=name)


def verify_primary(path, inputs, protocol, schema):
    registry = path / "registry.json"
    if registry.is_file():
        primary = json.loads(registry.read_text())
        if primary["protocol"] != protocol or primary["sources"] != inputs or primary["policy_parameters"]["B-Full"] != asdict(BASE):
            raise ValueError("primary metadata does not match direct ablations")
        with (path / "runs.csv").open(newline="") as handle:
            if next(csv.reader(handle)) != schema:
                raise ValueError("primary output schema differs")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--output", type=Path, default=ROOT/"results/final/direct.csv")
    parser.add_argument("--primary-dir", type=Path, default=ROOT/"results/final")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    spec = json.loads(DESIGN.read_text())
    if POLICIES[spec["full"]] != BASE:
        raise ValueError("signed base configuration differs from B-Full")
    for name, config in ARMS.items():
        changes = [key for key, v in asdict(config).items() if v != asdict(BASE)[key]]
        if changes != [DISABLED[name]] or config.copy != "selective":
            raise ValueError("expected exactly one named intervention")
    inputs = controller_hashes()
    source_digest = digest(Path(__file__))
    tasks = list(product(spec["scenes"],spec["regimes"],spec["held_out_seeds"],ARMS))
    output = args.output.resolve()
    output.parent.mkdir(parents=True,exist_ok=True)
    # The published primary data can still be in staging on a first full replay.
    # An independent development case binds the schema to the public string entry.
    schema = list(run("crossing","light",0,spec["full"]))
    verify_primary(args.primary_dir,inputs,spec,schema)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(episode, tasks, chunksize=len(ARMS)))
    keys = [(r["scene"],r["regime"],r["seed"],r["policy"]) for r in rows]
    if keys != tasks or len(set(keys)) != len(tasks) or any(list(r) != schema for r in rows):
        raise ValueError("missing, duplicate or malformed direct ablation row")
    if controller_hashes() != inputs or digest(Path(__file__)) != source_digest:
        raise ValueError("source changed during direct ablation run")
    verify_primary(args.primary_dir,inputs,spec,schema)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp) / output.name
        write_csv(stage,rows)
        metadata = dict(protocol=spec, parent_policy=spec["full"], parent_parameters=asdict(BASE),
                        policy_parameters={name:asdict(v) for name,v in ARMS.items()},
                        disabled=DISABLED, sources=inputs, driver_sha256=source_digest,
                        schema=schema, episodes=len(rows), csv_sha256=digest(stage))
        record = stage.with_suffix(".registry.json")
        record.write_text(json.dumps(metadata,indent=2,sort_keys=True,allow_nan=False)+"\n")
        os.replace(stage,output)
        os.replace(record,output.with_suffix(".registry.json"))
    print(f"{len(rows)} direct single-component ablations written to {output}",flush=True)


if __name__=="__main__":
    main()
