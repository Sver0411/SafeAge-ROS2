#!/usr/bin/env python3
"""Compare re-run vanilla baseline records against an explicitly supplied reference CSV."""
import argparse
from collections import Counter
import csv
import hashlib
import io
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
KEY = ("suite", "scene", "regime", "method", "seed")
METHODS = ("Vanilla-CBF+FIFO", "Vanilla-CBF+EDF", "Vanilla-CBF+MaxWeight-AoI")


def load(path):
    data = path.read_bytes()
    reader = csv.DictReader(io.StringIO(data.decode("utf-8"), newline=""))
    fields = reader.fieldnames or []
    if len(set(fields)) != len(fields) or any(name not in fields for name in KEY):
        raise ValueError(f"Invalid CSV header in {path}")
    rows = {}
    for row in reader:
        if row["suite"] != "main" or row["method"] not in METHODS:
            continue
        key = tuple(row[name] for name in KEY)
        if key in rows or None in row or any(v is None for v in row.values()):
            raise ValueError(f"Duplicate or malformed baseline record {key} in {path}")
        rows[key] = row
    return fields, rows, hashlib.sha256(data).hexdigest()


def compare(local_path, reference_path):
    local_fields, local, local_hash = load(local_path)
    reference_fields, reference, reference_hash = load(reference_path)
    fields = [name for name in local_fields if name in reference_fields]
    overlap = sorted(local.keys() & reference.keys())
    differences = Counter()
    matching_rows = 0
    for key in overlap:
        changed = [name for name in fields if local[key][name] != reference[key][name]]
        differences.update(changed)
        matching_rows += not changed
    comparisons = len(overlap)*len(fields)
    per_method = Counter(local[key]["method"] for key in overlap)
    return dict(
        scope="Main-suite vanilla baseline arms. Rows match on the five key fields. "
              "Every field shared by the CSV headers is compared as an exact string, including blanks.",
        key_fields=KEY, methods=METHODS, local_csv_sha256=local_hash, reference_csv_sha256=reference_hash,
        local_baseline_records=len(local), reference_baseline_records=len(reference),
        overlapping_baseline_records=len(overlap), overlapping_by_method=per_method,
        only_local_records=len(local)-len(overlap), only_reference_records=len(reference)-len(overlap),
        common_field_names=fields, common_field_count=len(fields),
        equal_records=matching_rows, field_comparisons=comparisons,
        equal_field_values=comparisons-sum(differences.values()), differing_values_by_field=differences,
        passed=(set(per_method)==set(METHODS) and matching_rows==len(local)==len(reference)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="Reference benchmark runs.csv")
    parser.add_argument("--local", type=Path, default=ROOT/"results"/"experiments"/"runs.csv")
    parser.add_argument("--output", type=Path, default=ROOT/"results"/"experiments"/"comparability.json")
    args = parser.parse_args()
    report = compare(args.local, args.reference)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(f"{report['equal_records']}/{report['overlapping_baseline_records']} matching baseline records; "
          f"{report['equal_field_values']}/{report['field_comparisons']} equal field values.")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
