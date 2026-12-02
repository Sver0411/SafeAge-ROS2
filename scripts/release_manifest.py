#!/usr/bin/env python3
"""Generate and verify the release checksum inventory."""
import argparse
from hashlib import sha256
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "results/SHA256SUMS"
TREES = ("assets", "docs", "experiments", "native", "results", "ros2_bridge", "scripts", "synthesis")
TOP_LEVEL = (".gitignore", "LICENSE", "README.md", "README.zh-CN.md")


def inventory():
    names = [ROOT / name for name in TOP_LEVEL]
    for tree in TREES:
        names.extend(path for path in (ROOT / tree).rglob("*") if path.is_file() and
                     path != MANIFEST and all(not part.startswith(".") and part != "__pycache__"
                                              for part in path.relative_to(ROOT).parts))
    return "".join(f"{sha256(path.read_bytes()).hexdigest()}  {path.relative_to(ROOT).as_posix()}\n"
                   for path in sorted(names))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    expected = inventory()
    if args.check:
        if expected != MANIFEST.read_text():
            raise SystemExit("Release inventory or SHA-256 digest differs")
        print(f"Verified {len(expected.splitlines())} release digests")
    else:
        MANIFEST.write_text(expected)


if __name__ == "__main__":
    main()
