#!/usr/bin/env python3
"""Build fixed-capacity services and validate the standalone core, codec and benchmarks."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import platform
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from native.build_identity import BUILD, FLAGS, LIB, MANIFEST, build_inputs, cached_library, file_digest


def run(args):
    print(shlex.join(map(str, args)), flush=True)
    subprocess.run(args, cwd=ROOT, check=True)


def compile_library(inputs):
    cxx = inputs["compiler_command"]
    obj, services = BUILD / "safeage.o", BUILD / "safeage_services.o"
    run([*cxx, *FLAGS, "-fstack-usage", "-c", "native/safeage_core.cpp", "-o", obj])
    run([*cxx, *FLAGS, "-fstack-usage", "-c", "native/safeage_services.cpp", "-o", services])
    linked = LIB.with_name(LIB.name + ".tmp")
    run([*cxx, "-dynamiclib" if platform.system() == "Darwin" else "-shared",
         obj, services, "-o", linked])
    if inputs != build_inputs():
        raise RuntimeError("source or compiler changed during build")
    digest = file_digest(linked)
    images = BUILD / "images"
    images.mkdir(exist_ok=True)
    archived = images / (digest + LIB.suffix)
    if not archived.exists() or file_digest(archived) != digest:
        temp_image = archived.with_suffix(".tmp")
        temp_image.unlink(missing_ok=True)
        os.link(linked, temp_image)
        temp_image.replace(archived)
    linked.replace(LIB)
    temp = MANIFEST.with_suffix(".json.tmp")
    temp.write_text(json.dumps({"inputs": inputs, "binary_sha256": digest}, indent=2) + "\n")
    temp.replace(MANIFEST)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-only", action="store_true")
    parser.add_argument("--if-stale", action="store_true", help="reuse a verified build on a cache hit")
    parser.add_argument("--iterations", type=int, default=1000)
    parser.add_argument("--results-dir", type=Path, default=ROOT / "results" / "native")
    args = parser.parse_args()
    BUILD.mkdir(parents=True, exist_ok=True)
    with (BUILD / "build.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        inputs = build_inputs()
        if not args.if_stale or cached_library(inputs) is None:
            compile_library(inputs)
        if args.build_only:
            return
        cxx = inputs["compiler_command"]
        darwin = platform.system() == "Darwin"
        run([*cxx, *FLAGS, "native/bench.cpp", BUILD / "safeage.o", BUILD / "safeage_services.o",
             *([] if darwin else ["-ldl"]), "-o", BUILD / "bench"])
        run([*cxx, *FLAGS, "-dynamiclib" if darwin else "-shared", "native/heap_probe.cpp",
             "-o", BUILD / ("heap_probe.dylib" if darwin else "heap_probe.so")])
        run([sys.executable, "scripts/check_native.py", "--iterations", str(args.iterations),
             "--results-dir", args.results_dir.resolve()])


if __name__ == "__main__":
    main()
