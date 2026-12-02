"""Match the Python loader to immutable native library bytes and their build inputs."""
import hashlib
import json
import os
from pathlib import Path
import platform
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "native"
LIB = BUILD / ("libsafeage.dylib" if platform.system() == "Darwin" else "libsafeage.so")
MANIFEST = BUILD / "library.json"
FLAGS = ["-std=c++17", "-O3", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off",
         "-fno-exceptions", "-fno-rtti", "-fPIC"]
SOURCES = ("native/safeage.h", "native/safeage_core.cpp", "native/safeage_services.h",
           "native/safeage_services.cpp", "native/build_identity.py", "scripts/build_native.py")


def file_digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_inputs():
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    return {"sources": {name: file_digest(ROOT / name) for name in SOURCES}, "flags": FLAGS,
            "compiler_command": compiler, "machine": platform.machine(), "system": platform.system(),
            "compiler_version": subprocess.check_output([*compiler, "--version"], text=True).strip()}


def cached_library(inputs):
    try:
        manifest = json.loads(MANIFEST.read_text())
        digest = manifest["binary_sha256"]
        if manifest["inputs"] != inputs or len(digest) != 64 or not set(digest) <= set("0123456789abcdef"):
            return None
        image = BUILD / "images" / (digest + LIB.suffix)
        if file_digest(image) == digest and file_digest(LIB) == digest:
            return image
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        pass
    return None
