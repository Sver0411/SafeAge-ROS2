"""ctypes entry to the HOCBF reference and swept-clearance scorer."""
import ctypes as c
import hashlib
import os
from pathlib import Path
import subprocess
import sys

SOURCE = Path(__file__).with_suffix(".cpp")
D = c.c_double
I = c.c_int
P = c.POINTER(D)


def build():
    compiler = os.environ.get("CXX", "c++")
    flags = ["-O2", "-std=c++17", "-ffp-contract=off", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared"]
    identity = subprocess.check_output([compiler, "--version"])
    tag = hashlib.sha256(SOURCE.read_bytes() + identity + repr(flags).encode()).hexdigest()[:16]
    root = SOURCE.parents[1] / "build" / "evaluation"
    root.mkdir(parents=True, exist_ok=True)
    suffix = ".dylib" if sys.platform == "darwin" else ".so"
    path = root / f"evaluation-{tag}{suffix}"
    if not path.exists():
        tmp = path.with_name(path.name + f".{os.getpid()}")
        subprocess.run([compiler, *flags, str(SOURCE),
                        "-o", str(tmp)], check=True)
        tmp.replace(path)
    return path


def array(rows):
    flat = [value for row in rows for value in row]
    return (D * len(flat))(*flat)


class Evaluation:
    def __init__(self):
        self.lib = c.CDLL(str(build()))
        self.lib.vanilla.argtypes = [I, P, P, P, I, P, P, D, D, D, D, D, D, P]
        self.lib.vanilla.restype = I
        self.lib.swept.argtypes = [I, P, P, I, P, P, D, D, P]
        self.lib.swept.restype = None

    def vanilla(self, est, state, cmd, obs, bounds, dt, accel, speed, radius, margin):
        n = len(state)
        out = (D * (2 * n))()
        ok = self.lib.vanilla(n, array(est), array(state), array(cmd), len(obs), array(obs),
                              (D * 4)(*bounds), dt, accel, speed, radius, margin, 2., out)
        return [(out[2*i], out[2*i+1]) for i in range(n)], bool(ok)

    def swept(self, state, u, obs, bounds, radius, dt):
        out = (D * 2)()
        self.lib.swept(len(state), array(state), array(u), len(obs), array(obs),
                       (D * 4)(*bounds), radius, dt, out)
        return out[0], out[1]
