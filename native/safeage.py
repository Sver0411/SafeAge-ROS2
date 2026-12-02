"""Typed ctypes binding for the allocation-free C++17 control core."""
from __future__ import annotations

import ctypes as C
import os
import subprocess
import sys

from .build_identity import LIB, ROOT, build_inputs, cached_library


class Vec(C.Structure):
    _fields_ = [("x", C.c_double), ("y", C.c_double)]


class State(C.Structure):
    _fields_ = [(field, C.c_double) for field in ("x", "y", "vx", "vy")]


class Obstacle(C.Structure):
    _fields_ = [(field, C.c_double) for field in ("x", "y", "radius")]


class Config(C.Structure):
    _fields_ = [(field, C.c_double) for field in
                ("xmin", "xmax", "ymin", "ymax", "dt", "accel", "speed", "radius", "clearance")]


class Vertex(C.Structure):
    _fields_ = [(field, C.c_double) for field in ("x", "y", "dx", "dy", "inflation", "inflation_delta")]


class Work(C.Structure):
    _fields_ = [("vertex", Vertex * 4), ("nominal", Vec)]


class Result(C.Structure):
    _fields_ = [("alpha", C.c_double), ("slack", C.c_double)]


class Packet(C.Structure):
    _fields_ = [("source_time_ns", C.c_int64), ("sequence", C.c_uint64),
                ("agent_id", C.c_uint32), ("state", State)]


def _array(kind, rows):
    return (kind * len(rows))(*(kind(*row) for row in rows))


def _doubles(rows):
    return (C.c_double * len(rows))(*rows) if rows is not None else None


class Kernel:
    """One reusable workspace. Use separate instances for concurrent threads."""
    def __init__(self, library=None):
        if library is None:
            inputs = build_inputs()
            library = cached_library(inputs)
            if library is None:
                subprocess.run([sys.executable, str(ROOT / "scripts" / "build_native.py"),
                                "--build-only", "--if-stale"], check=True)
                library = cached_library(build_inputs())
            if library is None:
                raise RuntimeError("native build identity changed while loading the control library")
        self.library_path = os.fspath(library)
        self.lib = C.CDLL(self.library_path)
        ptr = C.POINTER
        self.lib.sa_workspace_bytes.argtypes = [C.c_size_t]
        self.lib.sa_workspace_bytes.restype = C.c_size_t
        self.lib.sa_filter.argtypes = [
            C.c_size_t, ptr(State), ptr(State), ptr(C.c_double), ptr(C.c_double),
            ptr(C.c_double), ptr(Vec), ptr(Obstacle), C.c_size_t, ptr(Config),
            ptr(Work), ptr(Vec), ptr(Result)]
        self.lib.sa_schedule.argtypes = [C.c_size_t, ptr(C.c_double), ptr(C.c_double),
                                        ptr(C.c_double), C.c_size_t, ptr(C.c_uint32)]
        self.lib.sa_encode.argtypes = [ptr(Packet), C.c_int, ptr(C.c_uint8), C.c_size_t]
        self.lib.sa_decode.argtypes = [ptr(C.c_uint8), C.c_size_t, ptr(Packet)]
        if self.lib.sa_workspace_bytes(1) != C.sizeof(Work):
            raise RuntimeError("C/C++ and ctypes workspace layout differ")
        self.work = (Work * 64)()

    def filter(self, states, samples, ages, desired, obstacles, bounds, dt, accel, speed,
               radius, clearance=0., guard_ages=None, clock_errors=None):
        n = len(states)
        if not 1 <= n <= 64 or any(len(x) != n for x in (samples, ages, desired)):
            raise ValueError("expected 1 to 64 agents with matching per-agent arrays")
        if any(x is not None and len(x) != n for x in (guard_ages, clock_errors)):
            raise ValueError("age uncertainty arrays must match the agent count")
        cmd = (Vec * n)()
        result = Result()
        status = self.lib.sa_filter(
            n, _array(State, states), _array(State, samples), _doubles(ages),
            _doubles(guard_ages), _doubles(clock_errors), _array(Vec, desired),
            _array(Obstacle, obstacles), len(obstacles),
            C.byref(Config(*bounds, dt, accel, speed, radius, clearance)),
            self.work, cmd, C.byref(result))
        if status:
            raise ValueError("invalid filter inputs (check finite values, limits, speeds and ages)")
        return [(v.x, v.y) for v in cmd], result.alpha, result.slack

    def schedule(self, criticality, sensitivity, probability, budget=1):
        n = len(criticality)
        if n > 64 or len(sensitivity) != n or len(probability) != n or budget < 0:
            raise ValueError("invalid scheduler input dimensions or budget")
        indices = (C.c_uint32 * n)()
        count = self.lib.sa_schedule(n, _doubles(criticality), _doubles(sensitivity),
                                     _doubles(probability), budget, indices)
        if count < 0:
            raise ValueError("invalid criticality, sensitivity or delivery probability")
        return list(indices[:count])

    def encode(self, stamp, sequence, agent_id, state, little_endian=True):
        if not -(1 << 63) <= stamp < (1 << 63) or not 0 <= sequence < (1 << 64) or not 0 <= agent_id < (1 << 32):
            raise ValueError("packet integer fields outside wire range")
        packet = Packet(stamp, sequence, agent_id, State(*state))
        raw = (C.c_uint8 * 60)()
        if self.lib.sa_encode(C.byref(packet), bool(little_endian), raw, len(raw)):
            raise ValueError("invalid message")
        return bytes(raw)

    def decode(self, wire):
        packet = Packet()
        raw = (C.c_uint8 * len(wire)).from_buffer_copy(wire)
        if self.lib.sa_decode(raw, len(raw), C.byref(packet)):
            raise ValueError("invalid fixed-layout CDR1 message")
        s = packet.state
        return packet.source_time_ns, packet.sequence, packet.agent_id, (s.x, s.y, s.vx, s.vy)
