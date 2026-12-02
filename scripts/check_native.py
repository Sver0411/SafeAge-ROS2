#!/usr/bin/env python3
"""Independent scalar oracle, native/ctypes wire and control parity, live benchmark."""
from __future__ import annotations

import argparse
import csv
import datetime
import hashlib
import io
import json
import math
import os
from pathlib import Path
import platform
import random
import re
import shlex
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from native.reference import ordered_filter
from native.safeage import Kernel, LIB
from native.services import Services
from scripts.build_native import FLAGS

BUILD = ROOT / "build" / "native"
BINARY = BUILD / "bench"
SEED = 7291406


def checked(args, **kwargs):
    return subprocess.run(args, check=True, capture_output=True, **kwargs)


def clip(x, y, bound):
    mag = math.hypot(x, y)
    return (x * bound / mag, y * bound / mag) if mag > bound else (x, y)


def vertices(state, accel, tau, dt):
    x, y, vx, vy = state
    ax, ay = accel
    mid = (x + .5 * dt * vx, y + .5 * dt * vy)
    end = (x + dt * vx + .5 * dt ** 2 * ax, y + dt * vy + .5 * dt ** 2 * ay)
    stop = (end[0] + (tau - .5 * dt) * (vx + dt * ax), end[1] + (tau - .5 * dt) * (vy + dt * ay))
    return [(x, y), mid, end, stop]


def reference(live, samples, ages, desired, obstacles, cfg, guards, errors):
    # Direct, two-endpoint construction independent of native affine coefficient assembly.
    xmin, xmax, ymin, ymax, dt, amax, vmax, radius, clearance = cfg
    tau = max(dt, vmax / amax)
    nominal = []
    predictions = []
    for s, l, age, request in zip(samples, live, ages, desired):
        ux, uy = clip(*request, amax)
        nx, ny = l[2] + dt * ux, l[3] + dt * uy
        if math.hypot(nx, ny) > vmax:
            nx, ny = clip(nx, ny, vmax)
            ux, uy = (nx - l[2]) / dt, (ny - l[3]) / dt
        nominal.append((ux, uy))
        predictions.append((s[0] + age * s[2], s[1] + age * s[3], s[2], s[3]))

    def support(i, normal, eta):
        age, err = ages[i], errors[i]
        speed = normal[0] * samples[i][2] + normal[1] * samples[i][3]
        limit = max(0., vmax + speed)
        age_max = age + err
        shift = max(0., guards[i] - age_max)
        extremes = []
        for t in (max(0., age - err), age_max):
            h = t + shift
            # Area under the ramp (or trapezium after velocity saturation).
            delta_v = min(amax * h, limit)
            area = delta_v * (h - .5 * delta_v / amax)
            extremes.append((age - t) * speed + area + eta * delta_v)
        return extremes

    def rows(alpha):
        margins = []
        points = []
        for i, s in enumerate(predictions):
            a = [(alpha - 1) * s[axis + 2] / tau + alpha * nominal[i][axis] for axis in (0, 1)]
            points.append(vertices(s, a, tau, dt))
        gains = [g[0] for g in vertices((0, 0, 1, 0), ((alpha - 1) / tau, 0), tau, dt)]
        def direction(x, y):
            mag = math.hypot(x, y)
            return (x / mag, y / mag) if mag else (1., 0.)
        def fixed(i, normal, origin, protected):
            nx, ny = normal
            for (x, y), gain in zip(points[i], gains):
                value = nx * (x - origin[0]) + ny * (y - origin[1])
                margins.extend(value - protected - e for e in support(i, normal, gain))
        for i, s in enumerate(predictions):
            for normal, origin in (((1., 0.), (xmin, 0.)), ((-1., 0.), (xmax, 0.)),
                                    ((0., 1.), (0., ymin)), ((0., -1.), (0., ymax))):
                fixed(i, normal, origin, radius + clearance)
            for ox, oy, rad in obstacles:
                fixed(i, direction(s[0] - ox, s[1] - oy), (ox, oy), radius + clearance + rad)
            for j in range(i):
                nx, ny = direction(s[0] - predictions[j][0], s[1] - predictions[j][1])
                for (x, y), (xx, yy), gain in zip(points[i], points[j], gains):
                    gap = nx * (x - xx) + ny * (y - yy) - 2 * radius - clearance
                    margins.extend(gap - left - right for left in support(i, (nx, ny), gain)
                                   for right in support(j, (-nx, -ny), gain))
        return margins

    base, full = rows(0.), rows(1.)
    lower, upper = 0., 1.
    for b, f in zip(base, full):
        if max(b, f) < 0:
            lower, upper = 1., 0.
            break
        if f < 0:
            upper = min(upper, b / (b - f))
        elif b < 0:
            lower = max(lower, -b / (f - b))
    alpha = upper if lower <= upper else 0.
    tail = alpha == 0 and all(math.hypot(vx, vy) <= amax * dt for _, _, vx, vy in live)
    commands = [tuple((alpha - 1) * s[k + 2] / (dt if tail else tau) + alpha * u[k]
                      for k in (0, 1)) for s, u in zip(live, nominal)]
    return commands, alpha, min(base) if alpha == 0 else (min(full) if alpha == 1 else 0.)


def pack_rows(fmt, rows):
    return b"".join(struct.pack("=" + fmt, *r) for r in rows)


def one_trial(rng, trial):
    n = (1, 2, 4, 8, 16, 32, 64)[trial % 7] if trial < 7 else rng.randint(1, 8)
    dt, amax, vmax, radius = .08, 2., 1.1, .12
    cfg = (0., 20., 0., 20., dt, amax, vmax, radius, .01)
    samples, live, ages, guard, error, desired = [], [], [], [], [], []
    for i in range(n):
        x = rng.uniform(.4, 18.8) if i else rng.uniform(19.22, 19.92)
        y = rng.uniform(.8, 19.2)
        vx, vy = rng.uniform(-.3, .65) if i else rng.uniform(.55, .85), rng.uniform(-.3, .3)
        age, err = rng.uniform(.005, .075), rng.uniform(0, .004)
        true_age = age + rng.uniform(-err, err)
        ax, ay = rng.uniform(-.75, .75), rng.uniform(-.75, .75)
        true = (x + vx * true_age + .5 * ax * true_age ** 2,
                y + vy * true_age + .5 * ay * true_age ** 2,
                vx + ax * true_age, vy + ay * true_age)
        live.append(true)
        samples.append((x, y, vx, vy))
        ages.append(age); error.append(err); guard.append(age + rng.uniform(0, .015))
        desired.append((rng.uniform(-2., 2.) if i else 2., rng.uniform(-1., 1.)))
    obstacles = [(10., 10., 1.), (12., 4., .75)]
    return live, samples, ages, desired, obstacles, cfg, guard, error


def test_filter(kernel, rng, cases=250):
    fixtures, answers = bytearray(), bytearray()
    maximum_reference_error = 0.
    counts = {"nominal": 0, "partial": 0, "backup": 0}
    checks = exact_bytes = switch_cases = partial_switch_cases = switches = 0
    for j in range(cases):
        live, samples, ages, desired, obstacles, cfg, guards, errors = one_trial(rng, j)
        n = len(live)
        commands, alpha, slack = kernel.filter(live, samples, ages, desired, obstacles,
                                               cfg[:4], *cfg[4:], guards, errors)
        ref_cmd, ref_a, ref_slack = reference(live, samples, ages, desired, obstacles, cfg, guards, errors)
        exact, blend, margin, events = ordered_filter(live, samples, ages, desired, obstacles,
                                                      cfg, guards, errors)
        output = pack_rows("2d", commands) + struct.pack("=2d", alpha, slack)
        assert pack_rows("2d", exact) + struct.pack("=2d", blend, margin) == output, j
        exact_bytes += len(output)
        switches += events
        switch_cases += int(events > 0)
        partial_switch_cases += int(events > 0 and 0 < alpha < 1)
        diffs = [abs(ref_a - alpha), abs(ref_slack - slack)]
        diffs.extend(abs(x - y) for a, b in zip(ref_cmd, commands) for x, y in zip(a, b))
        maximum_reference_error = max(maximum_reference_error, *diffs)
        assert max(diffs) < 1e-10, (j, alpha, ref_a, slack, ref_slack)
        counts["nominal" if alpha == 1 else ("backup" if alpha == 0 else "partial")] += 1
        dt, amax, vmax, radius, clr = cfg[4:]
        for u, s in zip(commands, live):
            assert math.hypot(*u) <= amax + 1e-12
            assert math.hypot(s[2] + dt * u[0], s[3] + dt * u[1]) <= vmax + 1e-12
        # For trials with a newly proved certificate, check the actual held curve
        # and the backup segment on independent witness states inside the stale tube.
        if slack >= -1e-12:
            for sample_t in range(33):
                t = dt * min(1., sample_t / 16.)
                tail = max(0., (sample_t - 16.) / 16.) * (max(dt, vmax / amax) - dt / 2)
                xy = [(s[0] + s[2] * t + .5 * u[0] * t*t + tail * (s[2] + dt * u[0]),
                       s[1] + s[3] * t + .5 * u[1] * t*t + tail * (s[3] + dt * u[1]))
                      for s, u in zip(live, commands)]
                for i, (x, y) in enumerate(xy):
                    tol = 1e-10
                    assert min(x - cfg[0], cfg[1] - x, y - cfg[2], cfg[3] - y) >= radius + clr - tol
                    assert all(math.hypot(x - ox, y - oy) >= radius + rad + clr - tol for ox, oy, rad in obstacles)
                    assert all(math.hypot(x - ox, y - oy) >= 2 * radius + clr - tol for ox, oy in xy[:i])
                checks += 1
        crit = [float(rng.randint(1, 5)) for _ in live]
        sens = [float(rng.randint(1, 5)) for _ in live]
        prob = [rng.choice([0., .5, 1.]) for _ in live]
        indices = kernel.schedule(crit, sens, prob, 3)
        assert indices == sorted(range(n), key=lambda i: -crit[i] * sens[i] * prob[i])[:3]
        fixtures.extend(struct.pack("=II9d", n, len(obstacles), *cfg))
        fixtures.extend(pack_rows("4d", live) + pack_rows("4d", samples))
        for arr in (ages, guards, errors): fixtures.extend(struct.pack(f"={n}d", *arr))
        fixtures.extend(pack_rows("2d", desired) + pack_rows("3d", obstacles))
        for arr in (crit, sens, prob): fixtures.extend(struct.pack(f"={n}d", *arr))
        answers.extend(pack_rows("2d", commands))
        answers.extend(struct.pack(f"=2d{len(indices)}I", alpha, slack, *indices))
    direct = checked([BINARY, "--parity"], input=bytes(fixtures)).stdout
    assert direct == answers and len(direct) > 0
    assert min(counts.values()) > 0 and partial_switch_cases > 0
    return dict(cases=cases, classifications=counts, independent_ordered_python_bit_exact_bytes=exact_bytes,
                switch_cases=switch_cases, partial_blend_cases_with_clock_switch=partial_switch_cases,
                endpoint_switches=switches, norm_primitive="both implementations call system libm hypot",
                cpp_ctypes_bit_identical_bytes=len(direct),
                independent_python_max_abs_error=maximum_reference_error, continuous_path_sample_checks=checks)


def test_exact_controls(kernel, rng, cases=768):
    """Independent floating-point implementations with exactly representable inputs.

    Collinear and quarter-turned geometry isolates IEEE arithmetic from variation
    between C++ libm hypot and the compensated Python math.hypot implementation.
    Draw nondyadic active fractions by dividing independent dyadic margins.
    """
    counts = {"nominal": 0, "partial": 0, "backup": 0}
    digest = hashlib.sha256()
    total = 0
    for j in range(cases):
        n = 1 + j % 4
        along_x = j % 8 < 4
        def vec(x):
            return (x, 0.) if along_x else (0., x)
        cfg = (-8., 8., -8., 8., .25, 1., 1., .125, .03125)
        live, samples, desired, ages, guards, errors = [], [], [], [], [], []
        for i in range(n):
            x = (rng.randint(346, 505) / 64 if i == 0 else -7.5 + 3.25 * (i - 1))
            v = rng.choice([.375, .5, .625, .75, .875, 1.]) if not i else rng.randint(-8, 8) / 8
            age = rng.randint(0, 12) / 16
            x0 = x - age * v
            samples.append((*vec(x0), *vec(v)))
            live.append((*vec(x), *vec(v)))
            desired.append(vec(rng.randint(-9, 11) / 8))
            ages.append(age)
            guards.append(rng.randint(0, 22) / 16)
            errors.append(rng.randint(0, 3) / 32)
        obstacles = [(*vec(1.25), .375)] if j % 3 == 0 else []
        ref, a, b = reference(live, samples, ages, desired, obstacles, cfg, guards, errors)
        cmd, alpha, slack = kernel.filter(live, samples, ages, desired, obstacles,
                                          cfg[:4], *cfg[4:], guards, errors)
        def packed(actions, blend, margin):
            return pack_rows("2d", actions) + struct.pack("=2d", blend, margin)
        expected, observed = packed(ref, a, b), packed(cmd, alpha, slack)
        assert observed == expected, (j, ref, cmd, a, alpha, b, slack)
        counts["nominal" if a == 1 else ("backup" if a == 0 else "partial")] += 1
        digest.update(observed)
        total += len(expected)
    assert min(counts.values()) > 0
    return dict(cases=cases, classifications=counts, output_bytes=total,
                sha256=digest.hexdigest(), checks="independent Python direct geometry vs native controls, blend and slack")


def test_services(kernel, rng):
    from experiments.calibration import DelayedCalibrator
    srv = Services(kernel)
    forecasts, misses = 0, 0
    for horizon in (2, 14, 254):
        p = DelayedCalibrator(.15, horizon, initial_upper=2)
        ticket = p.issue(0)
        upper = ticket.upper
        c = srv.calibrator(.15, .05, horizon, 2)
        for tick in range(1, 1601):
            delivered = rng.random() < (.8 if tick % 130 < 60 else .03)
            if ticket and (delivered or tick - ticket.tick >= horizon + 1):
                p.observe(ticket, min(horizon+1, tick-ticket.tick), tick=tick)
                ticket = None
            if delivered:
                ticket = p.issue(tick)
                upper = ticket.upper
            actual = srv.advance(c, tick, delivered)
            assert (actual, c.misses, c.resolved, c.pending) == (
                upper, p.n_misses, p.n_observed, p.pending_count)
            assert struct.pack("=d", c.level) == struct.pack("=d", p.level)
            forecasts += 1
        misses += c.misses
    for j in range(100):
        _, samples, ages, _, obstacles, cfg, _, errors = one_trial(rng, j)
        n = len(samples)
        prob = [rng.random() for _ in samples]
        dt, accel, speed, radius = cfg[4:8]
        scale = max(dt, speed / accel) + dt / 2
        centers = [(x + (a + .5)*vx, y + (a + .5)*vy)
                   for (x,y,vx,vy),a in zip(samples,ages)]
        def rho(t): return accel*t*(t/2 + scale)
        scores = []
        for i,(x,y) in enumerate(centers):
            gap = min(x-cfg[0], cfg[1]-x, y-cfg[2], cfg[3]-y)-radius
            for ox,oy,r in obstacles:
                gap = min(gap, math.hypot(ox-x,oy-y)-r-radius)
            for k, p in enumerate(centers):
                if i != k:
                    gap = min(gap, math.dist((x,y),p)-2*radius)
            scores.append(prob[i]*(rho(ages[i]+dt+errors[i])-rho(errors[i]))/(.25 + max(0.,gap)))
        budget = j % (n + 1)
        expected = sorted(range(n), key=lambda i: -scores[i])[:budget]
        assert srv.priority(samples, ages, errors, prob, obstacles, cfg, budget=budget) == expected
    return dict(calibration_ticks=forecasts, calibration_misses=misses,
                calibration_level_bit_exact=True, geometric_top_k_fixtures=100)


def test_wire(kernel, rng):
    count = 0
    for little in (False, True):
        order = "<" if little else ">"
        for trial in range(256):
            stamp, seq, idx = rng.randint(-(1 << 63), (1 << 63) - 1), rng.getrandbits(64), rng.getrandbits(32)
            bits = [rng.getrandbits(64) for _ in range(4)] if trial else [
                0x8000000000000000, 1, 0x7ff0000000000000, 0x7ff8000000000042]
            raw = struct.pack(order + "4Q", *bits)
            values = struct.unpack(order + "4d", raw)
            expected = bytes((0, int(little), 0, 0)) + struct.pack(order + "qQI4x", stamp, seq, idx) + raw
            wire = kernel.encode(stamp, seq, idx, values, little)
            assert wire == expected
            decoded = kernel.decode(wire)
            assert decoded[:3] == (stamp, seq, idx)
            assert struct.pack(order + "4d", *decoded[3]) == raw
            # XCDR1 alignment pad bytes can be unspecified on incoming transports.
            assert kernel.encode(*kernel.decode(wire[:24] + b"\xaa" * 4 + wire[28:]), little) == expected
            count += 1
    for wire in [b"", bytes(59), bytes(61), bytes([0, 3]) + bytes(58), bytes(3) + b"\x10" + bytes(56)]:
        try:
            kernel.decode(wire)
        except ValueError:
            continue
        raise AssertionError("malformed wire accepted")
    return count


def edge_cases(k):
    pos = [(0., 0., .03125, -.0078125)]
    # An opaque packet with a known safe prior brake implies synchronized finite stop.
    commands, alpha, slack = k.filter(pos, pos, [5.], [(1., 0.)], [], (-2, 2, -2, 2), .125, 2., 1., .1)
    assert alpha == 0 and slack < 0
    assert commands == [(-.25, .0625)]
    assert k.schedule([1.] * 64, [1.] * 64, [1.] * 64, 64) == list(range(64))
    assert k.schedule([], [], [], 1) == [] and k.schedule([1.], [1.], [1.], 0) == []
    for fun in [lambda: k.schedule([float("nan")], [1.], [1.]), lambda: k.schedule([1.], [1.], [2.]),
                lambda: k.filter(pos, pos, [-1.], [(1., 0.)], [], (-2, 2, -2, 2), .125, 2., 1., .1)]:
        try: fun()
        except ValueError: continue
        raise AssertionError("invalid numeric input accepted")


def section_sizes():
    if platform.system() == "Darwin":
        report = checked(["size", "-m", LIB], text=True).stdout
        found = re.search(r"Section __text:\s*(\d+)", report)
    else:
        report = checked(["size", "-A", LIB], text=True).stdout
        found = re.search(r"^\.text\s+(\d+)", report, re.M)
    assert found, report
    return int(found[1]), report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--iterations", type=int, default=1000)
    parser.add_argument("--results-dir", type=Path, default=ROOT / "results" / "native")
    parser.add_argument("--timing-context", default=os.environ.get("SAFEAGE_TIMING_CONTEXT", "uncontrolled host workload"))
    args = parser.parse_args()
    # This script is also a standalone entry point from a fresh checkout.
    probe = BUILD / ("heap_probe.dylib" if platform.system() == "Darwin" else "heap_probe.so")
    bench_sources = ["bench.cpp", "safeage_core.cpp", "safeage_services.cpp",
                     "safeage.h", "safeage_services.h", "safeage_core.hpp"]
    if (not BINARY.exists() or not probe.exists() or
            BINARY.stat().st_mtime_ns < max((ROOT / "native" / f).stat().st_mtime_ns for f in bench_sources)
            or probe.stat().st_mtime_ns < (ROOT / "native" / "heap_probe.cpp").stat().st_mtime_ns):
        subprocess.run([sys.executable, str(ROOT / "scripts" / "build_native.py"),
                        "--iterations", str(args.iterations), "--results-dir", str(args.results_dir.resolve())],
                       check=True, env={**os.environ, "SAFEAGE_TIMING_CONTEXT": args.timing_context})
        return
    rng = random.Random(SEED)
    k = Kernel()
    filters = test_filter(k, rng)
    exact = test_exact_controls(k, rng)
    services = test_services(k, rng)
    wire = test_wire(k, rng)
    edge_cases(k)
    darwin = platform.system() == "Darwin"
    env = os.environ.copy()
    env["DYLD_INSERT_LIBRARIES" if darwin else "LD_PRELOAD"] = str(BUILD / ("heap_probe.dylib" if darwin else "heap_probe.so"))
    load_before = os.getloadavg()
    measured_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
    bench = checked([BINARY, str(args.iterations)], text=True, env=env)
    load_after = os.getloadavg()
    cpu = platform.processor() or platform.machine()
    if darwin:
        try:
            raw = checked(["system_profiler", "SPHardwareDataType", "-json"], text=True, timeout=15)
            cpu = json.loads(raw.stdout)["SPHardwareDataType"][0].get("chip_type", cpu)
        except (subprocess.SubprocessError, ValueError, IndexError, KeyError):
            pass
    elif Path("/proc/cpuinfo").exists():
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                cpu = line.partition(":")[2].strip()
                break
    rows = list(csv.DictReader(io.StringIO(bench.stdout)))
    assert [int(r["n"]) for r in rows] == [4, 8, 16, 32, 64]
    assert all(int(r["heap_events"]) == int(r["heap_requested_bytes"]) == 0 for r in rows)
    text_bytes, size_report = section_sizes()
    objects = [BUILD / "safeage.o", BUILD / "safeage_services.o"]
    imports = checked(["nm", "-u", *objects], text=True).stdout.splitlines()
    assert not any(re.search(r"malloc|calloc|realloc|memalign|aligned_alloc|_Zna|_Znw", s) for s in imports)
    result = args.results_dir
    result.mkdir(parents=True, exist_ok=True)
    (result / "benchmark.csv").write_text(bench.stdout)
    validation = dict(os=platform.platform(), architecture=platform.machine(),
                      cpu_model=cpu, logical_cpus=os.cpu_count(), capture_utc=measured_at,
                      timing_context=args.timing_context, load_avg_before=load_before, load_avg_after=load_after,
                      compiler=checked([*shlex.split(os.environ.get("CXX", "c++")), "--version"], text=True).stdout.splitlines()[0],
                      build_inputs=json.loads((BUILD / "library.json").read_text())["inputs"],
                      compile_flags=FLAGS, seed=SEED, text_bytes=text_bytes, linked_library_bytes=LIB.stat().st_size,
                      linked_library_sha256=hashlib.sha256(LIB.read_bytes()).hexdigest(), linked_library_sections=size_report,
                      undefined_kernel_object_symbols=imports, compiler_stack_usage=[row for f in sorted(BUILD.glob("safeage*.su"))
                                           for row in f.read_text().splitlines()],
                      heap_probe="dyld interpose" if darwin else "glibc LD_PRELOAD", positive_control=bench.stderr.strip(),
                      measured_heap_scope="single native thread; one first call plus all timed calls per N",
                      timed_work="0.5 s projected slack to walls, four obstacles and all pairs; age-envelope finite differences and top-1 grant; one encode and decode on ACK; ACK EWMA; per-agent conformal resolve/issue and guard; exact four-vertex all-pair/obstacle/wall filter. Python and network I/O excluded",
                      filter_parity=filters, independent_control_bit_exact=exact, services_parity=services, independent_wire_bit_exact_cases=wire)
    (result / "validation.json").write_text(json.dumps(validation, indent=2) + "\n")
    print(bench.stdout, end="")
    print(f"C++/ctypes bit parity: {filters['cases']} cases, {filters['cpp_ctypes_bit_identical_bytes']} bytes; "
          f"XCDR1 bit parity: {wire} messages; core .text: {text_bytes} bytes")


if __name__ == "__main__":
    main()
