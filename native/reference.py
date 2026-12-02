"""Scalar Python evaluation in the published binary64 operation order.

The independent geometric oracle in scripts/check_native.py instead constructs
positions by direct integration. This scalar version shares only the platform
libm hypot primitive with C++, for exact comparisons across language bindings.
"""
import ctypes as C
import ctypes.util
import math

_hypot = C.CDLL(C.util.find_library("m") or None).hypot
_hypot.argtypes = [C.c_double, C.c_double]
_hypot.restype = C.c_double


def _unit(x, y):
    mag = _hypot(x, y)
    return (x / mag, y / mag) if mag else (1., 0.)


def _limit(x, y, cap):
    mag = _hypot(x, y)
    if mag > cap:
        scale = cap / mag
        return x * scale, y * scale
    return x, y


def ordered_filter(live, samples, ages, desired, obstacles, cfg, guards, errors):
    xmin, xmax, ymin, ymax, dt, accel, speed, radius, clearance = cfg
    tau = max(dt, speed / accel)
    tail = tau - dt / 2
    nominal, centers, points = [], [], []
    for s, v, age, u in zip(samples, live, ages, desired):
        ux, uy = _limit(*u, accel)
        nx, ny = v[2] + dt * ux, v[3] + dt * uy
        if _hypot(nx, ny) > speed:
            nx, ny = _limit(nx, ny, speed)
            ux, uy = (nx - v[2]) / dt, (ny - v[3]) / dt
        nominal.append((ux, uy))
        cx, cy = s[0] + age * s[2], s[1] + age * s[3]
        centers.append((cx, cy))
        row = []
        for c, q in zip((0., dt / 2, dt, dt + tail), (0., 0., dt * dt / 2, dt * tau)):
            gain = q / tau
            gamma = c - gain
            row.append((cx + gamma * s[2], cy + gamma * s[3],
                        gain * s[2] + q * ux, gain * s[3] + q * uy, gamma, gain))
        points.append(row)

    def bounds(i, normal):
        nx, ny = normal
        q = nx * samples[i][2] + ny * samples[i][3]
        cap = max(0., speed + q)
        high = ages[i] + errors[i]
        extra = max(0., guards[i] - high)
        pairs = []
        for r in (max(0., ages[i] - errors[i]), high):
            t = r + extra
            ramp = min(t, cap / accel)
            area = (.5 * accel * ramp) * ramp + cap * (t - ramp)
            pairs.append(((ages[i] - r) * q + area, min(accel * t, cap)))
        return pairs

    min_brake = min_full = math.inf
    low, high = 0., 1.
    switches = 0
    def row(i, j, normal, origin, protected):
        nonlocal low, high, min_brake, min_full, switches
        nx, ny = normal
        left = bounds(i, normal)
        right = [(0., 0.)] if j is None else bounds(j, (-nx, -ny))
        for k, (x0, y0, dx, dy, gamma, gain) in enumerate(points[i]):
            x, y = x0 - origin[0], y0 - origin[1]
            if j is not None:
                xj, yj, dxj, dyj = points[j][k][:4]
                x -= xj
                y -= yj
                dx -= dxj
                dy -= dyj
            base_geom = nx * x + ny * y - protected
            slope_geom = nx * dx + ny * dy
            # Drop dominated endpoint lines before rounding minima, mirroring
            # the exactly equivalent real-arithmetic redundancy elimination.
            def active(endpoints):
                nonlocal switches
                def worst(eta):
                    return max(range(len(endpoints)),
                               key=lambda t: endpoints[t][0] + eta * endpoints[t][1])
                indices = {worst(gamma), worst(gamma + gain)}
                switches += int(len(indices) == 2)
                return [endpoints[t] for t in sorted(indices)]
            lrows, rrows = active(left), active(right)
            for pi, vi in lrows:
                for pj, vj in rrows:
                    base = base_geom - (pi + gamma * vi) - (pj + gamma * vj)
                    slope = slope_geom - gain * (vi + vj)
                    upper = base + slope
                    min_brake = min(min_brake, base)
                    min_full = min(min_full, upper)
                    if upper < 0 and base < 0:
                        low, high = 1., 0.
                    elif upper < 0:
                        high = min(high, base / -slope)
                    elif base < 0:
                        low = max(low, -base / slope)

    protected = radius + clearance
    for i, (x, y) in enumerate(centers):
        for normal, origin in (((1., 0.), (xmin, 0.)), ((-1., 0.), (xmax, 0.)),
                               ((0., 1.), (0., ymin)), ((0., -1.), (0., ymax))):
            row(i, None, normal, origin, protected)
        for ox, oy, rad in obstacles:
            row(i, None, _unit(x - ox, y - oy), (ox, oy), protected + rad)
        for j in range(i):
            xx, yy = centers[j]
            row(i, j, _unit(x - xx, y - yy), (0., 0.), protected + radius)
    alpha = 0. if low > high else high
    final = alpha == 0 and all(_hypot(v[2], v[3]) <= accel * dt for v in live)
    brake = -(1 - alpha) / (dt if final else tau)
    cmd = [(brake * v[2] + alpha * u[0], brake * v[3] + alpha * u[1])
           for v, u in zip(live, nominal)]
    return cmd, alpha, min_brake if alpha == 0 else min_full if alpha == 1 else 0., switches
