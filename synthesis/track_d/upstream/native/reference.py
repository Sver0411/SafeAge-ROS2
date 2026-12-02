"""Independent mathematical reference using arbitrary-precision integers."""
from math import isqrt

INF = 2**32 - 1


def estimate(scores, forecast, rho, hard):
    ordered = sorted(scores[-16:], reverse=True)
    n = len(ordered)
    if n == 0:
        return INF, INF, hard
    rank = (3 * (n + 1) + 3) // 4
    q = ordered[n - rank] if rank <= n else INF
    n_full, n_partial = divmod(n, 4)
    weight = 4 * sum(ordered[:n_full]) + n_partial * ordered[n_full]
    tail = min(INF, (weight + n - 1) // n + 4 * rho)
    return q, tail, min(hard, forecast + max(q, tail))


def permits(dx, dy, ux, uy, vpeer, age, dt, clearance):
    length = isqrt(dx * dx + dy * dy)
    required = clearance + (vpeer * age + 999) // 1000 + (vpeer * dt + 999) // 1000
    projection = min(0, dx * ux + dy * uy)
    return length > 0 and length >= required and 1000 * length * (length-required) + dt * projection >= 0


def schedule(queues, progress, service, v):
    return max(range(len(queues)), key=lambda i: v * progress[i] + queues[i] * service[i])


def queue_next(q, cost, target):
    return max(0, q + cost - target)
