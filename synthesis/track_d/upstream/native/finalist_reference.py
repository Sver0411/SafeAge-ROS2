"""Unbounded-integer oracle for a forward route with a constant brake."""
from native.reference import schedule as grant


def stopping_mm(v0, v1, dt_ms, brake):
    """Conservative terminal position over a held linear-speed ramp and full stop."""
    if min(v0, v1) < 0 or not dt_ms > 0 or not brake > 0:
        raise ValueError('forward speeds and positive time/deceleration required')
    numer = (v0 + v1) * dt_ms * brake + 1000 * v1 * v1
    denom = 2000 * brake
    return (numer + denom - 1) // denom


def outward_support_mm(v, age_ms, accel):
    """Upper distance from an observed forward speed in the bounded-acceleration model."""
    if min(v, age_ms, accel) < 0:
        raise ValueError('negative speed, age or acceleration')
    numer = 2000 * v * age_ms + accel * age_ms * age_ms
    return (numer + 1999999) // 2000000
