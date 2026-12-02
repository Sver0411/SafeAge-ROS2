"""Physical headroom for the critically damped reference tracker in Theorem 1."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class TrackingEnvelope:
    position_radius: float
    velocity_radius: float
    reference_speed: float
    reference_accel: float
    reference_clearance: float


def tracking_envelope(speed_limit, actuator_limit, physical_clearance, disturbance, omega):
    """Return conservative native-filter parameters, in SI units.

    The inner tracking servo executes continuously, starts on its reference,
    and sends reference states to the certificate. Pass the three reference
    values to sa_filter. This helper sizes the tube; feedback runs onboard.
    """
    if not all(math.isfinite(x) for x in
               (speed_limit, actuator_limit, physical_clearance, disturbance, omega)):
        raise ValueError("finite plant parameters required")
    if min(speed_limit, actuator_limit, omega) <= 0 or min(physical_clearance, disturbance) < 0:
        raise ValueError("invalid physical limits")
    position = disturbance / omega**2
    velocity = 2 * disturbance / (math.e * omega)
    speed = speed_limit - velocity
    accel = actuator_limit - (1 + 4/math.e) * disturbance
    if min(speed, accel) <= 0:
        raise ValueError("insufficient tracking headroom")
    return TrackingEnvelope(position, velocity, speed, accel, physical_clearance + 2*position)
