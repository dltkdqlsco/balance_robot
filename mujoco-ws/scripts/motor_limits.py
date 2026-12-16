"""MG4010E-i10 V3 output-side provisional simulation limits, not firmware."""
import math

RATED_TORQUE = 2.5
PEAK_TORQUE = 4.5  # documentation only
RATED_SPEED = 260.0 * 2.0 * math.pi / 60.0
MAX_SPEED = 320.0 * 2.0 * math.pi / 60.0


def limit_motor_torque(requested_torque: float, omega: float) -> float:
    """Limit command; taper motoring torque above rated speed.

    Opposing/braking torque remains bounded by rated torque. This is a
    provisional envelope, not a measured motor curve or hard speed cap.
    """
    if not (math.isfinite(requested_torque) and math.isfinite(omega)):
        return 0.0
    torque = max(-RATED_TORQUE, min(RATED_TORQUE, requested_torque))
    if torque * omega > 0.0:
        scale = max(0.0, min(1.0, (MAX_SPEED - abs(omega)) /
                             (MAX_SPEED - RATED_SPEED)))
        limit = RATED_TORQUE * scale
        torque = max(-limit, min(limit, torque))
    return torque
