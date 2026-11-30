"""Pure velocity limits; no ROS process or simulator required."""

import math


def limit_command(v, w, forward_limit=0.30, reverse_limit=0.15,
                  minimum_turning_radius=0.60):
    """Return feasible (linear.x, angular.z), or stop for invalid input.

    If speed is saturated, scale yaw rate equally to preserve curvature before
    applying the minimum-radius constraint. Pure rotation becomes a stop.
    """
    if not all(math.isfinite(x) and x > 0 for x in
               (forward_limit, reverse_limit, minimum_turning_radius)):
        raise ValueError('Velocity limits and turning radius must be finite and positive')
    if not math.isfinite(v) or not math.isfinite(w) or v == 0.0:
        return 0.0, 0.0
    limited_v = min(forward_limit, max(-reverse_limit, v))
    limited_w = w * (limited_v / v)
    max_yaw_rate = abs(limited_v) / minimum_turning_radius
    return limited_v, min(max_yaw_rate, max(-max_yaw_rate, limited_w))


def fresh_command(command, received_at, now, timeout):
    """Reject absent, stale or inconsistent monotonic timestamps."""
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('Timeout must be finite and positive')
    if received_at is None:
        return 0.0, 0.0
    age = now - received_at
    if not math.isfinite(age) or age < 0 or age >= timeout:
        return 0.0, 0.0
    return command
