"""Measured longitudinal response of the CARLA ego (vehicle.lincoln.mkz_2020, CARLA 0.9.15).

Source: scripts/calib_longitudinal.py, 11/05 (Town10 spawn 10 straight, Δt 0.05 s, substeps 0.01 s),
~/pp_runs/calib_long/summary.csv. Values are a_mean (m/s^2) over 0.2..1.0 s after a fixed command,
starting from a held speed v0. They include the automatic gearbox (throttle <= 0.3 at 5.5..8.3 m/s
downshifts 2 -> 1, which is most of the strong 'coasting' deceleration).

Findings that drive the controller design:
  * coasting (throttle 0) already decelerates 1.8 (3 m/s) .. 4.7 (8.3 m/s) m/s^2, so normal and
    MRM stops (<= 3 m/s^2) need no brake above walking speed: deceleration is made by lowering
    the throttle (engine braking);
  * any brake > 0 is close to on/off: brake 0.02 already gives -9.5 (mean) / -21 (peak) m/s^2 at
    8.3 m/s and -4.6 at 3 m/s, so the brake is only used to finish a stop at low speed, to hold,
    and in emergencies.
"""

SPEEDS = (3.0, 5.5, 8.3)
THROTTLES = (0.0, 0.1, 0.2, 0.3, 0.4, 0.6)
# a_mean[speed][throttle]
A_THROTTLE = (
    (-1.81, -1.73, -1.29, -0.67, 0.19, 2.31),
    (-4.08, -3.29, -2.45, -0.87, -0.26, 1.75),
    (-4.72, -3.24, -2.17, -1.39, -0.48, 1.75),
)
BRAKES = (0.02, 0.05, 0.1, 0.2, 0.3, 0.5, 1.0)
A_BRAKE = (
    (-4.61, -4.98, -4.95, -5.95, -6.59, -8.53, -12.38),
    (-18.98, -16.55, -16.54, -19.11, -18.95, -22.34, -21.48),
    (-9.52, -10.08, -10.06, -10.68, -11.36, -13.15, -15.62),
)


def _interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0] + (x - xs[0]) * (ys[1] - ys[0]) / (xs[1] - xs[0]) if x < xs[0] else ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + t * (ys[i] - ys[i - 1])
    # linear extrapolation past the last point (throttle 0.6 -> 1.0)
    return ys[-1] + (x - xs[-1]) * (ys[-1] - ys[-2]) / (xs[-1] - xs[-2])


def _row(table, v):
    """Table row interpolated in speed (clamped to the measured speeds)."""
    v = min(max(v, SPEEDS[0]), SPEEDS[-1])
    for i in range(1, len(SPEEDS)):
        if v <= SPEEDS[i]:
            t = (v - SPEEDS[i - 1]) / (SPEEDS[i] - SPEEDS[i - 1])
            return [a + t * (b - a) for a, b in zip(table[i - 1], table[i])]
    return list(table[-1])


def accel_throttle(throttle, v):
    """Expected acceleration (m/s^2) for a throttle (no brake) at speed v."""
    return _interp(min(max(throttle, 0.0), 1.0), THROTTLES, _row(A_THROTTLE, v))


def coast_accel(v):
    """Acceleration with throttle 0 and brake 0 (negative)."""
    return accel_throttle(0.0, v)


def throttle_for(a_des, v):
    """Throttle that gives a_des at speed v (0 if a_des is at or below coasting). Monotone inverse."""
    row = _row(A_THROTTLE, v)
    if a_des <= row[0]:
        return 0.0
    for i in range(1, len(THROTTLES)):
        if a_des <= row[i]:
            t = (a_des - row[i - 1]) / max(1e-6, row[i] - row[i - 1])
            return THROTTLES[i - 1] + t * (THROTTLES[i] - THROTTLES[i - 1])
    slope = (THROTTLES[-1] - THROTTLES[-2]) / max(1e-6, row[-1] - row[-2])
    return min(1.0, THROTTLES[-1] + (a_des - row[-1]) * slope)


def accel_brake(brake, v):
    """Expected acceleration for a brake value > 0 (throttle 0) at speed v (offline model only)."""
    return _interp(min(max(brake, BRAKES[0]), 1.0), BRAKES, _row(A_BRAKE, v))
