"""A point-mass test car for driveability: the fastest speed profile
round the lap within lateral, braking and traction limits, with the grip
the road's vertical curvature leaves (a crest unloads the car, a
compression loads it) and the speed at which a crest would lift it off.

It is a geometric check, not the sim's vehicle dynamics: `sim-check`
runs apex-sim's own robot laps on the exported track for that.
"""

import numpy as np

G = 9.81


def vertical_curvature(z, ds):
    dz = (np.roll(z, -1) - np.roll(z, 1)) / (2 * ds)
    d2z = (np.roll(z, -1) - 2 * z + np.roll(z, 1)) / ds ** 2
    return d2z / (1 + dz ** 2) ** 1.5, dz


def speed_profile(kappa, z, ds, vehicle):
    """Speeds [m/s] per station of a closed lap, and facts about it."""
    mu = float(vehicle.get("lat_accel_g", 1.7))
    brake = float(vehicle.get("brake_g", 1.5)) * G
    accel = float(vehicle.get("accel_g", 0.55)) * G
    vmax = float(vehicle.get("top_speed_kph", 285.0)) / 3.6
    kv, grade = vertical_curvature(z, ds)
    k = np.abs(kappa)
    # v^2 |k| = mu (g cos + v^2 kv)  ->  v^2 = mu g / (|k| - mu kv)
    den = k - mu * kv
    with np.errstate(divide="ignore", invalid="ignore"):
        v_corner = np.where(den > 1e-9, np.sqrt(mu * G / den), vmax)
    v = np.minimum(v_corner, vmax)
    n = len(v)
    # Forward (traction, drag-limited) and backward (braking) passes, twice
    # round so the closed lap's start does not matter.
    for _ in range(2):
        for i in range(1, 2 * n):
            a, b = (i - 1) % n, i % n
            g_along = -G * grade[a]
            acc = accel * max(0.0, 1 - (v[a] / vmax) ** 2) + g_along
            v[b] = min(v[b], np.sqrt(max(v[a] ** 2 + 2 * acc * ds, 0.0)))
        for i in range(2 * n - 1, 0, -1):
            a, b = i % n, (i - 1) % n
            dec = brake + G * grade[b]
            v[b] = min(v[b], np.sqrt(max(v[a] ** 2 + 2 * max(dec, 0.5) * ds, 0.0)))
    lap = float(np.sum(ds / np.maximum(v, 0.1)))
    with np.errstate(divide="ignore"):
        liftoff = np.where(kv < -1e-6, np.sqrt(G / np.maximum(-kv, 1e-12)), np.inf)
    margin = liftoff / np.maximum(v, 0.1)
    i = int(np.argmin(margin))
    return v, {"lap_time_s": round(lap, 2), "v_min_kph": round(float(v.min() * 3.6), 1), "v_max_kph": round(float(v.max() * 3.6), 1),
               "v_mean_kph": round(float(np.mean(v) * 3.6), 1), "liftoff_margin": round(float(margin[i]), 2),
               "liftoff_at_s": round(float(i * ds), 1), "max_vertical_curvature": round(float(np.max(np.abs(kv))), 5)}
