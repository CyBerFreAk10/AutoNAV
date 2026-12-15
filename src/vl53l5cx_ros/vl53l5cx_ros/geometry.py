"""Mounting geometry for a downward-tilted VL53L5CX.

Frames: base frame x forward, y left, z up, z = 0 on the floor.
Zone (r, c): row 0 = TOP of the scene, col 0 = LEFT (after the driver's flip settings).
tilt_down_deg: angle of the sensor's optical axis BELOW horizontal
               (0 = looking straight ahead, 90 = looking straight down).
roll_deg:      rotation about the optical axis, positive = the sensor's LEFT side higher
               (the right-hand zones then see the floor nearer than the left-hand ones).
range_model:   'radial'        -> reported distance is along each zone's ray
               'perpendicular' -> reported distance is along the optical axis
"""
import math

import numpy as np


def zone_rays(n, fov_deg=45.0):
    """Per-zone ray directions in the (untilted) sensor frame, shape (n, n, 3).
    Returns (unit, pinhole) where pinhole has x == 1."""
    step = math.radians(fov_deg) / n
    idx = (n - 1) / 2.0 - np.arange(n)
    elev = idx[:, None] * step * np.ones((1, n))   # + up (row 0 top)
    azim = np.ones((n, 1)) * idx[None, :] * step   # + left (col 0 left)
    pin = np.stack([np.ones((n, n)), np.tan(azim), np.tan(elev)], axis=-1)
    unit = pin / np.linalg.norm(pin, axis=-1, keepdims=True)
    return unit, pin


def tilt(v, tilt_down_rad, roll_rad=0.0):
    """Rotate sensor-frame vectors: roll about the optical axis, then point the axis
    tilt_down below horizontal."""
    if roll_rad:
        c, s = math.cos(roll_rad), math.sin(roll_rad)
        x, y, z = v[..., 0], v[..., 1], v[..., 2]
        v = np.stack([x, y * c - z * s, y * s + z * c], axis=-1)
    c, s = math.cos(tilt_down_rad), math.sin(tilt_down_rad)
    x, y, z = v[..., 0], v[..., 1], v[..., 2]
    return np.stack([x * c + z * s, y, -x * s + z * c], axis=-1)


class TofGeometry:
    def __init__(self, n, height_m, tilt_down_deg, range_model='radial',
                 fov_deg=45.0, x_offset_m=0.0, y_offset_m=0.0, roll_deg=0.0):
        self.n = n
        self.h = height_m
        self.tilt_deg = tilt_down_deg
        self.roll_deg = roll_deg
        self.fov = fov_deg
        self.model = range_model
        self.offset = np.array([x_offset_m, y_offset_m, height_m])
        unit, pin = zone_rays(n, fov_deg)
        base = unit if range_model == 'radial' else pin
        # Point (base frame) = offset + range * ray
        t, rl = math.radians(tilt_down_deg), math.radians(roll_deg)
        self.ray = tilt(base, t, rl)
        self.unit_ray = tilt(unit, t, rl)
        down = -self.ray[..., 2]
        with np.errstate(divide='ignore'):
            # Range at which each zone would hit a flat floor (inf if it looks above horizon).
            self.floor_range = np.where(down > 1e-3, height_m / np.maximum(down, 1e-9), np.inf)

    def points(self, ranges_m):
        """ranges_m: (n, n) metres (NaN = invalid) -> (n, n, 3) base-frame points."""
        return self.offset + ranges_m[..., None] * self.ray

    def floor_points(self):
        r = np.where(np.isfinite(self.floor_range), self.floor_range, np.nan)
        return self.points(r)

    def describe(self, max_range_m=3.0):
        fp = self.floor_points()
        lines = [f'height {self.h:.3f} m, tilt {self.tilt_deg:.1f} deg below horizontal, '
                 f'roll {self.roll_deg:.1f} deg, {self.model} ranges']
        for r in range(self.n):
            fr = self.floor_range[r, self.n // 2]
            if not np.isfinite(fr) or fr > max_range_m:
                lines.append(f'  row {r}: looks above the floor / beyond {max_range_m} m '
                             f'-> obstacle zone only')
            else:
                xs = fp[r, :, 0]
                ys = fp[r, :, 1]
                lines.append(f'  row {r}: hits floor {xs.min():.2f}-{xs.max():.2f} m ahead, '
                             f'width {ys.max() - ys.min():.2f} m (range {fr:.2f} m)')
        return '\n'.join(lines)


def _floor_heights(ranges_m, base, tilt_deg, roll_deg):
    """Sensor height implied by each zone if it saw flat floor (NaN where it cannot)."""
    down = -tilt(base, math.radians(tilt_deg), math.radians(roll_deg))[..., 2]
    with np.errstate(invalid='ignore'):
        return np.where(np.isfinite(ranges_m) & (down > 0.05), ranges_m * down, np.nan)


def _score(h_i, tol):
    """Largest group of zones that agree on one height within +-tol (relative); walls and
    objects in view fall outside. Returns (cost, zones, residual, height, mask).
    The cost is each zone's squared error, capped at 1 for zones outside: a tight fit beats a
    loose one that merely drags a few more zones in."""
    v = np.sort(h_i[np.isfinite(h_i)])
    if len(v) == 0:
        return np.inf, 0, 1.0, 0.0, None
    hi = np.searchsorted(v, v * (1 + 2 * tol), side='right')   # window [v, v(1+2tol)]
    i = int(np.argmax(hi - np.arange(len(v))))
    h = float(np.median(v[i:hi[i]]))
    m = np.isfinite(h_i) & (np.abs(h_i - h) <= tol * h)
    if h <= 0.005 or m.sum() == 0:
        return np.inf, 0, 1.0, h, None
    err = np.abs(h_i[m] - h) / h
    cost = float(np.sum((err / tol) ** 2)) + h_i.size - int(m.sum())
    return cost, int(m.sum()), float(np.median(err)), h, m


def fit_floor(ranges_m, n, fov_deg=45.0, fit_roll=True, min_zones=12, tol=0.08):
    """Fit mounting height, tilt and roll from one frame (n x n, NaN invalid) that shows
    flat floor. Zones that do not agree with the floor (walls, furniture far away) are left
    out, so the floor does not need to fill the whole view.

    Returns a list of dicts, best first: residual, height, tilt_deg, roll_deg, model,
    zones (used), mask (n x n bool of the zones used)."""
    unit, pin = zone_rays(n, fov_deg)
    rolls = np.arange(-15.0, 15.01, 1.0) if fit_roll else np.array([0.0])
    results = []
    for model, base in (('radial', unit), ('perpendicular', pin)):
        def best_of(tilts, rls):
            best = None
            for t in tilts:
                for rl in rls:
                    cost, k, res, h, m = _score(_floor_heights(ranges_m, base, t, rl), tol)
                    if k < min_zones:
                        continue
                    if best is None or cost < best[0]:
                        best = (cost, res, h, float(t), float(rl), k, m)
            return best
        b = best_of(np.arange(0.0, 90.01, 1.0), rolls)
        if b is None:
            continue
        # refine around the coarse answer
        rr = np.arange(b[4] - 1.0, b[4] + 1.01, 0.1) if fit_roll else np.array([0.0])
        b = best_of(np.arange(max(0.0, b[3] - 1.0), b[3] + 1.01, 0.1), rr) or b
        results.append(dict(residual=b[1], height=b[2], tilt_deg=round(b[3], 2),
                            roll_deg=round(b[4], 2), model=model, zones=b[5], mask=b[6],
                            cost=b[0]))
    return sorted(results, key=lambda f: f['cost'])
