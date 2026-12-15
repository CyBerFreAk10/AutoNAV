"""Obstacle / cliff decisions for the VL53L5CX, without ROS (used by hazard_node and tof_debug).

Distances called "gap" are measured forward from the rover's FRONT EDGE, which is
front_edge_x_m ahead of the sensor.
"""
import os

import numpy as np
import yaml

CLEAR, OBSTACLE, CLIFF, UNKNOWN = 0, 1, 2, -1

# The parameters of tof_hazard_node that decide what is a hazard, with their defaults.
DEFAULTS = {
    'mount_height_m': 0.10, 'tilt_down_deg': 20.0, 'roll_deg': 0.0, 'range_model': 'radial',
    'fov_deg': 45.0, 'mount_x_m': 0.0, 'mount_y_m': 0.0, 'front_edge_x_m': 0.0,
    'obstacle_min_height': 0.03, 'obstacle_max_height': 0.50, 'obstacle_max_distance': 0.0,
    'obstacle_safety_margin': 0.03, 'obstacle_latency_s': 0.15, 'obstacle_brake_decel': 1.5,
    'obstacle_speed_mps': 0.2, 'obstacle_max_speed_mps': 1.0,
    'cliff_min_drop': 0.04, 'cliff_max_floor_range': 0.80, 'invalid_is_cliff': True,
}


def load_calibration(path, p):
    """Overwrite the mounting numbers in dict p with a saved floor calibration. True if found."""
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return False
    with open(path) as f:
        c = yaml.safe_load(f) or {}
    for k in ('mount_height_m', 'tilt_down_deg', 'roll_deg'):
        p[k] = float(c.get(k, p[k]))
    p['range_model'] = c.get('range_model', p['range_model'])
    return True


def stop_gap(p, speed=None):
    """Gap at which an obstacle must trigger so the rover halts obstacle_safety_margin short:
    margin + travel before the motors stop + braking. speed None = not measured."""
    v = p['obstacle_speed_mps']
    if speed is not None and np.isfinite(speed):
        v = max(v, min(speed, p['obstacle_max_speed_mps']))   # the cap ignores odometry glitches
    d = (p['obstacle_safety_margin'] + v * p['obstacle_latency_s']
         + v * v / (2.0 * p['obstacle_brake_decel']))
    return max(d, p['obstacle_max_distance'])


def classify(r, geo, p, max_gap):
    """r: (n, n) metres, NaN = no return. Returns (class grid, points, gap per zone)."""
    pts = geo.points(r)
    valid = np.isfinite(r)
    z = pts[..., 2]
    gap = pts[..., 0] - (p['mount_x_m'] + p['front_edge_x_m'])
    floor_expected = geo.floor_range < p['cliff_max_floor_range']
    with np.errstate(invalid='ignore'):
        obst = (valid & (z > p['obstacle_min_height']) & (z < p['obstacle_max_height'])
                & (gap < max_gap))
        cliff = valid & (z < -p['cliff_min_drop']) & floor_expected
    if p['invalid_is_cliff']:
        cliff |= ~valid & floor_expected
    cls = np.full(r.shape, UNKNOWN, dtype=np.int8)
    cls[valid] = CLEAR
    cls[cliff] = CLIFF
    cls[obst] = OBSTACLE
    return cls, pts, gap


class ObstacleFlag:
    """On at the first raw frame with enough obstacle zones. Off only after `frames` consecutive
    filtered frames without one, so a held drive key cannot restart the rover on a single dropout.

    The gap that triggered it stays in force until then: the trigger gap shrinks when the rover
    stops, and without this the flag would clear and forward would be allowed again."""

    def __init__(self, min_zones, frames):
        self.min_zones, self.frames = min_zones, max(1, frames)
        self.state, self.count, self.held_gap = False, 0, 0.0

    def max_gap(self, gap_now):
        # 2 cm extra while on, so range noise at the edge does not make it flicker
        return max(gap_now, self.held_gap + 0.02) if self.state else gap_now

    def update(self, raw_zones, filtered_zones, gap_now):
        if raw_zones >= self.min_zones:
            if not self.state:
                self.held_gap = gap_now
            self.state, self.count = True, 0
        elif self.state:
            self.count = self.count + 1 if filtered_zones < self.min_zones else 0
            if self.count >= self.frames:
                self.state, self.count, self.held_gap = False, 0, 0.0
        return self.state
