"""Show what the ToF hazard layer sees, zone by zone (read-only, works on a running stack).

  ros2 run vl53l5cx_ros tof_debug                        # live view, 2 Hz
  ros2 run vl53l5cx_ros tof_debug --note "box at 15 cm"  # + a label in the output to paste
  ros2 run vl53l5cx_ros tof_debug --count 3              # stop after 3 prints
  ros2 run vl53l5cx_ros tof_debug --geometry --box 0.06  # which rows see a 6 cm box, blind zone

Each cell: class, x forward from base_link (cm) / z above the floor (cm). Row 0 = top, left = left.
  F floor   O obstacle   C cliff   . something else (above the floor, out of the stop distance)
  -- no return   C-- no return where floor is expected (counts as cliff)
Classes and flags come from the running tof_hazard_node; x and z use the same geometry and the
same calibration file.
"""
import argparse
import math
import os
import time

import numpy as np
import yaml

from .geometry import TofGeometry
from .hazard import CLIFF, DEFAULTS, OBSTACLE, load_calibration, stop_gap


def load_params():
    """Settings as tof_hazard_node starts with them: vl53l5cx.yaml, then the calibration file."""
    from ament_index_python.packages import get_package_share_directory
    cfg = os.path.join(get_package_share_directory('vl53l5cx_ros'), 'config', 'vl53l5cx.yaml')
    with open(cfg) as f:
        c = yaml.safe_load(f)['tof_hazard_node']['ros__parameters']
    p = {k: c.get(k, d) for k, d in DEFAULTS.items()}
    if c.get('use_calibration', True):
        load_calibration(c.get('calibration_file', '~/.ros/vl53l5cx_floor.yaml'), p)
    return p


def make_geometry(p, n=8):
    return TofGeometry(n, p['mount_height_m'], p['tilt_down_deg'], p['range_model'], p['fov_deg'],
                       p['mount_x_m'], p['mount_y_m'], p['roll_deg'])


def geometry_report(p, box_h, gaps=(0.30, 0.20, 0.15, 0.10, 0.05)):
    """Where each row's centre meets the front face of a box, and what is too low to be seen."""
    g = make_geometry(p)
    n, edge, h = g.n, p['front_edge_x_m'], g.h
    slope = g.ray[..., 2] / g.ray[..., 0]            # height change per metre forward
    out = [f'Sensor {h * 100:.1f} cm high, {g.tilt_deg:.1f} deg down, roll {g.roll_deg:.1f} deg, '
           f'{edge * 100:.1f} cm behind the front edge. Box {box_h * 100:.0f} cm tall.',
           f'{"gap to front edge":>18} | rows that hit the box face: height on it, left..right (cm)'
           f' | zones above {p["obstacle_min_height"] * 100:.0f} cm']
    for gap in gaps:
        z = h + (gap + edge) * slope
        hit = (z > 0) & (z < box_h)
        rows = [f'r{r} {z[r, 0] * 100:.1f}..{z[r, -1] * 100:.1f}' + ('' if hit[r].all() else ' (part)')
                for r in range(n) if hit[r].any()]
        k = int((hit & (z > p['obstacle_min_height'])).sum())
        out.append(f'{gap * 100:>15.0f} cm | ' + (', '.join(rows) or 'none') + f' | {k}')
    # lowest line of sight = bottom edge of the bottom row
    low = math.radians(g.tilt_deg + g.fov / 2.0)
    hit_floor = h / math.tan(low)
    out.append(f'Blind zone: floor closer than {(hit_floor - edge) * 100:.0f} cm to the front edge is '
               'below the view. Lowest height visible there:')
    out.append('  ' + ', '.join(f'{gap * 100:.0f} cm gap: {max(0.0, h - (gap + edge) * math.tan(low)) * 100:.1f} cm'
                                for gap in (0.10, 0.08, 0.05, 0.03, 0.0)))
    out.append('Stop distance from the front edge: ' +
               ', '.join(f'{stop_gap(p, v) * 100:.0f} cm at {v:.1f} m/s' for v in (0.2, 0.3, 0.5, 0.7)))
    return '\n'.join(out)


def cell(c, x, z, min_h):
    if not np.isfinite(x):
        return 'C--' if c == CLIFF else '--'
    k = 'O' if c == OBSTACLE else 'C' if c == CLIFF else 'F' if abs(z) <= min_h else '.'
    return f'{k}{x * 100:.0f}/{z * 100:.1f}'


def frame_report(dist_mm, cls, p, geo, obstacle, cliff, stop, note=''):
    r = np.where(dist_mm > 0, dist_mm / 1000.0, np.nan)
    pts = geo.points(r)
    front = p['mount_x_m'] + p['front_edge_x_m']
    with np.errstate(invalid='ignore'):
        tall = (pts[..., 2] > p['obstacle_min_height']) & (pts[..., 2] < p['obstacle_max_height'])
    near = f'{(pts[..., 0][tall].min() - front) * 100:.1f} cm' if tall.any() else 'none'
    yn = {True: 'YES', False: 'no', None: '?'}
    head = (f'{time.strftime("%H:%M:%S")} {note}  obstacle: {yn[obstacle]}  cliff: {yn[cliff]}  '
            f'nearest gap to front edge: {near}  stop distance: '
            f'{"?" if stop is None else f"{stop * 100:.1f} cm"}')
    rows = [f'r{i} ' + ' '.join(f'{cell(cls[i, j], pts[i, j, 0], pts[i, j, 2], p["obstacle_min_height"]):>10}'
                                for j in range(geo.n)) for i in range(geo.n)]
    return '\n'.join([head] + rows)


def main(args=None):
    import rclpy
    from rclpy.utilities import remove_ros_args
    from std_msgs.msg import Bool, Float32, Int8MultiArray, Int16MultiArray
    import sys
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--geometry', action='store_true', help='print the row/box table and exit')
    ap.add_argument('--box', type=float, default=0.06, help='box height in metres (default 0.06)')
    ap.add_argument('--rate', type=float, default=2.0)
    ap.add_argument('--count', type=int, default=0, help='stop after this many prints (0 = never)')
    ap.add_argument('--note', default='')
    a = ap.parse_args(remove_ros_args(sys.argv if args is None else args)[1:])
    p = load_params()
    print(geometry_report(p, a.box), flush=True)
    if a.geometry:
        return

    rclpy.init()
    node = rclpy.create_node('tof_debug')
    s = {'dist': None, 'cls': None, 'obst': None, 'cliff': None, 'stop': None}

    def grid(key):
        def cb(m):
            s[key] = np.array(m.data).reshape(m.layout.dim[0].size, -1)
        return cb
    node.create_subscription(Int16MultiArray, 'tof/distance_mm', grid('dist'), 10)
    node.create_subscription(Int8MultiArray, 'tof/zone_class', grid('cls'), 10)
    node.create_subscription(Bool, 'tof/obstacle_detected', lambda m: s.update(obst=m.data), 10)
    node.create_subscription(Bool, 'tof/cliff_detected', lambda m: s.update(cliff=m.data), 10)
    node.create_subscription(Float32, 'tof/stop_distance', lambda m: s.update(stop=m.data), 10)
    geo, shown, due = None, 0, time.monotonic() + 1.0
    try:
        while rclpy.ok() and (a.count == 0 or shown < a.count):
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() < due:
                continue
            due = time.monotonic() + 1.0 / a.rate
            if s['dist'] is None or s['cls'] is None:
                print('waiting for tof/distance_mm and tof/zone_class - is the stack running '
                      'with the ToF on?', flush=True)
                due += 2.0
                continue
            if geo is None or geo.n != len(s['dist']):
                geo = make_geometry(p, len(s['dist']))
            print('\n' + frame_report(s['dist'], s['cls'], p, geo, s['obst'], s['cliff'],
                                      s['stop'], a.note), flush=True)
            s['dist'] = None          # a stopped sensor must not look like a live one
            shown += 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
