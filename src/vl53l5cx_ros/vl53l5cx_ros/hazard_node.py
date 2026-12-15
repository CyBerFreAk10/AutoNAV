"""Obstacle + cliff detection from a downward-tilted VL53L5CX.

Every valid zone is turned into a 3D point in the robot base frame (floor = z 0):
  point higher than obstacle_min_height and closer than the stop distance      -> OBSTACLE
  point lower than -cliff_min_drop (ray went past an edge)                     -> CLIFF
  zone should see floor within cliff_max_floor_range but returns nothing        -> CLIFF
                                                                    (if invalid_is_cliff)
The stop distance is measured from the rover's front edge and grows with speed:
  safety margin + speed x latency + braking distance   (see hazard.py)
Obstacles trigger on the raw frame; the per-zone median and the debounce only delay clearing
them, and still apply in full to cliffs.

Subscribes  tof/distance_mm (Int16MultiArray, -1 = invalid)
            <speed_topic>   (nav_msgs/Odometry, forward speed; optional)
Publishes   tof/obstacle_detected (Bool)   tof/cliff_detected (Bool)
            tof/nearest_obstacle  (Float32, m ahead of base frame origin, inf = none)
            tof/zone_class (Int8MultiArray: 0 clear, 1 obstacle, 2 cliff, -1 unknown)
            tof/stop_distance (Float32, m ahead of the front edge, as used right now)
            tof/hazard_event  (String, JSON: every trigger, and the gap left 1 s after an
                               obstacle trigger; only with log_triggers)
            tof/points  (PointCloud2, all valid points, base frame)
            tof/hazard_points (PointCloud2, obstacles + cliff markers, for a Nav2 costmap)
Service     tof/calibrate_floor (std_srvs/Trigger): with the robot on flat, clear floor,
            measures the real mounting height + tilt and saves them.
"""
import json
import math
import os
import threading
import time
import warnings
from collections import deque

import numpy as np
import rclpy
import yaml
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, Header, Int16MultiArray, Int8MultiArray, \
    MultiArrayDimension, String
from std_srvs.srv import Trigger

from .geometry import TofGeometry, fit_floor
from .hazard import CLIFF, DEFAULTS, OBSTACLE, ObstacleFlag, classify, load_calibration, stop_gap


class Debounce:
    """Turns on after `frames` consecutive positives, off after `frames` consecutive negatives."""

    def __init__(self, frames):
        self.frames, self.count, self.state = max(1, frames), 0, False

    def update(self, raw):
        self.count = self.count + 1 if raw != self.state else 0
        if self.count >= self.frames:
            self.state, self.count = raw, 0
        return self.state


class HazardNode(Node):
    def __init__(self):
        super().__init__('tof_hazard_node')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.base_frame = p('base_frame', 'base_link')
        self.p = {k: p(k, d) for k, d in DEFAULTS.items()}   # what counts as a hazard
        self.min_zones = p('min_zones', 2)
        # obstacles need this many zones to agree (cliffs keep min_zones)
        self.obst_min_zones = p('obstacle_min_zones', self.min_zones)
        # per-zone median over the last N frames (1 = off): one bad reading can't trigger
        self.smooth_n = max(1, int(p('smoothing_frames', 3)))
        self._hist = deque(maxlen=self.smooth_n)
        self.debounce_n = p('debounce_frames', 2)
        self.cliff_marker_z = p('cliff_marker_height', 0.05)
        self.calib_file = os.path.expanduser(p('calibration_file', '~/.ros/vl53l5cx_floor.yaml'))
        self.calib_frames = p('calibration_frames', 30)
        if p('use_calibration', True):
            self._load_calibration()
        self.speed_topic = p('speed_topic', 'odom')
        self.log_triggers = p('log_triggers', True)
        self.speed = None            # (forward m/s, monotonic time)
        self.rest_check = None       # when to report the gap left after an obstacle trigger

        self.geo = None
        self.obst_flag = ObstacleFlag(self.obst_min_zones, self.debounce_n)
        self.cliff_db = Debounce(self.debounce_n)
        self._collect = None
        self._lock = threading.Lock()

        cb = ReentrantCallbackGroup()
        self.create_subscription(Int16MultiArray, 'tof/distance_mm', self._cb, 10,
                                 callback_group=cb)
        self.create_subscription(Odometry, self.speed_topic, self._on_odom, 10, callback_group=cb)
        self.pub_stop = self.create_publisher(Float32, 'tof/stop_distance', 10)
        self.pub_event = self.create_publisher(String, 'tof/hazard_event', 10)
        self.pub_obst = self.create_publisher(Bool, 'tof/obstacle_detected', 10)
        self.pub_cliff = self.create_publisher(Bool, 'tof/cliff_detected', 10)
        self.pub_near = self.create_publisher(Float32, 'tof/nearest_obstacle', 10)
        self.pub_class = self.create_publisher(Int8MultiArray, 'tof/zone_class', 10)
        self.pub_pts = self.create_publisher(PointCloud2, 'tof/points', 10)
        self.pub_haz = self.create_publisher(PointCloud2, 'tof/hazard_points', 10)
        self.create_service(Trigger, 'tof/calibrate_floor', self._calibrate, callback_group=cb)

    # ---------------------------------------------------------------- calibration
    def _load_calibration(self):
        if load_calibration(self.calib_file, self.p):
            self.get_logger().info(f'Loaded floor calibration from {self.calib_file}')
        else:
            self.get_logger().info(f'No floor calibration at {self.calib_file}; using parameters. '
                                   'Run: ros2 service call /tof/calibrate_floor std_srvs/srv/Trigger')

    def _refuse(self, resp, msg):
        """A failed calibration must show in the log too: the old one stays in use."""
        self.get_logger().error(f'Floor calibration NOT saved, the old one stays in use: {msg}')
        resp.success, resp.message = False, 'NOT SAVED. ' + msg
        return resp

    def _calibrate(self, req, resp):
        with self._lock:
            self._collect = []
        deadline = time.time() + 10.0 + self.calib_frames / 5.0
        while time.time() < deadline:
            with self._lock:
                if len(self._collect) >= self.calib_frames:
                    break
            time.sleep(0.05)
        with self._lock:
            frames, self._collect = self._collect, None
        if len(frames) < 5:
            return self._refuse(resp, 'No data on tof/distance_mm - is the driver running?')

        stack = np.stack(frames)  # (k, n, n) metres, NaN invalid
        valid_frac = np.mean(np.isfinite(stack), axis=0)
        with warnings.catch_warnings():   # all-NaN zones -> NaN, without a warning
            warnings.simplefilter('ignore', RuntimeWarning)
            med = np.nanmedian(stack, axis=0)
        med[valid_frac < 0.8] = np.nan
        n = med.shape[0]
        fits = fit_floor(med, n, self.p['fov_deg'])
        if not fits:
            return self._refuse(resp, 'Too few zones see floor. Use flat floor with nothing within '
                                      '0.5 m ahead, or point the sensor more at the floor.')
        f = fits[0]
        if f['residual'] > 0.05:
            flipped = fit_floor(med[::-1], n, self.p['fov_deg'])
            msg = (f'Poor floor fit (residual {f["residual"] * 100:.1f}%). Use flat floor with '
                   'nothing within 0.5 m ahead.')
            if flipped and flipped[0]['residual'] < f['residual'] * 0.5:
                msg += ' The rows look upside-down: set flip_vertical: true in vl53l5cx.yaml.'
            return self._refuse(resp, msg)

        self.p.update(mount_height_m=f['height'], tilt_down_deg=f['tilt_deg'],
                      roll_deg=f['roll_deg'], range_model=f['model'])
        self.geo = None  # rebuild with new numbers
        os.makedirs(os.path.dirname(self.calib_file), exist_ok=True)
        with open(self.calib_file, 'w') as out:
            yaml.safe_dump({'mount_height_m': round(f['height'], 4), 'tilt_down_deg': f['tilt_deg'],
                            'roll_deg': f['roll_deg'], 'range_model': f['model'],
                            'fit_residual': round(f['residual'], 4), 'floor_zones': f['zones'],
                            'calibrated': time.strftime('%Y-%m-%d %H:%M:%S')}, out)
        resp.success = True
        resp.message = (f'Measured height {f["height"] * 100:.1f} cm, tilt {f["tilt_deg"]:.1f} deg '
                        f'below horizontal, roll {f["roll_deg"]:.1f} deg, {f["model"]} ranges '
                        f'(residual {f["residual"] * 100:.1f}%, {f["zones"]} floor zones). '
                        f'Saved to {self.calib_file}')
        self.get_logger().info(resp.message)
        return resp

    # ---------------------------------------------------------------- speed + event log
    def _on_odom(self, m):
        self.speed = (m.twist.twist.linear.x, time.monotonic())

    def _speed_now(self):
        """Measured forward speed, or None if there is no recent odometry."""
        s = self.speed
        return s[0] if s and time.monotonic() - s[1] < 0.5 else None

    def _event(self, kind, gap, stop, speed, zones=None):
        if not self.log_triggers:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        gap = None if gap is None or not math.isfinite(gap) else round(gap, 3)
        self.pub_event.publish(String(data=json.dumps({
            't': round(t, 3), 'event': kind, 'gap_m': gap, 'stop_distance_m': round(stop, 3),
            'speed_mps': None if speed is None else round(speed, 3), 'zones': zones})))
        v = 'unknown' if speed is None else f'{speed:.2f} m/s'
        g = 'none in view' if gap is None else f'{gap * 100:.1f} cm ahead of the front edge'
        self.get_logger().info(f'HAZARD {kind}: nearest obstacle {g}, speed {v}, '
                               f'stop distance {stop * 100:.1f} cm')

    # ---------------------------------------------------------------- detection
    def _cb(self, msg):
        n = msg.layout.dim[0].size if msg.layout.dim else 8
        raw = np.array(msg.data, dtype=np.float32).reshape(n, -1)
        r = np.where(raw > 0, raw / 1000.0, np.nan)

        with self._lock:
            if self._collect is not None:
                self._collect.append(r)
                return  # don't trigger hazards while calibrating

        raw_r = r
        if self.smooth_n > 1:
            if self._hist and self._hist[-1].shape != r.shape:
                self._hist.clear()
            self._hist.append(r)
            stack = np.stack(self._hist)
            valid_n = np.isfinite(stack).sum(axis=0)
            with warnings.catch_warnings():   # all-NaN zones -> NaN, without a warning
                warnings.simplefilter('ignore', RuntimeWarning)
                med = np.nanmedian(stack, axis=0)
            # a zone counts as "no return" only if most recent frames had no return
            r = np.where(valid_n * 2 > len(self._hist), med, np.nan)

        if self.geo is None or self.geo.n != n:
            self.geo = TofGeometry(n, self.p['mount_height_m'], self.p['tilt_down_deg'],
                                   self.p['range_model'], self.p['fov_deg'], self.p['mount_x_m'],
                                   self.p['mount_y_m'], self.p['roll_deg'])
            self.get_logger().info('Zone coverage:\n' + self.geo.describe())
        g = self.geo

        speed = self._speed_now()
        stop = stop_gap(self.p, speed)
        max_gap = self.obst_flag.max_gap(stop)
        raw_cls, raw_pts, raw_gap = classify(raw_r, g, self.p, max_gap)
        cls, pts, _ = classify(r, g, self.p, max_gap)
        raw_obst = raw_cls == OBSTACLE
        cliff = cls == CLIFF

        was_obstacle, was_cliff = self.obst_flag.state, self.cliff_db.state
        obstacle = self.obst_flag.update(int(raw_obst.sum()), int((cls == OBSTACLE).sum()), stop)
        cliff_on = self.cliff_db.update(int(cliff.sum()) >= self.min_zones)

        # flags first: the bridge stops the motors on these
        self.pub_obst.publish(Bool(data=bool(obstacle)))
        self.pub_cliff.publish(Bool(data=bool(cliff_on)))
        # the raw frame is the newest view of an obstacle, the median the steadier one of the rest
        cls[raw_obst] = OBSTACLE
        pts = np.where(raw_obst[..., None], raw_pts, pts)
        obst, cliff = cls == OBSTACLE, cls == CLIFF
        valid = np.isfinite(pts[..., 0])
        nearest = float(pts[..., 0][obst].min()) if obst.any() else float('inf')
        self.pub_near.publish(Float32(data=nearest))
        self.pub_stop.publish(Float32(data=float(max_gap)))

        # nearest thing of obstacle height at any distance, for the log
        tall = classify(raw_r, g, self.p, np.inf)[0] == OBSTACLE
        ahead = float(raw_gap[tall].min()) if tall.sum() >= self.obst_min_zones else None
        now = time.monotonic()
        if obstacle and not was_obstacle:
            self._event('obstacle', ahead, stop, speed, int(raw_obst.sum()))
            self.rest_check = now + 1.0
        if cliff_on and not was_cliff:
            self._event('cliff', ahead, stop, speed, int(cliff.sum()))
        if self.rest_check and now >= self.rest_check:
            self.rest_check = None
            self._event('1 s after the trigger', ahead, stop, speed)

        c = Int8MultiArray()
        c.layout.dim = [MultiArrayDimension(label='rows', size=n, stride=n * n),
                        MultiArrayDimension(label='cols', size=n, stride=n)]
        c.data = cls.flatten().tolist()
        self.pub_class.publish(c)

        header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.base_frame)
        self.pub_pts.publish(point_cloud2.create_cloud_xyz32(header, pts[valid].tolist()))
        haz = list(pts[obst])
        if cliff.any():
            # Mark where the floor *should* have been, raised so a costmap keeps it.
            cp = g.floor_points()[cliff]
            cp[:, 2] = self.cliff_marker_z
            haz += list(cp)
        self.pub_haz.publish(point_cloud2.create_cloud_xyz32(
            header, np.asarray(haz, dtype=np.float32).reshape(-1, 3).tolist()))


def main(args=None):
    rclpy.init(args=args)
    node = HazardNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
