#!/usr/bin/env python3
"""Compare laser-only, gyro-heading and EKF-fused odometry from AUTONAV rosbags.

Each bag should be one run that ENDS where it started (closed loop: return to a taped
start mark with the same heading), so the true end pose relative to the start is zero.
For other runs give the true end pose with --truth "dx,dy,dyaw_deg" (start frame,
metres / degrees), e.g. a straight 5 m corridor run: --truth "5,0,0".

Estimators
  laser   pose on /odom                (laser_odometry)
  gyro    laser forward speed + heading integrated from /imu yaw rate only
  fused   pose on /odometry/filtered   (robot_localization EKF)

IMU samples with |acceleration| < 1 m/s^2 are failed sensor reads (all zeros). They are counted per
bag and left out of the gyro heading. The EKF saw them when the bag was recorded, so `fused` still
contains their effect.

Usage (on the Pi or a ROS 2 laptop, after `source /opt/ros/jazzy/setup.bash`):
  python3 compare_odometry.py ~/autonav_logs/loop_*/          # many runs
  python3 compare_odometry.py bag_dir --truth "5,0,0" --plot
Writes odometry_comparison.csv (and trajectories_*.png with --plot) in the current folder.
"""
import argparse
import csv
import math
import statistics as st
import sys

import numpy as np

MIN_ACC = 1.0   # m/s^2; gravity alone is 9.8, so less than this is a failed IMU read


# ------------------------------------------------------------------ analysis (no ROS)
def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_from_q(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def relative_end(traj):
    """traj: (N,4) t,x,y,yaw -> end pose expressed in the start pose frame (dx, dy, dyaw)."""
    _, x0, y0, th0 = traj[0]
    _, x1, y1, th1 = traj[-1]
    c, s = math.cos(th0), math.sin(th0)
    dx, dy = x1 - x0, y1 - y0
    return c * dx + s * dy, -s * dx + c * dy, wrap(th1 - th0)


def path_length(traj):
    d = np.diff(traj[:, 1:3], axis=0)
    return float(np.sum(np.hypot(d[:, 0], d[:, 1])))


def gyro_dead_reckon(odom, imu):
    """Heading from integrated IMU yaw rate; translation from laser forward speed.
    odom: (N,5) t,x,y,yaw,vx   imu: (M,2) t,wz   -> (K,4) t,x,y,yaw on the imu timeline."""
    t = imu[:, 0]
    yaw = np.concatenate([[0.0], np.cumsum(0.5 * (imu[1:, 1] + imu[:-1, 1]) * np.diff(t))])
    yaw += odom[0, 3]                                   # start aligned with laser heading
    vx = np.interp(t, odom[:, 0], odom[:, 4])
    dt = np.diff(t, prepend=t[0])
    x = odom[0, 1] + np.cumsum(vx * np.cos(yaw) * dt)
    y = odom[0, 2] + np.cumsum(vx * np.sin(yaw) * dt)
    return np.column_stack([t, x, y, yaw])


def split_failed_reads(imu):
    """imu: (M,3) t,wz,|acc| -> ((K,2) t,wz of the good samples, number of failed reads)."""
    ok = imu[:, 2] >= MIN_ACC
    return imu[ok, :2], int(np.count_nonzero(~ok))


def clip(traj, t0, t1):
    m = (traj[:, 0] >= t0) & (traj[:, 0] <= t1)
    return traj[m]


def evaluate(odom, fused, imu, truth=(0.0, 0.0, 0.0)):
    """Return {estimator: dict(pos_err, yaw_err_deg, path, err_pct, end)}."""
    starts = [a[0, 0] for a in (odom, fused, imu) if a is not None and len(a)]
    ends = [a[-1, 0] for a in (odom, fused, imu) if a is not None and len(a)]
    t0, t1 = max(starts), min(ends)
    trajs = {"laser": clip(odom[:, :4], t0, t1)}
    if imu is not None and len(imu):
        trajs["gyro"] = gyro_dead_reckon(clip(odom, t0, t1), clip(imu, t0, t1))
    if fused is not None and len(fused):
        trajs["fused"] = clip(fused, t0, t1)
    length = path_length(trajs["laser"])
    out = {}
    for k, tr in trajs.items():
        dx, dy, dth = relative_end(tr)
        e = math.hypot(dx - truth[0], dy - truth[1])
        out[k] = dict(pos_err=e, yaw_err_deg=math.degrees(wrap(dth - truth[2])), path=length,
                      err_pct=100 * e / length if length > 0 else float("nan"),
                      end=(dx, dy, math.degrees(dth)), traj=tr)
    return out


# ------------------------------------------------------------------ bag reading (ROS)
def read_bag(path, odom_topic, fused_topic, imu_topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    fmt = rosbag2_py.ConverterOptions("", "")
    try:
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=""), fmt)
    except Exception:                                    # older rosbag2: storage id required
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"), fmt)
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = [t for t in (odom_topic, fused_topic, imu_topic) if t in types]
    missing = [t for t in (odom_topic, fused_topic, imu_topic) if t not in types]
    if odom_topic not in types:
        sys.exit(f"{path}: no {odom_topic} in bag (topics: {sorted(types)})")
    if missing:
        print(f"  note: {path} has no {', '.join(missing)}; skipping those estimators")
    reader.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    rows = {t: [] for t in want}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        m = deserialize_message(data, cls[topic])
        t = t_ns * 1e-9
        if topic == imu_topic:
            a = m.linear_acceleration
            rows[topic].append((t, m.angular_velocity.z, math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)))
        else:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            rows[topic].append((t, p.x, p.y, yaw_from_q(q.x, q.y, q.z, q.w), m.twist.twist.linear.x))
    arr = {t: np.array(v) if v else None for t, v in rows.items()}
    fused = arr.get(fused_topic)
    return arr[odom_topic], (fused[:, :4] if fused is not None else None), arr.get(imu_topic)


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--truth", default="0,0,0", help='true end pose "dx,dy,dyaw_deg" in the start frame')
    ap.add_argument("--odom", default="/odom")
    ap.add_argument("--fused", default="/odometry/filtered")
    ap.add_argument("--imu", default="/imu")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--csv", default="odometry_comparison.csv")
    a = ap.parse_args()
    tx, ty, tth = (float(v) for v in a.truth.split(","))
    truth = (tx, ty, math.radians(tth))

    rows, per, failed = [], {}, []
    for b in a.bags:
        odom, fused, imu = read_bag(b, a.odom, a.fused, a.imu)
        n_bad = n_imu = ""              # blank in the CSV = the bag has no IMU data
        if imu is not None:
            n_imu = len(imu)
            imu, n_bad = split_failed_reads(imu)
            failed.append((b, n_bad, n_imu))
        res = evaluate(odom, fused, imu, truth)
        for k, r in res.items():
            rows.append(dict(bag=b, estimator=k, path_m=round(r["path"], 3), pos_err_m=round(r["pos_err"], 4),
                             err_pct=round(r["err_pct"], 2), yaw_err_deg=round(r["yaw_err_deg"], 2),
                             end_dx=round(r["end"][0], 4), end_dy=round(r["end"][1], 4), end_dyaw_deg=round(r["end"][2], 2),
                             imu_samples=n_imu, imu_failed_reads=n_bad))
            per.setdefault(k, []).append(r)
        if a.plot:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(5, 5))
            for k, r in res.items():
                ax.plot(r["traj"][:, 1], r["traj"][:, 2], label=k, lw=1.2)
            ax.plot(*res["laser"]["traj"][0, 1:3], "ko", label="start")
            ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.legend(); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
            name = "trajectories_" + b.rstrip("/").split("/")[-1] + ".png"
            fig.savefig(name, dpi=200, bbox_inches="tight"); plt.close(fig)
            print(f"  plot: {name}")

    with open(a.csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)

    if failed:
        print("\nIMU failed reads (|acc| < 1 m/s^2), left out of the gyro heading:")
        for b, n_bad, n_imu in failed:
            print(f"  {b.rstrip('/').split('/')[-1]:<20}{n_bad:>6} of {n_imu:<7} ({100 * n_bad / n_imu:.1f} %)")
    print(f"\n{len(a.bags)} run(s), truth = {a.truth}   (per-run rows in {a.csv})\n")
    print(f"{'estimator':<10}{'pos err [m]':>18}{'err % of path':>18}{'|yaw err| [deg]':>20}")
    for k in ("laser", "gyro", "fused"):
        if k not in per:
            continue
        pe = [r["pos_err"] for r in per[k]]
        pp = [r["err_pct"] for r in per[k]]
        ye = [abs(r["yaw_err_deg"]) for r in per[k]]
        sd = lambda v: st.stdev(v) if len(v) > 1 else 0.0  # noqa: E731
        print(f"{k:<10}{st.mean(pe):>10.3f} ± {sd(pe):<6.3f}{st.mean(pp):>10.2f} ± {sd(pp):<6.2f}"
              f"{st.mean(ye):>12.2f} ± {sd(ye):<6.2f}")
    print(f"\nmean path length {st.mean(r['path'] for r in per['laser']):.2f} m")


if __name__ == "__main__":
    main()
