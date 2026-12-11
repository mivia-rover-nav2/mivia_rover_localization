#!/usr/bin/env python3
"""Compare UWB positions with LiDAR localization and calibrate map -> lidar_map.

Usage:
  compare_uwb.py --uwb-bag BAG --loc-bag RESULT [--out map_to_lidar_map.yaml]
                 [--min-quality Q] [--lever X Y] [--max-lag S] [--png tracks.png]

Normally run by calibrate_uwb.sh (see README.md in this folder).

Inputs
  --uwb-bag  rosbag2 recorded on the rover with the DWM1001 LES tag:
             /dwm1001_les_mode/tag/position (PointStamped, UWB anchor frame = rover `map`)
             /dwm1001_les_mode/tag/quality  (dwm1001_msg/Float64Stamped)
             /dwm1001_les_mode/anchors/anchor_*/position (optional, for the report)
  --loc-bag  rosbag2 with /pcl_pose (PoseWithCovarianceStamped, base_link in the
             LiDAR map frame) from lidar_localization_ros2 run on the same bag
             (replay_lidar_localization.sh), and /alignment_status: its NDT fitness
             is checked first, since a lost LiDAR makes the whole fit meaningless.

What it does
  1. Predicts where the UWB tag was from the LiDAR pose: base_link position plus the
     tag lever arm (base_link -> uwb_link, default from the rover URDF) rotated by the
     LiDAR yaw.
  2. Finds the UWB delay: the lag that best lines up the two tracks (the DWM1001
     filters its estimate, so positions arrive late).
  3. Fits the 2D rigid transform map (UWB) <- lidar_map by least squares, dropping
     outliers (multipath, fixes outside the anchors' coverage).
  4. Reports the residuals (the UWB error, since the LiDAR is ~2 cm) overall, by
     quality and by distance from the anchors' rectangle, and writes the transform
     as a YAML for the static map -> lidar_map TF, in the format of
     mivia_rover_localization_bringup/config/map_to_lidar_map.yaml.
"""
import argparse
import math
import os
import sys

import numpy as np
import rosbag2_py
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from rclpy.serialization import deserialize_message

try:
    from dwm1001_msg.msg import Float64Stamped
except ImportError:  # the workspace with dwm1001_msg is not sourced
    Float64Stamped = None

TAG_TOPIC = '/dwm1001_les_mode/tag/position'
QUALITY_TOPIC = '/dwm1001_les_mode/tag/quality'
ANCHOR_PREFIX = '/dwm1001_les_mode/anchors/anchor_'


def open_reader(uri):
    meta = os.path.join(uri, 'metadata.yaml')
    storage = 'sqlite3'
    if os.path.exists(meta) and 'mcap' in open(meta).read():
        storage = 'mcap'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    return r


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read_uwb(uri):
    r = open_reader(uri)
    topics = {t.name: t.type for t in r.get_all_topics_and_types()}
    if TAG_TOPIC not in topics:
        sys.exit(f"{uri}: no {TAG_TOPIC} (topics: {sorted(topics)})")
    wanted = [TAG_TOPIC] + [t for t in topics if t.startswith(ANCHOR_PREFIX) and t.endswith('/position')]
    if QUALITY_TOPIC in topics and Float64Stamped is not None:
        wanted.append(QUALITY_TOPIC)
    r.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    tag, quality, anchors = [], [], {}
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == TAG_TOPIC:
            m = deserialize_message(data, PointStamped)
            tag.append((stamp(m.header), m.point.x, m.point.y, m.point.z))
        elif topic == QUALITY_TOPIC:
            m = deserialize_message(data, Float64Stamped)
            quality.append((stamp(m.header), m.value))
        else:
            m = deserialize_message(data, PointStamped)
            anchors[topic[len(ANCHOR_PREFIX):-len('/position')]] = (m.point.x, m.point.y, m.point.z)
    tag = np.array(tag)
    q = np.full(len(tag), np.nan)
    if quality:
        quality = np.array(quality)
        # Each estimate and its quality come from the same LES line: nearest stamp.
        idx = np.clip(np.searchsorted(quality[:, 0], tag[:, 0]), 1, len(quality) - 1)
        prev = np.abs(quality[idx - 1, 0] - tag[:, 0]) < np.abs(quality[idx, 0] - tag[:, 0])
        idx = idx - prev
        close = np.abs(quality[idx, 0] - tag[:, 0]) < 0.05
        q[close] = quality[idx[close], 1]
    return tag, q, anchors


def read_loc(uri):
    r = open_reader(uri)
    r.set_filter(rosbag2_py.StorageFilter(topics=['/pcl_pose']))
    out = []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, PoseWithCovarianceStamped)
        p, o = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        out.append((stamp(m.header), p.x, p.y, yaw))
    if not out:
        sys.exit(f"{uri}: no /pcl_pose")
    a = np.array(out)
    a[:, 3] = np.unwrap(a[:, 3])
    return a


def read_fitness(uri):
    """NDT fitness scores from /alignment_status (empty if the topic is missing)."""
    r = open_reader(uri)
    if '/alignment_status' not in {t.name for t in r.get_all_topics_and_types()}:
        return np.array([])
    from diagnostic_msgs.msg import DiagnosticArray
    r.set_filter(rosbag2_py.StorageFilter(topics=['/alignment_status']))
    out = []
    while r.has_next():
        _, data, _ = r.read_next()
        for st in deserialize_message(data, DiagnosticArray).status:
            out += [float(kv.value) for kv in st.values if kv.key == 'fitness_score']
    return np.array(out)


def lidar_tag_at(loc, t, lever, max_gap=0.25):
    """Tag position predicted from the LiDAR pose at times t (NaN where no pose)."""
    lt = loc[:, 0]
    i = np.clip(np.searchsorted(lt, t), 1, len(lt) - 1)
    gap = lt[i] - lt[i - 1]
    ok = (t >= lt[0]) & (t <= lt[-1]) & (gap <= max_gap)
    x = np.interp(t, lt, loc[:, 1])
    y = np.interp(t, lt, loc[:, 2])
    yaw = np.interp(t, lt, loc[:, 3])
    tx = x + np.cos(yaw) * lever[0] - np.sin(yaw) * lever[1]
    ty = y + np.sin(yaw) * lever[0] + np.cos(yaw) * lever[1]
    out = np.c_[tx, ty]
    out[~ok] = np.nan
    return out


def fit_rigid(src, dst):
    """theta, t such that R(theta) src + t ~ dst (2D least squares)."""
    ms, md = src.mean(0), dst.mean(0)
    h = (src - ms).T @ (dst - md)
    theta = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    rot = np.array([[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]])
    return theta, md - rot @ ms, rot


def robust_fit(src, dst, iterations=5):
    keep = np.ones(len(src), bool)
    for _ in range(iterations):
        theta, t, rot = fit_rigid(src[keep], dst[keep])
        res = np.linalg.norm(src @ rot.T + t - dst, axis=1)
        thr = max(3.0 * 1.4826 * np.median(res[keep]), 0.05)
        new_keep = res <= thr
        if new_keep.sum() < 10 or np.array_equal(new_keep, keep):
            break
        keep = new_keep
    return theta, t, rot, res, keep


def hull_distance(points, anchors):
    """Signed distance outside the anchors' bounding rectangle (0 inside)."""
    a = np.array([v[:2] for v in anchors.values()])
    lo, hi = a.min(0), a.max(0)
    d = np.maximum(np.maximum(lo - points, points - hi), 0.0)
    return np.linalg.norm(d, axis=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--uwb-bag', required=True)
    ap.add_argument('--loc-bag', required=True)
    ap.add_argument('--out', default='map_to_lidar_map.yaml')
    ap.add_argument('--min-quality', type=float, default=None,
                    help='drop UWB fixes below this quality (same scale as /tag/quality)')
    ap.add_argument('--lever', type=float, nargs=2, default=[0.1177, -0.0006],
                    metavar=('X', 'Y'), help='base_link -> uwb_link in base_link, m (rover URDF)')
    ap.add_argument('--max-lag', type=float, default=0.6, help='largest UWB delay searched, s')
    ap.add_argument('--png', default=None, help='plot of the two tracks and of the UWB error over time')
    args = ap.parse_args()

    tag, q, anchors = read_uwb(args.uwb_bag)
    loc = read_loc(args.loc_bag)
    fit = read_fitness(args.loc_bag)
    if len(fit):
        print(f"LiDAR NDT fitness: median {np.median(fit):.4f}, p95 {np.percentile(fit, 95):.4f}, "
              f"max {fit.max():.4f} (good: ~0.01; a lost or wrongly seeded LiDAR: 0.1 and more)")
        if np.percentile(fit, 95) > 0.05:
            print("WARNING: the LiDAR localization was not locked for the whole bag: the fit below "
                  "is not trustworthy. Check the initial pose (global_init.py --png).")
    print(f"UWB fixes: {len(tag)} over {tag[-1, 0] - tag[0, 0]:.0f} s; LiDAR poses: {len(loc)}; "
          f"anchors in the bag: {len(anchors)}")
    use = np.ones(len(tag), bool)
    if args.min_quality is not None and np.isfinite(q).any():
        use &= ~(q < args.min_quality)
        print(f"quality >= {args.min_quality}: {use.sum()} of {len(tag)} fixes")
    uwb_xy = tag[:, 1:3]

    # 1-2. UWB delay: lag (UWB stamp - true time) minimizing the rigid-fit residual,
    # searched every 20 ms, then every 5 ms around the best.
    best = search_lag(np.arange(0.0, args.max_lag + 1e-9, 0.02), tag, uwb_xy, use, loc, args.lever)
    if best is not None:
        best = search_lag(np.arange(max(best[1] - 0.02, 0.0), best[1] + 0.0201, 0.005),
                          tag, uwb_xy, use, loc, args.lever)
    if best is None:
        sys.exit("too few UWB fixes overlap the LiDAR poses in time")
    lag = best[1]
    pred = lidar_tag_at(loc, tag[:, 0] - lag, args.lever)
    ok = use & np.isfinite(pred).all(1)
    theta, t, rot, res, keep = robust_fit(pred[ok], uwb_xy[ok])
    report(args, tag, q, anchors, uwb_xy, ok, lag, theta, t, res, keep)
    if args.png:
        plot(args.png, tag[ok, 0] - tag[0, 0], pred[ok] @ rot.T + t, uwb_xy[ok], res, anchors)


def plot(path, t, lidar_xy, uwb_xy, res, anchors):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(15, 7))
    ax[0].plot(uwb_xy[:, 0], uwb_xy[:, 1], '.', ms=2, color='tab:orange', label='UWB tag')
    ax[0].plot(lidar_xy[:, 0], lidar_xy[:, 1], '-', lw=1, color='tab:blue', label='tag from the LiDAR')
    for k, v in anchors.items():
        ax[0].plot(v[0], v[1], 'k^', ms=10)
        ax[0].annotate(k, v[:2], xytext=(5, 5), textcoords='offset points')
    ax[0].set_aspect('equal')
    ax[0].grid()
    ax[0].legend()
    ax[0].set_title('map frame (UWB anchors)')
    ax[1].plot(t, res * 100, '.', ms=2)
    ax[1].set_xlabel('time from the bag start, s')
    ax[1].set_ylabel('UWB - LiDAR, cm')
    ax[1].set_ylim(0, max(50.0, float(np.percentile(res, 99)) * 100))
    ax[1].grid()
    ax[1].set_title('UWB error')
    plt.tight_layout()
    plt.savefig(path, dpi=90)
    print(f"wrote {path}")


def search_lag(lags, tag, uwb_xy, use, loc, lever):
    """(rms, lag) of the lag giving the smallest inlier residual, or None."""
    best = None
    for lag in lags:
        pred = lidar_tag_at(loc, tag[:, 0] - lag, lever)
        ok = use & np.isfinite(pred).all(1)
        if ok.sum() < 20:
            continue
        _, _, _, res, keep = robust_fit(pred[ok], uwb_xy[ok])
        score = np.sqrt(np.mean(res[keep] ** 2))
        if best is None or score < best[0]:
            best = (score, lag)
    return best


def report(args, tag, q, anchors, uwb_xy, ok, lag, theta, t, res, keep):
    print(f"\nUWB delay: {lag * 1e3:.0f} ms")
    print(f"map (UWB) <- lidar_map: x {t[0]:.3f} m, y {t[1]:.3f} m, yaw {math.degrees(theta):.2f} deg "
          f"({keep.sum()} of {ok.sum()} fixes kept, {100.0 * (1 - keep.mean()):.1f}% outliers)")

    def stats(label, r):
        if len(r) == 0:
            return
        print(f"  {label:28s} n {len(r):6d}  median {np.median(r) * 100:6.1f} cm  "
              f"p95 {np.percentile(r, 95) * 100:6.1f} cm  max {r.max() * 100:6.1f} cm")

    print("\nUWB - LiDAR distance (UWB error):")
    stats('all fixes', res)
    stats('inliers', res[keep])
    qq = q[ok]
    if np.isfinite(qq).any():
        edges = np.unique(np.percentile(qq[np.isfinite(qq)], [0, 25, 50, 75, 100]))
        for lo, hi in zip(edges[:-1], edges[1:]):
            sel = (qq >= lo) & (qq <= hi)
            stats(f'quality {lo:.0f}..{hi:.0f}', res[sel])
    if len(anchors) >= 3:
        d = hull_distance(uwb_xy[ok], anchors)
        stats('inside anchor rectangle', res[d == 0])
        stats('0-1 m outside', res[(d > 0) & (d <= 1)])
        stats('> 1 m outside', res[d > 1])
        print("  anchors (from the tag):", {k: tuple(round(c, 2) for c in v) for k, v in sorted(anchors.items())})

    inside = res[keep][hull_distance(uwb_xy[ok][keep], anchors) == 0] if len(anchors) >= 3 else np.array([])
    with open(args.out, 'w') as f:
        f.write("# Static transform map (UWB anchor frame, the rover's global frame) -> lidar_map\n")
        f.write("# (frame of the GLIM map used by the LiDAR localization).\n#\n")
        f.write(f"# Calibrated with tools/calibrate_uwb.sh on the bag "
                f"{os.path.basename(os.path.normpath(args.uwb_bag))} ({keep.sum()} of {ok.sum()} UWB fixes kept).\n")
        if anchors:
            f.write("# Anchors (as the tag reported them): " + ", ".join(
                f"{k} ({v[0]:.2f}, {v[1]:.2f}, {v[2]:.2f})" for k, v in sorted(anchors.items())) + ".\n")
        f.write("# Valid only while the anchors stay where they are and keep these coordinates.\n#\n")
        f.write(f"# UWB error against the LiDAR after the fit: median {np.median(res[keep]) * 100:.0f} cm, "
                f"p95 {np.percentile(res[keep], 95) * 100:.0f} cm")
        if len(inside):
            f.write(f" (inside the anchor rectangle {np.median(inside) * 100:.0f} cm, "
                    f"p95 {np.percentile(inside, 95) * 100:.0f} cm)")
        f.write(f".\n# UWB delay found: {lag * 1e3:.0f} ms.\n#\n")
        f.write("# p_map = R(yaw) * p_lidar_map + (x, y, z); angles in radians.\n")
        f.write(f"x: {t[0]:.4f}\ny: {t[1]:.4f}\nz: 0.0\nyaw: {theta:.6f}\npitch: 0.0\nroll: 0.0\n")
    print(f"\nwrote {args.out}")


if __name__ == '__main__':
    main()
