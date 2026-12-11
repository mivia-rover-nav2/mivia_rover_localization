#!/usr/bin/env python3
"""Recompute the UWB tag position from the raw anchor ranges in a bag, with anchor
coordinates given on the command line, and compare with the LiDAR localization.

  trilaterate_uwb.py --uwb-bag BAG --loc-bag RESULT \
      --anchor CA01 0 0 1.40 --anchor C681 1.60 0 1.30 ... [--tag-z Z] [--out YAML]

Useful when the coordinates stored in the anchors (what the tag used for est[]) were
wrong: the ranges do not depend on them. The tag height is fixed (--tag-z, or scanned
over 0..0.8 m when omitted) because coplanar anchors cannot resolve it.
Reuses the lag search, robust fit and report of compare_uwb.py.
"""
import argparse
import os
import sys

import numpy as np
from rclpy.serialization import deserialize_message

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import compare_uwb as cu  # noqa: E402

from dwm1001_msg.msg import Float64Stamped  # noqa: E402


def read_ranges(uri, ids):
    """{stamp: {anchor_id: range}} from /dwm1001_les_mode/anchors/anchor_<id>/range."""
    topics = {f'{cu.ANCHOR_PREFIX}{a}/range': a for a in ids}
    r = cu.open_reader(uri)
    import rosbag2_py
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    epochs = {}
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, Float64Stamped)
        epochs.setdefault(round(cu.stamp(m.header), 3), {})[topics[topic]] = m.value
    return epochs


def solve(anchors, ranges, z, guess):
    """2D Gauss-Newton on the ranges with the tag height fixed; (xy, rms)."""
    a = np.array([anchors[k] for k in ranges])
    r = np.array(list(ranges.values()))
    p = guess.copy()
    for _ in range(15):
        d3 = np.c_[p[0] - a[:, 0], p[1] - a[:, 1], np.full(len(a), z - a[:, 2])]
        dist = np.linalg.norm(d3, axis=1)
        J = d3[:, :2] / dist[:, None]
        step, *_ = np.linalg.lstsq(J, r - dist, rcond=None)
        p += step
        if np.linalg.norm(step) < 1e-4:
            break
    d3 = np.c_[p[0] - a[:, 0], p[1] - a[:, 1], np.full(len(a), z - a[:, 2])]
    return p, float(np.sqrt(np.mean((np.linalg.norm(d3, axis=1) - r) ** 2)))


def trilaterate(epochs, anchors, z):
    rows = []
    guess = np.mean([v[:2] for v in anchors.values()], axis=0)
    for t in sorted(epochs):
        rg = {k: v for k, v in epochs[t].items() if k in anchors}
        if len(rg) < 3:
            continue
        p, rms = solve(anchors, rg, z, guess)
        if np.isfinite(p).all():
            rows.append((t, p[0], p[1], rms))
            guess = p
    return np.array(rows)


def evaluate(tag, loc, lever, max_lag=0.6):
    xy = tag[:, 1:3]
    use = np.ones(len(tag), bool)
    best = cu.search_lag(np.arange(0.0, max_lag + 1e-9, 0.02), tag, xy, use, loc, lever)
    best = cu.search_lag(np.arange(max(best[1] - 0.02, 0.0), best[1] + 0.0201, 0.005),
                         tag, xy, use, loc, lever)
    lag = best[1]
    pred = cu.lidar_tag_at(loc, tag[:, 0] - lag, lever)
    ok = np.isfinite(pred).all(1)
    theta, t, rot, res, keep = cu.robust_fit(pred[ok], xy[ok])
    return lag, ok, theta, t, res, keep


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--uwb-bag', required=True)
    ap.add_argument('--loc-bag', required=True)
    ap.add_argument('--anchor', nargs=4, action='append', required=True, metavar=('ID', 'X', 'Y', 'Z'))
    ap.add_argument('--tag-z', type=float, default=None)
    ap.add_argument('--lever', type=float, nargs=2, default=[0.1177, -0.0006])
    ap.add_argument('--out', default=None, help='write map_to_lidar_map.yaml (needs --tag-z)')
    args = ap.parse_args()

    anchors = {a[0]: np.array([float(v) for v in a[1:]]) for a in args.anchor}
    epochs = read_ranges(args.uwb_bag, anchors)
    loc = cu.read_loc(args.loc_bag)
    print(f"range epochs: {len(epochs)}; LiDAR poses: {len(loc)}")

    zs = [args.tag_z] if args.tag_z is not None else np.arange(0.0, 0.81, 0.1)
    for z in zs:
        tag = trilaterate(epochs, anchors, z)
        lag, ok, theta, t, res, keep = evaluate(tag, loc, args.lever)
        print(f"tag z {z:.2f}: {len(tag)} fixes, range rms median {np.median(tag[:, 3]) * 100:.1f} cm, "
              f"delay {lag * 1e3:.0f} ms, yaw {np.degrees(theta):.2f} deg, t ({t[0]:.3f}, {t[1]:.3f}), "
              f"UWB-LiDAR median {np.median(res) * 100:.1f} cm p95 {np.percentile(res, 95) * 100:.1f} cm")

    if args.tag_z is not None:
        q = np.full(len(tag), np.nan)
        cu.report(argparse.Namespace(out=args.out or os.devnull, uwb_bag=args.uwb_bag),
                  tag[:, :3], q, {k: v for k, v in anchors.items()}, tag[:, 1:3], ok, lag, theta, t, res, keep)


if __name__ == '__main__':
    main()
