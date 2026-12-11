#!/usr/bin/env python3
"""Find the rover pose in a GLIM map from one LiDAR scan, with no initial guess.

  global_init.py --bag BAG --map MAP.pcd [--t 5] [--png out.png]

Brute-force 2D search: the map and one scan of /velodyne_points are cut to the same
height band, the map is rasterized (5 cm) and every pose on a grid (0.2 m, 3 deg) is
scored by the mean distance of the scan points to the nearest map point (clipped at
--clip). The 10 best poses (1 m / 20 deg apart) are refined on a finer grid and
printed, best first, as x y yaw in lidar_map. The last line is machine-readable:

  INITIAL_POSE x y z qz qw

Use a scan taken with the rover standing still (the bag start, by default 5 s in).
The default band (1.0-2.5 m above base_link) keeps walls and tall cupboards: in the
lab the lower band, full of furniture, gave several look-alike poses. In a different
place check the result with --png (the magenta scan must lie on the grey walls) and
the margin to the second pose; a WARNING is printed when the two are close.
"""
import argparse
import math
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import compare_uwb as cu  # noqa: E402


def read_pcd(path):
    """xyz of a binary PCD (what GLIM exports)."""
    with open(path, 'rb') as f:
        hdr = {}
        while True:
            line = f.readline().decode().strip()
            k = line.split()[0]
            hdr[k] = line.split()[1:]
            if k == 'DATA':
                break
        if hdr['DATA'][0] != 'binary':
            sys.exit(f"{path}: only binary PCD files are supported (DATA {hdr['DATA'][0]})")
        kinds = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 4): '<u4', ('U', 1): 'u1', ('I', 4): '<i4', ('U', 2): '<u2'}
        dt = np.dtype([(n, kinds[(t, int(s))]) for n, s, t in zip(hdr['FIELDS'], hdr['SIZE'], hdr['TYPE'])])
        n = int(hdr['POINTS'][0])
        p = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
    return np.stack([p['x'], p['y'], p['z']], 1).astype(float)


def read_scan(bag, after):
    """First /velodyne_points at least `after` seconds after the first one: (cloud, t)."""
    r = cu.open_reader(bag)
    r.set_filter(rosbag2_py.StorageFilter(topics=['/velodyne_points']))
    t0 = m = None
    while r.has_next():
        _, d, _ = r.read_next()
        m = deserialize_message(d, PointCloud2)
        t = cu.stamp(m.header)
        t0 = t0 if t0 is not None else t
        if t - t0 >= after:
            return m, t - t0
    if m is None:
        sys.exit(f"{bag}: no /velodyne_points")
    return m, t - t0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bag', required=True)
    ap.add_argument('--map', required=True)
    ap.add_argument('--t', type=float, default=5.0, help='scan time, seconds after the bag start (default 5)')
    ap.add_argument('--zmin', type=float, default=1.0, help='band bottom above base_link, m (default 1.0)')
    ap.add_argument('--zmax', type=float, default=2.5, help='band top above base_link, m (default 2.5)')
    ap.add_argument('--base-z', type=float, default=-0.28,
                    help='base_link height in the map frame, m (default -0.28: GLIM maps start at the LiDAR)')
    ap.add_argument('--lidar-z', type=float, default=0.228, help='LiDAR height above base_link, m (URDF)')
    ap.add_argument('--clip', type=float, default=0.15, help='distance clip of the score, m (default 0.15)')
    ap.add_argument('--png', default=None, help='draw the best pose: scan (magenta) over the map band (grey)')
    a = ap.parse_args()

    P = read_pcd(a.map)
    band = P[(P[:, 2] > a.base_z + a.zmin) & (P[:, 2] < a.base_z + a.zmax)][:, :2]
    if len(band) < 100:
        sys.exit(f"only {len(band)} map points in the band: check --base-z/--zmin/--zmax")
    res = 0.05
    lo = band.min(0) - 1.0
    hi = band.max(0) + 1.0
    shape = np.ceil((hi - lo) / res).astype(int) + 1
    occ = np.zeros(shape, bool)
    ij = ((band - lo) / res).astype(int)
    occ[ij[:, 0], ij[:, 1]] = True
    dist = np.minimum(distance_transform_edt(~occ) * res, a.clip)

    m, ts = read_scan(a.bag, a.t)
    p = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
    p = np.stack([p['x'], p['y'], p['z']], 1).astype(float)
    p[:, 2] += a.lidar_z  # LiDAR -> base_link (the VLP-16 is mounted level, centred)
    rr = np.hypot(p[:, 0], p[:, 1])
    p = p[(p[:, 2] > a.zmin) & (p[:, 2] < a.zmax) & (rr > 0.6)]
    if len(p) < 50:
        sys.exit(f"only {len(p)} scan points in the band: check --zmin/--zmax")
    rng = np.random.default_rng(0)
    s = p[rng.choice(len(p), min(1500, len(p)), replace=False), :2]
    print(f'scan at {ts:.1f} s: {len(p)} points in the band, using {len(s)}')

    def score(x, y, yaws):
        c, sn = np.cos(yaws), np.sin(yaws)
        wx = x + c[:, None] * s[:, 0] - sn[:, None] * s[:, 1]
        wy = y + sn[:, None] * s[:, 0] + c[:, None] * s[:, 1]
        i = ((wx - lo[0]) / res).astype(int)
        j = ((wy - lo[1]) / res).astype(int)
        inside = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1])
        d = np.full(i.shape, a.clip)
        d[inside] = dist[i[inside], j[inside]]
        return d.mean(1)

    # Candidate positions: cells at least 0.3 m (or the clip) from any map point.
    yaws = np.radians(np.arange(0, 360, 3))
    cands = []
    for x in np.arange(band[:, 0].min(), band[:, 0].max(), 0.2):
        for y in np.arange(band[:, 1].min(), band[:, 1].max(), 0.2):
            i, j = int((x - lo[0]) / res), int((y - lo[1]) / res)
            if dist[i, j] < min(0.3, a.clip * 0.99):
                continue
            sc = score(x, y, yaws)
            k = int(np.argmin(sc))
            cands.append((sc[k], x, y, yaws[k]))
    cands.sort()
    # Keep the 10 best that are at least 1 m or 20 deg apart, then refine each.
    best = []
    for c in cands:
        if all(math.hypot(c[1] - b[1], c[2] - b[2]) > 1.0
               or abs((c[3] - b[3] + math.pi) % (2 * math.pi) - math.pi) > math.radians(20) for b in best):
            best.append(c)
        if len(best) == 10:
            break
    out = []
    for sc0, x0, y0, w0 in best:
        bx = (sc0, x0, y0, w0)
        for dx in np.arange(-0.2, 0.201, 0.05):
            for dy in np.arange(-0.2, 0.201, 0.05):
                ys = w0 + np.radians(np.arange(-3, 3.01, 0.5))
                sc = score(x0 + dx, y0 + dy, ys)
                k = int(np.argmin(sc))
                if sc[k] < bx[0]:
                    bx = (sc[k], x0 + dx, y0 + dy, ys[k])
        out.append(bx)
    out.sort()
    print('best poses (mean distance to map, lower is better):')
    for sc, x, y, w in out:
        print(f'  score {sc * 100:5.1f} cm   x {x:6.2f}  y {y:6.2f}  yaw {math.degrees(w) % 360:6.1f} deg'
              f'   qz {math.sin(w / 2):.4f} qw {math.cos(w / 2):.4f}')
    # In the lab the right pose scored 0.4-1.3 cm and the runner-up 3.4-4.5 cm.
    if len(out) > 1 and out[1][0] < 2.0 * out[0][0]:
        print('WARNING: the two best poses score alike, the result may be wrong: '
              'check it with --png, or try another --t or band')

    if a.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        sc, x, y, w = out[0]
        c, sn = math.cos(w), math.sin(w)
        wpts = np.c_[x + c * p[:, 0] - sn * p[:, 1], y + sn * p[:, 0] + c * p[:, 1]]
        fig, ax = plt.subplots(figsize=(10, 8))
        ax.scatter(band[:, 0], band[:, 1], s=0.2, c='0.6')
        ax.scatter(wpts[:, 0], wpts[:, 1], s=0.5, c='m')
        ax.plot(x, y, 'k*', ms=14)
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.set_title(f'best: x {x:.2f} y {y:.2f} yaw {math.degrees(w) % 360:.1f}  score {sc * 100:.1f} cm')
        plt.tight_layout()
        plt.savefig(a.png, dpi=80)
        print(f'wrote {a.png}')

    sc, x, y, w = out[0]
    # z 0: NDT finds the height itself (tested in the lab from this seed).
    print(f'INITIAL_POSE {x:.3f} {y:.3f} 0.0 {math.sin(w / 2):.4f} {math.cos(w / 2):.4f}')


if __name__ == '__main__':
    main()
