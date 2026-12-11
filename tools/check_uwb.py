#!/usr/bin/env python3
"""UWB checks on the rover, from the DWM1001 driver topics (the services stay up).

  python3 check_uwb.py            # 5 s with the rover still: fixes, noise, range residuals
  python3 check_uwb.py --watch    # prints x, y twice a second (push test for the axes)

The first mode tells whether the tag computes its position and whether the anchor
coordinates agree with the measured ranges (residuals under 10 cm: OK). The second
catches a mirrored anchor layout, which the first cannot see: push the rover towards
the anchor on +x, then towards the one on +y, and check that x, then y, grows.

Needs the workspace sourced (dwm1001_msg) and the rover's ROS_DOMAIN_ID (1).
"""
import argparse
import math
import statistics as st
import time

import rclpy
from dwm1001_msg.msg import Float64Stamped
from geometry_msgs.msg import PointStamped
from rclpy.node import Node

NS = '/dwm1001_les_mode'


class Check(Node):
    def __init__(self):
        super().__init__('check_uwb')
        self.tag, self.quality = [], []
        self.anchor_pos, self.anchor_rng = {}, {}
        self.create_subscription(PointStamped, f'{NS}/tag/position', lambda m: self.tag.append(m.point), 50)
        self.create_subscription(Float64Stamped, f'{NS}/tag/quality', lambda m: self.quality.append(m.value), 50)
        self.subscribed = set()
        self.create_timer(0.5, self.discover)

    def discover(self):
        for name, _ in self.get_topic_names_and_types():
            if not name.startswith(f'{NS}/anchors/anchor_') or name in self.subscribed:
                continue
            aid = name.split('anchor_')[1].split('/')[0]
            if name.endswith('/position'):
                self.create_subscription(PointStamped, name,
                                         lambda m, a=aid: self.anchor_pos.__setitem__(a, m.point), 10)
            elif name.endswith('/range'):
                self.create_subscription(Float64Stamped, name,
                                         lambda m, a=aid: self.anchor_rng.setdefault(a, []).append(m.value), 50)
            self.subscribed.add(name)


def spin_for(node, secs):
    end = time.time() + secs
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--watch', action='store_true')
    ap.add_argument('--secs', type=float, default=5.0)
    args = ap.parse_args()
    rclpy.init()
    node = Check()
    spin_for(node, 1.5)  # discovery

    if args.watch:
        print('tag x, y (Ctrl+C to stop). Push the rover towards the +x anchor: x must grow; towards the +y anchor: y must grow.', flush=True)
        try:
            while True:
                node.tag.clear()
                spin_for(node, 0.5)
                if node.tag:
                    p = node.tag[-1]
                    print(f'  x {p.x:6.2f}   y {p.y:6.2f}', flush=True)
                else:
                    print('  (no position: the tag computes no est)', flush=True)
        except KeyboardInterrupt:
            pass
        return

    node.tag.clear(); node.quality.clear(); node.anchor_rng.clear()
    spin_for(node, args.secs)
    n_rng = max((len(v) for v in node.anchor_rng.values()), default=0)
    print(f'range readings: {n_rng} in {args.secs:.0f} s; tag positions (est): {len(node.tag)}')
    print('anchors (coordinates reported by the tag):')
    for a, p in sorted(node.anchor_pos.items()):
        print(f'  {a}  x {p.x:6.2f}  y {p.y:6.2f}  z {p.z:5.2f}')
    if n_rng == 0 and not node.tag:
        print('\nNO DATA from the UWB driver: workspace not sourced or wrong ROS_DOMAIN_ID? node'
              ' /dwm1001_les_mode not running? the tag sees no anchor (off, other network)?')
        print('  check: echo $ROS_DOMAIN_ID; ros2 node list | grep dwm; ros2 topic list | grep dwm')
        print('  if the tag was reset or reconfigured from the app after the driver started,'
              ' restart the driver: it configures the tag only at startup')
        return
    if len(node.tag) < 3:
        print('\nPROBLEM: the tag computes no position (no est). Anchor coordinates inconsistent'
              ' with the ranges? Compare them with the ranges below.')
        for a, r in sorted(node.anchor_rng.items()):
            print(f'  {a}  measured range {st.mean(r):5.2f} m')
        return
    xs, ys, zs = [p.x for p in node.tag], [p.y for p in node.tag], [p.z for p in node.tag]
    x, y, z = st.mean(xs), st.mean(ys), st.mean(zs)
    print(f'\nmean position: x {x:.3f}  y {y:.3f}  (z {z:.2f}, unreliable)')
    print(f'noise (rover still): x {st.pstdev(xs) * 100:.1f} cm  y {st.pstdev(ys) * 100:.1f} cm'
          + (f'; mean quality {st.mean(node.quality):.0f}' if node.quality else ''))
    print('\nanchor  measured range  range from the mean position  residual')
    worst = 0.0
    for a, r in sorted(node.anchor_rng.items()):
        if a not in node.anchor_pos:
            continue
        p = node.anchor_pos[a]
        d = math.dist((x, y, z), (p.x, p.y, p.z))
        worst = max(worst, abs(st.mean(r) - d))
        print(f'  {a}    {st.mean(r):5.2f} m         {d:5.2f} m                     {(st.mean(r) - d) * 100:+5.1f} cm')
    print('\nOK' if worst < 0.10 else '\nWARNING: residuals over 10 cm, check the anchor coordinates')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
