#!/usr/bin/env python3
"""Angle du mur devant le bras, mesure au LiDAR. AUCUN mouvement du robot.

Usage (robot immobile, face au mur / marqueur, RPLiDAR lance) :
    python3 wall_angle.py [--scans 30] [--sector 25]

Le cote du bras = repere Kobuki natif -X = angle LiDAR +/-180 deg (le repere
laser est fixe a 'base' avec yaw 0). Le script prend les points dans un secteur
de +/- 'sector' degres autour de cette direction, ajuste une droite (le mur)
et donne l'angle entre l'axe du robot (vers le bras) et la perpendiculaire du mur.

Convention : angle POSITIF = le mur est tourne dans le sens horaire vu de dessus
par rapport a l'axe du robot (a comparer avec le yaw camera en le mesurant aux
memes placements).
"""
import argparse
import math
import statistics
import sys

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
except ImportError:  # test du calcul hors robot
    rclpy = None
    Node = object

RANGE_MIN = 0.12
RANGE_MAX = 1.00


def wall_angle(ranges, angle_min, angle_inc, sector_deg=25.0):
    """Retourne (psi_deg, distance_m, n_points, rms_mm) ou None.

    psi = angle entre l'axe du robot (vers le bras) et la normale du mur.
    """
    r = np.asarray(ranges, dtype=np.float64)
    ang = angle_min + angle_inc * np.arange(len(r))
    d_ang = np.arctan2(np.sin(ang - math.pi), np.cos(ang - math.pi))  # 0 = direction du bras
    ok = np.isfinite(r) & (r >= RANGE_MIN) & (r <= RANGE_MAX) & \
        (np.abs(d_ang) <= math.radians(sector_deg))
    if int(ok.sum()) < 15:
        return None
    pts = np.stack([r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], axis=1)
    m = pts.mean(axis=0)
    u, s, vt = np.linalg.svd(pts - m, full_matrices=False)
    direction = vt[0]
    normal = np.array([-direction[1], direction[0]])
    if float(normal @ m) < 0:
        normal = -normal                     # normale orientee vers le mur
    resid = (pts - m) @ normal
    rms = float(np.sqrt(np.mean(resid ** 2)))
    f = np.array([-1.0, 0.0])                # axe du robot vers le bras (repere laser)
    psi = math.degrees(math.atan2(f[0] * normal[1] - f[1] * normal[0], float(f @ normal)))
    dist = float(normal @ m)
    return psi, dist, int(ok.sum()), rms * 1000.0


class Collector(Node):
    def __init__(self, n, sector):
        super().__init__('wall_angle')
        self.n, self.sector = n, sector
        self.rows = []
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        if len(self.rows) >= self.n:
            return
        res = wall_angle(msg.ranges, msg.angle_min, msg.angle_increment, self.sector)
        if res is not None:
            self.rows.append(res)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scans', type=int, default=30)
    ap.add_argument('--sector', type=float, default=25.0)
    opts = ap.parse_args()
    if rclpy is None:
        print('rclpy absent : lancez ce script sur le robot.')
        return 1
    rclpy.init()
    node = Collector(opts.scans, opts.sector)
    import time
    t0 = time.monotonic()
    try:
        while rclpy.ok() and len(node.rows) < opts.scans and time.monotonic() - t0 < 20.0:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    rows = list(node.rows)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    print(f'\n=========== ANGLE DU MUR (LiDAR, secteur +/-{opts.sector:.0f} deg) ===========')
    if not rows:
        print('Aucun mur exploitable : trop peu de points entre '
              f'{RANGE_MIN} et {RANGE_MAX} m dans le secteur du bras.')
        print('(Le bras ou la structure cache peut-etre le LiDAR de ce cote.)')
        return 2
    psi = [r[0] for r in rows]
    print(f'Scans utilises  : {len(rows)}')
    print(f'Points par scan : {int(statistics.median(r[2] for r in rows))}')
    print(f'Angle du mur    : {statistics.median(psi):+.2f} deg   '
          f'(ecart-type {statistics.pstdev(psi):.2f} deg)')
    print(f'Distance au mur : {statistics.median(r[1] for r in rows)*1000:.0f} mm (LiDAR)')
    print(f'Rugosite de la droite : {statistics.median(r[3] for r in rows):.1f} mm (rms)')
    print('===================================================================\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
