#!/usr/bin/env python3
"""Compare trois mesures d'angle : odometrie, camera (yaw ArUco) et LiDAR (mur).

Le robot tourne de quelques degres (+6, -12, +6) devant le marqueur ; apres chaque
rotation, on mesure a l'arret : delta odometrie (reference), delta camera, delta LiDAR.

SECURITE (le bras touche le mur vers Z camera = 213 mm) :
  * depart OBLIGATOIRE avec Z camera >= 0,40 m, marqueur visible, |X| <= 0,15 m ;
  * rotations de 6 deg maximum, a 0,5 rad/s ; arret si Z < 0,30 m, marqueur perdu, Ctrl+C ;
  * sans --go : aucun mouvement, seulement la mesure de depart.

Usage :
    python3 angle_compare.py --marker-id 0          # essai a blanc
    python3 angle_compare.py --marker-id 0 --go
Il faut motion_calib.py, aruco_measure.py et wall_angle.py dans le meme dossier.
"""
import argparse
import math
import statistics
import sys
import threading
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from motion_calib import Rig, Z_MIN_START, Z_ABORT, X_MAX
from wall_angle import wall_angle

ROT_SPEED = 0.50
STEPS = [+6.0, -12.0, +6.0]       # deg, retour au point de depart
LEAD_DEG = 1.0                    # on coupe un peu avant : le robot continue ~1 deg


class Rig2(Rig):
    def __init__(self, marker_id, size):
        super().__init__(marker_id, size)
        self.scan_rows = []
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        res = wall_angle(msg.ranges, msg.angle_min, msg.angle_increment, 25.0)
        if res is not None:
            with self.lock:
                self.scan_rows.append(res[0])
                if len(self.scan_rows) > 400:
                    del self.scan_rows[:200]

    def measure_both(self):
        with self.lock:
            self.scan_rows.clear()
        cam = self.measure()               # attend le calme, puis ~20 images
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            with self.lock:
                if len(self.scan_rows) >= 10:
                    break
            time.sleep(0.05)
        with self.lock:
            lid = list(self.scan_rows)
        if cam is None or len(lid) < 6:
            return None
        cam['lidar'] = statistics.median(lid)
        return cam

    def rotate_by(self, deg, timeout=6.0):
        with self.lock:
            start = self.odom[2]
        sign = 1.0 if deg > 0 else -1.0
        stop_at = abs(math.radians(deg)) - math.radians(LEAD_DEG)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                d = self.odom[2] - start
            if abs(d) >= stop_at:
                break
            self.cmd(0.0, sign * ROT_SPEED)
            time.sleep(0.05)
        self.stop()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--marker-id', type=int, required=True, choices=(0, 1, 2, 3))
    ap.add_argument('--go', action='store_true')
    opts = ap.parse_args()

    size = 0.1
    try:
        from aruco_calibration import load_calibrations
        size = float(load_calibrations()['marker_size_m'])
    except Exception:
        pass

    rclpy.init()
    rig = Rig2(opts.marker_id, size)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(rig)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    code, results = 0, []
    try:
        t0 = time.monotonic()
        while (rig.K is None or rig.odom is None) and time.monotonic() - t0 < 10.0:
            time.sleep(0.1)
        m = rig.measure_both()
        if m is None:
            print('ARRET : marqueur, /odom ou LiDAR indisponible.')
            return 2
        print(f'Depart : X={m["x"]*1000:+.1f} mm  Z={m["z"]*1000:.1f} mm  '
              f'yaw camera={m["yaw"]:+.2f} deg  angle mur LiDAR={m["lidar"]:+.2f} deg')
        if m['z'] < Z_MIN_START:
            print(f'ARRET : Z={m["z"]*1000:.0f} mm < {Z_MIN_START*1000:.0f} mm. '
                  'Reculez le robot a la main (>= 0,40 m camera), puis relancez.')
            return 3
        if abs(m['x']) > X_MAX:
            print('ARRET : marqueur trop decentre. Recentrez le robot.')
            return 3
        if not opts.go:
            print('Essai a blanc : aucun mouvement. Ajoutez --go pour executer.')
            return 0
        rig.enable_motors()
        time.sleep(0.3)
        for i, deg in enumerate(STEPS, 1):
            if m['z'] < Z_ABORT:
                print('ARRET : trop pres du mur.')
                code = 4
                break
            rig.rotate_by(deg)
            m1 = rig.measure_both()
            if m1 is None:
                print('ARRET : mesure perdue apres rotation.')
                code = 5
                break
            d_odom = math.degrees(m1['odom'][2] - m['odom'][2])
            results.append((i, d_odom, m1['yaw'] - m['yaw'], m1['lidar'] - m['lidar'],
                            (m1['x'] - m['x']) * 1000.0))
            print(f'[{i}/{len(STEPS)}] demande {deg:+.0f} deg : odom {d_odom:+.2f} | '
                  f'camera {results[-1][2]:+.2f} | LiDAR {results[-1][3]:+.2f} | '
                  f'dX {results[-1][4]:+.1f} mm')
            m = m1
    except KeyboardInterrupt:
        print('\nCtrl+C : arret.')
        code = 6
    finally:
        try:
            rig.stop()
        except Exception:
            pass
        if results:
            print('\n=========== SYNTHESE (reference = odometrie) ===========')
            print('rot |  odom (deg) | camera (deg) | LiDAR (deg) | camera/odom | LiDAR/odom')
            for i, o, c, l, dx in results:
                rc = c / o if abs(o) > 0.3 else float('nan')
                rl = l / o if abs(o) > 0.3 else float('nan')
                print(f' {i}  | {o:+10.2f}  | {c:+11.2f}  | {l:+10.2f}  | {rc:+10.2f}  | {rl:+9.2f}')
            print('Un bon capteur donne un rapport proche de +1 ou de -1, toujours le meme signe.')
            print('========================================================\n')
        executor.shutdown()
        rig.destroy_node()
        rclpy.shutdown()
        spin.join(timeout=2.0)
    return code


if __name__ == '__main__':
    sys.exit(main())
