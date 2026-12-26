#!/usr/bin/env python3
"""Calibration des petits mouvements du Kobuki, MESURES PAR LA CAMERA.

Le robot fait de courtes impulsions de rotation et d'avance/recul devant un
marqueur ArUco ; la camera mesure ce qui s'est vraiment passe (precision ~0,03 deg).
On en deduit le plus petit pas possible, la zone morte et le gain des roues.

SECURITE (le bras touche le mur vers Z = 213 mm) :
  * depart OBLIGATOIRE avec Z camera >= 0,40 m, marqueur visible, |X| <= 0,15 m ;
  * arret immediat si Z < 0,30 m, si le marqueur est perdu ou au moindre Ctrl+C ;
  * aucune impulsion vers le mur si Z < 0,36 m ;
  * rotations <= 0,5 s a 0,5 rad/s, avances <= 0,3 s a 0,06 m/s.
Sans --go le script ne bouge PAS : il mesure et affiche le plan.

Usage :
    python3 motion_calib.py --marker-id 0            # essai a blanc, aucun mouvement
    python3 motion_calib.py --marker-id 0 --go       # execute les impulsions
Fichier de sortie : motion_calib.csv
"""
import argparse
import csv
import math
import statistics
import sys
import threading
import time

import numpy as np
import cv2

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, CameraInfo
    from cv_bridge import CvBridge
except ImportError:  # permet de tester le calcul hors robot
    rclpy = None
    Node = object

try:
    from kobuki_ros_interfaces.msg import MotorPower
except Exception:
    MotorPower = None

from aruco_measure import make_detector, pose_standard

LIN_SIGN = -1.0       # vers le marqueur / le bras = linear.x NEGATIF dans le repere Kobuki
ROT_SPEED = 0.50      # rad/s (au-dessus de la zone morte observee)
LIN_SPEED = 0.06      # m/s
ROT_DURATIONS = [0.05, 0.10, 0.15, 0.20, 0.30, 0.50]
LIN_DURATIONS = [0.10, 0.20, 0.30]
Z_MIN_START = 0.40
Z_ABORT = 0.30
Z_NO_FORWARD = 0.36
X_MAX = 0.15
SETTLE = 0.8
MEASURE_N = 20
NOMOVE_ROT_DEG = 0.10
NOMOVE_LIN_MM = 0.5


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Rig(Node):
    def __init__(self, marker_id, size):
        super().__init__('motion_calib')
        self.marker_id = marker_id
        self.size = size
        self.detect = make_detector()
        self.bridge = CvBridge()
        self.K = None
        self.dist = None
        self.lock = threading.Lock()
        self.samples = []
        self.last_seen = 0.0
        self.odom = None            # (x, y, yaw_unwrapped)
        self._yaw_prev = None
        self._yaw_unw = 0.0
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.on_info, qos)
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.on_image, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.pub = self.create_publisher(Twist, '/commands/velocity', 10)
        self.motor_pub = (self.create_publisher(MotorPower, '/commands/motor_power', 10)
                          if MotorPower is not None else None)

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist = np.array(msg.d, dtype=np.float64)

    def on_image(self, msg):
        if self.K is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        corners, ids = self.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if ids is None:
            return
        for corner, mid in zip(corners, ids.flatten()):
            if int(mid) == self.marker_id:
                x, z, yaw = pose_standard(corner, self.size, self.K, self.dist)
                with self.lock:
                    self.samples.append((x, z, yaw))
                    self.last_seen = time.monotonic()
                break

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            if self._yaw_prev is not None:
                self._yaw_unw += wrap(yaw - self._yaw_prev)
            self._yaw_prev = yaw
            self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, self._yaw_unw)

    # ---- commandes ----
    def cmd(self, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub.publish(t)

    def stop(self):
        for _ in range(10):
            self.cmd(0.0, 0.0)
            time.sleep(0.02)

    def enable_motors(self):
        if self.motor_pub is not None:
            m = MotorPower()
            m.state = 1
            self.motor_pub.publish(m)

    def pulse(self, lin, ang, dur):
        end = time.monotonic() + dur
        while time.monotonic() < end:
            self.cmd(lin, ang)
            time.sleep(0.05)
        self.stop()

    def measure(self, n=MEASURE_N, settle=SETTLE, timeout=4.0):
        time.sleep(settle)
        with self.lock:
            self.samples.clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if len(self.samples) >= n:
                    break
            time.sleep(0.05)
        with self.lock:
            rows = list(self.samples)
            odom = self.odom
        if len(rows) < max(8, n // 2) or odom is None:
            return None
        cols = list(zip(*rows))
        return {'x': statistics.median(cols[0]), 'z': statistics.median(cols[1]),
                'yaw': statistics.median(cols[2]), 'odom': odom}


def build_plan(reps):
    plan = []
    for _ in range(reps):
        for d in ROT_DURATIONS:
            for sign in (+1, -1):
                plan.append(('rot', sign, d))
    for _ in range(reps):
        for d in LIN_DURATIONS:
            for sign in (-1, +1):      # -1 = recule (s'eloigne), +1 = vers le mur
                plan.append(('lin', sign, d))
    return plan


def summarize(rows):
    """rows : dicts avec kind, sign, dur, odom_d, cam_dyaw, cam_dx, cam_dz (mm / deg)."""
    groups = {}
    for r in rows:
        groups.setdefault((r['kind'], r['sign'], r['dur']), []).append(r)
    lines = []
    for (kind, sign, dur), g in sorted(groups.items()):
        if kind == 'rot':
            cam = [r['cam_dyaw'] for r in g]
            odo = [r['odom_d'] for r in g]
            moved = [abs(v) >= NOMOVE_ROT_DEG for v in cam]
            med = statistics.median(cam)
            lines.append(
                f'ROT {"+" if sign > 0 else "-"} {dur:4.2f}s : camera {med:+7.3f} deg '
                f'(odom {statistics.median(odo):+7.3f}) ; pas de mouvement : '
                f'{moved.count(False)}/{len(g)} ; taux {med / dur:+6.2f} deg/s')
        else:
            cam = [r['cam_dz'] for r in g]
            odo = [r['odom_d'] for r in g]
            moved = [abs(v) >= NOMOVE_LIN_MM for v in cam]
            med = statistics.median(cam)
            lines.append(
                f'LIN {"vers mur" if sign > 0 else "recule  "} {dur:4.2f}s : '
                f'camera dZ {med:+7.2f} mm (odom {statistics.median(odo):+7.2f} mm) ; '
                f'pas de mouvement : {moved.count(False)}/{len(g)}')
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--marker-id', type=int, required=True, choices=(0, 1, 2, 3))
    ap.add_argument('--reps', type=int, default=2)
    ap.add_argument('--go', action='store_true', help='autorise les mouvements')
    ap.add_argument('--out', default='motion_calib.csv')
    opts = ap.parse_args()
    if rclpy is None:
        print('rclpy absent : lancez ce script sur le robot.')
        return 1

    size = 0.1
    try:
        from aruco_calibration import load_calibrations
        size = float(load_calibrations()['marker_size_m'])
    except Exception as exc:
        print(f'(taille du marqueur par defaut 0.1 m : {exc})')

    rclpy.init()
    rig = Rig(opts.marker_id, size)
    spin = threading.Thread(target=rclpy.spin, args=(rig,), daemon=True)
    spin.start()
    rows, code = [], 0
    try:
        t0 = time.monotonic()
        while (rig.K is None or rig.odom is None) and time.monotonic() - t0 < 10.0:
            time.sleep(0.1)
        m = rig.measure()
        if m is None:
            print('ARRET : marqueur non vu ou /odom absent.')
            return 2
        print(f'Depart : X={m["x"]*1000:+.1f} mm  Z={m["z"]*1000:.1f} mm  yaw={m["yaw"]:+.2f} deg')
        if m['z'] < Z_MIN_START:
            print(f'ARRET : Z={m["z"]*1000:.0f} mm < {Z_MIN_START*1000:.0f} mm. '
                  'Reculez le robot a la main (le bras est a ~213 mm du mur), puis relancez.')
            return 3
        if abs(m['x']) > X_MAX:
            print(f'ARRET : |X|={abs(m["x"])*1000:.0f} mm > {X_MAX*1000:.0f} mm. Recentrez le robot.')
            return 3
        plan = build_plan(opts.reps)
        print(f'Plan : {len(plan)} impulsions.')
        if not opts.go:
            print('Essai a blanc (sans --go) : aucun mouvement. Ajoutez --go pour executer.')
            return 0
        rig.enable_motors()
        time.sleep(0.3)
        for i, (kind, sign, dur) in enumerate(plan, 1):
            if m['z'] < Z_ABORT:
                print(f'ARRET : Z={m["z"]*1000:.0f} mm < {Z_ABORT*1000:.0f} mm.')
                code = 4
                break
            if kind == 'lin' and sign > 0 and m['z'] < Z_NO_FORWARD:
                print(f'[{i}/{len(plan)}] avance vers le mur sautee (Z={m["z"]*1000:.0f} mm).')
                continue
            if kind == 'rot':
                rig.pulse(0.0, sign * ROT_SPEED, dur)
            else:
                rig.pulse(LIN_SIGN * sign * LIN_SPEED, 0.0, dur)
            m1 = rig.measure()
            if m1 is None:
                print('ARRET : marqueur perdu apres une impulsion.')
                code = 5
                break
            o0, o1 = m['odom'], m1['odom']
            if kind == 'rot':
                odom_d = math.degrees(o1[2] - o0[2])
            else:
                odom_d = math.hypot(o1[0] - o0[0], o1[1] - o0[1]) * 1000.0
                # signe : vers le mur = Z camera qui diminue
                odom_d = -odom_d if sign > 0 else odom_d
            row = {'kind': kind, 'sign': sign, 'dur': dur, 'odom_d': odom_d,
                   'cam_dyaw': m1['yaw'] - m['yaw'],
                   'cam_dx': (m1['x'] - m['x']) * 1000.0,
                   'cam_dz': (m1['z'] - m['z']) * 1000.0}
            rows.append(row)
            print(f'[{i:2d}/{len(plan)}] {kind} {"+" if sign > 0 else "-"} {dur:.2f}s : '
                  f'odom {odom_d:+7.2f} | camera dYaw {row["cam_dyaw"]:+6.3f} deg, '
                  f'dX {row["cam_dx"]:+6.2f} mm, dZ {row["cam_dz"]:+6.2f} mm')
            m = m1
    except KeyboardInterrupt:
        print('\nCtrl+C : arret.')
        code = 6
    finally:
        try:
            rig.stop()
        except Exception:
            pass
        if rows:
            with open(opts.out, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
            print(f'\nResultats : {opts.out}')
            print('\n=========== SYNTHESE ===========')
            for line in summarize(rows):
                print(line)
            print('================================')
        rig.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
