#!/usr/bin/env python3
"""Mesure ArUco A L'ARRET : aucune commande de mouvement n'est envoyee.

Usage (robot immobile, marqueur visible, RealSense lancee) :
    python3 aruco_measure.py --marker-id 0 [--samples 40]

Le script collecte N images, calcule la MEDIANE et l'ecart-type de X, Z, yaw
(meme convention que le docking actuel) et les compare aux cibles de
aruco_calibration.yaml. Il sert a verifier la repetabilite de la mesure
AVANT d'ecrire de nouveaux mouvements.
"""
import argparse
import math
import statistics
import sys
import time

import cv2
import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, CameraInfo
    from cv_bridge import CvBridge
except ImportError:  # permet de tester les fonctions de calcul hors robot
    rclpy = None
    Node = object

# Seuils d'acceptation pour autoriser le bras (repris de full_cycle).
ARM_X_MM, ARM_YAW_DEG, ARM_Z_MM = 20.0, 1.5, 10.0
# Seuils fins du docking actuel.
FINE_X_MM, FINE_YAW_DEG, FINE_Z_MM = 5.0, 0.6, 10.0


def make_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return lambda gray: detector.detectMarkers(gray)[:2]
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)[:2]


def object_points(size):
    h = size / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def yaw_deg_from_rvec(rvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    return math.degrees(math.atan2(float(R[2, 0]), float(R[0, 0])))


def pose_standard(corner, size, K, dist):
    """Meme estimateur que le docking actuel (x, z en m ; yaw en degres)."""
    corner = np.asarray(corner, dtype=np.float64).reshape(4, 2)
    if hasattr(cv2.aruco, 'estimatePoseSingleMarkers'):
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers([corner], size, K, dist)
        rvec, tvec = rvecs[0][0], tvecs[0][0]
    else:
        ok, rvec, tvec = cv2.solvePnP(object_points(size), corner, K, dist,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise RuntimeError('solvePnP a echoue')
        rvec, tvec = rvec.ravel(), tvec.ravel()
    return float(tvec[0]), float(tvec[2]), yaw_deg_from_rvec(rvec)


def pose_ippe(corner, size, K, dist):
    """Estimation IPPE_SQUARE + rapport d'ambiguite (pres de 1 = pose douteuse)."""
    corner = np.asarray(corner, dtype=np.float64).reshape(4, 2)
    obj = object_points(size)
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
        obj, corner, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if n < 1:
        raise RuntimeError('IPPE a echoue')
    errs = [float(e) for e in np.asarray(errs).ravel()]
    order = sorted(range(len(errs)), key=lambda i: errs[i])
    best = order[0]
    ratio = errs[order[1]] / max(errs[best], 1e-9) if len(order) > 1 else float('inf')
    return (float(tvecs[best].ravel()[0]), float(tvecs[best].ravel()[2]),
            yaw_deg_from_rvec(rvecs[best]), ratio)


def side_pixels(corner):
    c = np.asarray(corner, dtype=np.float64).reshape(4, 2)
    return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))


def summarize(values):
    med = statistics.median(values)
    sd = statistics.pstdev(values) if len(values) > 1 else 0.0
    return med, sd


class MeasureNode(Node):
    def __init__(self, marker_id, samples, size, timeout):
        super().__init__('aruco_measure')
        self.marker_id = marker_id
        self.samples = samples
        self.size = size
        self.timeout = timeout
        self.detect = make_detector()
        self.bridge = CvBridge()
        self.K = None
        self.dist = None
        self.rows = []
        self.t0 = time.monotonic()
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info',
                                 self.on_info, qos)
        self.create_subscription(Image, '/camera/camera/color/image_raw',
                                 self.on_image, qos)
        self.done = False

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist = np.array(msg.d, dtype=np.float64)

    def on_image(self, msg):
        if self.K is None or self.done:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        corners, ids = self.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if ids is None:
            return
        for corner, mid in zip(corners, ids.flatten()):
            if int(mid) != self.marker_id:
                continue
            x, z, yaw = pose_standard(corner, self.size, self.K, self.dist)
            xi, zi, yawi, ratio = pose_ippe(corner, self.size, self.K, self.dist)
            self.rows.append((x, z, yaw, xi, zi, yawi, ratio, side_pixels(corner)))
            break

    def finished(self):
        return len(self.rows) >= self.samples or time.monotonic() - self.t0 > self.timeout


def report(rows, marker_id, target):
    n = len(rows)
    print(f'\n=========== MESURE ArUco ID{marker_id}  ({n} images) ===========')
    if n == 0:
        print('Aucune detection : marqueur non visible, mauvais ID ou trop loin.')
        return
    cols = list(zip(*rows))
    x_med, x_sd = summarize([v * 1000.0 for v in cols[0]])
    z_med, z_sd = summarize([v * 1000.0 for v in cols[1]])
    y_med, y_sd = summarize(cols[2])
    r_med, _ = summarize(cols[6])
    px_med, _ = summarize(cols[7])
    print(f'Taille du marqueur dans l image : {px_med:.0f} px de cote')
    print(f'                  mediane    ecart-type')
    print(f'X   (mm)        {x_med:+9.2f}   {x_sd:8.2f}')
    print(f'Z   (mm)        {z_med:9.2f}   {z_sd:8.2f}')
    print(f'Yaw (deg) std   {y_med:+9.3f}   {y_sd:8.3f}   (estimateur du docking actuel)')
    print(f'Ambiguite de pose (IPPE) : {r_med:.2f}  (proche de 1 = le yaw d une seule image est peu fiable)')
    if target:
        ex = x_med - target['x_target'] * 1000.0
        ez = z_med - target['z_target'] * 1000.0
        ey = y_med - target['yaw_target_deg']
        print(f'\nCibles calibrees : X={target["x_target"]*1000:+.2f} mm, '
              f'Yaw={target["yaw_target_deg"]:+.3f} deg, Z={target["z_target"]*1000:.2f} mm')
        print(f'ERREURS          : X={ex:+.2f} mm, Yaw={ey:+.3f} deg, Z={ez:+.2f} mm')
        arm = abs(ex) <= ARM_X_MM and abs(ey) <= ARM_YAW_DEG and abs(ez) <= ARM_Z_MM
        fine = abs(ex) <= FINE_X_MM and abs(ey) <= FINE_YAW_DEG and abs(ez) <= FINE_Z_MM
        print(f'Seuils bras ({ARM_X_MM:.0f} mm / {ARM_YAW_DEG} deg / {ARM_Z_MM:.0f} mm) : '
              f'{"OK" if arm else "HORS TOLERANCE"}')
        print(f'Seuils fins ({FINE_X_MM:.0f} mm / {FINE_YAW_DEG} deg / {FINE_Z_MM:.0f} mm) : '
              f'{"OK" if fine else "hors tolerance"}')
    print('Repetabilite de la MESURE (ecart-type) : '
          'ce n est pas la precision du robot, seulement celle de la camera.')
    print('==========================================================\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--marker-id', type=int, required=True, choices=(0, 1, 2, 3))
    ap.add_argument('--samples', type=int, default=40)
    ap.add_argument('--timeout', type=float, default=20.0)
    ap.add_argument('--size', type=float, default=None, help='cote du marqueur (m)')
    opts = ap.parse_args()
    if rclpy is None:
        print('rclpy absent : lancez ce script sur le robot.')
        return 1

    target, size = None, opts.size or 0.1
    try:
        from aruco_calibration import load_calibrations, get_station
        cfg = load_calibrations()
        target = get_station(opts.marker_id, cfg)
        if opts.size is None:
            size = float(cfg['marker_size_m'])
    except Exception as exc:
        print(f'(calibration non lue : {exc})')

    rclpy.init()
    node = MeasureNode(opts.marker_id, opts.samples, size, opts.timeout)
    try:
        while rclpy.ok() and not node.finished():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        rows = list(node.rows)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    report(rows, opts.marker_id, target)
    return 0


if __name__ == '__main__':
    sys.exit(main())
