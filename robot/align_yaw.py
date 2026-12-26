#!/usr/bin/env python3
"""Alignement en yaw devant un marqueur ArUco (rotation sur place uniquement).

Le robot tourne par petits pas jusqu'a ce que le yaw camera soit proche de 0.
Cible = yaw de calibration (pas 0). Convention mesuree (angle_compare) : camera = -1,25 x odometrie  =>  pour annuler
un yaw camera y, on tourne de +0,8 * y degres (positif = anti-horaire).

SECURITE : aucune translation, seulement des rotations <= 8 deg ; depart exige
Z camera >= 0,40 m et |X| <= 0,15 m ; arret si Z < 0,30 m ; sans --go : mesure seule.

Usage :
    python3 align_yaw.py --marker-id 0
    python3 align_yaw.py --marker-id 0 --go
Il faut angle_compare.py, motion_calib.py, aruco_measure.py, wall_angle.py dans le meme dossier.
"""
import argparse
import sys
import threading
import time

import rclpy

from angle_compare import Rig2
from motion_calib import Z_MIN_START, Z_ABORT, X_MAX

GAIN = 0.8          # deg odometrie par deg de yaw camera
TOL_DEG = 0.5       # on s'arrete quand |yaw camera| <= TOL
MIN_STEP = 1.0      # en dessous, le Kobuki ne bouge pas de facon fiable
MAX_STEP = 8.0
MAX_ITER = 5
# yaw de calibration (bras aligne), deg, depuis aruco_calibration.yaml
# ID0 : pose finale du bras DANS le support (bac), mesuree a la main le 16/12 avec
# aruco_measure.py --samples 40 (1280x720) : X -28.94 mm, Z 326.24 mm, yaw +3.392 deg.
# ID1-3 : anciennes valeurs, NON verifiees (a refaire plus tard).
CALIB_YAW = {0: 3.392, 1: 0.902, 2: 2.0255, 3: 2.0283}   # ID2-3 anciens, non verifies
TARGET_X_MM = {0: -28.94, 1: -3.76}
TARGET_Z_MM = {0: 326.24, 1: 334.73}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--marker-id', type=int, required=True, choices=(0, 1, 2, 3))
    ap.add_argument('--go', action='store_true')
    ap.add_argument('--target-yaw', type=float, default=None,
                    help='yaw cible en deg (defaut : yaw de calibration du marqueur)')
    opts = ap.parse_args()

    target = opts.target_yaw if opts.target_yaw is not None else CALIB_YAW[opts.marker_id]
    print(f'Cible : yaw = {target:+.3f} deg (calibration)')
    rclpy.init()
    rig = Rig2(opts.marker_id, 0.1)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(rig)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    code = 0
    try:
        t0 = time.monotonic()
        while (rig.K is None or rig.odom is None) and time.monotonic() - t0 < 10.0:
            time.sleep(0.1)
        m = rig.measure()
        if m is None:
            print('ARRET : marqueur ou /odom indisponible.')
            return 2
        print(f'Depart : X={m["x"]*1000:+.1f} mm  Z={m["z"]*1000:.0f} mm  yaw={m["yaw"]:+.2f} deg')
        if m['z'] < Z_MIN_START or abs(m['x']) > X_MAX:
            print('ARRET : place le robot a >= 0,40 m (camera) et a peu pres centre, puis relance.')
            return 3
        if not opts.go:
            print('Essai a blanc : aucun mouvement. Ajoutez --go.')
            return 0
        rig.enable_motors()
        time.sleep(0.3)
        for it in range(1, MAX_ITER + 1):
            y = m['yaw'] - target
            if abs(y) <= TOL_DEG:
                print(f'OK : yaw {y:+.2f} deg dans la tolerance (+/-{TOL_DEG}).')
                break
            if m['z'] < Z_ABORT:
                print('ARRET : trop pres du mur.')
                code = 4
                break
            step = max(-MAX_STEP, min(MAX_STEP, GAIN * y))
            if abs(step) < MIN_STEP:
                print(f'Reste {y:+.2f} deg : trop petit pour le Kobuki (pas < {MIN_STEP} deg). Fin.')
                break
            rig.rotate_by(step)
            m = rig.measure()
            if m is None:
                print('ARRET : marqueur perdu.')
                code = 5
                break
            print(f'[{it}] rotation {step:+.1f} deg -> yaw={m["yaw"]:+.2f} deg  X={m["x"]*1000:+.1f} mm')
        if m is not None:
            print(f'FINAL : yaw={m["yaw"]:+.2f} deg  X={m["x"]*1000:+.1f} mm  Z={m["z"]*1000:.0f} mm')
    except KeyboardInterrupt:
        print('\nCtrl+C : arret.')
        code = 6
    finally:
        try:
            rig.stop()
        except Exception:
            pass
        executor.shutdown()
        rig.destroy_node()
        rclpy.shutdown()
        spin.join(timeout=2.0)
    return code


if __name__ == '__main__':
    sys.exit(main())
