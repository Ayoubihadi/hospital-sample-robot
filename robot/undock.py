#!/usr/bin/env python3
"""Recul DROIT apres le docking, pour que Nav2 reparte avec de la place.
Utilise le recul de dock_aruco.py (garde LiDAR derriere : stop si obstacle a < 28 cm).
Usage : python3 undock.py --id 2 --dist 0.5
Renvoie toujours 0 (ne bloque jamais le cycle)."""
import argparse
import threading
import time

import rclpy

import dock_aruco as D


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--id', type=int, default=0)
    ap.add_argument('--dist', type=float, default=0.5)
    ap.add_argument('--to-z', type=float, default=None,
                    help='recule en ligne droite jusqu\'a cette distance au marqueur (m) au lieu de --dist')
    ap.add_argument('--speed', type=float, default=None,
                    help='vitesse du recul (m/s) ; par defaut : celle du docking ArUco (BACK_SPEED de dock_aruco.py)')
    a = ap.parse_args()
    paused = False       # le pont Nav2 reste actif (la mise en pause empechait Nav2 de repartir)
    rclpy.init()
    rig = D.DockRig(a.id, D.marker_size())
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(rig)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        t0 = time.monotonic()
        while rig.odom is None and time.monotonic() - t0 < 10.0:
            time.sleep(0.1)
        if rig.odom is None:
            print('recul impossible : /odom indisponible.')
            return 0
        rig.enable_motors()
        time.sleep(0.3)
        dist = min(a.dist, 0.8)
        if a.to_z is not None:
            m = rig.measure(n=10, timeout=3.0)
            if m is None:
                print('marqueur non vu : recul de %.2f m (--dist).' % dist)
            else:
                dist = max(0.0, min(a.to_z - m['z'], 1.2))
                print('marqueur a Z=%.0f mm : recul droit de %.0f mm pour arriver a Z=%.0f mm.'
                      % (m['z'] * 1000, dist * 1000, a.to_z * 1000))
        done, blocked = D.drive(rig, dist, speed=(a.speed if a.speed is not None else D.BACK_SPEED), away=True, guard=True)
        if blocked:
            print('   RECUL STOPPE : obstacle LiDAR derriere (< %.0f cm) apres %.0f mm.' % (D.REAR_STOP * 100, done * 1000))
        print('recul termine.')
    except KeyboardInterrupt:
        print('Ctrl+C : arret.')
    finally:
        try:
            rig.stop()
        except Exception:
            pass
        if paused:
            D.bridge_signal('CONT')
        ex.shutdown()
        rig.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=2.0)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
