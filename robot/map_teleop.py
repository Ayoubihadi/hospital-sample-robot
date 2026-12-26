#!/usr/bin/env python3
"""Teleop LENT pour cartographier (une touche = le robot continue jusqu'a ESPACE).

Publie directement sur /commands/velocity (repere Kobuki natif) :
    w = avancer VERS LE BRAS (linear.x NEGATIF)      s = reculer (bras derriere)
    a = tourner a gauche (antihoraire)               d = tourner a droite
    ESPACE = arret                                   + / - = vitesse d'avance (0.05 a 0.15 m/s)
    q ou Ctrl+C = arret et quitter

Depart : robot sur la marque `initial`, bras RENTRE, arret physique a la main.
Le robot ne bouge PAS tant que vous n'avez pas appuye sur w, s, a ou d.
Si la connexion ssh tombe : le script envoie zero en quittant ; gardez l'arret physique a portee.
"""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

try:
    from kobuki_ros_interfaces.msg import MotorPower
except Exception:
    MotorPower = None

LIN_SIGN = -1.0        # vers le bras = linear.x NEGATIF (repere Kobuki natif)
ROT = 0.50             # rad/s (au-dessus de la zone morte du Kobuki)
LIN_MIN, LIN_MAX, LIN_STEP = 0.05, 0.15, 0.01
RATE = 20.0            # Hz de publication


class Tele(Node):
    def __init__(self):
        super().__init__('map_teleop')
        self.pub = self.create_publisher(Twist, '/commands/velocity', 10)
        self.mp = (self.create_publisher(MotorPower, '/commands/motor_power', 10)
                   if MotorPower is not None else None)

    def send(self, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub.publish(t)

    def enable(self):
        if self.mp is not None:
            m = MotorPower()
            m.state = 1
            self.mp.publish(m)


def main():
    rclpy.init()
    node = Tele()
    node.enable()
    speed = 0.10
    lin = ang = 0.0
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print(__doc__)
    print('Pret. Vitesse d\'avance : %.2f m/s' % speed)
    try:
        tty.setcbreak(fd)
        dt = 1.0 / RATE
        while rclpy.ok():
            t0 = time.monotonic()
            r, _, _ = select.select([sys.stdin], [], [], 0.0)
            if r:
                k = sys.stdin.read(1)
                if k == 'w':
                    lin, ang = LIN_SIGN * speed, 0.0
                elif k == 's':
                    lin, ang = -LIN_SIGN * speed, 0.0
                elif k == 'a':
                    lin, ang = 0.0, ROT
                elif k == 'd':
                    lin, ang = 0.0, -ROT
                elif k == ' ':
                    lin = ang = 0.0
                elif k in '+=':
                    speed = min(LIN_MAX, speed + LIN_STEP)
                    if lin:
                        lin = LIN_SIGN * speed * (1 if lin * LIN_SIGN > 0 else -1)
                    print('\rvitesse %.2f m/s   ' % speed, end='', flush=True)
                elif k in '-_':
                    speed = max(LIN_MIN, speed - LIN_STEP)
                    if lin:
                        lin = LIN_SIGN * speed * (1 if lin * LIN_SIGN > 0 else -1)
                    print('\rvitesse %.2f m/s   ' % speed, end='', flush=True)
                elif k in ('q', '\x03'):
                    break
            elif not sys.stdin.isatty():
                break
            node.send(lin, ang)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        for _ in range(15):
            node.send(0.0, 0.0)
            time.sleep(0.02)
        print('\nARRET envoye.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
