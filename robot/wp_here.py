#!/usr/bin/env python3
"""Affiche la pose actuelle du robot (AMCL) sous forme d'un bloc a copier dans hadi_waypoints.yaml.
Usage : python3 wp_here.py [nom]      (ex : python3 wp_here.py porte_lab1)
Ne bouge pas le robot : poser le robot a la main au bon endroit, puis lancer."""
import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else 'nouveau_point'
    rclpy.init()
    node = Node('wp_here')
    got = []
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: got.append(m), 10)
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if got:
            break
    if not got:
        print("Pas de /amcl_pose : AMCL est-il lance et la pose initiale donnee ?")
        rclpy.shutdown()
        return
    p = got[-1].pose.pose
    yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
    print('%s:\n  x: %.4f\n  y: %.4f\n  yaw: %.4f' % (name, p.position.x, p.position.y, yaw))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
