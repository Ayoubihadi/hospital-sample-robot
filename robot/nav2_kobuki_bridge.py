#!/usr/bin/env python3
"""Bridge Kobuki Nav2 - repere base_link tourne de 180 deg.

Commandes Nav2 (dans base_link) -> Kobuki (dans base) : x,y signes inverses,
rotation autour Z inchangee. /odom est reste dans le repere Kobuki natif ;
/odom_nav expose odometrie + twist dans base_link pour Nav2.

MODE DE COMPATIBILITE AVEC LE BRIDGE INITIAL VALIDE:
input_cmd_topic = /cmd_vel_smoothed par defaut, AVANT collision_monitor.
ATTENTION : ce routage contourne l'action de securite du Collision Monitor.
Essais uniquement en zone degagee et sous surveillance.
Ce bridge ne modifie pas les ordres de l'ArUco (publies directement vers Kobuki).
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Nav2KobukiBridge(Node):
    def __init__(self):
        super().__init__('nav2_kobuki_bridge')
        self.declare_parameter('input_cmd_topic', '/cmd_vel_smoothed')
        self.declare_parameter('command_timeout_sec', 0.35)
        input_topic = self.get_parameter('input_cmd_topic').value
        self.command_timeout = float(self.get_parameter('command_timeout_sec').value)
        if not isinstance(input_topic, str) or not input_topic.startswith('/'):
            raise ValueError('input_cmd_topic doit etre un nom absolu de topic')
        if not (0.20 <= self.command_timeout <= 1.0):
            raise ValueError('command_timeout_sec doit etre entre 0.20 et 1.0 s')

        self.last_cmd_time = None
        self.safety_zero_sent = False
        self.timeout_zeros_remaining = 0
        self.cmd_pub = self.create_publisher(Twist, '/commands/velocity', 10)
        self.cmd_sub = self.create_subscription(Twist, input_topic, self.cmd_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom_nav', 20)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 20)
        self.watchdog_timer = self.create_timer(0.05, self.watchdog_callback)
        self.get_logger().info(
            f'Bridge actif : {input_topic} -> /commands/velocity ; '
            f'/odom -> /odom_nav ; timeout={self.command_timeout:.2f}s')

    def cmd_callback(self, msg):
        vals=(msg.linear.x,msg.linear.y,msg.linear.z,
              msg.angular.x,msg.angular.y,msg.angular.z)
        if not all(math.isfinite(float(v)) for v in vals):
            self.get_logger().error('Twist non-fini refuse, zero de securite')
            self.publish_zero()
            return
        out=Twist()
        out.linear.x=-msg.linear.x
        out.linear.y=-msg.linear.y
        out.linear.z=msg.linear.z
        out.angular.x=-msg.angular.x
        out.angular.y=-msg.angular.y
        out.angular.z=msg.angular.z
        self.last_cmd_time=time.monotonic()
        self.safety_zero_sent=False
        self.timeout_zeros_remaining=3
        self.cmd_pub.publish(out)

    def publish_zero(self):
        self.cmd_pub.publish(Twist())

    def watchdog_callback(self):
        if self.last_cmd_time is None:
            # On doit rester sans mouvement tant qu'aucune commande Nav2 n'arrive.
            if not self.safety_zero_sent:
                self.publish_zero()
                self.safety_zero_sent=True
            return
        if time.monotonic()-self.last_cmd_time > self.command_timeout:
            # Un court train de ZERO suffit au stop. NE PAS publier ZERO
            # indefiniment : cela generait le docking ArUco autonome lorsqu'il
            # publie directement vers /commands/velocity sans SIGSTOP du bridge.
            if self.timeout_zeros_remaining > 0:
                self.publish_zero()
                self.timeout_zeros_remaining -= 1
            if not self.safety_zero_sent:
                self.get_logger().warn('Watchdog bridge: commande Nav2 absente -> ZERO')
                self.safety_zero_sent=True

    def odom_callback(self, msg):
        out=Odometry()
        out.header=msg.header
        out.child_frame_id='base_link'
        out.pose.pose.position=msg.pose.pose.position
        q=msg.pose.pose.orientation
        # q_odom_baselink = q_odom_base * Rz(pi), bases de meme origine.
        out.pose.pose.orientation.x=q.y
        out.pose.pose.orientation.y=-q.x
        out.pose.pose.orientation.z=q.w
        out.pose.pose.orientation.w=-q.z
        out.pose.covariance=list(msg.pose.covariance)
        out.twist.twist.linear.x=-msg.twist.twist.linear.x
        out.twist.twist.linear.y=-msg.twist.twist.linear.y
        out.twist.twist.linear.z=msg.twist.twist.linear.z
        out.twist.twist.angular.x=-msg.twist.twist.angular.x
        out.twist.twist.angular.y=-msg.twist.twist.angular.y
        out.twist.twist.angular.z=msg.twist.twist.angular.z
        # 6x6 covariance transformation for child frame rotated by PI.
        signs=(-1.,-1.,1.,-1.,-1.,1.)
        out.twist.covariance=[float(msg.twist.covariance[6*i+j])*signs[i]*signs[j]
                              for i in range(6) for j in range(6)]
        self.odom_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node=Nav2KobukiBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Arret explicite sauf si OS tue brutalement le processus.
        try:
            node.publish_zero()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
