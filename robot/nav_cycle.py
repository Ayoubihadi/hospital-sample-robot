#!/usr/bin/env python3
"""Cycle complet Nav2 SANS ArUco : envoie les buts un par un et attend chaque arrivee.

Ordre par defaut : storage_pickup -> lab1_point1 -> lab1_point2 -> lab2 -> initial
Les points sont lus dans hadi_waypoints.yaml (x, y, yaw en rad, dans la carte hadi_map).
Un point a `null` n'est pas encore releve : le script refuse de partir et le dit.

PREREQUIS : tout est lance (Kobuki, LiDAR, reperes, pont, map_server, AMCL, Nav2),
pose initiale donnee, robot SUR `initial`, bras RENTRE, arret physique a portee.
Sans --go, le script ne bouge PAS : il affiche le plan.

Usage :
    python3 nav_cycle.py                       # essai a blanc
    python3 nav_cycle.py --go                  # cycle complet
    python3 nav_cycle.py --go --only lab1_point1 lab1_point2     # quelques points seulement
    python3 nav_cycle.py --go --wait 10        # pause de 10 s a chaque point
    python3 nav_cycle.py --go --aruco --curve --arm   # cycle COMPLET avec le bras
    python3 nav_cycle.py --go --aruco --curve --arm --charge   # idem + charge a la fin
    python3 nav_cycle.py --go --only initial --charge          # essai court : va devant le chargeur et charge
    python3 nav_cycle.py --go --aruco          # cycle COMPLET : Nav2 + docking ArUco + recul a chaque station
Ctrl+C : annule le but en cours et arrete.
"""
import argparse
import math
import os
import subprocess
import sys
import time

import yaml

VIA_POINTS = ('porte_lab1', 'porte_lab1_b', 'porte_lab1_c', 'porte_lab1_d')
DEFAULT_ORDER = ['storage_pickup', 'lab1_point1', 'lab1_point2'] + list(VIA_POINTS) + ['lab2', 'initial']
# points de passage : envoyes AVEC le point suivant en un seul trajet continu (NavigateThroughPoses : aucun arret
# aux points de passage, pas d'ArUco, pas de bras). Ignores s'ils ne sont pas dans hadi_waypoints.yaml
WP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'hadi_waypoints.yaml')
GOAL_TIMEOUT = 300.0     # s par but
HERE = os.path.dirname(os.path.abspath(__file__))
# decalage du but en arriere (m) pour que le docking commence a Z ~ 1,2-1,45 m : d'apres vos logs (depart Z=1226 mm avec 0,20 m et 156 mm de decalage)
STATION_PRE = {'storage_pickup': 0.0, 'lab1_point1': 0.0, 'lab1_point2': 0.20, 'lab2': 0.25}
# Bras (Arduino, noeud ROS `arm_serial_bridge arm_node`) : commandes sur /arm_command, etat sur /arm/state
ARM_ACTION = {'storage_pickup': 'grasp', 'lab1_point1': 'deposit', 'lab1_point2': 'grasp', 'lab2': 'deposit'}
ARM_TARGET = {'grasp': 'GRABBED', 'deposit': 'READY'}      # etat attendu a la fin de chaque action
ARM_FIXED_WAIT = 16.0      # s : attente fixe si /arm/state n'est pas lisible (grasp ~9 s, deposit ~9 s)
ARM_TIMEOUT = 45.0
UNDOCK_TO_Z = ('lab1_point1',)    # apres ces stations : recul jusqu'a Z=--z-start (au lieu d'une distance fixe)
STATION_ID = {'storage_pickup': 0, 'lab1_point1': 1, 'lab1_point2': 2, 'lab2': 3}   # point -> ArUco


class Arm:
    """Commande du bras : publie sur /arm_command et attend l'etat de fin sur /arm/state."""

    def __init__(self, node, rclpy, String):
        self.node, self.rclpy = node, rclpy
        self.pub = node.create_publisher(String, '/arm_command', 10)
        self.String = String
        self.state = ''
        self.use_state = False
        try:
            types = dict(node.get_topic_names_and_types())
            self.use_state = 'std_msgs/msg/String' in types.get('/arm/state', [])
        except Exception:
            self.use_state = False
        if self.use_state:
            node.create_subscription(String, '/arm/state', self._on_state, 10)

    def _on_state(self, msg):
        if msg.data != self.state:
            print('    [bras] etat : %s' % msg.data.strip())
        self.state = msg.data

    def spin(self, seconds):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def ready_node(self):
        """Le noeud du bras tourne-t-il ? (attend jusqu'a 6 s)"""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 6.0:
            self.rclpy.spin_once(self.node, timeout_sec=0.2)
            if self.node.count_subscribers('/arm_command') >= 1:
                return True
        return False

    def send(self, text):
        m = self.String()
        m.data = text
        for _ in range(3):
            self.pub.publish(m)
            self.spin(0.2)

    def wait_state(self, target, timeout):
        if not self.use_state:
            self.spin(ARM_FIXED_WAIT)
            return True
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            if time.monotonic() - t0 > 3.0 and target in self.state.upper():
                return True
        return False

    def init(self):
        print('    [bras] confirm_ready (bras en bas, verin ouvert)')
        self.send('confirm_ready')
        self.wait_state('READY', 8.0)

    def do(self, action):
        print('    [bras] %s ...' % action)
        self.send(action)
        ok = self.wait_state(ARM_TARGET[action], ARM_TIMEOUT)
        print('    [bras] %s %s.' % (action, 'termine' if ok else 'PAS CONFIRME (delai depasse)'))
        return ok


def run_script(args):
    """Lance un script du dossier ; un echec n'arrete JAMAIS le cycle."""
    try:
        r = subprocess.run([sys.executable] + args, cwd=HERE)
        return r.returncode
    except KeyboardInterrupt:
        raise
    except Exception as exc:
        print('    (erreur au lancement : %s)' % exc)
        return -1


def load_points(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def check_points(points, order):
    missing = []
    for name in order:
        p = points.get(name)
        if not p or any(p.get(k) is None for k in ('x', 'y', 'yaw')):
            missing.append(name)
    return missing


COSTMAP_NODES = ('/global_costmap/global_costmap', '/local_costmap/local_costmap')
NORMAL_RADIUS = 0.22      # = robot_radius de nav2_rpp_OK.yaml


def set_footprint(carry, front, half, arm_start, keep_rpp_collision=False):
    """Robot AVEC la boite ou robot seul (cercle 0.22 m), dans les 2 costmaps de Nav2 (en direct).
    Avec la boite : le corps du robot reste inchange jusqu'a `arm_start` (m, devant le centre), puis la partie
    bras + boite (demi-largeur `half`) va jusqu'a `front` (bout de la boite). Bras vers +x de base_link."""
    if carry:
        b = 0.22
        poly = ('[[-%.3f,-%.3f],[%.3f,-%.3f],[%.3f,-%.3f],[%.3f,-%.3f],[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f],[-%.3f,%.3f]]'
                % (b, b, arm_start, b, arm_start, half, front, half, front, half, arm_start, half, arm_start, b, b, b))
        args = ('footprint', poly)
        print('    [boite] footprint Nav2 avec la boite : corps 0.22 m, puis bras+boite de x=%.2f a x=%.2f m, '
              'demi-largeur %.2f m' % (arm_start, front, half))
    else:
        args = ('robot_radius', str(NORMAL_RADIUS))
        print('    [boite] footprint Nav2 normal (cercle %.2f m)' % NORMAL_RADIUS)
    todo = [(n, args[0], args[1]) for n in COSTMAP_NODES]
    if not keep_rpp_collision:
        # RPP projette le robot (avec la boite) le long du chemin et s'arrete s'il "voit" une collision : a la porte il
        # bloque ("collision ahead"). Avec la boite : on coupe ce test ; le chemin global tient deja compte de la boite
        # et le collision_monitor (LiDAR) reste actif.
        todo.append(('/controller_server', 'FollowPath.use_collision_detection', 'false' if carry else 'true'))
    for node_name, pname, pval in todo:
        try:
            r = subprocess.run(['ros2', 'param', 'set', node_name, pname, pval],
                               capture_output=True, text=True, timeout=15)
            out = (r.stdout + r.stderr).strip().splitlines()
            if r.returncode != 0 or 'uccessful' not in ' '.join(out):
                print('    [boite] ATTENTION %s : %s' % (node_name, out[-1] if out else 'pas de reponse'))
        except Exception as exc:
            print('    [boite] ATTENTION %s : %s' % (node_name, exc))


ALERT_LOG = os.path.expanduser('~/nav_alertes.log')


def make_alert(node, rclpy):
    """Alerte : message bien visible + topic /robot_alert (pour la future IHM) + fichier ~/nav_alertes.log."""
    from std_msgs.msg import String
    pub = node.create_publisher(String, '/robot_alert', 10)

    def alert(kind, text):
        line = '%s | %s | %s' % (time.strftime('%Y-%m-%d %H:%M:%S'), kind, text)
        print('\n' + '!' * 60)
        print('!!! ALERTE %s : %s' % (kind, text))
        print('!' * 60 + '\n')
        try:
            with open(ALERT_LOG, 'a') as f:
                f.write(line + '\n')
        except Exception:
            pass
        msg = String()
        msg.data = line
        for _ in range(5):
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
    return alert


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--go', action='store_true', help='execute (sinon : essai a blanc)')
    ap.add_argument('--only', nargs='+', help='points a faire, dans cet ordre')
    ap.add_argument('--wait', type=float, default=5.0, help='pause a chaque point (s)')
    ap.add_argument('--file', default=WP_FILE)
    ap.add_argument('--aruco', action='store_true',
                    help='a chaque station : docking ArUco, pause (bras), puis recul droit')
    ap.add_argument('--curve', action='store_true', help='docking en courbe (avec --aruco)')
    ap.add_argument('--back', type=float, default=0.5, help='recul droit apres le docking (m)')
    ap.add_argument('--pre', type=float, default=None,
                    help='avec --aruco : decalage de TOUS les buts de PRE m en ARRIERE (le long du cap). '
                         'Sans cette option : valeurs par station (STATION_PRE)')
    ap.add_argument('--z-start', type=float, default=1.10,
                    help='apres le docking de lab1_point1 : recul droit jusqu\'a cette distance au marqueur (m), '
                         'c\'est la distance ou Nav2 arrive a lab1_point2')
    ap.add_argument('--arm', action='store_true',
                    help='commande le bras a chaque station (grasp / deposit) au lieu de la pause. Le noeud du bras doit tourner.')
    ap.add_argument('--carry-front', type=float, default=0.55,
                    help='avec --arm : distance du centre du robot au bout de la BOITE tenue (m)')
    ap.add_argument('--arm-width', type=float, default=0.20,
                    help='avec --arm : largeur du BRAS (m), mesuree')
    ap.add_argument('--box-over', type=float, default=0.10,
                    help='avec --arm : la boite depasse du bras de ce nombre de m de CHAQUE cote')
    ap.add_argument('--arm-start', type=float, default=0.15,
                    help='avec --arm : distance du centre du robot a l\'endroit ou commence le bras (m)')
    ap.add_argument('--keep-rpp-collision', action='store_true',
                    help='avec la boite : garde le test de collision du controleur RPP (il bloque a la porte)')
    ap.add_argument('--no-carry-footprint', action='store_true',
                    help='ne change pas la taille du robot dans Nav2 quand il tient la boite')
    ap.add_argument('--charge', action='store_true',
                    help='a la fin du cycle : va a --charge-dist du chargeur (bornes vers le chargeur) puis docking de charge')
    ap.add_argument('--dock-max-dist', type=float, default=2.5,
                    help='docking de charge : distance maximale parcourue (m). 1.5 (defaut de kobuki_dock.py) arretait le '
                         'docking apres le premier contact rate, sans laisser de place pour reessayer')
    ap.add_argument('--charge-dist', type=float, default=1.0, help='distance de depart du docking de charge (m)')
    ap.add_argument('--charge-offset', type=float, default=0.0,
                    help='correction en plus (m) ; 0 par defaut : `initial` doit etre la pose du robot pose sur le chargeur')
    ap.add_argument('--charge-lat', type=float, default=0.12,
                    help='decalage lateral du point de depart du docking (m), du cote ou le docking marche le mieux '
                         '(le robot affiche "a DROITE du chargeur"). Negatif = cote oppose.')
    a = ap.parse_args()

    points = load_points(a.file)
    order = a.only if a.only else DEFAULT_ORDER
    if not a.only:
        order = [n for n in order if not (n in VIA_POINTS and check_points(points, [n]))]
    unknown = [n for n in order if n not in points]
    if unknown:
        print('Points inconnus dans %s : %s' % (a.file, ', '.join(unknown)))
        sys.exit(1)
    missing = check_points(points, order)
    print('PLAN :')
    for n in order:
        p = points[n]
        if n in missing:
            print('  %-15s  (PAS ENCORE RELEVE)' % n)
        else:
            print('  %-15s  x=%.3f  y=%.3f  yaw=%.1f deg' % (n, p['x'], p['y'], math.degrees(p['yaw'])))
    if missing:
        print('\nImpossible de partir : il manque %s dans %s' % (', '.join(missing), a.file))
        sys.exit(1)
    if not a.go:
        print('\nEssai a blanc : rien ne bouge. Ajoutez --go pour executer.')
        return

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import NavigateThroughPoses, NavigateToPose

    rclpy.init()
    node = Node('nav_cycle')
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    client_tp = ActionClient(node, NavigateThroughPoses, 'navigate_through_poses')
    if not client.wait_for_server(timeout_sec=10.0):
        print('Nav2 ne repond pas (navigate_to_pose). Est-il lance et actif ?')
        rclpy.shutdown()
        sys.exit(1)

    arm = None
    if a.arm:
        from std_msgs.msg import String
        arm = Arm(node, rclpy, String)
        if not arm.ready_node():
            print('Le noeud du bras ne repond pas (/arm_command). Lancez : ros2 run arm_serial_bridge arm_node '
                  '--ros-args -p port:=/dev/ttyACM0')
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        arm.init()
        if not a.no_carry_footprint:
            set_footprint(False, a.carry_front, a.arm_width / 2.0 + a.box_over, a.arm_start, a.keep_rpp_collision)      # depart : robot sans boite
    alert = make_alert(node, rclpy)
    cur = {'goal': None}

    def go_home(reason):
        """Securite : le robot est bloque -> alerte, puis retour au chargeur et charge."""
        alert('ROBOT BLOQUE', reason)
        if 'initial' not in points or points['initial'].get('x') is None:
            alert('RETOUR IMPOSSIBLE', 'point initial inconnu')
            return
        q = points['initial']
        hyaw = float(q['yaw'])
        d = a.charge_dist + a.charge_offset
        hx = float(q['x']) + d * math.cos(hyaw) + a.charge_lat * math.sin(hyaw)
        hy = float(q['y']) + d * math.sin(hyaw) - a.charge_lat * math.cos(hyaw)
        print('>>> RETOUR AU CHARGEUR (but : x=%.3f y=%.3f)' % (hx, hy))
        for attempt in range(1, 3):
            g = NavigateToPose.Goal()
            hp = PoseStamped()
            hp.header.frame_id = 'map'
            hp.header.stamp = node.get_clock().now().to_msg()
            hp.pose.position.x = hx
            hp.pose.position.y = hy
            hp.pose.orientation.z = math.sin(hyaw / 2.0)
            hp.pose.orientation.w = math.cos(hyaw / 2.0)
            g.pose = hp
            fut = client.send_goal_async(g)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
            gh = fut.result()
            if gh is None or not gh.accepted:
                print('    retour : but refuse (essai %d/2).' % attempt)
                time.sleep(3.0)
                continue
            cur['goal'] = gh
            rf = gh.get_result_async()
            t0 = time.monotonic()
            while not rf.done():
                rclpy.spin_once(node, timeout_sec=0.2)
                if time.monotonic() - t0 > GOAL_TIMEOUT:
                    gh.cancel_goal_async()
                    break
            cur['goal'] = None
            if rf.done() and rf.result().status == 4:
                print('    retour reussi : docking de charge.')
                code = run_script(['kobuki_dock.py', '--max-dist', str(a.dock_max_dist)])
                alert('RETOUR OK', 'robot au chargeur (code docking %d). Cycle arrete.' % code)
                return
            print('    retour : echec (essai %d/2).' % attempt)
            time.sleep(3.0)
        alert('RETOUR IMPOSSIBLE', 'le robot n\'a pas pu revenir au chargeur : intervention humaine necessaire.')

    pending = []      # points de passage en attente : partent avec le prochain vrai but
    try:
        for n in order:
            if n in VIA_POINTS and not a.only:
                pending.append(n)
                continue
            p = points[n]
            goal = NavigateToPose.Goal()
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = node.get_clock().now().to_msg()
            gx, gy = float(p['x']), float(p['y'])
            pre = a.pre if a.pre is not None else STATION_PRE.get(n, 0.0)
            if a.aruco and n in STATION_ID and pre > 0.0:
                gx -= pre * math.cos(float(p['yaw']))
                gy -= pre * math.sin(float(p['yaw']))
                print('    (but decale de %.2f m en arriere pour le docking : x=%.3f y=%.3f)' % (pre, gx, gy))
            gyaw = float(p['yaw'])
            if a.charge and n == 'initial':
                # `initial` = pose du robot POSE SUR LE CHARGEUR (bras vers l'exterieur, bornes vers le chargeur, qui est
                # donc DERRIERE le robot). Le docking commence a --charge-dist du chargeur, du cote du bras, meme cap :
                # Nav2 arrive (bras en avant), tourne UNE fois pour mettre les bornes face au chargeur, puis docking.
                d = a.charge_dist + a.charge_offset
                gx = float(p['x']) + d * math.cos(gyaw)
                gy = float(p['y']) + d * math.sin(gyaw)
                gx += a.charge_lat * math.sin(gyaw)          # a droite du cap du robot (cote bras)
                gy -= a.charge_lat * math.cos(gyaw)
                print('    (docking de charge : but a %.2f m du chargeur, decale de %+.2f m : x=%.3f y=%.3f, cap %.0f deg)'
                      % (a.charge_dist, a.charge_lat, gx, gy, math.degrees(gyaw)))
            ps.pose.position.x = gx
            ps.pose.position.y = gy
            ps.pose.orientation.z = math.sin(gyaw / 2.0)
            ps.pose.orientation.w = math.cos(gyaw / 2.0)
            goal.pose = ps
            use_client = client
            if pending:
                goal = NavigateThroughPoses.Goal()
                for vn in pending:
                    vp = PoseStamped()
                    vp.header.frame_id = 'map'
                    vp.header.stamp = node.get_clock().now().to_msg()
                    vp.pose.position.x = float(points[vn]['x'])
                    vp.pose.position.y = float(points[vn]['y'])
                    vp.pose.orientation.z = math.sin(float(points[vn]['yaw']) / 2.0)
                    vp.pose.orientation.w = math.cos(float(points[vn]['yaw']) / 2.0)
                    goal.poses.append(vp)
                goal.poses.append(ps)
                use_client = client_tp
                print('    (trajet continu par : %s)' % ' -> '.join(pending))
                pending = []
            print('\n>>> but : %s' % n)
            subprocess.run(['pkill', '-CONT', '-f', 'nav2_kobuki_bridge.py'], capture_output=True)   # securite : pont jamais en pause
            last = [0.0]

            def fb(msg, last=last):
                now = time.monotonic()
                if now - last[0] > 5.0:
                    last[0] = now
                    print('    distance restante : %.2f m' % msg.feedback.distance_remaining)

            status = -1
            for attempt in range(1, 4):
                fut = use_client.send_goal_async(goal, feedback_callback=fb)
                rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
                gh = fut.result()
                if gh is None or not gh.accepted:
                    print('    but REFUSE par Nav2. Arret du cycle.')
                    break
                cur['goal'] = gh
                rf = gh.get_result_async()
                t0 = time.monotonic()
                while not rf.done():
                    rclpy.spin_once(node, timeout_sec=0.2)
                    if time.monotonic() - t0 > GOAL_TIMEOUT:
                        print('    TROP LONG (%.0f s). Annulation.' % GOAL_TIMEOUT)
                        gh.cancel_goal_async()
                        for _ in range(10):
                            rclpy.spin_once(node, timeout_sec=0.1)
                        status = -2
                        break
                if status == -2:
                    cur['goal'] = None
                    break
                status = rf.result().status      # 4 = SUCCEEDED
                cur['goal'] = None
                if status == 4 or gh is None or not gh.accepted:
                    break
                print('    ECHEC (statut %d) : nouvel essai %d/3 dans 3 s.' % (status, attempt + 1))
                time.sleep(3.0)
            if status != 4:
                print('    ECHEC (statut %d). Arret du cycle.' % status)
                if n == 'initial':
                    alert('ECHEC', 'impossible d\'atteindre le chargeur (but %s, statut %d).' % (n, status))
                else:
                    go_home('pas de chemin ou bloque vers %s (statut %d).' % (n, status))
                break
            print('    arrive a %s.' % n)
            if a.charge and n == 'initial':
                print('    >>> docking de charge (le robot est dos au chargeur)')
                code = run_script(['kobuki_dock.py', '--max-dist', str(a.dock_max_dist)])
                print('    docking de charge termine (code %d).' % code)
            if a.aruco and n in STATION_ID:
                mid = STATION_ID[n]
                print('    >>> docking ArUco ID%d' % mid)
                code = run_script(['dock_aruco.py', '--id', str(mid), '--go'] + (['--curve'] if a.curve else []))
                print('    docking termine (code %d). On continue.' % code)
                if arm is not None and n in ARM_ACTION:
                    if not arm.do(ARM_ACTION[n]):
                        print('    ARRET DU CYCLE : le bras n\'a pas confirme son action (verifiez le bras).')
                        break
                    if not a.no_carry_footprint:
                        set_footprint(ARM_ACTION[n] == 'grasp', a.carry_front, a.arm_width / 2.0 + a.box_over, a.arm_start, a.keep_rpp_collision)
                else:
                    print('    pause %.0f s (action du bras a cet endroit).' % a.wait)
                    time.sleep(a.wait)
                if n in UNDOCK_TO_Z:
                    print('    >>> recul droit jusqu\'a Z=%.2f m du marqueur (niveau du point suivant)' % a.z_start)
                    run_script(['undock.py', '--id', str(mid), '--to-z', str(a.z_start)])
                else:
                    print('    >>> recul droit de %.2f m' % a.back)
                    run_script(['undock.py', '--id', str(mid), '--dist', str(a.back)])
            print('    Pause %.0f s.' % a.wait)
            t1 = time.monotonic()
            while time.monotonic() - t1 < a.wait:
                rclpy.spin_once(node, timeout_sec=0.2)
        else:
            print('\nCYCLE TERMINE.')
    except KeyboardInterrupt:
        print('\nCtrl+C : annulation du but en cours.')
        if cur['goal'] is not None:
            cur['goal'].cancel_goal_async()
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
