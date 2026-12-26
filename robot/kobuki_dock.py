#!/usr/bin/env python3
"""Docking de CHARGE du Kobuki : PORT en Python du code OFFICIEL (kobuki_core : dock_drive*.cpp,
kobuki_auto_docking). Meme machine d'etats, memes seuils, memes vitesses :
   IDLE -> SCAN -> FIND_STREAM -> GET_STREAM -> ALIGNED(_FAR/_NEAR) -> DOCKED_IN -> DONE  (+ BUMPED)

Sens : le Kobuki entre dans son chargeur par son AVANT natif (+X) = le cote OPPOSE au bras. Dans le repere
Kobuki c'est donc linear.x POSITIF, exactement comme le code officiel. Rien n'est inverse.

Differences volontaires avec le code officiel (seulement des securites / adaptations) :
  1. cap lu sur les ROUES (/sensors/core) et pas sur /odom (l'IMU sous-estime les rotations) ;
  2. vitesse avant limitee a 0.10 m/s (le code officiel envoie 0.5 m/s pendant UN cycle en passant de
     FIND_STREAM a GET_STREAM) ;
  3. arret de securite : rotation totale > --max-rot (900 deg : un tour complet de recherche puis une rotation vers l'axe sont normaux), distance > --max-dist, temps > --timeout,
     plus de --max-bumps chocs, obstacle LiDAR dans la zone du bras pendant une rotation sur place ;
  4. l'etat de depart est SCAN (et non IDLE qui fait tourner le robot a 0.66 rad/s au premier cycle) ;
  7. SECOUSSE : si le pare-chocs touche le chargeur sans que les bornes chargent, le robot tourne doucement sur place
     de +-9 deg en poussant tres peu (--no-wiggle pour l'enlever) ;
  6. COMPENSATION : le robot ne fait que 10 a 50 % des vitesses commandees (table mesuree) ; les vitesses du code
     officiel sont traitees comme des vitesses REELLES voulues et converties en commandes (--no-compensation pour l'enlever) ;
  5. depart rapide : on ecoute les IR 1,5 s a l'arret ; si le chargeur est vu d'un seul cote (gauche ou droite), on
     saute le tour de recherche SCAN et on demarre en FIND_STREAM avec le meme reglage que le code officiel
     aurait obtenu apres son tour (--no-fast-start pour desactiver).

Usage :
  python3 kobuki_dock.py              -> docking de charge (renvoie TOUJOURS 0)
  python3 kobuki_dock.py --undock     -> sort du chargeur (avance cote bras de --dist m)
"""
import argparse
import math
import threading
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from kobuki_ros_interfaces.msg import SensorState, DockInfraRed
try:
    from kobuki_ros_interfaces.msg import MotorPower
except ImportError:      # pragma: no cover
    MotorPower = None

# ---------------- constantes du code officiel (state.hpp / dock_drive.cpp) ----------------
NEAR_LEFT, NEAR_CENTER, NEAR_RIGHT = 1, 2, 4
FAR_CENTER, FAR_LEFT, FAR_RIGHT = 8, 16, 32
NEAR = 7
FAR = 56

(IDLE, DONE, DOCKED_IN, BUMPED_DOCK, BUMPED, SCAN, FIND_STREAM, GET_STREAM,
 ALIGNED, ALIGNED_FAR, ALIGNED_NEAR, UNKNOWN, LOST) = range(13)
STATE_STR = ['IDLE', 'DONE', 'DOCKED_IN', 'BUMPED_DOCK', 'BUMPED', 'SCAN', 'FIND_STREAM', 'GET_STREAM',
             'ALIGNED', 'ALIGNED_FAR', 'ALIGNED_NEAR', 'UNKNOWN', 'LOST']

LIN_SIGN = -1.0                       # comme motion_calib.py : vers le bras = linear.x negatif
ENC_M_PER_TICK = 2.0 * math.pi * 0.035 / 2578.33
WHEEL_BASE = 0.230
V_MAX = 0.10                          # adaptation 2
SWEEP_FROM_DEG, SWEEP_TO_DEG = 15.0, 100.0
CLEAR_M = 0.55


# ---- Reponse REELLE du robot (mesuree avec actuator_test.py) ----------------------------------------
# Le code officiel suppose que le robot fait ce qu'on lui demande. Le notre en fait 10 a 50 % : on convertit donc
# la vitesse VOULUE (celle du code officiel) en commande a envoyer, avec la table mesuree.
ACT_W = (0.0, 0.25, 0.5, 0.8, 1.0)
ACT_TAB = {0.05: (0.0, 0.060, 0.218, 0.388, 0.47),     # avance commandee -> {rotation commandee: rotation reelle}
           0.10: (0.0, 0.054, 0.181, 0.518, 0.74)}
ACT_INPLACE = (0.0, 0.0, 0.11, 0.40, 0.55)             # rotation sur place (v=0) : commandee -> reelle (1.0 : estime)


def _inv(row, a):
    """Commande de rotation qui donne la rotation reelle `a` (interpolation lineaire de la table)."""
    if a <= row[0]:
        return 0.0
    for k in range(1, len(row)):
        if a <= row[k]:
            if row[k] - row[k - 1] < 1e-9:
                return ACT_W[k]
            g = (a - row[k - 1]) / (row[k] - row[k - 1])
            return ACT_W[k - 1] + g * (ACT_W[k] - ACT_W[k - 1])
    return ACT_W[-1]


def to_cmd(vx, wz):
    """(vitesse voulue, rotation voulue) -> (commande avance, commande rotation)."""
    if abs(vx) < 1e-6:
        a_ = min(abs(wz), 0.40)                          # 0.40 rad/s reels = limite de ce qui a ete mesure (commande 0.8)
        return 0.0, math.copysign(_inv(ACT_INPLACE, a_), wz) if a_ > 1e-6 else 0.0
    v_cmd = max(0.05, (abs(vx) + 0.019) / 0.86)          # mesure : v_reel = 0.86 * v_cmd - 0.019
    v_cmd = min(v_cmd, 0.15)
    vs = sorted(ACT_TAB)
    vv = max(vs[0], min(vs[-1], v_cmd))
    f = (vv - vs[0]) / (vs[1] - vs[0])
    row = [(1 - f) * x + f * y for x, y in zip(ACT_TAB[vs[0]], ACT_TAB[vs[1]])]
    w_c = math.copysign(_inv(row, abs(wz)), wz) if abs(wz) > 1e-6 else 0.0
    return math.copysign(v_cmd, vx), w_c


def sign(x):
    return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DockDrive:
    """Port ligne a ligne de kobuki::DockDrive."""

    def __init__(self):
        self.is_enabled = False
        self.can_run = False
        self.state = IDLE
        self.vx = 0.0
        self.wz = 0.0
        self.signal_window = 20
        self.past_signals = []
        self.bump_remainder = 0
        self.dock_stabilizer = 0
        self.dock_detector = 0
        self.rotated = 0.0
        self.min_abs_v = 0.01
        self.min_abs_w = 0.1
        self.pose_priv = None
        self.debug = ''

    # -- utilitaires --
    def set_vel(self, v, w):
        self.vx = sign(v) * max(abs(v), self.min_abs_v)
        self.wz = sign(w) * max(abs(w), self.min_abs_w)

    def set_state_vel(self, st, v, w):
        self.state = st
        self.set_vel(v, w)

    def enable(self, start_state=SCAN):
        self.is_enabled = True
        self.can_run = True
        self.state = start_state

    # -- update (dock_drive.cpp) --
    def update(self, signal, bumper, charger, heading):
        pose_update_heading = 0.0
        signal_filt = [0] * len(signal)
        self.debug = ''
        if bumper or charger:
            self.process_bump_charge_event(bumper, charger)
        else:
            if self.pose_priv is None:
                self.pose_priv = heading
            pose_update_heading = wrap(heading - self.pose_priv)
            self.pose_priv = heading
            signal_filt = self.filter_ir(signal)
            self.update_velocity(signal_filt, pose_update_heading)
        return signal_filt

    def filter_ir(self, signal):
        self.past_signals.append(list(signal))
        while len(self.past_signals) > self.signal_window:
            self.past_signals.pop(0)
        filt = [0] * len(signal)
        for s in self.past_signals:
            if len(s) != len(filt):
                continue
            for j in range(len(filt)):
                filt[j] |= s[j]
        return filt

    def process_bump_charge_event(self, bumper, charger):
        if charger and bumper:
            self.set_state_vel(BUMPED_DOCK, -0.01, 0.0)
        elif charger:
            self.dock_stabilizer += 1
            if self.dock_stabilizer == 1:
                self.set_state_vel(DOCKED_IN, 0.0, 0.0)
            elif self.dock_stabilizer > 20:
                self.dock_stabilizer = 0
                self.is_enabled = False
                self.can_run = False
                self.set_state_vel(DONE, 0.0, 0.0)
            else:
                self.set_state_vel(DOCKED_IN, 0.0, 0.0)
        elif bumper:
            self.set_state_vel(BUMPED, -0.05, 0.0)
            self.bump_remainder = 0

    def update_velocity(self, sf, dyaw):
        cur = new = self.state
        nvx = nwz = 0.0
        if cur == IDLE:
            new, nvx, nwz = self.idle()
        elif cur == SCAN:
            new, nvx, nwz = self.scan(sf, dyaw)
        elif cur == FIND_STREAM:
            new, nvx, nwz = self.find_stream(sf)
        elif cur == GET_STREAM:
            new, nvx, nwz = self.get_stream(sf)
        elif cur in (ALIGNED, ALIGNED_FAR, ALIGNED_NEAR):
            new, nvx, nwz = self.aligned(sf)
        elif cur == BUMPED:
            new, nvx, nwz = self.bumped(cur)
        else:
            self.debug = 'Wrong state : %s' % STATE_STR[cur]
        self.set_state_vel(new, nvx, nwz)

    # -- etats (dock_drive_states.cpp) --
    def idle(self):
        self.dock_detector = 0
        self.rotated = 0.0
        return SCAN, 0.0, 0.66

    def scan(self, sf, dyaw):
        mid = sf[1]
        self.rotated += dyaw / (2.0 * math.pi)
        self.debug = 'rotated: %.2f' % self.rotated
        if (mid & FAR_CENTER) or (mid & NEAR_CENTER):
            return ALIGNED, 0.05, 0.0
        elif mid & (FAR_LEFT + NEAR_LEFT):            # le robot est a gauche du chargeur
            self.dock_detector -= 1
            return SCAN, 0.0, 0.66
        elif mid & (FAR_RIGHT + NEAR_RIGHT):          # le robot est a droite du chargeur
            self.dock_detector += 1
            return SCAN, 0.0, 0.66
        elif mid:                                      # le milieu voit quelque chose : tourne lentement
            return SCAN, 0.0, 0.10
        elif abs(self.rotated) > 1.0:
            return FIND_STREAM, 0.0, 0.0
        return SCAN, 0.0, 0.66

    def find_stream(self, sf):
        right, left = sf[0], sf[2]
        if self.dock_detector > 0:                     # robot a droite du chargeur : tourne a droite (CW)
            if left & (FAR_RIGHT + NEAR_RIGHT):
                return GET_STREAM, 0.5, 0.0            # (vitesse bornee a V_MAX plus loin)
            return FIND_STREAM, 0.0, -0.33
        # robot a gauche du chargeur : tourne a gauche (CCW)
        if right & (FAR_LEFT + NEAR_LEFT):
            return GET_STREAM, 0.5, 0.0
        return FIND_STREAM, 0.0, 0.33

    def get_stream(self, sf):
        right, left = sf[0], sf[2]
        if self.dock_detector > 0:
            if left & (FAR_LEFT + NEAR_LEFT):
                self.dock_detector = 0
                self.rotated = 0
                return SCAN, 0.0, 0.1
            return GET_STREAM, 0.05, 0.0
        if right & (FAR_RIGHT + NEAR_RIGHT):
            self.dock_detector = 0
            self.rotated = 0
            return SCAN, 0.0, 0.1
        return GET_STREAM, 0.05, 0.0

    def aligned(self, sf):
        mid = sf[1]
        if mid:
            if ((mid & NEAR) == NEAR_CENTER) or ((mid & NEAR) == NEAR):
                self.debug = 'AlignedNearCenter'
                return ALIGNED_NEAR, 0.05, 0.0
            elif mid & NEAR_LEFT:
                self.debug = 'AlignedNearLeft'
                return ALIGNED_NEAR, 0.05, 0.1
            elif mid & NEAR_RIGHT:
                self.debug = 'AlignedNearRight'
                return ALIGNED_NEAR, 0.05, -0.1
            elif ((mid & FAR) == FAR_CENTER) or ((mid & FAR) == FAR):
                self.debug = 'AlignedFarCenter'
                return ALIGNED_FAR, 0.1, 0.0
            elif mid & FAR_LEFT:
                self.debug = 'AlignedFarLeft'
                return ALIGNED_FAR, 0.1, 0.3
            elif mid & FAR_RIGHT:
                self.debug = 'AlignedFarRight'
                return ALIGNED_FAR, 0.1, -0.3
            self.dock_detector = 0
            self.rotated = 0.0
            return SCAN, 0.0, 0.66
        return SCAN, 0.0, 0.66

    def bumped(self, cur):
        if self.bump_remainder < 10:
            self.bump_remainder += 1
            return cur, -0.05, 0.0
        self.bump_remainder = 0
        return SCAN, 0.0, 0.0


# =====================================================================================
class IO(Node):
    def __init__(self):
        super().__init__('kobuki_dock')
        self.pub = self.create_publisher(Twist, '/commands/velocity', 10)
        self.motor_pub = (self.create_publisher(MotorPower, '/commands/motor_power', 10)
                          if MotorPower is not None else None)
        self.create_subscription(SensorState, '/sensors/core', self.on_core, 20)
        self.create_subscription(DockInfraRed, '/sensors/dock_ir', self.on_ir, 20)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.lock = threading.Lock()
        self.core_n = 0
        self.charger = 0
        self.bumper = 0
        self._prev = None
        self.dist = 0.0
        self.yaw = 0.0
        self.sweep = None
        self.dd = DockDrive()
        self.ir_cb = None
        self.cmd_lin = 0.0
        self.cmd_ang = 0.0
        self.want_lin = 0.0
        self.want_ang = 0.0
        self.sig_filt = [0, 0, 0]
        self.last_sig = [0, 0, 0]

    def on_core(self, m):
        l, r = int(m.left_encoder), int(m.right_encoder)
        with self.lock:
            if self._prev is not None:
                dl = ((l - self._prev[0] + 32768) % 65536) - 32768
                dr = ((r - self._prev[1] + 32768) % 65536) - 32768
                self.dist += 0.5 * (dl + dr) * ENC_M_PER_TICK
                self.yaw += (dr - dl) * ENC_M_PER_TICK / WHEEL_BASE
            self._prev = (l, r)
            self.charger = int(m.charger)
            self.bumper = int(m.bumper)
            self.core_n += 1

    def on_ir(self, m):
        d = [int(x) for x in list(m.data)[:3]]
        d += [0] * (3 - len(d))
        with self.lock:
            self.last_sig = d
        if self.ir_cb is not None:
            self.ir_cb(d)

    def on_scan(self, msg):
        lo, hi = math.radians(SWEEP_FROM_DEG), math.radians(SWEEP_TO_DEG)
        best = float('inf')
        ang = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and 0.12 <= r <= 4.0:
                d = abs(wrap(ang - math.pi))      # LiDAR 0 = oppose au bras
                if lo <= d <= hi:
                    best = min(best, r)
            ang += msg.angle_increment
        self.sweep = best

    def publish(self, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub.publish(t)

    def stop(self):
        self.cmd_lin = self.cmd_ang = 0.0
        for _ in range(10):
            self.publish(0.0, 0.0)
            time.sleep(0.02)

    def enable_motors(self):
        if self.motor_pub is not None:
            m = MotorPower()
            m.state = 1
            self.motor_pub.publish(m)

    def snap(self):
        with self.lock:
            return dict(charger=self.charger, bumper=self.bumper, dist=self.dist, yaw=self.yaw,
                        n=self.core_n, ir=list(self.last_sig))


def is_docked(s):
    return bool(s['charger'])


def wiggle(io, a):
    """Le robot touche le chargeur (pare-chocs enfonce) mais les bornes ne conduisent pas : on le pousse tres doucement
    et on le fait tourner sur place de +-a.wiggle_deg degres en alternance. Pres du chargeur, une rotation de 1 deg
    deplace les bornes d'environ 3 mm : elles glissent jusqu'au contact. Retourne True des que charger != 0."""
    s0 = io.snap()
    y0 = s0['yaw']
    unit = a.wiggle_deg / 3.0
    print('   CONTACT SANS CHARGE (bumper=%s) : secousse de rotation de +-%.0f deg contre le chargeur.' % (
        s0['bumper'], a.wiggle_deg))
    ok = 0
    for k in (+1, -1, +2, -2, +3, -3):
        tgt = y0 + math.radians(k * unit)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            s = io.snap()
            ok = ok + 1 if is_docked(s) else 0
            if ok >= 2:
                io.stop()
                print('   CHARGE ETABLIE par la secousse, a %+.1f deg du cap de contact.' % math.degrees(s['yaw'] - y0))
                return True
            err = tgt - s['yaw']
            if abs(err) < math.radians(0.8):
                break
            lin, ang = to_cmd(0.02, math.copysign(0.12, err))      # poussee tres douce + rotation
            io.publish(lin, ang)
            time.sleep(0.05)
    io.stop()
    return False


def do_dock(io, a):
    t0 = time.monotonic()
    while io.snap()['n'] < 5 and time.monotonic() - t0 < 8.0:
        time.sleep(0.1)
    s = io.snap()
    if s['n'] < 5:
        print('RESULTAT : /sensors/core indisponible, aucun mouvement.')
        return
    if is_docked(s):
        print('RESULTAT : deja en charge (charger=%s).' % s['charger'])
        return
    if not any(s['ir']):
        print('   (aucun signal IR pour l\'instant : le robot cherche le chargeur)')

    io.enable_motors()
    dd = io.dd
    # --- depart rapide : on ecoute 1,5 s (robot immobile) pour savoir de quel cote est le chargeur ---
    start_state = SCAN
    if a.fast_start:
        seen = []
        io.ir_cb = lambda sig: seen.append(list(sig))
        time.sleep(1.5)
        io.ir_cb = None
        n_c = sum(1 for v in seen if v[1] & (FAR_CENTER | NEAR_CENTER))
        n_l = sum(1 for v in seen if v[1] & (FAR_LEFT | NEAR_LEFT) and not v[1] & (FAR_CENTER | NEAR_CENTER))
        n_r = sum(1 for v in seen if v[1] & (FAR_RIGHT | NEAR_RIGHT) and not v[1] & (FAR_CENTER | NEAR_CENTER))
        print('   ecoute IR : %d mesures, centre %d, gauche seul %d, droite seul %d' % (len(seen), n_c, n_l, n_r))
        if n_c >= 2:
            print('   chargeur devant, centre vu : demarrage normal (ALIGNED).')
        elif n_l >= 3 and n_l >= 2 * n_r:
            dd.dock_detector = -1
            start_state = FIND_STREAM
            print('   robot a GAUCHE du chargeur : on saute la recherche (SCAN), depart en FIND_STREAM.')
        elif n_r >= 3 and n_r >= 2 * n_l:
            dd.dock_detector = 1
            start_state = FIND_STREAM
            print('   robot a DROITE du chargeur : on saute la recherche (SCAN), depart en FIND_STREAM.')
        else:
            print('   signal insuffisant : recherche officielle (SCAN, un tour).')
    s0 = io.snap()
    yaw0, dist0 = s0['yaw'], s0['dist']
    state = {'abort': None, 'bumps': 0, 'prev': start_state, 'last_print': 0.0,
             'wiggle': False, 'want_wiggle': False, 'wiggles': 0}
    dd.enable(start_state)

    def tick(sig):
        if state['wiggle']:
            return                          # secousse en cours : la machine d'etats officielle attend
        s = io.snap()
        if (a.wiggle and s['bumper'] and not s['charger'] and state['wiggles'] < a.max_wiggles
                and dd.state in (ALIGNED, ALIGNED_FAR, ALIGNED_NEAR, SCAN, GET_STREAM, FIND_STREAM)):
            state['wiggle'] = True
            state['want_wiggle'] = True
            io.cmd_lin = io.cmd_ang = 0.0
            return
        sf = dd.update(sig, s['bumper'], s['charger'], s['yaw'])
        io.sig_filt = sf
        if dd.state == BUMPED and state['prev'] != BUMPED:
            state['bumps'] += 1
            if state['bumps'] > a.max_bumps:
                state['abort'] = 'trop de chocs (%d)' % state['bumps']
        state['prev'] = dd.state
        vx = max(-V_MAX, min(V_MAX, dd.vx))          # adaptation 2
        wz = dd.wz
        # garde LiDAR : rotation sur place seulement si la zone balayee par le bras est libre
        if abs(wz) > 0.3 and abs(vx) < 1e-6 and io.sweep is not None and io.sweep < a.clear:
            state['abort'] = 'obstacle a %.2f m dans la zone du bras pendant une rotation' % io.sweep
        io.want_lin, io.want_ang = vx, wz
        io.cmd_lin, io.cmd_ang = to_cmd(vx, wz) if a.compensate else (vx, wz)

    io.ir_cb = tick
    t_start = time.monotonic()
    while dd.is_enabled and state['abort'] is None:
        time.sleep(0.05)
        if state['want_wiggle']:
            state['want_wiggle'] = False
            state['wiggles'] += 1
            wiggle(io, a)
            state['wiggle'] = False
            continue
        s = io.snap()
        io.publish(io.cmd_lin, io.cmd_ang)
        if abs(s['yaw'] - yaw0) > math.radians(a.max_rot):
            state['abort'] = 'rotation totale > %.0f deg' % a.max_rot
        elif abs(s['dist'] - dist0) > a.max_dist:
            state['abort'] = 'distance parcourue > %.1f m' % a.max_dist
        elif time.monotonic() - t_start > a.timeout:
            state['abort'] = 'temps > %.0f s' % a.timeout
        now = time.monotonic()
        if now - state['last_print'] > 0.5:
            state['last_print'] = now
            print('   %-12s voulu %+.2f/%+.2f -> cmd %+.2f/%+.2f  IR%s filtre %s  charger=%s bumper=%s  %s' % (
                STATE_STR[dd.state], io.want_lin, io.want_ang, io.cmd_lin, io.cmd_ang, s['ir'], io.sig_filt,
                s['charger'], s['bumper'], dd.debug))
    io.ir_cb = None
    io.stop()
    time.sleep(1.0)
    s = io.snap()
    if not is_docked(s) and s['bumper']:                 # coince contre le chargeur sans charge : on se degage
        t1 = time.monotonic()
        while time.monotonic() - t1 < 1.0:
            io.publish(-0.08, 0.0)
            time.sleep(0.05)
        io.stop()
        s = io.snap()
    if is_docked(s):
        print('RESULTAT : EN CHARGE (charger=%s) en %.0f s.' % (s['charger'], time.monotonic() - t_start))
    else:
        print('RESULTAT : charge NON etablie (%s). Le cycle continue.' % (state['abort'] or 'fin sans charge'))


def do_undock(io, a):
    t0 = time.monotonic()
    while io.snap()['n'] < 5 and time.monotonic() - t0 < 8.0:
        time.sleep(0.1)
    s = io.snap()
    if s['n'] < 5 or not is_docked(s):
        print('RESULTAT : pas sur le chargeur, rien a faire.')
        return
    io.enable_motors()
    d0 = io.snap()['dist']
    t1 = time.monotonic()
    while abs(io.snap()['dist'] - d0) < a.dist and time.monotonic() - t1 < 25.0:
        io.publish(LIN_SIGN * 0.12, 0.0)
        time.sleep(0.05)
    io.stop()
    print('RESULTAT : sorti du chargeur de %.0f mm.' % (abs(io.snap()['dist'] - d0) * 1000))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--undock', action='store_true', help='sortir du chargeur')
    ap.add_argument('--dist', type=float, default=0.45, help='distance de sortie (m)')
    ap.add_argument('--timeout', type=float, default=240.0)
    ap.add_argument('--max-rot', type=float, default=900.0, help='rotation totale maximale (deg) ; le code officiel fait un tour complet de recherche puis tourne encore')
    ap.add_argument('--max-dist', type=float, default=1.5, help='distance maximale parcourue (m)')
    ap.add_argument('--max-bumps', type=int, default=4)
    ap.add_argument('--no-wiggle', dest='wiggle', action='store_false',
                    help='pas de secousse de rotation quand le robot touche le chargeur sans charger')
    ap.add_argument('--wiggle-deg', type=float, default=9.0, help='amplitude maximale de la secousse (deg)')
    ap.add_argument('--max-wiggles', type=int, default=2, help='nombre de secousses par docking')
    ap.add_argument('--no-compensation', dest='compensate', action='store_false',
                    help='envoie les vitesses du code officiel telles quelles (sans la table de reponse du robot)')
    ap.add_argument('--no-fast-start', dest='fast_start', action='store_false',
                    help='refait toujours le tour de recherche officiel (SCAN)')
    ap.add_argument('--clear', type=float, default=CLEAR_M, help='place libre autour du bras pour tourner (m)')
    a = ap.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    io = IO()
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    ex.add_node(io)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if a.undock:
            do_undock(io, a)
        else:
            do_dock(io, a)
    except KeyboardInterrupt:
        print('Ctrl+C : arret.')
    finally:
        try:
            io.ir_cb = None
            io.stop()
        except Exception:
            pass
        ex.shutdown()
        th.join(timeout=2.0)
        io.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
