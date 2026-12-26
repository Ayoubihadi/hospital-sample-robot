#!/usr/bin/env python3
"""Docking ArUco robuste pour les marqueurs ID 0, 1, 2, 3 (apres Nav2).

Pense pour l'arrivee de Nav2 : decalage lateral jusqu'a ~20 cm (25 cm accepte),
cap faux de quelques degres, marqueur plus ou moins bien en face.

Principe (tout l'alignement se fait LOIN du mur, l'entree dans le bac est une ligne droite) :
  0) trouver le marqueur (petit balayage si besoin) ; s'il est trop decentre, se tourner vers lui
  1) RECULER EN LIGNE DROITE pour avoir la place de manoeuvrer (le bras s'eloigne du mur)
  2) corriger le yaw (rotation sur place, mesure camera)
  3) corriger X : rotation theta, avance L = d / sin(theta), rotation inverse, cap remis a l'odometrie
  4) recommencer 2-3 jusqu'a X et yaw bons (5 tours maximum)
  5) PORTE d'entree : |X - cible| <= 15 mm et |yaw - cible| <= 1,3 deg, sinon on N'ENTRE PAS
  6) avance droite (0,08 m/s puis 0,05 m/s) jusqu'a Z de la cible, verification

Seuils de reussite (bras) : |X| <= 20 mm, |yaw| <= 1,5 deg, |Z| <= 10 mm.

SECURITE (le bras touche le mur a Z camera = 211 mm) :
  * aucune rotation sous Z = 0,60 m ; arret d'urgence a Z <= 0,222 m ;
  * marqueur perdu 0,4 s pendant l'avance -> arret ; distance d'avance bornee ;
  * le recul s'arrete si le LiDAR voit un obstacle derriere a moins de 0,28 m ;
  * Ctrl+C -> arret ; SANS --go : aucun mouvement (mesure + plan).

Cibles : dock_targets.yaml (cree par --calibrate) > anciennes cibles mesurees (ID0, ID1)
         > aruco_calibration.yaml.

Usage :
    python3 dock_aruco.py --id 0                 # essai a blanc : mesure + plan, aucun mouvement
    python3 dock_aruco.py --id 0 --go --align-only   # se place devant le bac, N'ENTRE PAS
    python3 dock_aruco.py --id 0 --go            # docking complet
    python3 dock_aruco.py --id 2 --calibrate     # robot POSE A LA MAIN a la pose parfaite :
                                                 # enregistre X, Z, yaw comme cible (aucun mouvement)
Il faut angle_compare.py, motion_calib.py, aruco_measure.py, wall_angle.py, align_yaw.py
dans le meme dossier.
"""
import argparse
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

try:
    import yaml
except ImportError:          # pragma: no cover
    yaml = None

from angle_compare import Rig2
from motion_calib import LIN_SIGN

try:
    from kobuki_ros_interfaces.msg import SensorState
except ImportError:
    SensorState = None
try:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
except ImportError:          # test hors robot
    rclpy = None
    LaserScan = None
    qos_profile_sensor_data = None

VERSION = 'DOCK_ARUCO_0123_V1'

# ---------------- reglages ----------------
Z_NO_ROT = 0.62            # aucune rotation voulue sous ce Z camera (support)
Z_ROT_ABSOLUTE = 0.60      # refus net de tourner sous cette valeur
Z_LAT_MIN = 0.66           # Z minimum apres la manoeuvre de X
STANDOFF_MIN = 0.72        # distance minimale de depart des manoeuvres
BACK_MAX = 0.80            # recul droit maximum
FRONT_ROT_MIN = 0.52       # m (LiDAR) : mur devant plus pres -> pas de balayage (bras 0,42 m)
Z_FAR = 1.05               # plus loin : on avance d'abord jusqu'a Z_FAR_TO (pour bien voir le marqueur)
Z_FAR_TO = 0.90
THETA_REF = 25.0           # angle de la manoeuvre de X (plage deja validee sur le robot : 20-40 deg)
THETA_SMALL = 20.0         # pour les petits decalages
THETA_FALLBACK = (30.0, 35.0, 40.0)
L_MAX = 0.55
D_MAX_MM = 350.0           # decalage lateral maximum corrigeable
LAT_SPEED = 0.10
BACK_SPEED = 0.12
DRIFT = 0.011              # X perd ~0,011 mm par mm avance en ligne droite
X_FIX_MM = 15.0            # corriger X seulement au-dessus (au-dessous : assez bon pour le bras, 20 mm)
YAW_FIX_DEG = 1.5          # corriger le yaw seulement au-dessus (le Kobuki ne tourne pas bien < 1,5 deg)
ENTRY_X_MM = 15.0
ENTRY_YAW_DEG = 1.3
MAX_CYCLES = 3
GAIN, MIN_STEP, MAX_STEP = 0.8, 1.5, 5.0
HEADING_ABNORMAL_DEG = 8.0   # cap odometrique trop loin apres une manoeuvre -> arret
SPEED_FAR, SPEED_NEAR = 0.12, 0.05
NEAR_ZONE = 0.12           # m avant la cible : on passe a la vitesse lente
LEAD_MM = 8.0
Z_HARD_STOP = 0.222
LOST_S = 1.5              # marqueur non vu pendant l avance : on continue a l estime (Z estime, arret Z_HARD_STOP) pendant ce temps
REAR_STOP = 0.28           # m : obstacle LiDAR derriere -> stop du recul
ARM = (20.0, 1.5, 10.0)
FINE = (5.0, 0.6, 10.0)
# --- mode courbe (--curve) : on voit le marqueur, on CALCULE une courbe jusqu'a l'entree du bac, on la suit ---
CAM_AHEAD = 0.10           # m : la camera est devant le centre de rotation du robot
CURVE_ENTRY_Z = 0.78       # Z camera de fin de courbe : cap aligne, puis avance droite lente jusqu'a la cible
CURVE_SETTLE = True        # a la fin de la courbe : arret court, MESURE precise (robot immobile), et courbe corrective si besoin
CURVE_SETTLE_Z = 0.58      # Z camera de fin de la courbe corrective
SETTLE_E_MM = 8.0          # mm : en dessous (et cap < SETTLE_PHI_DEG), pas de courbe corrective
SETTLE_PHI_DEG = 1.0
CURVE_W_LAT_STRAIGHT = 0.10   # rad/s : limite de la correction laterale pendant l'avance droite (evite de se mettre en travers)
CURVE_STOP_AT_ENTRY = False   # True : arret + correction du cap avant d'entrer dans le bac (par defaut : sans arret)
CAM_DELAY = 0.18           # s : retard entre la prise de l'image et sa lecture (camera + detection + mediane)
CURVE_TAU_E = 0.5          # s : constante de temps de la correction camera du decalage lateral
CURVE_TAU_Z = 0.4          # s : idem pour Z
CURVE_TAU_P = 1.0          # s : idem pour le cap (seulement pres de l'axe)
CURVE_FUSE_W = 0.15        # rad/s : au-dela, on ne corrige plus avec la camera (rotation trop rapide)
STRAIGHT_FAR = 0.09        # m/s : avance droite finale (lente) jusqu'a la zone proche
YAW_SETTLE_DEG = 0.7       # deg : en dessous, le cap n'est pas corrige a l'arret avant l'entree
CURVE_V = 0.10             # m/s le long de la courbe
CURVE_PHI_MAX = 25.0       # deg : angle maximum de la trajectoire par rapport a l axe (au-dela : recul droit)
CURVE_D_MAX = 260.0        # mm : decalage maximum traite par la courbe
CURVE_YAW_MAX = 15.0       # deg : yaw camera maximum au depart
CURVE_KPHI = 2.0           # 1/s : correction du cap le long de la courbe
CURVE_KE_STRAIGHT = 6.0    # rad/s par m d'ecart lateral pendant l'avance droite dans le bac
CURVE_KE = 3.0             # rad/s par m d'ecart lateral a la courbe
CURVE_Z_BIAS = 0.005       # m : arret en Z (positif = on s'arrete plus pres du mur) : regle en simulation avec la reponse reelle du robot ; Z mesure trop loin -> augmenter
CURVE_LEAD_S = 0.30        # s : avance de la consigne de cap sur la courbe (temps de reponse du robot)
CURVE_W_STRAIGHT = 0.04    # rad/s : corrections minimes tout pres du mur (le bras est dans le bac)
CURVE_W_PLAN = 0.32        # rad/s : rotation maximum que la courbe calculee a le droit de demander
CURVE_W_MAX = 0.50         # rad/s
CURVE_REPLAN_Z = ()   # pas de recalage camera PENDANT la courbe (la camera, vue de cote, est trop imprecise : mesure sur le robot)
ENC_M_PER_TICK = 2.0 * math.pi * 0.035 / 2578.33   # Kobuki : metres par tick d'encodeur
WHEEL_BASE = 0.230                                  # m, entre les roues
TARGET_FILE = Path.home() / 'turtlebot2_config' / 'dock_targets.yaml'
CALIB_FILE = Path.home() / 'turtlebot2_config' / 'aruco_calibration.yaml'


# ---------------- cibles ----------------
def load_targets(marker_id):
    """Retourne (tx_mm, tz_mm, ty_deg, source)."""
    if yaml is not None and TARGET_FILE.exists():
        try:
            data = yaml.safe_load(TARGET_FILE.read_text()) or {}
            t = data.get(marker_id) or data.get(str(marker_id))
            if t:
                return (float(t['x_mm']), float(t['z_mm']), float(t['yaw_deg']),
                        f'dock_targets.yaml (ID{marker_id})')
        except Exception as exc:
            print(f'(dock_targets.yaml illisible : {exc})')
    try:
        from align_yaw import CALIB_YAW, TARGET_X_MM, TARGET_Z_MM
        if marker_id in TARGET_X_MM and marker_id in TARGET_Z_MM:
            return (TARGET_X_MM[marker_id], TARGET_Z_MM[marker_id], CALIB_YAW[marker_id],
                    'anciennes cibles mesurees a la main (align_yaw.py)')
    except Exception:
        pass
    if yaml is not None and CALIB_FILE.exists():
        try:
            st = yaml.safe_load(CALIB_FILE.read_text())['stations'][str(marker_id)]
            return (float(st['x_target']) * 1000.0, float(st['z_target']) * 1000.0,
                    float(st['yaw_target_deg']), 'aruco_calibration.yaml')
        except Exception as exc:
            print(f'(aruco_calibration.yaml illisible : {exc})')
    return None


def marker_size():
    if yaml is not None and CALIB_FILE.exists():
        try:
            return float(yaml.safe_load(CALIB_FILE.read_text()).get('marker_size_m', 0.1))
        except Exception:
            pass
    return 0.1


def save_target(marker_id, x_mm, z_mm, yaw_deg):
    data = {}
    if TARGET_FILE.exists():
        try:
            data = yaml.safe_load(TARGET_FILE.read_text()) or {}
        except Exception:
            data = {}
    data = {int(k): v for k, v in data.items()}
    data[int(marker_id)] = {'x_mm': round(x_mm, 2), 'z_mm': round(z_mm, 2),
                            'yaw_deg': round(yaw_deg, 3)}
    if TARGET_FILE.exists():
        TARGET_FILE.replace(TARGET_FILE.with_suffix('.yaml.bak'))
    TARGET_FILE.write_text(yaml.safe_dump(data, sort_keys=True))


# ---------------- robot ----------------
if Rig2 is not None and LaserScan is not None:
    class DockRig(Rig2):
        """Rig2 + distance LiDAR derriere le robot (direction LiDAR 0 = oppose au bras)."""

        def __init__(self, marker_id, size):
            super().__init__(marker_id, size)
            self.rear_min = None
            self.front_min = None
            self.create_subscription(LaserScan, '/scan', self.on_rear, qos_profile_sensor_data)
            # cap mesure par les ROUES (le cap /odom vient de l'IMU : il sous-estime les rotations)
            self._enc_prev = None
            self._enc_yaw = 0.0
            self._enc_n = 0
            self._imu_yaw0 = None
            self.enc_ok = False
            self.enc_bad = False
            if SensorState is not None:
                self.create_subscription(SensorState, '/sensors/core', self.on_core, 20)

        def on_core(self, msg):
            left, right = int(msg.left_encoder), int(msg.right_encoder)
            if self._enc_prev is not None:
                dl = ((left - self._enc_prev[0] + 32768) % 65536) - 32768
                dr = ((right - self._enc_prev[1] + 32768) % 65536) - 32768
                with self.lock:
                    self._enc_yaw += (dr - dl) * ENC_M_PER_TICK / WHEEL_BASE
            self._enc_prev = (left, right)
            self._enc_n += 1
            if self._enc_n > 5:
                self.enc_ok = True

        def on_odom(self, msg):
            super().on_odom(msg)
            if not self.enc_ok or self.enc_bad:
                return
            with self.lock:
                if self.odom is None:
                    return
                imu = self.odom[2]
                if self._imu_yaw0 is None:
                    self._imu_yaw0 = imu - self._enc_yaw
                # securite : si les roues et l'IMU tournent franchement en sens contraire, on garde l'IMU
                if abs(self._enc_yaw) > 0.5 and abs(imu - self._imu_yaw0) > 0.5 \
                        and (self._enc_yaw * (imu - self._imu_yaw0)) < 0:
                    self.enc_bad = True
                    return
                self.odom = (self.odom[0], self.odom[1], self._enc_yaw)

        def on_rear(self, msg):
            rear = front = float('inf')
            a = msg.angle_min
            lim = math.radians(30.0)
            for r in msg.ranges:
                if math.isfinite(r) and 0.12 <= r <= 3.0:
                    if abs(math.atan2(math.sin(a), math.cos(a))) <= lim:
                        rear = min(rear, r)
                    if abs(math.atan2(math.sin(a - math.pi), math.cos(a - math.pi))) <= math.radians(25.0):
                        front = min(front, r)
                a += msg.angle_increment
            self.rear_min = rear
            self.front_min = front
else:
    DockRig = None


BRIDGE_PATTERN = 'nav2_kobuki_bridge.py'


def bridge_signal(sig):
    """Met en pause (STOP) / relance (CONT) le pont Nav2 -> Kobuki.
    Pendant le docking, le pont republie les vitesses NULLES de Nav2 sur /commands/velocity :
    elles se melangent aux ordres du docking (le robot n'execute que 35 a 75 % des commandes)."""
    try:
        r = subprocess.run(['pkill', '-' + sig, '-f', BRIDGE_PATTERN], capture_output=True)
        return r.returncode == 0
    except Exception:
        return False


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def tx_at(tx, tz, m):
    """X a viser AVANT l'avance : on compense la derive de l'avance droite."""
    return tx + DRIFT * (m['z'] * 1000.0 - tz)


def odom_dist(rig, x0, y0):
    with rig.lock:
        return math.hypot(rig.odom[0] - x0, rig.odom[1] - y0)


def drive(rig, dist_m, speed=LAT_SPEED, away=False, guard=False, timeout=25.0):
    """Avance (vers le marqueur) ou recule (away=True) en ligne droite de dist_m (odometrie)."""
    with rig.lock:
        x0, y0 = rig.odom[0], rig.odom[1]
    sign = -LIN_SIGN if away else LIN_SIGN
    t0 = time.monotonic()
    blocked = False
    while time.monotonic() - t0 < timeout:
        if odom_dist(rig, x0, y0) >= dist_m:
            break
        rear = getattr(rig, 'rear_min', None)
        if guard and rear is not None and rear < REAR_STOP:
            blocked = True
            break
        rig.cmd(sign * speed, 0.0)
        time.sleep(0.05)
    rig.stop()
    return odom_dist(rig, x0, y0), blocked


def retreat(rig, dist_m):
    done, blocked = drive(rig, dist_m, speed=BACK_SPEED, away=True, guard=True)
    if blocked:
        print(f'   RECUL STOPPE : obstacle LiDAR derriere (< {REAR_STOP*100:.0f} cm) apres {done*1000:.0f} mm.')
    return blocked


def restore_heading(rig, h0, tol_deg=1.0):
    """Remet le cap odometrique a h0 (rad) : l'odometrie du cap est exacte, la camera decalerait X."""
    for _ in range(3):
        with rig.lock:
            err = math.degrees(h0 - rig.odom[2])
        if abs(err) < tol_deg:
            break
        print(f'   cap remis a l\'odometrie : {err:+.1f} deg')
        rig.rotate_by(err)
    with rig.lock:
        return math.degrees(h0 - rig.odom[2])


def odom_deg(rig):
    with rig.lock:
        return math.degrees(rig.odom[2])


def rotate_to(rig, target_rad, tol_deg=1.5):
    """Tourne jusqu'a un cap ODOMETRIQUE absolu (boucle fermee). Retourne l'ecart restant (deg)."""
    for _ in range(4):
        with rig.lock:
            err = math.degrees(target_rad - rig.odom[2])
        if abs(err) < tol_deg:
            break
        rig.rotate_by(err)
    with rig.lock:
        return math.degrees(target_rad - rig.odom[2])


def remeasure(rig, tries=3):
    for _ in range(tries):
        m = rig.measure()
        if m is not None:
            return m
        print('   marqueur non vu, nouvelle mesure...')
        time.sleep(0.4)
    return None


def realign(rig, ty, m):
    """Corrige le yaw camera par rotations sur place. Retourne la mesure, ou None si marqueur perdu."""
    total = 0.0
    for _ in range(3):
        err = m['yaw'] - ty
        if abs(err) <= YAW_FIX_DEG:
            break
        if m['z'] < Z_ROT_ABSOLUTE:
            print(f'   yaw a {err:+.1f} deg mais Z={m["z"]*1000:.0f} mm < {Z_ROT_ABSOLUTE*1000:.0f} : pas de rotation.')
            break
        step = max(-MAX_STEP, min(MAX_STEP, GAIN * err))
        if abs(step) < MIN_STEP:
            step = math.copysign(MIN_STEP, step)
        rig.rotate_by(step)
        total += step
        m2 = remeasure(rig)
        if m2 is None:
            print(f'   marqueur perdu apres {total:+.1f} deg cumules : retour arriere')
            rig.rotate_by(-total)
            return None
        new_err = m2['yaw'] - ty
        m = m2
        print(f'   yaw : rotation {step:+.1f} deg -> yaw={m["yaw"]:+.2f}  X={m["x"]*1000:+.1f} mm  '
              f'Z={m["z"]*1000:.0f} mm  (cap odom {odom_deg(rig):+.1f})')
        if abs(new_err) > abs(err) + 1.5:
            print('   ARRET : le yaw s\'est eloigne de la cible apres la rotation (mesure ou rotation incoherente).')
            m['_incoherent'] = True
            return m
    return m


def plan_lateral(d_mm, z):
    """(theta, L) pour decaler de d_mm ; None si impossible (pas assez de Z ou trop grand)."""
    d = abs(d_mm) / 1000.0
    if abs(d_mm) > D_MAX_MM:
        return None
    base = THETA_SMALL if abs(d_mm) < 40.0 else THETA_REF
    for th in (base,) + THETA_FALLBACK:
        s, c = math.sin(math.radians(th)), math.cos(math.radians(th))
        L = d / s
        if L <= L_MAX and z - L * c >= Z_LAT_MIN:
            return th, L
    return None


def z_needed(d_mm):
    """Z de depart pour pouvoir corriger d_mm sans manquer de place."""
    return max(STANDOFF_MIN, Z_LAT_MIN + abs(d_mm) / 1000.0 / math.tan(math.radians(THETA_REF)) + 0.04)


def scan_for_marker(rig):
    """Cherche le marqueur en tournant sur place (+-60 deg), puis revient au cap initial."""
    seq = [15, 15, 15, 15, -75, -15, -15, -15]
    pos = 0.0
    for step in seq:
        rig.rotate_by(step)
        pos += step
        m = rig.measure(timeout=1.5)
        print(f'   recherche a {pos:+.0f} deg : {"marqueur vu" if m else "rien"}')
        if m:
            return m
    rig.rotate_by(-pos)
    return None


def approach(rig, m, tz_m):
    """Avance droite vers le marqueur jusqu'a Z = tz_m. Retourne un code (0 = ok)."""
    z0 = m['z']
    max_dist = (z0 - tz_m) + 0.05
    with rig.lock:
        ox, oy = rig.odom[0], rig.odom[1]
        rig.samples.clear()
    stop_z = tz_m + LEAD_MM / 1000.0
    speed = SPEED_FAR if z0 > tz_m + NEAR_ZONE else SPEED_NEAR
    t_start = time.monotonic()
    code = 0
    while True:
        with rig.lock:
            last = rig.samples[-1] if rig.samples else None
            seen = rig.last_seen
            dist = math.hypot(rig.odom[0] - ox, rig.odom[1] - oy)
        now = time.monotonic()
        if now - seen > LOST_S:
            print('   arret : marqueur perdu.')
            code = 5
            break
        if last is not None:
            z_est = last[1] - speed * max(0.0, now - seen)
            if z_est <= Z_HARD_STOP:
                print('   ARRET D URGENCE : Z trop faible.')
                code = 4
                break
            if z_est <= stop_z:
                break
            speed = SPEED_FAR if z_est > tz_m + NEAR_ZONE else SPEED_NEAR
        if dist > max_dist or now - t_start > 40.0:
            print('   arret : distance ou duree maximale depassee.')
            code = 9
            break
        rig.cmd(LIN_SIGN * speed, 0.0)
        time.sleep(0.04)
    rig.stop()
    return code


def _cubic(e0, phi0, delta, e1):
    """Courbe lisse e(z) (polynome de degre 5) : part de (e0, cap phi0) a la profondeur z1+delta,
    arrive en e1 avec cap 0 et rotation nulle a z1 (pas de a-coup au debut ni a la fin).
    Retourne (a, b, c) avec e(u) = e1 + a u^3 + b u^4 + c u^5, u = z - z1."""
    E = e0 - e1
    t = math.tan(phi0)
    d2, d3, d4, d5 = delta ** 2, delta ** 3, delta ** 4, delta ** 5
    m = [[d3, d4, d5, E],
         [3 * d2, 4 * d3, 5 * d4, t],
         [6 * delta, 12 * d2, 20 * d3, 0.0]]
    for i in range(3):                       # elimination de Gauss
        piv = max(range(i, 3), key=lambda r: abs(m[r][i]))
        m[i], m[piv] = m[piv], m[i]
        for r in range(i + 1, 3):
            f = m[r][i] / m[i][i]
            for c in range(i, 4):
                m[r][c] -= f * m[i][c]
    x = [0.0, 0.0, 0.0]
    for i in (2, 1, 0):
        x[i] = (m[i][3] - sum(m[i][c] * x[c] for c in range(i + 1, 3))) / m[i][i]
    return tuple(x)


def _curve_eval(coef, u):
    """(ecart a e1, pente de(z), courbure e''(z)) au point u."""
    a, b, c = coef
    return (a * u ** 3 + b * u ** 4 + c * u ** 5,
            3 * a * u ** 2 + 4 * b * u ** 3 + 5 * c * u ** 4,
            6 * a * u + 12 * b * u ** 2 + 20 * c * u ** 3)


def _curve_peak(e0, phi0, delta, e1, n=40):
    """(angle maximum de la trajectoire, rotation maximum necessaire en rad/s) de la courbe."""
    coef = _cubic(e0, phi0, delta, e1)
    wp = pp = 0.0
    for i in range(n + 1):
        _, slope, curv = _curve_eval(coef, delta * i / n)
        ph = math.atan(slope)
        pp = max(pp, abs(ph))
        wp = max(wp, abs(v_real(CURVE_V) * curv * math.cos(ph) ** 3))
    return pp, wp


def _curve_feasible(e0, phi0, delta, e1):
    pp, wp = _curve_peak(e0, phi0, delta, e1)
    return pp <= math.radians(CURVE_PHI_MAX) and wp <= CURVE_W_PLAN


def state_from_meas(m, ty):
    """Mesure camera -> (e, z, phi) du CENTRE du robot dans le repere du marqueur.
    e : decalage lateral (> 0 : le robot est a droite de l'axe), z : distance au mur, phi : cap (> 0 : anti-horaire)."""
    phi = -math.radians(GAIN * (m['yaw'] - ty))
    xc, zc = m['x'], m['z']
    e_c = -xc * math.cos(phi) + zc * math.sin(phi)
    z_c = xc * math.sin(phi) + zc * math.cos(phi)
    return e_c + CAM_AHEAD * math.sin(phi), z_c + CAM_AHEAD * math.cos(phi), phi


# Reponse REELLE du robot (mesuree avec actuator_test.py) : (avance commandee) -> {rotation commandee: rotation reelle}
ACT_W = (0.0, 0.25, 0.5, 0.8, 1.0)
ACT_TAB = {0.05: (0.0, 0.060, 0.218, 0.388, 0.47),
           0.10: (0.0, 0.054, 0.181, 0.518, 0.74),
           0.15: (0.0, 0.054, 0.181, 0.518, 0.74)}      # 0.15 = meme chose que 0.10 (non mesure)


def v_real(v_cmd):
    """Vitesse reelle du robot pour une avance commandee (mesure : 0.05->0.025, 0.10->0.067 m/s)."""
    return max(0.02, 0.86 * v_cmd - 0.019)


def w_cmd(v_cmd, w_des):
    """Rotation a COMMANDER pour que le robot fasse REELLEMENT w_des (il ne fait que 10-50 % de ce qu'on lui demande)."""
    a = abs(w_des)
    if a < 1e-4:
        return 0.0
    vs = sorted(ACT_TAB)
    v = max(vs[0], min(vs[-1], v_cmd))
    i = 0 if v <= vs[1] else 1
    f = (v - vs[i]) / (vs[i + 1] - vs[i])
    row = [(1 - f) * x + f * y for x, y in zip(ACT_TAB[vs[i]], ACT_TAB[vs[i + 1]])]
    if a >= row[-1]:
        c = ACT_W[-1]
    else:
        c = ACT_W[-1]
        for k in range(1, len(row)):
            if a <= row[k]:
                g = (a - row[k - 1]) / (row[k] - row[k - 1])
                c = ACT_W[k - 1] + g * (ACT_W[k] - ACT_W[k - 1])
                break
    return math.copysign(c, w_des)


def _hist_at(hist, t):
    """Entree (t, e, z, phi) de l'historique la plus proche de t, ou None."""
    if not hist or t < hist[0][0] - 0.05:
        return None
    best = hist[0]
    for h in hist:
        if abs(h[0] - t) < abs(best[0] - t):
            best = h
    return best


def curve_run(rig, tx, tz, ty, m, enter=True):
    """Calcule UNE courbe (polynome de degre 5) jusqu'a l'entree du bac, la suit (avance + rotation en meme temps),
    puis avance droite lentement jusqu'a la cible. Position estimee en continu par fusion ROUES + CAMERA :
      * les roues donnent la position a chaque instant (rapide, mais derive) ;
      * chaque image camera est datee a l'instant ou elle a ete prise (retard CAM_DELAY), comparee a la position
        DES ROUES A CET INSTANT, et l'ecart corrige progressivement la position courante (pas de saut) ;
      * la camera de cote est imprecise en cap : le cap n'est corrige par la camera que pres de l'axe.
    Retourne (code, mesure)."""
    e1 = -(tx + DRIFT * (CURVE_ENTRY_Z * 1000.0 - tz)) / 1000.0
    z1 = CURVE_ENTRY_Z + CAM_AHEAD
    mf = rig.measure(n=30, timeout=6.0)          # robot arrete : mesure fine (mediane de 30 images)
    if mf is not None:
        m = mf
    e_r, z_r, phi0 = state_from_meas(m, ty)
    delta = z_r - z1
    print(f'   courbe calculee : decalage {e_r*1000:+.0f} mm (centre), cap {math.degrees(phi0):+.1f} deg, '
          f'longueur en Z {delta*1000:.0f} mm, arrivee X={-e1*1000:+.0f} mm')
    coef = _cubic(e_r, phi0, delta, e1)
    with rig.lock:
        ref_yaw = rig.odom[2]
        last_xy = (rig.odom[0], rig.odom[1])
    off_e = off_z = off_p = 0.0               # corrections camera (s'ajoutent a la position des roues)
    hist = []                                 # (t, e_roues, z_roues, phi_roues)
    t0 = time.monotonic()
    last_log = 0.0
    straight = False
    w_last = 0.0
    stamps = []
    seen_prev = None
    last_fuse = None
    rate = 8.0
    n_fuse = 0
    settled = False
    stop_z = tz / 1000.0 + LEAD_MM / 1000.0
    while True:
        now = time.monotonic()
        with rig.lock:
            ox, oy, oyaw = rig.odom
            rows = list(rig.samples[-3:])
            seen = rig.last_seen
        ds = math.hypot(ox - last_xy[0], oy - last_xy[1])
        last_xy = (ox, oy)
        phi_r = phi0 + (oyaw - ref_yaw)
        phi_s = phi_r + off_p
        e_r -= ds * math.sin(phi_s)
        z_r -= ds * math.cos(phi_s)
        hist.append((now, e_r, z_r, phi_r))
        hist = [h for h in hist if now - h[0] < 2.0]
        # ---- fusion camera (image datee) ----
        if seen != seen_prev:
            seen_prev = seen
            stamps.append(seen)
            stamps = [t for t in stamps if now - t < 2.5]
            if len(stamps) >= 4 and stamps[-1] > stamps[0]:
                rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
            h = _hist_at(hist, seen - CAM_DELAY)
            if h is not None and len(rows) >= 3 and now - seen < 0.3:
                xm = sorted(r[0] for r in rows)[1]
                zm = sorted(r[1] for r in rows)[1]
                ym = sorted(r[2] for r in rows)[1]
                phi_h = h[3] + off_p
                bearing = math.atan2(xm, zm)
                axis = abs(bearing) < math.radians(6.0) and abs(phi_h) < math.radians(8.0)
                phi_c = -math.radians(GAIN * (ym - ty))
                ip = phi_c - phi_h
                use_cam_phi = axis and abs(ip) < math.radians(6.0)
                phi_use = phi_c if use_cam_phi else phi_h          # pres de l'axe : le cap de la camera est fiable
                e_c = -xm * math.cos(phi_use) + zm * math.sin(phi_use)
                z_c = xm * math.sin(phi_use) + zm * math.cos(phi_use)
                ie = (e_c + CAM_AHEAD * math.sin(phi_use)) - (h[1] + off_e)
                iz = (z_c + CAM_AHEAD * math.cos(phi_use)) - (h[2] + off_z)
                dt = 0.15 if last_fuse is None else min(max(seen - last_fuse, 0.03), 0.6)
                calm = max(0.0, 1.0 - abs(w_last) / CURVE_FUSE_W)       # pas de correction pendant une rotation rapide
                if abs(ie) < 0.08 and abs(iz) < 0.15:
                    off_e += calm * (1.0 - math.exp(-dt / CURVE_TAU_E)) * ie
                    off_z += (1.0 - math.exp(-dt / CURVE_TAU_Z)) * iz
                    if use_cam_phi:
                        off_p += calm * (1.0 - math.exp(-dt / CURVE_TAU_P)) * ip
                    n_fuse += 1
                last_fuse = seen
        e = e_r + off_e
        z = z_r + off_z
        phi = phi_r + off_p
        z_cam = z - CAM_AHEAD * math.cos(phi)
        u = z - z1
        if not straight and u <= 0.0 and enter and CURVE_SETTLE and not settled:
            settled = True
            rig.stop()
            time.sleep(0.5)
            mm = rig.measure(n=25, timeout=5.0)
            if mm is not None:
                e_r, z_r, phi0 = state_from_meas(mm, ty)
                off_e = off_z = off_p = 0.0
                hist = []
                with rig.lock:
                    ref_yaw = rig.odom[2]
                    last_xy = (rig.odom[0], rig.odom[1])
                e, z, phi = e_r, z_r, phi0
                e_t = -(tx + DRIFT * (z * 1000.0 - tz)) / 1000.0
                print(f'   arret (mesure precise) : X={mm["x"]*1000:+.1f} mm  Z={mm["z"]*1000:.0f} mm  '
                      f'decalage {(e-e_t)*1000:+.1f} mm  cap {math.degrees(phi):+.2f} deg')
                if abs(e - e_t) * 1000.0 > SETTLE_E_MM or abs(math.degrees(phi)) > SETTLE_PHI_DEG:
                    e1 = -(tx + DRIFT * (CURVE_SETTLE_Z * 1000.0 - tz)) / 1000.0
                    z1 = CURVE_SETTLE_Z + CAM_AHEAD
                    if z - z1 >= 0.05 and _curve_feasible(e, phi, z - z1, e1):
                        coef = _cubic(e, phi, z - z1, e1)
                        print(f'   courbe corrective jusqu\'a Z={CURVE_SETTLE_Z*1000:.0f} mm.')
                        w_last = 0.0
                        continue
                    print('   correction trop faible ou pas de place pour une courbe : avance droite avec corrections.')
                z_cam = z - CAM_AHEAD * math.cos(phi)
                u = z - z1
        if not straight and u <= 0.0:
            if not enter:
                break
            straight = True
            print(f'   entree du bac (Z={z_cam*1000:.0f} mm, camera {rate:.0f} images/s, {n_fuse} recalages) : '
                  f'decalage {(e-e1)*1000:+.0f} mm, cap {math.degrees(phi):+.1f} deg -> avance droite lente.')
            if CURVE_STOP_AT_ENTRY:
                rig.stop()
                time.sleep(0.5)
                mm = rig.measure(n=30, timeout=5.0)
                if mm is not None:
                    en, zn, pn = state_from_meas(mm, ty)
                    print(f'   arret : X={mm["x"]*1000:+.1f} mm  Z={mm["z"]*1000:.0f} mm  cap {math.degrees(pn):+.2f} deg')
                    if YAW_SETTLE_DEG < abs(math.degrees(pn)) <= 12.0:
                        rig.rotate_by(-math.degrees(pn))
                        time.sleep(0.4)
                        mm = rig.measure(n=20, timeout=5.0) or mm
                    e_r, z_r, phi0 = state_from_meas(mm, ty)
                    off_e = off_z = off_p = 0.0
                    hist = []
                    with rig.lock:
                        ref_yaw = rig.odom[2]
                        last_xy = (rig.odom[0], rig.odom[1])
                    e, z, phi = e_r, z_r, phi0
                    z_cam = z - CAM_AHEAD * math.cos(phi)
        if z_cam <= Z_HARD_STOP + 0.02 or now - t0 > 60.0:
            rig.stop()
            print('   courbe : arret de securite.')
            return 4, None
        if straight:
            if z_cam <= stop_z - CURVE_Z_BIAS:
                break
            v = STRAIGHT_FAR if z_cam > tz / 1000.0 + NEAR_ZONE else SPEED_NEAR
            e_tgt = -(tx + DRIFT * (z_cam * 1000.0 - tz)) / 1000.0
            w = CURVE_KPHI * (0.0 - phi) + max(-CURVE_W_LAT_STRAIGHT, min(CURVE_W_LAT_STRAIGHT, CURVE_KE_STRAIGHT * (e - e_tgt)))
            wmax = 0.25 if z_cam > Z_ROT_ABSOLUTE + 0.04 else CURVE_W_STRAIGHT   # pres du mur : presque plus de rotation
            w = max(-wmax, min(wmax, w))
            w_last = w
            rig.cmd(LIN_SIGN * v, w_cmd(v, w))
            if now - last_log > 1.0:
                last_log = now
                print(f'   avance : Z={z_cam*1000:.0f} mm  decalage {(e-e_tgt)*1000:+.1f} mm  cap {math.degrees(phi):+.2f} deg  '
                      f'(correction camera du cap {math.degrees(off_p):+.2f} deg)')
        else:
            de, _, _ = _curve_eval(coef, u)
            e_des = e1 + de
            vr = v_real(CURVE_V)
            # le robot met du temps a tourner : on vise le cap et la rotation un peu en avance sur la courbe
            _, slope, curv2 = _curve_eval(coef, max(u - vr * CURVE_LEAD_S, 0.0))   # curv2 = e''(z)
            phi_des = math.atan(slope)
            w_ff = -vr * curv2 * math.cos(phi_des) ** 3
            w = w_ff + CURVE_KPHI * (phi_des - phi) + CURVE_KE * (e - e_des)
            w = max(-CURVE_W_MAX, min(CURVE_W_MAX, w))
            w_last = w
            rig.cmd(LIN_SIGN * CURVE_V, w_cmd(CURVE_V, w))
            if now - last_log > 1.0:
                last_log = now
                print(f'   courbe : Z={z_cam*1000:.0f} mm  decalage {e*1000:+.0f} mm (prevu {e_des*1000:+.0f})  '
                      f'cap {math.degrees(phi):+.1f} deg  rotation {w:+.2f} rad/s')
        time.sleep(0.04)
    rig.stop()
    time.sleep(0.4)
    if not enter:
        m2 = remeasure(rig)
        if m2 is None:
            print('   courbe : marqueur perdu a l\'arrivee.')
            return 5, None
        print(f'   fin de courbe : X={m2["x"]*1000:+.1f} mm  Z={m2["z"]*1000:.0f} mm  yaw={m2["yaw"]:+.2f} deg')
        return 0, m2
    mf = rig.measure()
    if mf is None:
        print('   verification : marqueur non vu a l\'arret (position estimee par les roues).')
        return 0, None
    ex, ez, ey, ok_arm, ok_fine = verdict(mf, tx, tz, ty)
    print(f'FINAL : X={mf["x"]*1000:+.1f} (ecart {ex:+.1f} mm)  Z={mf["z"]*1000:.1f} '
          f'(ecart {ez:+.1f} mm)  yaw={mf["yaw"]:+.2f} (ecart {ey:+.2f} deg)')
    print(f'   seuils bras : {"OK" if ok_arm else "hors tolerance"} ; seuils fins : {"OK" if ok_fine else "hors tolerance"}')
    return 0, mf


def acquire(rig, m):
    """Marqueur vu et a peu pres dans l'axe. Retourne la mesure ou None."""
    if m is None:
        front = getattr(rig, 'front_min', None)
        if front is not None and front < FRONT_ROT_MIN:
            print(f'Marqueur non visible et mur a {front*100:.0f} cm devant : pas de balayage, '
                  'recul droit de 25 cm d\'abord.')
            if retreat(rig, 0.25):
                return None
            m = rig.measure(timeout=2.0)
        if m is None:
            print('Marqueur non visible : petit balayage sur place.')
            m = scan_for_marker(rig)
            if m is None:
                return None
    bearing = math.degrees(math.atan2(-m['x'], m['z']))      # > 0 : marqueur a gauche
    if abs(bearing) > 25.0 and m['z'] >= Z_ROT_ABSOLUTE:
        print(f'Marqueur a {bearing:+.0f} deg de l\'axe : le robot se tourne vers lui.')
        rig.rotate_by(bearing)
        m = remeasure(rig)
    return m


def verdict(m, tx, tz, ty):
    ex, ez, ey = m['x'] * 1000 - tx, m['z'] * 1000 - tz, m['yaw'] - ty
    ok_arm = abs(ex) <= ARM[0] and abs(ey) <= ARM[1] and abs(ez) <= ARM[2]
    ok_fine = abs(ex) <= FINE[0] and abs(ey) <= FINE[1] and abs(ez) <= FINE[2]
    return ex, ez, ey, ok_arm, ok_fine


def describe_plan(m, tx, tz, ty):
    d = tx_at(tx, tz, m) - m['x'] * 1000.0
    ey = m['yaw'] - ty
    print(f'Decalage X a corriger : {d:+.0f} mm ; yaw a corriger : {ey:+.2f} deg ; Z={m["z"]*1000:.0f} mm')
    need = z_needed(d)
    if m['z'] < need - 0.03:
        print(f'  -> recul droit d\'environ {min(need - m["z"], BACK_MAX)*1000:.0f} mm pour avoir la place.')
    if abs(d) > D_MAX_MM:
        print(f'  ATTENTION : decalage > {D_MAX_MM:.0f} mm, non corrigeable par ce script.')
    elif abs(d) > X_FIX_MM:
        p = plan_lateral(d, max(m['z'], need))
        if p:
            print(f'  -> manoeuvre de X : rotation {math.copysign(p[0], d):+.0f} deg, avance {p[1]*1000:.0f} mm, '
                  f'rotation inverse.')
    if abs(ey) > YAW_FIX_DEG:
        print('  -> rotation(s) sur place pour le yaw.')


# ---------------- sequence complete ----------------
def run_dock(rig, tx, tz, ty, go=False, align_only=False, curve=False):
    """Retourne un code : 0 ok, 2 marqueur introuvable, 3 depart impossible, 4 urgence Z,
    5 marqueur perdu, 9 distance, 10 hors tolerance bras, 11 pas d'entree, 12 recul bloque,
    13 mesure/rotation incoherente, 14 cap non retabli."""
    m = rig.measure(timeout=2.0)
    if m is None and go:
        # Nav2 vient de nous amener devant le marqueur : s'il n'est pas vu tout de suite, c'est le retard de la camera.
        # On ATTEND (robot immobile) avant de chercher en tournant.
        for k in range(3):
            print(f'Marqueur pas encore vu (retard camera) : on attend, essai {k + 1}/3...')
            m = rig.measure(n=10, timeout=4.0)
            if m is not None:
                break
    if m is None and not go:
        print('Marqueur non visible. Avec --go, le robot le cherchera en tournant (+-60 deg).')
        return 0
    if go:
        rig.enable_motors()
        time.sleep(0.3)
        m = acquire(rig, m)
        if m is None:
            print('ARRET : marqueur introuvable.')
            return 2
    print(f'Cible  : X={tx:+.1f} mm  Z={tz:.0f} mm  yaw={ty:+.2f} deg')
    print(f'Depart : X={m["x"]*1000:+.1f} mm  Z={m["z"]*1000:.0f} mm  yaw={m["yaw"]:+.2f} deg')
    if abs(m['yaw'] - ty) > 25.0:
        print(f'ARRET : yaw a {m["yaw"]-ty:+.1f} deg de la cible (> 25 deg) : le marqueur sortirait du champ.')
        return 3
    if m['z'] < 0.22:
        print('ARRET : Z < 220 mm, le bras touche le mur. Reculez a la main.')
        return 3
    if not go:
        describe_plan(m, tx, tz, ty)
        print('Essai a blanc : aucun mouvement. Ajoutez --go.')
        return 0

    if curve:
        e0, z0, p0 = state_from_meas(m, ty)
        e1 = -tx / 1000.0
        z1 = CURVE_ENTRY_Z + CAM_AHEAD
        ok = (abs(e0 - e1) * 1000.0 <= CURVE_D_MAX and abs(m['yaw'] - ty) <= CURVE_YAW_MAX
              and abs(math.degrees(p0)) <= CURVE_YAW_MAX and m['z'] <= 1.7)
        if ok:
            # place disponible : il faut que la courbe reste sous l'angle maximum
            need = z0 - z1
            if not _curve_feasible(e0, p0, max(need, 0.05), e1):
                dd = max(need, 0.05)
                while dd < need + BACK_MAX and not _curve_feasible(e0, p0, dd, e1):
                    dd += 0.05
                back = dd - need
                if back > 0.0 and _curve_feasible(e0, p0, dd, e1):
                    print(f'Courbe : pas assez de place (Z={m["z"]*1000:.0f} mm) : recul droit de {back*1000:.0f} mm.')
                    if retreat(rig, back):
                        return 12
                    m = remeasure(rig)
                    if m is None:
                        return 5
                else:
                    ok = False
        if ok:
            c, m2 = curve_run(rig, tx, tz, ty, m, enter=not align_only)
            if c:
                return c
            if not align_only:
                print('\nRESULTAT : DOCKING TERMINE (une seule passe).')
                return 0
            m = m2
        else:
            print('Hors de la courbe (decalage ou cap trop grand) : manoeuvre classique.')

    if m['z'] > Z_FAR:
        print(f'Z={m["z"]*1000:.0f} mm : loin, avance droite jusqu\'a {Z_FAR_TO*1000:.0f} mm.')
        c = approach(rig, m, Z_FAR_TO)
        if c:
            return c
        m = remeasure(rig)
        if m is None:
            return 5


    for cyc in range(1, MAX_CYCLES + 2):
        d = tx_at(tx, tz, m) - m['x'] * 1000.0
        ey = m['yaw'] - ty
        print(f'\n--- tour {cyc} : X a corriger {d:+.0f} mm, yaw {ey:+.2f} deg, Z={m["z"]*1000:.0f} mm ---')
        if abs(d) <= X_FIX_MM and abs(ey) <= YAW_FIX_DEG:
            pass
            print('   X et yaw bons.')
            break
        if cyc > MAX_CYCLES:
            break
        # 1) place pour manoeuvrer : recul DROIT, avant toute rotation
        need = z_needed(min(abs(d), D_MAX_MM))
        if m['z'] < need - 0.03:
            back = min(need - m['z'], BACK_MAX)
            print(f'   Z={m["z"]*1000:.0f} mm < {need*1000:.0f} : recul droit de {back*1000:.0f} mm.')
            if retreat(rig, back):
                return 12
            m = remeasure(rig)
            if m is None:
                print('ARRET : marqueur perdu apres le recul.')
                return 5
        # 2) yaw
        if abs(m['yaw'] - ty) > YAW_FIX_DEG:
            m = realign(rig, ty, m)
            if m is None:
                print('ARRET : marqueur perdu pendant l\'alignement.')
                return 5
            if m.pop('_incoherent', False):
                return 13
        # 3) X
        d = tx_at(tx, tz, m) - m['x'] * 1000.0
        if abs(d) > D_MAX_MM:
            print(f'ARRET : decalage {d:+.0f} mm > {D_MAX_MM:.0f} mm. Rapprochez le robot du centre.')
            return 3
        if abs(d) > X_FIX_MM:
            p = plan_lateral(d, m['z'])
            if p is None:
                print(f'   decalage {d:+.0f} mm : pas la place de manoeuvrer (Z={m["z"]*1000:.0f} mm).')
                continue
            th, L = p
            sign = 1.0 if d > 0 else -1.0       # d > 0 : X doit augmenter -> rotation anti-horaire
            print(f'   X : decalage {d:+.0f} mm -> rotation {sign*th:+.0f} deg, avance {L*1000:.0f} mm, '
                  f'rotation inverse (Z attendu ~{(m["z"]-L*math.cos(math.radians(th)))*1000:.0f} mm)')
            with rig.lock:
                h0 = rig.odom[2]
            r1 = rotate_to(rig, h0 + sign * math.radians(th))
            print(f'   cap odom apres rotation : {odom_deg(rig) - math.degrees(h0):+.1f} deg (ecart {r1:+.1f})')
            done, _ = drive(rig, L)
            resid = rotate_to(rig, h0, tol_deg=1.0)
            print(f'   avance mesuree : {done*1000:.0f} mm ; cap odom final {odom_deg(rig) - math.degrees(h0):+.1f} deg '
                  f'par rapport au depart (ecart {resid:+.1f})')
            if abs(resid) > HEADING_ABNORMAL_DEG:
                print('ARRET : le cap n\'a pas pu etre remis a sa valeur. Stop par securite.')
                return 14
        m1 = remeasure(rig)
        if m1 is None:
            print('ARRET : marqueur perdu apres la manoeuvre.')
            return 5
        m = m1

    ex_pre = tx_at(tx, tz, m) - m['x'] * 1000.0
    ey_pre = m['yaw'] - ty
    enterable = abs(ex_pre) <= ENTRY_X_MM and abs(ey_pre) <= ENTRY_YAW_DEG
    print(f'\nAvant entree : X ecart {ex_pre:+.1f} mm, yaw ecart {ey_pre:+.2f} deg, Z={m["z"]*1000:.0f} mm -> '
          f'{"PORTE OUVERTE" if enterable else "PORTE FERMEE"} '
          f'(X <= {ENTRY_X_MM:.0f} mm, yaw <= {ENTRY_YAW_DEG} deg)')
    if not enterable:
        print('Alignement moyen : on avance quand meme (la camera corrige pas a pas pendant l\'avance).')
    if align_only:
        print('--align-only : arret ici, devant le bac.')
        return 0
    if not (0.28 <= m['z'] <= 1.60):
        print(f'ARRET : Z={m["z"]*1000:.0f} mm hors de [280, 1600] mm pour l\'avance.')
        return 3
    print(f'Avance droite de {(m["z"]*1000 - tz):.0f} mm')
    code = approach(rig, m, tz / 1000.0)
    if code:
        return code
    mf = rig.measure()
    if mf is None:
        print('ARRET : marqueur perdu a la verification.')
        return 5
    ex, ez, ey, ok_arm, ok_fine = verdict(mf, tx, tz, ty)
    print(f'FINAL : X={mf["x"]*1000:+.1f} (ecart {ex:+.1f} mm)  Z={mf["z"]*1000:.1f} '
          f'(ecart {ez:+.1f} mm)  yaw={mf["yaw"]:+.2f} (ecart {ey:+.2f} deg)')
    print(f'   seuils bras : {"OK" if ok_arm else "HORS TOLERANCE"} ; '
          f'seuils fins : {"OK" if ok_fine else "hors tolerance"}')
    print('\nRESULTAT : DOCKING TERMINE' + ('' if ok_arm else ' (ecart au-dessus des seuils du bras, on continue quand meme).'))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--id', type=int, required=True, choices=(0, 1, 2, 3))
    ap.add_argument('--go', action='store_true')
    ap.add_argument('--align-only', action='store_true', help='se place devant le bac sans entrer')
    ap.add_argument('--calibrate', action='store_true',
                    help='enregistre la pose actuelle (placee a la main) comme cible, sans bouger')
    ap.add_argument('--curve', action='store_true',
                    help='calcule une courbe jusqu\'a l\'entree du bac et la suit (avance + rotation en meme temps)')
    ap.add_argument('--pause-bridge', action='store_true',
                    help='met le pont Nav2 en pause (SIGSTOP) pendant le docking (par defaut : NON, le pont reste actif)')
    ap.add_argument('--keep-bridge', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--z-final', type=float, default=None, help='Z d\'arret final en mm')
    opts = ap.parse_args()
    if rclpy is None or DockRig is None:
        print('rclpy absent : lancez ce script sur le robot.')
        return 1
    tgt = load_targets(opts.id)
    if tgt is None and not opts.calibrate:
        print(f'Aucune cible pour ID{opts.id} : lancez d\'abord --calibrate.')
        return 1
    rclpy.init()
    rig = DockRig(opts.id, marker_size())
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(rig)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    code = 0
    paused = False
    if opts.go and opts.pause_bridge and not opts.keep_bridge:
        paused = bridge_signal('STOP')
        print('Pont Nav2 mis en pause.' if paused else '(pont Nav2 non trouve : rien a mettre en pause)')
    try:
        t0 = time.monotonic()
        while (rig.K is None or rig.odom is None) and time.monotonic() - t0 < 10.0:
            time.sleep(0.1)
        if rig.K is None or rig.odom is None:
            print('ARRET : camera ou /odom indisponible.')
            return 2
        t1 = time.monotonic()
        while not rig.enc_ok and time.monotonic() - t1 < 2.0:
            time.sleep(0.05)
        time.sleep(0.3)
        print('Cap : encodeurs des roues.' if rig.enc_ok else 'Cap : /odom (encodeurs non recus).')
        if opts.calibrate:
            m = rig.measure(n=40, timeout=10.0)
            if m is None:
                print('ARRET : marqueur non vu.')
                return 2
            x, z, yw = m['x'] * 1000.0, m['z'] * 1000.0, m['yaw']
            print(f'Pose mesuree (mediane de 40 images) : X={x:+.2f} mm  Z={z:.2f} mm  yaw={yw:+.3f} deg')
            save_target(opts.id, x, z, yw)
            print(f'Enregistre dans {TARGET_FILE} (ancienne version : .bak).')
            return 0
        tx, tz, ty, src = tgt
        if opts.z_final is not None:
            tz = opts.z_final
        print(f'{VERSION}  ID{opts.id}  cibles : {src}')
        code = run_dock(rig, tx, tz, ty, go=opts.go, align_only=opts.align_only, curve=opts.curve)
    except KeyboardInterrupt:
        print('\nCtrl+C : arret.')
        code = 6
    finally:
        try:
            rig.stop()
        except Exception:
            pass
        if paused:
            bridge_signal('CONT')
            print('Pont Nav2 relance.')
        executor.shutdown()
        spin.join(timeout=2.0)
        rig.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
