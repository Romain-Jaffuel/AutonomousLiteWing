#!/usr/bin/env python3
"""Mission layer: what to do with what vision sees, and a simulated drone to
test it on without spinning anything.

The decision (decider) is shared with vision.py, so the command shown on the
dashboard is the one the mission would send. The state machine (Mission)
talks to a drone through four calls, decoller / consigne / atterrir / couper,
plus etat(); FauxDrone implements them, the real backend will do the same
over send_hover_setpoint streamed at 20 Hz.

    python scripts/mission.py               every scenario, PASS/FAIL, exit 0/1
    python scripts/mission.py suivi --png   one scenario, top view saved
    python scripts/mission.py --direct      live, on vision.py's observations
    python scripts/mission.py --direct --drone reel     same, real drone [MOTORS]

Conventions: avance in m/s along the nose, never negative (the drone does not
back into what it cannot see); lacet in deg/s, positive to the left (CCW).
The sign the firmware expects is to be checked on the real drone.
"""
import argparse
import csv
import json
import math
import os
import random
import socket
import sys
import threading
import time
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import safety  # noqa: E402

RACINE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@dataclass
class Reglages:
    seuil: float = 0.8          # m, a sector nearer than this is blocked
    suivi: float = 1.5          # m, distance kept to the target
    hauteur: float = 0.5        # m
    v_max: float = 0.3          # m/s, hard cap whatever the sums allow
    lacet_max: float = 60.0     # deg/s
    gain: float = 0.6           # m/s per m of distance error
    latence: float = 0.15       # s, frame to command, to be measured
    freinage: float = 1.0       # m/s^2, to be measured
    marge: float = 0.3          # m kept from anything, drone radius included
    flanc: float = 0.6          # m, no advance with a side sector nearer: the
                                # thing leaves the field before it is passed
    image_hold: float = 0.3     # s without a frame -> HOLD
    image_poser: float = 1.5    # s without a frame -> land
    cible_poser: float = 3.0    # s without the target -> land (it does not search)
    rayon_zone: float = 3.0     # m from take-off point -> land


def vitesse_max(r):
    """Fastest speed that still stops short of an obstacle first seen at the
    threshold: v*latency + v^2/(2*braking) <= threshold - margin."""
    d = max(r.seuil - r.marge, 0.0)
    a, L = r.freinage, r.latence
    v = -a * L + math.sqrt((a * L) ** 2 + 2 * a * d)
    return min(v, r.v_max)


def decider(obs, r):
    """(state, avance m/s, lacet deg/s) from one vision observation.

    Obstacles first: a blocked centre turns the drone toward the freer side,
    never sidesteps. Then the target: turn to face it, close in only when it
    is roughly ahead, and never back away from it.
    """
    o = obs['obstacles']
    if not o['centre']['libre']:
        if not o['gauche']['libre'] and not o['droite']['libre']:
            return 'HOLD', 0.0, 0.0
        sens = 1.0 if o['gauche']['m'] > o['droite']['m'] else -1.0
        return 'TOURNER', 0.0, sens * r.lacet_max
    c = obs.get('cible')
    if c is None:
        return 'HOLD', 0.0, 0.0
    lacet = max(-1.0, min(1.0, -c['ecart_x'] * 2.0)) * r.lacet_max
    aligne = max(0.0, 1.0 - 3.0 * abs(c['ecart_x']))
    # Room ahead: never plan to end nearer than the margin to what is there.
    libre = o['centre']['m'] - r.marge - r.latence * r.v_max
    avance = min((c['m'] - r.suivi) * r.gain, vitesse_max(r), max(libre, 0.0))
    if min(o['gauche']['m'], o['droite']['m']) < r.flanc:
        avance = 0.0
    return 'SUIVRE', round(max(avance, 0.0) * aligne, 3), round(lacet, 1)


class Mission:
    """DECOLLAGE -> VOL -> ATTERRISSAGE -> FINI, plus COUPURE on operator abort.

    One call per control tick. Every exit except the operator's lands: a cut
    in the air drops the drone, which is worse than what triggered it.
    """

    def __init__(self, drone, r):
        self.drone, self.r = drone, r
        self.etat, self.motif = 'DECOLLAGE', None
        self.t_cible = None
        self.decision = ('HOLD', 0.0, 0.0)
        drone.decoller(r.hauteur)

    def poser(self, motif):
        if self.etat in ('DECOLLAGE', 'VOL'):
            self.etat, self.motif = 'ATTERRISSAGE', motif
            self.drone.atterrir()

    def pas(self, t, obs, abort=False):
        e = self.drone.etat()
        if abort:
            self.etat, self.motif = 'COUPURE', 'operateur'
            self.drone.couper()
            return self.etat
        if self.etat == 'ATTERRISSAGE' and not e['en_vol']:
            self.etat = 'FINI'
        if self.etat in ('FINI', 'COUPURE'):
            return self.etat
        if not e['en_vol'] and self.etat == 'VOL':
            self.etat, self.motif = 'FINI', 'drone au sol de lui-meme'
            return self.etat

        if e['vbat'] < safety.VBAT_PLANCHER:
            self.poser(f"batterie {e['vbat']:.2f} V")
        elif math.hypot(e['x'], e['y']) > self.r.rayon_zone:
            self.poser('hors zone')
        if self.etat == 'DECOLLAGE' and e['z'] > 0.9 * self.r.hauteur:
            self.etat = 'VOL'
        # A setpoint every tick, in every state: the firmware cuts after
        # ~0.5 s without one. The backend must not repeat it on its own, or a
        # frozen mission would keep the last speed instead of being cut.
        if self.etat == 'DECOLLAGE':
            self.drone.consigne(0.0, 0.0, self.r.hauteur)
            return self.etat
        if self.etat == 'ATTERRISSAGE':
            self.drone.consigne(0.0, 0.0, 0.0)
            return self.etat

        age = t - obs['t'] if obs else float('inf')
        if age > self.r.image_poser:
            self.poser(f'plus d image depuis {age:.1f} s')
            return self.pas(t, obs)
        if obs and obs.get('cible') is not None:
            self.t_cible = t
        elif self.t_cible is None:
            self.t_cible = t                # target never seen: start the clock
        if t - self.t_cible > self.r.cible_poser:
            self.poser('cible perdue')
            return self.pas(t, obs)

        self.decision = ('HOLD', 0.0, 0.0) if age > self.r.image_hold \
            else decider(obs, self.r)
        _, avance, lacet = self.decision
        self.drone.consigne(avance, lacet, self.r.hauteur)
        return self.etat


# --- simulated world -------------------------------------------------------

class FauxDrone:
    """Kinematics, not aerodynamics: first-order response to setpoints, drift,
    battery sag, and the firmware's watchdog that cuts without a setpoint.
    Enough to break the mission logic, not to tune a controller."""

    TAU_V, TAU_LACET, TAU_Z = 0.35, 0.15, 0.4
    CHIEN_DE_GARDE = 0.5

    def __init__(self, rng, vbat=4.10, conso=0.004, derive=0.02):
        self.rng, self.derive_max = rng, derive
        self.x = self.y = self.cap = self.z = 0.0
        self.v = self.w = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.en_vol, self.coupe, self.t, self.t_cmd = False, False, 0.0, 0.0
        self.vbat0, self.conso = vbat, conso
        self.derive = (0.0, 0.0)

    def decoller(self, h):
        self.en_vol, self.cmd, self.t_cmd = True, (0.0, 0.0, h), self.t

    def consigne(self, avance, lacet, h):
        self.cmd, self.t_cmd = (avance, lacet, h), self.t

    def atterrir(self):
        self.cmd, self.t_cmd = (0.0, 0.0, 0.0), self.t

    def couper(self):
        self.en_vol, self.coupe, self.z = False, True, 0.0

    def etat(self):
        sag = 0.4 if self.en_vol else 0.0
        return {'x': self.x, 'y': self.y, 'z': self.z, 'cap': self.cap,
                'en_vol': self.en_vol, 'vbat': self.vbat0 - self.conso * self.t - sag}

    def avancer(self, dt):
        self.t += dt
        if not self.en_vol:
            return
        if self.t - self.t_cmd > self.CHIEN_DE_GARDE:
            self.couper()
            return
        avance, lacet, h = self.cmd
        self.v += (avance - self.v) * dt / self.TAU_V
        self.w += (lacet - self.w) * dt / self.TAU_LACET
        self.z += (h - self.z) * dt / self.TAU_Z
        self.cap += math.radians(self.w) * dt
        # Flow-sensor drift: a random walk on velocity, capped. Unmeasured:
        # the real figure comes from hovering with the module (P0).
        dx, dy, k = *self.derive, self.derive_max
        self.derive = (dx + self.rng.gauss(0, k / 10), dy + self.rng.gauss(0, k / 10))
        self.derive = tuple(max(-k, min(k, d)) for d in self.derive)
        self.x += (self.v * math.cos(self.cap) + self.derive[0]) * dt
        self.y += (self.v * math.sin(self.cap) + self.derive[1]) * dt
        if h == 0.0 and self.z < 0.03:
            self.en_vol, self.z = False, 0.0


@dataclass
class Monde:
    """Room with walls at ±demi_x, ±demi_y, round obstacles, one walking person."""
    demi_x: float = 2.25
    demi_y: float = 2.0
    obstacles: tuple = ()           # (x, y, radius)
    chemin: tuple = ((1.8, 0.0),)   # person's waypoints
    v_personne: float = 0.4
    champ: float = 65.0             # camera horizontal field, deg

    def personne(self, t):
        """Position along the waypoints at walking speed, then stops."""
        pts, reste = self.chemin, self.v_personne * t
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            d = math.hypot(x1 - x0, y1 - y0)
            if reste <= d:
                k = reste / d if d else 0.0
                return x0 + k * (x1 - x0), y0 + k * (y1 - y0)
            reste -= d
        return pts[-1]

    def rayon(self, x, y, angle, t, avec_personne=True):
        """Distance to the first thing hit along a ray: walls, obstacles, person."""
        c, s = math.cos(angle), math.sin(angle)
        d = min(((self.demi_x * (1 if c > 0 else -1) - x) / c) if abs(c) > 1e-9 else 1e9,
                ((self.demi_y * (1 if s > 0 else -1) - y) / s) if abs(s) > 1e-9 else 1e9)
        cercles = list(self.obstacles)
        if avec_personne:
            cercles.append((*self.personne(t), 0.25))
        for ox, oy, rr in cercles:
            fx, fy = ox - x, oy - y
            proj = fx * c + fy * s
            perp2 = fx * fx + fy * fy - proj * proj
            if proj > 0 and perp2 < rr * rr:
                d = min(d, proj - math.sqrt(rr * rr - perp2))
        return max(d, 0.0)

    def collision(self, x, y, t, rayon_drone=0.1):
        if abs(x) > self.demi_x - rayon_drone or abs(y) > self.demi_y - rayon_drone:
            return 'mur'
        for ox, oy, rr in self.obstacles:
            if math.hypot(ox - x, oy - y) < rr + rayon_drone:
                return 'obstacle'
        px, py = self.personne(t)
        if math.hypot(px - x, py - y) < 0.25 + rayon_drone:
            return 'personne'
        return None

    def observer(self, d, t, r, echelle=1.0):
        """What vision.py would report: sector depths and the target, if seen."""
        demi = math.radians(self.champ) / 2
        obs = {'t': t, 'obstacles': {}, 'cible': None}
        for i, nom in enumerate(('gauche', 'centre', 'droite')):
            # Left sector covers the left third of the image, i.e. +angles.
            a0 = demi - i * 2 * demi / 3
            angles = [a0 - k * (2 * demi / 3) / 6 for k in range(7)]
            m = min(self.rayon(d.x, d.y, d.cap + a, t) * math.cos(a) for a in angles)
            m *= echelle
            obs['obstacles'][nom] = {'m': round(m, 2), 'libre': m >= r.seuil}
        px, py = self.personne(t)
        dist = math.hypot(px - d.x, py - d.y)
        rel = (math.atan2(py - d.y, px - d.x) - d.cap + math.pi) % (2 * math.pi) - math.pi
        cache = self.rayon(d.x, d.y, d.cap + rel, t, avec_personne=False) < dist - 0.25
        if abs(rel) < demi and dist < 5.0 and not cache:
            obs['cible'] = {'m': round(dist * math.cos(rel) * echelle, 2),
                            'ecart_x': round(-rel / (2 * demi), 3)}
        return obs


# --- scenarios -------------------------------------------------------------

SCENARIOS = {
    # name: (world, sim options, what must hold)
    # The person ends up walking back toward the drone, which does not back
    # away: the distance may shrink, the target must not be lost.
    'suivi': (Monde(chemin=((1.8, 0.0), (1.8, 1.2), (0.5, 1.4))),
              {}, {'collision': None, 'etat': 'VOL', 'distance_finale': (0.7, 1.9)}),
    # Target visible, a pillar half across the way to it.
    'obstacle': (Monde(obstacles=((1.0, 0.3, 0.15),), chemin=((2.1, 0.0),)),
                 {}, {'collision': None}),
    # Nose 0.65 m from a wall, target behind on the left: turn, never push on.
    'mur_en_face': (Monde(chemin=((0.0, 1.2),)),
                    {'cap0': 0.0, 'x0': 1.6}, {'collision': None}),
    'perte_image': (Monde(chemin=((2.0, 0.0),)), {'coupure_image': 5.0},
                    {'motif': 'plus d image', 'pose_avant': 5.0 + 1.5 + 3.0}),
    # The person walks out of the room at 6 s: hover, then land, no search.
    'perte_cible': (Monde(chemin=((1.8, 0.0), (1.8, 1.2))),
                    {'cible_partie': 6.0}, {'collision': None, 'motif': 'cible perdue',
                                            'pose_avant': 6.0 + 3.0 + 3.0}),
    'batterie': (Monde(chemin=((1.8, 0.0),)), {'vbat': 3.85, 'conso': 0.01},
                 {'motif': 'batterie'}),
    'chien_de_garde': (Monde(chemin=((1.8, 0.0),)), {'gel_boucle': 4.0},
                       {'coupe_par_firmware': True}),
    # Depth read 1.6x too far, i.e. not calibrated: the margin is eaten.
    # Informative, expected to fail: it is the case for calibrating first.
    'echelle_fausse': (Monde(obstacles=((1.0, 0.3, 0.15),), chemin=((2.1, 0.0),)),
                       {'echelle': 1.6}, {'collision': None}),
}


INFORMATIFS = ('echelle_fausse',)


def simuler(nom, graine=1, duree=25.0, dt=0.05, derive=0.02):
    monde, opt, _ = SCENARIOS[nom]
    r = Reglages()
    rng = random.Random(graine)
    d = FauxDrone(rng, vbat=opt.get('vbat', 4.10), conso=opt.get('conso', 0.004), derive=derive)
    d.x, d.cap = opt.get('x0', 0.0), opt.get('cap0', 0.0)
    m = Mission(d, r)
    file, trace, t, res = [], [], 0.0, {'collision': None, 'proche_min': 9.9}
    while t < duree:
        # Vision arrives late: the observation used now was taken `latence` ago.
        if t < opt.get('coupure_image', 1e9):
            o = monde.observer(d, t, r, opt.get('echelle', 1.0))
            if t >= opt.get('cible_partie', 1e9):
                o['cible'] = None
            file.append(o)
        while len(file) > 1 and file[1]['t'] <= t - r.latence:
            file.pop(0)
        obs = file[0] if file and file[0]['t'] <= t - r.latence else None
        gel = opt.get('gel_boucle')
        if not (gel and gel <= t < gel + 1.0):      # control loop frozen
            m.pas(t, obs)
        d.avancer(dt)
        t += dt
        if d.en_vol:
            c = monde.collision(d.x, d.y, t)
            res['collision'] = res['collision'] or (c and f'{c} a {t:.1f} s')
            proche = min(monde.rayon(d.x, d.y, a / 8 * math.pi, t) for a in range(16))
            res['proche_min'] = min(res['proche_min'], proche)
        trace.append((t, d.x, d.y, d.cap, d.z, *monde.personne(t), m.etat, m.decision[0]))
        if m.etat in ('FINI', 'COUPURE') or d.coupe:
            break
    px, py = monde.personne(t)
    res.update({'etat': m.etat, 'motif': m.motif, 't_fin': round(t, 2),
                'coupe_par_firmware': d.coupe and m.etat != 'COUPURE',
                'distance_finale': round(math.hypot(px - d.x, py - d.y), 2),
                'proche_min': round(res['proche_min'], 2)})
    return res, trace


def verifier(nom, res):
    attendu, ok = SCENARIOS[nom][2], []
    for cle, val in attendu.items():
        if cle == 'distance_finale':
            ok.append(val[0] <= res[cle] <= val[1])
        elif cle == 'motif':
            ok.append(bool(res['motif']) and res['motif'].startswith(val))
        elif cle == 'pose_avant':
            ok.append(res['etat'] == 'FINI' and res['t_fin'] <= val)
        else:
            ok.append(res[cle] == val)
    return all(ok)


def vue_dessus(nom, trace, chemin):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    monde = SCENARIOS[nom][0]
    fig, ax = plt.subplots(figsize=(6, 5.4))
    ax.add_patch(plt.Rectangle((-monde.demi_x, -monde.demi_y), 2 * monde.demi_x,
                               2 * monde.demi_y, fill=False, lw=2))
    for ox, oy, rr in monde.obstacles:
        ax.add_patch(plt.Circle((ox, oy), rr, color='0.4'))
    ax.plot([p[1] for p in trace], [p[2] for p in trace], label='drone')
    ax.plot([p[5] for p in trace], [p[6] for p in trace], '--', color='C1')
    ax.plot(trace[-1][5], trace[-1][6], 'o', color='C1', ms=12, label='personne')
    for p in trace[::20]:
        ax.arrow(p[1], p[2], 0.15 * math.cos(p[3]), 0.15 * math.sin(p[3]),
                 head_width=0.05, color='C0')
    ax.set_aspect('equal')
    ax.set_title(nom)
    ax.legend(loc='lower left')
    fig.savefig(chemin, dpi=90, bbox_inches='tight')
    plt.close(fig)


# --- live: vision.py's observations, simulated or real drone ---------------

PORT_VISION = 5600


class Recepteur:
    """Newest observation from vision.py over local UDP; older ones are lost,
    which is the point: the mission acts on the latest frame only."""

    def __init__(self, port=PORT_VISION):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('127.0.0.1', port))
        self.s.settimeout(0.2)
        self.obs, self.recues, self.actif = None, 0, True
        threading.Thread(target=self._lire, daemon=True).start()

    def _lire(self):
        while self.actif:
            try:
                data = self.s.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            self.obs = json.loads(data)
            self.recues += 1

    def fermer(self):
        self.actif = False
        self.s.close()


class DroneReel:
    """The four calls on the real drone, through streamed hover setpoints.

    NOT YET FLOWN. One setpoint per mission tick and none of its own: if the
    mission stalls, the firmware's watchdog must notice. The height setpoint
    is ramped so take-off and landing are not steps.
    """

    RAMPE = 0.3                  # m/s on the height setpoint

    def __init__(self):
        from litewing import LiteWing
        self.lw = LiteWing(ip=safety.IP)
        self.lw.thrust_base = safety.POUSSEE_BASE      # sent by connect()
        self.lw.connect()
        cf = next(getattr(self.lw, n) for n in ('_cf_instance', '_cf', 'cf')
                  if getattr(self.lw, n, None) is not None)
        safety.appliquer_reglages(cf)                  # Kalman, or no flow
        self.cf = cf.commander
        self.lw.arm()            # refuses without the flow and ToF sensors
        self.z_cmd, self.t, self.en_vol, self.coupe = 0.0, time.time(), False, False

    def decoller(self, h):
        self.en_vol = True

    def consigne(self, avance, lacet, h):
        now = time.time()
        pas = self.RAMPE * min(now - self.t, 0.1)
        self.t = now
        self.z_cmd += max(-pas, min(pas, h - self.z_cmd))
        if h == 0.0 and self.z_cmd < 0.05 and self.etat()['z'] < 0.08:
            self.cf.send_stop_setpoint()
            self.en_vol = False
            return
        # The Crazyflie hover decoder negates yaw rate; positive is CCW here.
        # To be checked on the drone before vision drives it.
        self.cf.send_hover_setpoint(avance, 0.0, -lacet, self.z_cmd)

    def atterrir(self):
        pass                     # the mission sends h = 0 every tick

    def couper(self):
        self.cf.send_stop_setpoint()
        self.en_vol, self.coupe = False, True

    def etat(self):
        s = self.lw.read_sensors()
        return {'x': s.x, 'y': s.y, 'z': s.height, 'cap': 0.0,
                'en_vol': self.en_vol, 'vbat': s.battery or 9.9}

    def fermer(self):
        try:
            self.cf.send_stop_setpoint()
        finally:
            self.lw.disconnect()


def en_direct(a):
    """Mission ticks at 20 Hz on vision.py's observations.

    With the simulated drone this measures what the simulation assumed:
    the age of the observation when the command leaves, i.e. the latency.
    """
    r = Reglages()
    rec = Recepteur(a.port)
    if a.drone == 'reel':
        print('/!\\ DRONE REEL : les moteurs vont tourner. Zone degagee.')
        print('x ou Echap coupe, toute autre touche fait atterrir, Ctrl+C coupe.')
        for i in (5, 4, 3, 2, 1):
            print(f'  demarrage dans {i}')
            time.sleep(1)
        d = DroneReel()
    else:
        d = FauxDrone(random.Random(0))
    nom = f"{time.strftime('%Y-%m-%d_%H%M%S')}_{a.drone}"
    dossier = os.path.join(RACINE, 'data', 'mission', nom)
    os.makedirs(dossier, exist_ok=True)
    journal = open(os.path.join(dossier, 'mission.csv'), 'w', newline='', encoding='utf-8')
    ecr = csv.writer(journal)
    ecr.writerow(['t_s', 'etat', 'decision', 'avance', 'lacet', 'age_obs_ms',
                  'x', 'y', 'z', 'vbat', 'motif'])
    print(f'en attente de vision.py sur le port {a.port}... journal : {dossier}')
    while rec.obs is None:
        time.sleep(0.05)
    print('observations recues, mission lancee')

    m = Mission(d, r)
    t0, ages, affiche = time.time(), [], None
    try:
        while time.time() - t0 < a.duree:
            debut = time.time()
            k = safety.lire_touche()
            if k is not None and k not in safety.TOUCHES_COUPURE:
                m.poser('touche')
            etat = m.pas(debut, rec.obs, abort=k in safety.TOUCHES_COUPURE)
            if isinstance(d, FauxDrone):
                d.avancer(safety.PAS_SETPOINT)
            e, obs = d.etat(), rec.obs
            age = (debut - obs['t']) * 1000 if obs else float('nan')
            ages.append(age)
            ecr.writerow([round(debut - t0, 3), etat, m.decision[0], m.decision[1],
                          m.decision[2], round(age, 1), round(e['x'], 3), round(e['y'], 3),
                          round(e['z'], 3), round(e['vbat'], 2), m.motif or ''])
            if (etat, m.decision[0]) != affiche:
                motif = f'  motif={m.motif}' if m.motif else ''
                print(f'{debut - t0:6.1f} s  {etat:12s} {m.decision[0]:8s}'
                      f' avance {m.decision[1]:+.2f} lacet {m.decision[2]:+.0f}'
                      f'  obs {age:.0f} ms{motif}')
                affiche = (etat, m.decision[0])
            if etat in ('FINI', 'COUPURE'):
                break
            time.sleep(max(0.0, safety.PAS_SETPOINT - (time.time() - debut)))
    except KeyboardInterrupt:
        d.couper()
        print('\nCtrl+C : coupure')
    finally:
        journal.close()
        rec.fermer()
        if isinstance(d, DroneReel):
            d.fermer()
    ok = sorted(x for x in ages if x == x)
    if ok:
        print(f'{rec.recues} observations, age a l envoi de la consigne : median'
              f' {ok[len(ok) // 2]:.0f} ms, p95 {ok[int(len(ok) * 0.95) - 1]:.0f} ms'
              f' (la simulation suppose {r.latence * 1000:.0f} ms)')
    return 0


def main():
    p = argparse.ArgumentParser(description='Mission sur drone simule')
    p.add_argument('scenarios', nargs='*', help=f"defaut : tous ({', '.join(SCENARIOS)})")
    p.add_argument('--graines', type=int, default=20, help='tirages de derive par scenario')
    p.add_argument('--derive', type=float, default=0.02,
                   help='m/s, derive max du flux optique, non mesuree (P0)')
    p.add_argument('--png', metavar='DOSSIER', nargs='?', const=os.path.join(RACINE, 'data', 'simu'),
                   help='vue de dessus de la premiere graine')
    p.add_argument('--direct', action='store_true',
                   help='mission en direct sur les observations de vision.py')
    p.add_argument('--drone', choices=('faux', 'reel'), default='faux',
                   help='avec --direct : faux drone (defaut) ou drone reel [MOTEURS]')
    p.add_argument('--port', type=int, default=PORT_VISION)
    p.add_argument('--duree', type=float, default=60.0, help='s, avec --direct')
    a = p.parse_args()
    if a.direct:
        safety.verifier_duree(a.duree, 600.0 if a.drone == 'faux' else safety.VOL_MAX_S, 'duree')
        return en_direct(a)

    r = Reglages()
    print(f'vitesse max autorisee : {vitesse_max(r):.2f} m/s'
          f' (seuil {r.seuil} m, latence {r.latence} s, freinage {r.freinage} m/s2)\n')
    echecs = 0
    for nom in a.scenarios or SCENARIOS:
        if nom not in SCENARIOS:
            print(f'[ERREUR] scenario inconnu : {nom}')
            return 2
        bilans = []
        for g in range(1, a.graines + 1):
            res, trace = simuler(nom, graine=g, derive=a.derive)
            bilans.append((verifier(nom, res), res))
            if g == 1 and a.png:
                os.makedirs(a.png, exist_ok=True)
                vue_dessus(nom, trace, os.path.join(a.png, f'{nom}.png'))
        n_ok = sum(b for b, _ in bilans)
        res = next((r_ for b, r_ in bilans if not b), bilans[0][1])
        info = nom in INFORMATIFS
        echecs += n_ok < len(bilans) and not info
        verdict = 'INFO' if info else ('PASS' if n_ok == len(bilans) else 'FAIL')
        print(f"{verdict}  {nom:15s} {n_ok}/{len(bilans)}"
              f"  {res['etat']:12s} {res['t_fin']:5.1f} s  motif={res['motif']}"
              f"  collision={res['collision']}  plus proche={res['proche_min']} m"
              f"  distance cible={res['distance_finale']} m")
    return 1 if echecs else 0


if __name__ == '__main__':
    sys.exit(main())
