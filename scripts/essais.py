"""What cmd_radio actually sends, against a fake drone and a fake radio.

Run it before flying after any change to the control path:

    uv run scripts/essais.py

Two bugs reached a real flight for want of this: pitch sent inverted in height
mode, and a throttle at the bottom answered by four motors at hover thrust.
Both show up here in a second, with nothing in the air.
"""
import argparse
import os
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lw                                                      # noqa: E402

envois = []


class Commander:
    def send_setpoint(self, r, p, y, t):
        envois.append(('setpoint', r, p, y, t))

    def send_zdistance_setpoint(self, r, p, y, z):
        envois.append(('zdistance', r, p, y, z))


class Param:
    def set_value(self, nom, valeur): pass
    def get_value(self, nom): return '1'


class CF:
    def __init__(self):
        self.commander, self.param = Commander(), Param()

    def close_link(self): pass


class Bloc:
    def __init__(self, nom): self.name = nom


class Enr:
    """Standing on two books the rangefinder already reads 150 mm, which is
    why liftoff cannot be a bare height threshold."""
    dossier = 'essai'
    ouverts = [Bloc(n) for n in ('etat', 'moteurs', 'flux')]
    derniere = {n: [0] for n in ('etat', 'moteurs', 'flux')}
    derive, assiette, poussee, vu_flux = (0.0, 0.0), (0.0, 0.0), 0, 1e18
    lectures = 0

    def __init__(self, *a, **k): pass
    def demarrer(self): pass
    def arreter(self): pass
    def ecrire(self, meta): return 'essai'

    def valeur(self, bloc, cle):
        if cle == 'range.zrange':
            Enr.lectures += 1
            return 150.0 if Enr.lectures < 60 else 400.0
        return 4.0 if cle == 'pm.vbat' else 0.0


class Manette:
    """Throttle down, then up with the pitch stick full forward, then down."""
    PLAN = [(0.0, 0.0)] * 3 + [(0.6, 1.0)] * 60

    def __init__(self): self.i = 0
    def get_init(self): return True
    def get_numaxes(self): return 4

    def get_axis(self, k):
        gaz, tangage = self.PLAN[min(self.i, len(self.PLAN) - 1)]
        self.i += (k == 3)
        return {0: 0.0, 1: tangage, 2: gaz * 2 - 1, 3: 0.0}[k]


def essai_radio_hauteur(muet=False):
    pygame = types.SimpleNamespace(
        event=types.SimpleNamespace(pump=lambda: None),
        joystick=types.SimpleNamespace(get_count=lambda: 1), error=Exception)
    lw.ouvrir_radio = lambda: (pygame, Manette())
    lw.connecter = lambda **k: CF()
    lw.Enregistreur = Enr
    lw.descendre = lambda *a: True
    import analyse
    analyse.resumer = lambda d: None
    lw.cmd_radio(argparse.Namespace(
        calibrer=False, nom='pocket', hauteur=0.40, poussee=45000, duree=1.6,
        mode='hauteur', note='essai sans drone', trim_roll=2.0,
        trim_pitch=-1.0))

    zd = [e for e in envois if e[0] == 'zdistance']
    sp = [e for e in envois if e[0] == 'setpoint']
    # The landing is everything after the held height stopped rising.
    haut = max(range(len(zd)), key=lambda i: zd[i][4]) if zd else 0
    vol, pose = zd[:haut + 1], zd[haut:]
    sol, plafond = 0.15, 0.15 + 0.40          # the fake stands on two books
    verdicts = [
        ('gaz en bas : rien que des zeros',
         bool(sp) and all(e[1:] == (0, 0, 0, 0) for e in sp)),
        ('gaz en bas avant le decollage : aucun moteur',
         all(e[0] == 'setpoint' for e in envois[:3])),
        ('gaz en haut : une consigne de hauteur part', len(vol) > 2),
        ('hauteur tenue comptee au-dessus du sol ou il est pose',
         all(sol + 0.08 - 1e-6 <= e[4] <= plafond + 1e-6 for e in vol)),
        ('manche au-dessus du centre : la hauteur monte',
         len(vol) > 2 and vol[-1][4] > vol[0][4]),
        ('la montee est progressive, pas un saut',
         all(abs(vol[i + 1][4] - vol[i][4]) <= 0.10 * 0.05 + 1e-9
             for i in range(len(vol) - 1))),
        # send_zdistance_setpoint packs pitch as is and send_setpoint packs
        # -pitch, so north on the wire is a negative pitch in both.
        ('manche avant = tangage negatif sur le fil, donc le nord',
         bool(vol) and all(e[2] < 0 for e in vol)),
        # Trim roll +2 east and pitch -1 south, against a drift measured west
        # to north-west on every flight.
        ('trim roulis vers l est present sur le fil',
         bool(zd) and all(e[1] > 2.0 - 1e-6 for e in zd)),
        ('trim tangage vers le sud sur toute la descente',
         bool(pose) and all(abs(e[2] - 1.0) < 1e-6 for e in pose[1:])),
        ('la descente est progressive',
         max((abs(pose[i + 1][4] - pose[i][4])
              for i in range(len(pose) - 1)), default=0)
         <= 0.12 * 0.05 + 1e-9),
        ('la descente va jusqu au sol',
         bool(pose) and abs(pose[-1][4] - sol) < 1e-6),
        ('la descente finit par des zeros',
         envois[-1] == ('setpoint', 0, 0, 0, 0)),
    ]
    if muet:
        return True
    for libelle, ok in verdicts:
        print(f"  {'PASS' if ok else 'FAIL'}  {libelle}")
    return all(ok for _, ok in verdicts)


def essai_descente_batterie():
    """A pack that collapses during the descent must cut it short."""
    envois.clear()
    Enr.lectures = 0
    plat = []

    def vbat(self, bloc, cle):
        if cle == 'range.zrange':
            Enr.lectures += 1
            return 150.0 if Enr.lectures < 60 else 400.0
        if cle == 'pm.vbat':
            plat.append(1)
            return 4.0 if len(plat) < 40 else 3.0
        return 0.0

    Enr.valeur = vbat
    essai_radio_hauteur(muet=True)
    zd = [e for e in envois if e[0] == 'zdistance']
    haut = max(range(len(zd)), key=lambda i: zd[i][4]) if zd else 0
    pose = zd[haut:]
    ok = bool(pose) and pose[-1][4] > 0.15 + 1e-6      # never reached the floor
    print(f"  {'PASS' if ok else 'FAIL'}  batterie effondree : la descente"
          ' est coupee avant le sol')
    return ok


if __name__ == '__main__':
    print('radio --mode hauteur, sans drone :')
    bon = essai_radio_hauteur()
    print('\nbatterie qui lache pendant la descente :')
    bon = essai_descente_batterie() and bon
    sys.exit(0 if bon else 1)
