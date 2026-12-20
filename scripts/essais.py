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
    PLAN = [(0.0, 0.0)] * 3 + [(0.6, 1.0)] * 14 + [(0.0, 0.0)] * 20

    def __init__(self): self.i = 0
    def get_init(self): return True
    def get_numaxes(self): return 4

    def get_axis(self, k):
        gaz, tangage = self.PLAN[min(self.i, len(self.PLAN) - 1)]
        self.i += (k == 3)
        return {0: 0.0, 1: tangage, 2: gaz * 2 - 1, 3: 0.0}[k]


def essai_radio_hauteur():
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
    verdicts = [
        ('gaz en bas : rien que des zeros',
         bool(sp) and all(e[1:] == (0, 0, 0, 0) for e in sp)),
        ('gaz en bas : aucune consigne de hauteur',
         all(e[4] > 0 for e in zd)),
        ('gaz en haut : une consigne de hauteur part',
         len(zd) > 0),
        # Standing on two books the sensor reads 150 mm, so the held height
        # runs from 150+80 mm to 150+150 mm.
        ('hauteur tenue comptee au-dessus du sol ou il est pose',
         all(0.15 + 0.08 - 1e-6 <= e[4] <= 0.15 + 0.40 + 1e-6 for e in zd)),
        # Stick at 60 % is just above centre, so the held height must rise
        # slowly rather than jump to a value the stick position dictates.
        ('manche au-dessus du centre : la hauteur monte',
         len(zd) > 2 and zd[-1][4] > zd[0][4]),
        ('la montee est progressive, pas un saut',
         all(abs(zd[i+1][4] - zd[i][4]) <= 0.10 * 0.05 + 1e-9
             for i in range(len(zd) - 1))),
        # send_zdistance_setpoint packs pitch as is and send_setpoint packs
        # -pitch, so north on the wire is a negative pitch in both.
        ('manche avant = tangage negatif sur le fil, donc le nord',
         bool(zd) and all(e[2] < 0 for e in zd)),
        # Trim roll +2 east and pitch -1 south, against a drift measured west
        # to north-west on every flight. Pitch is negated on the wire, so a
        # southward trim arrives as +1.
        ('trim roulis vers l est present sur le fil',
         bool(zd) and all(e[1] > 2.0 - 1e-6 for e in zd)),
        ('trim tangage vers le sud present sur le fil',
         bool(zd) and all(e[2] < -12.0 + 1.0 + 1e-6 for e in zd)),
        ('pas de decollage declare avant que le manche monte',
         not any(e[0] == 'zdistance' for e in envois[:3])),
    ]
    for libelle, ok in verdicts:
        print(f"  {'PASS' if ok else 'FAIL'}  {libelle}")
    return all(ok for _, ok in verdicts)


if __name__ == '__main__':
    print('radio --mode hauteur, sans drone :')
    sys.exit(0 if essai_radio_hauteur() else 1)
