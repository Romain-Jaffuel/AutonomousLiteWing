#!/usr/bin/env python3
"""LiteWing command line.

    lw.py dump [--sortie DOSSIER]   firmware parameters and log variables
    lw.py check                     pre-flight checks, no motors
    lw.py ramp ...                  thrust ramp with on-board logging
    lw.py voir [RUN]                summary of a run, reads files only

Only one process may talk to the drone: the UDP driver binds a fixed local
port and the address is hard-coded in the fork. `voir` never connects.
"""
import argparse
import collections
import json
import logging
import math
import os
import socket
import sys
import threading
import time
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import safety

logging.basicConfig(level=logging.ERROR)


def _taire_socket_ferme(infos):
    """The fork closes the socket under its own receive thread, which then
    raises WinError 10038. It is harmless - the link is being torn down on
    purpose - but the traceback prints from another thread, interleaved into
    the results, and has made working output look like a crash. Only this
    error, only from that thread: anything else still surfaces."""
    if not (isinstance(infos.exc_value, OSError)
            and getattr(infos.exc_value, 'winerror', None) == 10038):
        threading.__excepthook__(infos)


threading.excepthook = _taire_socket_ferme

RACINE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOSSIER_DATA = os.path.join(RACINE, 'data')
DOSSIER_RUNS = os.path.join(DOSSIER_DATA, 'runs')
# How vol knows a check passed, without running one itself seconds before
# takeoff. A file, so the two commands stay independent processes.
JETON_CHECK = os.path.join(DOSSIER_DATA, 'dernier-check')


def _noter_check_reussi():
    os.makedirs(DOSSIER_DATA, exist_ok=True)
    with open(JETON_CHECK, 'w', encoding='utf-8') as f:
        print(f'{time.time():.0f}', file=f)
        print(f'{datetime.now():%Y-%m-%d %H:%M:%S}', file=f)


def _age_dernier_check():
    """Seconds since the last passing check, or None if there is none."""
    try:
        with open(JETON_CHECK, encoding='utf-8') as f:
            return max(0.0, time.time() - float(f.readline().strip()))
    except Exception:
        return None


def connecter(attente_toc=4.0, essais=4):
    """Open the link and wait for the TOCs, retrying on its own.

    The first attempt fails often on this fork, and telling the operator to
    relaunch turned every command into two. The parameter table is also
    checked here: when it has not arrived, the first param write blocks for a
    minute inside cflib instead of failing.

    cflib is imported lazily so that `voir` works without it.
    """
    import cflib.crtp
    from cflib.crazyflie import Crazyflie

    cflib.crtp.init_drivers()
    dernier = ''
    for essai in range(1, essais + 1):
        pret = threading.Event()
        echec = []
        cf = Crazyflie(rw_cache=os.path.join(RACINE, 'cache'))
        cf.connected.add_callback(lambda uri: pret.set())
        cf.connection_failed.add_callback(lambda uri, msg: echec.append(msg))
        try:
            cf.open_link(safety.URI)
        except Exception as e:
            echec.append(str(e))
        if pret.wait(safety.TIMEOUT_CONNEXION):
            time.sleep(attente_toc)
            if cf.param.is_updated:
                if essai > 1:
                    print(f'Connecte au {essai}e essai.')
                return cf
            dernier = 'table des parametres incomplete'
        else:
            dernier = echec[0] if echec else 'pas de reponse'
        try:
            cf.close_link()
        except Exception:
            pass
        if essai < essais:
            print(f'  essai {essai} : {dernier}, nouvel essai...', flush=True)
            time.sleep(1.5)
    raise RuntimeError(f'{essais} tentatives echouees ({dernier}).'
                       ' Verifie que le drone est allume et que le PC est sur'
                       ' son Wi-Fi.')


# --- dump -------------------------------------------------------------------
def ecrire_params(cf, chemin):
    """Parameter names with their current values. Values matter: a firmware
    flash changes them, and the diff against this file is the only record."""
    toc = cf.param.toc.toc
    lignes = []
    for groupe in sorted(toc):
        for nom in sorted(toc[groupe]):
            cle = f'{groupe}.{nom}'
            try:
                lignes.append(f'{cle} = {cf.param.get_value(cle)}')
            except Exception as e:
                lignes.append(f'{cle} = <illisible: {type(e).__name__}>')
    with open(chemin, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lignes) + '\n')
    return len(lignes), len(toc)


def ecrire_log_vars(cf, chemin):
    """Log variable names. They are streams, not state, so no values."""
    toc = cf.log.toc.toc
    lignes = [f'{g}.{n}' for g in sorted(toc) for n in sorted(toc[g])]
    with open(chemin, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lignes) + '\n')
    return len(lignes), len(toc)


def cmd_dump(a):
    sortie = a.sortie or os.path.join(DOSSIER_DATA, 'baseline')
    os.makedirs(sortie, exist_ok=True)
    print(f'Connexion a {safety.URI} ...')
    cf = connecter()
    try:
        print('[OK] connecte, lecture des TOC')
        p = os.path.join(sortie, 'params.txt')
        n_p, g_p = ecrire_params(cf, p)
        print(f'  {n_p} parametres ({g_p} groupes)      -> {p}')
        l = os.path.join(sortie, 'log_vars.txt')
        n_l, g_l = ecrire_log_vars(cf, l)
        print(f'  {n_l} variables de log ({g_l} groupes) -> {l}')
        with open(os.path.join(sortie, 'meta.txt'), 'w',
                  encoding='utf-8', newline='\n') as f:
            f.write(f'date       : {datetime.now().isoformat(timespec="seconds")}\n')
            f.write(f'uri        : {safety.URI}\n')
            f.write(f'parametres : {n_p} dans {g_p} groupes\n')
            f.write(f'log        : {n_l} dans {g_l} groupes\n')
    finally:
        try:
            cf.close_link()
        except Exception:
            pass
    print('Termine. Apres le flash : lw.py dump --sortie data/apres-flash, puis diff.')
    return 0


# --- ramp -------------------------------------------------------------------
class Arret(Exception):
    """Operator asked for an immediate cut."""


# Log blocks. A CRTP block holds about 26 bytes, hence the split. Motors are
# sampled fastest because they carry the balance information; state and flow
# move slowly enough at half the rate.
BLOCS = {
    'moteurs': (50, ['motor.m1', 'motor.m2', 'motor.m3', 'motor.m4',
                     'stabilizer.thrust']),
    # zrange is what the rangefinder measures, stateEstimate.z what the filter
    # believes: the firmware scales flow by the estimated height, so a lagging
    # z underestimates every lateral motion by that ratio. yaw and
    # batteryLevel are for the HUD, so vol can feed the same JSON as
    # telemetrie without a second set of blocks. 25 of the 26 bytes a CRTP
    # packet holds.
    'etat': (100, ['pm.vbat', 'stabilizer.roll', 'stabilizer.pitch',
                   'range.zrange', 'stateEstimate.z', 'stabilizer.yaw',
                   'pm.batteryLevel']),
    # 20 ms, not 100: the driver overwrites motion.deltaX/Y every 5 ms, so a
    # slower log samples a fraction of the stream and summing it undercounts
    # the travel by that factor. vx and vy are what the filter believes, which
    # is what a flow figure has to be read against. motion.std is the weight
    # the filter gives the flow: inflated, the measurement is present and
    # ignored, which looks exactly like a dead sensor from outside. The block
    # has to stay under the 26 bytes a CRTP packet carries.
    'flux': (20, ['motion.deltaX', 'motion.deltaY', 'motion.squal',
                  'motion.std', 'stateEstimate.x', 'stateEstimate.y',
                  'stateEstimate.vx', 'stateEstimate.vy']),
}


class Enregistreur:
    """Opens the log blocks and writes one run folder, row by row.

    Shared by ramp, vol and t1 so they produce identical CSVs and analyse.py
    needs no special case. `commande` is a callable because they mean
    different things by it: a thrust for ramp, a target height in mm for vol.
    `blocs` lets a diagnostic run log at its own period without touching the
    flight blocks.

    Rows reach the disk as they arrive. Everything used to be held in memory
    until the end, so an abnormal exit lost the whole run.
    """

    def __init__(self, cf, commande, mode, blocs=None, emetteur=None):
        self.cf, self.commande, self.mode = cf, commande, mode
        self.blocs = BLOCS if blocs is None else blocs
        # Optional relay to vision.py. The flight blocks already carry what the
        # HUD needs, so a flight costs the link nothing extra to feed it.
        self.emetteur = emetteur
        self.ouverts = []
        self.origine_ms = None
        self.dossier = None
        self.fichiers = {}
        self.decks = {}
        # Last row per block, and how many arrived. The ramp reads the voltage
        # from the first; the second is how a diagnostic run shows what the
        # link actually delivered instead of leaving it to be guessed after.
        self.derniere = {}
        self.compte = {nom: 0 for nom in self.blocs}
        # Last estimated position, read by vol's supervisor. It arrives in the
        # flux block and nowhere else, and nothing else sees a hover walk away.
        self.derive = (0.0, 0.0)
        self.assiette = (0.0, 0.0)
        self.poussee = 0            # what the firmware is applying right now
        self.recu_flux = False
        self.vu_flux = 0.0          # PC clock of the last flux packet

    def _horodatage(self, ms):
        """Seconds since the first packet, on the drone's clock. The PC clock
        would misalign the blocks and fold Wi-Fi jitter into every sample."""
        if self.origine_ms is None:
            self.origine_ms = ms
        return (ms - self.origine_ms) / 1000.0

    def _recu(self, nom, variables, ms, data):
        ligne = ([self._horodatage(ms), self.commande()]
                 + [data.get(v, 0) for v in variables])
        self.derniere[nom] = ligne
        self.compte[nom] += 1
        f = self.fichiers.get(nom)
        if f is not None:
            f.write(';'.join(f'{x:.3f}' if isinstance(x, float) else str(x)
                             for x in ligne) + '\n')
            f.flush()
        if 'stateEstimate.x' in data:
            self.derive = (data['stateEstimate.x'], data['stateEstimate.y'])
            self.recu_flux = True
            self.vu_flux = time.time()
        if 'stabilizer.roll' in data:
            self.assiette = (data['stabilizer.roll'], data['stabilizer.pitch'])
        if 'stabilizer.thrust' in data:
            self.poussee = data['stabilizer.thrust']
        if self.emetteur is not None:
            self.emetteur.maj(data)

    def demarrer(self):
        from cflib.crazyflie.log import LogConfig
        # Which module sensors the firmware found, captured now because the
        # flags are written by the startup probe alone: a run folder without
        # them cannot say afterwards whether the flow sensor was even there,
        # and this module's contact comes and goes.
        for nom, cle in (('deck.bcFlow2', 'flux_detecte'),
                         ('deck.bcZRanger2', 'telemetre_detecte')):
            try:
                self.decks[cle] = int(self.cf.param.get_value(nom))
            except Exception:
                self.decks[cle] = -1
        self.dossier = os.path.join(
            DOSSIER_RUNS, datetime.now().strftime('%Y-%m-%d_%H%M%S'))
        os.makedirs(self.dossier, exist_ok=True)
        for nom, (periode, variables) in self.blocs.items():
            try:
                bloc = LogConfig(name=nom, period_in_ms=periode)
                for v in variables:
                    bloc.add_variable(v)
                bloc.data_received_cb.add_callback(
                    lambda ms, data, lc, nom=nom, variables=variables:
                    self._recu(nom, variables, ms, data))
                self.cf.log.add_config(bloc)
                f = open(os.path.join(self.dossier, f'{nom}.csv'), 'w',
                         encoding='utf-8', newline='\n')
                f.write(';'.join(['t_s', 'commande']
                                 + [v.split('.')[-1] for v in variables]) + '\n')
                f.flush()
                self.fichiers[nom] = f
                bloc.start()
                self.ouverts.append(bloc)
            except Exception as e:
                print(f'[AVERTISSEMENT] bloc {nom} indisponible : {e}')
        print(f'Enregistrement : {len(self.ouverts)}/{len(self.blocs)} blocs'
              f' -> {self.dossier}')

    def arreter(self):
        for b in self.ouverts:
            try:
                b.stop()
                b.delete()
            except Exception:
                pass
        for f in self.fichiers.values():
            try:
                f.close()
            except Exception:
                pass
        self.fichiers = {}

    def valeur(self, bloc, variable, defaut=0.0):
        """A named reading from a block's last row. Indexing those rows by
        position breaks silently the next time a block gains a variable."""
        ligne = self.derniere.get(bloc)
        variables = self.blocs.get(bloc, (0, []))[1]
        if not ligne or variable not in variables:
            return defaut
        return ligne[2 + variables.index(variable)]

    def attendu(self, duree):
        """Rows each block should have delivered over `duree` seconds."""
        return {nom: max(1, int(duree * 1000 / periode))
                for nom, (periode, _) in self.blocs.items()}

    def ecrire(self, meta):
        """The CSVs are already on disk; this only adds the run description."""
        with open(os.path.join(self.dossier, 'run.txt'), 'w',
                  encoding='utf-8', newline='\n') as f:
            f.write(f'{"mode":17} = {self.mode}\n')
            f.write(f'{"date":17} = '
                    f'{datetime.now().isoformat(timespec="seconds")}\n')
            for k, v in {**meta, **self.decks}.items():
                f.write(f'{k:17} = {v}\n')
        return self.dossier


class Rampe:
    """Linear thrust ramp over send_setpoint, with keyboard abort and logging.

    send_setpoint is used rather than the official library because here the
    thrust number is the measured quantity, so safety.PLAFOND applies to it.
    The library flies by altitude and never passes a thrust value.
    """

    def __init__(self, cf, debut, fin, montee, descente, palier,
                 trim_roll=0.0, trim_pitch=0.0, note=''):
        self.cf = cf
        self.debut, self.fin = debut, fin
        self.montee, self.descente, self.palier = montee, descente, palier
        self.trim_roll, self.trim_pitch = trim_roll, trim_pitch
        self.note = note
        # Descent always reaches 0. Stopping at --debut left the drone flying
        # whenever --debut was above hover, and the final cut dropped it.
        self.pente = max(1.0, fin / descente)

        self.regime_releve = None
        self.temps_releve = None
        self.poussee_max = debut
        self.evenement = 'rampe complete'
        self.commande = 0

        self.enr = Enregistreur(cf, lambda: self.commande, 'ramp')

    # --- control ---
    def _appliquer(self, valeur):
        v = safety.borner(valeur)
        self.commande = v
        self.poussee_max = max(self.poussee_max, v)
        self.cf.commander.send_setpoint(self.trim_roll, self.trim_pitch, 0.0, v)

    def _couper(self):
        for _ in range(5):
            try:
                self.cf.commander.send_setpoint(0.0, 0.0, 0.0, 0)
            except Exception:
                pass
            time.sleep(0.03)
        try:
            self.cf.commander.send_notify_setpoint_stop()
        except Exception:
            pass

    def _baisse_x(self, valeur):
        """Shed BAISSE_X over DUREE_BAISSE_X, then let the caller cut. A dead
        cut from a hover drops the drone."""
        cible = valeur * (1.0 - safety.BAISSE_X)
        print(f'  baisse {safety.BAISSE_X * 100:.0f} % : {int(valeur)}'
              f' -> {int(cible)} en {safety.DUREE_BAISSE_X:.1f} s, puis coupure')
        t0 = time.time()
        while True:
            e = time.time() - t0
            if e >= safety.DUREE_BAISSE_X:
                break
            self._appliquer(valeur + (cible - valeur) * (e / safety.DUREE_BAISSE_X))
            time.sleep(safety.PAS_SETPOINT)
        self._appliquer(cible)

    def _batterie_ok(self):
        """False below the floor. The caller brings the drone down; it must
        never cut, because a dead cut drops whatever is in the air. On the
        ground this stops the climb before it lifts, which is the point."""
        if 'etat' not in self.enr.derniere:
            return True
        v = self.enr.valeur('etat', 'pm.vbat')
        if v and v < safety.VBAT_PLANCHER:
            self.evenement = f'batterie {v:.2f} V sous le plancher'
            print(f'\n[STOP] batterie {v:.2f} V sous'
                  f' {safety.VBAT_PLANCHER:.2f} V')
            return False
        return True

    def _clavier(self, valeur, ecoule):
        t = safety.lire_touche()
        if t is None:
            return None
        if self.regime_releve is None:      # first press wins
            self.regime_releve = int(valeur)
            self.temps_releve = ecoule
        if t in safety.TOUCHES_COUPURE:
            self.evenement = f'x : -{safety.BAISSE_X * 100:.0f}% puis coupure'
            print(f'\n  [X] regime note {int(valeur)} a {ecoule:.1f} s')
            self._baisse_x(valeur)
            raise Arret()
        self.evenement = 'deceleration clavier'
        print(f'\n  regime note : {int(valeur)} / 65535 a {ecoule:.1f} s')
        return 'decelerer'

    def _rampe(self, depart, arrivee, duree, libelle, clavier=True):
        print(f'{libelle} : {depart} -> {arrivee} en {duree:.1f} s')
        t0, dernier = time.time(), -1.0
        while True:
            ecoule = time.time() - t0
            if ecoule >= duree:
                break
            valeur = depart + (arrivee - depart) * (ecoule / duree)
            self._appliquer(valeur)
            if clavier and not self._batterie_ok():
                return 'batterie'
            if clavier and self._clavier(valeur, ecoule) == 'decelerer':
                return None
            if ecoule - dernier >= 1.0:
                print(f'  {ecoule:5.1f} s   {int(valeur)}')
                dernier = ecoule
            reste = safety.PAS_SETPOINT - ((time.time() - t0) - ecoule)
            if reste > 0:
                time.sleep(reste)
        self._appliquer(arrivee)
        return arrivee

    # --- logging ---
    # --- sequence ---
    def executer(self):
        print('Deverrouillage (poussee nulle)')
        for _ in range(10):
            self.cf.commander.send_setpoint(0.0, 0.0, 0.0, 0)
            time.sleep(0.02)
        try:
            self.cf.platform.send_arming_request(True)
            time.sleep(0.2)
        except Exception:
            pass

        self.enr.demarrer()
        # Gate before any thrust: a pack already under the floor must not be
        # asked to lift. Needs one sample, hence the short wait.
        t0 = time.time()
        while 'etat' not in self.enr.derniere and time.time() - t0 < 2.0:
            time.sleep(0.05)
        if not self._batterie_ok():
            self.evenement = 'refus : batterie trop faible au depart'
            print('[REFUS] pack sous le plancher, pas de montee')
            return

        print(f'\n  touche = decelere vers {safety.CIBLE_DECELERATION} + note'
              f'\n  x = baisse puis coupure, Ctrl+C = coupure immediate\n')
        try:
            atteint = self._rampe(self.debut, self.fin, self.montee, 'Montee')
            if atteint == 'batterie':
                # Never a cut: descend from where we are, like a normal landing.
                self._rampe(self.commande, 0, self.descente,
                            'Descente batterie', clavier=False)
            elif atteint is None:
                depart = self.regime_releve
                duree = max(0.5, (depart - safety.CIBLE_DECELERATION) / self.pente)
                self._rampe(depart, safety.CIBLE_DECELERATION, duree,
                            'Deceleration', clavier=False)
            else:
                if self.palier > 0:
                    print(f'Palier {self.fin} pendant {self.palier:.1f} s')
                    t0 = time.time()
                    faible = False
                    while time.time() - t0 < self.palier:
                        self._appliquer(self.fin)
                        if not self._batterie_ok():
                            faible = True
                            break
                        if self._clavier(self.fin,
                                         self.montee + time.time() - t0) == 'decelerer':
                            break
                        time.sleep(safety.PAS_SETPOINT)
                self._rampe(self.fin, 0, self.descente,
                            'Descente batterie' if self.palier and faible
                            else 'Descente', clavier=False)
            print('Coupure moteurs.')
        finally:
            self._couper()
            self.enr.arreter()

    def ecrire_run(self):
        return self.enr.ecrire({
            'debut': self.debut, 'fin': self.fin, 'montee_s': self.montee,
            'palier_s': self.palier, 'descente_s': self.descente,
            'trim_roll': self.trim_roll, 'trim_pitch': self.trim_pitch,
            'poussee_max': self.poussee_max,
            'regime_releve': self.regime_releve,
            'temps_releve': self.temps_releve,
            'evenement': self.evenement, 'note': self.note})


def cmd_ramp(a):
    safety.verifier_poussee(a.debut, a.fin)
    safety.verifier_trim(a.trim_roll, a.trim_pitch)
    safety.verifier_duree(a.montee, 60, 'montee')
    safety.verifier_duree(a.descente, 60, 'descente')
    if a.palier:
        safety.verifier_duree(a.palier, safety.VOL_MAX_S, 'palier')
    if a.fin < a.debut:
        raise safety.Refus('--fin doit etre superieur ou egal a --debut')

    print(f'{a.debut} -> {a.fin} en {a.montee:.1f} s, palier {a.palier:.1f} s,'
          f' descente vers 0 en {a.descente:.1f} s')
    if a.trim_roll or a.trim_pitch:
        print(f'trim roll {a.trim_roll:+.2f} deg, pitch {a.trim_pitch:+.2f} deg')
    if a.fin > 25000:
        print('/!\\ au-dela de 25000 le drone peut quitter le sol :'
              ' tenu, leste ou attache')
    if not a.oui:
        for i in (5, 4, 3, 2, 1):
            print(f'  demarrage dans {i}')
            time.sleep(1)

    cf = connecter(attente_toc=3.0)
    # The ramp logs stateEstimate, which means nothing unless the estimator is
    # the one flight uses and its filter has been reset first.
    safety.appliquer_reglages(cf)
    r = Rampe(cf, a.debut, a.fin, a.montee, a.descente, a.palier,
              a.trim_roll, a.trim_pitch, a.note)
    code = 0
    try:
        r.executer()
    except Arret:
        print('[STOP] coupure clavier')
        code = 1
    except KeyboardInterrupt:
        r.evenement = 'Ctrl+C'
        print('\n[STOP] Ctrl+C')
        r._couper()
        code = 1
    finally:
        try:
            cf.close_link()
        except Exception:
            pass

    dossier = r.ecrire_run()
    print(f'\nRun -> {dossier}')
    import analyse
    analyse.resumer(dossier)
    return code


# --- diff -------------------------------------------------------------------
# What a firmware flash is most likely to silently reset. The web flasher
# documents neither its version nor whether it keeps these.
CRITIQUES = ('trim', 'flightmode.', 'stabilizer.', 'powerDist.', 'motion.',
             'range.', 'kalman')


def _lire_params(chemin):
    d = {}
    if os.path.exists(chemin):
        for l in open(chemin, encoding='utf-8'):
            if '=' in l:
                k, v = l.split('=', 1)
                d[k.strip()] = v.strip()
    return d


def _lire_noms(chemin):
    if not os.path.exists(chemin):
        return set()
    return {l.strip() for l in open(chemin, encoding='utf-8') if l.strip()}


def cmd_diff(a):
    """Compare two dump folders. Short on purpose: the point is to spot what a
    flash moved, not to read 183 lines."""
    av, ap = a.avant, a.apres
    p_av, p_ap = (_lire_params(os.path.join(d, 'params.txt')) for d in (av, ap))
    if not p_av or not p_ap:
        print(f'[ERREUR] params.txt manquant dans {av if not p_av else ap}')
        return 1

    ajoutes = sorted(set(p_ap) - set(p_av))
    retires = sorted(set(p_av) - set(p_ap))
    changes = sorted(k for k in set(p_av) & set(p_ap) if p_av[k] != p_ap[k])
    l_av, l_ap = (_lire_noms(os.path.join(d, 'log_vars.txt')) for d in (av, ap))

    print(f'{os.path.basename(av)} -> {os.path.basename(ap)}')
    print(f'  parametres : {len(p_av)} -> {len(p_ap)}'
          f'  (+{len(ajoutes)} -{len(retires)} ~{len(changes)})')
    print(f'  log        : {len(l_av)} -> {len(l_ap)}'
          f'  (+{len(l_ap - l_av)} -{len(l_av - l_ap)})')

    for nom, s in (('ajoute', ajoutes), ('retire', retires)):
        if s:
            print(f'  param {nom} : {", ".join(s[:6])}'
                  + (f' ... (+{len(s) - 6})' if len(s) > 6 else ''))

    critiques = [k for k in changes if any(c in k for c in CRITIQUES)]
    autres = [k for k in changes if k not in critiques]
    for k in critiques:
        print(f'  ! {k} : {p_av[k]} -> {p_ap[k]}')
    for k in autres[:5]:
        print(f'    {k} : {p_av[k]} -> {p_ap[k]}')
    if len(autres) > 5:
        print(f'    ... et {len(autres) - 5} autres')
    for nom, s in (('ajoute', set(l_ap) - set(l_av)), ('retire', set(l_av) - set(l_ap))):
        if s:
            print(f'  log {nom} : {", ".join(sorted(s)[:6])}'
                  + (' ...' if len(s) > 6 else ''))
    if not changes and l_av == l_ap:
        print('  identique')
    print(f'  URI inchangee : {safety.URI} (codee en dur dans le driver,'
          ' pas un parametre)')
    return 0


# --- check ------------------------------------------------------------------
CHECK_REPOS_S = 1.5        # still phase, before the operator is asked to move
# Two blocks: a CRTP block holds about 26 bytes, and these would not fit in one.
CHECK_BLOCS = {
    # shutter says whether the flow sensor can see: it is how wide it had to
    # open, and 8191 is the ceiling. maxRaw and minRaw are the image's own
    # statistics, and all of them at a frozen zero is what a hung PMW3901
    # looks like, with shutter stuck at 900 and the motion register on 0x2B,
    # which would otherwise read as good light.
    'capteurs': ['pm.vbat', 'range.zrange', 'motion.deltaX', 'motion.deltaY',
                 'motion.squal', 'motion.shutter', 'motion.maxRaw',
                 'motion.minRaw'],
    'estime': ['stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'],
}


def _collecte(cf, duree, sacs):
    """Wait while the log blocks fill, keeping the uplink alive.

    The firmware stops sending log data when nothing comes up the link for
    about half a second: 9 packets out of 100 arrive with a silent uplink, 99
    out of 100 with setpoints at 20 Hz. Without this every check read a
    handful of samples and called it a pass. Thrust is 0, so nothing turns.
    """
    fin = time.time() + duree
    while time.time() < fin:
        try:
            cf.commander.send_setpoint(0, 0, 0, 0)
        except Exception:
            pass
        time.sleep(safety.PAS_SETPOINT)
    return {nom: list(v) for nom, v in sacs.items()}


def leds_module(cf):
    """Light the module's four WS2812 red, green, blue, then off.

    They hang on the drone's VBUS rail and are driven from IO20, on the same
    connector rows as the ToF's I2C lines: if they answer, power and that
    part of the connector are sound, and a silent ToF is the sensor itself
    or its two I2C lines.
    """
    from litewing.leds import LEDController
    leds = LEDController()
    leds.attach(cf)
    print('>>> Regarde les 4 LED du module : rouge, vert, bleu, puis eteintes.')
    for nom, c in (('rouge', (255, 0, 0)), ('vert', (0, 255, 0)), ('bleu', (0, 0, 255))):
        ok = leds.set_color(*c)
        print(f'    {nom:5s} {"envoye" if ok else "ENVOI REFUSE"}')
        time.sleep(1.0)
    leds.set_color(0, 0, 0)


def cmd_check(a):
    """Pre-flight checks, no motors. Exit 0 if everything passes.

    Criteria are reaction-based, not magnitude thresholds: the brief asks for
    thresholds to be calibrated on the first real logs rather than guessed.
    """
    from cflib.crazyflie.log import LogConfig

    sacs = {nom: [] for nom in CHECK_BLOCS}
    blocs, manquants = [], []
    cf = connecter(attente_toc=3.0)
    # The estimate is only worth checking with the estimator flight uses.
    safety.appliquer_reglages(cf)
    # Written once at boot, when the firmware reads the sensor's id over SPI.
    # At 0 the flow task never started, so every motion.* variable reads a
    # flat zero and no power cycle will change it: that is the connector or
    # the chip, not a hang.
    try:
        detecte = cf.param.get_value('deck.bcFlow2') not in (0, '0', None)
    except Exception:
        detecte = True
    try:
        for nom, variables in CHECK_BLOCS.items():
            try:
                b = LogConfig(name=nom, period_in_ms=50)
                for v in variables:
                    b.add_variable(v)
                b.data_received_cb.add_callback(
                    lambda ms, data, lc, nom=nom, variables=variables:
                    sacs[nom].append({v: data.get(v, 0) for v in variables}))
                cf.log.add_config(b)
                b.start()
                blocs.append(b)
            except Exception as e:
                manquants.append(f'{nom} ({type(e).__name__})')

        repos = _collecte(cf, CHECK_REPOS_S, sacs)
        # The height matters as much as the movement: squal measured 73-94 at
        # 19 cm over the same cardboard and 21 at 58-129 cm, and the estimate
        # only holds close in. Asking for movement without a height produced
        # checks that failed on estime for the wrong reason.
        # Amplitude, not just movement: a run held nearly still failed on flux
        # and estime with squal at 90, a sensor seeing the surface perfectly.
        print(f'>>> Tiens le drone a 20-30 cm au-dessus du carton et'
              f' fais-le glisser a plat, large, de gauche a droite pendant'
              f' {a.duree:.0f} s - au moins une longueur de bras aller-retour.'
              ' Garde la meme hauteur : monter et descendre ne produit pas de'
              ' flux, et plus haut le capteur perd la texture.')
        _collecte(cf, a.duree, sacs)
        if getattr(a, 'leds', False):
            leds_module(cf)
    finally:
        for b in blocs:
            try:
                b.stop()
                b.delete()
            except Exception:
                pass
        try:
            cf.close_link()
        except Exception:
            pass

    cap, est = sacs['capteurs'], sacs['estime']
    if not cap:
        print('FAIL  lien     : aucune donnee de log recue')
        return 1
    # everything after the rest phase is the hand-movement window
    bouge = cap[len(repos['capteurs']):]
    attendu = int((1.5 + a.duree) / 0.05 * 0.8)
    r = [(('PASS' if len(cap) >= attendu else 'FAIL'), 'lien',
          f'{len(cap)} echantillons'
          + ('' if len(cap) >= attendu else f', moins que les {attendu}'
             ' attendus : le lien est tombe pendant la mesure'))]
    if manquants:
        r.append(('FAIL', 'blocs', 'non demarres : ' + ', '.join(manquants)))

    v = [e['pm.vbat'] for e in cap if e['pm.vbat'] > 0]
    if not v:
        r.append(('FAIL', 'batterie', 'pas de lecture'))
    else:
        etat = ('PASS' if min(v) >= safety.VBAT_COMPARABLE else
                'FAIL' if min(v) < safety.VBAT_REPOS_MINI else 'WARN')
        # Motors are stopped here, so this is a resting voltage and the resting
        # threshold is the one that applies.
        r.append((etat, 'batterie', f'{min(v):.2f} V au repos (comparable >= '
                  f'{safety.VBAT_COMPARABLE}, minimum'
                  f' {safety.VBAT_REPOS_MINI})'))

    def _med(cle):
        s = sorted(e[cle] for e in cap)
        return s[len(s) // 2] if s else 0

    med = _med('motion.squal')
    med_sh = _med('motion.shutter')
    # squal and shutter come over SPI, zrange over I2C. All-ones on the two
    # buses at once is not two optical faults: it is the module no longer
    # answering, and the 3V3 and the ground are all the two sensors share.
    sature = med >= safety.SQUAL_SATURE or med_sh > safety.SHUTTER_PLAFOND

    # Height must not merely exist, it must move when the drone is lifted.
    h = [e['range.zrange'] for e in cap if e['range.zrange'] > 0]
    hauteur_ok = False
    if not h:
        # 0 mm is also what the chip reads below its minimum range, so a drone
        # left flat on the floor reads zero with a sound sensor.
        r.append(('FAIL', 'hauteur', 'zrange a 0 sur tout le run : soit le'
                  ' drone est reste au sol, soit le VL53L1X ne mesure plus.'
                  ' Le journal de demarrage tranche'))
    elif not safety.hauteur_valide(max(h)):
        # 65535 is the firmware storing the API's -1 in an unsigned field. On
        # its own that means the chip answers and sees nothing, so a window or
        # a surface. With the flow sensor saturated at the same moment it
        # means neither sensor is answering at all.
        r.append(('FAIL', 'hauteur', f'{max(h):.0f} mm : '
                  + ('le module ne repond plus, flux sature en meme temps :'
                     ' reprends son assise et son alimentation' if sature
                     else 'le VL53L1X repond mais ne voit aucune cible.'
                     ' Fenetre obstruee ou surface absorbante')))
    elif max(h) - min(h) <= 0:
        r.append(('FAIL', 'hauteur', f'fige a {h[0]:.0f} mm, ne suit pas le mouvement'))
    else:
        hauteur_ok = True
        r.append(('PASS', 'hauteur', f'{min(h):.0f} a {max(h):.0f} mm'))

    d = sum(abs(e['motion.deltaX']) + abs(e['motion.deltaY']) for e in bouge)
    if d >= safety.FLUX_MINI:
        r.append(('PASS', 'flux', f'{d:.0f} unites pendant le mouvement'))
    else:
        # With squal high the sensor sees the surface perfectly, so little
        # flow means the drone barely moved. Blaming the sensor there sent
        # the operator looking for a fault that was not his.
        voit = safety.SQUAL_MINI <= med < safety.SQUAL_SATURE
        r.append(('FAIL', 'flux', f'{d:.0f} unites seulement, minimum'
                  f' {safety.FLUX_MINI} : '
                  + ('le drone a trop peu bouge (squal bon), recommence en le'
                     ' faisant glisser plus large' if voit
                     else 'capteur muet ou sol sans texture')))

    # There is deliberately no frozen-sensor verdict here: a healthy PMW3901
    # held exact zeros for 2.8 s while being moved by hand, so no threshold on
    # consecutive zeros separates a frozen sensor from a working one.
    if not cap:
        r.append(('FAIL', 'squal', 'aucune lecture'))
    elif med >= safety.SQUAL_SATURE:
        r.append(('FAIL', 'squal', f'median {med:.0f} : la valeur maximale du'
                  ' type, pas une qualite d image'))
    else:
        # Informative, never a FAIL between those two ends: measured higher on
        # the floor out of the sensor's range than in the air inside it.
        etat_sq = 'PASS' if med >= safety.SQUAL_MINI else 'WARN'
        r.append((etat_sq, 'squal', f'median {med:.0f} (indicatif,'
                  f' repere {safety.SQUAL_MINI})'))

    # A hung PMW3901 answers with every image statistic at a frozen zero while
    # the ToF keeps replying, and only a power cycle brings it back. Asked of
    # squal alone this would also fire on a sensor that simply sees nothing,
    # so all three have to be flat at once.
    bloque = all(_med(k) == 0 for k in ('motion.squal', 'motion.maxRaw',
                                        'motion.minRaw'))
    if not detecte:
        r.append(('FAIL', 'capteur', 'deck.bcFlow2 = 0 : le firmware n a pas'
                  ' trouve le PMW3901 au demarrage. Connectique ou puce, un'
                  ' redemarrage n y changera rien'))
    elif bloque:
        r.append(('FAIL', 'capteur', 'statistiques d image toutes a zero :'
                  ' PMW3901 bloque, coupe et rallume le drone'))
    elif sature:
        r.append(('FAIL', 'capteur', 'statistiques d image a la valeur'
                  ' maximale du type : le bus ne transporte rien, le module ne'
                  ' repond pas'))
    else:
        r.append(('PASS', 'capteur', 'le capteur repond'))

    # Reported, never a verdict. The shutter looked like a light meter - the
    # adaptive noise is fitted on it - but it reads near its ceiling in a dark
    # room and under every lamp in the house plus a phone flash on the
    # surface alike. Near the ceiling is where it sits on this sensor, so
    # a threshold here would fail every flight for nothing. It is still worth
    # printing: it is what the firmware turns into the flow's noise.
    if bloque or not med_sh:
        r.append(('WARN', 'shutter', '--  (capteur muet, rien a conclure)'))
    elif med_sh > safety.SHUTTER_PLAFOND:
        r.append(('FAIL', 'shutter', f'median {med_sh:.0f}, au-dessus du'
                  f' plafond {safety.SHUTTER_PLAFOND} du capteur'))
    else:
        r.append(('PASS', 'shutter', f'median {med_sh:.0f} (indicatif,'
                  f' plafond {safety.SHUTTER_PLAFOND} ; bruit du flux ~'
                  f'{0.0007984 * med_sh + 0.4335:.1f})'))

    # x and y only. This used to take the maximum over every key of the block,
    # z included, so what it called an amplitude was the drone's height: a
    # lifted drone always read ~0.2 m and the line passed on nothing.
    def _course(lot):
        if not lot:
            return 0.0
        return max(max(e[c] for e in lot) - min(e[c] for e in lot)
                   for c in ('stateEstimate.x', 'stateEstimate.y'))

    if not est:
        r.append(('FAIL', 'estime', '--  (stateEstimate muet)'))
    elif not hauteur_ok:
        # The firmware turns flow into a velocity by multiplying it by the
        # estimated height. With no height the position cannot mean anything,
        # and a verdict printed here would be read as though it did.
        r.append(('FAIL', 'estime', '--  (hauteur invalide : le firmware'
                  ' convertit le flux en vitesse par la hauteur)'))
    else:
        au_repos = _course(repos['estime'])
        bouge = est[len(repos['estime']):] or est
        en_mouvement = _course(bouge)
        taux = en_mouvement / max(a.duree, 0.1)
        # The rest phase is judged too, not just printed: a run wandering
        # 1.76 m while the drone was held still passed on the movement rate
        # alone.
        taux_repos = au_repos / CHECK_REPOS_S
        if taux > safety.DERIVE_MAX_MS:
            r.append(('FAIL', 'estime', f'{taux:.1f} m/s de course : la'
                      ' position diverge, elle ne suit pas le drone'))
        elif taux_repos > safety.DERIVE_MAX_MS:
            r.append(('FAIL', 'estime', f'{au_repos*100:.0f} cm pendant le'
                      f' repos ({taux_repos:.1f} m/s) : elle part toute seule'))
        elif en_mouvement < safety.REPONSE_MINI_M:
            r.append(('FAIL', 'estime', f'{en_mouvement*100:.0f} cm seulement'
                      f' pendant le mouvement : elle ne repond pas'))
        else:
            r.append(('PASS', 'estime', f'{en_mouvement*100:.0f} cm pendant le'
                      f' mouvement ({taux:.2f} m/s), {au_repos*100:.0f} cm'
                      ' pendant le repos tenu a la main'))

    for etat, nom, detail in r:
        print(f'{etat:4}  {nom:9}: {detail}')
    echecs = [x for x in r if x[0] == 'FAIL']
    print(('FAIL - ' + f'{len(echecs)} verification(s) en echec') if echecs
          else 'PASS - pret pour un vol')
    code = 1 if echecs else 0
    if code == 0:
        _noter_check_reussi()
    if a.baseline:
        # the dump must not mask a failing check: keep the worse of the two
        print('')
        code = cmd_dump(argparse.Namespace(sortie=a.baseline)) or code
    return code


# --- vol --------------------------------------------------------------------
def descendre(drone, cf, poussee):
    """Take the link back from the firmware and bring the thrust down to 0.

    In firmware mode takeoff and hover send nothing themselves: they start a
    trajectory and then wait on _flight_active, so clearing it hands the link
    over within 0.1 s with nobody fighting for it. The ramp that follows uses
    the attitude loop alone, which depends neither on the flow nor on the
    position estimate - the two things that may be wrong when a guard fires.
    """
    if drone is not None:
        drone._flight_active = False
        try:
            cf.high_level_commander.stop()
        except Exception as e:
            print(f'[AVERTISSEMENT] high level commander : {e}')
    if poussee <= 0:
        print('[AVERTISSEMENT] poussee en cours inconnue : coupure directe')
        return False
    debut = time.time()
    try:
        while True:
            reste = 1.0 - (time.time() - debut) / safety.DUREE_DESCENTE_S
            if reste <= 0:
                break
            cf.commander.send_setpoint(0, 0, 0, safety.borner(poussee * reste))
            time.sleep(safety.PAS_SETPOINT)
        for _ in range(5):
            cf.commander.send_setpoint(0, 0, 0, safety.POUSSEE_DESCENTE_MINI)
            time.sleep(safety.PAS_SETPOINT)
    except KeyboardInterrupt:
        # Ctrl+C still means cut, it just must not take the recording with it:
        # the flight where the attitude guard finally fired was lost that way.
        print('[STOP] Ctrl+C pendant la descente -> coupure')
        return False
    return True


def planer(cf, a, etat):
    """Hold height on the rangefinder, attitude from the trim, nothing else.

    send_zdistance_setpoint closes the altitude loop on the ToF and takes roll
    and pitch from us, so no flow-derived velocity reaches the attitude
    command. The drone drifts sideways, which ramp already showed is
    survivable; what it cannot do is the mixer oscillation that saturated two
    motors in 0.65 s. The firmware converts flow to velocity by
    multiplying by height, and at takeoff the ToF reads a few millimetres, so
    that conversion is degenerate exactly when the position loop needs it.
    """
    def envoyer(z):
        # Pitch negated for the same reason as in radio: this call packs it as
        # is while send_setpoint packs -pitch, so --trim-pitch pointed one way
        # here and the other way in ramp. Zero either way, which is why it
        # never showed, but a trim would have gone backwards.
        cf.commander.send_zdistance_setpoint(a.trim_roll, -a.trim_pitch, 0, z)

    # The target goes out at once. zdistance is an absolute altitude command,
    # so ramping it from 0 asks the firmware to stay on the ground: the drone
    # sat at a few millimetres for a whole second and slid about a metre,
    # unseen, the sensor being out of focus below 80 mm. The firmware's own
    # altitude controller shapes the climb.
    debut = time.time()
    while time.time() - debut < safety.DECOLLAGE_S + a.duree:
        if etat['motif']:
            return
        envoyer(a.hauteur)
        time.sleep(safety.PAS_SETPOINT)
    debut = time.time()
    while (t := time.time() - debut) < safety.DUREE_DESCENTE_S:
        if etat['motif']:
            return
        envoyer(a.hauteur * (1 - t / safety.DUREE_DESCENTE_S))
        time.sleep(safety.PAS_SETPOINT)
    for _ in range(5):
        cf.commander.send_setpoint(0, 0, 0, 0)
        time.sleep(safety.PAS_SETPOINT)


def _armer_garde(cf, enr, etat):
    """Reset the estimate at liftoff, then arm the drift guard behind it.

    On the ground the flow sensor sits below its focus range, so nothing
    corrects the filter and it integrates accelerometer bias unchecked:
    measured twice, the drone left the floor carrying several
    metres of error and close to 3 m/s of velocity that did not exist. The
    guard then fired within a second of every takeoff, on a number that was
    already false. Resetting here starts both at zero, with the sensor finally
    in range. Off the supervisor's thread, so its 50 ms period holds; safe in
    this mode only, where nothing flies on the position.

    Not a call to reinitialiser_estimateur because the two halves are needed
    apart: the origin is taken as soon as the filter is cleared, so a flight
    too short to arm the guard still yields a comparison - and short is the
    only flight that fits the room.
    """
    try:
        cf.param.set_value('kalman.resetEstimation', '1')
        time.sleep(safety.DELAI_RESET_S)
        cf.param.set_value('kalman.resetEstimation', '0')
    except Exception:
        return                      # guard stays disarmed, flight carries on
    etat['origine'] = enr.derive
    time.sleep(safety.CONVERGENCE_S)
    etat['garde_armee'] = True


def cmd_vol(a):
    """Short supervised hover through the official library.

    NOT YET FLOWN. The library is blocking: takeoff() and hover() do not
    return until they are done, so the limits it does not enforce are policed
    from this thread while the flight runs in another. A violation never drops
    the drone: every stop descends on thrust, and emergency_stop is
    kept as the backstop for when the descent itself cannot be started.

    A thrust ceiling is deliberately absent: the library flies with
    send_hover_setpoint, which carries an altitude and no thrust, so there is
    no thrust value to clamp. Height, duration and voltage are what remain.
    """
    safety.verifier_trim(a.trim_roll, a.trim_pitch)
    safety.verifier_duree(a.duree, safety.VOL_MAX_S, 'duree')
    if a.hauteur <= 0 or a.hauteur > safety.HAUTEUR_MAX_M:
        raise safety.Refus(f'hauteur {a.hauteur} hors de '
                           f']0, {safety.HAUTEUR_MAX_M}] m')

    # Deliberately does not run the check itself: that meant lifting the
    # drone by hand and setting it down seconds before it took off.
    if not a.sans_check:
        age = _age_dernier_check()
        if age is None:
            print('[STOP] aucun check reussi enregistre. Lance d abord :')
            print('    uv run scripts/lw.py check --duree 8')
            print('  (--sans-check pour passer outre)')
            return 1
        if age > safety.VALIDITE_CHECK_S:
            print(f'[STOP] dernier check reussi il y a {age/60:.0f} min,'
                  f' au-dela de {safety.VALIDITE_CHECK_S/60:.0f} min.'
                  ' Relance-le :')
            print('    uv run scripts/lw.py check --duree 8')
            return 1
        print(f'Check reussi il y a {age:.0f} s.')

    from litewing import LiteWing

    print(f'Vol {a.mode} : {a.hauteur:.2f} m pendant {a.duree:.1f} s,'
          f' trim roll {a.trim_roll:+.2f} pitch {a.trim_pitch:+.2f}')
    if a.mode == 'assiette':
        print('Pas de tenue de position : il va deriver lateralement.')
    # The drift guard reads the position estimate, and the estimate has never
    # been checked against a measured displacement. Until t1 or a filmed
    # flight settles that, it is not protection and must not be treated as it.
    print('/!\\ la garde de derive n est PAS une protection tant que la'
          ' position estimee n est pas validee.')
    print('    protection reelle : duree courte, hauteur plafonnee, x sous le'
          ' doigt, zone degagee, surface large.')
    print('/!\\ zone degagee. Toute touche fait descendre en'
          f' {safety.DUREE_DESCENTE_S:.1f} s, Ctrl+C coupe tout.')
    if not a.oui:
        for i in (5, 4, 3, 2, 1):
            print(f'  demarrage dans {i}')
            time.sleep(1)

    etat = {'motif': None, 'fini': False, 'cible_mm': 0, 'decolle': False,
            'origine': None, 'garde_armee': False}

    def voler(drone):
        try:
            etat['cible_mm'] = int(a.hauteur * 1000)
            if a.mode == 'position':
                drone.takeoff(height=a.hauteur, duration=safety.DECOLLAGE_S)
                drone.hover(a.duree)
                # Not land(): it flies to a target taken from the position
                # estimate, so a drone already travelling carries on.
                descendre(drone, cf, enr.poussee)
            else:
                planer(cf, a, etat)
        except Exception as e:
            etat['motif'] = etat['motif'] or f'erreur de vol : {e}'
        finally:
            etat['cible_mm'] = 0
            etat['fini'] = True

    code, enr = 0, None
    with LiteWing(ip=safety.IP, install_signal_handler=False) as drone:
        drone.thrust_base = safety.POUSSEE_BASE    # sent by connect()
        # Belt and braces: if a future version starts that listener anyway, it
        # would drain the console and x would never reach the supervisor.
        drone._land_key_active = False
        drone.connect()
        drone.hover_trim_roll = a.trim_roll
        drone.hover_trim_pitch = a.trim_pitch

        # The library owns the cflib link, so the log blocks hang off its
        # internal instance. Private attribute: if it is renamed upstream the
        # flight still happens, only the recording is lost.
        cf = next((getattr(drone, n) for n in
                   ('_cf_instance', '_cf', 'cf', 'crazyflie')
                   if getattr(drone, n, None) is not None), None)
        # Without them the estimator stays at 1 and ignores the flow sensor:
        # no flight then, rather than one that drifts off.
        if cf is None:
            print('[STOP] connexion interne introuvable : reglages de vol'
                  ' non envoyes, vol annule')
            return 1
        safety.appliquer_reglages(cf)
        if cf is not None and hasattr(cf, 'log'):
            # The HUD had no telemetry at all in flight: only telemetrie fed
            # it, and only one process may hold the link. The flight blocks
            # carry everything it needs, so they relay the same JSON.
            enr = Enregistreur(cf, lambda: etat['cible_mm'], 'vol',
                               emetteur=Emetteur(
                                   PORT_TELEMETRIE,
                                   sum(1000 // p for p, _ in BLOCS.values())))
            enr.demarrer()
        else:
            print('[AVERTISSEMENT] connexion interne introuvable :'
                  ' vol sans enregistrement')

        # No flight without the blocks this depends on: flux carries the
        # position estimate, etat the attitude, moteurs the thrust in use,
        # without which a stop cannot descend and falls back to cutting. A
        # guard whose data never arrives is not a guard.
        ouverts = {b.name for b in enr.ouverts} if enr is not None else set()
        absents = {'flux', 'etat', 'moteurs'} - ouverts
        if absents:
            print(f"[STOP] bloc(s) {', '.join(sorted(absents))} non ouvert(s) :"
                  ' derive ou assiette non surveillee, vol annule')
            return 1

        limite = time.time() + safety.ATTENTE_FLUX_S
        while not enr.recu_flux and time.time() < limite:
            time.sleep(0.05)
        if not enr.recu_flux:
            print(f'[STOP] aucune donnee de flux apres'
                  f' {safety.ATTENTE_FLUX_S:.0f} s : la garde de derive'
                  ' serait desarmee, vol annule')
            return 1

        # Still at rest here: this is the resting voltage, and a tired pack
        # sags 0.7 V under full thrust, so it would trip the in-flight floor
        # within a second and the flight would be wasted anyway.
        au_repos = getattr(drone.read_sensors(), 'battery', 0) or 0
        if au_repos and au_repos < safety.VBAT_REPOS_MINI:
            print(f'[STOP] batterie {au_repos:.2f} V au repos, minimum'
                  f' {safety.VBAT_REPOS_MINI} V : recharge avant de voler')
            return 1

        # The altitude loop flies on this reading, and the module once
        # answered 65535 for a whole flight while nothing here looked at it.
        # Wait for a sample rather than assume one: read too early the block
        # gives its default, 0, indistinguishable from a real reading.
        limite = time.time() + safety.ATTENTE_FLUX_S
        while 'etat' not in enr.derniere and time.time() < limite:
            time.sleep(0.05)
        if 'etat' not in enr.derniere:
            print(f'[STOP] aucune mesure d etat apres'
                  f' {safety.ATTENTE_FLUX_S:.0f} s : ni hauteur ni assiette'
                  ' surveillees, vol annule')
            return 1
        zr = enr.valeur('etat', 'range.zrange')
        if not safety.hauteur_valide(zr):
            print(f'[STOP] telemetre a {zr:.0f} mm : ce n est pas une mesure,'
                  ' la boucle d altitude volerait sans retour. Coupe et'
                  ' rallume le drone.')
            return 1
        # 0 mm is a sound sensor reading below its minimum range, so it is no
        # reason to ground the drone - but it is no reason to let it climb
        # either. The firmware holds altitude on this number and reads a 0 as
        # "still down", which is how four motors reached saturation while the
        # drone sat flat on the floor. It needs a height to close on before
        # the first setpoint, not after.
        if zr == 0:
            print('[STOP] telemetre a 0 mm : le drone est sous la distance'
                  ' minimale du capteur, la boucle d altitude n aurait rien a'
                  ' suivre. Pose-le sur une surface plate et large, quelques'
                  ' centimetres plus haut, et relance le check.')
            return 1

        plafond = min(a.hauteur + safety.MARGE_HAUTEUR_M, safety.HAUTEUR_MAX_M)
        stab = safety.DELAI_RESET_S + safety.CONVERGENCE_S
        print(f'Gardes : assiette {safety.ASSIETTE_MAX_DEG:.0f} deg, plafond'
              f' {plafond:.2f} m, batterie {safety.VBAT_PLANCHER} V, hauteur'
              ' mesuree')
        print(f'Derive {safety.DERIVE_VOL_M} m : armee {stab:.1f} s apres le'
              ' decollage, le temps que la position se reinitialise en l air.'
              + ('' if a.duree > stab else ' Vol trop court, elle ne'
                 ' s armera pas.'))

        periodes = []          # the supervisor's real rate, measured not assumed
        drone.arm()
        # No reset here any more: it is done at liftoff instead, by
        # _armer_garde. Resetting now only added seconds of ground time, and
        # the ground is where the estimate goes wrong.
        fil = threading.Thread(target=voler, args=(drone,), daemon=True)
        debut = time.time()
        fil.start()
        try:
            while not etat['fini']:
                tour = time.time()
                time.sleep(0.05)
                s = drone.read_sensors()
                periodes.append(time.time() - tour)
                v = getattr(s, 'battery', 0) or 0
                h = getattr(s, 'height', 0) or 0
                x, y = enr.derive
                roll, pitch = enr.assiette
                muet = time.time() - enr.vu_flux
                zr = enr.valeur('etat', 'range.zrange')
                en_vol = h > safety.HAUTEUR_VOL_M
                if en_vol and not etat['decolle']:
                    etat['decolle'] = True
                    threading.Thread(target=_armer_garde,
                                     args=(cf, enr, etat), daemon=True).start()
                # Still on the floor after the climb should be over means the
                # drone is sliding, and the flow sensor cannot see it do that:
                # it is out of focus below 80 mm, so no guard would catch the
                # runaway. Stop instead of waiting for a wall.
                if not safety.hauteur_valide(zr, True):
                    # First in the chain: the altitude loop flies on this, and
                    # with no reading it climbs until something stops it.
                    etat['motif'] = (f'telemetre a {zr:.0f} mm : plus de'
                                     ' mesure de hauteur')
                elif (not etat['decolle']
                        and time.time() - debut > safety.DECOLLAGE_S
                        + safety.MARGE_DECOLLAGE_S):
                    etat['motif'] = (f'toujours a {h*1000:.0f} mm apres'
                                     f' {time.time()-debut:.1f} s : il glisse')
                elif safety.assiette_excessive(roll, pitch):
                    etat['motif'] = (f'assiette {max(abs(roll), abs(pitch)):.0f}'
                                     f' deg au-dela de'
                                     f' {safety.ASSIETTE_MAX_DEG:.0f}')
                elif muet > safety.SILENCE_FLUX_S:
                    etat['motif'] = (f'flux muet depuis {muet:.1f} s :'
                                     ' garde de derive aveugle')
                elif etat['garde_armee'] and safety.derive_excessive(
                        x - etat['origine'][0], y - etat['origine'][1]):
                    dx = x - etat['origine'][0]
                    dy = y - etat['origine'][1]
                    etat['motif'] = (f'derive {max(abs(dx), abs(dy)):.2f} m'
                                     f' au-dela de {safety.DERIVE_VOL_M} m')
                elif v and v < safety.VBAT_PLANCHER:
                    etat['motif'] = f'batterie {v:.2f} V sous le plancher'
                elif h > plafond:
                    etat['motif'] = (f'hauteur {h:.2f} m au-dessus de'
                                     f' {plafond:.2f} m')
                elif time.time() - debut > a.duree + safety.MARGE_VOL_S:
                    etat['motif'] = 'duree depassee'
                else:
                    t = safety.lire_touche()
                    if t is not None:
                        etat['motif'] = ('x' if t in safety.TOUCHES_COUPURE
                                         else 'touche')
                if etat['motif']:
                    break
        except KeyboardInterrupt:
            etat['motif'] = 'Ctrl+C'
        if etat['motif']:
            # Two outcomes, no third. Ctrl+C is the panic key and cuts, by the
            # operator's choice. Everything else descends on thrust: 0 in
            # DUREE_DESCENTE_S, level, steering on nothing, so a wrong
            # estimate cannot lead it astray. The library's land() is gone
            # from the flight path entirely - it flies to a target computed
            # from the position estimate, which is the thing under suspicion.
            coupe = etat['motif'] == 'Ctrl+C'
            action = ('coupure immediate' if coupe else
                      f'atterrissage rapide en {safety.DUREE_DESCENTE_S:.1f} s')
            print(f"\n[STOP] {etat['motif']} -> {action}")
            try:
                if coupe or not descendre(drone, cf, enr.poussee):
                    drone.emergency_stop()
            except Exception as e:
                print(f'[ERREUR] descente impossible ({e}) -> coupure')
                try:
                    drone.emergency_stop()
                except Exception:
                    pass
            code = 1
        fil.join(timeout=3.0)
        if periodes:
            # read_sensors reads a cache and costs nothing, so this
            # loop holds 20 Hz; the guards react on the 100 ms log blocks, so
            # the real worst case is about 150 ms.
            tri = sorted(periodes)
            print(f'Superviseur : periode mediane {tri[len(tri)//2]*1000:.0f} ms,'
                  f' pire {tri[-1]*1000:.0f} ms, {len(periodes)} tours')
        # The one number a ground-truth comparison needs: mark where the drone
        # started, measure where it landed, and read this. No camera and no
        # grid, which is what the operator actually has.
        if etat['origine'] is not None:
            dx = enr.derive[0] - etat['origine'][0]
            dy = enr.derive[1] - etat['origine'][1]
            print(f'Estimation brute du firmware : {dx*100:+.0f} cm vers l'
                  f' USB-C, {dy*100:+.0f} cm vers la gauche')
            # Measured inverted on both axes, at rest and in flight. Printing
            # only the raw number sent the operator looking for the drone on
            # the wrong side of the mark twice.
            print(f'Donc deplacement attendu, signe inverse applique :'
                  f' {-dx*100:+.0f} cm vers l USB-C, {-dy*100:+.0f} cm vers la'
                  f' gauche  ({math.hypot(dx, dy)*100:.0f} cm en tout)')
            print('  -> mesure le vrai deplacement a la regle et compare'
                  ' a cette seconde ligne.')
            if not etat['garde_armee']:
                print(f'  (vol plus court que les'
                      f' {safety.CONVERGENCE_S:.0f} s de convergence du'
                      ' filtre : chiffre indicatif, pas un verdict)')
        elif etat['decolle']:
            print('Coupe avant la reinitialisation en vol : rien a comparer.')
        else:
            print('Le drone n a pas quitte le sol : rien a comparer.')
        if enr is not None:
            enr.arreter()

    if enr is not None:
        dossier = enr.ecrire({
            'hauteur_m': a.hauteur, 'duree_s': a.duree,
            'trim_roll': a.trim_roll, 'trim_pitch': a.trim_pitch,
            'evenement': etat['motif'] or 'vol complet', 'note': a.note})
        print(f'\nRun -> {dossier}')
        import analyse
        analyse.resumer(dossier)
    print('Termine.')
    return code


# --- t1 ---------------------------------------------------------------------
# 10 ms, against the firmware's own 5 ms flow period: the driver overwrites
# motion.deltaX/Y on every read, so a slower log samples a fraction of the
# stream and summing it undercounts the travel by that factor. Earlier figures
# were taken at 20 ms, one sample in four.
#
# motion.motion is the gate the driver applies before handing anything to the
# filter: estimatorEnqueueFlow runs only when it reads 0xB0, and nothing had
# ever measured it. shutter is what the adaptive noise is fitted on.
BLOCS_T1 = {
    'diag': (10, ['motion.deltaX', 'motion.deltaY', 'motion.motion',
                  'motion.squal', 'motion.shutter', 'range.zrange',
                  'stateEstimate.x', 'stateEstimate.y']),
}

MOTION_VALIDE = 0xB0        # flowdeck_v1v2.c: anything else is never enqueued

MANCHE_MINI = 0.05          # below this the throttle stick means motors off
MANCHE_MORT = 0.12          # stick fraction around centre that holds the height
VITESSE_Z = 0.10            # m/s of climb at full stick, in height mode

# Tolerances for the gesture test. Proposed, not measured: a 0.50 m move
# should read between 0.35 and 0.65 m, repetitions agree within 0.10 m, the
# return lands within 0.10 m of the start, and a still drone drifts under
# 0.10 m in 30 s.
T1_BANDE = (0.70, 1.30)     # fraction of the commanded distance
T1_ECART = 0.10             # m, between repetitions and on the return
T1_REPOS = 0.10             # m, allowed drift while still
T1_GESTE = 3.0              # s, the window the operator has to make the move
T1_MONTEE_S = 15.0          # s, waiting for the drone to be raised into focus


def _attendre_touche(message):
    """Poll the keyboard until a key is pressed. The uplink is held by the
    caller's thread, so nothing here touches the link."""
    print(message, flush=True)
    while safety.lire_touche() is None:
        time.sleep(0.05)


def cmd_t1(a):
    """Flow to position chain, motors off: the cheapest decisive measurement.

    Moving the drone a measured distance by hand and reading what
    stateEstimate does with it separates a real drift from a blind estimate.

    Nothing is typed once it starts. Both hands are needed to hold the drone
    steady over the surface, so asking for a keypress between gestures meant
    the drone went back on the table every time - which is where the filter
    diverges, and three runs were lost to it. A countdown and a fixed window
    are what check already does, and check is the gesture that works.

    The filter is not identical on the ground: with quadIsFlying false the
    prediction integrates the whole accelerometer instead of z alone, and the
    attitude is pulled back towards level. The flow update itself is not gated
    on that flag, so the chain under test is the real one, but this is not a
    flight.
    """
    print('Aucun moteur ne tourne. Rien a taper une fois lance.\n')
    print('  1. Pose le carton sur la table. Il ne bouge plus jusqu a la fin.')
    print(f'  2. Trace deux reperes a {a.distance*100:.0f} cm dessus.')
    print('  3. Prends le drone dans la main.\n')
    print(f'Le drone reste dans ta main au moins'
          f' {safety.HAUTEUR_VOL_M*100:.0f} cm au-dessus du carton - vise'
          ' 20 cm, soit une main a plat sous lui.')
    print('Le script affiche la hauteur mesuree avant chaque geste et ne'
          ' demarre pas tant qu elle est trop basse.')
    print('Ne le pose jamais. Le script annonce chaque geste et compte pour'
          ' toi.\n')

    cf = connecter(attente_toc=3.0)
    stop = threading.Event()

    def tenir():
        # The firmware stops sending log data after ~0.5 s of uplink silence.
        while not stop.is_set():
            try:
                cf.commander.send_setpoint(0, 0, 0, 0)
            except Exception:
                pass
            time.sleep(safety.PAS_SETPOINT)

    threading.Thread(target=tenir, daemon=True).start()
    safety.appliquer_reglages(cf)          # estimator 2 + reset + convergence
    safety.mode_direct_tty()
    stab = safety.DELAI_RESET_S + safety.CONVERGENCE_S
    enr = Enregistreur(cf, lambda: 0, 't1', blocs=BLOCS_T1)
    enr.demarrer()
    debut = time.time()
    gestes, repos = [], None
    try:
        _attendre_touche(f'\n>>> Prends le drone en main au-dessus du carton,'
                         ' puis appuie sur une touche.'
                         f'\n    Derniere frappe du test : apres ca, garde-le'
                         f' en main. Repos de {a.repos:.0f} s pour commencer.')
        x0, y0 = enr.derive
        t0 = time.time()
        extremes = [x0, x0, y0, y0]
        while time.time() - t0 < a.repos:
            x, y = enr.derive
            extremes = [min(extremes[0], x), max(extremes[1], x),
                        min(extremes[2], y), max(extremes[3], y)]
            time.sleep(0.05)
        repos = (extremes[1] - extremes[0], extremes[3] - extremes[2])
        print(f'    derive au repos : {repos[0]:.3f} m en x,'
              f' {repos[1]:.3f} m en y')

        directions = ({'usb': ['vers le port USB-C'],
                       'gauche': ['vers la gauche']}
                      .get(a.axe, ['vers le port USB-C', 'vers la gauche']))
        consignes = []
        for direction in directions:
            for _ in range(a.repetitions):
                consignes.append(f'{a.distance*100:.0f} cm {direction}')
                if a.retours:
                    consignes.append('retour au point de depart')
        def _mort():
            # A stopped log reads as a perfect measurement: enr keeps handing
            # back the last row it got, so the height stays put and dx comes
            # out at exactly 0.000. Five gestures were recorded that way
            # against a drone that had already stopped answering.
            muet = time.time() - enr.vu_flux
            if muet <= safety.SILENCE_FLUX_S:
                return False
            print(f'\n[STOP] plus aucune donnee depuis {muet:.1f} s : lien'
                  ' tombe ou drone redemarre. Ce qui suivrait ne serait que'
                  ' la derniere valeur recue.')
            return True

        for n, consigne in enumerate(consignes, 1):
            if _mort():
                break
            rep = (n - 1) // (2 if a.retours else 1) % a.repetitions + 1
            print(f'\n>>> [{n}/{len(consignes)}] {consigne}')
            print('    Mets le drone au-dessus du PREMIER repere.')
            # The height is shown live, and the gesture does not start until
            # it is right. Judging 20 cm by eye failed by a factor of three:
            # six gestures were made at 6 cm and all six were thrown away,
            # which the operator only learned at the end.
            for k in range(3, 0, -1):
                print(f'      {k}   hauteur'
                      f" {enr.valeur('diag', 'range.zrange'):.0f} mm")
                time.sleep(1.0)
            limite = time.time() + T1_MONTEE_S
            while (enr.valeur('diag', 'range.zrange')
                    < safety.HAUTEUR_VOL_M * 1000 and time.time() < limite):
                print(f"      TROP BAS :"
                      f" {enr.valeur('diag', 'range.zrange'):.0f} mm, monte"
                      f" au-dessus de {safety.HAUTEUR_VOL_M*100:.0f} cm")
                time.sleep(1.0)
            # Reset per gesture, not once at the start: the estimate ran up
            # tens of metres between gestures and a 20 cm move was read on a
            # counter already metres off.
            print(f'    NE BOUGE PLUS pendant {stab:.0f} s')
            safety.reinitialiser_estimateur(cf)
            ha = enr.valeur('diag', 'range.zrange')
            xa, ya = enr.derive
            print(f'    >>> MAINTENANT : {consigne}, tu as'
                  f' {T1_GESTE:.0f} s')
            time.sleep(T1_GESTE)
            print('    STOP, immobile')
            time.sleep(0.3)
            if _mort():
                break
            hb = enr.valeur('diag', 'range.zrange')
            xb, yb = enr.derive
            gestes.append((rep, consigne, xb - xa, yb - ya, min(ha, hb)))
            net = min(ha, hb) >= safety.HAUTEUR_VOL_M * 1000
            print(f'    dx {xb - xa:+.3f} m   dy {yb - ya:+.3f} m'
                  f'   hauteur {ha:.0f} -> {hb:.0f} mm'
                  + ('' if net else '   [HORS NETTETE, geste ignore]'))
    except KeyboardInterrupt:
        print('\n[STOP] Ctrl+C')
    finally:
        stop.set()
        safety.restaurer_tty()
        enr.arreter()
        try:
            cf.close_link()
        except Exception:
            pass

    duree = time.time() - debut
    attendu = enr.attendu(duree)['diag']
    recu = enr.compte['diag']
    print(f"\n{'='*66}")
    print(f'echantillons : {recu} recus sur {attendu} attendus en {duree:.0f} s'
          f' ({100*recu/max(attendu,1):.0f} %)')
    import analyse
    diag = analyse.lire_csv(os.path.join(enr.dossier, 'diag.csv'))
    # No run-wide height verdict: between keypresses the drone rests on the
    # table, so a median over the whole run describes the waiting and not the
    # gestures. Focus is judged gesture by gesture instead.
    hors = [g for g in gestes if g[4] < safety.HAUTEUR_VOL_M * 1000]
    if hors:
        print(f'FAIL  nettete : {len(hors)} geste(s) sur {len(gestes)} faits'
              f' sous {safety.HAUTEUR_VOL_M*100:.0f} cm, ignores')
    gestes = [g for g in gestes if g[4] >= safety.HAUTEUR_VOL_M * 1000]
    # The height the gestures were actually done at, not the run's: it scales
    # the pixel count the flow should have produced.
    hs = sorted(g[4] for g in gestes)
    h = hs[len(hs) // 2] / 1000.0 if hs else 0.0
    if repos:
        etat = 'PASS' if max(repos) <= T1_REPOS else 'FAIL'
        print(f'{etat}  repos : {repos[0]:.3f} m en x, {repos[1]:.3f} m en y'
              f' (maximum {T1_REPOS}, informatif : chaque geste repart d un'
              ' filtre remis a zero)')
    if not gestes:
        print('FAIL  aucun geste exploitable')
        return 1

    print(f"\n{'geste':34} {'dx (m)':>9} {'dy (m)':>9}")
    for rep, consigne, dx, dy, _ in gestes:
        print(f'  {rep} {consigne:30} {dx:+9.3f} {dy:+9.3f}')

    code = 0
    bas, haut = a.distance * T1_BANDE[0], a.distance * T1_BANDE[1]
    # The expected axis and sign are stated here, not read off the result. The
    # verdict used to build its expected band around whichever sign came out,
    # so it passed an inverted axis without a word - and the sign is the one
    # thing this test exists to settle.
    for libelle, mot, attendu in (('vers l USB-C', 'USB-C', 'x'),
                                  ('vers la gauche', 'gauche', 'y')):
        lot = [(dx, dy) for _, c, dx, dy, _ in gestes if mot in c]
        if not lot:
            continue
        axe = 'x' if sum(abs(d[0]) for d in lot) >= sum(abs(d[1]) for d in lot) \
              else 'y'
        vals = [d[0] if axe == 'x' else d[1] for d in lot]
        med = sorted(vals)[len(vals) // 2]
        etale = max(vals) - min(vals)
        griefs = []
        if axe != attendu:
            griefs.append(f'repond sur {axe} au lieu de {attendu}')
        if med < 0:
            griefs.append('SIGNE INVERSE : le filtre compte le deplacement a'
                          ' l envers')
        if not bas <= abs(med) <= haut:
            griefs.append(f'amplitude hors de {bas:.2f} a {haut:.2f}')
        if etale > T1_ECART:
            griefs.append(f'etalement {etale:.3f} au-dela de {T1_ECART}')
        code = code or (1 if griefs else 0)
        print(f"\n{'FAIL' if griefs else 'PASS'}  {libelle} -> axe {axe}"
              f" | median {med:+.3f} m pour {a.distance:+.2f} attendu"
              f" | etalement {etale:.3f} m")
        for g in griefs:
            print(f'        {g}')

    retours = [max(abs(dx), abs(dy)) for _, c, dx, dy, _ in gestes
               if 'retour' in c]
    if retours:
        ok = max(retours) <= a.distance * T1_BANDE[1]
        print(f"{'PASS' if ok else 'FAIL'}  retours : plus grand ecart"
              f" {max(retours):.3f} m")

    if diag:
        mauvais = sum(1 for e in diag if int(e['motion']) != MOTION_VALIDE)
        print(f"\n{'PASS' if mauvais == 0 else 'WARN'}  motion : {mauvais} sur"
              f" {len(diag)} echantillons hors 0x{MOTION_VALIDE:02X} ; le"
              ' firmware ne pousse rien au filtre dans ce cas')
        sq = sorted(int(e['squal']) for e in diag)
        sh = sorted(int(e['shutter']) for e in diag)
        z = sorted(e['zrange'] for e in diag)
        print(f'      squal median {sq[len(sq)//2]}, shutter median'
              f' {sh[len(sh)//2]}, ToF {z[0]:.0f} a {z[-1]:.0f} mm')
        # 409.3 pixels per (metre travelled / metre of height), from
        # kalman_core.c: Npix 30 over thetapix 4.2 degrees.
        if h > 0:
            print(f'      a {h*100:.0f} cm, {a.distance*100:.0f} cm devraient'
                  f' donner ~{409.3*a.distance/h:.0f} pixels cumules')

    enr.ecrire({'distance_m': a.distance, 'repetitions': a.repetitions,
                'repos_s': a.repos, 'note': a.note})
    print(f'\nRun -> {enr.dossier}')
    return code


# --- radio ------------------------------------------------------------------
# The RadioMaster runs EdgeTX, which over USB offers a plain HID joystick: the
# gimbals become axes. Which axis is which depends on the radio's own mixer,
# so it is learnt rather than guessed - same shape as the camera's optics
# calibration in vision.py, and the file lands beside it.
DOSSIER_CALIB = os.path.join(DOSSIER_DATA, 'calib')
# Named by the gesture, not by the aerodynamic term: the operator is holding
# a radio, not reading a flight manual.
# The first direction moved is what fixes the sign, so each instruction says
# which way to go first. Without it a stick could be learned upside down and
# the only way to find out was to fly.
MANCHES = [('monter', 'le manche GAUCHE : vers le HAUT d abord, puis en bas',
            'monter, puis descendre'),
           ('pencher_cote', 'le manche DROIT : vers la DROITE d abord,'
            ' puis a gauche', 'aller a l EST, puis a l ouest'),
           ('pencher_avant', 'le manche DROIT : vers le HAUT d abord,'
            ' puis en bas', 'aller au NORD (port USB-C), puis au sud'),
           ('tourner', 'le manche GAUCHE : vers la DROITE d abord,'
            ' puis a gauche', 'tourner le nez a droite, puis a gauche')]


def lire_radio(nom):
    """The stick mapping from a calibration, or None with what to run.

    No fallback is possible here: guessing which axis is the throttle is how
    a drone takes off sideways at full power.
    """
    chemin = os.path.join(DOSSIER_CALIB, f'{nom}.json')
    if not os.path.exists(chemin):
        print(f'radio : pas de calibration pour {nom}')
        print('    uv run scripts/lw.py radio --calibrer')
        return None
    with open(chemin, encoding='utf-8') as f:
        c = json.load(f)
    print(f"radio : {chemin} ({c['date']}, {len(c['manches'])} manches)")
    return c


def enregistrer_radio(nom, manches, materiel):
    os.makedirs(DOSSIER_CALIB, exist_ok=True)
    chemin = os.path.join(DOSSIER_CALIB, f'{nom}.json')
    with open(chemin, 'w', encoding='utf-8') as f:
        json.dump({'materiel': materiel, 'manches': manches,
                   'date': f'{datetime.now():%Y-%m-%d %H:%M}'}, f, indent=2)
    manque = [c for c, _, _ in MANCHES if c not in manches]
    print(f'-> {chemin} : {len(manches)}/4 manches'
          + (f", manquants : {', '.join(manque)} (a refaire)" if manque
             else ' (complet)'))
    return 1 if manque else 0


def ouvrir_radio():
    """The first HID device, already initialised, or (None, None)."""
    os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
    import pygame
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        print('[ERREUR] aucune manette. Branche la radio en USB et choisis'
              ' "USB Joystick (HID)" dans son menu.')
        return None, None
    j = pygame.joystick.Joystick(0)
    j.init()
    return pygame, j


def _axes(pygame, j):
    """Stick positions, or None once the radio is gone.

    Unplugged mid-flight, pygame keeps returning the last positions it saw, so
    the drone would hold the throttle it had and fly on with nobody at the
    controls. The device count is what actually drops.
    """
    pygame.event.pump()
    if pygame.joystick.get_count() == 0 or not j.get_init():
        return None
    try:
        return [j.get_axis(i) for i in range(j.get_numaxes())]
    except pygame.error:
        return None


def calibrer_radio(nom, course_mini=0.3, calme=0.6):
    """Learn the mapping by watching, one stick at a time.

    Nothing is pressed and nothing is timed: an axis is taken as soon as it
    has swung far enough, exactly as the chessboard calibration keeps a view
    only once the board has moved. Move one stick, read what it says, move the
    next.
    """
    pygame, j = ouvrir_radio()
    if j is None:
        return 1
    materiel = f'{j.get_name()} ({j.get_numaxes()} axes,' \
               f' {j.get_numbuttons()} boutons)'
    print(f'{materiel}')
    print('Bouge un manche a la fois, en entier. q pour abandonner.\n')
    manches, pris = {}, set()

    def lire():
        a = _axes(pygame, j)
        if a is None:
            print('\n[STOP] manette debranchee')
        return a

    for cle, geste, effet in MANCHES:
        print(f'  Bouge {geste}  ->  {effet}', flush=True)
        repos = lire()
        if repos is None:
            return 1
        vus, premier = {}, {}
        while True:
            if safety.lire_touche() in (b'q', b'Q'):
                return 1
            a = lire()
            if a is None:
                return 1
            for i, (r, x) in enumerate(zip(repos, a)):
                if i in pris:
                    continue
                lo, hi = vus.get(i, (x, x))
                vus[i] = (min(lo, x), max(hi, x))
                if i not in premier and abs(x - r) > 0.15:
                    premier[i] = 1 if x > r else -1
            bouges = [(hi - lo, i) for i, (lo, hi) in vus.items()
                      if hi - lo >= course_mini]
            if not bouges:
                time.sleep(0.02)
                continue
            # Identified. Now keep recording THIS axis until it has been still
            # for a moment: stopping at the detection threshold captured half
            # a stick's travel, and the midpoint of half a travel is not the
            # centre - released sticks then commanded full deflection.
            i = max(bouges)[1]
            lo, hi = vus[i]
            immobile, dernier = time.time(), None
            while time.time() - immobile < calme:
                if safety.lire_touche() in (b'q', b'Q'):
                    return 1
                a = lire()
                if a is None:
                    return 1
                x = a[i]
                lo, hi = min(lo, x), max(hi, x)
                if dernier is None or abs(x - dernier) > 0.02:
                    immobile, dernier = time.time(), x
                time.sleep(0.02)
            sens = premier.get(i, 1)
            manches[cle] = {'axe': i, 'mini': lo, 'maxi': hi,
                            'repos': repos[i], 'sens': sens}
            pris.add(i)
            print(f'      vu : axe {i}, de {lo:+.2f} a {hi:+.2f},'
                  f' repos {repos[i]:+.2f}, sens {sens:+d}', flush=True)
            break

    # Wait for the sticks to be released rather than sampling right after
    # the last gesture and failing: that threw away a good calibration
    # because the yaw stick was still being held.
    print('\nLache tous les manches et mets les gaz en bas.', flush=True)
    fin = time.time() + 20.0
    while time.time() < fin:
        axes = lire()
        if axes is None:
            return 1
        vals = [(cle, manche({'manches': manches}, axes, cle))
                for cle, _, _ in MANCHES]
        hors = [c for c, v in vals
                if abs(v) > (0.05 if c == 'monter' else 0.12)]
        print('   ' + '  '.join(f'{c} {v:+.2f}' for c, v in vals)
              + ('   en attente...' if hors else '   ok        '),
              end='\r', flush=True)
        if not hors:
            print()
            return enregistrer_radio(nom, manches, materiel)
        time.sleep(0.05)
    print(f"\n[ECHEC] {', '.join(hors)} ne revient pas a zero apres 20 s."
          ' Soit le manche ne se recentre pas, soit la course enregistree est'
          ' fausse : recommence.')
    return 1




def manche(carte, axes, cle, mort=0.06):
    """A stick as -1..+1, or 0..1 for the throttle, deadband applied.

    Zero is the position the stick rests at, not the midpoint between the
    extremes: a gimbal does not sit halfway, and taking the midpoint had every
    released stick asking for full deflection.
    """
    d = carte['manches'].get(cle)
    if d is None or d['axe'] >= len(axes):
        return 0.0
    lo, hi, repos = d['mini'], d['maxi'], d.get('repos', d['mini'])
    if hi - lo < 0.2:
        return 0.0
    brut = axes[d['axe']]
    sens = d.get('sens', 1)
    if cle == 'monter':
        v = max(0.0, min(1.0, (brut - lo) / (hi - lo)))
        return v if sens > 0 else 1.0 - v
    cote = (hi - repos) if brut >= repos else (repos - lo)
    if cote < 0.05:
        return 0.0
    x = max(-1.0, min(1.0, (brut - repos) / cote)) * sens
    return 0.0 if abs(x) < mort else x


def cmd_radio(a):
    """Fly from the radio: altitude on the rangefinder, attitude on the sticks.

    Nothing here reads the flow sensor, so nothing here requires one - the
    pilot is the position loop. That matters because the flow sensor can be
    dead while the drone is otherwise perfectly flyable, which is exactly the
    state it has been in twice. What this mode does need is checked on the
    spot rather than inherited from a general pre-flight: a real height
    reading, a live attitude, and a pack above its resting floor.

    Every stop descends on thrust; only Ctrl+C cuts.
    """
    if a.calibrer:
        return calibrer_radio(a.nom)
    carte = lire_radio(a.nom)
    if carte is None:
        return 1
    if a.hauteur <= 0 or a.hauteur > safety.HAUTEUR_MAX_M:
        raise safety.Refus(f'hauteur {a.hauteur} hors de'
                           f' ]0, {safety.HAUTEUR_MAX_M}] m')
    if a.mode == 'poussee':
        safety.verifier_poussee(a.poussee)
    safety.verifier_duree(a.duree, safety.VOL_MAX_S, 'duree')

    pygame, j = ouvrir_radio()
    if j is None:
        return 1
    cible = (f'plafond {a.hauteur:.2f} m au-dessus du sol'
             if a.mode == 'hauteur'
             else f'poussee jusqu a {a.poussee}')
    print(f'Manche de montee = {cible}, penches ='
          f' {safety.ANGLE_MAX_PILOTE:.0f} deg, lacet ='
          f' {safety.LACET_MAX_PILOTE:.0f} deg/s, {a.duree:.0f} s maximum.')
    print('Manche droit vers le haut = vers le NORD, le port USB-C ;'
          ' vers la droite = vers l EST.')
    if a.mode == 'poussee':
        print('Le manche commande la poussee : rien ne tient l altitude a ta'
              ' place, et rien ne peut pousser sans toi.')
    else:
        print('/!\\ mode hauteur : c est le firmware qui decide de la poussee'
              ' pour tenir l altitude. Si le telemetre ment, il pousse seul.')
    print('/!\\ aucune tenue de position et aucune garde de derive : le drone'
          ' ira ou tu le penches.')
    print('    zone degagee, vol court, doigt sur Ctrl+C.')

    cf = connecter(attente_toc=3.0)
    # Thrust mode uses none of these: they set the estimator and the altitude
    # controller. Writing them waits on the parameter table, which hung for a
    # minute when it had not finished downloading - for settings this mode
    # never reads.
    if a.mode == 'hauteur':
        try:
            safety.appliquer_reglages(cf)
        except Exception as e:
            print(f'[STOP] reglages de vol impossibles ({e})')
            cf.close_link()
            return 1
    # Without a rangefinder there is no altitude loop to hold anything: asking
    # the firmware to hold a height it cannot measure sends the thrust to the
    # ceiling. So the mode follows the hardware instead of the operator having
    # to know, and remember, which flag to pass.
    try:
        if (a.mode == 'hauteur'
                and cf.param.get_value('deck.bcZRanger2') in (0, '0')):
            print('Pas de telemetre : pilotage en POUSSEE.')
            a.mode = 'poussee'
    except Exception:
        pass
    cmd = {'v': 0}          # what the sticks ask for, logged as commande
    enr = Enregistreur(cf, lambda: cmd['v'], 'radio',
                       emetteur=Emetteur(PORT_TELEMETRIE,
                                         sum(1000 // p for p, _ in BLOCS.values())))
    enr.demarrer()
    # etat carries the height and the attitude this mode flies on, moteurs the
    # thrust a descent needs. flux is logged when it exists but is not
    # required: this mode never reads it.
    if {'etat', 'moteurs'} - {b.name for b in enr.ouverts}:
        print('[STOP] blocs de log incomplets, vol annule')
        enr.arreter()
        cf.close_link()
        return 1

    # What this mode actually needs, verified now rather than inherited from
    # a pre-flight that also judges a sensor this mode never reads.
    time.sleep(0.6)
    zr = enr.valeur('etat', 'range.zrange')
    vbat = enr.valeur('etat', 'pm.vbat')
    if 'etat' not in enr.derniere:
        print('[STOP] aucune donnee de vol recue')
        probleme = True
    elif a.mode == 'hauteur' and zr >= safety.ZRANGE_MAX_MM:
        # 0 mm is what a VL53L1X reads on the ground, below its minimum range,
        # so only the top of the type means "no sensor". Checking for a
        # plausible flight height here refused to start a drone sitting on the
        # floor, which is where it always starts.
        print(f'[STOP] telemetre a {zr:.0f} mm : ce n est pas une mesure, et'
              ' c est elle qui tient l altitude. --mode poussee s en passe.')
        probleme = True
    elif vbat and vbat < safety.VBAT_REPOS_MINI:
        print(f'[STOP] batterie {vbat:.2f} V au repos, minimum'
              f' {safety.VBAT_REPOS_MINI} V')
        probleme = True
    else:
        probleme = False
        print(f'Telemetre {zr:.0f} mm, batterie {vbat:.2f} V, assiette'
              f' {enr.assiette[0]:+.1f} / {enr.assiette[1]:+.1f} deg.')
    if probleme:
        enr.arreter()
        cf.close_link()
        return 1

    # No arming switch: the throttle stick is the safety. The command will
    # not start until it reads bottom, and while it stays there the commanded
    # height is zero, so the drone sits still. That is how a radio already
    # works, and it is one less thing to explain.
    # One wait, not a refusal: sticks at rest and throttle at the bottom.
    # Nothing is sent to the motors until it is satisfied.
    print('Lache les manches et mets les gaz en bas...', flush=True)
    while True:
        axes = _axes(pygame, j)
        if axes is None:
            print('\n[STOP] manette absente')
            enr.arreter()
            cf.close_link()
            return 1
        vals = [(cle, manche(carte, axes, cle)) for cle, _, _ in MANCHES]
        hors = [c for c, v in vals
                if abs(v) > (0.05 if c == 'monter' else 0.12)]
        print('   ' + '  '.join(f'{c} {v:+.2f}' for c, v in vals)
              + ('   en attente...' if hors else '   ok        '),
              end='\r', flush=True)
        cf.commander.send_setpoint(0, 0, 0, 0)
        if not hors:
            print()
            break
        if safety.lire_touche() is not None:
            print('\n[STOP] abandon au clavier')
            enr.arreter()
            cf.close_link()
            return 1
        time.sleep(safety.PAS_SETPOINT)

    print('Pret. Monte le manche pour decoller, toute touche fait descendre,'
          ' Ctrl+C coupe.', flush=True)

    motif, decolle, origine, t_bas = None, False, [None], None
    cible_z = None                     # height held, moved by the stick
    sol = zr / 1000.0                  # what the sensor reads while standing
    repos_mm = zr                      # height while standing, before takeoff
    safety.mode_direct_tty()
    debut = time.time()
    try:
        while motif is None:
            axes = _axes(pygame, j)
            if axes is None:
                # Descent, not a cut: nobody is holding the sticks any more,
                # but the drone is still up.
                motif = 'manette perdue'
                break
            # Signs traced through the firmware's X mixing, USB-C at north:
            # m1/m4 are the north pair and both take +pitch, so a positive
            # control pitch lifts the north side and the drone goes south.
            # cflib packs -pitch on the wire, so a positive argument here is
            # north. Roll is packed as is, and m1/m2 are the east pair taking
            # -roll, so a positive argument is east.
            # The trim is added to the stick, not blended with it: it
            # cancels a lean the drone has whatever the pilot asks for.
            roulis = (manche(carte, axes, 'pencher_cote')
                      * safety.ANGLE_MAX_PILOTE + a.trim_roll)
            tangage = (manche(carte, axes, 'pencher_avant')
                       * safety.ANGLE_MAX_PILOTE + a.trim_pitch)
            lacet = manche(carte, axes, 'tourner') * safety.LACET_MAX_PILOTE
            monte = manche(carte, axes, 'monter')
            cmd['v'] = (int(monte * a.poussee) if a.mode == 'poussee'
                        else int(1000 * (cible_z or 0)))
            if a.mode == 'hauteur':
                # A zdistance of 0 does not mean "stay down": the firmware's
                # altitude loop answered it by spinning all four motors to
                # hover thrust with the stick at the bottom, and the drone
                # left on its own with nobody commanding it. Below the floor
                # nothing goes out but zeros, as the thrust mode already does.
                #
                # Pitch is negated because this call packs it as is while
                # send_setpoint packs -pitch, so the same argument meant
                # opposite directions in the two modes.
                if monte < MANCHE_MINI:
                    cf.commander.send_setpoint(0, 0, 0, 0)
                    cible_z = None
                else:
                    # Altitude hold as every flight controller does it: the
                    # stick commands a rate, not a height. Centred it holds,
                    # pushed it climbs, pulled it descends. Mapping the stick
                    # straight onto a height meant holding it exactly where
                    # the drone had to be, with no hand left for anything.
                    # Measured from where it stands, not from the floor:
                    # across two books the rangefinder already reads 150 mm,
                    # so an absolute target started at the ceiling and the
                    # drone could never leave the ground.
                    if cible_z is None:
                        cible_z = sol + safety.HAUTEUR_VOL_M
                    v = (monte - 0.5) * 2.0
                    if abs(v) < MANCHE_MORT:
                        v = 0.0
                    cible_z = min(max(cible_z + v * VITESSE_Z * 0.05,
                                      sol + safety.HAUTEUR_VOL_M),
                                  sol + a.hauteur)
                    cf.commander.send_zdistance_setpoint(roulis, -tangage,
                                                         lacet, cible_z)
            else:
                # Thrust straight from the stick: no sensor is involved, so
                # this flies with the module dead, and the altitude is
                # entirely the pilot's.
                #
                # Below the useful floor nothing is sent at all. Sitting on
                # the ground at part throttle lets the attitude integral wind
                # up on an error it cannot correct, and the mixer ends up
                # commanding one motor to zero - which looks exactly like a
                # propeller that stopped by itself.
                pousse = safety.borner(monte * a.poussee)
                if pousse < safety.THRUST_MINI:
                    cf.commander.send_setpoint(0, 0, 0, 0)
                else:
                    cf.commander.send_setpoint(roulis, tangage, lacet, pousse)

            # In thrust mode the bottom of the throttle already cuts the
            # motors. In height mode it only asks the firmware to hold 0 m,
            # and the attitude loop keeps flying meanwhile, so there was no
            # abort on the stick at all - only Ctrl+C, with both hands busy.
            if a.mode == 'hauteur' and decolle:
                bas = monte < MANCHE_MINI
                t_bas = (t_bas or time.time()) if bas else None
                if t_bas and time.time() - t_bas > 0.3:
                    motif = 'gaz en bas'
                    break

            vbat = enr.valeur('etat', 'pm.vbat')
            h = enr.valeur('etat', 'range.zrange') / 1000.0
            # Liftoff is height above where it was standing, with the
            # throttle up - not height alone. Standing across two books the
            # sensor already reads 150 mm, so a bare threshold called it
            # airborne before a motor turned.
            if (monte >= MANCHE_MINI and not decolle
                    and h * 1000 > repos_mm + safety.HAUTEUR_VOL_M * 1000):
                decolle = True
                # The estimate is cleared in the air, as vol does it. On the
                # ground the flow sensor is out of focus, nothing corrects the
                # filter, and it lifts off carrying metres of error and a
                # velocity that never existed - subtracting an origin removes
                # the offset but not that velocity, which keeps integrating.
                # On its own thread: the reset takes 0.3 s and the firmware
                # cuts the motors after 0.5 s without a setpoint.
                def _origine():
                    try:
                        cf.param.set_value('kalman.resetEstimation', '1')
                        time.sleep(safety.DELAI_RESET_S)
                        cf.param.set_value('kalman.resetEstimation', '0')
                    except Exception:
                        return
                    origine[0] = enr.derive
                threading.Thread(target=_origine, daemon=True).start()
            r, p = enr.assiette
            if a.mode == 'hauteur' and not safety.hauteur_valide(h * 1000,
                                                                 True):
                motif = f'telemetre a {h*1000:.0f} mm : plus de mesure'
            elif safety.assiette_excessive(r, p):
                motif = f'assiette {max(abs(r), abs(p)):.0f} deg'
            elif vbat and vbat < safety.VBAT_PLANCHER:
                motif = f'batterie {vbat:.2f} V sous le plancher'
            elif (a.mode == 'hauteur'
                    and h > sol + a.hauteur + safety.MARGE_HAUTEUR_M):
                motif = f'hauteur {h:.2f} m au-dessus de la consigne'
            elif time.time() - debut > a.duree:
                motif = 'duree atteinte'
            elif safety.lire_touche() is not None:
                motif = 'touche'
            time.sleep(safety.PAS_SETPOINT)
    except KeyboardInterrupt:
        motif = 'Ctrl+C'
    finally:
        safety.restaurer_tty()

    coupe = motif == 'Ctrl+C'
    print(f"\n[STOP] {motif} -> {'coupure' if coupe else 'descente'}")
    try:
        if coupe:
            for _ in range(5):
                cf.commander.send_setpoint(0, 0, 0, 0)
                time.sleep(safety.PAS_SETPOINT)
        elif a.mode == 'hauteur' and cible_z is not None:
            # Down through the altitude loop, which is what held the drone up
            # in the first place. Ramping the thrust to zero from flight
            # height landed it hard, and with the thrust in use unreadable it
            # cut outright - the drop the pilot complained about.
            # The guards hold during the descent too. Without them this
            # loop kept commanding a height for three seconds while the pack
            # collapsed to 3.06 V, the attitude loop lost authority and the
            # drone tumbled - and it was the descent that got the blame.
            def _abandon():
                r, p = enr.assiette
                v = enr.valeur('etat', 'pm.vbat')
                if safety.assiette_excessive(r, p):
                    return f'assiette {max(abs(r), abs(p)):.0f} deg'
                if v and v < safety.VBAT_PLANCHER:
                    return f'batterie {v:.2f} V'
                if time.time() - enr.vu_flux > safety.SILENCE_FLUX_S:
                    return 'plus de mesures'
                return None

            z, arret = cible_z, None
            while z > sol and not arret:
                z -= safety.VITESSE_DESCENTE * safety.PAS_SETPOINT
                cmd['v'] = int(1000 * max(z, sol))
                cf.commander.send_zdistance_setpoint(
                    a.trim_roll, -a.trim_pitch, 0, max(z, sol))
                time.sleep(safety.PAS_SETPOINT)
                arret = _abandon()
            for _ in range(int(safety.POSE_S / safety.PAS_SETPOINT)):
                if arret:
                    break
                cmd['v'] = int(1000 * sol)
                cf.commander.send_zdistance_setpoint(
                    a.trim_roll, -a.trim_pitch, 0, sol)
                time.sleep(safety.PAS_SETPOINT)
                arret = _abandon()
            if arret:
                print(f'[STOP] pendant la descente : {arret} -> coupure')
            cmd['v'] = 0
            for _ in range(5):
                cf.commander.send_setpoint(0, 0, 0, 0)
                time.sleep(safety.PAS_SETPOINT)
        elif not descendre(None, cf, enr.poussee):
            for _ in range(5):
                cf.commander.send_setpoint(0, 0, 0, 0)
                time.sleep(safety.PAS_SETPOINT)
    except Exception as e:
        print(f'[ERREUR] descente impossible ({e})')
    if origine[0] is not None:
        dx = enr.derive[0] - origine[0][0]
        dy = enr.derive[1] - origine[0][1]
        print(f'Estimation brute du firmware : {dx*100:+.0f} cm vers l USB-C,'
              f' {dy*100:+.0f} cm vers la gauche')
        print(f'Donc deplacement attendu, signe inverse applique :'
              f' {-dx*100:+.0f} cm vers l USB-C, {-dy*100:+.0f} cm vers la'
              f' gauche  ({math.hypot(dx, dy)*100:.0f} cm en tout)')
    elif decolle:
        print('Coupe avant la reinitialisation en vol : rien a comparer.')
    enr.arreter()
    try:
        cf.close_link()
    except Exception:
        pass
    dossier = enr.ecrire({'hauteur_max_m': a.hauteur, 'duree_s': a.duree,
                          'evenement': motif, 'note': a.note})
    print(f'\nRun -> {dossier}')
    import analyse
    analyse.resumer(dossier)
    return 1 if coupe else 0


# --- console ----------------------------------------------------------------
# The firmware's own boot log, over USB. None of it reaches the Wi-Fi link:
# DEBUG_PRINT_ON_CONSOLE is commented out in debug_cf.h, so DEBUG_PRINTI and
# friends go to ESP_LOG on the serial port and nowhere else - verified by
# listening to the CRTP console for ten seconds and receiving nothing. This
# is the only way to see which sensors the firmware found at startup.


def cmd_console(a):
    """Read the drone's USB serial output, which is where its boot log goes.

    Plug the drone in and power it on while this runs: the sensor probes
    happen once, at startup, and print whether each one answered.
    """
    import serial
    import serial.tools.list_ports as lp

    def candidats():
        # The motherboard's own COM1 has no USB ids; the drone's does.
        return [p for p in lp.comports() if p.vid is not None]

    port = a.port
    if port is None:
        print('Branche le drone en USB (il peut rester eteint)...', flush=True)
        fin = time.time() + a.attente
        while time.time() < fin:
            dispo = candidats()
            if dispo:
                port = dispo[0].device
                print(f'  {port} : {dispo[0].description}')
                break
            time.sleep(0.5)
    if port is None:
        print(f'[ERREUR] aucun port USB apres {a.attente:.0f} s.')
        print('  Ports vus : ' + (', '.join(f'{p.device} ({p.description})'
                                            for p in lp.comports()) or 'aucun'))
        return 1

    print(f'Lecture de {port} a {a.vitesse} bauds pendant {a.duree:.0f} s.')
    print('Allume ou redemarre le drone maintenant : le test des capteurs'
          ' n a lieu qu au demarrage.\n')
    lignes = []
    try:
        with serial.Serial(port, a.vitesse, timeout=0.5) as s:
            fin = time.time() + a.duree
            tampon = b''
            while time.time() < fin:
                tampon += s.read(4096)
                while b'\n' in tampon:
                    brute, tampon = tampon.split(b'\n', 1)
                    l = brute.decode('utf-8', 'replace').rstrip('\r')
                    lignes.append(l)
                    print('  ' + l, flush=True)
    except Exception as e:
        print(f'[ERREUR] {port} : {e}')
        return 1

    interessant = [l for l in lignes
                   if any(m in l for m in ('PMW3901', 'VL53', 'SPI', 'I2C',
                                           'chip id', 'Motion', 'deck'))]
    print(f'\n{len(lignes)} lignes. Ce qui concerne les capteurs :')
    for l in interessant or ['  (rien)']:
        print(f'  {l}')
    return 0


# --- helices ----------------------------------------------------------------


def cmd_helices(a):
    """Run the firmware's own prop test, one motor at a time.

    health.startPropTest spins each motor briefly and measures the vibration
    it produces on each IMU axis. A motor that is commanded but produces
    little vibration has a damaged prop, a slipping shaft or a worn motor, and
    nothing else on this drone measures that: a per-motor spin only tells you
    it turns, not how well. Added after a takeoff where m2 and m4 oscillated
    in antiphase to saturation while the position estimate was healthy.
    """
    from cflib.crazyflie.log import LogConfig

    print('/!\ les quatre moteurs vont tourner un par un.')
    print('Pose le drone a plat sur une surface dure, ne le tiens pas :'
          ' le firmware mesure les vibrations.')
    if not a.oui:
        for i in (5, 4, 3, 2, 1):
            print(f'  demarrage dans {i}')
            time.sleep(1)

    cf = connecter(attente_toc=3.0)
    sacs = {'x': [], 'y': []}
    blocs = []
    try:
        for axe in ('X', 'Y'):
            b = LogConfig(name=f'prop{axe}', period_in_ms=100)
            for i in (1, 2, 3, 4):
                b.add_variable(f'health.motorVar{axe}M{i}')
            b.data_received_cb.add_callback(
                lambda ms, data, lc, axe=axe:
                sacs[axe.lower()].append(
                    [data[f'health.motorVar{axe}M{i}'] for i in (1, 2, 3, 4)]))
            cf.log.add_config(b)
            b.start()
            blocs.append(b)
        b = LogConfig(name='propP', period_in_ms=100)
        b.add_variable('health.motorPass')
        reussite = []
        b.data_received_cb.add_callback(
            lambda ms, data, lc: reussite.append(int(data['health.motorPass'])))
        cf.log.add_config(b)
        b.start()
        blocs.append(b)

        time.sleep(1.0)
        cf.param.set_value('health.startPropTest', '1')
        print('Test en cours...')
        time.sleep(a.duree)
    finally:
        for b in blocs:
            try:
                b.stop()
                b.delete()
            except Exception:
                pass
        try:
            cf.close_link()
        except Exception:
            pass

    if not sacs['x'] or not reussite:
        print('FAIL  aucune donnee recue du test')
        return 1
    # the bitmask is cumulative: keep the last non-zero reading
    masque = next((v for v in reversed(reussite) if v), 0)
    vx = [max(l[i] for l in sacs['x']) for i in range(4)]
    vy = [max(l[i] for l in sacs['y']) for i in range(4)]
    print('')
    echecs = []
    for i in (1, 2, 3, 4):
        ok = bool(masque & (1 << (i - 1)))
        nom = f'm{i}(' + safety.MOTEURS[f'm{i}'][0] + ')'
        if not ok:
            echecs.append(nom)
        print(f"{'PASS' if ok else 'FAIL'}  {nom} :"
              f" vibration X {vx[i-1]:8.1f}  Y {vy[i-1]:8.1f}"
              f"{'' if ok else '   <- trop'}")
    # High variance is the fault, not low: this is a propeller balance test,
    # and the firmware fails a motor whose vibration exceeds its threshold.
    # Measured 0.1 on two motors against 3.1 and 3.3 on the other two, which
    # were also the pair that oscillated to saturation in flight.
    moy = [(x + y) / 2 for x, y in zip(vx, vy)]
    if max(moy) > 0:
        pire = max(range(4), key=lambda i: moy[i])
        nom = f'm{pire+1}(' + safety.MOTEURS[f'm{pire+1}'][0] + ')'
        print('')
        print(f'le plus desequilibre : {nom} a {moy[pire]:.1f} contre'
              f' {min(moy):.1f} pour le plus sain')
    if echecs:
        print(f"FAIL - {', '.join(echecs)} : vibration excessive."
              ' Helice voilee, fendue, mal emmanchee, ou un cheveu enroule'
              ' sur l arbre.')
        return 1
    print('PASS - les quatre helices sont equilibrees')
    return 0


# --- cam --------------------------------------------------------------------
def cmd_cam(a):
    """Measure the camera stream and what it costs the drone's link.

    The comparison is the whole point: the same ping, once idle and once with
    the stream running. One Wi-Fi adapter is enough only if the second stays
    close to the first.
    """
    import camera

    hote = a.url.split('//')[-1].split('/')[0].split(':')[0]
    r = [('PASS', 'camera', f'{hote} joignable')
         if camera.joignable(hote, a.port) else
         ('FAIL', 'camera', f'{hote}:{a.port} injoignable')]

    print(f'Reference : ping {safety.IP} sans flux...')
    env, rec, mn, moy, mx = camera.ping(safety.IP, a.pings)
    ref = moy
    r.append(('PASS', 'ping seul', f'{rec}/{env} recus, {mn}-{mx} ms,'
              f' moyenne {moy:.1f} ms') if rec else
             ('FAIL', 'ping seul', 'drone injoignable'))

    print(f'Flux {a.duree:.0f} s + ping simultane...')
    res = {}
    fil = threading.Thread(
        target=lambda: res.update(camera.lire_flux(a.url, a.duree, a.sortie)),
        daemon=True)
    fil.start()
    env2, rec2, mn2, moy2, mx2 = camera.ping(safety.IP, a.pings)
    fil.join(timeout=a.duree + 10)

    f = res.get('frames', 0)
    r.append(('PASS', 'flux', f"{f} images, {res.get('fps', 0)} fps,"
              f" {res.get('debit_kbs', 0)} ko/s") if f else
             ('FAIL', 'flux', f"aucune image ({res.get('erreur', 'pas de donnees')})"))
    if res.get('ecart_max') is not None:
        r.append(('PASS' if res['ecart_max'] < 1.0 else 'WARN', 'regularite',
                  f"plus long creux {res['ecart_max']:.2f} s"))
    if res.get('reconnexions'):
        r.append(('WARN', 'stabilite', f"{res['reconnexions']} reconnexion(s)"))

    if rec2 and ref:
        delta = moy2 - ref
        r.append(('PASS' if delta < 20 and rec2 == env2 else 'FAIL',
                  'ping+flux', f'{rec2}/{env2} recus, moyenne {moy2:.1f} ms'
                  f' ({delta:+.1f} ms vs sans flux)'))
    else:
        r.append(('FAIL', 'ping+flux', f'{rec2}/{env2} recus'))

    for etat, nom, detail in r:
        print(f'{etat:4}  {nom:10}: {detail}')
    echecs = [x for x in r if x[0] == 'FAIL']
    print(('FAIL - ' + f'{len(echecs)} en echec') if echecs
          else 'PASS - une seule carte Wi-Fi suffit')
    return 1 if echecs else 0


# --- telemetrie -------------------------------------------------------------
PORT_TELEMETRIE = 5601
# Four blocks because one CRTP packet carries about 26 bytes and motor.m1..m4
# are UINT32, 16 on their own. Everything the HUD can honestly show is here;
# current, mAh and pack voltage are not measured on this board at all.
TELEMETRIE = {
    'module': (50, ['range.zrange', 'motion.squal', 'motion.deltaX',
                    'motion.deltaY', 'pm.vbat', 'pm.batteryLevel']),
    'position': (50, ['stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z',
                      'stateEstimate.vx', 'stateEstimate.vy']),
    'assiette': (50, ['stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw']),
    'moteurs': (50, ['motor.m1', 'motor.m2', 'motor.m3', 'motor.m4']),
}


class Emetteur:
    """Sends the drone's readings to vision.py as JSON over local UDP.

    vision.py runs in its own environment, without cflib, and only one process
    may hold the drone's link. Both telemetrie and vol feed this, so the HUD
    sees the same data in flight as on the bench - in flight it had none.
    """

    def __init__(self, port=PORT_TELEMETRIE, attendus_par_s=0):
        self.envoi = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dest = ('127.0.0.1', port)
        self.etat = {}
        # Packets per second the blocks should deliver, so the HUD can show
        # how much of the stream is actually arriving instead of guessing.
        self.attendus = attendus_par_s
        self.recus = collections.deque()

    def maj(self, data):
        self.etat.update(data)
        t = time.time()
        self.recus.append(t)
        while self.recus and t - self.recus[0] > 1.0:
            self.recus.popleft()
        self.etat['t'] = t
        if self.attendus:
            self.etat['lien_pct'] = min(
                100, round(100.0 * len(self.recus) / self.attendus))
        try:
            self.envoi.sendto(json.dumps(self.etat).encode(), self.dest)
        except OSError:
            pass


def cmd_telemetrie(a):
    """Stream the position module's readings to vision.py, read-only.

    vision.py runs in its own environment, without cflib, and only one
    process may hold the drone's link: this one holds it, logs, and sends
    each update as JSON over local UDP. No motor command is ever sent.
    """
    from cflib.crazyflie.log import LogConfig

    attendus = sum(1000 // p for p, _ in TELEMETRIE.values())
    em = Emetteur(a.port, attendus)
    etat, blocs = em.etat, []

    def recu(ts, data, lc):
        em.maj(data)

    cf = connecter(attente_toc=3.0)
    try:
        for nom, (periode, variables) in TELEMETRIE.items():
            b = LogConfig(name=nom, period_in_ms=periode)
            for v in variables:
                b.add_variable(v)
            b.data_received_cb.add_callback(recu)
            cf.log.add_config(b)
            b.start()
            blocs.append(b)
        print(f'telemetrie -> {em.dest[0]}:{em.dest[1]},'
              f' {attendus} paquets/s attendus, Ctrl+C pour arreter')
        fin = time.time() + a.duree if a.duree else float('inf')
        while time.time() < fin:
            time.sleep(2)
            if etat:
                print(f"  hauteur {etat.get('range.zrange', 0):.0f} mm, squal"
                      f" {etat.get('motion.squal', 0):.0f}, batterie"
                      f" {etat.get('pm.vbat', 0):.2f} V, lien"
                      f" {etat.get('lien_pct', 0)} %", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for b in blocs:
            try:
                b.stop()
                b.delete()
            except Exception:
                pass
        try:
            cf.close_link()
        except Exception:
            pass
    return 0


# --- voir -------------------------------------------------------------------
def cmd_voir(a):
    import analyse
    dossier = a.run
    if not dossier:
        if not os.path.isdir(DOSSIER_RUNS):
            print(f'[ERREUR] aucun run dans {DOSSIER_RUNS}')
            return 1
        runs = sorted(d for d in os.listdir(DOSSIER_RUNS)
                      if os.path.isdir(os.path.join(DOSSIER_RUNS, d)))
        if not runs:
            print(f'[ERREUR] aucun run dans {DOSSIER_RUNS}')
            return 1
        dossier = os.path.join(DOSSIER_RUNS, runs[-1])
    if not os.path.isdir(dossier):
        print(f'[ERREUR] {dossier} introuvable')
        return 1
    analyse.resumer(dossier)
    if a.png:
        analyse.planche(dossier)
    return 0


def main():
    p = argparse.ArgumentParser(prog='lw.py',
                                description='Mesure et pilotage du drone LiteWing')
    sous = p.add_subparsers(dest='cmd', required=True)

    d = sous.add_parser('dump', help='parametres et variables de log du firmware')
    d.add_argument('--sortie', help='dossier de sortie (defaut data/baseline)')
    d.set_defaults(fn=cmd_dump)

    r = sous.add_parser('ramp', help='rampe de poussee avec enregistrement')
    r.add_argument('--debut', type=int, default=safety.THRUST_MINI)
    r.add_argument('--fin', type=int, default=25000)
    r.add_argument('--montee', type=float, default=5.0)
    r.add_argument('--descente', type=float, default=4.0)
    r.add_argument('--palier', type=float, default=0.0)
    r.add_argument('--trim-roll', type=float, default=0.0, dest='trim_roll')
    r.add_argument('--trim-pitch', type=float, default=0.0, dest='trim_pitch')
    r.add_argument('--note', default='', help='champ libre repris dans summary.json')
    r.add_argument('--oui', action='store_true', help='sans compte a rebours')
    r.set_defaults(fn=cmd_ramp)

    o = sous.add_parser('vol', help='vol stationnaire court par la bibliotheque')
    o.add_argument('--hauteur', type=float, default=0.2,
                   help='metres (defaut 0.2, la seule hauteur ou la position'
                        ' estimee a ete mesuree fiable)')
    o.add_argument('--duree', type=float, default=3.0, help='secondes (defaut 3)')
    o.add_argument('--trim-roll', type=float, dest='trim_roll',
                   default=safety.TRIM_DERIVE_ROLL,
                   help='degres vers l est, contre la derive ouest')
    o.add_argument('--trim-pitch', type=float, dest='trim_pitch',
                   default=safety.TRIM_DERIVE_PITCH,
                   help='degres vers le sud, contre la derive nord')
    o.add_argument('--note', default='', help='champ libre repris dans summary.json')
    o.add_argument('--mode', choices=('assiette', 'position'),
                   default='assiette',
                   help='assiette : altitude par le telemetre, assiette par le'
                        ' trim, aucune boucle de position (defaut).'
                        ' position : stationnaire tenu par le firmware,'
                        ' instable au 06/12')
    o.add_argument('--sans-check', action='store_true', dest='sans_check')
    o.add_argument('--oui', action='store_true', help='sans compte a rebours')
    o.set_defaults(fn=cmd_vol)

    f = sous.add_parser('diff', help='compare deux dumps, avant et apres flash')
    f.add_argument('avant', nargs='?', default=os.path.join(DOSSIER_DATA, 'baseline'))
    f.add_argument('apres', nargs='?',
                   default=os.path.join(DOSSIER_DATA, 'apres-flash'))
    f.set_defaults(fn=cmd_diff)

    c = sous.add_parser('check', help='verifications avant vol, sans moteur')
    c.add_argument('--duree', type=float, default=3.0,
                   help='duree du mouvement a la main (defaut 3 s)')
    c.add_argument('--baseline', nargs='?', const=os.path.join(DOSSIER_DATA,
                   'baseline'), help='enchainer un dump dans ce dossier')
    c.add_argument('--leds', action='store_true',
                   help='allumer les LED du module en fin de test (diagnostic)')
    c.set_defaults(fn=cmd_check)

    u = sous.add_parser('t1', help='chaine flux -> position a la main,'
                                   ' sans moteur')
    u.add_argument('--distance', type=float, default=0.20,
                   help='metres par geste (defaut 0.20, une regle suffit)')
    u.add_argument('--repetitions', type=int, default=3,
                   help='repetitions par axe (defaut 3)')
    u.add_argument('--axe', choices=('usb', 'gauche', 'les-deux'),
                   default='usb',
                   help='direction testee (defaut usb : 3 gestes, 6 frappes)')
    u.add_argument('--retours', action='store_true',
                   help='ajouter un retour apres chaque geste (double le test)')
    u.add_argument('--repos', type=float, default=5.0,
                   help='secondes de mesure a l arret (defaut 5)')
    u.add_argument('--note', default='', help='champ libre repris dans run.txt')
    u.set_defaults(fn=cmd_t1)

    rc = sous.add_parser('radio', help='piloter depuis la RadioMaster  [MOTEURS]')
    rc.add_argument('--trim-roll', type=float, dest='trim_roll',
                    default=safety.TRIM_DERIVE_ROLL,
                    help='degres vers l est, contre la derive ouest')
    rc.add_argument('--trim-pitch', type=float, dest='trim_pitch',
                    default=safety.TRIM_DERIVE_PITCH,
                    help='degres vers le sud, contre la derive nord')
    rc.add_argument('--nom', default='pocket',
                    help='nom de la calibration (data/calib/)')
    rc.add_argument('--calibrer', action='store_true',
                   help='apprendre le mapping des manches, sans drone')
    rc.add_argument('--mode', choices=('poussee', 'hauteur'), default='poussee',
                   help='poussee : le manche commande la poussee (defaut).'
                        ' hauteur : le firmware tient une altitude au'
                        ' telemetre, et decide donc de la poussee lui-meme')
    rc.add_argument('--hauteur', type=float,
                    default=safety.HAUTEUR_MAX_M,
                    help='plafond au-dessus du sol, mode hauteur (defaut'
                         f' {safety.HAUTEUR_MAX_M} m, le plafond de securite)')
    rc.add_argument('--poussee', type=int, default=45000,
                   help='poussee a manche a fond, mode poussee (defaut 45000)')
    rc.add_argument('--duree', type=float, default=10.0,
                   help='secondes maximum de vol (defaut 10)')
    rc.add_argument('--note', default='', help='champ libre repris dans run.txt')
    rc.set_defaults(fn=cmd_radio)

    k = sous.add_parser('console',
                        help='journal de demarrage du drone, par USB')
    k.add_argument('--port', help='COMx (detecte sinon)')
    k.add_argument('--vitesse', type=int, default=115200)
    k.add_argument('--duree', type=float, default=25.0,
                   help='secondes d ecoute (defaut 25)')
    k.add_argument('--attente', type=float, default=30.0,
                   help='secondes d attente du port USB (defaut 30)')
    k.set_defaults(fn=cmd_console)

    t = sous.add_parser('telemetrie', help='mesures du module vers vision.py, sans moteur')
    t.add_argument('--port', type=int, default=PORT_TELEMETRIE)
    t.add_argument('--duree', type=float, default=0, help='secondes, 0 = jusqu a Ctrl+C')
    t.set_defaults(fn=cmd_telemetrie)

    h = sous.add_parser('helices',
                        help='test par moteur du firmware  [MOTEURS]')
    h.add_argument('--duree', type=float, default=12.0,
                   help='secondes d attente du test (defaut 12)')
    h.add_argument('--oui', action='store_true', help='sans compte a rebours')
    h.set_defaults(fn=cmd_helices)

    m = sous.add_parser('cam', help='flux camera et cout sur le lien du drone')
    m.add_argument('--url', default='http://192.168.43.50:81/stream')
    m.add_argument('--port', type=int, default=81)
    m.add_argument('--duree', type=float, default=15.0, help='secondes de flux')
    m.add_argument('--pings', type=int, default=10)
    m.add_argument('--sortie', help='dossier ou ecrire quelques images')
    m.set_defaults(fn=cmd_cam)

    v = sous.add_parser('voir', help='resume d un run, sans connexion au drone')
    v.add_argument('run', nargs='?', help='dossier de run (defaut : le dernier)')
    v.add_argument('--png', action='store_true', help='produire la planche')
    v.set_defaults(fn=cmd_voir)

    a = p.parse_args()
    try:
        return a.fn(a)
    except safety.Refus as e:
        print(f'[REFUS] {e}')
        return 2
    except RuntimeError as e:
        print(f'[ERREUR] {e}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
