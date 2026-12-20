#!/usr/bin/env python3
"""Measure what a detector really costs on this machine, over a flight's length.

Written to be copied to the laptop and run there: that machine is the target,
not the desktop. It builds its own environment and touches nothing else.

The window is one flight, not a soak test. A ten-minute benchmark says little
when a flight lasts two or three minutes; what matters is whether the machine
slows down inside that window, which a 15 W laptop chip may well do. Results
are therefore reported per slice, not as a single average.

    uv venv .venv-vision --python 3.11
    uv pip install --python .venv-vision --index-url https://download.pytorch.org/whl/cpu torch torchvision
    uv pip install --python .venv-vision ultralytics openvino truststore rerun-sdk
    .venv-vision/Scripts/python.exe scripts/bench_vision.py

    --duree 180        seconds, one flight (default)
    --taille 320       inference size
    --appareils torch:cpu,ov:cpu,ov:gpu,ov:npu      (defaut)

Mesure de reference sur un i5-12400F de bureau, 320 px, 60 s :
    torch:cpu   65.7 fps, 15.22 ms
    ov:cpu     141.4 fps,  7.07 ms
"""
import argparse
import json
import os
import platform
import statistics
import sys
import time
from datetime import datetime

# TLS is intercepted on this network, so Python's bundled roots reject the
# model download. truststore makes it use the OS trust store, the same fix as
# schannel for git and --system-certs for uv.
try:
    import truststore
    truststore.inject_into_ssl()
except ImportError:
    pass

RACINE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SORTIE = os.path.join(RACINE, 'data', 'bench')


def machine():
    infos = {'os': platform.platform(), 'python': platform.python_version(),
             'processeur': platform.processor(), 'coeurs': os.cpu_count()}
    try:
        import subprocess
        n = subprocess.run(['powershell', '-NoProfile', '-Command',
                            '(Get-CimInstance Win32_Processor).Name'],
                           capture_output=True, text=True, timeout=20).stdout.strip()
        if n:
            infos['processeur'] = n
    except Exception:
        pass
    return infos


def secteur():
    """A laptop on battery throttles: two runs only compare on the same source."""
    try:
        import subprocess
        r = subprocess.run(['powershell', '-NoProfile', '-Command',
                            '(Get-CimInstance Win32_Battery).BatteryStatus'],
                           capture_output=True, text=True, timeout=20).stdout.strip()
        return 'inconnu' if not r else ('oui' if r != '1' else 'non')
    except Exception:
        return 'inconnu'


def charger(nom, appareil, taille):
    """Return (model, device string for predict). torch:X runs the .pt file,
    ov:X the OpenVINO export, exported on first use."""
    from ultralytics import YOLO
    moteur, _, cible = appareil.partition(':')
    cible = cible or 'cpu'
    tache = 'depth' if '-depth' in nom else 'detect'
    if moteur != 'ov':
        return YOLO(nom), cible
    dossier = nom.replace('.pt', '_openvino_model')
    if not os.path.isdir(dossier):
        print(f'  export OpenVINO de {nom}...')
        YOLO(nom).export(format='openvino', imgsz=taille)
    # Ultralytics names the Intel GPU 'xpu'; 'gpu' is not mapped and silently
    # becomes AUTO, which is not a GPU measurement.
    return YOLO(dossier, task=tache), 'xpu' if cible == 'gpu' else cible


def en_fond(nom, appareil, taille, image, stop, compte):
    """Second model running flat out, to measure two loads sharing the chip."""
    m, dev = charger(nom, appareil, taille)
    m.predict(image, imgsz=taille, device=dev, verbose=False)
    compte['pret'] = True
    t0 = time.perf_counter()
    while not stop.is_set():
        m.predict(image, imgsz=taille, device=dev, verbose=False)
        compte['images'] += 1
    compte['fps'] = round(compte['images'] / (time.perf_counter() - t0), 1)


def mesurer(modele, image, appareil, duree, taille, tranche=30.0):
    """Run until `duree` elapses, timing each inference.

    Slices keep thermal behaviour visible: a chip that holds 40 fps for the
    first minute and 22 fps afterwards is a different proposition from one
    that holds 30 fps throughout, and an average hides exactly that.
    """
    for _ in range(5):                      # warm-up, excluded
        modele.predict(image, imgsz=taille, device=appareil, verbose=False)

    debut = time.perf_counter()
    temps, tranches, t_tranche = [], [], debut
    courant = []
    while time.perf_counter() - debut < duree:
        t0 = time.perf_counter()
        modele.predict(image, imgsz=taille, device=appareil, verbose=False)
        dt = (time.perf_counter() - t0) * 1000
        temps.append(dt)
        courant.append(dt)
        if time.perf_counter() - t_tranche >= tranche:
            tranches.append(round(1000 / statistics.median(courant), 1))
            courant, t_tranche = [], time.perf_counter()
    if courant:
        tranches.append(round(1000 / statistics.median(courant), 1))

    temps.sort()
    med = statistics.median(temps)
    return {'images': len(temps),
            'ms_median': round(med, 2),
            'ms_p95': round(temps[int(len(temps) * 0.95) - 1], 2),
            'fps_median': round(1000 / med, 1),
            'fps_par_tranche': tranches,
            # how much the end differs from the start: the throttling signal
            'perte_fin_pct': (round(100 * (tranches[0] - tranches[-1])
                                    / tranches[0], 1)
                              if len(tranches) > 1 and tranches[0] else 0.0)}


def main():
    p = argparse.ArgumentParser(description='Banc detection, duree d un vol')
    p.add_argument('--duree', type=float, default=180.0,
                   help='secondes par appareil (defaut 180, soit un vol)')
    p.add_argument('--taille', type=int, default=320)
    p.add_argument('--modele', default='yolo11n.pt',
                   help='yolo26n.pt, yolo26n-depth.pt... la tache se deduit du nom')
    p.add_argument('--appareils', default='torch:cpu,ov:cpu,ov:gpu,ov:npu',
                   help='liste separee par des virgules. torch:cpu lit le .pt,'
                        ' ov:cpu / ov:gpu / ov:npu lisent l export OpenVINO.'
                        ' Un appareil absent est signale et ignore.')
    p.add_argument('--avec', metavar='MODELE@APPAREIL',
                   help='second modele tournant en meme temps, ex.'
                        ' yolo26n-depth.pt@ov:gpu : la vraie charge d un vol')
    p.add_argument('--secteur', choices=('oui', 'non'),
                   help='alimentation, notee dans le resultat (detectee sinon)')
    a = p.parse_args()

    try:
        import threading
        import numpy as np
        import openvino
    except ImportError as e:
        print(f'[ERREUR] environnement incomplet : {e}')
        print('Voir les commandes en tete de ce fichier.')
        return 1

    infos = machine()
    infos['secteur'] = a.secteur or secteur()
    print(f"machine : {infos['processeur']}, {infos['coeurs']} coeurs logiques,"
          f" secteur : {infos['secteur']}")
    print(f"modele  : {a.modele} a {a.taille} px, {a.duree:.0f} s par appareil")
    if a.avec:
        print(f"en fond : {a.avec}")
    print()

    # A fixed synthetic frame: the point is the compute cost, and a real photo
    # would make the number depend on how many objects happen to be in it.
    image = np.random.randint(0, 255, (a.taille, a.taille, 3), dtype=np.uint8)
    presents = openvino.Core().available_devices
    resultats = {}

    for appareil in [d.strip() for d in a.appareils.split(',') if d.strip()]:
        print(f'--- {appareil} ---')
        stop, fond, compte = threading.Event(), None, {'images': 0}
        try:
            # OpenVINO silently falls back to CPU for a device the machine does
            # not have, which would pass off a CPU number as an NPU one.
            moteur, _, cible = appareil.partition(':')
            if moteur == 'ov' and (cible or 'cpu').upper() not in presents:
                print(f'  absent de cette machine (OpenVINO voit'
                      f' {", ".join(presents)}), ignore\n')
                resultats[appareil] = {'absent': presents}
                continue
            m, dev = charger(a.modele, appareil, a.taille)
            if a.avec:
                nom2, _, app2 = a.avec.partition('@')
                fond = threading.Thread(target=en_fond, daemon=True,
                                        args=(nom2, app2 or 'ov:cpu', a.taille,
                                              image, stop, compte))
                fond.start()
                while fond.is_alive() and not compte.get('pret'):
                    time.sleep(0.2)
            r = mesurer(m, image, dev, a.duree, a.taille)
            if fond:
                stop.set()
                fond.join()
                r['en_fond'] = {'modele': a.avec, 'fps': compte.get('fps')}
                print(f"  en fond {a.avec} : {compte.get('fps')} fps")
            if moteur == 'ov':
                # Read after the run: AUTO reports CPU while the target compiles.
                ex = m.predictor.model.backend.ov_compiled_model.get_property('EXECUTION_DEVICES')
                r['execute_sur'] = list(ex) if not isinstance(ex, str) else [ex]
                print(f"  execute sur : {', '.join(r['execute_sur'])}")
            resultats[appareil] = r
            print(f"  {r['fps_median']} fps median, {r['ms_median']} ms"
                  f"  (p95 {r['ms_p95']} ms, {r['images']} images)")
            print(f"  par tranche de 30 s : {r['fps_par_tranche']}")
            if r['perte_fin_pct'] > 10:
                print(f"  /!\\ ralentissement de {r['perte_fin_pct']}% sur la"
                      f" duree : la machine chauffe")
            elif len(r['fps_par_tranche']) > 1:
                print('  tenue stable sur la duree')
        except Exception as e:
            print(f'  indisponible : {type(e).__name__}: {e}')
            resultats[appareil] = {'erreur': f'{type(e).__name__}: {e}'}
        finally:
            stop.set()
        print()

    os.makedirs(SORTIE, exist_ok=True)
    nom = f"{datetime.now():%Y-%m-%d-%H%M}-bench.json"
    with open(os.path.join(SORTIE, nom), 'w', encoding='utf-8') as f:
        json.dump({'machine': infos, 'modele': a.modele, 'taille': a.taille,
                   'duree_s': a.duree, 'resultats': resultats}, f,
                  indent=2, ensure_ascii=False)
    print(f'-> {os.path.join(SORTIE, nom)}')

    # A detection has to fit in the frame budget alongside tracking and the
    # command, so the headline number is the budget left, not the fps.
    ok = [d for d, r in resultats.items() if 'ms_median' in r and r['ms_median'] < 50]
    if ok:
        print(f"\nTiennent sous 50 ms : {', '.join(ok)}")
    else:
        print('\nAucun appareil sous 50 ms : baisser la resolution,'
              ' detecter une image sur deux, ou quantifier en INT8.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
