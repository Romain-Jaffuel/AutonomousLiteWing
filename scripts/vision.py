#!/usr/bin/env python3
"""Passive vision: frames in, obstacles and a followed person out, no drone.

Runs in the vision environment (see bench_vision.py). The source is a webcam
index for now and the XIAO's MJPEG URL later: nothing else changes. The
command it would send is computed and logged, never sent: this process does
not talk to the drone.

    .venv-vision/Scripts/python.exe scripts/vision.py            webcam 0, Rerun
    .venv-vision/Scripts/python.exe scripts/vision.py --source http://192.168.43.50:81/stream
    ... --rerun non --apercu out.jpg --duree 30                  headless check

Touches (console) : c = choisir la personne la plus proche comme cible,
q = quitter.
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench_vision import charger  # noqa: E402
import mission  # noqa: E402

RACINE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SORTIE = os.path.join(RACINE, 'data', 'vision')
CALIB = os.path.join(RACINE, 'data', 'calib')
PERSONNE = 0                       # COCO class id
SECTEURS = ('gauche', 'centre', 'droite')


MUET_USB_S = 5.0
GRACE_USB_S = 25.0


class Source:
    """Keeps only the newest frame: dropping old ones beats falling behind."""

    def __init__(self, source, largeur, hauteur):
        src = int(source) if str(source).isdigit() else source
        self.cap, self.serie = None, None
        if str(src).upper().startswith('COM'):
            # The XIAO on its USB cable, frame by frame (firmware bench path).
            import serial
            try:
                self.serie = serial.Serial(src, 115200, timeout=1.0)
            except serial.SerialException as e:
                raise SystemExit(f'[ERREUR] {src} inaccessible : '
                                 + ('deja lu par un autre programme (un seul a la fois)'
                                    if 'denied' in str(e).lower() or 'refus' in str(e).lower()
                                    else 'camera debranchee ?'))
        else:
            self.cap = cv2.VideoCapture(src, cv2.CAP_DSHOW) if isinstance(src, int) \
                else cv2.VideoCapture(src)
            if isinstance(src, int):
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)
            if not self.cap.isOpened():
                raise RuntimeError(f'source {source} illisible')
        self.taille = (largeur, hauteur)
        # A recorded file has no pace of its own: read flat out and the whole
        # clip is consumed before the first inference returns. Play it at its
        # own rate and loop, so it stands in for a camera.
        self.periode = 0.0
        if self.cap is not None and not isinstance(src, int) \
                and not str(src).startswith('http'):
            f = self.cap.get(cv2.CAP_PROP_FPS)
            self.periode = 1.0 / f if 1.0 < f < 240.0 else 1.0 / 30.0
        self.image, self.pleine, self.t, self.n, self.recues = None, None, 0.0, 0, 0
        self.verrou = threading.Lock()
        self.actif = True
        # Camera's own health (/etat): temperature, signal, fps. Polled, not
        # per frame: it changes slowly and costs a round trip.
        self.etat_camera, self.t_etat = None, 0.0
        # Opening the port reboots the XIAO, which then spends ~16 s looking
        # for the drone's Wi-Fi before it answers: hence the grace period.
        self.t_ok = time.perf_counter() + GRACE_USB_S
        self.lecteur = threading.Thread(target=self._lire, daemon=True)
        self.lecteur.start()
        if str(src).startswith('http'):
            threading.Thread(target=self._sonder_http, args=(src,), daemon=True).start()

    def _sonder_http(self, url):
        import urllib.request
        hote = url.split('//')[1].split('/')[0].split(':')[0]
        while self.actif:
            try:
                with urllib.request.urlopen(f'http://{hote}/etat', timeout=1.5) as r:
                    self.etat_camera = json.loads(r.read())
            except (OSError, ValueError):
                self.etat_camera = None
            time.sleep(2.0)

    def _etat_serie(self):
        s = self.serie
        s.write(b'e')
        t = time.perf_counter()
        while time.perf_counter() - t < 1.0:
            l = s.readline()
            if l.startswith(b'ETAT'):
                self.etat_camera = json.loads(l[4:])
                self.etat_camera['mode'] = 'usb'
                return

    def _image_serie(self):
        """One frame over USB: ask with 'j', read 'JPG' + length + JPEG."""
        s = self.serie
        s.write(b'j')
        tampon = b''
        while not tampon.endswith(b'JPG'):           # skip boot or log text
            c = s.read(1)
            if not c:
                return False, None
            tampon = tampon[-2:] + c
        n = int.from_bytes(s.read(4), 'little')
        data = s.read(n) if 0 < n < 2_000_000 else b''
        if len(data) != n or not n:
            return False, None
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        return img is not None, img

    def _serie_robuste(self):
        """A USB write failed once mid-run and killed this thread silently,
        leaving the pipeline on a frozen frame. Reopen instead."""
        try:
            if time.perf_counter() - self.t_etat > 2.0:
                self.t_etat = time.perf_counter()
                self._etat_serie()
            ok, img = self._image_serie()
            if ok:
                self.t_ok = time.perf_counter()
            elif time.perf_counter() - self.t_ok > MUET_USB_S:
                # A camera that stops sending froze the HUD on its last frame;
                # reopening reboots it.
                raise OSError(f'aucune image depuis {MUET_USB_S:.0f} s')
            return ok, img
        except (ValueError, json.JSONDecodeError):
            return False, None
        except Exception as e:
            print(f'[camera] port serie : {e} -> reouverture')
            port = self.serie.port
            try:
                self.serie.close()
            except Exception:
                pass
            while self.actif:
                time.sleep(1.0)
                try:
                    import serial
                    self.serie = serial.Serial(port, 115200, timeout=1.0)
                    self.t_ok = time.perf_counter() + GRACE_USB_S
                    return False, None
                except Exception:
                    continue
            return False, None

    def _lire(self):
        echeance = time.perf_counter()
        while self.actif:
            if self.periode:
                echeance = max(echeance + self.periode, time.perf_counter())
                time.sleep(max(0.0, echeance - time.perf_counter()))
            ok, img = self._serie_robuste() if self.serie else self.cap.read()
            t = time.perf_counter()
            if not ok:
                if self.periode:                       # end of file: rewind
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                time.sleep(0.01)
                continue
            # Models work at the small size; the marker needs every pixel.
            pleine = img
            if img.shape[1::-1] != self.taille:
                img = cv2.resize(img, self.taille, interpolation=cv2.INTER_AREA)
            with self.verrou:
                self.image, self.pleine, self.t, self.n = img, pleine, t, self.n + 1
                self.recues += 1

    def derniere(self, pleine=False):
        with self.verrou:
            return (self.pleine if pleine else self.image), self.t, self.n

    def les_deux(self):
        """Working frame, full frame, time and number, all of one capture."""
        with self.verrou:
            return self.image, self.pleine, self.t, self.n

    def fermer(self):
        # Release only once the reader is out of read(): releasing under it
        # threw from inside OpenCV at every shutdown on the Wi-Fi stream.
        self.actif = False
        self.lecteur.join(timeout=2.0)
        if self.serie:
            self.serie.close()
        else:
            self.cap.release()


def secteurs(prof, seuil):
    """Nearest depth per vertical third, on the middle band of the image.

    The top is mostly ceiling and walls far away, the bottom the floor right
    under the camera; neither is an obstacle on the path. The 5th percentile,
    not the minimum, so a few bad pixels do not block a sector.
    """
    h, w = prof.shape
    bande = prof[int(h * 0.2):int(h * 0.8)]
    res = {}
    for i, nom in enumerate(SECTEURS):
        d = float(np.percentile(bande[:, i * w // 3:(i + 1) * w // 3], 5))
        res[nom] = {'m': round(d, 2), 'libre': d >= seuil}
    return res


def detections(det):
    """Everything recognised. Only people carry a track id worth following."""
    b = det.boxes
    if b is None or not len(b):
        return []
    ids = b.id.cpu().numpy() if b.id is not None else [-1] * len(b)
    return [{'id': int(tid), 'xyxy': xyxy, 'conf': float(conf),
             'classe': det.names[int(cls)], 'personne': int(cls) == PERSONNE}
            for xyxy, cls, tid, conf in zip(b.xyxy.cpu().numpy(), b.cls.cpu().numpy(),
                                             ids, b.conf.cpu().numpy())]


def distance_boite(prof, xyxy):
    """Median depth of the box's central part: the edges catch background."""
    x1, y1, x2, y2 = xyxy.astype(int)
    cx, cy, dx, dy = (x1 + x2) // 2, (y1 + y2) // 2, (x2 - x1) // 4, (y2 - y1) // 4
    zone = prof[max(cy - dy, 0):cy + dy + 1, max(cx - dx, 0):cx + dx + 1]
    return float(np.median(zone)) if zone.size else float('nan')


def etalonner_taille(vus, carte_brute, fy, taille, hauteur, echelle):
    """Depth scale from a standing person of known height.

    A body whose box touches neither the top nor the bottom of the frame
    spans fy * taille / z pixels, which gives z; the depth model gives the
    same body in its own units, and the ratio is the scale.
    """
    gens = [q for q in vus if q['personne']
            and q['xyxy'][1] > 2 and q['xyxy'][3] < hauteur - 2]
    if not gens:
        return echelle
    q = max(gens, key=lambda q: q['xyxy'][3] - q['xyxy'][1])
    z = fy * taille / float(q['xyxy'][3] - q['xyxy'][1])
    brute = distance_boite(carte_brute, q['xyxy'])
    if brute > 0.05 and 0.05 < z / brute < 20.0:
        echelle += 0.2 * (z / brute - echelle)
    return echelle


def touche():
    try:
        import msvcrt
        return msvcrt.getch().lower() if msvcrt.kbhit() else None
    except ImportError:
        return None


def apercu(img, prof, pers, cible_id, obst, etat, info):
    """Annotated frame plus colour depth, for a headless check or a README."""
    vue = img.copy()
    h, w = vue.shape[:2]
    for i, nom in enumerate(SECTEURS):
        c = (0, 160, 0) if obst[nom]['libre'] else (0, 0, 220)
        cv2.rectangle(vue, (i * w // 3, int(h * 0.2)), ((i + 1) * w // 3 - 1, int(h * 0.8)), c, 1)
        cv2.putText(vue, f"{obst[nom]['m']:.1f}m", (i * w // 3 + 4, int(h * 0.2) + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
    for p in pers:
        x1, y1, x2, y2 = p['xyxy'].astype(int)
        c = (0, 200, 255) if p['id'] == cible_id else (200, 200, 200)
        cv2.rectangle(vue, (x1, y1), (x2, y2), c, 2)
        cv2.putText(vue, f"#{p['id']} {p['m']:.1f}m", (x1, max(y1 - 4, 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
    cv2.putText(vue, f'{etat}  {info}', (4, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    p8 = cv2.normalize(prof, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    return np.hstack([vue, cv2.applyColorMap(255 - p8, cv2.COLORMAP_TURBO)])


def lire_optique(nom, largeur, hauteur):
    """Intrinsics from a calibration, or from the advertised field of view.

    The fallback is a guess: a centred, undistorted lens with the 65 degrees
    Seeed gives for the XIAO's sensor.
    """
    chemin = os.path.join(CALIB, f'{nom}.json')
    if os.path.exists(chemin):
        with open(chemin, encoding='utf-8') as f:
            c = json.load(f)
        # Calibrated at one resolution, used at another: intrinsics scale.
        K = np.array(c['K'], float)
        K[:2] *= largeur / c['largeur']
        print(f"optique : {chemin} (champ {c['champ_h']:.0f} deg, rms {c['rms']:.2f} px)")
        return K, np.array(c['dist'], float)
    f = largeur / 2 / np.tan(np.radians(65 / 2))
    print(f'optique : pas de calibration pour {nom}, champ de 65 deg suppose')
    return np.array([[f, 0, largeur / 2], [0, f, hauteur / 2], [0, 0, 1]]), np.zeros(5)


class Regle:
    """A printed marker of known size as a ruler for the depth model.

    The model's metres assume optics that are not ours, so its scale is off
    by a factor that depends on the camera. Where a marker is seen, its pose
    gives a true distance; the ratio to the model's depth at the same place
    is the scale, smoothed so one bad frame does not swing it.
    """

    def __init__(self, optique, cote, echelle=1.0, largeur=320):
        self.K, self.dist = optique
        self.largeur = largeur          # width the intrinsics were given for
        self.cote, self.echelle = cote, echelle
        self.det = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
            cv2.aruco.DetectorParameters())
        h = cote / 2
        self.objet = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)

    def mesurer(self, img, carte_brute):
        """[(corners in depth-map pixels, true distance m)], updating the scale.

        img may be larger than the depth map: at 320x240 a 15 cm marker is
        unreadable beyond about 60 cm with this lens, at 640x480 it holds to
        about 1.2 m. Intrinsics scale with the width, distortion does not.
        """
        coins, ids, _ = self.det.detectMarkers(img)
        K = self.K.copy()
        K[:2] *= img.shape[1] / self.largeur
        vers_carte = carte_brute.shape[1] / img.shape[1]
        vus = []
        for c in coins if ids is not None else []:
            c = c.reshape(4, 2)
            ok, _, t = cv2.solvePnP(self.objet, c, K, self.dist,
                                    flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            # z, along the optical axis, is what the depth map holds and sets
            # the scale; the straight-line distance is what a tape measures.
            # Off-centre they differ: 1.00 m at 20 deg reads 0.94 m in z.
            z = float(t[2, 0])
            portee = float(np.linalg.norm(t))
            if not np.isfinite(z):
                continue
            c = c * vers_carte
            masque = np.zeros(carte_brute.shape, np.uint8)
            cv2.fillConvexPoly(masque, c.astype(np.int32), 1)
            brute = float(np.median(carte_brute[masque > 0])) if masque.any() else 0.0
            if z > 0.1 and brute > 0.05 and 0.2 < z / brute < 5.0:
                self.echelle += 0.2 * (z / brute - self.echelle)
            vus.append((c, portee))
        return vus


def mires():
    """Chessboard and marker to print, or to show full screen on a phone."""
    os.makedirs(CALIB, exist_ok=True)
    case = 60
    damier = np.kron((np.indices((7, 10)).sum(0) % 2) * 255,
                     np.ones((case, case))).astype(np.uint8)
    damier = cv2.copyMakeBorder(damier, case, case, case, case, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(os.path.join(CALIB, 'echiquier_9x6.png'), damier)
    m = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 0, 400)
    m = cv2.copyMakeBorder(m, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(os.path.join(CALIB, 'marqueur_4x4_0.png'), m)
    print(f"-> {os.path.join(CALIB, 'echiquier_9x6.png')} : 9x6 coins interieurs,"
          f" mesurer une case (--case)")
    print(f"-> {os.path.join(CALIB, 'marqueur_4x4_0.png')} : imprimer en A4 plein cadre,"
          f" mesurer le carre noir (--marqueur, ~0.18)")
    return 0


def calibrer(a, largeur, hauteur, n=15, coins=(9, 6)):
    """Chessboard calibration at the working resolution.

    A view is kept only once the board has moved: fifteen copies of the same
    pose calibrate nothing.
    """
    objet = np.zeros((coins[0] * coins[1], 3), np.float32)
    objet[:, :2] = np.mgrid[0:coins[0], 0:coins[1]].T.reshape(-1, 2) * a.case
    src = Source(a.source, largeur, hauteur)
    vues, dernier, t_vue = [], None, 0.0
    print(f'calibration : montrer l echiquier sous {n} angles differents, q = quitter')
    try:
        while len(vues) < n:
            img, _, _ = src.derniere(pleine=True)
            if img is None:
                time.sleep(0.05)
                continue
            largeur, hauteur = img.shape[1], img.shape[0]
            gris = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ok, c = cv2.findChessboardCorners(gris, coins, cv2.CALIB_CB_FAST_CHECK)
            vue = img.copy()
            if ok:
                cv2.drawChessboardCorners(vue, coins, c, ok)
                bouge = dernier is None or np.abs(c - dernier).mean() > largeur * 0.05
                if bouge and time.perf_counter() - t_vue > 0.7:
                    c = cv2.cornerSubPix(gris, c, (5, 5), (-1, -1),
                                         (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
                    vues.append(c)
                    dernier, t_vue = c, time.perf_counter()
                    print(f'  vue {len(vues)}/{n}')
            cv2.putText(vue, f'{len(vues)}/{n}', (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.imshow('calibration', vue)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                return 1
    finally:
        src.fermer()
        cv2.destroyAllWindows()
    return enregistrer_optique(a.camera, [objet] * len(vues), vues, largeur, hauteur)


def enregistrer_optique(nom, objets, vues, largeur, hauteur):
    rms, K, dist, _, _ = cv2.calibrateCamera(objets, vues, (largeur, hauteur), None, None)
    champ = float(np.degrees(2 * np.arctan(largeur / 2 / K[0, 0])))
    os.makedirs(CALIB, exist_ok=True)
    chemin = os.path.join(CALIB, f'{nom}.json')
    with open(chemin, 'w', encoding='utf-8') as f:
        json.dump({'largeur': largeur, 'hauteur': hauteur, 'rms': rms, 'champ_h': champ,
                   'K': K.tolist(), 'dist': dist.ravel().tolist(),
                   'date': f'{datetime.now():%Y-%m-%d %H:%M}'}, f, indent=2)
    # Above about a pixel the corners were blurred or the board was not flat.
    print(f"-> {chemin} : rms {rms:.2f} px{' (bon)' if rms < 1 else ' (a refaire)'},"
          f' champ horizontal {champ:.1f} deg')
    return 0 if rms < 1 else 1


class Machine:
    """Health of the chain around the models: camera, link, laptop.

    Sampled once a second: per-frame values would only add noise.
    """

    def __init__(self, src):
        self.src, self.t, self.n0, self.vals = src, 0.0, src.recues, {}
        try:
            import psutil
            self.psutil = psutil
            psutil.cpu_percent(None)          # first call primes the counter
        except ImportError:
            self.psutil = None

    def mesures(self, t, traitees_fps):
        if t - self.t >= 1.0:
            recues = (self.src.recues - self.n0) / max(t - self.t, 1e-3) if self.t else 0.0
            self.t, self.n0 = t, self.src.recues
            cam = dict(self.src.etat_camera or {})
            # Over USB the board counts frames served, not a streaming fps.
            if cam.get('mode') == 'usb' and 'images_usb' in cam:
                prec = getattr(self, 'usb_prec', None)
                self.usb_prec = (cam['images_usb'], cam.get('uptime_s', 0))
                if prec and self.usb_prec[1] > prec[1]:
                    cam['fps'] = round((self.usb_prec[0] - prec[0]) / (self.usb_prec[1] - prec[1]), 1)
                else:
                    cam['fps'] = self.vals.get('cam_fps', '')
            v = {'recues_fps': round(recues, 1),
                 'pertes_pct': round(max(0.0, 100 * (1 - traitees_fps / recues)), 0)
                 if recues else '',
                 'temp_c': cam.get('temperature_c', ''), 'rssi_dbm': cam.get('rssi', ''),
                 'cam_fps': cam.get('fps', ''), 'lien': cam.get('mode', ''),
                 'cpu_pct': '', 'pc_batterie': ''}
            if self.psutil:
                v['cpu_pct'] = round(self.psutil.cpu_percent(None))
                b = self.psutil.sensors_battery()
                if b:
                    v['pc_batterie'] = f"{'secteur' if b.power_plugged else 'batterie'} {b.percent:.0f}%"
            self.vals = v
        return self.vals


def disposition(rr, largeur, hauteur, seuil):
    """Camera on the left, status and three curves on the right. Rerun's own
    look; axes scale themselves over a rolling 20 s window."""
    import rerun.blueprint as rrb
    fenetre = rrb.VisibleTimeRange(
        't', start=rrb.TimeRangeBoundary.cursor_relative(seconds=-20),
        end=rrb.TimeRangeBoundary.cursor_relative())
    # Video on three quarters of the width, its readings burnt into the frame
    # like an analog FPV OSD; status and curves in the narrow column.
    rr.send_blueprint(rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial2DView(origin='camera/image', name='Camera'),
            rrb.Vertical(
                rrb.TextDocumentView(origin='etat', name='Status'),
                rrb.TimeSeriesView(origin='plots/obstacle', name='Obstacle distance (m)',
                                   time_ranges=fenetre),
                rrb.TimeSeriesView(origin='plots/person', name='Person distance (m)',
                                   time_ranges=fenetre),
                rrb.TimeSeriesView(origin='plots/performance', name='Performance',
                                   time_ranges=fenetre),
                row_shares=[0.7, 1, 1, 1]),
            column_shares=[3, 1]),
        rrb.TimePanel(state='collapsed'),
        collapse_panels=True))
    for chemin, nom in SERIES.items():
        rr.log(chemin, rr.SeriesLines(names=nom), static=True)


SERIES = {'plots/obstacle/left': 'Left', 'plots/obstacle/center': 'Center',
          'plots/obstacle/right': 'Right', 'plots/obstacle/stop': 'Stop threshold',
          'plots/person/nearest': 'Nearest person', 'plots/person/target': 'Target',
          'plots/performance/fps': 'FPS', 'plots/performance/processing': 'Processing time (ms)',
          'plots/performance/latency': 'Frame latency (ms)'}
ETATS = {'SUIVRE': 'FOLLOW', 'TOURNER': 'TURN', 'HOLD': 'HOLD'}

class Telemetrie:
    """Position-module readings from `lw.py telemetrie`, over local UDP: this
    environment has no cflib, and only one process may hold the drone."""

    def __init__(self, port=5601):
        import socket
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('127.0.0.1', port))
        self.s.settimeout(0.5)
        self.dernier = {}
        threading.Thread(target=self._lire, daemon=True).start()

    def _lire(self):
        while True:
            try:
                self.dernier = json.loads(self.s.recv(4096))
            except (OSError, ValueError):
                continue

    def etat(self):
        """The latest readings, or None once they are over a second old."""
        d = self.dernier
        return d if d and time.time() - d.get('t', 0) < 1.0 else None


BLANC, NOIR, ROUGE = (255, 255, 255), (0, 0, 0), (40, 40, 235)   # BGR


# Roboto variable (Google Fonts, OFL): the width axis is what the
# reference's typography needs, and it is versioned so both machines
# have it. Without it the HUD falls back to Hershey and says so.
POLICE = os.path.join(RACINE, 'data', 'polices', 'Roboto-variable.ttf')
LARGEUR_HUD = 960           # the HUD is drawn at this width, whatever arrives
CELLULES = 38               # the grid the reference's sizes refer to
DEBUT = time.time()


class Typo:
    """Roboto through Pillow, each glyph rasterised once then blitted.

    cv2.putText draws only the Hershey strokes, which look nothing like the
    reference. Rendering strings with Pillow on every frame costs too much, so
    a glyph is rasterised once per style and kept as an alpha tile; a line is
    then a few array blends. Every cell has the same pitch, so columns line up
    the way they do in the reference.
    """

    def __init__(self, chemin, largeur):
        self.chemin, self.cache = chemin, {}
        self.cellule = largeur / CELLULES
        self.dispo = os.path.exists(chemin)
        if not self.dispo:
            print(f'[AVERTISSEMENT] police absente ({chemin}), HUD en Hershey')

    def _tuile(self, car, px, graisse, large, pas):
        """Alpha tile and advance. Digits and the characters that appear
        inside numbers get a fixed cell, so a value does not jitter sideways
        as it changes; letters keep their natural advance, because giving a
        full cell to every one of them spreads words out unreadably."""
        cle = (car, px, graisse, large, round(pas, 1))
        if cle not in self.cache:
            from PIL import Image, ImageDraw, ImageFont
            f = ImageFont.truetype(self.chemin, px)
            try:
                f.set_variation_by_axes([graisse, large])   # ordre : poids, largeur
            except Exception:
                pass
            dim = ImageDraw.Draw(Image.new('L', (1, 1)))
            # Every digit gets the width of a zero, so a changing value does
            # not shuffle sideways. The grid cell itself is far wider than a
            # glyph and spaced numbers out until a decimal point read as a
            # middle dot, so the font's own advance is what is used.
            avance = max(px * 0.22, dim.textlength(
                '0' if car.isdigit() else car, font=f))
            # Every glyph on the font's own baseline. Centring each one inside
            # its tile put the ink of a period and a minus sign at mid-height,
            # so 3.92 read as 3·92 and -8 as a superscript.
            montee, descente = f.getmetrics()
            w = max(1, int(round(avance)))
            h = max(1, montee + descente)
            im = Image.new('L', (w, h), 0)
            ImageDraw.Draw(im).text((0, 0), car, font=f, fill=255)
            self.cache[cle] = (np.asarray(im, dtype=np.float32) / 255.0, avance)
        return self.cache[cle]

    def _poser(self, img, a, x, y, couleur):
        h, w = a.shape
        x, y = int(round(x)), int(round(y))
        x0, y0 = max(0, x), max(0, y)
        x1, y1 = min(img.shape[1], x + w), min(img.shape[0], y + h)
        if x1 <= x0 or y1 <= y0:
            return
        sa = a[y0 - y:y1 - y, x0 - x:x1 - x][..., None]
        z = img[y0:y1, x0:x1]
        z[:] = (z * (1 - sa) + np.array(couleur, np.float32) * sa).astype(np.uint8)

    def mesure(self, texte, taille=1.0, graisse=500, large=87):
        px = max(8, int(round(self.cellule * 1.35 * taille)))
        pas = self.cellule * taille
        if not self.dispo:
            return len(texte) * pas * 0.6
        return sum(pas * 0.45 if c == ' ' else
                   self._tuile(c, px, graisse, large, pas)[1] for c in texte)

    def hauteur(self, taille=1.0):
        return self.cellule * 1.35 * taille

    def ecrire(self, img, texte, x, y, taille=1.0, couleur=None, graisse=500,
               large=87, ancre='g'):
        """One line. x, y is its top-left corner; ancre 'd' puts x at the right
        edge, 'c' centres on x. Returns the width drawn."""
        couleur = BLANC if couleur is None else couleur
        px = max(8, int(round(self.cellule * 1.35 * taille)))
        pas = self.cellule * taille
        large_totale = self.mesure(texte, taille, graisse, large)
        if ancre == 'd':
            x -= large_totale
        elif ancre == 'c':
            x -= large_totale / 2
        if not self.dispo:
            cv2.putText(img, texte, (int(x), int(y + px)), cv2.FONT_HERSHEY_SIMPLEX,
                        px / 32.0, couleur, max(1, px // 16), cv2.LINE_AA)
            return large_totale
        ombre = max(1, round(px * 0.06))
        for car in texte:
            if car == ' ':
                x += pas * 0.45
                continue
            a, avance = self._tuile(car, px, graisse, large, pas)
            # Drop shadow down-right, not an outline: that is what the
            # reference does, and an outline eats the thin strokes.
            self._poser(img, a, x + ombre, y + ombre, (12, 12, 12))
            self._poser(img, a, x, y, couleur)
            x += avance
        return large_totale


TYPO = None


def barres(img, x, y, h, n, total=4, couleur=None):
    """Signal bars, the reference's way of showing a link at a glance."""
    couleur = BLANC if couleur is None else couleur
    l = max(2, int(h / 5))
    for i in range(total):
        ht = int(h * (i + 1) / total)
        p1 = (int(x + i * l * 1.8), int(y + h - ht))
        p2 = (int(x + i * l * 1.8 + l), int(y + h))
        cv2.rectangle(img, p1, p2, (12, 12, 12), -1, cv2.LINE_AA)
        if i < n:
            cv2.rectangle(img, p1, p2, couleur, -1, cv2.LINE_AA)
        else:
            cv2.rectangle(img, p1, p2, couleur, 1, cv2.LINE_AA)
    return x + total * l * 1.8


def _lu(d, cle):
    """A reading, or None when it is missing. Never the last known value: a
    stale number on a HUD is worse than no number."""
    x = (d or {}).get(cle)
    return x if isinstance(x, (int, float)) else None


def _txt(d, cle, fmt):
    """A reading formatted, or `--`. Pairs with _lu for one-line fields."""
    x = _lu(d, cle)
    return fmt.format(x) if x is not None else '--'


def osd(img, vus, cible_id, obst, marques, ligne, tele=None, base=320):
    """The readings burnt into the frame, laid out like the reference.

    The brief's positions are kept; the corners and borders, left empty by the
    reference, carry the rest of what is measured. Only measured things are
    here: current, mAh, pack voltage, transmit power, GPS altitude and
    magnetic heading have no sensor on this drone and are deliberately absent.
    A missing or stale value prints `--`, never the last one known.
    """
    global TYPO
    vue = img.copy()
    if vue.shape[1] < LARGEUR_HUD:
        # The typography needs the room, whatever size detection runs at.
        h0 = int(round(vue.shape[0] * LARGEUR_HUD / vue.shape[1]))
        vue = cv2.resize(vue, (LARGEUR_HUD, h0), interpolation=cv2.INTER_LINEAR)
    h, w = vue.shape[:2]
    if TYPO is None or abs(TYPO.cellule - w / CELLULES) > 0.5:
        TYPO = Typo(POLICE, w)
    t = TYPO
    k = w / base                        # detections arrive in base-wide coords
    cell = t.cellule
    mx, my = 0.022 * w, 0.028 * h       # margin off the edges
    lh = t.hauteur(0.8)

    # --- detections and markers -------------------------------------------
    for q in vus:
        x1, y1, x2, y2 = (q['xyxy'] * k).astype(int)
        cible = q['personne'] and q['id'] == cible_id
        cv2.rectangle(vue, (x1, y1), (x2, y2), NOIR, (3 if cible else 1) + 2, cv2.LINE_AA)
        cv2.rectangle(vue, (x1, y1), (x2, y2), BLANC, 3 if cible else 1, cv2.LINE_AA)
        t.ecrire(vue, f"{'TGT' if cible else q['classe'].upper()} {q['m']:.1f}M",
                 x1 + 2, max(y1 - lh * 0.8, 0), 0.5)
    for c4, z in marques:
        pts = (c4 * k).astype(np.int32)
        cv2.polylines(vue, [pts], True, BLANC, 2, cv2.LINE_AA)
        t.ecrire(vue, f'ARUCO {z:.2f}M', pts[:, 0].min(), pts[:, 1].max(), 0.5)

    # === the reference's layout ===========================================
    perte, rssi = _lu(ligne, 'pertes_pct'), _lu(ligne, 'rssi_dbm')
    images = 100 - perte if perte is not None else None
    # -50 dBm or better is four bars, -90 or worse none.
    n = 0 if rssi is None else max(0, min(4, int((rssi + 90) / 10)))
    barres(vue, 0.31 * w - cell * 4.2, 0.11 * h, lh * 0.85, n)
    t.ecrire(vue, f'RSSI:{images:.0f}%' if images is not None else 'RSSI:--',
             0.31 * w, 0.11 * h, 0.8)

    lien = _lu(tele, 'lien_pct')
    nl = 0 if lien is None else max(0, min(4, int(lien / 25 + 0.5)))
    coul = BLANC if lien is not None and lien >= 50 else ROUGE
    barres(vue, 0.31 * w - cell * 4.2, 0.16 * h, lh * 0.85, nl, couleur=coul)
    t.ecrire(vue, f'LINK:{lien:.0f}%' if lien is not None else 'LINK:--',
             0.31 * w, 0.16 * h, 0.8, coul)

    temp = _lu(ligne, 'temp_c')
    chaud = temp is not None and temp >= 75
    t.ecrire(vue, f'{temp:.0f}C' if temp is not None else '--C',
             0.32 * w, 0.21 * h, 0.9, ROUGE if chaud else BLANC)
    x = t.ecrire(vue, f"{ligne.get('fps', '--')}", 0.52 * w, 0.21 * h, 0.9)
    t.ecrire(vue, 'FPS', 0.52 * w + x + cell * 0.3, 0.21 * h + lh * 0.35, 0.55)

    if not obst['centre']['libre']:
        t.ecrire(vue, 'OBSTACLE', 0.13 * w, 0.21 * h, 0.85, ROUGE,
                 graisse=800, large=80)

    vbat, niveau = _lu(tele, 'pm.vbat'), _lu(tele, 'pm.batteryLevel')
    bas = vbat is not None and vbat < 3.4
    t.ecrire(vue, f'{vbat:.2f}V' if vbat is not None else '--V',
             0.70 * w, 0.11 * h, 0.95, ROUGE if bas else BLANC, graisse=700)
    t.ecrire(vue, f'{niveau:.0f}%' if niveau is not None else '--%',
             0.70 * w, 0.17 * h, 0.9, ROUGE if bas else BLANC)

    # Heading ruler. No compass on this drone, so the scale is degrees since
    # power-on: labelling it N/E/S/W would claim a heading it does not know.
    yaw = _lu(tele, 'stabilizer.yaw')
    xr0, xr1, yr = 0.37 * w, 0.64 * w, 0.26 * h
    cxr = (xr0 + xr1) / 2
    for ep, c in ((3, NOIR), (1, BLANC)):
        cv2.line(vue, (int(xr0), int(yr + cell)), (int(xr1), int(yr + cell)),
                 c, ep, cv2.LINE_AA)
    if yaw is None:
        t.ecrire(vue, 'YAW --', cxr, yr - cell * 0.1, 0.6, ancre='c')
    else:
        for d in range(-60, 61, 15):
            xx = cxr + (d / 60.0) * (xr1 - xr0) / 2
            haut = cell * (0.45 if d % 45 else 0.85)
            for ep, c in ((3, NOIR), (1, BLANC)):
                cv2.line(vue, (int(xx), int(yr + cell)),
                         (int(xx), int(yr + cell - haut)), c, ep, cv2.LINE_AA)
            if d % 45 == 0:
                t.ecrire(vue, f'{yaw + d:+.0f}', xx, yr + cell * 1.15, 0.5, ancre='c')
        for ep, c in ((4, NOIR), (2, BLANC)):
            cv2.line(vue, (int(cxr), int(yr + cell * 1.1)),
                     (int(cxr), int(yr + cell * 0.1)), c, ep, cv2.LINE_AA)

    # Chronometer.
    s = int(time.time() - DEBUT)
    t.ecrire(vue, f'{s // 60:02d}:{s % 60:02d}', 0.81 * w, 0.38 * h, 0.9,
             graisse=700)

    # Artificial horizon and reticle, the only things in the middle.
    roll, pitch = _lu(tele, 'stabilizer.roll'), _lu(tele, 'stabilizer.pitch')
    cx, cy = w // 2, h // 2
    if roll is not None and pitch is not None:
        rad = math.radians(roll)
        dy = pitch / 45.0 * h * 0.25
        ux, uy = math.cos(rad), math.sin(rad)
        trou, lng = cell * 1.4, cell * 5.0
        for sens in (-1, 1):
            a = (int(cx + sens * trou * ux), int(cy + dy + sens * trou * uy))
            b = (int(cx + sens * lng * ux), int(cy + dy + sens * lng * uy))
            for ep, c in ((5, NOIR), (2, BLANC)):
                cv2.line(vue, a, b, c, ep, cv2.LINE_AA)
    r = int(cell * 0.55)
    for a, b in (((cx - r, cy), (cx + r, cy)), ((cx, cy - r), (cx, cy + r))):
        for ep, c in ((5, NOIR), (2, BLANC)):
            cv2.line(vue, a, b, c, ep, cv2.LINE_AA)

    mode = ETATS.get(ligne.get('etat', ''), ligne.get('etat', '--'))
    x = t.ecrire(vue, mode, 0.28 * w, 0.70 * h, 0.9, graisse=700)
    sq = _lu(tele, 'motion.squal')
    t.ecrire(vue, 'POS', 0.28 * w + x + cell * 0.6, 0.70 * h, 0.9,
             BLANC if sq is not None and sq > 30 else ROUGE)

    vx, vy = _lu(tele, 'stateEstimate.vx'), _lu(tele, 'stateEstimate.vy')
    vit = math.hypot(vx, vy) if vx is not None and vy is not None else None
    x = t.ecrire(vue, f'{vit:.1f}' if vit is not None else '--',
                 0.55 * w, 0.70 * h, 0.95, graisse=700)
    t.ecrire(vue, 'M/S', 0.55 * w + x + cell * 0.3, 0.70 * h + lh * 0.35, 0.55)

    zr = _lu(tele, 'range.zrange')
    x = t.ecrire(vue, f'{zr / 1000:.2f}' if zr is not None else '--',
                 0.74 * w, 0.67 * h, 0.95, graisse=700)
    t.ecrire(vue, 'M', 0.74 * w + x + cell * 0.3, 0.67 * h + lh * 0.35, 0.55)

    mot = [_lu(tele, f'motor.m{i}') for i in (1, 2, 3, 4)]
    pct = (sum(mot) / 4 / 65535 * 100) if all(m is not None for m in mot) else None
    x = t.ecrire(vue, f'{pct:.0f}%' if pct is not None else '--%',
                 0.74 * w, 0.79 * h, 0.95, graisse=700)
    t.ecrire(vue, 'MOTORS', 0.74 * w + x + cell * 0.3, 0.79 * h + lh * 0.35, 0.55)

    # === the corners and borders the reference leaves empty ===============
    # Top left: the vision side's own cost, which nothing else shows.
    t.ecrire(vue, f"CPU {_txt(ligne, 'cpu_pct', '{:.0f}%')}", mx, my, 0.7)
    t.ecrire(vue, f"PROC {_txt(ligne, 'traitement_ms', '{:.0f}MS')}",
             mx, my + lh * 1.2, 0.7)
    t.ecrire(vue, f"LAT {_txt(ligne, 'age_ms', '{:.0f}MS')}",
             mx, my + lh * 2.4, 0.7)

    # Top right: attitude in figures, which the horizon only shows roughly.
    t.ecrire(vue, f"ROLL {_txt(tele, 'stabilizer.roll', '{:+.0f}')}",
             w - mx, my, 0.7, ancre='d')
    t.ecrire(vue, f"PITCH {_txt(tele, 'stabilizer.pitch', '{:+.0f}')}",
             w - mx, my + lh * 1.2, 0.7, ancre='d')

    # Left border, lower: where the filter thinks it is, and the raw flow it
    # is fed - the two numbers this whole project turns on.
    yb = h - my - lh
    t.ecrire(vue, f"X {_txt(tele, 'stateEstimate.x', '{:+.2f}')}"
                  f"  Y {_txt(tele, 'stateEstimate.y', '{:+.2f}')}",
             mx, yb - lh * 2.4, 0.7)
    t.ecrire(vue, f"FLOW {_txt(tele, 'motion.deltaX', '{:+.0f}')}"
                  f" {_txt(tele, 'motion.deltaY', '{:+.0f}')}"
                  f"  SQ {_txt(tele, 'motion.squal', '{:.0f}')}",
             mx, yb - lh * 1.2, 0.7)

    # Right border, lower: estimated height against the rangefinder, so a
    # filter drifting away from the sensor is visible at a glance.
    ze = _lu(tele, 'stateEstimate.z')
    t.ecrire(vue, f"EST Z {ze:.2f}M" if ze is not None else 'EST Z --',
             w - mx, yb - lh * 2.4, 0.7,
             ROUGE if ze is not None and zr is not None
             and abs(ze - zr / 1000) > 0.05 else BLANC, ancre='d')
    t.ecrire(vue, f"TGT {_txt(ligne, 'cible_m', '{:.1f}M')}",
             w - mx, yb - lh * 1.2, 0.7, ancre='d')

    # Bottom border, centred: what the camera sees ahead.
    morceaux = [(f"{l} {obst[n]['m']:.1f}", obst[n]['libre'])
                for n, l in zip(SECTEURS, 'LCR')]
    total = sum(t.mesure(m, 0.8) for m, _ in morceaux) + cell * 4
    x = cx - total / 2
    t.ecrire(vue, 'CAM DIST', mx, yb, 0.7)
    for texte, libre in morceaux:
        x += t.ecrire(vue, texte, x, yb, 0.8, BLANC if libre else ROUGE)
        x += cell * 2
    return vue


def montrer(rr, t, img, carte, vus, cible_id, obst, marques, ligne, seuil, tele=None,
            base=320):
    rr.set_time('t', duration=t)
    # JPEG: raw frames came to 12 MB/s.
    rr.log('camera/image', rr.Image(osd(img, vus, cible_id, obst, marques, ligne, tele, base),
                                    color_model='BGR').compress(jpeg_quality=85))

    for n, cote in zip(SECTEURS, ('left', 'center', 'right')):
        rr.log(f'plots/obstacle/{cote}', rr.Scalars(obst[n]['m']))
    rr.log('plots/obstacle/stop', rr.Scalars(seuil))
    # NaN when nobody is seen breaks the line instead of drawing a straight
    # segment across seconds with no reading.
    gens = [q['m'] for q in vus if q['personne']]
    rr.log('plots/person/nearest', rr.Scalars(min(gens) if gens else float('nan')))
    rr.log('plots/person/target',
           rr.Scalars(ligne['cible_m'] if ligne['cible'] != '' else float('nan')))
    rr.log('plots/performance/fps', rr.Scalars(ligne['fps']))
    rr.log('plots/performance/processing', rr.Scalars(ligne['traitement_ms']))
    rr.log('plots/performance/latency', rr.Scalars(ligne['age_ms']))

    def v(cle, fmt='{}'):
        x = ligne.get(cle, '')
        return fmt.format(x) if x != '' else '-'

    cible = f"{ligne['cible_m']:.2f} m" if ligne['cible'] != '' else 'none (press C)'
    rr.log('etat', rr.TextDocument(
        f"**{ETATS.get(ligne['etat'], ligne['etat'])}** · forward {ligne['avance']:+.2f} m/s"
        f" · yaw rate {ligne['lacet']:+.0f} °/s\n\n"
        f"Target {cible} · obstacles L {obst['gauche']['m']:.2f} / C {obst['centre']['m']:.2f}"
        f" / R {obst['droite']['m']:.2f} m\n\n"
        f"Camera {v('temp_c', '{:.1f} °C')} · {v('rssi_dbm', '{} dBm')}"
        f" · {ligne['fps']} FPS · {ligne['traitement_ms']:.0f} ms · CPU {v('cpu_pct', '{} %')}",
        media_type=rr.MediaType.MARKDOWN))


def rapport(dossier, seuil):
    """The curves, after the fact: obstacles, target, timing, scale."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    with open(os.path.join(dossier, 'vision.csv'), encoding='utf-8') as f:
        L = list(csv.DictReader(f))
    if len(L) < 2:
        return

    def col(k):
        return [float(r[k]) if r[k] != '' else np.nan for r in L]

    t = col('t_s')
    fig, ax = plt.subplots(5, 1, figsize=(9, 11), sharex=True)
    # Heat builds over minutes: the one camera value worth a curve afterwards.
    ax[4].plot(t, col('temp_c'), color='C3')
    ax[4].axhline(75, color='r', ls='--', lw=1)
    ax[4].set_ylabel('camera (C)')
    for n in SECTEURS:
        ax[0].plot(t, col(f'{n}_m'), label=n, lw=1)
    ax[0].axhline(seuil, color='r', ls='--', lw=1, label='seuil')
    ax[0].set_ylabel('obstacle (m)')
    ax[0].legend(loc='upper right', fontsize=8)
    ax[1].plot(t, col('cible_m'), color='C1')
    ax[1].set_ylabel('cible (m)')
    ax[2].plot(t, col('traitement_ms'), lw=1, label='traitement')
    ax[2].plot(t, col('age_ms'), lw=1, label='age image')
    ax[2].set_ylabel('ms')
    ax[2].legend(loc='upper right', fontsize=8)
    ax[3].plot(t, col('echelle'), color='C2')
    ax[3].set_ylabel('echelle')
    ax[4].set_xlabel('t (s)')
    for x in ax:
        x.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(dossier, 'rapport.png'), dpi=80)
    plt.close(fig)
    print(f"rapport -> {os.path.join(dossier, 'rapport.png')}")


def main():
    p = argparse.ArgumentParser(description='Vision passive, sans drone')
    p.add_argument('--source', default='0', help='index webcam ou URL MJPEG')
    p.add_argument('--resolution', default='320x240', help='celle de la XIAO')
    p.add_argument('--detecteur', default='yolo26n.pt@ov:gpu')
    p.add_argument('--profondeur', default='yolo26n-depth.pt@ov:npu')
    p.add_argument('--seuil', type=float, default=0.8, help='m, obstacle en deca')
    p.add_argument('--suivi', type=float, default=1.5, help='m, distance a la cible')
    p.add_argument('--echelle', type=float, default=1.0,
                   help='facteur sur la profondeur : la metrique du modele suppose'
                        ' une optique qui n est pas la notre, a etalonner')
    p.add_argument('--camera', default='webcam', help='nom de la calibration (data/calib/)')
    p.add_argument('--marqueur', type=float, default=0.15,
                   help='m, cote du carre noir du marqueur ArUco qui etalonne l echelle'
                        ' ; 0 = aucun. 18 cm (A4) porte a 2,5 m en 320x240, 10 cm a 1 m')
    p.add_argument('--calibrer', action='store_true',
                   help='calibrer l optique a l echiquier, puis quitter')
    p.add_argument('--case', type=float, default=0.025, help='m, cote d une case')
    p.add_argument('--mires', action='store_true',
                   help='ecrire l echiquier et le marqueur a imprimer, puis quitter')
    p.add_argument('--duree', type=float, default=0, help='s, 0 = jusqu a q')
    p.add_argument('--rerun', default='spawn', help='spawn, non, ou fichier .rrd')
    p.add_argument('--apercu', help='ecrit l image annotee chaque seconde')
    p.add_argument('--captures', help='dossier ou ecrire le HUD toutes les 2 s')
    p.add_argument('--taille', type=float, default=0,
                   help='m, taille de la personne filmee, etalonne la distance ; 0 = non')
    p.add_argument('--mission', default=f'127.0.0.1:{mission.PORT_VISION}',
                   help='HOTE:PORT ou envoyer chaque observation (mission.py --direct), ou non')
    a = p.parse_args()

    largeur, hauteur = map(int, a.resolution.lower().split('x'))
    if a.mires:
        return mires()
    if a.calibrer:
        return calibrer(a, largeur, hauteur)
    reglages = mission.Reglages(seuil=a.seuil, suivi=a.suivi)
    optique = lire_optique(a.camera, largeur, hauteur)
    regle = Regle(optique, a.marqueur, a.echelle, largeur) if a.marqueur else None
    modeles = {}
    for cle, spec in (('det', a.detecteur), ('prof', a.profondeur)):
        nom, _, app = spec.partition('@')
        modeles[cle] = charger(nom, app or 'ov:cpu', max(largeur, hauteur))
    (det, dev_det), (prof, dev_prof) = modeles['det'], modeles['prof']
    taille = max(largeur, hauteur)
    # Compile both before the clock starts: the first call takes seconds.
    vide = np.zeros((hauteur, largeur, 3), np.uint8)
    det.track(vide, imgsz=taille, device=dev_det, persist=True,
              tracker='botsort.yaml', verbose=False)
    prof.predict(vide, imgsz=taille, device=dev_prof, verbose=False)

    rr = None
    if a.rerun != 'non':
        import rerun as rr
        rr.init('litewing_vision')
        if a.rerun == 'spawn':
            # The viewer sits next to this interpreter, not on PATH unless
            # the environment is activated.
            exe = os.path.join(os.path.dirname(sys.executable), 'rerun.exe')
            rr.spawn(executable_path=exe if os.path.exists(exe) else None)
        else:
            rr.save(a.rerun)
        disposition(rr, largeur, hauteur, a.seuil)

    dossier = os.path.join(SORTIE, f'{datetime.now():%Y-%m-%d_%H%M%S}')
    os.makedirs(dossier, exist_ok=True)
    journal = open(os.path.join(dossier, 'vision.csv'), 'w', newline='', encoding='utf-8')
    champs = ['t_s', 'image', 'age_ms', 'traitement_ms', 'fps', 'recues_fps', 'pertes_pct',
              'echelle', 'marqueur_m',
              'gauche_m', 'centre_m', 'droite_m', 'cible', 'cible_m', 'cible_ecart_x',
              'etat', 'avance', 'lacet', 'objets', 'personnes',
              'temp_c', 'rssi_dbm', 'cam_fps', 'lien', 'cpu_pct', 'pc_batterie']
    ecr = csv.DictWriter(journal, fieldnames=champs)
    ecr.writeheader()

    src = Source(a.source, largeur, hauteur)
    print(f'vision : {a.source} en {a.resolution}, detecteur {a.detecteur},'
          f' profondeur {a.profondeur}')
    print(f'journal : {dossier}')
    print('c = choisir la cible, q = quitter')

    envoi = None
    if a.mission != 'non':
        import socket
        hote, _, port = a.mission.partition(':')
        envoi = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (hote, int(port)))

    pool = ThreadPoolExecutor(2)       # detector and depth on different chips
    t0 = time.perf_counter()
    dernier_n, cible_id, cadence, t_apercu = 0, None, [], 0.0
    t_capture, n_capture = 0.0, 0
    if a.captures:
        os.makedirs(a.captures, exist_ok=True)
    pc = Machine(src)
    tele = Telemetrie()
    try:
        while True:
            k = touche()
            if k == b'q' or (a.duree and time.perf_counter() - t0 > a.duree):
                break
            img, pleine, t_img, n = src.les_deux()
            if img is None or n == dernier_n:
                time.sleep(0.002)
                continue
            dernier_n = n
            debut = time.perf_counter()
            f_det = pool.submit(det.track, img, imgsz=taille, device=dev_det,
                                persist=True, tracker='botsort.yaml', verbose=False)
            f_prof = pool.submit(prof.predict, img, imgsz=taille, device=dev_prof, verbose=False)
            r_det, r_prof = f_det.result()[0], f_prof.result()[0]
            carte = r_prof.depth.data.cpu().numpy() if hasattr(r_prof.depth.data, 'cpu') \
                else np.asarray(r_prof.depth.data)
            marques = regle.mesurer(pleine, carte) if regle else []
            vus = detections(r_det)
            if a.taille:
                ech = etalonner_taille(vus, carte, optique[0][1, 1], a.taille,
                                       img.shape[0], regle.echelle if regle else a.echelle)
                if regle:
                    regle.echelle = ech
                else:
                    a.echelle = ech
            carte = carte * (regle.echelle if regle else a.echelle)

            obst = secteurs(carte, a.seuil)
            for q in vus:
                q['m'] = distance_boite(carte, q['xyxy'])
            pers = [q for q in vus if q['personne'] and q['id'] >= 0]
            if k == b'c' and pers:
                cible_id = min(pers, key=lambda q: q['m'])['id']
                print(f'cible : #{cible_id}')
            cible = next((q for q in pers if q['id'] == cible_id), None)
            if cible:
                cx = (cible['xyxy'][0] + cible['xyxy'][2]) / 2
                cible['ecart_x'] = cx / largeur - 0.5      # -0.5 left .. +0.5 right
            etat, avance, lacet = mission.decider({'obstacles': obst, 'cible': cible}, reglages)
            if envoi:
                # Capture time on the wall clock, so the mission can age it.
                obs = {'t': time.time() - (time.perf_counter() - t_img), 'obstacles': obst,
                       'cible': {'m': float(cible['m']), 'ecart_x': float(cible['ecart_x'])}
                       if cible else None}
                envoi[0].sendto(json.dumps(obs).encode(), envoi[1])

            fin = time.perf_counter()
            cadence = [t for t in cadence if fin - t < 1.0] + [fin]
            ligne = {'t_s': round(fin - t0, 3), 'image': n,
                     'age_ms': round((debut - t_img) * 1000, 1),
                     'traitement_ms': round((fin - debut) * 1000, 1),
                     'fps': len(cadence),
                     'echelle': round(regle.echelle, 3) if regle else a.echelle,
                     'marqueur_m': round(marques[0][1], 3) if marques else '',
                     'gauche_m': obst['gauche']['m'], 'centre_m': obst['centre']['m'],
                     'droite_m': obst['droite']['m'],
                     'cible': cible_id if cible else '',
                     'cible_m': round(cible['m'], 2) if cible else '',
                     'cible_ecart_x': round(cible['ecart_x'], 3) if cible else '',
                     'etat': etat, 'avance': avance, 'lacet': lacet,
                     'objets': len(vus), 'personnes': len(pers)}
            ligne.update(pc.mesures(fin, len(cadence)))
            ecr.writerow(ligne)

            if rr:
                montrer(rr, fin - t0, pleine, carte, vus, cible_id, obst, marques, ligne, a.seuil,
                        tele.etat(), largeur)

            if a.apercu and fin - t_apercu >= 1.0:
                t_apercu = fin
                info = f"{ligne['fps']} fps {ligne['traitement_ms']:.0f} ms"
                cv2.imwrite(a.apercu, apercu(img, carte, pers, cible_id, obst, etat, info))

            if a.captures and fin - t_capture >= 2.0:
                t_capture, n_capture = fin, n_capture + 1
                cv2.imwrite(os.path.join(a.captures, f'hud_{n_capture:03d}.jpg'),
                            osd(pleine, vus, cible_id, obst, marques, ligne, tele.etat(),
                                largeur))
    finally:
        src.fermer()
        pool.shutdown()
        journal.close()

    duree = time.perf_counter() - t0
    rapport(dossier, a.seuil)
    with open(os.path.join(dossier, 'vision.csv'), encoding='utf-8') as f:
        lignes = list(csv.DictReader(f))
    if lignes:
        tr = sorted(float(r['traitement_ms']) for r in lignes)
        print(f'{len(lignes)} images traitees sur {src.recues} recues en {duree:.0f} s'
              f' ({len(lignes) / duree:.1f} fps), traitement median {tr[len(tr) // 2]:.0f} ms,'
              f' p95 {tr[int(len(tr) * 0.95) - 1]:.0f} ms')
    return 0


if __name__ == '__main__':
    sys.exit(main())
