"""Single source for this drone's safety limits and shared keyboard abort.

Every script imports its limits from here. They used to be redefined per file,
with THRUST_MINI at 20000 in one script and 10001 in another, and three
different ceilings. These values are the operator's, do not change them.

The measurements behind each number are in docs/mesures.md, not here.
"""
import os
import sys
import time

IP = '192.168.43.42'
URI = f'udp://{IP}'

# Thrust, on the firmware's 0-65535 scale.
THRUST_MINI = 20000         # floor for ramps; the firmware itself accepts 10001
PLAFOND = 60000             # hard ceiling, any request above is refused
CIBLE_DECELERATION = 20000  # keyboard deceleration stops here, then cut

# Key x sheds this fraction over this many seconds, then cuts. Not a dead cut:
# that drops the drone from a hover.
BAISSE_X = 0.2
DUREE_BAISSE_X = 0.5

# What a stick at full deflection asks for, when flying from the radio. Not
# the same thing as TRIM_MAX, which cancels a drift: these are flown. Chosen
# conservatively for a drone that has never been piloted by hand.
ANGLE_MAX_PILOTE = 12.0
LACET_MAX_PILOTE = 90.0

# Constant tilt in degrees used to cancel a systematic drift. 1 degree is
# 0.17 m/s2 of lateral acceleration, so a typo here would flip the drone.
# Measured across every flight with motor data: the roll mixing term is
# negative in all of them, so the east pair always pushes harder, the drone
# leans west and it drifted west or north-west every single time. The pitch
# term is near zero, which is why its trim is the smaller of the two. The
# magnitude is a starting point, not a result: the two flights with a metre
# behind them imply 1.8 and 7.7 degrees, so this gets adjusted by flying.
TRIM_DERIVE_ROLL = 2.0      # degrees east, against the westward drift
TRIM_DERIVE_PITCH = -1.0    # degrees south, against the northward drift

# Measured across every flight that has motor data: the roll mixing term is
# negative in all of them, so the east pair always pushes harder, the drone
# leans west, and it drifted west or north-west every single time. The pitch
# term sits near zero, which is why its trim is the smaller of the two. The
# magnitude is a starting point, not a result: the two flights with a metre
# behind them imply 1.8 and 7.7 degrees, so it gets adjusted by flying.
TRIM_DERIVE_ROLL = 2.0      # degrees east, against the westward drift
TRIM_DERIVE_PITCH = -1.0    # degrees south, against the northward drift

TRIM_MAX = 10.0

# Battery. Two thresholds, because the voltage means different things. In
# flight it is a loaded voltage and a healthy pack sags about 0.7 V, so a
# single threshold cut every climb. The pack is protected before takeoff
# instead, on the resting voltage, which is the one that says how charged it
# is. The official library only reacts at 3.0 V, far below this pack's floor.
VBAT_PLANCHER = 3.20     # in flight, under load: cut below this
VBAT_REPOS_MINI = 3.80   # at rest, motors stopped: refuse to take off below
VBAT_VERDICT = 3.70      # below this, no balance verdict: the motor spread
                         # grows as voltage drops at constant balance
VBAT_COMPARABLE = 3.90   # below this, thrust figures are not comparable
                         # between runs

VOL_MAX_S = 60.0         # the library does not bound flight duration
MARGE_VOL_S = 3.0        # grace before the supervisor calls it overdue
# 0.20 m is the only height where the position estimate has ever been checked
# under vibration, so nothing justifies flying higher.
HAUTEUR_MAX_M = 1     # commanded height ceiling; the library has none
PAS_SETPOINT = 0.05      # 20 Hz, above the firmware's ~500 ms watchdog
TIMEOUT_CONNEXION = 10.0

TOUCHES_COUPURE = (b'x', b'X', b'\x1b')

# Where each motor sits, found by spinning them one at a time with the USB-C
# port taken as north, clockwise from north-east; T1 confirmed the estimator's
# +X points that same way. The unit vectors turn a motor spread into a
# direction - first component east, second north - because the harder a motor
# works, the more weight sits on its corner, so a counterweight goes opposite.
# Defined here only: analyse.py and lw.py both read it, and the map had been
# written out four times.
_D = 0.7071
MOTEURS = {'m1': ('NE', (_D, _D)), 'm2': ('SE', (_D, -_D)),
           'm3': ('SO', (-_D, -_D)), 'm4': ('NO', (-_D, _D))}

# The altitude controller's feed-forward: where thrust starts before the loop
# corrects. The firmware boots at 24000 against this drone's ~35000 hover, so
# it had to integrate its way up and the drone slid on the floor first -
# blind seconds, since the flow sensor cannot focus below 80 mm. Written here
# rather than through the library, which only forwards drone.thrust_base when
# ENABLE_FIRMWARE_PARAMS is true, and that defaults to false.
POUSSEE_BASE = 38000
REGLAGES_VOL = {'stabilizer.estimator': '2', 'posCtlPid.thrustMin': '8000',
                'posCtlPid.thrustBase': str(POUSSEE_BASE)}

# Switching stabilizer.estimator leaves the Kalman running on the state it
# inherited from the complementary filter, and it never recovers: tens of
# metres of drift on a drone held still, against a few centimetres with the
# reset below. Nothing steered by that position can hold a hover.
DELAI_RESET_S = 0.3        # the firmware clears the filter on the 1 it reads
CONVERGENCE_S = 2.0        # then it needs this long before x/y are stable


def reinitialiser_estimateur(cf):
    cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(DELAI_RESET_S)
    cf.param.set_value('kalman.resetEstimation', '0')
    time.sleep(CONVERGENCE_S)


def appliquer_reglages(cf):
    for nom, valeur in REGLAGES_VOL.items():
        cf.param.set_value(nom, valeur)
    reinitialiser_estimateur(cf)


# The PMW3901 does not report motion on every period: a healthy sensor held
# exact (0, 0) for 2.8 s while being moved by hand. Counting consecutive zeros
# therefore cannot detect a frozen sensor at any useful threshold, and a guard
# built on it cuts the motors in a good hover. Do not reintroduce one.
#
# squal does not qualify the sensor either: it reads higher lying on the floor,
# out of focus range, than in the air inside it. Nor does the shutter, which
# sits near its ceiling in the dark and under every lamp in the house alike.
SQUAL_MINI = 30           # informative only, not a go/no-go

# Both module sensors sit behind their own bus, and both read all-ones when
# nothing drives it: squal 255, shutter 65535, zrange 65535. Seen on the two
# at once, that is not two optical faults - it is the module not answering,
# and the shared 3V3 and ground are the only thing they have in common.
SQUAL_SATURE = 255
SHUTTER_PLAFOND = 8191     # the PMW3901's own ceiling; above it is not a value

# The VL53L1X reaches about 4 m. A reading at the top of its type is not a
# distance: it is the sensor saying nothing. The module once answered 65535
# for an entire flight while the altitude loop kept asking for 0.20 m with no
# feedback, and the drone climbed into the ceiling.
ZRANGE_MAX_MM = 4000


def hauteur_valide(zrange_mm, sous_poussee=False):
    """True while the module is still measuring.

    At rest 0 mm is what a VL53L1X reads below its minimum range, so it is an
    answer like any other, and refusing it grounds a sound drone sitting flat.
    Under power it is not an answer: the firmware holds altitude on this
    reading, a 0 tells it the drone is still on the floor, and it answered a
    flat 0 by saturating all four motors inside a quarter of a second. The top
    of the type is never an answer.
    """
    if zrange_mm >= ZRANGE_MAX_MM:
        return False
    return zrange_mm > 0 or not sous_poussee


# A healthy sensor moved by hand sums hundreds of units over a few seconds, a
# frozen one single digits.
FLUX_MINI = 50            # total |dx|+|dy| expected over a hand-movement test

# What check asks of the estimate: that it answers, and that it is not running
# away. Not that it is accurate - t1 measures that properly, on a support.
#
# The floor is absolute rather than a ratio against the rest phase, because
# during that phase the operator is already holding the drone and the baseline
# is larger than the drift being measured.
REPONSE_MINI_M = 0.05
# And divergence is a rate, not a distance: seconds of waving a drone about
# legitimately span metres, while a filter with a blind sensor runs at metres
# per second and one at rest drifts about 0.002 m/s.
DERIVE_MAX_MS = 1.0

# What a hover is allowed to wander before the flight is cut. The hazard is
# the wall, not the sensor, and this is the only quantity that sees it coming.
# A still drone with a reset filter holds about 0.05 m, so a short hover in a
# 2 m clear zone leaves room for this much.
DERIVE_VOL_M = 0.30


def derive_excessive(x, y):
    return max(abs(x), abs(y)) > DERIVE_VOL_M


# A hover sits within a few degrees. This is the "it is going over" threshold,
# not a comfort limit: nothing watched attitude at all before, so a takeoff
# that tipped was invisible to the supervisor while the drone travelled, and a
# drone at 40 degrees covers the drift limit in a third of a second.
ASSIETTE_MAX_DEG = 25.0


def assiette_excessive(roll, pitch):
    return max(abs(roll), abs(pitch)) > ASSIETTE_MAX_DEG


# The drift guard is worth exactly as much as the stream feeding it. A log
# block can open and deliver nothing at all, and a flight would then run with
# the guard silently disarmed. So the data is required before takeoff, and its
# silence in flight is itself a reason to cut.
ATTENTE_FLUX_S = 3.0       # before arming, give up if nothing has arrived
SILENCE_FLUX_S = 0.5       # in flight, this long without a packet blinds it

# Height is bounded by the commanded height plus this, not only by the
# absolute ceiling: 2 m of room for a 0.2 m hover is ten times what a runaway
# climb needs to get going.
MARGE_HAUTEUR_M = 0.25

# Below this the drone is not airborne: the PMW3901 cannot focus under about
# 80 mm, so nothing corrects x/y and the estimate runs away at metres per
# second. That is the state the drone is in when it takes off, so the drift
# guard stays disarmed until it is up, or it fires within the first second.
HAUTEUR_VOL_M = 0.08

# The library takes off in DEFAULT_TAKEOFF_DURATION = 0.1 s, which for a
# 0.20 m target is a 2 m/s jump, and it launched the drone sideways with one
# motor saturated. A takeoff is a climb, not a jump, so the duration is always
# passed explicitly.
DECOLLAGE_S = 1.5
# Grace on top of that before a drone still on the floor counts as
# sliding rather than climbing. Below 80 mm the flow sensor is out of
# focus, so nothing sees it slide and no guard can catch it.
MARGE_DECOLLAGE_S = 1.0

# A check is only worth something while it is fresh, but chaining it into a
# takeoff means lifting the drone by hand and putting it back down seconds
# before it leaves the ground. The two are separate commands; this is how long
# a passing check stays valid.
VALIDITE_CHECK_S = 600.0

# How a guard stops a flight. Never a dead cut: that drops whatever is in the
# air. emergency_stop stays only as the backstop if the descent itself fails.
#
# The descent commands thrust directly, not a height and not a velocity.
# send_hover_setpoint's vx/vy are velocity commands that the firmware closes
# on the flow-derived estimate, which is exactly what may be wrong when a
# guard fires; high_level_commander.land flies to a target and keeps
# correcting x/y on the way, so a drone already travelling carries on. A bare
# thrust ramp uses the attitude loop alone, on the IMU, which always works.
# Height mode lands through the altitude loop instead of ramping the thrust
# down: the loop is the one part of this drone that holds well, and a thrust
# ramp dropped it hard - harder still when the thrust in use could not be read
# and the fallback cut outright.
VITESSE_DESCENTE = 0.12    # m/s the held height is walked down at
POSE_S = 0.8               # seconds held at ground level before cutting

DUREE_DESCENTE_S = 0.8     # from the thrust in use down to 0
POUSSEE_DESCENTE_MINI = 0  # the firmware's own floor is 10001, below it cuts


class Refus(Exception):
    """A requested value falls outside the limits above."""


def verifier_poussee(*valeurs):
    for v in valeurs:
        if v > PLAFOND:
            raise Refus(f'poussee {v} au-dela du plafond {PLAFOND}')
        if v < THRUST_MINI:
            raise Refus(f'poussee {v} sous le plancher {THRUST_MINI}')


def verifier_trim(roll, pitch):
    for nom, v in (('roll', roll), ('pitch', pitch)):
        if abs(v) > TRIM_MAX:
            raise Refus(f'trim {nom} {v:+.2f} au-dela de +/-{TRIM_MAX:.0f} deg')


def verifier_duree(duree, limite=VOL_MAX_S, nom='duree'):
    if duree <= 0:
        raise Refus(f'{nom} doit etre strictement positive')
    if duree > limite:
        raise Refus(f'{nom} {duree:.1f} s au-dela de {limite:.0f} s')


def borner(valeur):
    """Clamp to the allowed thrust window, for use inside a control loop."""
    return int(max(0, min(PLAFOND, valeur)))


# --- non-blocking keyboard --------------------------------------------------
if os.name == 'nt':
    import msvcrt

    def lire_touche():
        """Pressed key as bytes, or None. Never blocks. Returns None rather
        than raising when there is no console, e.g. output redirected."""
        try:
            if msvcrt.kbhit():
                t = msvcrt.getch()
                while msvcrt.kbhit():
                    msvcrt.getch()
                return t
        except Exception:
            return None
        return None

    def mode_direct_tty():
        pass

    def restaurer_tty():
        pass
else:
    import select
    import termios
    import tty

    _etat_tty = None

    def mode_direct_tty():
        global _etat_tty
        if sys.stdin.isatty():
            _etat_tty = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())

    def restaurer_tty():
        if _etat_tty is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, _etat_tty)

    def lire_touche():
        if not sys.stdin.isatty():
            return None
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1).encode()
        return None
