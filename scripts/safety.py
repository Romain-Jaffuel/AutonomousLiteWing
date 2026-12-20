"""Single source for this drone's safety limits and shared keyboard abort.

Every script imports its limits from here. They used to be redefined per file,
with THRUST_MINI at 20000 in one script and 10001 in another, and three
different ceilings. These values are the operator's, do not change them.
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
# conservatively for a drone that has never been piloted by hand, and the
# altitude stays on the rangefinder whatever the sticks do.
ANGLE_MAX_PILOTE = 12.0
LACET_MAX_PILOTE = 90.0

# Constant tilt in degrees used to cancel a systematic drift. 1 degree is
# 0.17 m/s2 of lateral acceleration, so a typo here would flip the drone.
TRIM_MAX = 10.0

# Battery, in volts, measured under load. The official library only reacts at
# 3.0 V and auto-lands at 2.8 V, far below this pack's loaded floor.
# Two thresholds, because the voltage means different things. In flight it is
# a loaded voltage: measured 2026-12-06, a pack reading 3.91 V at rest fell to
# 3.21 V under 49768 of thrust, 0.70 V of sag. A 3.40 V floor compared against
# that would cut almost every climb, even on a healthy pack, so the in-flight
# floor sits at 3.20 V - still well above the library's own 3.0 V warning and
# 2.8 V auto-land. The pack is protected before takeoff instead, on a resting
# voltage, which is the one that says how charged it is.
VBAT_PLANCHER = 3.20     # in flight, under load: cut below this
VBAT_REPOS_MINI = 3.80   # at rest, motors stopped: refuse to take off below
VBAT_VERDICT = 3.70      # below this, no balance verdict: the motor spread
                         # grows as voltage drops at constant balance
VBAT_COMPARABLE = 3.90   # below this, thrust figures are not comparable
                         # between runs

VOL_MAX_S = 20.0         # the library does not bound flight duration
MARGE_VOL_S = 3.0        # grace before the supervisor calls it overdue
# Nothing has been measured above 0.20 m, so nothing justifies flying higher.
# What is measured, 2026-12-06, drone held 19 cm over lit cardboard with the
# motors at 28000: the estimate drifted 0.54 m in x over 10.5 s, hand movement
# included, so motor vibration alone costs less than that. That is the only
# height where the position estimate has been checked under vibration.
#
# An attempt to check 63 cm, with the drone resting across two chairs, is NOT
# evidence: it slid and then fell off, and a downward ToF reading cannot tell
# a still drone from one sliding sideways - the height stays the same either
# way. Do not read a drift figure from that run.
HAUTEUR_MAX_M = 0.40     # commanded height ceiling; the library has none
PAS_SETPOINT = 0.05      # 20 Hz, above the firmware's ~500 ms watchdog
TIMEOUT_CONNEXION = 10.0

TOUCHES_COUPURE = (b'x', b'X', b'\x1b')

# Where each motor sits, found by spinning them one at a time with the USB-C
# port taken as north, clockwise from north-east. T1 on 2026-12-18 confirmed
# that the estimator's +X points that same way. The unit vectors turn a motor
# spread into a direction - first component east, second north - because the
# harder a motor works, the more weight sits on its corner, so a counterweight
# goes opposite. Defined here only: analyse.py and lw.py both read it, and the
# map had been written out four times.
_D = 0.7071
MOTEURS = {'m1': ('NE', (_D, _D)), 'm2': ('SE', (_D, -_D)),
           'm3': ('SO', (-_D, -_D)), 'm4': ('NO', (-_D, _D))}

# Flight settings sent at every connection. The firmware now on the drone
# (Dec 2025, the only one that starts both module sensors) boots with the
# estimator at 1, where the flow sensor is unused, and a hover thrust of
# 24000 under this drone's ~35000 lift; the March 2026 build carried these.
# The library itself resends thrustBase at connect, from its thrust_base.
# The altitude controller's feed-forward: where it starts before it
# corrects. Measured in sustained flight on 2026-12-06, the thrust it
# actually settled on was 40297 and 40859, so 36000 started well below
# hover and the drone spent 0.55 s sliding on the floor before leaving
# it - blind seconds, since the flow sensor cannot focus below 80 mm.
POUSSEE_BASE = 38000
# pNAcc_xy and pNAcc_z used to be forced to 0.3 and 0.5, below the firmware's
# own 0.5 and 1.0. That is the filter's process noise: the lower it is, the
# more it trusts its own prediction and the less it listens to the rangefinder
# and the flow. Nothing documented those two values, and the symptom matched
# them exactly - an estimated height at half the measured one and velocities
# twenty times too small. The firmware's defaults are left alone now.
# thrustBase is written here, not through the library: it only forwards
# drone.thrust_base when ENABLE_FIRMWARE_PARAMS is true, and that defaults to
# false, so setting it on the object changes nothing and the firmware keeps its
# factory 24000. Sustained flight on 2026-12-06 needed 40297, 40859 and 41211,
# so the altitude controller was starting 16000 counts under hover and had to
# integrate its way up - the 0.55 s the drone spent sliding on the floor,
# blind, before leaving it.
# motion.adaptive is left alone, on the firmware's default. It fits the flow
# measurement's noise to the sensor's shutter time, 0.0007984 * shutter +
# 0.4335, and that is the sensor reporting how much light it is getting. Every
# flight of 2026-12-06 logged std = 6.973, which inverts to shutter 8187
# against a ceiling of 8191: the shutter was pinned wide open from start to
# finish, in the air as on the ground. Forcing the noise to a fixed 2.0, as
# was done briefly, tells the filter a light-starved measurement is three
# times better than the firmware judges it. The fix is light on the surface,
# not a smaller number here.
REGLAGES_VOL = {'stabilizer.estimator': '2', 'posCtlPid.thrustMin': '8000',
                'posCtlPid.thrustBase': str(POUSSEE_BASE)}


# Switching stabilizer.estimator leaves the Kalman running on the state it
# inherited from the complementary filter, and it never recovers. Measured
# 2026-12-05, drone held still 20 s over a lit floor, link kept alive: 76.9 m
# of drift in x and 46.9 m in y after the switch alone, 0.052 m and 0.054 m
# with the reset below. Nothing steered by that position can hold a hover.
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


# The PMW3901 does not report motion on every period: measured 2026-12-05
# while the drone was moved by hand, exact (0, 0) ran for 28 samples in a row,
# 2.8 s, on a healthy sensor. Counting consecutive zeros therefore cannot
# detect a frozen sensor at any useful threshold, and a guard built on it
# cuts the motors in a good hover. Do not reintroduce one.
#
# squal does not qualify the sensor either: the same session read 46 lying on
# the floor, out of the sensor's focus range, and 32 in the air inside it.
SQUAL_MINI = 30           # informative only, not a go/no-go

# The VL53L1X reaches about 4 m. A reading sitting at the top of its type,
# 65535, is not a distance: it is the sensor saying nothing, and squal does
# the same at 255. On 2026-12-19 the module failed nine minutes after a
# passing check and answered 65535 for an entire flight - the altitude loop
# kept asking for 0.20 m with no feedback and the drone climbed into the
# ceiling. Nothing was watching for it, so the height is now verified before
# arming and on every supervisor pass.
ZRANGE_MAX_MM = 4000
SQUAL_SATURE = 255


def hauteur_valide(zrange_mm):
    return 0 < zrange_mm < ZRANGE_MAX_MM

# The shutter is not a light meter here either, which was worth finding out:
# measured 2026-12-18 it read 8191 in a dark room and 7952 under every lamp in
# the house with a phone flash on the surface. Near its ceiling is simply
# where it sits on this sensor, so nothing gates on it. It is still logged,
# because the firmware's adaptive flow noise is fitted on it.

# Calibrated on 2026-12-05, same drone, same floor: a healthy sensor moved by
# hand summed 438 units of deltaX over ten seconds, a frozen one summed 7.
FLUX_MINI = 50            # total |dx|+|dy| expected over a hand-movement test

# A drone held in the hand cannot travel tens of metres. Anything past this is
# the estimator diverging, not the drone moving, and must not read as healthy.
DERIVE_MAX_M = 2.0

# What check asks of the estimate: that it answers, and that it is not running
# away. Not that it is accurate - t1 measures that properly, on a support.
#
# The floor is absolute rather than a ratio against the rest phase: during
# that phase the operator is already holding the drone, so the baseline read
# 9 cm where a drone sitting on a book drifts 3 to 4.5 cm over 20 s.
REPONSE_MINI_M = 0.05
# And divergence is a rate, not a distance: eight seconds of waving a drone
# about legitimately spans metres, while a filter with a blind sensor ran at
# 4 m/s on the ground and one at rest drifts about 0.002 m/s.
DERIVE_MAX_MS = 1.0

# What a hover is allowed to wander before the flight is cut. The hazard is
# the wall, not the sensor, and this is the only quantity that sees it coming.
# Reference measured 2026-12-05, drone held still 20 s with the filter reset:
# 0.052 m in x, 0.054 m in y. A 3 s hover at 0.2 m in a 2 m clear zone leaves
# room for this much.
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
# block can open and deliver nothing at all: that happened on 2026-12-05 with
# a half-dead link, and a flight would then have run with the guard silently
# disarmed. So the data is required before takeoff, and its silence in flight
# is itself a reason to cut.
ATTENTE_FLUX_S = 3.0       # before arming, give up if nothing has arrived
SILENCE_FLUX_S = 0.5       # in flight, this long without a packet blinds it

# Height is bounded by the commanded height plus this, not only by the
# absolute ceiling: 2 m of room for a 0.2 m hover is ten times what a runaway
# climb needs to get going.
MARGE_HAUTEUR_M = 0.25

# Below this the drone is not airborne: the PMW3901 cannot focus under about
# 80 mm, so nothing corrects x/y and the estimate runs away on its own.
# Measured 2026-12-06 with the drone on the floor, filter freshly reset:
# 23.6 m of divergence in 6.5 s and 36.9 m in 8 s, about 4 m/s. That is the
# state the drone is in when it takes off, so the drift guard must stay
# disarmed until it is up, or it fires within the first second.
HAUTEUR_VOL_M = 0.08


# The library takes off in DEFAULT_TAKEOFF_DURATION = 0.1 s, which for a
# 0.20 m target is a 2 m/s jump. On 2026-12-06 it launched the drone sideways
# with one motor saturated at 65535 against another at 11685. A takeoff is a
# climb, not a jump, so the duration is always passed explicitly.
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
