# AutonomousLiteWing

Python tooling to measure and fly a [LiteWing](https://circuitdigest.com/)
drone (ESP32-S3, brushed motors, Crazyflie-class firmware) over Wi-Fi, from a
PC. The drone is driven over UDP through a fork of `cflib`; this repository is
the ground side only — pre-flight checks, a thrust ramp, a radio link, on-board
logging, and the analysis that turns a run into a summary and a plot.

## Safety

Propellers spin. Hold the drone, weigh it down or tether it, keep the area
clear, and stay away from your face. `ramp`, `vol`, `radio` and `helices` all
reach flight thrust; every other subcommand is motorless.

Limits live in one place, `scripts/safety.py`, and a request outside them is
refused before anything spins. Every run can be stopped three ways: any key
decelerates and records the thrust reached, `x` sheds thrust then cuts, and
`Ctrl+C` cuts immediately. In height mode, bringing the throttle stick to the
bottom also cuts.

## Requirements

Python **3.11** only — the official `litewing` library pins
`requires-python >=3.11,<3.12`. One command sets everything up:

```sh
uv sync
```

`pyproject.toml` and `uv.lock` pin `cflib` and `litewing` to exact commits.
Two settings in there are deliberate: `native-tls`, needed where TLS is
intercepted and the bundled roots fail with `UnknownIssuer`, and an override
forcing the pinned `cflib`, because `litewing`'s own metadata depends on an
unpinned branch archive of the same fork and would silently move it. Git needs
the same TLS fix: `git config --global http.sslBackend schannel`.

The PC joins the drone's own Wi-Fi network, so it has no internet on that
interface. A static address on the wireless adapter is required; a second
adapter or wired connection keeps internet available.

Only one process may talk to the drone: the UDP driver binds a fixed local
port. `voir` reads files and never connects, so it can run at any time.

## Use

Motorless:

```sh
uv run scripts/lw.py check            # pre-flight, PASS/FAIL, exit 0/1
uv run scripts/lw.py console          # the drone's own boot log and panics
uv run scripts/lw.py t1               # flow -> position chain, moved by hand
uv run scripts/lw.py telemetrie       # module readings out to vision.py
uv run scripts/lw.py voir --png       # summary and plot of the last run
uv run scripts/lw.py cam              # camera stream and its cost on the link
```

With motors:

```sh
uv run scripts/lw.py ramp --debut 20000 --fin 24000 --montee 3 --descente 3
uv run scripts/lw.py vol --hauteur 0.5 --duree 3
uv run scripts/lw.py radio --mode hauteur
uv run scripts/lw.py helices          # one motor at a time, to find a dead one
```

`dump` records the firmware's parameters and log variables, which is how a
firmware flash is diffed:

```sh
uv run scripts/lw.py dump --sortie data/apres-flash
uv run scripts/lw.py diff             # flags critical changes with a leading !
```

## Flying on the radio

`radio --mode hauteur` is altitude hold: the throttle stick's **position** is
the height being held, mapped over the range the drone can hold, with a
deadband at centre. Below 5 % of travel the motors are off, and held there for
0.3 s in flight it lands. `--mode poussee` passes the stick straight to thrust.
Both modes add the drift trim to the sticks rather than blending with them.

Heights are counted above the surface the drone was sitting on when the command
started, not above whatever the rangefinder reads, so it can be launched from a
table or a book. There is one ceiling, `HAUTEUR_MAX_M`.

Landing walks the held height down through the altitude loop at 12 cm/s, holds
a moment at ground level, then cuts — attitude, battery and link guards stay
live throughout.

## Calibration

- **Radio** — `data/calib/pocket.json`: axis index, travel, rest point and
  direction for each of the four sticks of a RadioMaster Pocket, recorded with
  `radio --calibrer`. `data/calib/xiao.json` is the camera board's.
- **Runtime parameters**, applied at the start of every flight
  (`REGLAGES_VOL`): Kalman estimator, `thrustMin`, `thrustBase`. Switching the
  estimator leaves the filter on the state it inherited from the complementary
  filter and it never recovers — tens of metres of drift on a drone held still
  — so a filter reset and a 2 s convergence wait follow, and the reset is
  repeated at liftoff.
- **Drift trim** — 2.0° east and 1.0° south, derived from every flight in
  `data/runs/` that has motor data, then adjusted by flying.
- **Baseline** — `data/baseline/` and `data/dump-2026-12-05/` hold the
  firmware's parameters and log variables as they were found, for `diff`.

## What the data says

Drawn from 75 recorded runs; the drone is a measuring instrument here, not a
simulation.

- **The drift is mechanical, not a control fault.** The roll mixing term
  `((m3+m4)-(m1+m2))/4` is negative in 10 flights out of 10, median −1928: the
  east pair always pushes harder, the drone leans west, and it drifted west or
  north-west every single time. The pitch term sits near zero. The trim took a
  drift of 112 cm in 1.3 s down to 47 cm over 15 s.
- **Across 43 flights under load the NE motor is the hardest worked**, 41241
  mean against 34955 for the SW — 18 % more — and it is the one that eventually
  stopped turning.
- **The position estimate is faithful to the flow it receives, and the flow is
  short.** Net flow accounts for 28–41 % of the real displacement, so a flight
  of 1.10 m reports 27 cm. Vibration is not the cause: roll and pitch move only
  a few degrees, at most ~12 % of the flow, and alternating. Only the **net**
  sum of the flow measures displacement — the absolute sum measures path length
  plus per-sample noise, which is why earlier ratios built on it were wrong.
- **Flow scale is 409.3 pixels per (metre travelled / metre of height)**, from
  the firmware's 30 pixels over 4.2°. The driver reports the *last* reading,
  rewritten every 5 ms, so a log block at 20 ms undercounts about fourfold.
- **The sign of the estimate is not settled.** A clean bench run gave both axes
  inverted with the axes cleanly separated and the amplitude within 8 %; one
  flight gave x inverted and y correct but tiny. The flight path is reported
  with the sign flipped and labelled as such, and the contradiction is open.
- **Thrust figures only compare at equal battery voltage.** A brushed motor's
  thrust falls with voltage, the spread between motors grows, and the balance
  verdict is withheld below 3.7 V for that reason. A pack collapsing to 3.06 V
  flipped the drone mid-descent.
- **The firmware panics on Wi-Fi association**, `StoreProhibited` on core 0
  immediately after the station joins, followed by `RTC_SW_CPU_RST`. That is
  the mechanism behind "the first connection fails, the second works".

## Sensor faults seen, and how they are told apart

The position module has failed three distinct ways, and the remedies differ:

| Reading | Fault | Fix |
|---|---|---|
| `deck.bcFlow2 = 0` | intermittent contact | reseat the module |
| `squal` exactly 0 | flow chip hung | power cycle |
| `squal 255`, `shutter 65535`, `zrange 65535` together | the whole module mute | power cycle only |

All-ones on both buses at once is not two optical faults: the SPI sensor and
the I2C sensor share nothing but the 3V3 and the ground. Reseating while
powered changes nothing, because sensors are probed at boot.

`zrange = 65535` is the firmware casting `RangeMilliMeter == -1` to unsigned —
it never checks `RangeStatus`. `zrange = 0` is what the chip reads *below* its
minimum range, so it is a valid answer from a drone sitting flat on the floor
and an invalid one from a drone under thrust.

## Fixes made

- `check` used to PASS on all-ones from a mute module; it now fails with the
  remedy named, and no longer blames the rangefinder for a drone that simply
  never left the ground.
- `vol` saturated all four motors from flat on the floor: `zrange` read 0, the
  altitude loop read it as "still down", and the pack went 4.04 → 3.21 V. A
  climb is now refused on a zero reading, and 0 is treated as invalid under
  thrust.
- **The drone armed itself with the throttle at the bottom.** In height mode
  the stick's bottom was sending a target of 0 m, which the firmware answered
  with four motors at 36000. The motors are now held off below 5 % of travel.
- **Pitch was inverted between the two modes.** `send_setpoint` negates pitch
  on the wire and `send_zdistance_setpoint` does not, so the same argument
  meant opposite directions. Both paths now send the same sign.
- Liftoff was detected before the motors turned, because on two books the
  rangefinder already reads 150 mm; it now requires a height *gain*.
- The landing used to ramp thrust to zero, and cut outright when the thrust in
  use could not be read. It now walks the height down through the altitude
  loop, with the attitude, battery and link guards live during the descent.
- `radio` logged a hardcoded zero for the stick commands, which made a control
  problem undiagnosable from its own log.
- `t1` asked for a keypress between gestures, so the drone rested on the table
  for 87.8 % of the run; the gestures are now counted out loud, the filter is
  reset before each one, and the test aborts when the log goes silent instead
  of reading stale rows. Its verdict states the expected axis and sign rather
  than fitting the expectation to the result.

## Firmware

**No firmware was modified or reflashed by this project.** The drone runs
`a7f40c8-dirty`, ESP-IDF v4.4.8, compiled 3 December 2025; everything above is
done from the ground, through runtime parameters and setpoints. The firmware
source was read, not changed, to answer three questions: what `motion.deltaX`
contains and how often it is rewritten, the flow scale in the Kalman core, and
the X mixing in `power_distribution_stock.c`
(`m1 = T-r+p+y`, `m2 = T-r-p-y`, `m3 = T+r-p+y`, `m4 = T+r+p-y`, with USB-C
north giving m1 = NE, m2 = SE, m3 = SW, m4 = NW).

Two known firmware weaknesses are worked around rather than patched: the
rangefinder task spins in `while (dataReady == 0)` with no timeout, so an I2C
failure hangs it forever, and `RangeStatus` is never checked.

`firmware/` holds two Arduino sketches for *separate* ESP32 boards, not for
the drone: `camera_xiao` streams MJPEG from the camera module, `diag_tof`
reads a VL53L1X on the bench.

## Verification without the drone

`uv run scripts/essais.py` flies the whole `radio` path against a fake
Crazyflie and a scripted joystick, recording every packet sent, and asserts
what reaches the wire: motors off with the throttle down, a height target when
it is up, the trim present and correctly signed, a progressive climb and
descent, and the descent cut short on a collapsed battery. It caught the
liftoff bug and the unreachable-ceiling bug before either reached a flight.

## Layout

```
scripts/safety.py       limits, runtime settings and keyboard abort, the single source
scripts/lw.py           command line, the only file that talks to the drone
scripts/analyse.py      summary.json, printed summary, PNG plot
scripts/essais.py       the radio path flown against a fake drone
scripts/camera.py       MJPEG stream and the drone's ping under it
scripts/bench_vision.py detector cost on this machine, separate environment
scripts/vision.py       passive vision: obstacles and a followed person, no drone
scripts/mission.py      decision, state machine, simulated drone and scenarios
data/calib/             radio and camera calibration
data/baseline/          firmware state captured before flashing
data/runs/<stamp>/      one folder per run: CSVs, run.txt, summary.json
data/bench/             detector measurements, one JSON per run
```

## Measuring what a detector costs here

Vision lives in its own environment, kept apart from the pinned one above so
the drone tooling stays small:

```sh
uv venv .venv-vision --python 3.11
uv pip install --python .venv-vision --index-url https://download.pytorch.org/whl/cpu torch torchvision
uv pip install --python .venv-vision ultralytics openvino truststore
.venv-vision/Scripts/python.exe scripts/bench_vision.py
```

The window is one flight, 180 s, reported per 30 s slice: a ten-minute soak
test says little when a flight lasts two or three minutes, and an average
hides a chip that starts fast and slows down. Devices the machine does not
have are reported absent rather than timed, because OpenVINO otherwise falls
back to the CPU and passes the result off as an NPU figure.

`truststore` is not optional where TLS is intercepted: without it Python's
bundled roots reject the model download.
