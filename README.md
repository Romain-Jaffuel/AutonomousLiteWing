# AutonomousLiteWing

A low-cost indoor drone flown from a PC: a LiteWing quadcopter controlled over
Wi-Fi through `cflib`, with an on-board camera whose video is processed in
Python on the PC.

<img src="media/materiel.jpg" width="600" alt="LiteWing and RadioMaster Pocket">

*The LiteWing and the RadioMaster Pocket used to fly it from the PC.*

## What it does

- Flies in altitude hold from a RadioMaster transmitter plugged into the PC:
  the throttle stick sets the height held, the other sticks lean and turn the
  drone, and a trim derived from past flights cancels its lean.
- Checks the drone before every flight without spinning a motor, and refuses to
  take off on an invalid rangefinder reading.
- Logs every run to CSV as it happens and turns it into a summary and a plot.
- Streams the camera over the drone's own Wi-Fi or USB to the PC, where a
  detector with tracking and a monocular depth model run on each frame, shown
  in a live Rerun HUD alongside the drone's telemetry. The depth scale is set
  from a person of known height (`--taille`) or a printed marker.
- Replays the radio flight path against a simulated drone and asserts every
  packet that would reach it (`scripts/essais.py`).

## Architecture

```mermaid
flowchart LR
    CAM[XIAO ESP32-S3 Sense<br/>camera] -- MJPEG over Wi-Fi --> VIS
    RC[RadioMaster Pocket] -- USB joystick --> LW
    subgraph PC
        LW[lw.py<br/>checks, flight, logging] -- telemetry --> VIS[vision.py<br/>detection, depth, obstacles]
        VIS --> HUD[Rerun HUD]
        VIS -.-> MIS[mission.py<br/>state machine, simulated]
        MIS -. planned .-> LW
    end
    LW -- CRTP over UDP --> DRONE[LiteWing<br/>flight controller]
```

`scripts/safety.py` holds every limit and runtime setting; `scripts/lw.py` is
the only file that talks to the drone.

![HUD over the live camera feed](media/hud.jpg)

*The HUD over a live frame from the drone's camera, processed on the PC: each
detection with its class and distance, the nearest obstacle left, centre and
right along the bottom, processing time, frame rate and camera temperature.
Flight readings show `--` because the drone was powered off for this capture.*

![Depth map over the HUD](media/profondeur.jpg)

*The same frame through Depth Anything V2 Small, computed offline with the OSD
text removed: warm is near, cool is far. The live HUD runs the lighter
`yolo26n-depth` at 320 px, which places the far right of this room too close.*

## Hardware

- LiteWing quadcopter: ESP32-S3, brushed motors, Crazyflie-class firmware.
  Component U1 on the flight board was replaced.
- Position module: PMW3901 optical flow and VL53L1X time-of-flight rangefinder.
- Seeed XIAO ESP32-S3 Sense with an OV3660 camera, powered by the drone and
  joined to its Wi-Fi (`firmware/camera_xiao`).
- RadioMaster Pocket, used as a USB joystick.

## Engineering challenges

**First hover.** Early take-offs saturated one motor while another idled, and
the drone tilted 22°. Seven causes were stacked, each hiding the next; among them, switching to the
Kalman estimator without resetting it gave 76.9 m of estimated drift on a drone
at rest (0.052 m with a reset), and the firmware's 500 ms watchdog also cut the
telemetry, so only 9 packets in 100 arrived while the uplink was idle. Each was
measured and fixed in turn until the drone took off straight.

**An estimate already wrong at take-off.** The drift guard cut the motors less
than a second into every flight, and its forced descent tipped the drone over
(roll +130°). Below about 80 mm the flow sensor is out of focus, so on the
ground the filter integrates accelerometer bias for as long as the drone sits
there. The estimate is now reset at the moment of take-off and the guard only
arms once the filter has converged.

**A sensor module failing three different ways.** The logs showed three
signatures: the flow sensor absent at boot (intermittent contact, fixed by
reseating), the flow chip frozen at zero (power cycle), and both sensors
reading all-ones together on two different buses, which points to the supply
they share (power cycle only, since the firmware probes sensors at boot). The
pre-flight check names which one it sees. Diagnosed from logs and firmware
source, without a multimeter.

**A drone that armed itself.** On the radio, the drone flew into a wall with
the throttle at the bottom. Two causes: the bottom of the stick sent a height
target of 0 m, which the firmware answered by spinning all four motors, and the two
`cflib` setpoint calls pack pitch with opposite signs. The motors are now held
off below 5 % of stick travel, both paths send the same sign, and the radio
path is run against a simulated drone before any flight.

**A rangefinder reading 0 mm.** A VL53L1X reads 0 below its minimum range, so
0 mm is normal on the ground; under thrust the altitude loop reads it as "still
on the floor" and saturates all four motors, which it did once. 0 mm is now
accepted at rest and refused under thrust.

**A constant lean.** Across every flight with motor data, the roll mixing term
was negative ten times out of ten: the east pair always pushed harder and the
drone drifted west. A trim derived from those flights took the drift from
112 cm in 1.3 s to 47 cm over 15 s.

## Status and limits

The drone is flown by a pilot; vision runs alongside it and has not yet been
connected to the controls. The optical-flow position estimate reports 28 to
41 % of the real displacement in flight, and its sign differs between bench and
flight tests, so position hold is not used. The 0 mm refusal under thrust and
the guards during landing are verified on the simulated drone only. The
firmware sometimes crashes when the PC first joins its Wi-Fi, and a second
connection succeeds; `lw.py` retries.

## Usage

Python 3.11, then `uv sync`. Dependencies are pinned to exact commits in
`uv.lock`. The PC joins the drone's Wi-Fi with a static address.

```sh
uv run scripts/lw.py check              # pre-flight, no motors, PASS/FAIL
uv run scripts/lw.py radio --mode hauteur
uv run scripts/lw.py voir --png         # summary and plot of the last run
uv run scripts/essais.py                # radio path against a simulated drone
.venv-vision/Scripts/python.exe scripts/vision.py --source http://192.168.43.50:81/stream --taille 1.70
```

Only one process may talk to the drone at a time. No firmware on the drone was
modified; everything runs through its runtime parameters and setpoints.

## Reusable pieces

- A block architecture where camera, vision, decision and flight control are
  separate processes exchanging telemetry, so each can be replaced or
  simulated on its own.
- Diagnostic tools: a motorless pre-flight check, a hand-moved test of the
  flow-to-position chain, a boot-log reader, per-motor tests, and run logs that
  can be summarised and plotted after the fact.
- Flight guards on attitude, battery, link and sensor health, each written
  after a measured incident and kept in one file.
- A live HUD combining the camera, depth, obstacles and drone telemetry.
