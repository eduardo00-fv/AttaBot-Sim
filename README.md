# AttaBot-Sim

A simulation ecosystem for small differential-drive swarm robots: a fast 2D simulator
for algorithm work, a Webots 3D simulation with real physics, and the tooling to validate
both against physical robots.

AttaBot-Sim is an independent project by Eduardo Fallas Valverde. It was built to solve a
concrete problem, testing swarm behaviours without depending on lab time, and its first
target is the [Atta-Bot](https://github.com/jcbrenes/Atta-Bot) platform developed by the
GIRoM research group (Costa Rica Institute of Technology). It is not an official GIRoM or
TEC project: it lives in its own repository, and its approach carries over to other
robots that talk to a base station over a similar protocol. The Atta-Bot hardware design
and firmware it models belong to that project and are credited as such.

The design rule behind everything here: **simulate the system, not the robot.** The
simulated robots speak the same UDP protocol as the real ones, on the same port, with
responses that match the ESP32 firmware character for character — so the real base
station cannot tell a simulated robot from a physical one, and code validated in
simulation is the code that runs on hardware.

```
   THE LAB                             WEBOTS
   ───────                             ──────
   ESP32 robot (C++ firmware)      →   attabot_firmware.py (one process per robot)
   C920 camera + AttaBot_Base      →   base_camera.py (Webots supervisor)
   UDP port 6060                   →   UDP 127.0.0.1:6060  (the same protocol)
```

## What is inside

| Layer | What it is | When to use it |
|---|---|---|
| `sim/` | 2D kinematic simulation in pure Python — a 1:1 port of the firmware's `ReactiveNav` and of the `EKFState` that lives in `utils.h` | Algorithm work. Runs in seconds, no GUI |
| `webots/` | 3D simulation with physics (ODE): motors, encoders, gyro, IR range sensors, robot-to-robot collisions | Anything where physics matters — traction, contact, timing |
| `tools/` | Experiment drivers, world generator, plotting, and a mock of the Webots `controller` module | Batch validation and figures |
| `ros2/` | A ROS 2 Jazzy container and a bridge node that republishes the base station's pose mirror as topics and TF | Looking at the swarm in rviz2, or feeding ROS tooling |

The Webots controllers **import** the navigation and EKF code from `sim/`. Webots
contributes physics and nothing else — there is one implementation of each algorithm,
not two that can drift apart.

## Results

### Navigating with no camera

The current firmware waits for the camera: if the overhead marker is occluded mid-run,
the robot stops and waits indefinitely. With `EKF_NAV` enabled, navigation switches to
the on-board EKF pose and finishes the run.

![EKF finishing a run after the camera dies](docs/img/ekf_blind_run.png)

Camera dies at segment 4, same seed for both:

| | arrived | final distance to goal |
|---|---|---|
| EKF-based navigation | yes | **47 mm** |
| current firmware behaviour (wait for camera) | no | 532 mm |

Over 30 randomized runs with the camera dropping out on 25% of segments
(`--scenario montecarlo`): **30/30 arrivals**, mean final distance 35 mm, EKF peak error
36 mm mean (62 mm worst) against 53 mm mean (128 mm worst) for dead reckoning alone.

One honest caveat, visible in the right panel above: on this particular seed the
filter's own error stays *above* pure odometry. The 2D model's wheels are cleaner than
a real robot's, so dead reckoning looks better than it has any right to over six
segments, while the filter pays for the 30 mm ArUco jitter it is fusing. The filter's
margin shows up where it should — across the 30-run Monte Carlo, and in Webots once the
measured per-robot asymmetries are switched on.

### Physics, with the real robots' defects

Validated headless on 2026-07-04:

- Goal navigation with full physics: arrives **6 mm** from the goal; `TURN` closes the
  loop with iterative IMU correction.
- On-board EKF: innovations of 30–37 mm against 30 mm of injected ArUco jitter — healthy.
  (Since 2026-12-22 the jitter is 6.8 mm per axis, measured in 803 windows of lab logs.)
- Blind goal navigation (`EKF_NAV` + a 12 s occlusion): avoided the obstacle without the
  camera and arrived **16 mm** from the goal; re-acquisition innovation 26 mm.
- With per-robot asymmetries active: Atta_1 mean innovation 87 mm, Atta_2 37 mm — the
  same direction as the lab, where Atta_1's marker is the worse one — and both arrive
  (31 mm / 14 mm).

### Swarm behaviour

![Three robots converging on the leader's ring](docs/img/congregation_3_robots.png)

Congregation, dispersion and line/wedge/circle formations run end to end with 4 robots.
Parking slots are recomputed as `LEADER_POSITION` messages arrive, exactly as in the
lab's protocol.

### Firmware parity

34 of the 37 firmware commands are replicated, with responses that match the real
firmware character for character, so the lab console, `ir_check.py` and the tooling
parse simulation and hardware identically. The three that are not ported, and why, are
listed in [docs/COMMAND_REFERENCE.md](docs/COMMAND_REFERENCE.md).

### Running the real firmware

The Python replica drifts every time the robot's firmware changes. The robots can run
the actual firmware instead, compiled for the PC from the robot repository (nothing is
copied here):

```bash
firmware_real/compilar.sh                 # ATTABOT_REPO=/path if it is not next to this repo
ATTABOT_REAL=1 webots webots/worlds/attabot.wbt
python3 tools/prueba_firmware_real.py     # headless check: MOVE, TURN, GT, ABORT_NAV
```

`robot_webots.cpp` runs `setup()` and `loop()` in lockstep with Webots, over the fake
hardware of the firmware's own tests. The motor model was fitted to encoder/PWM traces of
a real robot. Not modelled: the ESP32's real loop time, I2C stalls and packet loss; the
proximity curve and the colours are approximations. Without `ATTABOT_REAL` the replica
runs, which is still what supports `NAV_CONFIG|AVOID/IR_RANGE/PROP`.

## Quickstart

```bash
# 2D: algorithm validation, runs in seconds
python3 sim/ekf_sim.py --scenario montecarlo
python3 sim/attabot_sim.py --scenario congregation

# Webots: physics, GUI
flatpak run com.cyberbotics.webots webots/worlds/attabot.wbt
python3 webots/console.py            # command console, in another terminal

# Validate the controllers without opening Webots
python3 tools/mock_webots/harness.py

# The lab's REAL base station driving the simulation (produces PositionLogs/
# ConsoleLogs in lab format — start the base first, then Webots)
cd ../Atta-Bot-P_ed/Base && python AttaBot_Base.py --sim
flatpak run com.cyberbotics.webots webots/worlds/attabot.wbt

# End-to-end run of the above (goal nav + occlusion + congregation + checks)
python3 tools/experimento_base_real.py
```

`tools/mock_webots/` deserves a note: it is a mock of the Webots `controller` module
with minimal kinematics. Because the simulated firmware only ever touches that API
(`getDevice`, `step`, …), it can be handed the mock instead of Webots and have its whole
UDP protocol, state machine and EKF validated in seconds without a GUI. Several bugs
were caught there before the first real run.

When the real base station takes port 6060, `base_camera.py` detects it and drops into
**camera-only mode**: it emits detections (with each marker's measured jitter) to the
base over UDP and stops answering position requests itself. Commands are then typed into
the base's own console, exactly as in the lab (`1.GT|x|y`, `BASE.CONGREGATION|1`,
`BASE.OCCLUDE|10`).

On Arch Linux, use the Webots **flatpak** (`com.cyberbotics.webots`) — the AUR
`webots-bin` package segfaults on rendering start-up. Details in
[webots/TUTORIAL.md](webots/TUTORIAL.md).

## Documentation

| Document | What it covers |
|---|---|
| [docs/BUILDING_THE_SIM.md](docs/BUILDING_THE_SIM.md) | How the Webots simulation was built, step by step, assuming no Webots experience — architecture decisions, the PROTO, the two coordinate frames, and the mistakes worth not repeating |
| [docs/COMMAND_REFERENCE.md](docs/COMMAND_REFERENCE.md) | Every firmware command as the simulation answers it, captured against a 4-robot world |
| [webots/README.md](webots/README.md) | The Webots layer: architecture, console commands, per-robot profiles |
| [webots/TUTORIAL.md](webots/TUTORIAL.md) | Driving Webots itself, for someone who has never opened it |

## Relationship to the robot repository

- The Webots controllers speak **the same UDP protocol** as the real system (port 6060,
  `POSITIONGT`, `CONGREGATION`, `REQUEST_POSITION`…). The protocol reference is
  `Controller/AttaBot/AttaBot.ino` in the robot repository.
- `sim/ekf_sim.py` and the firmware's `EKFState` in `utils.h` are mirrors: a change to
  one must be replicated in the other, and validated with `tools/mock_webots/` plus the
  numerical cross-check.
- `webots/robot_profiles.json` holds the per-robot calibrations and noise **measured in
  the lab**. Update it whenever the robots are recalibrated.
- `ros2/` listens to the pose mirror the base station sends over UDP, so ROS sees the
  real lab and Webots as the same source. It reads `Base/configSystem.json` from the
  robot repository; `ros2/run.sh` mounts it into the container when it is present.

This repository was extracted from
[`Atta-Bot-P_ed`](https://github.com/eduardo00-fv/Atta-Bot-P_ed) at commit `e7077d6`
(2026-07-04); the earlier history of these files lives there, on the
`EKF_Descentralizado` branch.

> Prose and figures are in English; source comments and console output remain in Spanish,
> matching the lab's working language and the firmware they mirror.

## License

MIT, see [LICENSE](LICENSE). The license covers the code in this repository; the Atta-Bot
hardware design and firmware that the simulation models belong to the
[Atta-Bot](https://github.com/jcbrenes/Atta-Bot) project.
