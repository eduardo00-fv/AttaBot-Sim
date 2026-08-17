# Building the simulation from scratch

How this Webots simulation was built, step by step, assuming zero Webots experience.
Each section explains WHAT was done, WHY, and HOW to reproduce it.

---

## 0. Webots concepts (the bare minimum)

**Webots** is a robot simulator with a physics engine (ODE). Its pieces:

| Concept | What it is | In this project |
|---|---|---|
| **World** (`.wbt`) | A text file describing the scene: floor, walls, robots, lights | `webots/worlds/attabot.wbt` |
| **Node** | Everything in the world (a `Solid`, a `Robot`, a light), nested in a tree | walls, obstacle, robots |
| **PROTO** (`.proto`) | A reusable node "class" with parameters — define the robot once, instantiate it N times | `webots/protos/AttaBot.proto` |
| **Controller** | A program (Python/C++) running one per robot, talking to its motors and sensors through the `controller` API | `attabot_firmware.py` |
| **Supervisor** | A special Robot whose controller can read and modify EVERYTHING in the world (true poses, reset, …) | `base_camera.py` |
| **basicTimeStep** | The physics integration step in ms (ours: 8 ms; controllers sample every 16 ms) | `WorldInfo` |

**The life cycle**: Webots loads the world → launches one process per controller → each
controller loops on `robot.step(dt)` (advancing physics and refreshing sensors) → pressing
⏮ Reset relaunches the controllers.

**Units**: metres, radians, z-up coordinate system (ENU). The lab system uses mm,
degrees, and y-downwards — the conversions are part of the design (section 5).

## 1. The architecture decision (read before touching anything)

The tempting approach was "build a simulation of the AttaBot". What was done instead:
**replicate the lab SYSTEM**, with its three actors and its real protocol:

```
   THE LAB                         WEBOTS
   ───────                         ──────
   ESP32 robot (C++ firmware)  →   attabot_firmware.py (one per robot)
   C920 camera + AttaBot_Base  →   base_camera.py (supervisor)
   UDP port 6060               →   UDP 127.0.0.1:6060 (the very same protocol!)
```

The rules that made this cheap and trustworthy:

1. **Do not reimplement algorithms**: navigation (`ReactiveNav`) and the EKF were already
   ported and validated in `sim/` (the 2D simulation). The controllers IMPORT them.
   Webots only adds physics.
2. **The lab's own UDP protocol**: `POSITIONGT|x|y`, `REQUEST_POSITION`,
   `POSITION_RESPONSE|x|y|θ`, `CONGREGATION|leader|idx|n`… A simulated robot and a real
   one are indistinguishable to the base. The day it is wanted, the REAL base can drive
   simulated robots.
3. **The robots' world is the lab frame**: robots never see Webots coordinates. Only the
   virtual base converts.

## 2. Project structure

Webots imposes folder and naming conventions:

```
webots/
├── worlds/attabot.wbt          # the world
├── protos/AttaBot.proto        # the robot model
└── controllers/
    ├── attabot_firmware/
    │   └── attabot_firmware.py # MUST have the same name as its folder!
    └── base_camera/
        └── base_camera.py
```

A Robot's `controller "attabot_firmware"` field looks for
`controllers/attabot_firmware/attabot_firmware.py` relative to the world.

## 3. The world (attabot.wbt)

It starts with a header plus PROTO imports:

```vrml
#VRML_SIM R2025a utf8
EXTERNPROTO "../protos/AttaBot.proto"
```

The pieces, in order:

1. **`WorldInfo`**: `basicTimeStep 8` and the `contactProperties` — material pairs with
   their friction. Critical for a differential-drive robot: wheels with HIGH friction
   (`attabot_wheel`, μ=3), body and casters with NEAR-ZERO friction
   (`attabot_body`, μ=0.05) so the supports slide.
2. **`Viewpoint`** + **`DirectionalLight`**: initial camera and light.
3. **Floor and 4 walls**: `Solid` nodes with a `Shape` (what you see) plus a
   `boundingObject` (the collision geometry) and NO `physics` node (= static, infinite
   mass). A 2.4 × 1.55 m arena = the C920's field of view.
4. **Obstacle**: another box-shaped `Solid`.
5. **Robots**: PROTO instances with their initial pose and id:
   ```vrml
   AttaBot { translation -0.9 0.475 0  name "Atta_1"  customData "1" }
   ```
   `customData` is a free string the controller can read — we use it as the robot id
   (which defines its UDP port: 6060+id).
6. **The virtual base**: `Robot { name "base_camera" controller "base_camera" supervisor TRUE }`
   — a robot with no body, invisible, but with supervisor powers.

## 4. The robot (AttaBot.proto) — physical modelling

Measurements from the real firmware: cylindrical body r = 75 mm, Ø44.5 mm wheels on the
y axis at ±41.5 mm from the centre, IR sensors facing forward and at ±30°.

Anatomy of the PROTO:

- **Body**: `Pose { children [ Shape { Cylinder } ] }`, raised so it does not touch the
  floor.
- **Each wheel** is Webots' fundamental joint pattern:
  ```
  HingeJoint {
    jointParameters HingeJointParameters { axis 0 1 0  anchor 0 0.0415 0.02225 }
    device [
      RotationalMotor  { name "left wheel motor"  maxVelocity 25 }
      PositionSensor   { name "left wheel sensor" }     # ← the encoder
    ]
    endPoint Solid { ... wheel with boundingObject and physics ... }
  }
  ```
  A rotational motor's `PositionSensor` IS the encoder: it returns accumulated radians.
  mm = Δrad × wheel radius.
- **Casters**: instead of modelling a free-spinning caster wheel (a ball joint, fragile),
  two SPHERES fixed in the body's `boundingObject` with ~0 friction (via
  `contactMaterial "attabot_body"`). Standard trick — it is what the official e-puck does.
- **IR**: a `DistanceSensor` with `lookupTable [0 0 0.02, 0.25 0.25 0.02]` (returns
  metres with 2% noise, range 0.25 m). The controller flags an obstacle below 0.20 m.
- **IMU**: a `Gyro` node — it returns angular velocity (rad/s), INTEGRATED in the
  controller to obtain yaw, just like the real ICM-20948's DMP.
- **`physics Physics { density -1 mass 0.35 }`**: explicit mass (350 g).

## 5. The two coordinate frames (the part that confuses everyone)

| | Webots (world) | Lab ("camera") |
|---|---|---|
| Units | m, rad | mm, degrees |
| y axis | up (north) | DOWN (camera image) |
| Angle | CCW positive | **CW positive** |
| Origin | centre of the arena | top-left corner |

**Design rule: the robots live 100% in the lab frame.** There are only two conversion
points, and both are three lines long:

1. **The virtual base** converts the Webots pose → lab frame when answering:
   ```python
   x_lab = (x_w + 1.2) * 1000          # m→mm, origin moved to the corner
   y_lab = (0.775 - y_w) * 1000        # y flipped
   θ_lab = (-degrees(φ_w)) % 360       # CCW → CW
   ```
2. **The gyro** in the controller: `dθ_lab = −ω_z·dt` (the same sign flip).

With that, the kinematics in the lab frame stay textbook (`x += d·cosθ, y += d·sinθ`)
and ALL the code in `sim/` works untouched.

## 6. The robot controller (attabot_firmware.py)

A functional replica of the ESP32 firmware, ~350 lines:

1. **Setup**: read `customData` (the id) → bind UDP on `6060+id`; get the devices
   (`getDevice('left wheel motor')`…); `setPosition(inf)` on the motors = velocity mode.
2. **Main loop** (every 16 ms):
   ```
   robot.step(dt)          # advance physics
   sensor_tick()           # gyro→yaw, encoders→Δd, EKF.predict()
   motion_tick()           # TURN/MOVE/SETTLE state machine
   process incoming UDP    # non-blocking socket
   pending nav logic       # retries, blind-continue, telemetry
   ```
3. **Closed-loop TURN** (a port of the fix validated on hardware on 18 June): turn until
   the target minus 3° of brake lead → stop → settle 300 ms → measure the error → if
   |err| > 3°, iterative correction WITHOUT lead (up to 4 times).
4. **Goal-navigation cycle** (identical to the firmware): `REQUEST_POSITION` → a
   `POSITION_RESPONSE` arrives → `nav.step_pose()` decides (turn, advance) → queue
   TURN+MOVE → when done, repeat. The navigation is the `EKFNav` imported from
   `sim/ekf_sim.py`.
5. **On-board EKF**: `EKF.predict(Δd_encoders, Δθ_gyro)` every tick; `update_aruco()` on
   every reply from the base. The innovation (distance between prediction and
   measurement) is reported — it is THE health metric of the filter.
6. **`EKF_NAV|1` mode**: if the camera goes quiet for more than 1 s, navigation continues
   on `ekf.pose()` instead of waiting (the "semi-continuous ground truth" that will go
   into the firmware).

## 7. The virtual base (base_camera.py)

A supervisor replacing the lab's camera and console (~120 lines):

- **Discover robots**: walk the scene tree root's children, keep the nodes of type
  `AttaBot`, read their `customData`.
- **True pose**: `node.getPosition()` and `node.getOrientation()` (a 3×3 matrix;
  yaw = `atan2(R[3], R[0])`) → convert to the lab frame (section 5).
- **Answer `REQUEST_POSITION`** with the pose plus Gaussian noise matching the ArUco
  jitter measured in the lab (σ = 30 mm, 2°; per robot, from `robot_profiles.json`).
- **Console router**: UDP messages formatted as `robotId.instruction` (identical to the
  lab console) are forwarded to the target robot's port. Its own commands: `OCCLUDE.n`
  (n seconds without answering positions — simulates covering the camera lens) and
  `CONGREGATION.leader`.
- **Ground truth**: prints `POS|id|x|y|θ` every 0.5 s — the absolute truth for metrics
  and plots, something that does NOT exist in the lab and is free in simulation.

## 8. Per-robot asymmetries (robot_profiles.json)

Real robots are not ideal — each has its own personality, measured in the lab. Every
error is injected WHERE IT HAPPENS in reality:

| Real-world error | Where it is injected |
|---|---|
| Gyro with imperfect scale (Atta_1 under-reads by 2.3%) | `gyro_scale` multiplies the Gyro reading |
| CALIBRATE calibration residue | `yaw_scale_cal` multiplies afterwards (as the firmware does) |
| Badly calibrated PPR | `enc_scale` multiplies the encoder millimetres |
| Mismatched motors → drift | `motor_bias` unbalances the commanded speeds |
| Noisy ArUco marker (Atta_1's is worse) | `aruco_pos/ang_sigma` in the virtual base |

The EKF and the navigation know NOTHING about any of this — they suffer and compensate,
exactly as in the lab. A robot with no profile is ideal.

## 9. Running and validating

```bash
# GUI (look and play):
flatpak run com.cyberbotics.webots webots/worlds/attabot.wbt
python3 webots/console.py      # in another terminal: 1.POSITIONGT|1800|1000

# Headless (batch validation, faster than real time):
flatpak run --filesystem=home com.cyberbotics.webots \
  --no-rendering --batch --minimize --mode=fast --stdout --stderr \
  webots/worlds/attabot.wbt

# Without Webots (validate the controllers' LOGIC in seconds):
python3 tools/mock_webots/harness.py
```

The harness deserves an explanation: `tools/mock_webots/controller.py` is a **mock of
Webots' `controller` module** with minimal kinematic physics. Since the simulated
firmware only knows the API (`getDevice`, `step`, …), it can be handed the mock instead
of the real Webots and have the entire UDP protocol, state machine and EKF validated
without opening the GUI. Several bugs were caught this way before the first real run.

The headline experiment (EKF under occlusion):

```
BROADCAST.EKF_NAV|1
1.POSITIONGT|1800|1000
(wait ~6 s)
OCCLUDE.12
```

and to plot it: `python3 tools/plot_ekfnav.py <log> output.png`.

## 10. The real stumbling blocks (so as not to repeat them)

1. **AUR `webots-bin` segfaults** when rendering starts on rolling Arch (bundled Qt vs
   system Mesa, hybrid Intel+NVIDIA). Solution: the **flatpak**
   `com.cyberbotics.webots`, which ships its complete runtime. Give it home access:
   `flatpak override --user --filesystem=home com.cyberbotics.webots`.
2. **One instance of the world at a time**: UDP ports 6060+N belong to the system, not to
   Webots — two instances means "Address already in use".
3. **Running headless from scripts**: export `XAUTHORITY`, `DISPLAY=:0` and
   `XDG_RUNTIME_DIR=/run/user/1000` (non-interactive shells do not have them).
4. **matplotlib does not exist inside the flatpak**: that is why `sim/attabot_sim.py` and
   `sim/ekf_sim.py` import it inside try/except — the controllers only need the classes,
   not the plots.
5. **A controller's name MUST match its folder** (section 2).
6. **Save the world only after a Reset** — otherwise the robots get "saved" wherever they
   were standing.

## References

- Webots User Guide: https://cyberbotics.com/doc/guide/
- Webots Reference (nodes/API): https://cyberbotics.com/doc/reference/
- Official tutorial (chapters 1–6 cover everything here): https://cyberbotics.com/doc/guide/tutorials
