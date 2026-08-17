# Command reference — simulated firmware (Webots)

Captured on **2026-08-12** against `webots/worlds/attabot.wbt` (4 robots, a 2.40 × 1.55 m
arena) with `base_camera.py` acting as the base. The responses are the ones the
**simulated** robot sends back; they are built to match the real firmware
(`Controller/AttaBot/comandos.ino`) character for character, so that `ir_check.py`, the
console and the agent parse the simulation exactly as they parse hardware.

The clips live in `videos/comandos/`, which is **not versioned** (all of `videos/` is in
.gitignore). To regenerate them:
`python3 tools/grabar_clips.py [NAME ...]` — with no arguments it rebuilds all of them,
and each clip is a clean Webots start-up.

The recorder frames the scene with an **overhead** camera, similar to the lab's ArUco
view, and **restores the world's original `Viewpoint`** when it finishes: working by hand
in Webots is unaffected.

Three flatpak traps the script already works around, and which are worth not stepping on
again:

1. Webots only has access to **`home`**. A destination under `/tmp` makes it report
   «VIDEO LISTO» and **write no file at all**.
2. `pkill -f com.cyberbotics.webots` **kills itself** (its own command line contains the
   pattern) and leaves the instance alive holding ports 6060-6064; the next start-up dies
   with `status: 1`. Use `flatpak kill`.
3. A `Viewpoint`'s `fieldOfView` is the **horizontal** one, not the vertical, and the
   overhead orientation is **two** composed rotations (look down + roll). At angle 0 the
   frame comes out all sky-blue; with a single rotation the arena comes out standing up
   and cropped.

---

## Commands with visible behaviour (video)

Recorded at 1280×720, real pace (`--mode=realtime`).

| Command | Clip | Dur. | What you see |
|---|---|---|---|
| `MOVE\|mm` | `MOVE.mp4` | 8.0 s | a straight 500 mm advance |
| `TURN\|deg` | `TURN.mp4` | 8.9 s | a 90° turn in place, with the iterative IMU correction |
| `WAIT\|s` | `WAIT.mp4` | 15.2 s | advances, stops for 4 s, advances again |
| `RANDOMW\|s` | `RANDOMW.mp4` | 27.2 s | random walk using the firmware's angle/advance tables |
| `GT (POSITIONGT)\|x\|y` | `GT.mp4` | 29.6 s | segment-by-segment reactive navigation; reached (1762, 994) against a (1800, 1000) goal |
| `ABORT_NAV` | `ABORT_NAV.mp4` | 15.3 s | the same navigation, cut dead halfway (the «NAV: llegó» line never appears) |
| `CONGREGATION` | `CONGREGATION.mp4` | 43.2 s | all 4 robots gather on the leader's ring; follower 3 recomputes its parking slot as `LEADER_POSITION` messages arrive |
| *(reference)* | `EVASION.mp4` | ~32 s | the same route with healthy sensors: detects the box and goes around it |
| `SENSOR_MASK\|L/C/R\|1` | `SENSOR_MASK.mp4` | ~32 s | the same route with all three channels masked: blind, it rams the box |

The last two are a **comparison pair** and must be watched together: robot 1 leaves
(300, 300) heading for (1900, 300) and the box «obstacle box 3» sits at (1600, 300),
right on its axis. The only difference between the two clips is the mask. What the logs
say:

```
EVASION      DEBUG: ID: 1, DEADLOCK (3 evasiones) — escape comprometido +95°
             DEBUG: ID: 1, NAV: llegó a (1868.6,333.6)

SENSOR_MASK  [1] SENSOR_MASK: L=1 R=1 C=1 (1=ignorado)
             DEBUG: ID: 1, GT iniciado: goal=(1900,300)
             (no avoidance events · «NAV: llegó» never appears)
```

> **Two failed attempts before this one, worth keeping as a warning:**
>
> 1. With `RANDOMW` and the right IR masked, the random walk never crossed an obstacle —
>    zero avoidance events in the log. The video showed the mask applied and no effect
>    whatsoever. Hence the deterministic route straight at the box.
> 2. With the deterministic route but masking **only the centre** channel, the two clips
>    came out identical (both deadlocking after 3 avoidances, both arriving). The box is
>    wide and the side IRs still see it, so the robot avoids it either way. The mask
>    **does** work — `read_ir` reports that channel clear — but with that geometry it is
>    not observable. That is why the clip masks L, C and R.

## Commands with nothing to film (response only)

A video of these would be a robot standing still. The useful reference is the response:

```
→ 1.GET_STATUS
[1] STATUS|ID:1|State:4|NAV:0|Evading:0|Obs:0|Sensors:L0-C0-R0|Prox:-1|Thr:2
    |Mask:L0-C0-R0|Pos:(295.4,336.0,358.9)|Goal:(0.0,0.0)|Yaw:0.0|IMU:1
    |EKF:(304,304,360)|Cal:(ppr=550.00,yaw_s=1.0000)|EkfNav:0

→ 1.SENSOR_MASK|R|1
[1] SENSOR_MASK: L=0 R=1 C=0 (1=ignorado)

→ 1.SENSOR_THRESHOLD|C|25|SAVE
[1] SENSOR_THRESHOLD: C=25 (guardado)

→ 1.GET_YAW
[1] YAW|0.00|1|9.807

→ 1.SETPPR|612|SAVE
[1] PPR modificado y GUARDADO: 612.00 (Robot ID: 1)

→ 1.GETPPR
[1] Robot 1 - PPR actual: 612.00, Chip ID: SIM

→ 2.COUNT_MESSAGE ×3  ·  2.SEND_COUNT_MESSAGE
[2] Robot ID: 2, Total messages: 3

→ BROADCAST.CONFIG|START|255.255.255.255
[2] CONFIG|RECEIVED     [4] CONFIG|RECEIVED
[3] CONFIG|RECEIVED     [1] CONFIG|RECEIVED
```

Missing from that list are `PID`, `KFPID` and `RESET`, which answer exactly as the
firmware does (`PID modificado…`, `Filtro de kalman modificado`).

*(Response strings are reproduced verbatim: they are protocol, and they must match the
ESP32 firmware byte for byte.)*

### The detail that matters in that `STATUS`

Nobody had sent `REQUEST_POSITION`, and the robot still reports
`Pos:(295.4,336.0,358.9)` and `EKF:(304,304,360)` — its true starting position
(300, 300) with the ArUco jitter. That is the proof that **the 20 Hz `POSE` push works**:
the base pushes the pose without anyone asking, and that both initialises and corrects
the EKF. Before this change the field would have read `Pos:(0.0,0.0,0.0)` until the first
`REQUEST_POSITION`, which in the lab takes between 15 and 23 s.

`Prox:-1` is deliberate: the firmware reports the APDS9960's raw proximity there (0..255)
and the simulation does not model that sensor — it measures distance. The format is
respected and the value says, honestly, "I do not have it".

After `CONFIG|START`, `Thr:25`, `Mask:L0-C0-R1` and `ppr=612.00` survive. That is
correct: `HandleConfig` clears navigation, congregation and the EKF, but does **not**
touch masks, threshold or calibration.

## Not ported

| Command | Why |
|---|---|
| `CHECK_OBSTACLE` | needs `IsRobotObstacle` plus the `IDENTIFY_OBSTACLE` state. It is the only remaining behavioural gap |
| `SELFTEST` | dead motor/encoder diagnostics; in an ideal simulation it always passes |
| `COLOR_READ` | returns the APDS's raw RGBC; the simulation receives colour as a label |

`MEET`, `DISPERSE` and `FORMATION` **are** ported, but cannot be filmed with
`base_camera` alone: they depend on the 1 Hz `NEIGHBOR_POSITIONS` broadcast, which is
emitted by the real base (`AttaBot_Base.py --sim`).
