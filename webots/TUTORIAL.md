# Quick Webots tutorial for AttaBot

The minimum needed to drive the simulation without ever having used Webots.
Everything here assumes the world `webots/worlds/attabot.wbt`.

## 1. Opening it

```bash
flatpak run com.cyberbotics.webots webots/worlds/attabot.wbt
```

or from the application menu ("Webots") followed by `File → Open World`.
(Home access is already configured through `flatpak override`.)

⚠ Do NOT use the AUR `webots` (`/usr/bin/webots`) — it segfaults on this machine.

⚠ **One instance at a time**: the robots use UDP ports 6060–606N, so a second Webots
running the same world kills its own controllers with "port already in use". Close the
extra one (`flatpak kill com.cyberbotics.webots`) and press ⏮ Reset on the survivor.

## 2. The window

```
┌───────────────┬──────────────────────────────┐
│ Scene Tree    │                              │
│               │        3D view               │
│               │                              │
│               │                              │
├───────────────┴──────────────────────────────┤
│ Console (stdout of every controller)         │
└──────────────────────────────────────────────┘
```

- **Scene Tree (left)**: every node in the world — `Atta_1`, `Atta_2`, the walls, the
  obstacle and `base_camera` (the virtual base). Expanding a node shows and edits its
  fields (`translation`, `customData`, …).
- **3D view (centre)**: the physical world.
- **Console (bottom)**: all stdout — the robots' `DEBUG` lines, the supervisor's `POS`
  lines, the `EKF innov` values. It is the equivalent of the lab's ConsoleLog.

## 3. Moving around the 3D view

| Action | How |
|---|---|
| Rotate the camera | drag with **left click** |
| Pan | drag with **right click** |
| Zoom | mouse **wheel** |
| Select a robot | click it (highlights, and marks it in the tree) |
| Follow a robot with the camera | select it → **View → Follow Object** |
| Lost the camera | **View → Reset Viewpoint** |

## 4. Simulation controls (top bar)

- ⏸ **Pause** / ▶ **Real time** / ⏩ **Fast** (as fast as the CPU allows — useful for
  long experiments; the robots behave identically, only the clock runs faster).
- ⏮ **Reset**: returns the world to its initial state **and relaunches the controllers**
  — this is how you "restart the robots" after editing Python code.
- The counter shows simulated time and the speed factor (e.g. `1.00x`).

## 5. Commanding the robots (the lab's "base")

With Webots running, in ANOTHER terminal:

```bash
python3 webots/console.py
```

then type commands in the lab console's format:

```
1.POSITIONGT|1800|1000      # goal navigation, robot 1
CONGREGATION.1              # congregation, leader = robot 1
OCCLUDE.10                  # camera blind for 10 s (watch the robot keep going)
BROADCAST.EKF_NAV|1         # navigate on the EKF pose (the "blind" mode)
1.MOVE|500                  # individual primitives
2.TURN|180
BROADCAST.CANCEL_CONGREGATION
```

The robots' replies appear in the **Webots console** (bottom).

### The headline experiment (EKF under occlusion)

```
BROADCAST.EKF_NAV|1
1.POSITIONGT|1800|1000
(wait ~6 s)
OCCLUDE.12
```

The robot keeps navigating without the camera, fusing encoders and gyro through the EKF.
Without `EKF_NAV|1`, an occluded camera leaves it waiting — the current firmware's
behaviour. To plot it: run `plot_ekfnav.py` over the log (see the README).

## 6. Useful visualisations (View → Optional Rendering)

- **Show DistanceSensor Rays** — draws each robot's IR rays, red when they detect
  something. The single most useful option for understanding avoidance.
- **Show Contact Points** — physical contact points (are they touching?).
- **Show Bounding Objects** — the actual collision geometry (cylinder plus casters).

## 7. Editing the world

- **Moving a robot or obstacle**: select it and edit `translation` in the tree (or drag
  the coloured arrows that appear on selection). Remember the mapping:
  `x_webots = x_cam/1000 − 1.2`, `y_webots = 0.775 − y_cam/1000`.
- **Adding another obstacle**: right-click `obstacle box` in the tree → Copy → Paste,
  then change its `translation`.
- **Adding another robot**: the `+` (Add) button → `PROTO nodes (Current Project)` →
  `AttaBot`. Change its `name` (Atta_3), its `customData` ("3") and its `translation`.
  The UDP port becomes 6060+3 automatically.
- **Saving**: `File → Save World` — ⚠ ONLY after a ⏮ Reset, otherwise you save the
  robots wherever they happened to stop.

## 8. Editing the robots' code

- `webots/controllers/attabot_firmware/attabot_firmware.py` — the "firmware".
- `webots/controllers/base_camera/base_camera.py` — the virtual camera and base.
- After editing: press **⏮ Reset** in Webots (this relaunches the controllers).
  If you touched the PROTO or the `.wbt`: `File → Reload World` (Ctrl+Shift+R).

## 9. Running without a GUI (automated validation)

```bash
flatpak run com.cyberbotics.webots --no-rendering --batch --minimize \
    --mode=fast --stdout --stderr webots/worlds/attabot.wbt
```

The `POS|id|x|y|θ` lines printed by the supervisor are the ground truth for metrics.
