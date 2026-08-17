# AttaBot in Webots

3D simulation with real physics (motors, encoders, gyro, robot-to-robot collisions)
speaking **the same UDP protocol as the lab**. The navigation and EKF algorithms are the
same validated ports from `sim/` — Webots contributes physics and nothing else.

## Architecture

```
┌────────────────────────┐  UDP 127.0.0.1:6060   ┌──────────────────────────┐
│ base_camera.py         │◄──────────────────────│ attabot_firmware.py (×N) │
│ (Webots supervisor)    │  REQUEST_POSITION     │ (one controller per robot│
│ = virtual ArUco camera │──────────────────────►│  on port 6060+id)        │
│   + console router     │  POSITION_RESPONSE    │ ReactiveNav + EKF from sim/│
└────────────────────────┘  (pose + σ30mm jitter)└──────────────────────────┘
        ▲ commands "robotId.instruction" (the lab console's own format)
        │ echo -n "1.POSITIONGT|1800|1000" | nc -u -w0 127.0.0.1 6060
```

- The coordinate frame is the lab's "camera" frame: origin at the top-left corner,
  x across, y downwards, angles clockwise. Arena 2.4 × 1.55 m — the C920's field of view.
- The virtual base adds the measured ArUco jitter (σ = 30 mm, 2°) and supports
  **camera occlusion** on demand (`OCCLUDE.10`) for testing the EKF.
- `BROADCAST.EKF_NAV|1` switches navigation from the ArUco pose to the EKF pose (the
  "semi-continuous ground truth" mode to be validated on hardware).

## Running it

```bash
# Normal GUI (if the native package works):
webots webots/worlds/attabot.wbt

# ⚠ On Arch, the AUR webots-bin segfaults when rendering starts (bundled Qt vs
# rolling Mesa). Workaround: the flatpak, which ships its full runtime:
flatpak install flathub com.cyberbotics.webots
flatpak run --filesystem=home com.cyberbotics.webots webots/worlds/attabot.wbt

# Headless (validation without a GUI):
flatpak run --filesystem=home com.cyberbotics.webots \
    --no-rendering --batch --minimize --mode=fast --stdout --stderr \
    webots/worlds/attabot.wbt
```

## Console commands (UDP to 127.0.0.1:6060)

```bash
echo -n "1.POSITIONGT|1800|1000" | nc -u -w0 127.0.0.1 6060   # goal nav, robot 1
echo -n "CONGREGATION.1"         | nc -u -w0 127.0.0.1 6060   # leader = robot 1
echo -n "OCCLUDE.10"             | nc -u -w0 127.0.0.1 6060   # camera blind for 10 s
echo -n "BROADCAST.EKF_NAV|1"    | nc -u -w0 127.0.0.1 6060   # navigate on the EKF pose
echo -n "1.MOVE|500"             | nc -u -w0 127.0.0.1 6060
echo -n "2.TURN|180"             | nc -u -w0 127.0.0.1 6060
echo -n "BROADCAST.CANCEL_CONGREGATION" | nc -u -w0 127.0.0.1 6060
```

The supervisor prints `POS|id|x|y|θ` (true pose, camera frame) every 2 s — the ground
truth for metrics.

## Per-robot asymmetries (`robot_profiles.json`)

Each simulated robot inherits **the measured personality of its physical counterpart**
(lab calibrations of 2026-06-18): gyro scale error plus calibration residue
(`yaw_scale_cal`), PPR residue (`enc_scale`), motor imbalance (`motor_bias`), and the
ArUco jitter of *its own* marker (`aruco_*_sigma` — Atta_1's marker is worse than
Atta_2's, as in the lab). An id with no profile is an ideal robot. Edit the JSON and
press ⏮ Reset to apply.

Each error is injected **where it happens in reality**, and neither the EKF nor the
navigation is told about any of it — they suffer and compensate, exactly as in the lab.

## Validated (2026-07-04, headless)

- Goal navigation with real physics: arrived **6 mm** from the goal, `TURN` with
  iterative correction.
- On-board EKF: innovations of 30–37 mm against σ = 30 mm of jitter (healthy).
- Two-robot congregation with parking v2 (staging area plus a slot on the follower's
  side).
- Blind goal navigation (`EKF_NAV` + `OCCLUDE 12s`): avoided the obstacle with no camera
  and arrived **16 mm** from the goal; re-acquisition innovation 26 mm.
- With asymmetries active: Atta_1 mean innovation 87 mm, Atta_2 37 mm — the same
  direction as the lab, where the bad marker is punished — and both arrive (31 mm / 14 mm).

## Pending / ideas

- Connect the **real** `AttaBot_Base.py` (replacing its vision source with the
  supervisor) to test the complete base station against simulated robots.
- A textured ArUco marker plus a rendered overhead camera, to exercise the actual cv2
  detection — today the pose comes from the supervisor with noise added.
