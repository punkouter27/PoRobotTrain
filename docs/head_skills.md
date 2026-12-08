# Head skills: play on the twin, run on the R1

Head-skill brains are not trained here any more (owner decision 2026-12-03): they are trained and certified in
PoPunkouterSoftware and installed under `RobotControl/models/head_skills/<skill>/`.

Five reinforcement-learned head motions for the **stand phase**. Each one powers only the head motors it needs. Every
other motor stays off (real robot) or is held still (twins), and the runner aborts if any other joint moves more than 5°.

| Skill | Motors | What the policy does | Size (panel 10 / 20 / 30°) |
|---|---|---|---|
| **Hold Centre** | head pitch + yaw | Holds the head still facing forward, from any start within ±10° | ignored |
| **Look At** | head pitch + yaw | Turns to a target (yaw, pitch) and settles. The demo cycles centre, left, right, down, up, half-left. Later the camera supplies the target. | reach, max 30° |
| **Nod Yes** | head pitch only | Smooth "yes" nod, 2 s per cycle | max 15° |
| **Shake No** | head yaw only | Smooth "no" shake, 3 s per cycle | max 20° |
| **Glance Around** | head pitch + yaw | Centre, left, right, slightly down, centre, pausing at each (12 s cycle) | max 25° |

## One path, three places

1. **Install** a brain trained and certified in PoPunkouterSoftware under `RobotControl/models/head_skills/<skill>/`
   (check it first with `scripts/accept_brain.ps1`). Nothing is trained in this app.
2. **Play on the twin**: in the web app, once the skill is validated (Section 2 of the Run page, or *Play* in the
   Library view on Run at `/?do=library`). It runs through the same runner as the scripted behaviours.
3. **Run on the robot**: the usual four steps (twin preview with these exact settings → **COPY TO ROBOT →** in Section 2 → read-only check → pre-flight
   checklist → confirm in Section 3). Pushing copies the validated `policy.onnx` + `deploy.yaml` to
   `~/porobot/head_skills/<skill>/` on the Jetson (`behaviours/skill_push.py`). The robot kit also ships every
   validated skill.

The **Run** page (`/`; *Library* button in the header opens the consolidated Library view) shows the three steps side by
side. 1 Physical robot · Hardware & Joints: Connect, diagnostics, live view, Joints vs start, all 26 physical joint
angles, robot code version, pre-flight list, and the red STOP. 2 Virtual robot · 3D Environment (blue): switch between
the 3 virtual environments (On the stand / Lying on back / Open field), choose a behaviour and size, play it on the
virtual robot, and press **COPY TO ROBOT →** to push it to the R1. 3 Activate on Physical R1 (orange): *Check (no motor
power)*, then *Activate on R1*; once the R1 is connected it is drawn there only from its **measured** joint angles.
The gates between steps 2 and 3 are the same ones the service enforces. When the robot is not connected, step 3 says so
and its buttons stay off.

The robot must run the current `robotcontrol` package. After updating the PC, push it once with
`scripts\push_to_robot.ps1` (or **Update robot code** in the app once the R1 is connected), which builds the kit,
copies it and installs it, sending nothing to the motors.

## The web app: the Library

The **Library** lists every installed skill with its stored sessions: when, how much data (steps and hours of
simulated practice), ONNX size, accuracy, the check result, **▶ Play** (that exact session on the virtual robot),
**Results** (the validation report against the bars), **Make active** (rollback) and **Copy to robot** (no motion).
There is no Train button.

## Validation gate (nothing runs without it)

The brain's `validation.json`, `deploy.json` and the `validation` block of `deploy.yaml` come with it (written where it
was trained). A skill loads only when `validation.passed` is true **and** `validation.policy_sha256` matches the ONNX
file on disk. The PC and the Jetson both re-check this before loading.

| Check | Bar (mean tracking error vs. the skill's reference motion) |
|---|---|
| ONNX vs PyTorch actions | max difference < 1e-4 |
| Training env, nominal physics | hold 1.0°, look-at 2.0° (settled), nod/shake 3.0°, glance 4.0° |
| 8 randomised robots | hold 1.5°, look-at 3.0°, nod/shake 4.0°, glance 5.0° |
| **Runtime path**: the Jetson code (`TrainedHeadBehaviour` + `runner.run`) on the separate realistic twin (control delay, low-pass, back-EMF, sensor noise, compliant stand, head-only power) | same as randomised, no abort, other joints < 5° |

Retraining keeps the previous policy until the new one has been exported. A failed gate is shown with its reason
("FAILED GATE"), and the skill stays locked.

## Contract (training ≡ runtime)

`RobotControl/behaviours/head_skills.py` is the single source for both training and runtime. It is numpy-only and
compatible with Python 3.8 for the Jetson.

- **Joints:** the skill's powered joints, in the order (head_pitch, head_yaw).
- **Observation:** `[q − default (k), dq (k), last_action (k), command (3)]`.
- **Action:** `target = default + action_scale · clip(a, ±5)`, clipped to 90 % of the joint range.
- **Policy rate:** 50 Hz (`POLICY_DT` 0.02 s). The sim backend ticks at 200 Hz and the real one at 500 Hz, and both
  hold the last target between policy steps.
- **Command:** Hold `[0,0,0]`; Look At `[yaw, pitch, 0]` rad; periodic skills `[sin 2πt/T, cos 2πt/T, size]`, so
  the motion lives in the network and the panel's size scales it.

At runtime every target also passes the per-joint safety envelope (`JointSafetyChannel`): stale state (> 0.1 s), the
torque cap `kp·|target − q| ≤ effort` (0.86 Nm on head yaw), joint limits, and a tracking timeout against the
reference motion. The timeout is 8° for 0.4 s on the smooth skills and 15° for 1 s on Look At's target jumps. A
skill refuses to start unless both head joints are within ±10° of straight ahead. It ends with 1 s of Hold Centre,
and the head is released facing forward.

## Files

| Path | What |
|---|---|
| `RobotControl/behaviours/head_skills.py` | skill definitions, reference motions, ONNX runtime behaviour, validation-gate loader |
| `RobotControl/behaviours/skill_push.py` | copies a validated skill to the robot before the read-only check |
| `RobotControl/models/head_skills/<skill>/` | `policy.onnx`, `deploy.yaml`, `deploy.json`, `validation.json`, `model.pt`, `train_log.csv` |
| `src/PoRobotTrain.Client/Features/Library/LibraryPanel.razor` | Blazor Library panel (consolidated into the Run page) |

## Next steps (not built yet)

- Camera targets for **Look At**: the head camera (`head_rgbd`, 58° vertical FOV) plus a hand detector supplying
  `[yaw, pitch]` in place of the demo sequence. The policy and its contract stay the same.
- Off-stand skills need their own safety design before any leg or waist motor is powered on the real robot.
