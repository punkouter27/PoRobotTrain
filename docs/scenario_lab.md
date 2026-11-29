# Scenario lab (Unreal): hatch the trained brains and test them

The two apps have different jobs:

| Web app (`http://127.0.0.1:5080`) | Unreal app (`UnrealProject\R1Twin.uproject`) |
|---|---|
| Debugging and training with the R1 on its stand: train and validate skills, the skill library, every real-robot step (twin preview, read-only check, pre-flight, confirm, live mirror), health, setup and logs | **Scenario lab, simulation only**: load the brains the web app trained, put them in a scene, and see whether they hold up |

Unreal never trains and never connects to the physical robot.

## Start it

Open `UnrealProject\R1Twin.uproject` and press **Play** (`R1_Stand`), or run it standalone:

```powershell
& "C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor.exe" UnrealProject\R1Twin.uproject /Game/Project/Environments/Levels/R1_Stand -game -windowed -ResX=1600 -ResY=900
```

The lab needs no Python. The brains run inside Unreal through NNE (ONNX Runtime CPU, about 0.1 ms per step). Only
the **Walk (sim)** tab needs the behaviour service (`python -m robotcontrol.behaviours.service`).

## The Lab tab

| Section | What it does |
|---|---|
| **Brain** | One button per trained skill (Hold Centre, Look At, Nod Yes, Shake No, Glance Around). A skill that has not passed its validation gate is locked; click it to see why. Pick the size (10 / 20 / 30°) and run length (6 / 12 / 30 s), then **Play**. **Reload** picks up a skill you just trained in the web app. |
| **Place** | Where the virtual robot lives: **In a room** (an empty room around the stand) or **Outside (concrete)** (an open area with a concrete floor and expansion joints every 4 m). The robot lies on its back on the floor in both (see "Off the stand" below). Only the surroundings change, they are visual only, and the app remembers your pick. |
| **Target** | The orange ball that **Look At** follows. *Script* repeats the web app's demo sequence. *Manual*: the arrow keys or the Left / Right / Up / Down buttons move it. *Orbit* traces a figure-8 in front of the robot. A ball outside the trained reach (±40° yaw, ±20° pitch, capped by the size) is clamped, and the result card says so. |
| **Disturb** | **Push** the head (a real MuJoCo force on `head_yaw_link`, stronger than the 0.86 Nm yaw motor). Add 20–80 ms of **delay** and 0.5–2° of joint-angle **noise**, or weaken the head **motors** to 75 / 50 %. These test whether the brain copes. |
| **Timeline** | Chain skills into a scene: **+ Add current** appends the selected skill, size and length. **Play timeline** runs the steps in order, and **Loop** repeats them. |
| **Result** | Each joint's *is / should be / brain cmd*. The tracking error (now / mean / max) is shown next to the error the skill's validation gate measured, in amber when it is much worse. It also tells you whether the **real robot's safety envelope** would let the run continue, using the same rules as the runner: refuse to start unless the head faces forward within 10°, stop after a tracking error beyond 8° for 0.4 s (15° for 1 s on Look At), stop if any other joint moves more than 5°. |

The right column shows the **head camera** (`head_rgbd`: 58° vertical FOV, tilted 20° down, the robot itself hidden),
with a crosshair at the image centre. When Look At is working, the ball sits on the vertical line. **Joints (26)**
swaps the camera for the joint matrix. **STOP** stops the brain and the walk sandbox. **Details** shows URLab's
debug panels.

## Simulation tools (docs/sim_features.md)

Everything below is simulation only. The contract with the service and the web app is `docs/sim_features.md`; the
code is `R1PanelSim.cpp` (panel), `R1MotorModel.*`, `R1MotorAudio.*`, and the brain (`R1SkillBrain.cpp`).

| Tool | Where | What it does |
|---|---|---|
| **Motor sound** (#1, #17) | header chip **Sound 50 %** (cycles off / 25 / 50 / 100 %, remembered) | A procedural synth (no sound assets): whine pitch and loudness from the fastest joint, a buzz from the largest torque fraction, gear clicks when a joint reverses, thuds when a walking foot lands. While a torque fraction stays above `torque_alert_fraction` (0.8) for 0.2 s it beeps and shows a red **TORQUE ALERT** row. The head yaw motor (0.86 Nm) reaches that on big Look At steps. |
| **Physics overlay** (#2) | **Physics overlay** button on the sim card (remembered) | Lab: a ring around the head sized and coloured by the head torque, and one arrow per head joint showing which way it pushes. Walk: contacts and their forces (orange), CoM (white) and its ground point, the capture point (green inside the support polygon, red outside) and the support polygon (cyan). |
| **Heat + battery** (#5) | sim card, MOTORS | Hottest joint with a bar (ambient to limit + 10 °C, amber tick at warn, red at limit), battery %, minutes left and power. Lab: the C++ port of the motor model on the brain's joints, torque = `kp·(target − q) − kd·dq` clipped to effort. Walk: the service's thermal and battery blocks. Display only. |
| **Record dataset** (#7) | Lab sim card | Saves 60 head-camera frames (5 per second) to `datasets/unreal_head_cam/<stamp>/rgb/00000.png` with `labels.json` (head yaw / pitch, the ball's box projected into the 320×240 camera). |
| **Action view** (#15) | sim card, ACTION | Lab: the brain's raw action against the EMA-filtered one (alpha from `motor_model.json`) per head joint, with the jitter score. Walk: raw against filtered bars for every joint and **Apply filter** (`POST /walk/filter`). |
| **Scenario scripts** (#18) | Lab sim card, Walk tab **Scenario** row | Lab scripts are read straight from `RobotControl/scenarios/*.json` (`"target": "lab"`, or `-R1ScenariosDir=<path>`): the brain plays the skill at `size_deg` for `duration_s` and applies the `target`, `push`, `noise`, `delay` and `strength` steps on its own clock; the disturbances are restored at the end. Walk scripts come from `GET /scenarios` and run in the service (`POST /walk/scenario`). |
| **Taught poses** (#14) | Brain chips | `pose_<id>` skills from the web app load like the others (validation gate, SHA-256). They hold the head at the pose in `deploy.json` `"pose": {"yaw", "pitch"}` (rad) with command `[0,0,0]`. |

Walk tab additions: course **Procedural** with a seed (− / +), **New terrain** (fresh seed, restarts the sandbox) and
a difficulty; **Let go** (`free_hold`, the robot tips over); **Throw** a ball or a box from the front / left / right /
back; **Replay last 3 s** at 0.25× and **Auto replay on fall**. During a replay the camera flies free (WASD, Q / E
down / up, right mouse to look, Shift faster) and a banner shows the replay clock; it returns to the follow view
afterwards. The fall timeline plots the capture-point margin and the tilt of the last 3 s before the last fall, with
markers where it became unstable and where it fell, and the reason.

Layout: at 1600×900 the sim card sits in the right column (under the head camera on the Lab tab, at the top right on
the Walk tab). In a narrow window (e.g. 450×800) it moves under the panel.

## Same brain as the robot

`UR1SkillBrainComponent` (`R1SkillBrain.cpp`) mirrors `RobotControl/behaviours/head_skills.py`:

- **Inputs:** the same observation, `[q − default, dq, last_action, command]`, at the trained 50 Hz.
- **Outputs:** the same action, `default + action_scale · clip(a, ±5)`, then the soft limits.
- **Torque cap:** the runtime's `kp · |target − q| ≤ effort`.
- **Commands:** hold `[0,0,0]`; Look At `[yaw, pitch, 0]`; periodic skills `[sin, cos, size]`. Every skill ends with
  1 s of Hold Centre.

Only the head motors the skill owns are driven. The waist and arms are held at the stand pose.

A skill loads only when its `deploy.json` says `validation.passed` and `validation.policy_sha256` equals the
SHA-256 of its `policy.onnx`. This is the same gate the PC runner and the Jetson apply. The files come from
`RobotControl/models/head_skills/<skill>/` (override with `-R1SkillsDir=<path>`).
`python -m robotcontrol.training.validate_head_skill <skill>` writes `deploy.json`, and `--engine-json-only`
rewrites it from an existing `deploy.yaml`.

**View in Unreal** (web app Library): the lab polls the service every second (`GET /lab/poll`); a new request
reloads the skills (picking up a just-trained or rolled-back version), switches to the Lab tab and plays that skill.

While a Python client drives URLab, the lab lets go of the actuators and waits. That covers the web app's twin
preview with *Twin engine: Unreal*, the live mirror of a real run, and the walk sandbox.

## Off the stand: flat on its back (2026-11-29)

The lab plays behaviours **off the stand**. When the lab starts, and again at every **Play** and **Play timeline**,
the virtual robot is put flat on its back on the floor: the stand weld is switched off, the drawn stand is hidden,
and the pelvis is placed at the settled supine pose (3.7 cm up, chest up, tilted about 12 deg by the back pack;
measured in MuJoCo with `scene_stand.xml`, weld off, 4 s drop). The legs stay passive and the waist and arms are held
at the stand pose, as before. The camera orbits the robot on the floor.

When a Python client takes over (the web app's virtual-robot preview with *Twin engine: Unreal*, the live mirror,
the walk sandbox), the lab switches the stand weld back on, because those are stand runs.

The head brains were trained on the stand. Lying down changes the load on the neck, which is the point of the test;
their observation still gets the runtime's nominal upright gravity, as on the real robot's stand runner.
Code: `FR1UrlabBridge::SetFreeOnFloor` (`R1ArticulationBridge.cpp`), `UR1SkillBrainComponent::LieOnBack` (`R1SkillBrain.cpp`).

## The stand (web app runs and training)

The virtual robot hangs on the R1 EDU stand the way the real one does: two posts and a crossbar behind the robot
at mid-back height, an arm forward, and a hook that latches onto the back pack where the Jetson sits. Nothing is at
head height, so the head turns and nods freely. The stand is drawn only; the robot is held by a pelvis weld.
The geometry comes from `scripts/build_mjcf.py`. After changing it, rebuild the MJCF and re-import it into the
editor (the editor must be open):

```powershell
.venv\Scripts\python.exe scripts\build_mjcf.py
.venv\Scripts\python.exe scripts\build_web_twin.py --compress
.venv\Scripts\python.exe scripts\ue_remote.py scripts\ue_reimport_stand.py --timeout 400
.venv\Scripts\python.exe scripts\ue_remote.py scripts\ue_finalize_level.py
```

`ue_reimport_stand.py` replaces `/Game/Project/Agents/MuJoCoImports/scene_stand` in place. It needs
`scripts/patches/urlab_import_folder.patch` (applied by `scripts/setup_urlab.ps1`), which makes URLab put the
meshes next to the Blueprint instead of `/Game/MuJoCoImports`.

## Scripted check

`-PanelCapture=<dir>` runs an unattended scenario and saves a screenshot of each stage, then quits:

1. Look At following the orbiting ball, in the room and outside on concrete.
2. A push.
3. A four-skill timeline.
4. Shake No with 80 ms delay, 2° noise and half-strength motors.
5. The joint matrix.
6. The Walk tab.

The latest run is in `SCREENSHOTS/unreal_lab/`.
