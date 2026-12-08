# UI Guide — What Everything Does

Quick reference to every bar, section, button, panel, and tool in the PoRobotTrain console.

## Top Bar

- **Run** — Returns to the main Run page (`/`), which holds the 3-step robot workflow, the Library, and the Tools.
- **R1 status chip** (`R1 connected` / `R1 not connected`) — Shows live connection status and opens the **System** page (`/system`) for health, power, temperatures, logs, versions, and session limits.
- **User email / Sign out** — Shows the signed-in operator (`operator@localhost` in local loopback mode) and signs out when Microsoft Entra sign-in is configured.
- **?** — Opens this Help drawer. Use the dropdown at the top of the drawer to read deeper technical docs.

## Run Page Header

- **Run** — Shows the 3-section workflow (Section 1: Physical robot · Section 2: Virtual 3D environment · Section 3: Activate on R1) plus the 26-joint panel below.
- **Library** — Opens the consolidated Library right inside Run (head skills, stored training sessions, validation benchmarks, promotion gates, and whole-body UNITE brains).
- **Tools · One joint** — Stand tool to jog a single joint by ±1° or ±5° (virtual or real) and inspect both the R1 head camera and simulated head camera.
- **Tools · Leg sweeps** — Lying-flat tool to run slow, low-gain leg sweeps, tune the virtual robot's leg joints against the real R1, and compare logs.

---

## Section 1 · Physical Robot — Diagnostics (Teal Card, Read-Only)

Everything in Card 1 is read-only hardware verification and diagnostics. Nothing here powers a motor.

- **R1 CONNECTED / NOT CONNECTED pill** — Live link state to the physical R1 over Ethernet.
- **Hardware facts** — Connection status, battery bus voltage, hottest motor temperature, IMU body tilt (`roll / pitch / yaw`), and active motor count (`X/26`).
- **Connect / Read again** — Queries the physical R1 once to refresh all 26 joint angles, motor temperatures, battery voltage, and IMU readings.
- **Run diagnostics** — Runs a full read-only hardware check (connection, battery, temperatures, joint limits, IMU) and lists every check row.
- **Joints vs start** — Opens a slide-over drawer comparing all 26 current physical joint angles against where the next run starts them (green = near, amber = off, red = too far).
- **Physical joint positions** — Collapsible summary of all 26 measured joint angles grouped by Head, Waist, Left/Right Arm, and Left/Right Leg.
- **Robot code** — Checks whether the R1's `robotcontrol` kit matches this PC, with **Update robot code** to push the latest package (no motor power).
- **Pre-flight** — Live safety checklist (software validation, virtual preview, network link, fresh reading, cool motors, diagnostics, recent E-stop).
- **STOP REAL ROBOT (Esc)** — Immediate hardware emergency stop for any active real-robot job. Always enabled and responds to the `Esc` key.

---

## Section 2 · Virtual Robot — 3D Environment & Copy to Robot

Run any behaviour safely in MuJoCo simulation and copy it onto the physical robot hardware.

- **Environment selector** — Switches the 3D virtual scene (and auto-matches when you pick a behaviour):
  1. **1 · On the stand** — R1 hanging upright from the metal test stand in the workshop.
  2. **2 · Lying on back** — R1 lying flat on its back on a padded floor mat.
  3. **3 · Open field** — R1 standing free in an open outdoor arena with distance rings.
- **Behaviour dropdown** — Single list of every runnable behaviour grouped by environment (coded head moves, trained head skills, and whole-body UNITE brains).
- **Size / Command / Seconds** — Amplitude chips (`10° / 15° / 20° / 30°`) for head skills; velocity commands (`vx`, `vy`, `wz`) and stage duration (seconds) for whole-body brains.
- **Stage chips** (open-field brains) — Bring-up progression (`gantry` → `low_gain` → `supported_floor` → `free`). Each stage unlocks after the previous one passes.
- **3D Viewer controls**
  - **Sim ghost** — Shows the simulated pose as a translucent blue ghost when comparing against the real robot.
  - **Map: status / thermal / torque / error** — Cycles color overlays on the 3D robot (joint limit status, motor heat, torque load, or sim-vs-real error).
  - **Cable** — Draws the visual umbilical cable and snag clearance in stand mode.
  - **Bloom** — Toggles selective WebGPU glow on faults and alerts.
  - **Legend & Silk.NET FK** — Color key and live 3D coordinates of the right hand, left hand, and face.
- **▶ Play … on the virtual robot** & **■ Stop** — Runs or stops the selected behaviour in headless MuJoCo simulation and animates the 3D twin. Nothing physical moves.
- **COPY TO ROBOT →** — Copies the validated policy file (and one-stage ticket for whole-body brains) onto the physical R1 hardware and prepares Section 3 for activation. Nothing moves.
- **Job log** (brains) — Live tail of the running simulation or robot job output.

---

## Section 3 · Physical Robot — Activate & Control (Orange Card)

All physical robot actions beyond diagnostics live inside Card 3.

- **Readiness gates** — Live checklist showing every service-enforced prerequisite (virtual preview, R1 connected, copied to R1, pre-flight checks, no-power check, or brain stage gate checks).
- **Check (no motor power)** (head skills) — Runs the behaviour read-only on the R1 to confirm telemetry and safety before powering motors (valid 5 minutes).
- **▶ Activate … on R1** — Starts the powered heuristic move or ONNX behaviour on the physical R1 after explicit confirmation (modal confirm for head skills; typing the stage name for whole-body brains).
- **Ghost checkbox** (when R1 connected) — Overlays the virtual robot pose on the real R1 3D view; purple highlights joints differing by more than 2°.
- **After the run · Compare & Record** (whole-body brains) — **Fetch this run's log from the R1**, compare it against the virtual rehearsal (5° agreement bar), and record **Pass**, **Fail**, or **Compare only**.
- **Manual joint control (26 joints & live view)** — Collapsible section inside Card 3 with **Live view (30 s)** (5 Hz measured joint stream, no motor power) and the 26-joint pose bars / optional armed single-joint sliders with Rapier collision check.

---

## Library View (`Library` Button in Run Header)

No training happens in PoRobotTrain; brains are trained and certified in `PoPunkouterSoftware` and managed here.

- **Head skills tab**
  - **Kind filters** (`All`, `Stand behaviours`, `World behaviours`, `Legacy`) — Filter head skills by deployment category.
  - **Use** — Loads the skill into the Run view.
  - **Copy to robot** — Pushes the active ONNX brain to the R1 (no motion).
  - **Share to UNITE** — Publishes portable world behaviours to the shared UNITE brain store.
  - **Sessions (N)** — Expands all stored training versions with metrics, gates, **▶ Play** (runs that exact session on the virtual robot), **Results** (benchmark bars), **Mark stand-proven**, **Reject…**, and **Make active** (version rollback).
- **Whole-body brains tab**
  - **Brain library & Brain store** — Lists local UNITE brains in `unite/brains` and shows fetch commands for published store brains not yet on this PC.
  - **3D player + Scene & Command sliders** — Preview any whole-body brain directly on `auto / stand / ground / gantry / supine` scenes with live command sliders.
  - **Use on Run** — Loads the selected brain directly into the Run view's 3-step workflow.
  - **Run acceptance check** — Runs `accept_brain.ps1` on the virtual twin and updates the `ACCEPTED` verdict.

---

## System (`/system`) & Diagnostics (`/diag`)

- **System (`/system`)** — Robot health verdict, service/bridge checks, battery & power estimate, motor temperature trends, IMU stability check, software & policy versions, filterable Alarm & Fault log with CSV export, robot code row, and **Session limits** (optional stricter software caps).
- **Diagnostics (`/diag`)** — Live probes of the API, behaviour service, WebGPU/WebGL2 browser runtime, 3D assets, FK self-test, and Entra auth status.
