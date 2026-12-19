# PoRobotTrain — Product Requirements Document

Current specification (non-training digital twin and hardware runner console).
All RL training and certified evaluation run in `../PoPunkouterSoftware` (`unite/tools/unite_train.py`, `unite_eval.py`); PoRobotTrain observes, calibrates, rehearses, and deploys finished brains on the Unitree R1 EDU (26 motors).

## 1. Vision & Scope

**Goal:** One local operator console where the **virtual robot** (headless MuJoCo + WebGPU 3D viewer) and the **real robot** (Unitree R1 over Ethernet) follow a strict safety ladder:

1. **Diagnose** the physical R1 (read-only telemetry, battery, motor temps, IMU, joint limits, robot code check).
2. **Rehearse** coded stand moves, installed head skills, or whole-body UNITE brains on the virtual R1 in MuJoCo.
3. **Gate & Copy** validated ONNX policies (`policy.onnx` + `policy.json` / `deploy.yaml`) and one-stage tickets to the Jetson via `skill_push` / `robot_gate`.
4. **Activate & Verify** on the physical R1 through progressive bring-up stages (`gantry` → `low_gain` → `supported_floor` → `free`), comparing real logs against virtual rehearsal (`sim_real_diff`, 5° tolerance).

## 2. Core Capabilities

- **3-Step Run Workspace (`/`):**
  - **Step 1 (Physical Robot Diagnostics):** Live link badge, hardware meters (battery, hottest motor, IMU), diagnostics check, Joints vs start comparison, 26-joint readout, robot kit sync, automatic pre-flight checks, and the red **STOP REAL ROBOT** (`Esc`) button.
  - **Step 2 (Virtual 3D Environment & Copy):** Switch stand / lying-flat / open-field scenes, pick any coded move, head skill, or UNITE brain, rehearse in MuJoCo with live WebGPU 3D playback, and push validated artifacts to the R1.
  - **Step 3 (Activate on Physical R1):** Service-enforced readiness gates, no-power check, explicit operator confirmation (modal or typed stage name), live measured mirror + sim ghost overlay, post-run log fetch & diff, and collapsible 26-joint manual inspection/jog.
- **Integrated Library:** Browse installed head skills (version history, promotion gates, rollback, share to UNITE) and whole-body UNITE brains (`unite/brains/`, acceptance check, direct load into Step 2).
- **Supine Calibration (CLI / API):** Lying-flat leg sweeps (`supine_tests.py`) and single-joint jog (`/jog`, `/move_joint`) are available via the behaviour service and CLI for sim-to-real calibration.
- **System (`/system`) & Diagnostics (`/diag`):** Health checks, fault/alarm log with CSV export, battery/temp/IMU views, policy versions, session limits (can only tighten), and browser/API runtime probes.

## 3. Safety Invariants

1. **Nothing physical moves unasked.** Diagnostics, snapshots, live view, and kit/policy copies are read-only.
2. **STOP always wins.** The red STOP button lives in Step 1 of Run (and binds `Esc`), requires no confirmation, halts real-robot jobs only, and confirms whether the stop reached the hardware. Simulation has its own Stop button.
3. **Virtual rehearsal and gates come first.** Real runs require fresh telemetry, passing diagnostics today, cool motors, no recent critical events, a validated brain matching its SHA-256, and explicit confirmation.
4. **Session limits only tighten.** Operator caps can restrict amplitude, frequency, or joint range fraction, never loosen built-in limits.
5. **Legacy policies stay grandfathered.** Existing legacy head skills and Level 0 policies stay runnable unchanged; all new brains use the UNITE 131-obs / 28-act role contract.
6. **Headless MuJoCo owns physics.** The browser 3D viewer only renders poses reported by the Python service (plus display-only Rapier slider contact warnings).
