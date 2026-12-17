# Behaviour service API

No training or brain evaluation here: brains are trained and certified in `PoPunkouterSoftware`. The service plays installed brains and coded moves on the virtual twin, diagnoses the physical R1, and runs gated hardware sessions.

`python -m robotcontrol.behaviours.service` (`127.0.0.1:8765`) is the backend of the **Blazor control UI** (`src/`), proxied by the .NET API under `/api/robot/...`.

All physics runs in headless MuJoCo inside the service (5 ms step, 50 Hz policy); the browser WebGPU 3D viewer renders poses reported by the service. All JSON bodies return `{"ok": false, "error": "..."}` (HTTP 400/404/409) on error.

## Core behaviour & telemetry endpoints

- `GET /status` — live telemetry (`virtual`, `real`, `practice`), active job, behaviours, skills, and `console` summary (`limits`, `limits_tightened`, `event_counts`, `preflight`).
- `POST /preview`, `POST /check`, `POST /run`, `POST /stop` — virtual preview, read-only robot check, powered robot run, and sim/job stop.
- `POST /monitor`, `POST /snapshot`, `POST /move_joint`, `GET /robot_view.png` — live read-only telemetry monitor, single snapshot, validated single-joint move, and server PNG fallback.

## Monitoring & diagnostics (read-only)

| Endpoint | Purpose |
|---|---|
| `GET /health` | Parallel service, data, robot, and job probes (`overall`: `ok` / `degraded`). |
| `GET /events?level=&kind=&limit=&since=` | Alarm and fault log (newest first; persisted to `logs/events/events.jsonl`). |
| `GET /power?source=` | Bus voltage history and estimated battery state of charge (`battery.json`). |
| `GET /history/temps?source=&window=` | 1 Hz per-joint motor temperature history (warn 55 °C, crit 65 °C). |
| `GET /imu?source=&window=` | Body orientation, tilt, stability, and yaw drift check. |
| `GET /camera.png?source=twin&mode=virtual` | Twin head camera PNG (`source=real` proxies `/camera/real`, 503 if disconnected). |
| `GET /versions` | Service version, repo commit, Python packages, and policy validation gates. |
| `GET /diagnostics?limit=20`, `POST /diagnostics/run` | Saved read-only hardware diagnostics runs (`RobotControl/user_data/diagnostics/`). |

## Safety, pre-flight & operator help

| Endpoint | Purpose |
|---|---|
| `POST /estop` | Hardware STOP for active real-robot jobs only (`robot`: `confirmed` / `unconfirmed` / `read_only` / `idle`). Does not stop virtual previews. |
| `GET /limits`, `POST /limits`, `POST /limits/reset` | Session caps (`amplitude_cap_deg`, `freq_cap_hz`, `joint_range_frac`, `motion_speed_scale`); can only tighten built-in defaults. |
| `GET /preflight[?scope=bench]`, `POST /preflight/reset` | Automatic pre-flight gate (robot reachable, fresh reading, diagnostics passed today, cool motors, no critical events, plus validated brain for `skill` scope). |
| `GET /docs`, `GET /docs/{name}` | Operator guides index (filtered to operator-facing `docs/*.md`) and markdown loader (`^[a-z0-9_]{1,60}$`). |

## Installed head skills (`look_at`, `nod_yes`, `shake_no`, `glance_around`)

| Endpoint | Purpose |
|---|---|
| `GET /skills` | Installed head skills, active version, stored version history, promotion stages, and what version is on the robot. |
| `GET /skills/detail?id=<skill>&version=<n>` | Validation gate report and training metadata for a version. |
| `POST /skills/activate {"behaviour", "version", "replace_proven"?}` | Activate a validated stored version (rollback). |
| `POST /skills/verify {"behaviour", "version", "note"?}` | Mark a physically passed version **stand-proven**. |
| `POST /skills/reject {"behaviour", "version", "note"}` | Reject a version back to `virtual_passed` with a note. |
| `POST /skills/push {"behaviour"}` | Copy active validated `policy.onnx` + `deploy.yaml` to the R1 (no motion). |
| `POST /skills/share {"behaviour", "version"?}` | Publish a portable head skill to the UNITE brain store. |

## UNITE brains & R1 bench (`RobotControl/behaviours/unite_desk.py`)

Only Complete brains (`portable: true` or `posture_portable: true`) inside `unite/brains` can be played, accepted, or staged. Endpoints requiring the physical robot return HTTP 409 (`needs_robot: true`) when disconnected.

| Endpoint | Purpose |
|---|---|
| `GET /unite/brains` | Local `unite/brains` library and store catalog (`unite/brains.json`). |
| `POST /unite/accept`, `GET /unite/accept?sha16=` | Run `scripts/accept_brain.ps1` in the background and poll the JSON verdict. |
| `POST /unite/play/start`, `POST /unite/play/command`, `POST /unite/play/stop`, `GET /unite/play` | In-app 50 Hz headless MuJoCo twin player (`BrainPlayer`) with clamped velocity commands. |
| `GET /unite/gate?path=`, `POST /unite/gate/push {"path", "stage"}` | `robot_gate` bring-up status and one-stage ticket push to `~/porobot/unite_brains/<sha16>/`. |
| `POST /unite/stage/start` | Start a stage on `sim` (`unite_runner --target sim`) or `real` (requires typed stage name, pre-flight, gate verdict, optional `active_joints`). |
| `POST /unite/stage/fetch_log`, `GET /unite/runs` | Fetch newest powered stage run `.npz` from the Jetson and list `logs/unite_runs/`. |
| `POST /bringup/report`, `GET /bringup/reports` | Rehearse matching stage on the twin, run `robot_gate diff`, record pass/fail report under `logs/bringup/`. |
| `GET /robot/kit[?refresh=1]`, `POST /robot/kit/update` | Compare Jetson `KIT_MANIFEST.json` against local `robotcontrol` hash and push updates (no motor power). |
| `GET /supine`, `POST /supine/run`, `POST /supine/fit`, `POST /supine/diff` | Lying-flat leg sweeps (`supine_tests.py`), leg calibration fit (`calibrate_sim`), and `sim_real_diff`. |
| `POST /jog` | Single-joint step (`0 < |step_deg| <= 5`) routed through `/move_joint` validation and safety gates. |
| `GET /camera/status`, `GET /camera/real` | Head camera service commands and JPEG frame proxy from the Jetson (`:8090/frame.jpg`). |
