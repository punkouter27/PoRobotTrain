# Behaviour service API: voice, operator console, installed brains

No training or brain evaluation here (owner decision 2026-12-03): brains are trained and certified in
PoPunkouterSoftware. The service plays installed brains, diagnoses the robot and moves parts on the stand.

`python -m robotcontrol.behaviours.service` (127.0.0.1:8765) is the backend of the **Blazor control UI** (`src/`),
through the .NET API proxy at `/api/robot/...`.

**Web app, 2026-12-07 (owner request).** The Blazor UI no longer has screens for: voice and the "Ask R1" box
(section 1, `/assistant/...`), motions, poses, modes and the timeline editor (#7, #11-#14), the calibration wizard
(#15), network and connection profiles (#17), the head-camera card on System (#5), the gap check (`/runs`, `/gap`)
and taught poses (`/poses`). The service endpoints below still exist and are still forwarded under `/api/robot/...`;
only the UI was removed. Session limits (#10) moved to System (with Advanced).

All physics is headless MuJoCo inside the service (5 ms step, 50 Hz policy); the web app's WebGPU 3D viewer only draws
the poses the service reports. The existing endpoints (`/status`,
`/preview`, `/check`, `/run`, `/stop`, `/monitor`, `/snapshot`, `/move_joint`, `/robot_view.png`) are unchanged.
All bodies are JSON. Errors come back as `{"ok": false, "error": "..."}` (HTTP 400/404/409).

| Feature | Service | .NET API (Blazor) |
|---|---|---|
| Voice intent | `POST /assistant/interpret` | `POST /api/robot/assistant/interpret` |
| Installed skills (brains) | `GET /skills` | `GET /api/robot/skills` |
| Sim-vs-real gap check | `GET /runs`, `POST /gap` | `GET /api/robot/runs`, `POST /api/robot/gap` |
| UNITE brains, R1 bench (section 9) | `/unite/...`, `/bringup/...`, `/supine/...`, `/jog`, `/camera/...` | the same paths under `/api/robot/` |

---

## 1. Voice commands + spoken replies (idea #11)

Speech to text and text to speech run in the client:

| | Speech to text | Text to speech |
|---|---|---|
| Blazor | Web Speech API `SpeechRecognition` (Chrome/Edge), fallback Whisper `Xenova/whisper-tiny.en` via Transformers.js (local) | `speechSynthesis` |

The recognised text is interpreted into a **suggestion**. Voice never starts, checks or runs a robot behaviour;
the client fills in the selection exactly as a click would, and Steps 1 + 2 + the confirm dialog still gate any run.

### `POST /assistant/interpret`

Request: `{"text": "nod the head twenty degrees", "arm_unlocked": false}`

Response (always HTTP 200):

```json
{
  "ok": true,
  "kind": "behaviour",            // "behaviour" | "joint" | "unknown"
  "id": "neck_nod",               // behaviour id (kind=behaviour)
  "label": "Neck Nod",
  "amplitude": 20.0,              // snapped to 10/20/30 and the behaviour's max, or null
  "joint": null,                  // joint name (kind=joint)
  "deg": null,                    // clamped slider target (kind=joint), or null
  "blocked": false,               // arm behaviour while arm motions are locked
  "score": 0.82,
  "note": "Neck Nod at 20°. Still needs Step 1 (virtual) and Step 2 (check) before any run.",
  "say": "Neck nod, twenty degrees, selected. Run it on the virtual robot first."
}
```

`note` is what the panel shows. `say` is what the client speaks: short and spoken-friendly, no symbols.
The service matcher (`robotcontrol/behaviours/voice_intent.py`) is lexical and deterministic. The Blazor UI keeps
its MiniLM matcher (`assistant.js`) and fills in the same fields, including `say`, with the same templates.

Spoken reply templates:

| kind | `say` |
|---|---|
| behaviour | `"{label}, {amplitude in words} degrees, selected. Run it on the virtual robot first."` (no amplitude: drop that part) |
| behaviour, blocked | `"{label} needs arm motions unlocked first."` |
| joint | `"Use the {label} slider."` / stand-locked: `"{label} is locked on the stand."` |
| unknown | `"Sorry, I did not catch a safe motion. Try: turn the head twenty degrees."` |


---

## Operator console (sections 4-7)

Twenty Explore-style operator features, served by `robotcontrol/behaviours/console.py` (with `telemetry_log.py`,
`motions.py`, `ops.py`, `chat.py`). The .NET API forwards every path below unchanged under `/api/robot/...`
(for example `GET /api/robot/health`, `POST /api/robot/motions/play`), query string and body included.

Safety contract, which the client must keep:

- Read-only features (health, events, history, power, IMU, camera, versions, network, docs, chat) never command a motor.
- Motions, poses and modes power several joints at once, so they run **only** on the simulated stand twin: target
  `practice` (practice twin) or `sim` (headless, shown as the virtual robot). Target `real` is refused with HTTP 400 and a reason. Never offer it as a choice.
- The pre-flight checks and the session limits only add restrictions to the robot gates; they never remove one.
- `POST /estop` is the software STOP for the real robot only. The remote (L2+B for 5 s) stays the hardware emergency stop; clients say so next to the button.

`GET /status` gains a `console` object, so clients can show these without extra polling:

```json
"console": {
  "limits": {"amplitude_cap_deg": 30.0, "freq_cap_hz": 0.5, "joint_range_frac": 0.9, "motion_speed_scale": 1.0},
  "limits_tightened": [],
  "event_counts": {"info": 3, "warn": 1, "critical": 0},       // last 10 min
  "recording": {"active": false, "source": null, "samples": 0, "elapsed_s": 0.0},
  "player": {"running": false, "kind": null, "name": null, "t": null},
  "preflight": {"complete": false, "open": 1, "reason": "Robot reachable (192.168.123.164:22)"}  // cached checks
}
```

`/run` and `/move_joint` (target `real`) now also need the pre-flight checks to pass; the refusal reason is
`"pre-flight checks not passing: <first failing checks>"`. Practice runs do not need it. `/preview`, `/check` and
`/run` refuse params above the session caps (HTTP 400, reason names the cap). `/move_joint` clamps its target to
the session's joint range fraction.

| # | Feature | Endpoints |
|---|---|---|
| 1 | Health summary | `GET /health` |
| 2 | Alarm and fault log | `GET /events?level=&kind=&limit=&since=` |
| 3 | Battery and power | `GET /power?source=` |
| 4 | Temperature trends | `GET /history/temps?source=&window=` |
| 5 | Camera | `GET /camera.png?source=twin&mode=virtual` |
| 6 | Versions | `GET /versions` |
| 7 | Modes | `POST /mode` |
| 8 | E-stop | `POST /estop` |
| 9 | Joystick | (removed 2026-12-03 with the walk sandbox) |
| 10 | Session limits | `GET /limits`, `POST /limits`, `POST /limits/reset` |
| 11 | Poses | `GET /poses`, `POST /poses/preview` |
| 12 | Record and replay | `POST /motions/record/start`, `POST /motions/record/stop`, `GET /motions/record`, `POST /motions/play`, `GET /player`, `POST /player/stop` |
| 13 | Timeline editor | `GET /motions/{name}`, `POST /motions/check`, `POST /motions/save`, `POST /motions/delete` |
| 14 | Local action store | `GET /motions`, `GET /motions/{name}/export`, `POST /motions/import` |
| 15 | Calibration wizard | `POST /calibration/capture`, `POST /calibration/save`, `GET /calibration/offsets` |
| 16 | IMU check | `GET /imu?source=&window=` |
| 17 | Network | `GET /network`, `POST /network/test`, `POST /network/profiles`, `POST /network/profiles/delete`, `POST /network/active` |
| 18 | Pre-flight checks (automatic; manual ticks removed 2026-12-01) | `GET /preflight`, `POST /preflight/reset` |
| 19 | Docs | `GET /docs`, `GET /docs/{name}` |
| 20 | Chat assistant | `POST /assistant/chat`, `GET /assistant/chat/history?session=`, `POST /assistant/chat/reset` |

`source` is `real`, `practice` or `virtual`. When it is left out, the first one with data is used, in that order.

---

## 4. Monitoring (read-only)

### `GET /health`

Probes run in parallel, each with a short timeout (the whole call takes well under 1 s).

```json
{"ok": true, "overall": "ok", "failing": 0, "checked_at": 1795274707.2,
 "rows": [{"section": "Services", "name": "Robot SSH (192.168.123.164:22)", "ok": false, "optional": true, "ms": 501.3,
           "detail": "192.168.123.164:22 TimeoutError"}]}
```

Sections: `Services` (service, robot SSH, robot state stream), `Data` (joint map, poses, motions, docs, one row per policy with its validation gate), `Robot` (critical events in the last
10 min, motor temperatures, battery), `Jobs`. `overall` is `degraded` if a non-optional row fails. Show optional
failures as OFF, not FAIL.

### `GET /events`

`{"ok": true, "events": [{"id": 7, "at": 1795274707.1, "level": "critical", "kind": "estop", "message": "STOP pressed: stopped run on the real robot (confirmed)", "source": "real", "joint": "head_yaw"}], "counts": {"info": 3, "warn": 1, "critical": 1}}`

Newest first. `level` filters at that level and above (`info` < `warn` < `critical`). Kinds: `temperature`
(55 C warn, 65 C critical), `limit` (within 2 deg of a joint limit), `power` (cell voltage under 3.5 V), `job`,
`fault` (a job failed), `trip` (a safety abort), `estop`, `mode`, `limits`, `preflight`, `calibration`. Alarms
are de-duplicated per joint and source (60 s). The service also appends them to `logs/events/events.jsonl`.
Clients export the filtered list as CSV.

### `GET /history/temps`

1 Hz samples over the last `window` seconds (at most 600):

```json
{"ok": true, "source": "real", "warn_c": 55, "crit_c": 65, "joint_names": ["left_hip_pitch", "…26"],
 "t": [-59.0, -58.0, "…"],                // seconds relative to now
 "series": [[38, 38, "…"], "…26 rows"],   // per joint, aligned with t
 "latest": [38, "…"], "peak": [40, "…"], "rate_c_per_min": [0.2, "…"],
 "hottest": {"joint": "head_yaw", "temp_c": 41}}
```

`latest`, `peak`, `rate_c_per_min` and `hottest` are present only when there are samples.

### `GET /power`

```json
{"ok": true, "source": "real", "available": true, "latest_v": 51.6, "cell_v": 3.97, "soc_pct": 77.0,
 "trend_v_per_min": -0.02, "minutes_left": 140.0, "low": false, "series_cells": 9,
 "assumption": "state of charge estimated from bus voltage, generic Li-ion curve, 9S pack",
 "current_a": null, "current_note": "the low-level state stream does not report pack current",
 "t": [-120.0, "…"], "bus_v": [51.9, "…"]}
```

`soc_pct` is an **estimate**: label it so and show `assumption`. The cell count comes from
`RobotControl/configs/battery.json`. `minutes_left` needs at least 60 s of falling voltage, otherwise it is `null`.

### `GET /imu`

```json
{"ok": true, "source": "real", "available": true, "verdict": "pass", "samples": 240, "window_s": 59.8,
 "rpy_deg": [0.1, -0.2, 12.0], "gravity_body": [0.0035, 0.0017, 1.0], "tilt_deg": 0.22,
 "roll_std_deg": 0.04, "pitch_std_deg": 0.05, "yaw_drift_deg_per_min": 0.3, "still": true, "notes": []}
```

`verdict`: `pass`, `warn` (moved during the window, yaw drift over 1 deg/min while still, or tilt over 10 deg) or
`no_data` (`available: false`). `gravity_body` is the unit "up" vector in the body frame.

### `GET /camera.png`

`source=twin` (default): PNG from the twin's `head_rgbd` camera (the R1 head camera position) at the current pose,
`mode=virtual|real` picking the virtual or measured pose. Clients refresh it about 4 times a second.
`source=real`: HTTP 503 with a JSON reason. The repo has no video streamer on the robot yet (planned with Level 3).

### `GET /versions`

```json
{"ok": true, "service": "2026.11.21", "repo": {"commit": "c719161", "dirty_files": 12}, "python": "3.11.9",
 "packages": {"mujoco": "4.1.0", "onnxruntime": "1.22.0", "numpy": "2.2.6", "unitree_sdk2py": "not installed"},
 "robot": {"firmware": null, "note": "the low-level state stream does not report firmware; read it on the robot"},
 "policies": [{"name": "r1_level0_upperbody", "policy_sha256": "…64 hex", "expected_sha256": null,
               "gate": "validated (Level 0 gate report)", "ok": true, "trained_at": "2026-11-09T15:18:27",
               "num_obs": 23, "num_actions": 7, "joint_map_sha256": "df0a086ae8017262", "joint_map_matches": true}],
 "warnings": []}
```

`gate` compares `deploy.yaml` `validation.policy_sha256` with the file (`MISMATCH: ...` when the ONNX changed after
validation). Level 0 has no hash, so it reports its gate report instead. Show `warnings` prominently.

---

## 5. Control and motions (simulation only)

### `POST /estop`

Body `{}`. The red STOP for the physical R1 (owner decision 2026-11-30, `docs/prd.md` B1-B3): stops the running
job only if it talks to the real robot (`check`, `run`, `move_real`, `monitor`, `snapshot`, not practice runs), and
logs an `estop` event. Previews, the player and recordings are left alone; they
have their own Stop. A powered run gets Ctrl-C through its pty and `pkill -INT` on the robot, so the runner releases
its joints. Response: `{"ok": true, "stopped": ["run"], "robot": "confirmed", "note": "..."}`. `robot` is `confirmed`
(the robot answered), `unconfirmed` (unreachable or timed out: `ok` is false and `error` tells the operator to use the
remote), `read_only` (a no-power job ended) or `idle` (nothing ran on the robot). A STOP that stopped a job is logged
as a `critical` event (pre-flight then holds real runs for 10 min); an `idle` STOP is logged as `info` and blocks
nothing. The web app shows the STOP in the Ready panel (step 1) of the Run page only, also bound to `Esc`.

### Session limits

`GET /limits` and every `POST` reply:

```json
{"ok": true, "values": {"amplitude_cap_deg": 30.0, "freq_cap_hz": 0.5, "joint_range_frac": 0.9, "motion_speed_scale": 1.0},
 "specs": {"amplitude_cap_deg": {"max": 30.0, "min": 1.0, "unit": "deg", "label": "Behaviour sweep size cap"}, "…": {}},
 "tightened": ["motion_speed_scale"], "changed_at": 1795274707.2}
```

`POST /limits {"values": {"motion_speed_scale": 0.5}}` sets any subset. A value outside `[min, max]` gets HTTP 400,
and `max` is the built-in limit, so a cap can only tighten. `POST /limits/reset {}` restores the defaults.
Caps last for this service session only.

### `POST /mode`

`{"mode": "damp" | "zero_torque" | "hold" | "off", "target": "practice" | "sim", "joints": ["right_elbow_joint"], "max_s": 120}`

- `damp`: the named joints are velocity-damped only (kp 0), so they are back-drivable.
- `hold`: the named joints are PD-held at their current angle.
- `zero_torque`: nothing is powered (the stand twin locks the waist and head pitch the way the gearboxes do).
- `off`: ends the running mode.

`damp` and `hold` need `joints`, because only the named joints get stiffness. The mode runs as job `mode` until
`off`, STOP or `max_s`. `target: "real"` gets HTTP 400.

### Poses

`GET /poses` returns `{"ok": true, "poses": [{"name": "look_left", "label": "Look left", "say": "", "words": [], "q_deg": {"head_yaw_joint": 30.0, "head_pitch_joint": 0.0}}]}`
(from `RobotControl/configs/poses.json`; `home` = the joint map defaults for the waist, arms and head).
`POST /poses/preview {"name": "look_left", "target": "practice"}` moves there smoothly as job `pose`
(HTTP 404 for an unknown pose).

### Motions

Clip format (`RobotControl/motions/*.json` built-in, read-only; the operator's clips in the git-ignored
`RobotControl/user_data/motions/`):

```json
{"name": "wave_hello", "title": "Wave hello", "description": "…", "author": "…", "tags": ["arm"], "loop": false,
 "keyframes": [{"t": 0.0, "q_deg": {"right_elbow_joint": 90.0}, "ease": "smooth"}, {"t": 0.6, "q_deg": {"right_elbow_joint": 60.0}}]}
```

A joint that a keyframe leaves out keeps its previous value. Joints that no keyframe names are not powered.
`ease` is `smooth` (default) or `linear`. Playback starts with a lead-in from the current pose (at least 0.8 s,
and slow enough for half the speed limit).

Validation (`validate_clip`, also run by save, play and import) checks the following. On failure the request gets
HTTP 400 with `{"error": "motion failed validation", "validation": {...}}`.

- name `^[a-z0-9][a-z0-9_]{0,39}$`
- 1-200 keyframes, times increasing, 120 s maximum
- known joints
- every angle inside the soft range (the session's `joint_range_frac` of the joint range, 0.9 by default)
- joint speed between keyframes (smoothstep peak = 1.5 x mean) at most 90 deg/s for the head and legs, 120 deg/s for the arms and 45 deg/s for the waist

```json
"validation": {"ok": false, "duration_s": 5.0, "joints": ["right_elbow_joint"], "max_vel_deg_s": {"right_elbow_joint": 75.0},
               "issues": [{"level": "error", "message": "…", "keyframe": 2, "joint": "right_elbow_joint"}],
               "real_eligible": false, "real_reasons": ["multi-joint playback on the real robot is not enabled (simulation only)"]}
```

| endpoint | body / reply |
|---|---|
| `GET /motions` | `{"motions": [{"name", "title", "description", "author", "tags", "loop", "source": "builtin"\|"user", "keyframes": 8, "duration_s", "joints", "valid", "issues": [...], "sha256"}]}` |
| `GET /motions/{name}` | `{"clip": {...}, "validation": {...}}` (404 unknown) |
| `POST /motions/check` | `{"clip": {...}}` or `{"name": "..."}`, reply `{"ok": true, "validation": {...}}` |
| `POST /motions/save` | `{"clip": {...}, "overwrite": false}`. 409 if the name exists (or is built-in); 400 + `validation` if invalid |
| `POST /motions/delete` | `{"name": "..."}` (user clips only; 409 for built-ins) |
| `POST /motions/play` | `{"name": "..."}` or `{"clip": {...}}`, plus `"target": "practice"`, `"loop": false`. Job `motion`; 409 busy |
| `GET /player`, `POST /player/stop` | `{"running", "kind": "clip"\|"mode", "job", "name", "t", "duration_s", "loop", "mode", "joints", "ok", "reason", "recording": {...}}` |
| `POST /motions/record/start` | `{"source": "real"\|"practice"\|"virtual"}`. Teach mode: records that source's joint angles (read-only). On the real robot, run Monitor and move a limp arm by hand; on the twin, use the joint sliders |
| `POST /motions/record/stop` | `{"name": "my_take"}` returns `{"clip": {...}, "validation": {...}}`, keyframes every 0.5 s over the joints that moved at least 1 deg. **Not saved** until `/motions/save` |
| `GET /motions/{name}/export` | store package `{"format": "porobottrain.motion/1", "exported_at", "sha256", "validation": {"ok", "duration_s", "joints"}, "clip": {...}}` |
| `POST /motions/import` | `{"package": {...}, "overwrite": false}`: checks the format and that `sha256` matches the clip (name, keyframes, loop), then saves like `/motions/save` |

---

## 6. Setup

### Calibration wizard (zero offsets)

`POST /calibration/capture {"source": "real", "reference": "zero" | "home", "joints": ["head_yaw_joint"]}` reads
the source's latest joint angles. They must be less than 30 s old (take a Snapshot first; otherwise HTTP 409).
`zero` expects the joints at their zero marks; `home` expects the stand home pose. The default joints are the
waist, arms and head:

```json
{"ok": true, "source": "real", "reference": "zero", "captured_at": 1795274707.2,
 "rows": [{"joint": "head_yaw_joint", "measured_deg": 0.8, "reference_deg": 0.0, "offset_deg": 0.8, "verdict": "ok", "twin_offset_deg": 0.0}]}
```

The verdict is `ok` up to 1 deg, `warn` up to 3 deg and `check` above that. `twin_offset_deg` is the offset the
simulator's calibration assumes. `POST /calibration/save {"confirm": true, "offsets": {...optional edits...}}`
stores the offsets in `RobotControl/user_data/joint_zero_offsets.json` with `"applied": false`. Offsets are
**never applied** to a controller: that needs a validation session. An offset over 15 deg is refused.
`GET /calibration/offsets` returns `{"saved": {...} | null, "pending": {...} | null}`.

### Network

`GET /network` returns `{"interfaces": [{"name": "Ethernet 2", "ipv4": ["192.168.123.99"]}], "profiles": [{"name", "target", "host", "port", "interface", "note"}], "active": "sim"}`.
The defaults are `sim` and `real` (192.168.123.164:22). Saved profiles live in the git-ignored
`RobotControl/user_data/connection_profiles.json`. `POST /network/test {"host", "port", "icmp": true}` returns
`{"reachable", "tcp_ok", "tcp_ms", "ping_ok", "ping_ms", "detail"}`. `POST /network/profiles {"profile": {...}}`
adds or replaces a profile. `/network/profiles/delete {"name"}` and `/network/active {"name"}` remove one or
choose the active one. A profile is information only (which interface to pass to `--network`). It does not
reconfigure the service.

### Pre-flight checks

`GET /preflight`:

```json
{"ok": true, "complete": false, "valid_for_s": null, "missing": ["Robot reachable (192.168.123.164:22)"],
 "items": [{"id": "robot_reachable", "label": "Robot reachable (192.168.123.164:22)", "kind": "auto", "ok": false, "detail": "…"}]}
```

Owner decision 2026-12-01: the manual checklist (`on_stand`, `estop_tested`, `area_clear`, `head_forward`,
`battery_checked`) and its UI were removed; the gate is the automatic items below. `POST /preflight` (tick) now
answers 400 for any item. Automatic items:

- the Level 0 validation report passed
- the brain of the behaviour about to run (the one previewed for the run) passed validation for its exact file and
  was trained on this joint map; a coded move has no brain (owner decision 2026-11-30: this used to check Level 0 only)
- the robot is reachable
- robot state was read in the last 60 s. While the robot is connected, no job runs and a client has polled `/status`
  in the last 15 s, the service repeats a 2 s read-only reading every 20 s (2026-12-07), so this item stays met
  without pressing Read pose again; two readings in a row that fail mark the robot as not connected
- **diagnostics passed today** (`diagnostics`): today's newest saved diagnostics run passed (owner decision
  2026-11-30, `docs/prd.md` C2); a failing re-check locks powered runs again

### Diagnostics (`docs/prd.md` C1)

`POST /diagnostics/run` (body `{}`) judges the latest **real** readings the service holds (the web app takes a
read-only snapshot first), saves the run as `RobotControl/user_data/diagnostics/<yyyymmdd_hhmmss>.json` and records a
`diagnostics` event. Nothing moves. Each row is `pass` / `warn` / `fail`; the run passes unless a row fails:
robot reachable, readings at most 60 s old, motor temperatures below 55 C, battery (no reading = warn, low = fail),
every joint inside its range (within 3 deg of a limit = warn), IMU verdict, no critical events in 10 min.
Response: `{"ok": true, "overall": "warn", "passed": true, "at": ..., "stamp": "...", "local_date": "...", "rows": [...]}`.
`GET /diagnostics?limit=20` returns `{"ok": true, "runs": [newest first], "today": <today's run if it passed, else null>}`.
- motor temperatures are under 55 C
- there were no critical events in the last 10 min

`POST /preflight/reset {}` returns the same shape (there are no ticks to clear).

`GET /preflight?scope=bench` (2026-12-07) leaves out the brain item (`policies`): brain stages, lying-flat tests and
the one-joint jog on the Run page do not run the head skill previewed there (Run > A head skill), and a brain stage has its own gate
(`robot_gate`). Those endpoints check the `bench` scope; `/run` keeps the default `skill` scope with every item.

---

## 7. Help and assistant

`GET /docs` returns `{"docs": [{"name": "service_api", "title": "…", "bytes": 1234}]}` (the `docs/*.md` files).
`GET /docs/{name}` returns `{"name", "title", "markdown"}`. Names match `^[a-z0-9_]{1,60}$`; anything else gets
400 or 404. The clients open the document for the current page/tab:

| page | doc |
|---|---|
| Control | `behaviours` |
| Gap check | `sim_features` |
| Health / Setup | `robot_connection_guide` |
| Motions | `service_api` |
| Real-robot steps | `sim_to_real_level0` |

`POST /assistant/chat {"text": "how hot are the motors?", "session": "blazor-1", "arm_unlocked": false}`
returns a **superset of `/assistant/interpret`** plus `answer`, `pose`, `session` and `turns`:

- `kind: "answer"`: a status answer (battery, temperatures, faults, what is running, robot connection, pre-flight,
  limits, versions, poses, motions, IMU). Show `answer` and speak `say`.
- `kind: "pose"`: `pose` names a pose. Offer "Preview pose" (target practice or sim); never start it unasked.
- `behaviour` / `joint` / `unknown`: exactly as `/assistant/interpret`. Follow-ups use the session
  memory (40 turns): `again`, `bigger`, `smaller`, `what did I ask?`.

It stays suggest-only and runs locally (deterministic, no text leaves the machine).
`GET /assistant/chat/history?session=` returns `{"turns": [{"role": "user"|"assistant", "text", "kind", "at"}]}`.
`POST /assistant/chat/reset {"session"}` clears it.

---

## 8. Installed head skills (brains)

Five RL head skills (`hold_centre`, `look_at`, `nod_yes`, `shake_no`, `glance_around`). They are listed in
`/status.behaviours` next to the scripted ones, with `"kind": "trained"`, `"ready"` (validation passed for the exact
ONNX file) and `"skill_state"`. `/status.skills` carries the detail below. See docs/head_skills.md.

The usual endpoints (`/preview`, `/check`, `/run`) accept a skill id as `behaviour`. They refuse it (`"... no validated
brain"`) until its state is `ready`. For a skill, `/check` (read-only) first copies the validated `policy.onnx` and
`deploy.yaml` to the robot, and the robot re-verifies the sha256 before loading.

### `GET /skills`

```json
{"ok": true, "skills": [{"id": "look_at", "label": "Look At", "desc": "...", "powered": ["head_pitch", "head_yaw"],
  "max_deg": 30.0, "state": "ready", "reason": "", "trained_at": "2026-11-22T14:05:11",
  "validated_at": "2026-11-22T14:06:02", "track_err_deg": 0.8, "nominal_err_deg": 0.8, "randomised_err_deg": 0.8}]}
```

`state`: `untrained` | `unvalidated` | `failed` (reason names the failed bar) | `ready`. `track_err_deg` is the mean
error of the Jetson code path on the realistic twin.

Skills are not trained here: a brain (and its stored sessions) comes from PoPunkouterSoftware and is installed
under `models/head_skills/<skill>/`. There is no `/skills/train`.

### Versions (stored sessions), copy to robot

Every stored session is `models/head_skills/<skill>/versions/v<N>/`; the folder `<skill>/` holds the ACTIVE
version that every runtime loads. Only a version that passed can be made active, so a failed brain never replaces a
working skill (`behaviours/skill_versions.py`).

| Endpoint | What it does |
|---|---|
| `GET /skills` | each skill also has `version` (active), `versions` (newest first: `version, active, passed, trained_at, track_err_deg, iters, num_envs, steps, sim_hours, train_time_s, device, onnx_bytes`) and `robot` (`version, sha256, at, current`: what the robot has) |
| `GET /skills/detail?id=<skill>&version=<n>` | `validation` (the full gate report), `training` (the metadata stored with the brain) |
| `POST /skills/activate {"behaviour", "version"}` | make a stored version that passed active (rollback); 400 if it did not pass, 409 while a job runs. Replacing a **stand-proven** active version with one that is not returns 409 with `"needs_confirm": "replace_proven"`; send `"replace_proven": true` to confirm (owner decision 2026-11-30) |
| `POST /skills/verify {"behaviour", "version", "note"?}` | gate 3 (`docs/prd.md` E2): the owner marks a session **stand-proven**. 400 unless the virtual gate (validation) and the real-robot gate passed for that exact file |
| `POST /skills/reject {"behaviour", "version", "note"}` | the owner rejects a session that passed its real-robot run; the note (3-300 characters) is kept and the session goes back to `virtual_passed` |

Each session in `GET /skills` carries `stage` (`trained` / `virtual_passed` / `physical_passed` / `stand_proven`), `physical` (the latest powered stand run of that exact sha256: `passed`, `mean_err_deg`, `max_err_deg`, `tol_deg` = 3, `samples`, `reason`), `verified` and `rejected` (`at`, `note`). The service records `physical` itself when a real `run` of a trained skill ends: it judges the primary joint's 5 Hz target/measured telemetry against the copy the robot ran (`robot_copies.json`). Records live in the git-ignored `logs/head_skills/promotion.json` (`RobotControl/behaviours/promotion.py`).
| `POST /skills/push {"behaviour"}` | job `push`: copy the active version to the robot (`skill_push.py`); moves nothing. Its `@pushed <id> v<N> <sha>` line updates `robot` |

### Gap check and taught poses (docs/sim_features.md #4, #14)

| Endpoint | What it does |
|---|---|
| `GET /runs` | run logs in `logs/` (`<skill>_<sim\|real>_<stamp>.csv`), newest first, max 100 |
| `POST /gap {"a", "b", "tol_deg"}` | joint-by-joint comparison of two run logs (plain names inside `logs/` only; 400 otherwise): `joints, t (<= 400), a_deg, b_deg, err_deg, max_deg, rms_deg, pass` (+ `overlap_s`, `worst`) |
| `GET /poses` | the console's preset poses (section 5, unchanged) followed by the taught poses `{"id", "name", "yaw_deg", "pitch_deg", "skill": "pose_<id>"}`; a taught entry also carries the preset fields (`label`, `say`, `words`, `q_deg`) so both readers work |
| `POST /poses {"name", "yaw_deg", "pitch_deg"}` | save a taught head pose (name 1..32 `[A-Za-z0-9 _-]`, yaw -30..30, pitch -15..20, inside the head soft limits) -> `{"ok", "pose"}`; it becomes skill `pose_<id>`, which needs a brain trained in PoPunkouterSoftware. 400 on a bad or duplicate pose |
| `POST /poses/delete {"id"}` | remove it (404 unknown); its trained files stay in `models/` but the skill is no longer listed |
| `POST /poses/preview {"name"}` | also accepts a taught pose (name, id or skill id): moves the head there on the simulated stand |

`/preview` accepts `"version": n` for a trained skill to play a stored session on the virtual robot (the runner's
`--skill-version`, refused for target `real`). `/check` and `/run` refuse a `version`: the real robot always runs the
active version.

## 9. UNITE brains and the R1 bench

`RobotControl/behaviours/unite_desk.py` (`svc.desk`). UI: Library > Whole-body brains (`/skills?type=brains`, the
virtual player) and Run (`/`, with `?do=brain|jog|sweeps` and `?posture=lying`: brain stages on the stand or lying
flat, one joint, leg sweeps, beside the head skills; `/r1`, `/stand`, `/bringup` and `/lying` redirect to it since
2026-12-07). Nothing here weakens a gate: a real stage needs the typed stage name, a complete pre-flight, the
`robot_gate` verdict and the robot-side ticket (checked again by `unite_runner` on the Jetson); jog goes through
`/move_joint`'s checks. Anything that needs the robot answers **409** `{"ok": false, "needs_robot": true, "error":
"robot not connected: ..."}` while no real telemetry has been seen, and opens no connection to it. Only Complete brains
inside a library folder can be played, accepted or staged (400 otherwise; owner decision 2026-12-03, "Complete brains
only": the sidecar must say `portable: true` or `posture_portable: true`).

| Endpoint | What it does |
|---|---|
| `GET /unite/brains` | the library: `dirs` (fixed: `unite/brains`, where PoPunkouterSoftware Step 6 "Export to repo" and `brains.py fetch` put brains, UNITE R52; never PoPunkouterSoftware's training folders, and no endpoint adds a folder), `brains` (per brain: `name, path, sha16, skill, tier, posture, portable, posture_portable, robot_ready, corners {name: pass}, command_ranges {vx,vy,wz: [lo, hi]}, command_meaning, playable, why_not_playable` ("not Complete in PoPunkouterSoftware" when neither flag is set)`, accepted, refused, accepted_at`), `store` (PoPunkouterSoftware `docs/unite/brains.json`, read as data: `count`, `brains` with `local_path` and the `fetch_command`) |
| `POST /unite/accept {"path", "seconds"?, "require_posture"?}` | runs `scripts/accept_brain.ps1` in the background -> `{"sha16", "running"}`; `GET /unite/accept?sha16=` -> `running`, `verdict` (the script's JSON) |
| `POST /unite/play/start {"path", "scene": auto\|stand\|ground\|gantry\|supine, "command"?}` | the in-app twin player (`execution/unite_play.BrainPlayer`) at 50 Hz real time; a posture brain starts from its posture; an ended episode restarts after 2 s |
| `POST /unite/play/command {"command": [vx, vy, wz]}` | the skill command, clamped to the card's trained range (taken at the next cycle boundary) |
| `POST /unite/play/stop`, `GET /unite/play` | stop; the state: `running, name, skill, posture, scene, ranges, t, q (26 rad), base {pos, quat wxyz}, command (latched), requested, phase, ended, track_rms_rad`. Also SSE `GET /stream/telemetry?channel=unite` |
| `GET /unite/gate?path=` | `robot_gate status` (`posture, checks, stages, next_stage, stage_list`) + `pushes, failures, robot_connected, preflight, last_stage` |
| `POST /unite/gate/push {"path", "stage"}` | `robot_gate push` (ticket + copy to `~/porobot/unite_brains/<sha16>/`); needs the robot |
| `POST /unite/stage/start {"path", "stage", "target": sim\|real, "command", "duration"?, "confirm_text", "active_joints"?}` | `active_joints`, when present, is a non-empty list of joint names. The same scope is used for preview, shadow check and powered run; other policy joints are damped/held at their measured pose and never receive policy targets. sim: job `stage_sim` (`unite_runner --target sim`, the stage's scene). real: `confirm_text` must equal the stage name, then robot connected, gate verdict, pre-flight -> job `stage_real` (`ssh ... ./run.sh robotcontrol.unite_runner <sha16 dir> --stage <s> --target real --yes`); STOP (`/estop`) stops it. A posture brain in the wrong stage is refused first |
| `POST /unite/stage/fetch_log {"path", "stage"?}` | copy this brain's newest powered run of that stage (`logs/unite_runs/<sha16>_<stage>_real_*.npz`; `stage` defaults to the last one started) back from the Jetson. Watch-only and dry runs are named `_real-observe_` / `_real-dryrun_` and are never fetched as stage evidence (needs the robot) |
| `GET /robot/kit[?refresh=1]` | the robot's code version: `{"connected", "laptop", "robot", "current", "error", "updating", "last_update"}` (`code_sha256` of the laptop's `robotcontrol` against the Jetson's `KIT_MANIFEST.json`; read over ssh once connected, cached) |
| `POST /robot/kit/update {}` | job `kit_update`: `python -m robotcontrol.tools.robot_kit --push` builds the kit, copies it, runs `setup_robot.sh` and re-reads the version (what `scripts\push_to_robot.ps1` does). Sends nothing to the motors; needs the robot and no other job |
| `GET /unite/runs` | stage logs in `logs/unite_runs/` (`real` = from the robot) |
| `POST /bringup/report {"path", "stage", "real_log", "outcome": pass\|fail\|null, "note"}` | `tools/bringup_report.py`: rehearse the same stage on the twin, `robot_gate diff`, record the outcome (a trip in the log is a fail), write `logs/bringup/<sha16>_<stage>_<time>.json` + `.md` with the measured.json command; `GET /bringup/reports` lists them |
| `GET /supine` | the lying-flat tests (`tools/supine_tests.py`): `tests` (joint, amplitude, why, duration), `limits`, `confirm` ("supine"), `logs`, `fit` |
| `POST /supine/run {"target", "joints"?, "confirm_text"?}` | sim: job `supine_sim`; real: typed `supine`, robot connected, pre-flight -> job `supine_real` on the Jetson |
| `POST /supine/fit {"logs", "write"}`, `POST /supine/diff {"log", "brain"?}` | fit the swept leg joints (`calibrate_sim fit-supine`), lying-flat sim_real_diff (recorded for `brain` when given) |
| `POST /jog {"joint", "step_deg" (0 < abs <= 5), "target": sim\|practice\|real, "confirm"}` | one small step from the joint's current angle through `/move_joint` (validated, session limits, pre-flight and confirmation for real) |
| `GET /camera/status`, `GET /camera/real` | the head camera: commands to start `tools/head_camera.py serve` on the Jetson; `/camera/real` (also `/camera.png?source=real`) proxies `http://<robot>:8090/frame.jpg`, 503 `robot not connected` without a connection attempt while the R1 is off |
