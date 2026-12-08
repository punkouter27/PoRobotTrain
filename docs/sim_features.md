# Simulation features (contract)

Simulation-side features added on 2026-11-22 (numbered as in the original list). This file is the shared contract
between the Python behaviour service (`RobotControl/`) and the web app (`src/`). Nothing here moves the physical robot:
the gap check reads log files only, and taught poses become ordinary head skills.

On 2026-12-03 training and brain evaluation moved to PoPunkouterSoftware (owner decision). The walk sandbox and its
extras (#2, #3, #5, #9, #12, #15, #18, #19), the synthetic camera (#7), the policy duel (#10) and the training montage
(#11) were removed with it. Two features remain:

| # | Feature | Computed in | Shown in |
|---|---|---|---|
| 4 | Sim-to-real gap check + ghost | `tools/gap_check.py` | service and CLI only (web screen removed 2026-12-07) |
| 14 | Teach a pose by demonstration (head only) | `behaviours/taught_poses.py` -> skill `pose_<id>` | service only (web screen removed 2026-12-07) |

## Service endpoints

- `GET /runs` -> `{"ok": true, "runs": [{"file": "look_at_real_20261122_191054.csv", "skill", "target":
  "sim|real", "stamp"}]}` (logs/*.csv, newest first, max 100).
- `POST /gap` `{"a": file, "b": file, "tol_deg": 5}` -> `{"ok", "joints": [names], "t": [..<=400], "a_deg":
  [[per t per joint]], "b_deg": [...], "err_deg": [...], "max_deg": [per joint], "rms_deg": [per joint], "pass"}`,
  plus `a, b, tol_deg, overlap_s, worst`. Files are names inside `logs/` only (no paths).
- `GET /poses` -> `{"ok", "poses": [{"id", "name", "yaw_deg", "pitch_deg", "skill": "pose_<id>"}]}`;
  `POST /poses` `{"name", "yaw_deg", "pitch_deg"}` (name 1..32 chars `[A-Za-z0-9 _-]`, yaw -30..30, pitch -15..20)
  -> `{"ok", "pose"}`; `POST /poses/delete` `{"id"}`. Stored in `RobotControl/configs/taught_poses.json`. Each pose
  is a head skill `pose_<id>` (hold that head angle; head pitch + yaw only), listed by `/skills`. Its brain is trained
  in PoPunkouterSoftware and installed under `models/head_skills/pose_<id>/`; until then the skill shows "no brain".

## Notes

- `GET /poses` was already the operator console's preset-pose endpoint (`docs/service_api.md` section 5). It returns
  the presets unchanged followed by the taught poses; a taught entry has `id, name, yaw_deg, pitch_deg, skill` plus the
  preset fields (`label, say, words, q_deg`) so both readers parse it. `POST /poses/preview` also accepts a taught pose.
  A taught pose skill settles at its pose (not at centre) and uses the wide 15 deg / 1 s tracking window (it starts
  with a move); validation bars 1.5 / 2.0 / 2.5 deg.
