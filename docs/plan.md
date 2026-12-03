# PoRobotTrain — MVP implementation plan (stand stage)

Source: [prd.md](prd.md) · 2026-11-30 · status: **awaiting owner approval, no code changed yet**

> **2026-12-03 owner decision:** PoRobotTrain no longer trains or evaluates brains. All training and the certified
> evaluation run in PoPunkouterSoftware (`docs/unite/tools/unite_train.py`, `unite_eval.py`); this app observes,
> diagnoses and deploys the finished brains. Training stories below are fulfilled there, not in this app.

Each slice is shippable on its own and ends with the repo's full verify (AGENTS.md part 3). UI slices also get a
before/after report in `SCREENSHOTS/`. No slice starts a real-robot session; every hardware step is handed to the owner.

## Technical assumptions (existing stack, unchanged)

- Operator app = Blazor WASM client + .NET API (`src/`), talking to the Python behaviour service (`RobotControl/behaviours/service.py`).
- Training: none here (2026-12-03). Brains are trained and evaluated in PoPunkouterSoftware.
- Every brain this app runs: 131 obs / 28 actions from `RobotControl/configs/contract.py`, plain MLP, `policy.json` sidecar.
  Creature contract: `PoPunkouterSoftware/docs/unite/creatures/unitree_r1_a5` (exists).
- Legacy brains in `agents/registry.json` stay as they are.

## Slice 1 — Red STOP lives on the real-robot side only (PRD B1–B3)

- **Change:** remove the app-wide E-STOP from `MainLayout`; put a large red STOP in the real-robot column of the home
  page (`RobotsPage`) and on every page that shows the real robot. `Esc` stays bound to this STOP. The stop targets the
  real-robot run (stand: stop and go soft/damped) and cancels anything queued for the robot. Training and simulation
  get ordinary Cancel controls on the virtual side (reuse existing ones where present).
- **Acceptance:** STOP is visible in every real-robot state; one press, no confirmation; the toast says whether the
  robot acknowledged, otherwise "use the remote (L2+B)"; no STOP appears on pages without the real robot.
- **Tests:** E2E: STOP present on the real-robot column, absent from the layout header; `Esc` triggers it.
  Integration: the stop endpoint reports "delivered / not delivered". pytest: the service's stop leaves the stand runner damped.
- **Verify:** full verify + `SCREENSHOTS/real_stop_report.html`. The owner runs one stop test on the stand.
- **Blast radius:** `MainLayout.razor`, `EstopButton.razor`, `RobotsPage.razor`, `wwwroot/js/console/console.js`,
  service `/estop`, `tests/PoRobotTrain.E2EUI` (EveryRouteTests checks the header today), **AGENTS.md + README rule
  "E-STOP top-right"** (owner-approved change, recorded under Deliberate deviations).

## Slice 2 — Stand vs world behaviours in the library (PRD F1, F3, rules 4–4b)

- **Change:** every behaviour shows a kind: heuristic / stand / world, plus a "portable" mark. The kind is derived
  from the exported sidecar (stand-trained = stand; floor-trained = world; portable only when the sidecar says so).
  The library gets a stand / world filter. Legacy brains show "legacy" and no kind change.
- **Acceptance:** kind and portable mark are shown in the library and on the home page; a stand behaviour is never
  offered "copy for off-stand use" or "use in other apps".
- **Tests:** pytest: kind derivation for stand, world and legacy sidecars. Unit: library filter. E2E: badge rendered.
- **Blast radius:** `behaviours/head_skills.py` (status), `Shared/Contracts`, `LibraryPage.razor`, `RobotsPage.razor`.

## Slice 3 — Three-gate promotion with owner verification (PRD E2, rule 3)

- **Change:** add the lifecycle Trained → Virtual-passed → Physical-passed → **Stand-proven**. The physical pass is
  recorded from a stand run where the real joints follow the virtual robot within tolerance (reuse the gap check if it
  already measures this). Owner verification = a "Mark stand-proven" / "Reject (with note)" action, recorded with the date.
- **Acceptance:** gates can only be passed in order; reject returns to Trained without deleting anything; the
  library shows each gate's date and result.
- **Tests:** pytest: state transitions and out-of-order refusals. Integration: API persists the record. E2E: buttons
  appear only at the right stage.
- **Blast radius:** service + `head_skills.py` status, `Shared/Validation`, `LibraryPage`, `GapCheckPanel`.

## Slice 4 — Diagnostics saved per session and used as the gate (PRD C1, C2)

- **Change:** each diagnostics run is saved with a timestamp (git-ignored user data); step 2 unlocks only after a
  passing run today; the Health page lists past runs.
- **Tests:** pytest: save/load; E2E: step lock and unlock.
- **Blast radius:** `behaviours/console.py`, `HealthPage.razor`, `RobotsPage.razor` (step gating).

## Slice 5 — First stand behaviour through the three gates: Hold Centre v5 (PRD E1, E2)

- **Change of plan (owner decision 2026-11-30):** "head follows a ball" (Look At) cannot be a UNITE brain yet: the
  R1 contract has no command input for the target (`head_skills.unite_why_not`; UNITE `interface_v2` is a draft in
  PoPunkouterSoftware). The robot also has no camera stream yet. So the first behaviour through the gates is
  **Hold Centre v5**, already a validated UNITE stand behaviour (head pitch + yaw only, 0.67 deg on the virtual robot).
- **Steps (the owner runs the hardware part):** restart the behaviour service; Read pose; Run diagnostics; pre-flight
  checklist; select Hold Centre; play it on the virtual robot; Check (copies v5 to the robot, no motor power); run it on
  the real R1 on its stand; gate 2 records itself; Library -> Mark stand-proven.
- **Verify:** Library shows `✓ virtual · ✓ real · ✓ stand-proven` for v5.
- **Follow-up:** Look At returns once UNITE adopts a command input (and perception gives it a real target).

## Later (P1, separate plan after MVP)

- World behaviour training run(s) (hours on the GPU; may fail the envelope corners, which never replaces a good version).
- Off-stand STOP = hold posture, then lower. This needs a new safety design.
- **AGENTS.md safety-contract change** to allow off-stand runs from the app. This needs an explicit owner decision.
- Copy and trigger world behaviours off the stand; hand portable files to other UNITE apps.
- Web 3D viewer: selectable flat / bumpy environments for skill playback.

## Todo

- [x] Owner approves this plan (and the AGENTS.md "E-STOP top-right" rule change in slice 1) — 2026-11-30
- [x] Slice 1 — real-robot STOP (code + tests 2026-11-30; **owner stand test still open**)
- [x] Slice 2 — stand / world kinds (2026-11-30; share gated to portable world brains)
- [x] Slice 3 — three-gate promotion (2026-11-30; first real gate data comes from the next stand run).
      Replacing a stand-proven active version needs an explicit confirm (owner decision 2026-11-30)
- [x] Slice 4 — saved diagnostics (2026-11-30; gate = pre-flight row "Diagnostics passed today")
- [ ] Slice 5 — Hold Centre v5 through the three gates (owner runs the hardware part)
