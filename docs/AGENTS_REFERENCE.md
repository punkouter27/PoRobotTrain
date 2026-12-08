# Agent Reference — PoRobotTrain

Detailed agent guidance moved from root `AGENTS.md` (which stays under 300 words). See also `docs/agent_reference.md` for full coding standards, deliberate deviations, and §3 exact verification commands, plus `README.md` and `../PoPunkouterSoftware/docs/unite/docs/AGENTS-SECTION.md`.

## All training starts and ends in PoPunkouterSoftware (owner rule 2026-12-03)
- Every training run, for every creature and app, starts and ends in PoPunkouterSoftware. Start it from the site's
  training wizard (`/global/training`, Step 3) or from PoPunkouterSoftware's own tools, which register the run with the
  site. A run the site does not list does not count.
- The PoPunkouterSoftware site is the owner's one place to review every model and trained behaviour: training status
  (Step 4), finished behaviours and their evaluation (Step 5), export (Step 6).
- PoRobotTrain never trains. It plays finished brains on the virtual R1, tests and diagnoses the physical R1, and
  deploys a finished brain through `robot_gate`. Robot results (`calibration`, `sim_real_diff`, `measured.json`) go back
  to PoPunkouterSoftware, where any retraining happens.

## No training here (owner decision 2026-12-03)
- **This repo does not train or evaluate brains.** All RL training and the certified evaluation live in
  `../PoPunkouterSoftware` (`docs/unite/tools/unite_train.py`, `unite_eval.py`). Brains come from there.
- PoRobotTrain has four jobs:
  1. Observe a brain on the virtual R1 (`RobotControl/execution/unite_play.py`, `scripts/accept_brain.ps1`, the Blazor 3D viewer).
  2. Test and diagnose the physical R1 (preflight, gap check, calibration, sim-vs-real diff).
  3. Move parts heuristically on the stand (coded moves, poses, motions).
  4. Deploy a finished ONNX to the robot.
- Do not add trainers, PPO code, reward configs, benchmark kits, or robustness/duel evaluators here.

## Core Contracts & UNITE
- **Joint truth:** `RobotControl/configs/r1_joint_map.yaml`. Never reorder observations, actions, or motor slots.
- **UNITE brains:** Every brain this repo runs or deploys follows `../PoPunkouterSoftware/docs/unite/RULES.md`
  (131-obs / 28-act role-ordered interface from `RobotControl/configs/contract.py`, plain-MLP ONNX with no in-graph
  normalisation and a `policy.json` sidecar, pinned in `contracts.lock.json`). Deployed models and brains are
  copied into this repo (`unite/models/<id>/`, `unite/brains/<brain>/`) by Step 6 and run from there, never from
  `../PoPunkouterSoftware` (UNITE R26/R27, 2026-12-08).
- **Legacy policies:** Interfaces in `agents/registry.json` (23/7, 9/2, 6/1, 83/24) are grandfathered—do not migrate or
  promote them.
- **Physics & safety:** Headless MuJoCo (Python) is the only physics (5 ms step, 50 Hz policy). Console poses/modes are
  simulation-only. Never start a real-robot session or weaken safety checks unless explicitly requested.

## Control UI (`src/`, Profile A) & Showcase (`web/`)
- **One client + showcase:** Blazor (`src/`, local operator console, not deployed) handles the brain library, real-robot
  paths, and the WebGPU 3D viewer for UNITE ONNX playback. Only `web/` (public showcase) deploys to Azure Static Web App
  `swa-porobottrain` via `.github/workflows/deploy.yml`.
- **UI rules:** Radzen only (`RadzenButton class="po-plain ..."`, Radzen CSS loaded first in `app.css`), one layout
  (`MainLayout`), `NotFound`, FluentValidation registered by type with inline `FieldError`, no `alert()`/`confirm()`,
  Serilog, `/health` and `/api/diag` sharing cached `ServiceHealthReport`.

## Workflow & Verification
- Preserve local work; do not commit, push, or deploy unless requested. One headless browser at a time. Never run test
  suites against the live site.
- Verify with the one command list in `docs/agent_reference.md` §3 (CI runs the same, plus test-tier caps).
