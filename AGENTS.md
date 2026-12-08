# Agent Guide — PoRobotTrain

PoRobotTrain is the Unitree R1 digital twin and hardware runner console. Full rules, procedures, deviations, and verification commands live in `docs/AGENTS_REFERENCE.md`, `docs/agent_reference.md`, `README.md`, and `../PoPunkouterSoftware/docs/unite/docs/AGENTS-SECTION.md`.

## Owner Rules
- **No training or evaluation here (2026-12-03):** All RL training and certified evaluation start and end in `../PoPunkouterSoftware` (`unite_train.py`, `unite_eval.py`). PoRobotTrain only plays finished brains on the virtual R1, diagnoses/calibrates the physical R1, runs coded stand moves, and deploys verified ONNX via `robot_gate`. Never add trainers, PPO code, reward configs, or evaluators here.
- **Contracts & UNITE:** `RobotControl/configs/r1_joint_map.yaml` is the joint truth. UNITE brains use the 131-obs / 28-act role-ordered contract (`RobotControl/configs/contract.py`, `contracts.lock.json`, `policy.json` sidecar, plain-MLP ONNX, no in-graph normalisation). Deployed UNITE models and brains are physically copied into this repo (`unite/models/<id>/`, `unite/brains/<brain>/`, by Step 6 only) and run from those copies, never from `../PoPunkouterSoftware` (UNITE R26/R27, owner 2026-12-08); repos still share no code. Grandfathered legacy policies in `agents/registry.json` stay untouched.
- **Physics & safety:** Headless MuJoCo (5 ms step, 50 Hz policy) is the only simulator. Never start a real-robot session or weaken safety checks unless explicitly requested.

## Control UI (`src/`) & Showcase (`web/`)
- Local Blazor WASM + API console (`src/`, not deployed); only static `web/` deploys to `swa-porobottrain` via `.github/workflows/deploy.yml`.
- Radzen-only controls (Radzen CSS first in `app.css`), `MainLayout`, `NotFound`, typed FluentValidation + `FieldError`, no `alert()`/`confirm()`, Serilog, `/health` + `/api/diag` sharing `ServiceHealthReport`.

## Verification
- Preserve local work; never commit, push, or test against live. One headless browser at a time.
- Run the exact command list in `docs/agent_reference.md` §3 (ruff, pytest, `web/build.py --check`, `gen_joint_catalog.py --check`, `dotnet format`, Release build 0 warnings, Unit, Integration, E2E UI).
