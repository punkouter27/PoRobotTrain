# Agent Guide — PoRobotTrain

Unitree R1 digital twin and hardware runner console. Full specs live in `docs/agent_reference.md`, `README.md`, and `../PoPunkouterSoftware/unite/docs/AGENTS-SECTION.md`.

## Owner Rules
- **No training/eval here:** All RL training/eval lives in `../PoPunkouterSoftware` (`unite_train.py`, `unite_eval.py`). PoRobotTrain only plays finished brains, calibrates R1, runs stand moves, and deploys verified ONNX via `robot_gate`.
- **Contracts & UNITE:** `RobotControl/configs/r1_joint_map.yaml` is joint truth; UNITE brains use 131-obs/28-act (`contract.py`, `contracts.lock.json`, plain-MLP ONNX). PoRobotTrain only accepts UNITE exports for `unitree_r1_a5` (Unitree R1) models and behaviors — never export other creatures here. Deployed copies live in `unite/models/` and `unite/brains/` (Step 6 only; never hand-edit). Keep `agents/registry.json` legacy policies fenced.
- **Physics & safety:** Headless MuJoCo (5 ms step, 50 Hz policy). Never start a real-robot session or weaken safety checks unless explicitly requested.

## Hotspot Map
- UI & 3D: `src/PoRobotTrain.Client/Features/{Bench,Operator,Dashboard}/`, `wwwroot/{css/app.css,js/twin/twin.js}`
- API & Python runtime: `src/PoRobotTrain.Api/Features/RobotControl/RobotEndpoints.cs`, `RobotControl/{unite_runner.py,execution/policy_runner.py,behaviours/}`, static showcase `web/` (`swa-porobottrain` via `.github/workflows/deploy.yml`).

## Fast Loop & Pre-Push
- **Local ports:** API `http://127.0.0.1:5080`, sim `http://127.0.0.1:8765` (`.venv\Scripts\python.exe -m robotcontrol.behaviours.service --port 8765`). Stop `PoRobotTrain.Api.exe` before Release builds.
- **Inner loop:** `.venv\Scripts\python.exe -m ruff check <files>`, targeted `pytest <file>`, `dotnet build -c Debug --no-restore`, targeted `dotnet test --no-build --filter <Class>`.
- **Pre-push:** `ruff check/format --check`, `scripts/gen_joint_catalog.py --check`, `web/build.py --check`, `dotnet format --verify-no-changes`, `dotnet build -c Release` (0 warnings), `scripts/run-e2eui.ps1 -Filter <Class>`.

## Agent Rules
- Execute scoped fixes directly; ask before deleting tracked data, changing contracts, or large refactors. Never commit, push, or test against live unless asked.
- Radzen-only (Radzen CSS first in `app.css`), `MainLayout`, typed FluentValidation, no `alert()`/`confirm()`, Serilog, `/health` + `/api/diag`.
- Run only tests related to changed code — never ALL tests. Always ask 3 follow-up questions. Answers >100 words must include a TL;DR ≤20 words.
