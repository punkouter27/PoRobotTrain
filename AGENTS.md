# Agent Guide — PoRobotTrain

For UNITE model and brain work, follow the shared guidance in `../PoPunkouterSoftware/docs/unite/docs/AGENTS-SECTION.md`.

PoRobotTrain is an RL-trained Unitree R1 digital twin and sim-to-real pipeline. Full procedures, deviations, and Unreal/game standards live in `docs/agent_reference.md` and `README.md`.

## Core Contracts & UNITE
- **Joint truth:** `RobotControl/configs/r1_joint_map.yaml`. Never reorder observations, actions, or motor slots.
- **UNITE (new RL):** All new or retrained RL policies must follow `../PoPunkouterSoftware/docs/unite/RULES.md` (131-obs / 28-act role-ordered interface from `RobotControl/configs/contract.py`, plain-MLP ONNX with no in-graph normalisation, gated by `RobotControl/training/policy_guard.py`, pinned in `contracts.lock.json`). Read UNITE by path; never copy files across repos.
- **Legacy policies:** Interfaces in `agents/registry.json` (23/7, 9/2, 6/1, 83/24) are grandfathered—do not migrate or promote them.
- **Physics & safety:** MuJoCo / URLab owns simulated physics (5 ms step, 50 Hz policy); Unreal Chaos never simulates the robot. Level 2 walk (`RobotControl/walk/`) and console poses/modes are simulation-only. Never start a real-robot session or weaken safety checks unless explicitly requested.

## Control UI (`src/`, Profile A) & Showcase (`web/`)
- **Two clients:** Blazor (`src/`, local operator console, no sign-in, not deployed) handles training, library, and real-robot paths; Unreal (`UnrealProject/`) is a simulation-only scenario lab. Only `web/` deploys to Azure Static Web App `swa-porobottrain` via `.github/workflows/deploy.yml`.
- **UI rules:** Radzen only (`RadzenButton class="po-plain ..."`, Radzen CSS loaded first in `app.css`), one layout (`MainLayout`), `NotFound`, FluentValidation registered by type with inline `FieldError`, no `alert()`/`confirm()`, Serilog, `/health` and `/api/diag` sharing cached `ServiceHealthReport`.

## Workflow & Verification
- Preserve local work; do not commit, push, or deploy unless requested. One Unreal editor or headless browser at a time. Never run test suites against the live site.
- Verify: `ruff check .`, `ruff format --check .`, `pytest`, `python web/build.py --check`, `dotnet format PoRobotTrain.slnx --verify-no-changes`, `dotnet build PoRobotTrain.slnx -c Release`, `dotnet test` (Unit, Integration), and `scripts/run-e2eui.ps1`.
