# Agent guide — PoRobotTrain

PoRobotTrain is the Unitree R1 digital twin and robot console. It does not train or evaluate brains (owner
decision 2026-12-03): all RL training and the certified evaluation live in `../PoPunkouterSoftware`
(`docs/unite/tools/unite_train.py`, `unite_eval.py`), and brains come from there. This repo has four jobs: observe a
brain on the virtual R1, test and diagnose the physical R1, move parts heuristically on the stand, and deploy a
finished ONNX to the robot.
Read `README.md` and the relevant procedure in `docs/` before changing the
simulator, deployment, or robot-control path. The file
`RobotControl/configs/r1_joint_map.yaml` is the source of truth for joint order,
motor slots, limits, gains, and defaults.

The guide has three parts: **1. Coding standard** (project contracts, the .NET control UI, the Po Game Standard),
**2. Concurrent work** and **3. Verify the repo** (exact commands).

## 1. Coding standard

### Project contracts

- Keep MuJoCo simulation, the browser 3D viewer, and hardware interfaces
  aligned with the same model, timing, joint map, and ONNX deployment contract.
  Do not silently reorder or reinterpret observations, actions, or motor slots.
- The interface shape and hashes are pinned in `contracts.lock.json` (re-pin with
  `scripts/pin_contract.py`, a deliberate act); a brain runs only when its `policy.json` sidecar matches
  (`scripts/accept_brain.ps1` checks it); every existing policy is listed in
  `agents/registry.json`. See `docs/cross_compatibility.md`.

### Cross-app agent format (every brain this repo runs)

PoRobotTrain is one app in a family that shares agents. The rules live in
`PoPunkouterSoftware/docs/unite/RULES.md`; this repo is the first to conform. Four things decide whether a brain can be used
anywhere else, and all four are enforced, not documented:

- **One interface for every creature.** Role-ordered, not joint-ordered: **131 observations**
  (`joint_pos_rel` 28, `joint_vel` 28, `prev_action` 28, `base_ang_vel` 3, `projected_gravity` 3,
  `velocity_commands` 3, `gait_phase` 2, `role_mask` 28, `morphology_onehot` 8) and **28 actions**
  (`clip(default + a*action_scale, soft_lo, hi)`). Roles this creature lacks are zero-filled and
  PD-held at nominal. Get the numbers from `RobotControl/configs/contract.py`, never from a literal.
- **The observation is shared data, the builder is not.** `PoPunkouterSoftware/docs/unite/tools/role_obs.py` writes
  `golden_role_obs.npz` (100 states per creature). Any runtime that builds the 131 floats — Python runner,
  web twin, a Unity plugin — must reproduce that golden to 1e-5. Two implementations agreeing is
  evidence; one library imported from two places is not.
- **No normalisation inside the exported graph** (R9). Normalisation belongs in the runtime and is
  declared in `contract.observation.normalizer`. The shipped Level 0 and head-skill policies violate
  this, which is why they are legacy and cannot be ported — only retrained.
- **Legacy is fenced, not migrated.** The 23/7, 9/2, 6/1 and 83/24 interfaces stay runnable
  (`agents/registry.json` marks them `legacy`) and are never promoted. New work targets 131/28 only.

Where each piece lives:

| Thing | Path |
|---|---|
| the pinned shape + hashes | `contracts.lock.json` (`scripts/pin_contract.py`) |
| the one source of interface numbers | `RobotControl/configs/contract.py` |
| the 131-float builder + action map | `RobotControl/execution/role_interface.py` (proved against the goldens in `tests/test_role_interface.py`) |
| watch a brain on the virtual R1 | `RobotControl/execution/unite_play.py` (`scripts/accept_brain.ps1` wraps it) |
| the policy inventory | `agents/registry.json` (`scripts/agent_registry.py`) |
| the reference builder + goldens | `PoPunkouterSoftware/docs/unite/tools/role_obs.py`, `PoPunkouterSoftware/docs/unite/creatures/*/golden_role_obs.npz` |
| one env for every creature | `PoPunkouterSoftware/docs/unite/tools/role_env.py` |
| training + certified eval (not here) | `PoPunkouterSoftware/docs/unite/tools/unite_train.py`, `unite_eval.py` |

New brains are trained and exported in PoPunkouterSoftware, never here. Never hand-write an interface constant,
reorder an observation to make an old brain load, or invent a creature contract: stop and report instead.

- Headless MuJoCo (Python) is the only simulated physics; no viewer simulates the robot. Preserve the
  documented 5 ms physics step and 50 Hz policy rate.
- Keep the Level 0 scope bounded to the stand-mounted upper-body policy and
  its documented safety checks. Do not start a real-robot session or change
  hardware safety behavior unless explicitly requested.
- Keep generated models, policies, and external reference checkouts in their
  documented locations. Do not replace or promote a policy without its
  validation gate.
- Operator console (`RobotControl/behaviours/console.py`, `docs/service_api.md` sections 4-7): poses, motions and
  modes power several joints, so they stay simulation-only (the service refuses target `real`); the pre-flight
  checklist and session limits may only add restrictions; zero offsets are stored, never applied to a controller.
- One client: the Blazor web app (`src/`) works with the R1 on its stand: the brain library (installed brains and
  their stored sessions; no Train button), every real-robot path (preview, read-only check, pre-flight, confirm,
  mirror), health, logs, and the WebGPU three.js 3D viewer, the one place to view and play back UNITE ONNX
  behaviours. Two tabs, Run (`/`) and Library (`/skills`); System (`/system`) opens from the robot status chip and
  Help from the "?" beside it (2026-12-07: Operate and Run on R1 merged into Run; Sim Lab, the assistant, voice, Teach a
  pose, the gap check, the calibration wizard and network profiles were removed from the UI; their service endpoints
  in `docs/service_api.md` remain). The public showcase (`web/`) is a static site.

### Blazor control UI (`src/`, Profile A)

- Preserve existing local work. Do not commit, push, or deploy unless explicitly
  requested.
- Checks before a push: the list in [§3 Verify the repo](#3-verify-the-repo-exact-commands) (the one copy). Run the
  smallest relevant validation scripts for changed code.
  Report skipped device and hardware gates explicitly; the mock bridge is not evidence that the robot is driven.
- For UI changes, document before/after screenshots and an HTML report under `SCREENSHOTS/`.
- Radzen is the only component library (`Radzen.Blazor` pinned in `Directory.Packages.props`; owner decision, Radzen
  wins). Buttons are `RadzenButton class="po-plain ..."`: Radzen's theme sits in a low CSS layer (`app.css`
  `@layer radzen, po-reset`), `po-plain` drops the theme look, so the app's `po-chip` / `po-btn` styling stays. Inputs
  are `RadzenTextBox` / `RadzenNumeric` / `RadzenDropDown` / `RadzenCheckBox` / `RadzenSlider` / `RadzenFileInput`.
  Allowed exceptions (no other raw form controls): read-only data tables (`<table class="diag-table">` on Health,
  Setup, Diagnostics, Robustness, the keyframe grid; `<table class="lib-table">` on the Library). The Radzen theme
  CSS is loaded once, by the first `@import` of `app.css` (a browser test, `RadzenCssTests`, checks it). The three.js / WebGPU twin `<canvas>`, the joint-history
  `<canvas>` and SVG charts are drawings, not form controls.
- Joint sliders move a joint once, on release (pointer up / key up over the slider), never on every drag step.
- Form rules are FluentValidation validators in `src/PoRobotTrain.Shared/Validation` (same rules as the behaviour
  service), registered BY TYPE (`AddScoped<IValidator<X>, XValidator>`) in the Client and the Api `Program.cs` (no
  assembly scan, trimming-safe; the Api endpoints take them from DI) and shown inline with
  `FieldError`. No `alert()` / `confirm()`.
- One layout (`MainLayout`: title top-left, version stamp in the footer after the content; the red STOP is in the
  Run page's Ready panel (step 1), not the header), a
  NotFound page, loading / empty / error states. API endpoints live in `Features/*` modules (`MapXEndpoints`), Serilog,
  `/health` (ASP.NET health checks). `/health` and `/api/diag` share ONE cached probe of the behaviour service
  (`Features/Diagnostics/ServiceHealthReport.cs`: GET /status, kept 60 s while reachable, 5 s while not; the service
  down = `Degraded`, still 200). `/diag` also probes the browser runtime live; capabilities that are off on purpose
  (WebGPU, speech recognition) show a grey OFF, are not counted in the FAILING pill and do not fail the page.
- Sign-in: Microsoft Entra ID OIDC (`Features/Auth/EntraAuthenticationSetup.cs`, PKCE + `form_post`, `Entra` / `AzureAd` config, owner allow-list, HttpOnly session cookie) with a minimal `/login` (`/signin`) page (title + single `Sign in with Microsoft` RadzenButton) and user email in `.po-header`. When `Entra:ClientId`/`ClientSecret` are unconfigured on direct loopback, local operator fallback (`operator@localhost`) and loopback `/api/robot/estop` keep the offline robot console operable. `/diag` and `/health` report Entra status.
- The control UI is NOT deployed; only the static showcase (`web/`) is.

### CI/CD and Azure

- `.github/workflows/deploy.yml` (the only workflow): on push to `master` it runs the Python checks (ruff, pytest),
  the .NET checks (format, Release build with 0 warnings, Unit, Integration), builds the showcase site
  (`web/build.py`), deploys it to the Azure Static Web App `swa-porobottrain` (resource group `PoRobotTrain`, secret
  `AZURE_STATIC_WEB_APPS_API_TOKEN`) and checks `/`, `/diag` and the `X-Commit` header (= the pushed commit) live.
- **Hosting:** Azure Static Web App `swa-porobottrain` (RG `PoRobotTrain`), Free tier; the control UI is not hosted. Never
  run test suites against the live site; live checks = at most 6 page loads + /diag + X-Commit.

### Deliberate deviations

| Deviation | Why | Commit sha / date | How to undo |
|---|---|---|---|
| Red STOP moved from the header (every page) to the real-robot area of the home page (since 2026-12-07: the Ready panel, step 1 of the Run page, once, whatever is chosen to run); `/estop` stops only real-robot jobs and reports `robot: confirmed/unconfirmed` | owner decision 2026-11-30 (`docs/prd.md` B1-B3): the STOP means the physical robot; simulation has its own Stop | 2026-11-30 (local, uncommitted) | put `<EstopButton />` back in `MainLayout` and restore the old `Console.estop` |
| Radzen exceptions: read-only `<table class="diag-table">` / `lib-table` tables; the twin and joint-history `<canvas>` and SVG charts are drawings | allowed kinds (Profile A) | `03ff3b2` 2026-11-22 (local) | — |
| /diag (control UI and showcase): capabilities off on purpose (WebGPU, speech recognition; the showcase's switched-off row) show a grey **Off**, not counted | not faults | `03ff3b2`, `8b5dd01` 2026-11-22 (local) | — |
| Control UI: version stamp in the footer after the content; showcase: sticky 20 px footer on desktop, static on phones | a fixed stamp covered content on phones | `03ff3b2`, `8b5dd01` 2026-11-22 (local) | `git revert` the stamp part |
| The Blazor control UI is not deployed (local operator console); only `web/` is | it drives the robot | — | — |

### Po Game Standard (Unity / Unreal RL games)

This repo is one of several independent Po games. Since 2026-11-30 it has no game-engine client (the Unreal client
was removed); the engine-specific lines below apply to the other Po games, and here the page, version and /diag rules
apply to `web/` and the Blazor console. It owns every file:
nothing is generated from, synced with, or required to stay identical to another repository (no "same file in
every game" headers, no sync scripts that copy into other repos). Third-party code it needs (ML-Agents, MuJoCo
plugins) is vendored INSIDE this repo at a pinned version. Azure resources may be shared through `PoShared`.

#### Repo skeleton
```
README.md   AGENTS.md (< 300-word pointer to docs/AGENTS_REFERENCE.md and docs/agent_reference.md)
docs/       lowercase, all prose (no DOCS/, no root DESIGN.md/SPEC.md/tasks.md — move them into docs/)
scripts/    build/publish/helper scripts (Unity: Tools/ is renamed scripts/ unless Unity itself needs it)
.github/workflows/<one file>.yml   the ONLY workflow
pyproject.toml with a [tool.ruff] section for any Python in the repo
```
No absolute local paths (C:\Users\...) committed anywhere. No build outputs or node_modules tracked.

#### Web page around the game (WebGL template / web viewer)
- The page chrome is drawn ONCE, by the HTML page, OUTSIDE the game canvas, so it can never overlap the HUD:
  a 44px top bar (game name top-left, settings gear / fullscreen top-right) and the version `vYYMMDD` bottom-right
  in the bar's counterpart or a 20px footer strip. The canvas fills the remaining viewport.
- The in-game HUD does NOT repeat the game name or version (it may show them inside menus, not as corner chrome).
- Same tokens as the web apps: dark background `#0b0f17`, surface `#121826`, text `#e6e9f2`, muted `#9aa3b5`,
  accent `#6366f1`, Inter/system-ui font. Text ≥ 4.5:1 contrast.

#### Orientation (C11)
The canvas fills any viewport (no fixed portrait aspect, no pillarboxing). UI is anchored and DPI-scaled
(Unity: CanvasScaler "Scale With Screen Size" or UI Toolkit PanelSettings scale-with-screen; Unreal: UMG anchors +
DPI curve). Must be checked at 1600x900 (landscape) and 450x800 (portrait) — screenshots in the PR/commit notes.

#### Version
One stamp, UTC `yyMMdd`, computed once by the publish/build script and injected into: index.html, diag.html,
and the player (`PlayerSettings.bundleVersion` / Unreal ProjectVersion) so `Application.version` matches the page.

#### /diag (games)
`/diag` (static `diag.html` generated by the publish script) titled **System status**, same layout as the web apps:
overall banner, then **API / Data / Services** sections. It must LIVE-probe (fetch from the browser, with latency)
every external dependency the game really calls (leaderboard tables/functions, weather APIs, AI APIs, replay bundles,
model files), plus the WebGL2 capability and that the build bundle files exist. Nothing hard-coded as "Ready".
The checks are listed in the repo's own config (e.g. `scripts/webgl.json` → `diagChecks`).

#### In-game diagnostics overlay (C12)
`Tab` (and a 44px corner button on touch devices) toggles an overlay showing: FPS, current episode reward,
inference latency (ms, rolling average), curriculum stage. Readable text (≥ 4.5:1 on an opaque panel).

#### Demo mode (C13)
After 30 s with no input (keyboard, mouse, touch, gamepad) from load or from last input: hide non-essential HUD,
all agents are driven by the trained policy (inference only), showcase cameras cycle (~6–8 s each); any input
returns control and the HUD. Idle threshold, camera list and dwell time are editor-tunable assets.

#### Rewards + editor-first config (C9, C10)
Reward includes penalties for joint torque², joint angular velocity², action rate ‖a_t − a_{t−1}‖², and foot sliding
(foot planar speed while in contact), each with its own weight. Reward weights, curriculum thresholds, cameras and UI
references live in ScriptableObjects / `[SerializeField]` (Unity) or DataAssets / `UPROPERTY(EditAnywhere,
BlueprintReadWrite)` (Unreal); Python trainers (PoPunkouterSoftware for this repo) read the same values from their training config. Changing a
penalty does not retrain shipped policies — note this in docs when shipped models predate the change.

#### Workflow
- Unity: the WebGL player is built locally with the EXACT pinned editor (Unity cannot be licensed in CI) by
  `scripts/publish_webgl.ps1`, which runs EditMode tests first, then builds, zips and publishes a `webgl-*` release.
  The one workflow: on release → deploy to the game's Static Web App → check the live page AND /diag; on push →
  Python checks (`ruff check`, `ruff format --check`, `pytest`) only.
- Unreal: the one workflow builds and deploys the repo's web front (viewer / showcase + /diag) to its Static Web App,
  after Python checks. The Unreal project must compile from a fresh clone (all plugins vendored in `Plugins/`).

#### Tests
Python: real pytest tests (collected by pytest, not ad-hoc scripts), ruff clean. Unity: EditMode tests pass before
every publish. Tests never write into tracked files.

## 2. Concurrent work

- Preserve existing local work. Do not commit, push, or deploy unless explicitly requested.
- One headless browser at a time on this PC.
- `scripts/run-e2eui.ps1` picks free ports and starts its own behaviour service, so it runs beside a dev session on
  5080/8765 (`-Port` / `-ServicePort` pin them). It stops everything it started.
- Report skipped device and hardware gates explicitly; the mock bridge is not evidence that the robot is driven.
  Never start a real-robot session from tests.
- For UI changes, document before/after screenshots and an HTML report under `SCREENSHOTS/`.

## 3. Verify the repo (exact commands)

This is the one list of checks; AGENTS.md, README and CI (`.github/workflows/deploy.yml`) follow it. CI runs the
same commands on Linux and also fails when a test tier is over its cap (Unit 100, Integration 50, E2E UI 25; pytest
splits by the `integration` marker). Once per clone: `git config core.hooksPath .githooks` (rejects commit messages
without words) and `git config core.autocrlf false` (`.gitattributes` keeps LF everywhere).

```powershell
# Python (repo root; .venv as in README)
.venv\Scripts\python.exe -m ruff check .
.venv\Scripts\python.exe -m ruff format --check .
.venv\Scripts\python.exe -m pytest                       # -m integration / -m "not integration" for one tier
.venv\Scripts\python.exe web\build.py --check           # showcase build + /diag checks, nothing written
.venv\Scripts\python.exe scripts\gen_joint_catalog.py --check   # C# joint table == r1_joint_map.yaml
# .NET control UI
dotnet format PoRobotTrain.slnx --verify-no-changes
dotnet build PoRobotTrain.slnx -c Release            # 0 warnings (TreatWarningsAsErrors)
dotnet test tests\PoRobotTrain.Unit -c Release --no-build
dotnet test tests\PoRobotTrain.Integration -c Release --no-build
powershell -ExecutionPolicy Bypass -File scripts\run-e2eui.ps1   # browser tier; add -Headed for hardware WebGPU
```

Last full run (2026-12-07, two tabs: Run and Library, System from the status chip, after the UI removals; first-stage gate
rule; wall-clock robot loop): pytest 52/52 groups passed; ruff, web build and joint catalog clean; `dotnet format`
clean; Release build 0 warnings; Unit 42/42; Integration 47/47; E2E UI 18/18. Not run on the robot: the wall-clock loop (`LoopClock`) and
the in-app robot code update. Later the same day (brain loop safety: stale-state trip at 0.1 s, no slew
step on a repeated reading, the 3 s move to the start pose through `SafetyGuard` (`PolicyRunner.ramp_to`), 0.5 s of
damping at shutdown, a slow-loop warning, SIGTERM/SIGHUP stop every real runner): pytest 53/53 groups, ruff, web build
and joint catalog clean; .NET tiers not re-run (no C# change). On 2026-12-08 the R1 got this code and a shadow run of `r1_gantry_hold_q1206` held 50 Hz with no trip. Then the Run page's "Joints vs start" chip and drawer (`StartPosePanel`, `StartPose`) and `user_data/` left out of the robot kit and its code hash (diagnostics records made the robot look "old"): ruff and pytest clean; `dotnet format` clean; Release build 0 warnings; Unit 43/43; Integration 47/47; E2E UI 18/18 (a first full run timed out the two STOP tests on a cold start; alone and on the re-run they pass). Then (2026-12-07, owner) the Run page's two switches gave way to one behaviour dropdown in step 2, grouped 1 on the stand / 2 lying down / 3 open field (`BehaviourCatalog`, `BehaviourPicker`), brains play in 3D on the virtual robot too, and step 3 is Copy to the R1 (`skills/push` or `unite/gate/push`), then play; open-field brains still go gantry → low_gain → supported_floor → free, and One joint / Leg sweeps are Tools chips: `dotnet format` clean; Release build 0 warnings; Unit 43/43; Integration 47/47; E2E UI 17/18. The STOP test fails at its second `/` load (networkidle timeout), and it fails the same way at the unchanged HEAD on this PC.

UI changes: the before/after report under `SCREENSHOTS/` is one command. It Release-publishes this tree and the
`-Before` ref (default `HEAD~1`, a temporary worktree), runs each with the behaviour service in simulation, shoots `/`,
`/diag`, `/skills` (or `-Routes`) at 1366x768 and 390x844 in headless Edge (never the live site), or takes `-BeforeDir`
PNGs named `*_<route>_<W>x<H>.png`:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\screenshots.ps1 -Feature <name> [-Before <ref> | -BeforeDir <dir>] [-Routes "/?do=brain"] [-Notes "..."]
# -> SCREENSHOTS/<feature>_report.html, <feature>_sidebyside.png, <feature>_{before,after}_<route>_<W>x<H>.png
```

The reach cloud and its /diag "Reach kernel" row (with `gpu_tolerance.js` and `tests/test_reach_tolerance.py`) were
removed on 2026-12-07 with the other 3D-view extras.

## Reinforcement-learning training lives in PoPunkouterSoftware

Owner rules (2026-11-29, 2026-12-03). Every Po RL brain uses the UNITE framework at `../PoPunkouterSoftware/docs/unite`,
and for this repo all training and the certified evaluation run there, not here.

- **No trainers here.** Do not add PPO code, environments, reward configs, benchmark kits, robustness sweeps or
  duel evaluators to this repo. Ask for a brain to be trained in PoPunkouterSoftware.
- **Brains follow the creature's contract.** `docs/unite/creatures/<creature>/contract.json` fixes the 131-observation /
  28-action role-ordered interface. If the body has no contract there, stop and report. Do not invent one.
- **Run UNITE from the deployed copy (owner, 2026-12-08).** A Complete model and brain are physically deployed into
  this repo by PoPunkouterSoftware Step 6: the model in `unite/models/<id>/`, the brain in `unite/brains/<brain>/`,
  hashes in `contracts.lock.json`. Run them from those copies; never read `../PoPunkouterSoftware` at run time, so
  later UNITE changes cannot affect this repo until it is deployed again. Never hand-edit the copies. Loaders and
  observation builders here are this repo's own code; repos share no code.
- **Load portable brains unchanged.** A brain trained elsewhere is not retrained or re-exported here; accept it with
  `scripts/accept_brain.ps1` (sidecar portability + twin playback, JSON verdict) and watch it with
  `python -m RobotControl.execution.unite_play`.
- **Legacy brains are grandfathered.** Shipped non-UNITE brains (Level 0, the head skills in `models/head_skills`) keep
  running and are never migrated or promoted.
