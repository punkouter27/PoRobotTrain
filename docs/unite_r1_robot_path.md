# From a portable UNITE brain to the physical R1

The owner's only robot is a Unitree R1 (UNITE creature `unitree_r1_a5`). A UNITE brain reaches it only when it meets
rule R43 in `../PoPunkouterSoftware/docs/unite/RULES.md`, and `verify_policy.py --require-robot-ready` refuses
anything less. This page is the checklist, in order, with the tools that already exist here. Tick a box only with the
evidence named beside it.

Status as of 2026-12-03: **step 1 in progress.** The from-scratch v3 stand brain (`r1_stand_v3`) stalled at 8/10: it
never learned to step, so it fell at every 0.8 m/s push and whenever it faced downhill on the 8 deg slope. The walk
brain (`r1_walk_v3`, 9/10, push 1.5 falls/min) already passes 9/10 stand corners at zero command, so `r1_stand` now
fine-tunes from it, with the full envelope from the first iteration (`--curriculum full`) and pushes in 90% of episodes
(`--push-on-prob 0.9`); `r1_walk` gets the same push fine-tune. The twin is now 29.000 kg, Unitree's published figure,
the same as UNITE (`scripts/build_mjcf.py` `MASS_TARGET_KG`; the robot has still not been weighed). From step 2 on
everything needs the robot: `RobotControl/configs/sim_calibration.yaml` still reads `last_calibrated_at: null`.

## 1. A portable brain (simulation only)

- [ ] Train the skill with the UNITE trainer (`robotcontrol.training.unite.train`), or let
  `PoPunkouterSoftware/scripts/global/unite_pipeline.py run r1_stand` train it until it passes.
- [ ] Sidecar says `portable: true` (all 10 corners, tier `release`, R40/R41). Evidence: `policy.json`, `eval.json`.
- [ ] Published to the brain store (`docs/unite/tools/brains.py publish`, R44) and accepted unchanged by this app
  (`scripts/accept_brain.ps1 -Brain <onnx>`: the deploy-path runtime on the ground twin and the calibrated twin, plus
  `--require-portable`; the pipeline runs it for consumer `PoRobotTrain`) and another (PoBoxUnreal
  `Scripts/accept_brain.ps1`).
- [ ] Installed here from the store: `brains.py fetch <name> --out RobotControl/models/unite` (re-hashed, sidecar
  re-checked). That folder is the `<brain_dir>` of every step below.

## 2. Measure the robot (closes RULES.md section 9 gaps 1-4)

- [ ] **Weigh it.** Both twins are 29.000 kg (Unitree's published figure, the owner's best guess until weighed); if the
  scale says otherwise, correct the creature's `mass_target_kg` and regenerate it through `build_creatures.py` (new
  `morphology_sha256`, every brain re-gated), and set `MASS_TARGET_KG` in `scripts/build_mjcf.py` to the same number.
  Never drop the head links to match mjlab.
- [ ] **Floor and feet.** Note the floor you will use; the twin's contact (`condim 6`, foot friction 1.0) is outside
  the training envelope (`condim 3`), see gap 9.
- [ ] **Connect and preflight** - `docs/robot_connection_guide.md` stages 1-4 (wire, robot kit, read-only preflight,
  shadow run with nothing sent).

## 3. Calibrate the twin (R43: parity RMS <= 2 deg, max <= 5 deg)

- [ ] Record the safest motion first (`neck_turn` on the stand) - guide stage 6a.
- [ ] `python -m robotcontrol.tools.calibrate_sim ...` on the logs until `sim_calibration.yaml` has
  `last_calibrated_at` set and `parity_rms_deg` <= 2, `parity_max_deg` <= 5.
- [ ] `python -m RobotControl.tools.robot_gate diff <brain_dir> --sim <sim.npz> --real <real.npz>` records
  `sim_real_diff` for this exact brain: < 5 deg per joint at every 20 ms tick over >= 500 ticks. This is the only
  sim-to-real evidence that counts.

## 4. A robot-tier brain

- [ ] The card becomes tier `robot` through the deploy gate, not a retrain: the weights are the portable brain's, and
  tier `robot` (envelope `trainer.tiers.robot`: >= 10^7 steps, portable, robot) adds only the R43 evidence. When
  `gantry` and `low_gain` have passed, `robot_gate` writes the card's `robot` block (calibration, sim_real_diff,
  deploy gate, bring-up), keeps the release card as `policy.training.release.json`, and reseals the sidecar with
  `verify_policy.py --write`.
- [ ] `verify_policy.py <policy.onnx> --creature unitree_r1_a5 --verify-sidecar --require-robot-ready` -> OK.

## 5. Staged bring-up through this repo's deploy gate (never by copying the .onnx)

`python -m RobotControl.tools.robot_gate status <brain_dir>` shows every check above and the next stage. Before a
stage, `robot_gate allow <brain_dir> <stage>` must exit 0; after it, record the outcome with
`robot_gate stage <brain_dir> <stage> --pass|--fail --log <telemetry> --note "..."`. Stages pass only in order, and a
failure clears that stage and every later one. Records are keyed by the ONNX sha256 (`logs/robot_gate/`), so a
retrained brain starts again from `gantry`. The gate moves no motor; the runner does:

```powershell
# rehearse the stage on the twin (same loop, gains and limits; no gate needed)
.venv-train\Scripts\python.exe -m RobotControl.unite_runner <brain_dir> --stage gantry --target sim
# shadow run on the robot: live state in, brain runs, nothing published
.venv-train\Scripts\python.exe -m RobotControl.unite_runner <brain_dir> --stage gantry --target real --observe
# the stage itself: refused (exit 5) unless `robot_gate allow` passes; type the stage name to start
.venv-train\Scripts\python.exe -m RobotControl.unite_runner <brain_dir> --stage gantry --target real
```

`RobotControl/unite_runner.py` drives all 28 roles through `PolicyRunner` + `SafetyGuard` (the `main_runner` path):
moves to the default pose over 3 s, damps on a trip or Ctrl-C, refuses foreign brains. Stage profiles: `gantry` and
`low_gain` (kp x0.5, kd x0.71) on the stand, `supported_floor` and `free` on the floor; zero command until `free`, and
never outside the brain's trained command range. A safety trip is recorded as a failure automatically; a pass is
recorded only when the operator says so.

- [ ] `gantry` - hanging, feet off the floor.
- [ ] `low_gain` - reduced gains, ready to cut power.
- [ ] `supported_floor` - feet down, harness or spotter taking the load.
- [ ] `free` - only after every stage above passed, in order.

Each stage follows `docs/robot_connection_guide.md` stage 5 safety rules (small motions first, emergency stop in
hand). A brain that fails a stage goes back to step 3 or 4, not forward.
