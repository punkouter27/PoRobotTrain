# From a portable UNITE brain to the physical R1

The owner's only robot is a Unitree R1 (UNITE creature `unitree_r1_a5`). A UNITE brain reaches it only when it meets
rule R43 in `../PoPunkouterSoftware/docs/unite/RULES.md`, and `verify_policy.py --require-robot-ready` refuses
anything less. This page is the checklist, in order, with the tools that already exist here. Tick a box only with the
evidence named beside it.

Status as of 2026-11-30: **step 1 in progress** (first release-tier stand brain trained; 7/10 envelope corners at
iteration 1000, continuing). Everything from step 2 on needs the robot and has not started:
`RobotControl/configs/sim_calibration.yaml` still reads `last_calibrated_at: null`.

## 1. A portable brain (simulation only)

- [ ] Train the skill with the UNITE trainer (`robotcontrol.training.unite.train`), or let
  `PoPunkouterSoftware/scripts/global/unite_pipeline.py run r1_stand` train it until it passes.
- [ ] Sidecar says `portable: true` (all 10 corners, tier `release`, R40/R41). Evidence: `policy.json`, `eval.json`.
- [ ] Published to the brain store (`docs/unite/tools/brains.py publish`, R44) and accepted unchanged by another app
  (PoBoxUnreal `Scripts/accept_brain.ps1`).

## 2. Measure the robot (closes RULES.md section 9 gaps 1-4)

- [ ] **Weigh it.** The twin is 29.000 kg (Unitree's published figure); if the scale says otherwise, correct the
  creature's source and regenerate it through `build_creatures.py` (new `morphology_sha256`, every brain re-gated).
  Never drop the head links to match mjlab.
- [ ] **Floor and feet.** Note the floor you will use; the twin's contact (`condim 6`, foot friction 1.0) is outside
  the training envelope (`condim 3`), see gap 9.
- [ ] **Connect and preflight** - `docs/robot_connection_guide.md` stages 1-4 (wire, robot kit, read-only preflight,
  shadow run with nothing sent).

## 3. Calibrate the twin (R43: parity RMS <= 2 deg, max <= 5 deg)

- [ ] Record the safest motion first (`neck_turn` on the stand) - guide stage 6a.
- [ ] `python -m robotcontrol.tools.calibrate_sim ...` on the logs until `sim_calibration.yaml` has
  `last_calibrated_at` set and `parity_rms_deg` <= 2, `parity_max_deg` <= 5.
- [ ] `python -m robotcontrol.tools.sim_real_diff ...` shows < 5 deg per joint at every 20 ms tick over >= 500 ticks.
  This is the only sim-to-real evidence that counts.

## 4. A robot-tier brain

- [ ] Retrain (or fine-tune from the portable brain with `--init`) so the card is tier `robot` (envelope
  `trainer.tiers.robot`: >= 10^7 steps, portable, robot) for this creature, which carries the `hardware` block (R21).
- [ ] `verify_policy.py <policy.onnx> --creature unitree_r1_a5 --verify-sidecar --require-robot-ready` -> OK.

## 5. Staged bring-up through this repo's deploy gate (never by copying the .onnx)

- [ ] `gantry` - hanging, feet off the floor.
- [ ] `low_gain` - reduced gains, ready to cut power.
- [ ] `supported_floor` - feet down, harness or spotter taking the load.
- [ ] `free` - only after every stage above passed, in order.

Each stage follows `docs/robot_connection_guide.md` stage 5 safety rules (small motions first, emergency stop in
hand). A brain that fails a stage goes back to step 3 or 4, not forward.
