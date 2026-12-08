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
everything needs the robot. `RobotControl/configs/sim_calibration.yaml` was first fitted on 2026-12-03 (parity 1.20 deg RMS,
2.40 deg max) from a head_yaw-only run; no arm, waist or leg motion has been measured yet.

## 1. A portable brain (simulation only)

- [ ] Train the skill in PoPunkouterSoftware (all training starts and ends there): the site's training wizard
  (`/global/training`, Step 3), or `PoPunkouterSoftware/scripts/global/unite_pipeline.py run r1_stand`, which registers
  its run with the site. Review it on Steps 4-5.
- [ ] **Complete brains only** (owner decision 2026-12-03): mark it Complete on PoPunkouterSoftware Step 5, then Step 6
  "Export to repo" puts it in this repo's `unite/brains/<name>/` (UNITE R52) (`brains.py fetch`: hash and sidecar re-checked). The
  Library > Whole-body brains (`/skills?type=brains`) lists only `unite/brains` (Step 6 exports and brain store fetches)
  and the store index `../PoPunkouterSoftware/docs/unite/brains.json`. It never reads PoPunkouterSoftware's training
  folders and has no way to add another folder. A brain there whose sidecar has neither `portable: true` nor
  `posture_portable: true` shows as not playable, "not Complete in PoPunkouterSoftware", and the service refuses to
  play, accept or stage it.
- [ ] Sidecar says `portable: true` (all 10 corners, tier `release`, R40/R41). Evidence: `policy.json`, `eval.json`.
- [ ] Published to the brain store (`docs/unite/tools/brains.py publish`, R44) and accepted unchanged by this app
  (`scripts/accept_brain.ps1 -Brain <onnx>`: the deploy-path runtime on the ground twin and the calibrated twin, plus
  `--require-portable`; the pipeline runs it for consumer `PoRobotTrain`) and another (PoBoxUnreal
  `Scripts/accept_brain.ps1`).
- [ ] Installed here from the store: `brains.py fetch <name> --out unite/brains` (re-hashed, sidecar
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
- [ ] `sim_real_diff` for this exact brain: < 5 deg per joint at every 20 ms tick over >= 500 ticks. This is the only
  sim-to-real evidence that counts. It is **measured by the brain's first stage** (step 5): only a real run of this
  brain gives the log to compare, so the first stage may start with the load check and the calibrated twin alone, and
  it is recorded as passed only when the diff of that run's own log is inside the limit (`bringup_report`, or
  `robot_gate diff <brain_dir> --sim <sim.npz> --real <real.npz>` then `robot_gate stage ... --pass --log <real.npz>`).
  Every later stage needs the diff before it starts.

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
failure clears that stage and every later one. The first stage (`gantry`; a posture brain's one stage) is allowed
without a `sim_real_diff` and refuses `--pass` until that run's diff is inside the limit (changed 2026-12-07: before,
no stage could start without a diff, and no diff could exist without a stage). Records are keyed by the ONNX sha256 (`logs/robot_gate/`), so a
retrained brain starts again from `gantry`. The gate moves no motor; the runner does:

```powershell
# rehearse the stage on the twin (same loop, gains and limits; no gate needed)
.venv\Scripts\python.exe -m RobotControl.unite_runner <brain_dir> --stage gantry --target sim
# shadow run on the robot: live state in, brain runs, nothing published
.venv\Scripts\python.exe -m RobotControl.unite_runner <brain_dir> --stage gantry --target real --observe
# the stage itself: refused (exit 5) unless `robot_gate allow` passes; type the stage name to start
.venv\Scripts\python.exe -m RobotControl.unite_runner <brain_dir> --stage gantry --target real
```

### Getting the brain onto the robot: `robot_gate push` (the only path)

```powershell
.venv\Scripts\python.exe -m RobotControl.tools.robot_gate push <brain_dir> gantry
```

`push` issues a **ticket** (`gate_ticket.json`) only if the laptop gate allows that stage now. The ticket names one
policy sha256 and one stage and expires after 2 h. `push` then copies the onnx, sidecar, card and ticket to
`~/porobot/unite_brains/<sha16>/`. On the Jetson, where there are no UNITE tools, the runner decides from the ticket:
the wrong file, the wrong stage or an expired ticket means exit 5 and no motor moves. `push` first compares the
robot's `KIT_MANIFEST.json` `code_sha256` with the laptop's code. If they differ, it refuses and tells you to run
`scripts\push_to_robot.ps1` (in the app: Update robot code, in step 1 of the Run page and on System), so the robot
never runs a brain on older runner or safety code. After a stage on the
robot, record the outcome on the laptop with `robot_gate stage`, as the runner prints. Issue a new ticket
(`push` again) for each stage.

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

### Posture brains (UNITE v3.2: gantry and supine)

A posture brain (sidecar `"posture": "gantry" | "supine"`, R49-R50) is trained for one posture, not for standing.
It is never `portable`; its evidence is `posture_portable`. It gets its own short gate:

| Brain posture | Checks to start its first stage | To pass it | Stages | Where the robot is |
| --- | --- | --- | --- | --- |
| standing | portable, calibration | sim_real_diff of that run | gantry, low_gain, supported_floor, free (later stages: sim_real_diff first; floor stages: robot_ready) | stand, then floor |
| gantry | posture_portable, calibration | sim_real_diff of that run | `gantry` | hanging on the stand, feet clear |
| supine | posture_portable, calibration | sim_real_diff of that run | `supine` | flat on its back on the floor |

- `robot_gate status` shows the posture and its stage list; `allow`, `push` and `stage` refuse a stage outside it, and
  `unite_runner` refuses (exit 5) before anything else when the posture and the stage do not match (a gantry brain
  on `low_gain`, a standing brain on `supine`, ...). No robot card is written for a posture brain.
- `scripts\accept_brain.ps1 -Brain <policy.onnx> -RequirePosture gantry|supine` accepts a posture brain on its own
  scene; without the flag a posture brain is refused, and a standing brain is refused with the flag.
- `unite_play.py --scene gantry|supine --command VX VY WZ` plays one on the twin: the start comes from
  `../PoPunkouterSoftware/docs/unite/postures.json` (read as data by `configs/postures.py`, never imported): gantry =
  pelvis welded 0.18 m (the real stand: feet ~7 in off the floor) above the standing keyframe; supine = the keyframe turned onto its back, dropped and settled
  for 1.5 s. The skill command is clamped to the card's `command_ranges` and the cycle clock advances at `vx` Hz and
  takes a new command only at a cycle boundary.
- Runner stage `supine`: the gains the brain was trained with (owner 2026-12-03), zero base command, the skill command only, SafetyGuard's tilt measured
  from the lying up axis (the pelvis x axis), the skill's speed limit as a slew cap and its `max_torque_frac` as a
  torque cap (both only tighten the guard). `gantry` runs gantry posture brains with the stand stage's gains.

### Lying-flat tests (leg calibration with nothing able to fall)

`RobotControl/tools/supine_tests.py` (UI: Run > Lying flat > Leg sweeps, `/?posture=lying&do=sweeps`). So far the twin was fitted on the
head only; these give the legs' armature, damping, friction and zero offset. One leg joint at a time, a slow small
sine around the angle it lies at; every other joint holds its start at low gain.

| Test (left and right) | Amplitude | Why |
| --- | --- | --- |
| hip_pitch | 8 deg | lifts the straight leg a little off the floor: hip pitch armature and friction |
| hip_roll | 5 deg | slides the leg sideways on the floor: hip roll friction |
| hip_yaw | 6 deg | turns the toes in and out: hip yaw, light load |
| knee | 8 deg | bends the knee a little: knee damping, the heel stays on the floor |
| ankle_pitch | 8 deg | points the foot: ankle pitch (parallel linkage) friction |
| ankle_roll | 5 deg | tilts the foot: ankle roll, smallest load |

Why it is safe: the robot is already on the floor, so nothing can fall. kp x0.5 on every joint; amplitude at most
10 deg inside the soft limits; 0.2 Hz, 3 cycles (peak 0.22 rad/s); slew cap 0.5 rad/s on every joint; torque at most
30 % of each motor's limit; 2 s still and 2 s ramps at both ends; it will not start unless the IMU says the robot lies
within 15 deg of flat on its back; SafetyGuard damps if the robot rolls or sits up 25 deg from lying, and the test
aborts if the swept joint tracks 8 deg worse than its settled hold for 0.5 s (blocked or moving the wrong way). The
real run needs the typed word `supine`, a complete pre-flight and the robot connected; the red STOP damps it.

Steps:

1. On the twin first (no robot): `python -m robotcontrol.tools.supine_tests run --target sim` (all 12 pass in a few
   seconds).
2. Lay the R1 flat on its back on a mat, legs straight, area clear, remote in hand (L2 + B is the hardware stop).
3. Pre-flight complete, then on the Jetson: `./run.sh robotcontrol.tools.supine_tests run --target real` (or Start
   on R1 under Leg sweeps); copy `logs/supine/*.npz` + `.json` back to the laptop.
4. Fit: `python -m robotcontrol.tools.calibrate_sim fit-supine logs/supine/<log>.npz --write` (writes the joint's
   entry and a `supine_fits` record into `sim_calibration.yaml`).
5. Check: `python -m robotcontrol.tools.supine_tests diff logs/supine/<log>.npz [--brain <supine brain dir>]` replays
   the log on the supine twin; with `--brain` the result is that brain's `sim_real_diff` evidence.

### Bring-up from the app

The Run page with "A brain" chosen (`/?do=brain`) runs the same steps in three columns. 1 Ready: Connect, the robot's code version (Update robot
code when it is behind), the pre-flight list and STOP. 2 Run: pick a brain (the switch "The R1 is: On the stand /
Lying flat" filters them), see its gate checks, Rehearse on virtual robot (`unite_runner --target sim`), Send to R1
(`robot_gate push`, with a ticket), Start on R1 (typed stage name, complete pre-flight, gate verdict; the Jetson
checks the ticket again). 3 Compare & record: Fetch this run's log (this brain's newest powered run of that stage),
then Pass / Fail / Compare only: `python -m robotcontrol.tools.bringup_report <brain_dir> <stage> --real <log> --pass|--fail` rehearses the
same stage, command and duration on the twin, records the `sim_real_diff` and the outcome (a safety trip in the log is
always a fail) and writes `logs/bringup/<sha16>_<stage>_<time>.json` + `.md` with the R51 command that turns the
calibration into PoPunkouterSoftware's `creatures/unitree_r1_a5/measured.json`:

```
uv run PoPunkouterSoftware/docs/unite/tools/build_creatures.py --measured-from PoRobotTrain/RobotControl/configs/sim_calibration.yaml --robot-log <real log> unitree_r1_a5
```
