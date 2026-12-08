# Connecting the laptop to the R1 and running Level 0 on the stand

Written for the person operating the robot. Follow the stages in order and do not skip the read-only stages.
The behaviour is the Level 0 policy: head turns left and right, right arm raises and lowers, legs hang passive.

## How the pieces fit

```
Windows laptop (this project)                 Unitree R1 EDU
 - builds the robot kit (.tar.gz)    RJ45     - Jetson Orin NX dev computer  192.168.123.164  <- our code runs here
 - copies it with scp, logs in with ssh  ---> - motion controller             192.168.123.161  (not user-accessible)
   192.168.123.222/24                          Jetson <-> controller: DDS topics rt/lowstate, rt/lowcmd
```

The policy runs **on the robot's Jetson**, not on the laptop: Unitree's SDK and DDS stack target Ubuntu, and a
wired link inside the robot avoids Wi-Fi dropouts in the 50 Hz control loop. The laptop only builds, copies,
and logs in. The kit installs everything offline, so the robot does not need internet.

## Before you start

* Robot hanging on its stand, feet clear of the floor, nothing within reach of the right arm or head.
* Remote controller in hand. **Emergency damping: hold L2 + B for 5 s.** Zero torque: L2 + Y.
* Ethernet cable. The laptop has a wired port ("Ethernet", Realtek 2.5GbE).
* After power-on the R1 boots into **zero-torque** (about 1 minute). Leave it there.
  **Do not press L2 + UP or R2 + A**: those start Unitree's stand and walk controllers. Our program takes over the
  arm and head motors from zero-torque.

## Stage 1: wire the laptop to the robot

1. Plug the cable into the RJ45 port on the robot's upper-body interface panel and into the laptop.
2. Power the robot on (short press, then hold the battery button for more than 2 s) and wait about 1 minute.
3. In PowerShell **as Administrator**, from the project folder:
   ```powershell
   powershell -ExecutionPolicy Bypass -File scripts\robot_network_setup.ps1
   powershell -ExecutionPolicy Bypass -File scripts\robot_network_setup.ps1 -Adapter "Ethernet" -Apply
   ```
   This sets the laptop to `192.168.123.222/24` with no gateway (Wi-Fi keeps your internet), pings the Jetson and
   checks SSH. Undo later with `-Restore`.
4. Log in once and change the factory password (`123`):
   ```powershell
   ssh unitree@192.168.123.164
   passwd
   exit
   ```

## Stage 2: build and copy the robot kit

```powershell
.venv\Scripts\python.exe scripts\fetch_robot_vendor.py          # once, needs internet on the laptop
powershell -ExecutionPolicy Bypass -File scripts\push_to_robot.ps1
```

With the R1 connected in the app, **Update robot code** (step 1 of the Run page, and the System page) does the same
and shows whether the robot's code matches this PC's.

`push_to_robot.ps1` builds `dist\r1_robot_kit_<policy>_<time>.tar.gz` (about 82 MB), copies it to the Jetson,
unpacks it into `~/porobot`, and runs `setup_robot.sh`. What lands on the robot:

| Path on robot | What it is |
|---|---|
| `~/porobot/bundle/` | `policy.onnx`, `deploy.yaml`, `r1_joint_map.yaml`, `MANIFEST.json` (SHA-256 checksums) |
| `~/porobot/robotcontrol/` | the same runner, safety guard and tools used in the twin (no training code) |
| `~/porobot/.venv/` | Python environment built offline from `wheels/` |
| `~/porobot/run.sh` | runs any tool with the right environment |

Setup ends with a software-only preflight. It must print `PREFLIGHT PASSED`. If CycloneDDS is not preinstalled on
the Jetson, setup compiles it from the bundled source (needs `cmake` and `gcc`, about 5 minutes).

## Stage 3: read-only preflight on the live robot

On the robot (via `ssh unitree@192.168.123.164`):

```bash
cd ~/porobot
./run.sh robotcontrol.tools.robot_preflight --bundle bundle
```

This **only subscribes** to `rt/lowstate`. It checks the bundle checksums, the robot network interface, the state
message rate and CRC, that all 26 motors report angles inside their limits, the head motors, IMU attitude and motor
temperatures, and prints a table of every joint angle. It must print `PREFLIGHT PASSED`.

Sanity check while it runs: move the right arm gently by hand (robot in zero-torque) and run it again; the right
shoulder and elbow angles should change, with the sign the twin uses (arm forward/up = shoulder pitch decreasing).

## Stage 4: shadow run (policy on live data, nothing sent)

```bash
./run.sh robotcontrol.main_runner --target real --observe --policy bundle/policy.onnx \
    --command-mode sweep --amplitude 0.3 --duration 20
```

The policy reads the real joint angles at 50 Hz and computes the commands it would send; the log shows
`[observe] would send ...` and nothing is published. The run log is written to `~/porobot/logs/`. Watch for a
safety trip or warnings; there should be none.

## Stage 5: first powered run (small motions)

Only after Stages 3 and 4 passed, with the robot on the stand and the remote in hand:

```bash
./run.sh robotcontrol.main_runner --target real --policy bundle/policy.onnx \
    --command-mode sweep --amplitude 0.3 --duration 20
```

What happens (identical to the twin): the program releases any active Unitree motion mode, puts the legs in
passive damping (kp 0, kd 3), holds waist and left arm at the default pose, moves the right arm and head to the
default pose over 3 s, then runs the policy at 50 Hz. With `--amplitude 0.3` the head turns about +-9 degrees
and the arm lifts about 20 degrees. Ctrl-C (or the end of `--duration`) ramps to damping and exits.
The safety guard drops to damping on joint acceleration above 80 rad/s^2, stale commands, limit violations or
torque above the motor limit.

For head-only motion (head turns left and right, arm held at its default pose) use `--command-mode head-sweep`
instead of `sweep`; same policy, the shoulder command is simply held at default.

Then repeat with `--amplitude 0.6` and `1.0`, and try `--command-mode keyboard` (arrow keys: left/right = head yaw,
up/down = arm; `r` reset, `q` quit).

## Stage 6: compare with the twin

Do this in two steps, calibration first. Step 6a was done once on 2026-12-03 (`sim_calibration.yaml`: parity
1.20 deg RMS, 2.40 deg max), from a run where only `head_yaw` moved, so the arm, waist and leg values are still the
twin's guesses. Repeat 6a whenever a new joint has a real log.

**6a. Calibrate with the safest behaviour you have.** `neck_turn` powers *only* `head_yaw` (0.86 Nm), so nothing
else can move even if something is wrong. Robot on its stand, head facing forward:

```powershell
# on the laptop, robot connected; writes <name>.csv AND <name>.json beside it
.venv\Scripts\python.exe -m robotcontrol.behaviours.runner neck_turn --target real --go --duration 6 --amplitude 10
copy \\path\to\log\neck_turn_real_*.csv logs\robot\
copy \\path\to\log\neck_turn_real_*.json logs\robot\

.venv\Scripts\python.exe -m robotcontrol.tools.calibrate_sim noise logs\robot\neck_turn_real_*.csv
.venv\Scripts\python.exe -m robotcontrol.tools.calibrate_sim fit   logs\robot\neck_turn_real_*.csv --write
.venv\Scripts\python.exe -m robotcontrol.tools.calibrate_sim verify logs\robot\neck_turn_real_*.csv
```

`fit --write` is what fills in `last_calibrated_at`, `parity_rms_deg` and the per-joint armature/damping/friction/
zero-offset. `verify` must pass at 5 deg on every joint, `head_yaw` included.

The `.json` sidecar is not optional: it carries the behaviour, amplitude, frequency and sweep duration, and `verify`
replays with those. Without it the replay guesses a different sweep and the moving joint reports a ~6 deg failure
that is really two different motions being compared. If you only have the CSV, pass `--amplitude`/`--freq` and
expect the tool to warn about the override.

**Mass, before you trust the fit.** The twin is 29.000 kg, Unitree's published "about 29 kg with battery" (the same
as UNITE `unitree_r1_a5`); the robot has not been weighed. `fit` absorbs an uncorrected mass error into friction and
zero offset, which then hides it. Weigh the robot first: if it differs, set `MASS_TARGET_KG` in
`scripts/build_mjcf.py` and the creature's `mass_target_kg` in UNITE, rebuild both, then fit.

**6b. Then compare a policy sweep**, which is the number that gates a brain:

```powershell
scp unitree@192.168.123.164:porobot/logs/*.npz logs\robot\
.venv\Scripts\python.exe -m robotcontrol.main_runner --target sim --policy RobotControl\models\r1_level0_upperbody\policy.onnx --command-mode sweep --amplitude 0.3 --duration 20 --no-realtime
.venv\Scripts\python.exe -m robotcontrol.tools.sim_real_diff logs\<sim log>.npz logs\robot\<robot log>.npz
```

Pass: every joint within 5 degrees of the twin at every 20 ms tick.

## Head camera

**Start here (from the laptop, robot powered on):** the camera is wired to PC1, the motion controller at
192.168.123.161, not to the Jetson. A field report (MYBOTSHOP forum, staff on an R1 EDU, 2026-11) says PC1 exports one
RGB feed as H.264 RTSP on port 8551; the stereo pair and depth are not published on current firmware. The laptop is
on the same subnet and has ffmpeg, so no Jetson code is needed:

```powershell
.venv\Scripts\python.exe -m RobotControl.tools.head_camera probe --backend rtsp   # finds the RTSP path, prints the URL
.venv\Scripts\python.exe -m RobotControl.tools.head_camera snap --backend rtsp --out head.jpg
```

The app's Run > One joint view (`/?do=jog`) reads the same feed (`/camera/real`) and falls back to the Jetson server below. Read-only:
nothing here moves a motor. If PC1 does not answer on 8551, run the full `probe` on the Jetson (below).


`RobotControl/tools/head_camera.py` runs on the Jetson and only reads the camera (no motor, no DDS write). What the
code says about the R1's head camera, not yet confirmed on the robot:

* The twin's MJCF has it as `head_rgbd` (58 deg vertical FOV) on `head_yaw_link`: an RGB-D module, like the G1's head
  D435i, which is read on the robot's own computer rather than over DDS.
* The vendored `unitree_sdk2_python` has no R1 camera client (`unitree_sdk2py/r1` holds only the loco client). Go2/B2
  serve JPEGs through the `videohub` RPC (`VideoClient.GetImageSample`, API 1001); whether the R1 firmware runs it is
  unknown.

So the module tries three paths in order and reports which one answered: `realsense` (pyrealsense2 colour stream),
`v4l2` (OpenCV on `/dev/video*`) and `videohub` (the SDK RPC). Neither pyrealsense2 nor OpenCV is in the offline kit
wheels; install one on the Jetson if `probe` finds no path.

```bash
cd ~/porobot
./run.sh robotcontrol.tools.head_camera probe              # which path works, and why the others did not
./run.sh robotcontrol.tools.head_camera snap --out head.jpg
./run.sh robotcontrol.tools.head_camera serve --port 8090  # GET /frame.jpg, /stream.mjpg, /status
```

With `serve` running and the R1 connected, Run > One joint (`/?do=jog`) shows the robot's frame next to the
twin's simulated head camera (the service proxies `http://192.168.123.164:8090/frame.jpg` as `/camera/real`). While
the R1 is off the page says "robot not connected" and makes no connection attempt.

## Updating the policy later

Train or retrain, run the verification gate, `deploy_pack`, then `push_to_robot.ps1` again. The robot keeps its
`.venv`; only the bundle and code are replaced. `MANIFEST.json` checksums are re-verified by the preflight.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| ping fails | robot still booting, cable in the wrong port, wrong `-Adapter`, laptop IP not applied (run as Administrator) |
| `no rt/lowstate message within 5s` | wrong network interface on the Jetson (pass `--iface`), or the robot is not an EDU unit |
| preflight shows a joint far outside its limits | joint map or robot variant mismatch (this kit assumes the A5 arm variant, 26 motors). Stop and report it. |
| `ReleaseMode failed` | a Unitree mode is active and cannot be released: power-cycle and stay in zero-torque |
| setup cannot build CycloneDDS | `sudo apt install cmake build-essential` (needs internet once) |

## What is confirmed on this robot, and what is not

Confirmed by the first powered run on the stand (2026-12-03 and 2026-12-04, `neck_turn`, head_yaw +-10 deg; log
`logs/robot/neck_turn_real_20261204_012319.csv`):

* The Jetson answers at `192.168.123.164` with user `unitree` over SSH; the laptop's "Ethernet" adapter keeps
  `192.168.123.222/24`.
* `rt/lowstate` reaches our code and `rt/lowcmd` moves a motor: `head_yaw` (slot 30) followed the +-10 deg sweep to
  within 0.4 deg.
* All 26 joints of the A5 map report an angle inside their limits while hanging (head_pitch, slot 29, read
  -29.2 deg; its limit is +-36 deg). No joint of the map was missing, so the 26-motor A5 variant fits this unit.

Not confirmed yet:

* `head_pitch` (slot 29) and every arm, waist and leg motor have only been read, never driven by our code. Their
  first powered motion is the first `gantry` stage; watch the direction of each joint against the twin.
* The motion controller address `192.168.123.161` (only needed for the head camera).
* The robot's weight. The twin uses Unitree's 29 kg (owner decision, 2026-11-28).
