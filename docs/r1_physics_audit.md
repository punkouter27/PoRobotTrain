# Unitree R1 Physics, Joint-Gain & Deployment Audit

- **Source (`unitree_rl_mjlab`):** `C:\Users\punko\Downloads\repos\unitree_rl_mjlab`
- **Joint Map:** `C:\Users\punko\Downloads\_CODEMATT\PoRobotTrain\RobotControl\configs\r1_joint_map.yaml`
- **Twin MJCF:** `C:\Users\punko\Downloads\_CODEMATT\PoRobotTrain\mjcf\r1_twin.xml`
- **UNITE Contract:** v4 (`interface bc754c0dd849d42e`, `physics 04910ad7bdb703e5`, `morphology e3390c0543a0f42b`)
- **Unexplained Mismatches:** **0**
- **UNITE v5 Contract Needed:** **NO (keep v4 intact)**

## Summary

| Metric | `unitree_rl_mjlab` | Local R1 Twin | Delta / Note |
|---|---:|---:|---|
| Joints audited | 24 body (+0 head) | 26 (24 body + 2 head) | Head slots 29/30 from Unitree `R1.urdf` |
| Total robot mass (kg) | 28.9319 | 29.0000 | +0.23% (EXPLAINED_29KG_SCALE) |
| Pelvis standing z (m) | 0.74 (home 0.76) | 0.7332 | Foot capsules seated on z=0 floor |
| Default joint `armature` | `0.01` (`r1_constants.py`) / `None` (`r1.xml`) | `0.01` | `sim_calibration.yaml` estimates differ (R51) |
| Foot collision geoms | 10 | 14 | Upstream `main` vs `707b3cd1` capsule model |
| Policy `step_dt` / gait period | 0.02 s / 0.6 s | 0.02 s / 0.8 s | Matches 50 Hz rate |

## Joint-by-Joint Comparison (26 Joints)

| Idx | Joint | Slot | Limits (rad) | kp (mjlab/jm) | kd (mjlab/jm) | Effort (mjlab/jm) | Scale (mjlab/jm) | Armature (mjlab/twin/sim_cal) | sim_cal Δ |
|---:|---|---:|---|---|---|---|---|---|---:|
| 0 | `left_hip_pitch_joint` | 0 | `[-2.93215, 2.54818]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 1 | `left_hip_roll_joint` | 1 | `[-1.04720, 1.74533]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 2 | `left_hip_yaw_joint` | 2 | `[-2.74020, 2.74020]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 3 | `left_knee_joint` | 3 | `[-0.17453, 2.42601]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 4 | `left_ankle_pitch_joint` | 4 | `[-0.87266, 0.57596]` | 40/40 | 2/2 | 50/50 | 0.3125/0.3125 | 0.01/0.01/0.035 | +250.00% |
| 5 | `left_ankle_roll_joint` | 5 | `[-0.26180, 0.26180]` | 40/40 | 2/2 | 50/50 | 0.3125/0.3125 | 0.01/0.01/0.035 | +250.00% |
| 6 | `right_hip_pitch_joint` | 6 | `[-2.93215, 2.54818]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 7 | `right_hip_roll_joint` | 7 | `[-1.74533, 1.04720]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 8 | `right_hip_yaw_joint` | 8 | `[-2.74020, 2.74020]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 9 | `right_knee_joint` | 9 | `[-0.17453, 2.42601]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.035 | +250.00% |
| 10 | `right_ankle_pitch_joint` | 10 | `[-0.87266, 0.57596]` | 40/40 | 2/2 | 50/50 | 0.3125/0.3125 | 0.01/0.01/0.035 | +250.00% |
| 11 | `right_ankle_roll_joint` | 11 | `[-0.26180, 0.26180]` | 40/40 | 2/2 | 50/50 | 0.3125/0.3125 | 0.01/0.01/0.035 | +250.00% |
| 12 | `waist_roll_joint` | 12 | `[-0.52360, 0.52360]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.03 | +200.00% |
| 13 | `waist_yaw_joint` | 13 | `[-2.61800, 2.61800]` | 100/100 | 2/2 | 60/60 | 0.15/0.15 | 0.01/0.01/0.03 | +200.00% |
| 14 | `left_shoulder_pitch_joint` | 15 | `[-3.14160, 2.09440]` | 40/40 | 2/2 | 60/60 | 0.375/0.375 | 0.01/0.01/0.018 | +80.00% |
| 15 | `left_shoulder_roll_joint` | 16 | `[-0.22689, 2.47840]` | 40/40 | 2/2 | 60/60 | 0.375/0.375 | 0.01/0.01/0.018 | +80.00% |
| 16 | `left_shoulder_yaw_joint` | 17 | `[-1.91990, 1.91990]` | 20/20 | 1/1 | 33/33 | 0.4125/0.4125 | 0.01/0.01/0.018 | +80.00% |
| 17 | `left_elbow_joint` | 18 | `[-0.97564, 2.18520]` | 20/20 | 1/1 | 33/33 | 0.4125/0.4125 | 0.01/0.01/0.018 | +80.00% |
| 18 | `left_wrist_roll_joint` | 19 | `[-1.91990, 1.91990]` | 20/20 | 1/1 | 33/33 | 0.4125/0.4125 | 0.01/0.01/0.008 | -20.00% |
| 19 | `right_shoulder_pitch_joint` | 22 | `[-3.14160, 2.09440]` | 40/40 | 2/2 | 60/60 | 0.375/0.375 | 0.01/0.01/0.018 | +80.00% |
| 20 | `right_shoulder_roll_joint` | 23 | `[-2.47849, 0.22680]` | 40/40 | 2/2 | 60/60 | 0.375/0.375 | 0.01/0.01/0.018 | +80.00% |
| 21 | `right_shoulder_yaw_joint` | 24 | `[-1.91990, 1.91990]` | 20/20 | 1/1 | 33/33 | 0.4125/0.4125 | 0.01/0.01/0.018 | +80.00% |
| 22 | `right_elbow_joint` | 25 | `[-0.97564, 2.18520]` | 20/20 | 1/1 | 33/33 | 0.4125/0.4125 | 0.01/0.01/0.018 | +80.00% |
| 23 | `right_wrist_roll_joint` | 26 | `[-1.91990, 1.91990]` | 20/20 | 1/1 | 33/33 | 0.4125/0.4125 | 0.01/0.01/0.008 | -20.00% |
| 24 | `head_pitch_joint` | 29 | `[-0.62832, 0.62832]` | -/50 | -/2 | -/33 | -/0.3 | -/0.01/0.004 | -60.00% |
| 25 | `head_yaw_joint` | 30 | `[-2.00710, 2.00710]` | -/10 | -/0.1 | -/0.86 | -/0.25 | -/0.01/0.0008 | -92.00% |

## Body Mass & Inertia Comparison (`r1.xml` vs `r1_twin.xml`)

| Body | `r1.xml` mass (kg) | `r1_twin.xml` mass (kg) | Mass Δ | Max `diaginertia` Δ | Status |
|---|---:|---:|---:|---:|---|
| `head_pitch_link` | - | 0.484689 | - | - | `EXPLAINED_HEAD_URDF` |
| `head_yaw_link` | - | 0.687073 | - | - | `EXPLAINED_HEAD_URDF` |
| `left_ankle_pitch_link` | 0.071231 | 0.068514 | -3.81% | -3.81% | `OK` |
| `left_ankle_roll_link` | 0.481688 | 0.463313 | -3.81% | -3.81% | `OK` |
| `left_elbow_link` | 0.759419 | 0.730449 | -3.81% | -3.81% | `OK` |
| `left_hip_pitch_link` | 0.935482 | 0.899796 | -3.81% | -3.81% | `OK` |
| `left_hip_roll_link` | 0.207609 | 0.199689 | -3.81% | -3.81% | `OK` |
| `left_hip_yaw_link` | 1.739670 | 1.673306 | -3.81% | -3.81% | `OK` |
| `left_knee_link` | 2.374770 | 2.284178 | -3.81% | -3.81% | `OK` |
| `left_shoulder_pitch_link` | 0.837950 | 0.805984 | -3.81% | -3.81% | `OK` |
| `left_shoulder_roll_link` | 0.740212 | 0.711975 | -3.81% | -3.81% | `OK` |
| `left_shoulder_yaw_link` | 0.738441 | 0.710271 | -3.81% | -3.81% | `OK` |
| `left_wrist_roll_link` | 0.324767 | 0.312378 | -3.81% | -3.81% | `OK` |
| `pelvis` | 2.250010 | 2.164177 | -3.81% | -3.81% | `OK` |
| `right_ankle_pitch_link` | 0.071231 | 0.068514 | -3.81% | -3.81% | `OK` |
| `right_ankle_roll_link` | 0.481688 | 0.463313 | -3.81% | -3.81% | `OK` |
| `right_elbow_link` | 0.759419 | 0.730449 | -3.81% | -3.81% | `OK` |
| `right_hip_pitch_link` | 0.935482 | 0.899796 | -3.81% | -3.81% | `OK` |
| `right_hip_roll_link` | 0.207609 | 0.199689 | -3.81% | -3.81% | `OK` |
| `right_hip_yaw_link` | 1.739670 | 1.673306 | -3.81% | -3.81% | `OK` |
| `right_knee_link` | 2.374770 | 2.284178 | -3.81% | -3.81% | `OK` |
| `right_shoulder_pitch_link` | 0.837950 | 0.805984 | -3.81% | -3.81% | `OK` |
| `right_shoulder_roll_link` | 0.740212 | 0.711975 | -3.81% | -3.81% | `OK` |
| `right_shoulder_yaw_link` | 0.738441 | 0.710271 | -3.81% | -3.81% | `OK` |
| `right_wrist_roll_link` | 0.324767 | 0.312378 | -3.81% | -3.81% | `OK` |
| `torso_link` | 7.338700 | 7.058746 | -3.81% | -3.81% | `OK` |
| `waist_roll_link` | 0.920736 | 0.885612 | -3.81% | -3.81% | `OK` |

## Upstream Velocity Reward Terms (`unitree_rl_mjlab`)

| Term | Weight |
|---|---:|
| `action_rate_l2` | `-0.05` |
| `angular_momentum` | `-0.025` |
| `body_ang_vel` | `-0.05` |
| `body_orientation_l2` | `-1.0` |
| `foot_clearance` | `-1.0` |
| `foot_gait` | `0.5` |
| `foot_slip` | `-0.25` |
| `is_terminated` | `-200.0` |
| `joint_acc_l2` | `-2.5e-07` |
| `joint_pos_limits` | `-10.0` |
| `pose` | `1.0` |
| `soft_landing` | `-0.001` |
| `stand_still` | `-1.0` |
| `track_angular_velocity` | `1.0` |
| `track_linear_velocity` | `1.0` |

## Flagged Items (>5% or Structural Differences)

| Category | Target | Field | `mjlab` | Local | Δ | Status | Reason |
|---|---|---|---|---|---:|---|---|
| `armature` | `left_hip_pitch_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_hip_pitch_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_hip_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_hip_roll_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_hip_yaw_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_hip_yaw_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_knee_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_knee_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_ankle_pitch_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_ankle_pitch_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_ankle_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_ankle_roll_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_hip_pitch_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_hip_pitch_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_hip_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_hip_roll_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_hip_yaw_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_hip_yaw_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_knee_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_knee_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_ankle_pitch_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_ankle_pitch_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_ankle_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_ankle_roll_joint` | `sim_calibration.armature` | `0.01` | `0.035` | +250.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'leg' estimate (0.035 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `waist_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `waist_roll_joint` | `sim_calibration.armature` | `0.01` | `0.03` | +200.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'waist' estimate (0.03 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `waist_yaw_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `waist_yaw_joint` | `sim_calibration.armature` | `0.01` | `0.03` | +200.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'waist' estimate (0.03 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_shoulder_pitch_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_shoulder_pitch_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_shoulder_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_shoulder_roll_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_shoulder_yaw_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_shoulder_yaw_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_elbow_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_elbow_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `left_wrist_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `left_wrist_roll_joint` | `sim_calibration.armature` | `0.01` | `0.008` | -20.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'wrist' estimate (0.008 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_shoulder_pitch_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_shoulder_pitch_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_shoulder_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_shoulder_roll_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_shoulder_yaw_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_shoulder_yaw_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_elbow_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_elbow_joint` | `sim_calibration.armature` | `0.01` | `0.018` | +80.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'arm' estimate (0.018 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `right_wrist_roll_joint` | `upstream_xml_default_armature` | `None` | `0.01` | - | `EXPLAINED_UPSTREAM_DEFAULT_DROPPED` | upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01 |
| `armature` | `right_wrist_roll_joint` | `sim_calibration.armature` | `0.01` | `0.008` | -20.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'wrist' estimate (0.008 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `armature` | `head_pitch_joint` | `sim_calibration.armature` | `0.01` | `0.004` | -60.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'head_pitch' estimate (0.004 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `head` | `head_pitch_joint` | `mjlab_presence` | `absent` | `slot 29` | - | `EXPLAINED_HEAD_URDF` | unitree_rl_mjlab treats head links as fixed to torso; A5 EDU twin articulates slots 29/30 from Unitree R1.urdf |
| `armature` | `head_yaw_joint` | `sim_calibration.armature` | `0.01` | `0.0008` | -92.00% | `EXPLAINED_SIM_CAL_ESTIMATE` | sim_calibration.yaml group 'head_yaw' estimate (0.0008 vs 0.01); unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51 |
| `head` | `head_yaw_joint` | `mjlab_presence` | `absent` | `slot 30` | - | `EXPLAINED_HEAD_URDF` | unitree_rl_mjlab treats head links as fixed to torso; A5 EDU twin articulates slots 29/30 from Unitree R1.urdf |
| `mass` | `head_pitch_link` | `body` | `absent (merged into torso)` | `0.484689` | - | `EXPLAINED_HEAD_URDF` | URDF articulated head body added in r1_twin.xml (total 1.1718 kg after 29 kg scale) |
| `mass` | `head_yaw_link` | `body` | `absent (merged into torso)` | `0.687073` | - | `EXPLAINED_HEAD_URDF` | URDF articulated head body added in r1_twin.xml (total 1.1718 kg after 29 kg scale) |
| `collision` | `feet` | `foot_geom_count` | `10` | `14` | +40.00% | `EXPLAINED_UPSTREAM_COLLISION_GEOM` | upstream main (1ea62ce9) uses 4 spheres + 1 box per foot (10 geoms) + mesh colliders; PoRobotTrain twin builds from commit 707b3cd1 (7 capsules per foot = 14 geoms, primitive colliders) |
| `fsm` | `FixStand` | `kp/kd` | `knee kp=150 kd=4, waist kp=200 kd=5, arm kd=10` | `velocity policy kp/kd (knee 100/2, waist 100/2, arm 40/2 or 20/1)` | - | `EXPLAINED_FSM_STARTUP_HOLD` | deploy/robots/r1/config/config.yaml FixStand is the pre-RL startup stand transition FSM, not the RL velocity policy gains (deploy.yaml matches r1_joint_map.yaml 100%) |

## R51 Physical-Robot Promotion Playbook (v4 -> Measured / v5)

Do **not** promote unmeasured `sim_calibration.yaml` group estimates into `creature.xml`. Once physical R1
supine and stand logs are captured:

1. **Step A (on physical R1):**
   ```powershell
   python -m robotcontrol.tools.supine_tests run --target real
   python -m robotcontrol.tools.calibrate_sim fit-supine logs/supine/<log>.npz --write
   ```
2. **Step B (generate `measured.json` in `PoPunkouterSoftware`):**
   ```powershell
   uv run --project unite/tools python unite/tools/build_creatures.py --measured-from ../PoRobotTrain/RobotControl/configs/sim_calibration.yaml --robot-log <real_log> unitree_r1_a5
   ```
3. **Step C (rebuild & verify creature):**
   ```powershell
   uv run --project unite/tools python unite/tools/build_creatures.py unitree_r1_a5
   uv run --project unite/tools python unite/tools/check_creatures.py unitree_r1_a5
   uv run --project unite/tools python unite/tools/role_obs.py --verify unitree_r1_a5
   ```
4. **Step D (hash impact):**
   - Joints-only `measured.json` (`mass.total_kg: null`) updates `physics_sha256` only (`interface_sha256` stays unchanged); retrain all R1 brains.
   - Changing weighed `mass.total_kg` updates `physics_sha256`, `morphology_sha256`, **and** `interface_sha256` (`roles.morphology_desc[0]`), requiring a UNITE v5 major bump, retrain, and Step 6 re-deploy to `PoRobotTrain`, `PoBoxUnreal`, `PoHillKingUnreal`, and `PoOlympicUnreal`.

### Hardware Profile & URDF Drift Note (R1 EDU 40 TOPS)

- **Target hardware:** Unitree R1 EDU Standard (40 TOPS compute module, 26 DOF), published weight **~29 kg with battery**, matching `MASS_TARGET_KG = 29.0` in `scripts/build_mjcf.py` and pinned UNITE v4 (`unitree_r1_a5`).
- **URDF drift audit (`external/unitree_ros_r1/R1.urdf`):** 26/26 joint limits, axes, and parent-frame origins match `mjcf/r1_twin.xml`, and `deploy.yaml` passes. With `--allow-uniform-mass-scale --body-alias pelvis_link=pelvis`, 26/27 bodies pass ratio consistency within 2.0% under the uniform scale `0.961852` (`-3.81%`), and total mass (`29.1379` vs `29.0 kg`, `0.47%`) is within 2.0%.
- **`torso_link` note (deferred to v5):** `r1.xml`'s `torso_link` (`7.3387 kg`, scaled `7.0587 kg`) already baked in fixed head mass (`+16.04%` vs `R1.urdf`'s `waist_yaw_link` `6.3242 kg`, scaled `6.0829 kg`). Leave `waist_yaw_link -> torso_link` un-aliased on UNITE v4 so pinned hashes stay intact.
- **When to bump v5:** Do **not** cut a v5 just for `torso_link`. Bundle pulling `waist_yaw_link` mass/inertia directly from `R1.urdf` (and re-enabling `--body-alias waist_yaw_link=torso_link`) into the single combined UNITE v5 bump after physically weighing the R1 and capturing R51 supine/stand `measured.json` logs.
