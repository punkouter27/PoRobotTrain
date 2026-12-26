"""Unit tests for scripts/audit_urdf_mjcf_drift.py (grouped into 2 tests to stay well under CI caps)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCRIPT_PATH = ROOT / "scripts" / "audit_urdf_mjcf_drift.py"

_spec = importlib.util.spec_from_file_location("audit_urdf_mjcf_drift", SCRIPT_PATH)
assert _spec is not None and _spec.loader is not None
_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mod)

audit_drift = _mod.audit_drift
drift_main = _mod.main

BASE_URDF = """<robot name="unitree_r1_synthetic">
  <link name="pelvis"><inertial><mass value="6.0"/></inertial></link>
  <link name="torso"><inertial><mass value="8.0"/></inertial></link>
  <joint name="waist_yaw_joint" type="revolute">
    <axis xyz="0 0 1"/><limit lower="-1.57" upper="1.57"/>
  </joint>
  <joint name="left_wrist_pitch_joint" type="revolute">
    <axis xyz="0 1 0"/><limit lower="-1.20" upper="1.20"/>
  </joint>
  <joint name="left_ankle_pitch_joint" type="revolute">
    <axis xyz="0 1 0"/><limit lower="-0.87" upper="0.52"/>
  </joint>
  <joint name="mid360_joint" type="fixed">
    <origin xyz="0.0002835 0.00003 0.40618" rpy="0 0 0"/>
  </joint>
</robot>
"""

BASE_MJCF = """<mujoco model="unitree_r1_synthetic">
  <worldbody>
    <body name="pelvis" pos="0 0 0.8">
      <inertial mass="6.0"/>
      <body name="torso" pos="0 0 0.1">
        <inertial mass="8.0"/>
        <joint name="waist_yaw_joint" axis="0 0 1" range="-1.57 1.57"/>
        <joint name="left_wrist_pitch_joint" axis="0 1 0" range="-1.20 1.20"/>
        <joint name="left_ankle_pitch_joint" axis="0 1 0" range="-0.87 0.52"/>
        <site name="mid360_joint" pos="0.0002835 0.00003 0.40618"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""

INLINE_DEPLOY = """joint_names: [waist_yaw_joint, left_wrist_pitch_joint, left_ankle_pitch_joint]
action_scale: [0.35, 0.25, 0.25]
default_joint_pos: [0.0, 0.0, -0.20]
"""

BLOCK_DEPLOY = """policy_name: r1_synthetic
joint_names:
- waist_yaw_joint
- left_wrist_pitch_joint
- left_ankle_pitch_joint
action_scale:
- 0.35
- 0.25
- 0.25
default_joint_pos:
- 0.0
- 0.0
- -0.20
"""


def _write_case(tmp_path: Path, name: str, urdf: str = BASE_URDF, mjcf: str = BASE_MJCF, dep: str = BLOCK_DEPLOY):
    case = tmp_path / name
    case.mkdir()
    u, m, d = case / "robot.urdf", case / "robot.xml", case / "deploy.yaml"
    u.write_text(urdf, encoding="utf-8")
    m.write_text(mjcf, encoding="utf-8")
    d.write_text(dep, encoding="utf-8")
    return u, m, d


def test_audit_drift_pass_and_block_yaml(tmp_path: Path) -> None:
    u_in, m_in, d_in = _write_case(tmp_path, "inline", dep=INLINE_DEPLOY)
    res_in = audit_drift(u_in, m_in, d_in)
    assert res_in["passed"], res_in
    assert res_in["matched_joints_count"] == 3
    assert drift_main(["--urdf", str(u_in), "--mjcf", str(m_in), "--deploy-yaml", str(d_in)]) == 0

    u_bl, m_bl, d_bl = _write_case(tmp_path, "block", dep=BLOCK_DEPLOY)
    res_bl = audit_drift(u_bl, m_bl, d_bl)
    assert res_bl["passed"], res_bl

    real_deploy = ROOT / "RobotControl" / "models" / "r1_level0_upperbody" / "deploy.yaml"
    parsed = _mod._parse_simple_deploy_yaml(real_deploy)
    assert isinstance(parsed.get("joint_names"), list) and len(parsed["joint_names"]) == 7
    assert isinstance(parsed.get("action_scale"), list) and len(parsed["action_scale"]) == 7
    assert isinstance(parsed.get("default_joint_pos"), list) and len(parsed["default_joint_pos"]) == 7


def test_audit_drift_rejects_all_failure_modes(tmp_path: Path) -> None:
    # 1. Joint limit drift (unitree_mujoco#136)
    u, m, d = _write_case(
        tmp_path,
        "limit",
        mjcf=BASE_MJCF.replace(
            'name="left_wrist_pitch_joint" axis="0 1 0" range="-1.20 1.20"',
            'name="left_wrist_pitch_joint" axis="0 1 0" range="-0.80 0.80"',
        ),
    )
    res = audit_drift(u, m, d)
    assert not res["passed"] and any("unitree_mujoco#136" in e for e in res["errors"])

    # 2. Joint axis sign flip
    u, m, d = _write_case(
        tmp_path,
        "axis",
        mjcf=BASE_MJCF.replace(
            'name="left_wrist_pitch_joint" axis="0 1 0"', 'name="left_wrist_pitch_joint" axis="0 -1 0"'
        ),
    )
    res = audit_drift(u, m, d)
    assert not res["passed"] and any("axis mismatch" in e for e in res["errors"])

    # 3. Sensor/mount origin drift (xr_teleoperate#341)
    u, m, d = _write_case(
        tmp_path,
        "origin",
        mjcf=BASE_MJCF.replace('pos="0.0002835 0.00003 0.40618"', 'pos="0.05 0.00 0.45"'),
    )
    res = audit_drift(u, m, d)
    assert not res["passed"] and any("mid360_joint" in e and "xr_teleoperate#341" in e for e in res["errors"])

    # 4. Body mass drift (unitree_mujoco#134)
    u, m, d = _write_case(tmp_path, "mass", mjcf=BASE_MJCF.replace('mass="8.0"', 'mass="9.2"'))
    res = audit_drift(u, m, d)
    assert not res["passed"] and any("unitree_mujoco#134" in e for e in res["errors"])

    # 5. Block-style deploy.yaml waist action_scale 0.55 > 0.35 (unitree_rl_mjlab#32/#68)
    u, m, d = _write_case(tmp_path, "waist_block", dep=BLOCK_DEPLOY.replace("- 0.35", "- 0.55"))
    res = audit_drift(u, m, d, max_waist_action_scale=0.35)
    assert not res["passed"] and any("unitree_rl_mjlab#32/#68" in e for e in res["errors"])
    assert drift_main(["--urdf", str(u), "--mjcf", str(m), "--deploy-yaml", str(d)]) == 1

    # 6. Scalar waist_action_scale 0.55 > 0.35
    u, m, d = _write_case(tmp_path, "waist_scalar", dep=BLOCK_DEPLOY + "waist_action_scale: 0.55\n")
    res = audit_drift(u, m, d, max_waist_action_scale=0.35)
    assert not res["passed"] and any("waist_action_scale=0.55" in e for e in res["errors"])

    # 7. Block-style ankle default_joint_pos outside URDF limits
    u, m, d = _write_case(tmp_path, "default_oob", dep=BLOCK_DEPLOY.replace("- -0.20", "- -1.10"))
    res = audit_drift(u, m, d)
    assert not res["passed"] and any("outside URDF limits" in e for e in res["errors"])

    # 8. Zero overlapping joints fail-closed
    unrelated = '<mujoco><worldbody><body name="foo"><joint name="bar" range="-1 1"/></body></worldbody></mujoco>'
    u, m, d = _write_case(tmp_path, "unrelated", mjcf=unrelated)
    res = audit_drift(u, m, d)
    assert not res["passed"] and any("Zero matching joint names" in e for e in res["errors"])

    # 9. Missing file exits non-zero
    assert drift_main(["--urdf", str(tmp_path / "missing.urdf"), "--mjcf", str(m)]) == 1
