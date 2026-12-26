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

    # Articulated joint offsets placed on child <body> pos (with joint pos="0 0 0" or omitted) match URDF origin.
    body_offset_urdf = """<robot name="unitree_r1_body_offset">
  <link name="pelvis"><inertial><mass value="6.0"/></inertial></link>
  <link name="left_hip_pitch_link"><inertial><mass value="1.0"/></inertial></link>
  <link name="head_pitch_link"><inertial><mass value="0.5"/></inertial></link>
  <joint name="left_hip_pitch_joint" type="revolute">
    <origin xyz="0.0325 0.07047 -0.09024"/>
    <axis xyz="0 1 0"/><limit lower="-2.93" upper="2.54"/>
  </joint>
  <joint name="head_pitch_joint" type="revolute">
    <origin xyz="-0.006 0.03155 0.255"/>
    <axis xyz="0 1 0"/><limit lower="-0.62" upper="0.62"/>
  </joint>
</robot>
"""
    body_offset_mjcf = """<mujoco model="unitree_r1_body_offset">
  <worldbody>
    <body name="pelvis" pos="0 0 0.7332">
      <inertial mass="6.0"/>
      <body name="left_hip_pitch_link" pos="0.0325 0.07047 -0.09024">
        <inertial mass="1.0"/>
        <joint name="left_hip_pitch_joint" pos="0 0 0" axis="0 1 0" range="-2.93 2.54"/>
      </body>
      <body name="head_pitch_link" pos="-0.006 0.03155 0.255">
        <inertial mass="0.5"/>
        <joint name="head_pitch_joint" axis="0 1 0" range="-0.62 0.62"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""
    u_bo, m_bo, d_bo = _write_case(tmp_path, "body_offset", urdf=body_offset_urdf, mjcf=body_offset_mjcf)
    res_bo = audit_drift(u_bo, m_bo, d_bo)
    assert res_bo["passed"], res_bo
    assert res_bo["extrinsic_drifts"] == []

    # Fixed URDF child links fold into their nearest ancestor body, and uniform mass scaling passes only when opted in.
    scaled_urdf = """<robot name="unitree_r1_scaled">
  <link name="pelvis_link"><inertial><mass value="9.9"/></inertial></link>
  <link name="imu_in_pelvis_link"><inertial><mass value="0.1"/></inertial></link>
  <link name="left_hip_pitch_link"><inertial><mass value="5.0"/></inertial></link>
  <link name="right_hip_pitch_link"><inertial><mass value="4.9"/></inertial></link>
  <link name="ankle_constraint_link"><inertial><mass value="0.1"/></inertial></link>
  <link name="waist_yaw_link"><inertial><mass value="9.1"/></inertial></link>
  <joint name="imu_in_pelvis_joint" type="fixed">
    <parent link="pelvis_link"/><child link="imu_in_pelvis_link"/>
  </joint>
  <joint name="left_hip_pitch_joint" type="revolute">
    <axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5"/>
  </joint>
  <joint name="ankle_constraint_joint" type="fixed">
    <parent link="right_hip_pitch_link"/><child link="ankle_constraint_link"/>
  </joint>
</robot>
"""
    scaled_mjcf = """<mujoco model="unitree_r1_scaled">
  <worldbody>
    <body name="pelvis" pos="0 0 0.7332">
      <inertial mass="9.6"/>
      <body name="left_hip_pitch_link">
        <inertial mass="4.8"/>
        <joint name="left_hip_pitch_joint" axis="0 1 0" range="-1.5 1.5"/>
      </body>
      <body name="right_hip_pitch_link">
        <inertial mass="4.8"/>
      </body>
      <body name="torso_link">
        <inertial mass="9.8"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""
    u_sc, m_sc, d_sc = _write_case(tmp_path, "scaled_mass", urdf=scaled_urdf, mjcf=scaled_mjcf)
    assert not audit_drift(u_sc, m_sc, d_sc)["passed"]
    res_sc = audit_drift(u_sc, m_sc, d_sc, allow_uniform_mass_scale=True, body_aliases={"pelvis_link": "pelvis"})
    assert res_sc["passed"], res_sc
    assert res_sc["matched_bodies_count"] == 3
    assert res_sc["uniform_mass_scale"] == 0.96
    assert any("Uniform body mass scale factor" in w for w in res_sc["warnings"])
    assert (
        drift_main(
            [
                "--urdf",
                str(u_sc),
                "--mjcf",
                str(m_sc),
                "--deploy-yaml",
                str(d_sc),
                "--allow-uniform-mass-scale",
                "--body-alias",
                "pelvis_link=pelvis",
            ]
        )
        == 0
    )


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

    # 9. Child body offset drift on articulated joint caught via body_pos + joint_pos
    bo_urdf = """<robot name="unitree_r1_body_offset">
  <link name="pelvis"><inertial><mass value="6.0"/></inertial></link>
  <link name="left_hip_pitch_link"><inertial><mass value="1.0"/></inertial></link>
  <joint name="left_hip_pitch_joint" type="revolute">
    <origin xyz="0.0325 0.07047 -0.09024"/>
    <axis xyz="0 1 0"/><limit lower="-2.93" upper="2.54"/>
  </joint>
</robot>
"""
    bo_mjcf_bad = """<mujoco model="unitree_r1_body_offset">
  <worldbody>
    <body name="pelvis" pos="0 0 0.7332">
      <inertial mass="6.0"/>
      <body name="left_hip_pitch_link" pos="0.08 0.07047 -0.09024">
        <inertial mass="1.0"/>
        <joint name="left_hip_pitch_joint" pos="0 0 0" axis="0 1 0" range="-2.93 2.54"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""
    u, m, d = _write_case(tmp_path, "body_offset_drift", urdf=bo_urdf, mjcf=bo_mjcf_bad)
    res = audit_drift(u, m, d)
    assert not res["passed"] and any("left_hip_pitch_joint" in e and "xr_teleoperate#341" in e for e in res["errors"])

    # 10. allow_uniform_mass_scale still rejects single-body ratio drift and total mass drift
    scale_bad_urdf = """<robot name="unitree_r1_scale_bad">
  <link name="pelvis"><inertial><mass value="10.0"/></inertial></link>
  <link name="torso"><inertial><mass value="10.0"/></inertial></link>
  <link name="head"><inertial><mass value="10.0"/></inertial></link>
  <joint name="waist_yaw_joint" type="revolute">
    <axis xyz="0 0 1"/><limit lower="-1.5" upper="1.5"/>
  </joint>
</robot>
"""
    scale_ratio_bad_mjcf = """<mujoco model="unitree_r1_scale_bad">
  <worldbody>
    <body name="pelvis"><inertial mass="9.6"/>
      <body name="torso"><inertial mass="9.6"/>
        <joint name="waist_yaw_joint" axis="0 0 1" range="-1.5 1.5"/>
      </body>
      <body name="head"><inertial mass="10.8"/></body>
    </body>
  </worldbody>
</mujoco>
"""
    u, m, d = _write_case(tmp_path, "scale_ratio_bad", urdf=scale_bad_urdf, mjcf=scale_ratio_bad_mjcf)
    res = audit_drift(u, m, d, allow_uniform_mass_scale=True)
    assert not res["passed"] and any("head" in e and "unitree_mujoco#134" in e for e in res["errors"])

    scale_total_bad_mjcf = """<mujoco model="unitree_r1_scale_bad">
  <worldbody>
    <body name="pelvis"><inertial mass="10.5"/>
      <body name="torso"><inertial mass="10.5"/>
        <joint name="waist_yaw_joint" axis="0 0 1" range="-1.5 1.5"/>
      </body>
      <body name="head"><inertial mass="10.5"/></body>
    </body>
  </worldbody>
</mujoco>
"""
    u, m, d = _write_case(tmp_path, "scale_total_bad", urdf=scale_bad_urdf, mjcf=scale_total_bad_mjcf)
    res = audit_drift(u, m, d, allow_uniform_mass_scale=True)
    assert not res["passed"] and any("Total robot mass drift" in e for e in res["errors"])

    # 11. Aliasing waist_yaw_link -> torso_link catches torso mass drift
    alias_bad_urdf = """<robot name="unitree_r1_alias_bad">
  <link name="pelvis"><inertial><mass value="10.0"/></inertial></link>
  <link name="waist_yaw_link"><inertial><mass value="6.3"/></inertial></link>
  <joint name="waist_yaw_joint" type="revolute">
    <axis xyz="0 0 1"/><limit lower="-1.5" upper="1.5"/>
  </joint>
</robot>
"""
    alias_bad_mjcf = """<mujoco model="unitree_r1_alias_bad">
  <worldbody>
    <body name="pelvis"><inertial mass="10.0"/>
      <body name="torso_link"><inertial mass="7.3"/>
        <joint name="waist_yaw_joint" axis="0 0 1" range="-1.5 1.5"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""
    u, m, d = _write_case(tmp_path, "alias_bad", urdf=alias_bad_urdf, mjcf=alias_bad_mjcf)
    res = audit_drift(u, m, d, body_aliases={"waist_yaw_link": "torso_link"})
    assert not res["passed"] and any("torso_link" in e and "unitree_mujoco#134" in e for e in res["errors"])

    # 12. Missing file exits non-zero
    assert drift_main(["--urdf", str(tmp_path / "missing.urdf"), "--mjcf", str(m)]) == 1
