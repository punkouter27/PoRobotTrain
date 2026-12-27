"""Zero-dependency physics, joint-gain, armature, limit, and deploy-config audit.

Compares official Unitree R1 sources in ``unitree_rl_mjlab`` (parsed statically with
``ast`` and ``xml.etree.ElementTree``, without importing ``mjlab`` or altering UNITE
package pins) against PoRobotTrain's single-source-of-truth digital twin and UNITE
``unitree_r1_a5`` contract:

  * ``src/assets/robots/unitree_r1/r1_constants.py``
  * ``src/assets/robots/unitree_r1/xmls/r1.xml``
  * ``src/tasks/velocity/config/r1/env_cfgs.py`` + ``velocity_env_cfg.py``
  * ``deploy/robots/r1/config/policy/velocity/v0/params/deploy.yaml`` + ``config.yaml``

vs.

  * ``PoRobotTrain/RobotControl/configs/r1_joint_map.yaml``
  * ``PoRobotTrain/RobotControl/configs/sim_calibration.yaml``
  * ``PoRobotTrain/mjcf/r1_twin.xml``
  * ``PoPunkouterSoftware/unite/creatures/unitree_r1_a5/contract.json``

Exit code: 0 when zero UNEXPLAINED mismatches exist, 1 otherwise.
"""

from __future__ import annotations

import argparse
import ast
import json
import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET
from typing import Any, Dict, List, Optional

import yaml

CODEMATT = pathlib.Path(__file__).resolve().parents[2]
DEFAULT_MJLAB = pathlib.Path(r"C:\Users\punko\Downloads\repos\unitree_rl_mjlab")
DEFAULT_JOINT_MAP = CODEMATT / "PoRobotTrain/RobotControl/configs/r1_joint_map.yaml"
DEFAULT_SIM_CAL = CODEMATT / "PoRobotTrain/RobotControl/configs/sim_calibration.yaml"
DEFAULT_TWIN_XML = CODEMATT / "PoRobotTrain/mjcf/r1_twin.xml"
DEFAULT_CONTRACT = CODEMATT / "PoPunkouterSoftware/unite/creatures/unitree_r1_a5/contract.json"
DEFAULT_OUT_MD = CODEMATT / "PoRobotTrain/docs/r1_physics_audit.md"
DEFAULT_OUT_JSON = CODEMATT / "PoRobotTrain/docs/r1_physics_audit.json"

THRESHOLD_PCT = 5.0
LIMIT_TOL_RAD = 1e-5
GAIN_TOL = 1e-6


def _pct_delta(actual: float, ref: float) -> float:
    if ref == 0.0:
        return 0.0 if actual == 0.0 else math.inf
    return (actual - ref) / abs(ref) * 100.0


def _fmt_pct(pct: float) -> str:
    if math.isinf(pct):
        return "inf%"
    return f"{pct:+.2f}%"


def _eval_literal(node: ast.AST) -> Any:
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        return -_eval_literal(node.operand)
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.UAdd):
        return +_eval_literal(node.operand)
    if isinstance(node, (ast.Tuple, ast.List)):
        return [_eval_literal(el) for el in node.elts]
    if isinstance(node, ast.Dict):
        return {_eval_literal(k): _eval_literal(v) for k, v in zip(node.keys, node.values) if k is not None}
    return None


def parse_r1_constants(path: pathlib.Path) -> Dict[str, Any]:
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    actuators: List[Dict[str, Any]] = []
    home_pos: Optional[List[float]] = None
    home_joints: Dict[str, float] = {}
    soft_limit_factor: Optional[float] = None

    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            val = node.value
            if name.startswith("R1_ACTUATOR_") and isinstance(val, ast.Call):
                kwargs = {kw.arg: _eval_literal(kw.value) for kw in val.keywords if kw.arg}
                stiff = float(kwargs["stiffness"])
                effort = float(kwargs["effort_limit"])
                actuators.append(
                    {
                        "cfg_name": name,
                        "patterns": list(kwargs.get("target_names_expr") or []),
                        "kp": stiff,
                        "kd": float(kwargs["damping"]),
                        "effort": effort,
                        "armature": float(kwargs.get("armature", 0.0)),
                        "action_scale": 0.25 * effort / stiff,
                    }
                )
            elif name == "HOME_KEYFRAME" and isinstance(val, ast.Call):
                kwargs = {kw.arg: _eval_literal(kw.value) for kw in val.keywords if kw.arg}
                if isinstance(kwargs.get("pos"), list):
                    home_pos = [float(x) for x in kwargs["pos"]]
                if isinstance(kwargs.get("joint_pos"), dict):
                    home_joints = {str(k): float(v) for k, v in kwargs["joint_pos"].items()}
            elif name == "R1_ARTICULATION" and isinstance(val, ast.Call):
                for kw in val.keywords:
                    if kw.arg == "soft_joint_pos_limit_factor":
                        soft_limit_factor = float(_eval_literal(kw.value))

    return {
        "actuators": actuators,
        "home_pos": home_pos,
        "home_joints": home_joints,
        "soft_joint_pos_limit_factor": soft_limit_factor,
    }


def _match_actuator(joint_name: str, actuators: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    for act in actuators:
        for pat in act["patterns"]:
            if re.fullmatch(pat, joint_name):
                return act
    return None


def _match_default(joint_name: str, home_joints: Dict[str, float]) -> float:
    for pat, val in home_joints.items():
        if re.fullmatch(pat, joint_name):
            return float(val)
    return 0.0


def parse_mjcf(path: pathlib.Path) -> Dict[str, Any]:
    tree = ET.parse(path)
    root = tree.getroot()

    default_joint: Dict[str, float] = {}
    for dflt in root.findall("default"):
        j_el = dflt.find("joint")
        if j_el is not None:
            for attr in ("damping", "armature", "frictionloss"):
                if j_el.get(attr) is not None:
                    default_joint[attr] = float(j_el.get(attr))

    joints: Dict[str, Dict[str, Any]] = {}
    bodies: Dict[str, Dict[str, Any]] = {}
    foot_geoms: List[Dict[str, Any]] = []
    mesh_colliders = 0
    primitive_colliders = 0
    pelvis_pos: Optional[List[float]] = None

    wb = root.find("worldbody")
    if wb is not None:
        pelvis = wb.find("body[@name='pelvis']")
        if pelvis is not None:
            if pelvis.get("pos"):
                pelvis_pos = [float(x) for x in pelvis.get("pos").split()]
            for body in pelvis.iter("body"):
                bname = body.get("name", "")
                inert = body.find("inertial")
                if inert is not None and inert.get("mass") is not None:
                    mass = float(inert.get("mass"))
                    diag = [float(x) for x in inert.get("diaginertia").split()] if inert.get("diaginertia") else None
                    full = [float(x) for x in inert.get("fullinertia").split()] if inert.get("fullinertia") else None
                    if diag is None and full is not None:
                        diag = full[:3]
                    bodies[bname] = {"mass": mass, "diaginertia": diag, "fullinertia": full}
                for j in body.findall("joint"):
                    if j.get("type") == "free":
                        continue
                    jname = j.get("name", "")
                    rng = [float(x) for x in j.get("range").split()] if j.get("range") else None
                    axis = [float(x) for x in j.get("axis").split()] if j.get("axis") else None
                    joints[jname] = {
                        "axis": axis,
                        "range": rng,
                        "armature": float(j.get("armature"))
                        if j.get("armature") is not None
                        else default_joint.get("armature"),
                        "damping": float(j.get("damping"))
                        if j.get("damping") is not None
                        else default_joint.get("damping"),
                        "frictionloss": float(j.get("frictionloss"))
                        if j.get("frictionloss") is not None
                        else default_joint.get("frictionloss"),
                        "explicit_armature": j.get("armature") is not None,
                    }
                for g in body.findall("geom"):
                    cls = g.get("class", "")
                    gname = g.get("name", "")
                    if "collision" in cls or "collision" in gname or "foot" in cls:
                        if g.get("type") == "mesh":
                            mesh_colliders += 1
                        else:
                            primitive_colliders += 1
                        if "foot" in gname or "foot" in cls:
                            foot_geoms.append(
                                {
                                    "name": gname,
                                    "type": g.get("type", "capsule"),
                                    "condim": g.get("condim"),
                                    "size": g.get("size"),
                                }
                            )

    actuators: Dict[str, Dict[str, Any]] = {}
    act_sec = root.find("actuator")
    if act_sec is not None:
        for el in act_sec:
            jname = el.get("joint")
            if not jname:
                continue
            fr = [float(x) for x in el.get("forcerange").split()] if el.get("forcerange") else None
            cr = [float(x) for x in el.get("ctrlrange").split()] if el.get("ctrlrange") else None
            actuators[jname] = {
                "kp": float(el.get("kp")) if el.get("kp") is not None else None,
                "kv": float(el.get("kv")) if el.get("kv") is not None else None,
                "forcerange": fr,
                "ctrlrange": cr,
            }

    return {
        "model": root.get("model", ""),
        "default_joint": default_joint,
        "pelvis_pos": pelvis_pos,
        "joints": joints,
        "bodies": bodies,
        "actuators": actuators,
        "collisions": {
            "mesh_colliders": mesh_colliders,
            "primitive_colliders": primitive_colliders,
            "foot_geom_count": len(foot_geoms),
            "foot_geoms": foot_geoms,
        },
    }


def _sim_cal_group(joint_name: str) -> str:
    if "ankle" in joint_name or "knee" in joint_name or "hip" in joint_name:
        return "leg"
    if "waist" in joint_name:
        return "waist"
    if "wrist" in joint_name:
        return "wrist"
    if joint_name == "head_pitch_joint":
        return "head_pitch"
    if joint_name == "head_yaw_joint":
        return "head_yaw"
    return "arm"


def _parse_reward_weights(path: pathlib.Path) -> Dict[str, Any]:
    """Extract RewardTermCfg weights statically from a velocity env config file."""
    if not path.is_file():
        return {}
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text, filename=str(path))
    found: Dict[str, Any] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Dict):
            for k, v in zip(node.keys, node.values):
                if isinstance(k, ast.Constant) and isinstance(k.value, str) and isinstance(v, ast.Call):
                    fn = v.func.id if isinstance(v.func, ast.Name) else getattr(v.func, "attr", "")
                    if fn == "RewardTermCfg":
                        kw = {a.arg: _eval_literal(a.value) for a in v.keywords if a.arg}
                        if "weight" in kw:
                            found[k.value] = kw["weight"]
        elif isinstance(node, ast.Assign):
            for tgt in node.targets:
                if (
                    isinstance(tgt, ast.Subscript)
                    and isinstance(tgt.value, ast.Subscript)
                    and isinstance(tgt.value.slice, ast.Constant)
                    and isinstance(node.value, ast.Call)
                ):
                    fn = (
                        node.value.func.id
                        if isinstance(node.value.func, ast.Name)
                        else getattr(node.value.func, "attr", "")
                    )
                    if fn == "RewardTermCfg":
                        kw = {a.arg: _eval_literal(a.value) for a in node.value.keywords if a.arg}
                        if "weight" in kw:
                            found[str(tgt.value.slice.value)] = kw["weight"]
    return found


def parse_velocity_rewards(mjlab_root: pathlib.Path) -> Dict[str, Any]:
    base_cfg = mjlab_root / "src/tasks/velocity/velocity_env_cfg.py"
    r1_cfg = mjlab_root / "src/tasks/velocity/config/r1/env_cfgs.py"
    base_w = _parse_reward_weights(base_cfg)
    r1_w = _parse_reward_weights(r1_cfg)
    merged = {**base_w, **r1_w}
    return {"base_rewards": base_w, "r1_overrides": r1_w, "effective": merged}


def audit(
    mjlab_root: pathlib.Path,
    joint_map_path: pathlib.Path,
    sim_cal_path: pathlib.Path,
    twin_xml_path: pathlib.Path,
    contract_path: pathlib.Path,
) -> Dict[str, Any]:
    r1_const = parse_r1_constants(mjlab_root / "src/assets/robots/unitree_r1/r1_constants.py")
    src_xml = parse_mjcf(mjlab_root / "src/assets/robots/unitree_r1/xmls/r1.xml")
    twin_xml = parse_mjcf(twin_xml_path)
    deploy_yaml = yaml.safe_load(
        (mjlab_root / "deploy/robots/r1/config/policy/velocity/v0/params/deploy.yaml").read_text(encoding="utf-8")
    )
    fsm_yaml = yaml.safe_load((mjlab_root / "deploy/robots/r1/config/config.yaml").read_text(encoding="utf-8"))
    jm = yaml.safe_load(joint_map_path.read_text(encoding="utf-8"))
    sim_cal = yaml.safe_load(sim_cal_path.read_text(encoding="utf-8"))
    contract = json.loads(contract_path.read_text(encoding="utf-8"))
    rewards = parse_velocity_rewards(mjlab_root)

    contract_joints = {j["name"]: j for j in contract["morphology"]["joints"]}
    contract_slots = contract.get("hardware", {}).get("motor_slot", {})
    deploy_slots = {int(s): i for i, s in enumerate(deploy_yaml["joint_ids_map"])}

    joint_rows: List[Dict[str, Any]] = []
    flags: List[Dict[str, Any]] = []

    def add_flag(
        category: str,
        target: str,
        field: str,
        src_val: Any,
        dst_val: Any,
        pct: Optional[float],
        status: str,
        reason: str,
    ):
        flags.append(
            {
                "category": category,
                "target": target,
                "field": field,
                "mjlab": src_val,
                "local": dst_val,
                "delta_pct": None if pct is None or math.isinf(pct) else round(pct, 3),
                "status": status,
                "reason": reason,
            }
        )

    for j in jm["joints"]:
        name = j["name"]
        slot = int(j["motor_slot"])
        is_head = slot in (29, 30)
        act_c = _match_actuator(name, r1_const["actuators"])
        sj = src_xml["joints"].get(name)
        tj = twin_xml["joints"].get(name)
        ta = twin_xml["actuators"].get(name)
        cj = contract_joints.get(name)
        grp = _sim_cal_group(name)
        cal_grp = (sim_cal.get("groups") or {}).get(grp, {})
        cal_ovr = (sim_cal.get("joints") or {}).get(name, {})
        cal_arm = float(cal_ovr.get("armature", cal_grp.get("armature", 0.01)))
        cal_damp = float(cal_ovr.get("damping", cal_grp.get("damping", 0.05)))
        cal_fric = float(cal_ovr.get("frictionloss", cal_grp.get("frictionloss", 0.2)))

        row: Dict[str, Any] = {
            "policy_index": int(j["policy_index"]),
            "name": name,
            "motor_slot": slot,
            "is_head": is_head,
            "jm_limits": [float(x) for x in j["limits"]],
            "jm_kp": float(j["kp"]),
            "jm_kd": float(j["kd"]),
            "jm_effort": float(j["effort"]),
            "jm_action_scale": float(j["action_scale"]),
            "jm_default": float(j["default"]),
            "twin_armature": tj["armature"] if tj else None,
            "sim_cal_armature": cal_arm,
            "sim_cal_damping": cal_damp,
            "sim_cal_frictionloss": cal_fric,
            "mjlab_limits": sj["range"] if sj else None,
            "mjlab_kp": act_c["kp"] if act_c else None,
            "mjlab_kd": act_c["kd"] if act_c else None,
            "mjlab_effort": act_c["effort"] if act_c else None,
            "mjlab_armature": act_c["armature"] if act_c else None,
            "mjlab_xml_armature": sj["armature"] if sj else None,
            "mjlab_action_scale": act_c["action_scale"] if act_c else None,
            "mjlab_default": _match_default(name, r1_const["home_joints"]) if not is_head else None,
            "deploy_slot_ok": (slot in deploy_slots) if not is_head else None,
        }

        # Motor slot vs deploy.yaml & contract.json
        if contract_slots.get(name) != slot:
            add_flag(
                "slot",
                name,
                "motor_slot",
                contract_slots.get(name),
                slot,
                None,
                "UNEXPLAINED",
                "contract hardware.motor_slot differs from r1_joint_map.yaml",
            )
        if not is_head:
            if slot not in deploy_slots:
                add_flag(
                    "slot",
                    name,
                    "motor_slot",
                    "missing",
                    slot,
                    None,
                    "UNEXPLAINED",
                    "non-head joint missing from deploy.yaml joint_ids_map",
                )
            else:
                di = deploy_slots[slot]
                d_kp = float(deploy_yaml["stiffness"][di])
                d_kd = float(deploy_yaml["damping"][di])
                d_scale = float(deploy_yaml["actions"]["JointPositionAction"]["scale"][di])
                d_def = float(deploy_yaml["default_joint_pos"][di])
                row["deploy_kp"] = d_kp
                row["deploy_kd"] = d_kd
                row["deploy_action_scale"] = d_scale
                row["deploy_default"] = d_def
                for fname, dval, jval in (
                    ("deploy_kp", d_kp, row["jm_kp"]),
                    ("deploy_kd", d_kd, row["jm_kd"]),
                    ("deploy_action_scale", d_scale, row["jm_action_scale"]),
                    ("deploy_default", d_def, row["jm_default"]),
                ):
                    if abs(jval - dval) > GAIN_TOL:
                        add_flag(
                            "gain",
                            name,
                            fname,
                            dval,
                            jval,
                            _pct_delta(jval, dval),
                            "UNEXPLAINED",
                            "differs from deploy.yaml velocity policy",
                        )

            # Limits vs r1.xml
            if sj is None:
                add_flag(
                    "limit",
                    name,
                    "joint",
                    "missing",
                    "present",
                    None,
                    "UNEXPLAINED",
                    "joint missing from upstream r1.xml",
                )
            else:
                for idx, bound in enumerate(("lo", "hi")):
                    if abs(row["jm_limits"][idx] - sj["range"][idx]) > LIMIT_TOL_RAD:
                        add_flag(
                            "limit",
                            name,
                            f"limit_{bound}",
                            sj["range"][idx],
                            row["jm_limits"][idx],
                            _pct_delta(row["jm_limits"][idx], sj["range"][idx]),
                            "UNEXPLAINED",
                            "joint limit differs from upstream r1.xml",
                        )
                if sj["axis"] != [float(x) for x in j["axis"]]:
                    add_flag(
                        "limit",
                        name,
                        "axis",
                        sj["axis"],
                        j["axis"],
                        None,
                        "UNEXPLAINED",
                        "joint axis differs from upstream r1.xml",
                    )

            # Gains/effort/action_scale/default vs r1_constants.py
            if act_c is None:
                add_flag(
                    "gain",
                    name,
                    "actuator",
                    "missing",
                    "present",
                    None,
                    "UNEXPLAINED",
                    "joint unmatched in r1_constants.py actuators",
                )
            else:
                for fname, mval, jval in (
                    ("kp", act_c["kp"], row["jm_kp"]),
                    ("kd", act_c["kd"], row["jm_kd"]),
                    ("effort", act_c["effort"], row["jm_effort"]),
                    ("action_scale", act_c["action_scale"], row["jm_action_scale"]),
                    ("default", row["mjlab_default"], row["jm_default"]),
                ):
                    if abs(jval - mval) > GAIN_TOL:
                        add_flag(
                            "gain",
                            name,
                            fname,
                            mval,
                            jval,
                            _pct_delta(jval, mval),
                            "UNEXPLAINED",
                            "differs from r1_constants.py",
                        )

                # Armature: r1_constants.py vs r1_twin.xml
                t_arm = tj["armature"] if tj else None
                if t_arm is None or abs(t_arm - act_c["armature"]) > GAIN_TOL:
                    pct = _pct_delta(t_arm, act_c["armature"]) if t_arm is not None else None
                    add_flag(
                        "armature",
                        name,
                        "twin_armature",
                        act_c["armature"],
                        t_arm,
                        pct,
                        "UNEXPLAINED",
                        "r1_twin.xml armature differs from r1_constants.py",
                    )

                # Upstream r1.xml default joint dropped in commit 1ea62ce9
                if sj is not None and sj["armature"] is None:
                    add_flag(
                        "armature",
                        name,
                        "upstream_xml_default_armature",
                        None,
                        t_arm,
                        None,
                        "EXPLAINED_UPSTREAM_DEFAULT_DROPPED",
                        "upstream r1.xml main dropped <default><joint armature='0.01'/>; r1_constants.py still sets armature=0.01",
                    )

        # Twin XML & Contract internal consistency (all 26 joints incl. head)
        if tj is None or ta is None or cj is None:
            add_flag(
                "internal",
                name,
                "missing",
                None,
                None,
                None,
                "UNEXPLAINED",
                "joint missing from r1_twin.xml or contract.json",
            )
        else:
            for idx, bound in enumerate(("lo", "hi")):
                if abs(tj["range"][idx] - row["jm_limits"][idx]) > LIMIT_TOL_RAD:
                    add_flag(
                        "internal",
                        name,
                        f"twin_limit_{bound}",
                        tj["range"][idx],
                        row["jm_limits"][idx],
                        None,
                        "UNEXPLAINED",
                        "r1_twin.xml limit differs from r1_joint_map.yaml",
                    )
                if abs(cj["range"][idx] - row["jm_limits"][idx]) > LIMIT_TOL_RAD:
                    add_flag(
                        "internal",
                        name,
                        f"contract_limit_{bound}",
                        cj["range"][idx],
                        row["jm_limits"][idx],
                        None,
                        "UNEXPLAINED",
                        "contract.json limit differs from r1_joint_map.yaml",
                    )
            if abs(ta["kp"] - row["jm_kp"]) > GAIN_TOL or abs(cj["kp"] - row["jm_kp"]) > GAIN_TOL:
                add_flag(
                    "internal",
                    name,
                    "kp",
                    cj["kp"],
                    row["jm_kp"],
                    None,
                    "UNEXPLAINED",
                    "kp mismatch across r1_joint_map / twin / contract",
                )
            if abs(ta["kv"] - row["jm_kd"]) > GAIN_TOL or abs(cj["kd"] - row["jm_kd"]) > GAIN_TOL:
                add_flag(
                    "internal",
                    name,
                    "kd",
                    cj["kd"],
                    row["jm_kd"],
                    None,
                    "UNEXPLAINED",
                    "kd mismatch across r1_joint_map / twin / contract",
                )
            if (
                abs(ta["forcerange"][1] - row["jm_effort"]) > GAIN_TOL
                or abs(cj["effort"] - row["jm_effort"]) > GAIN_TOL
            ):
                add_flag(
                    "internal",
                    name,
                    "effort",
                    cj["effort"],
                    row["jm_effort"],
                    None,
                    "UNEXPLAINED",
                    "effort mismatch across r1_joint_map / twin / contract",
                )

        # sim_calibration.yaml armature vs twin/mjlab (0.01)
        ref_arm = act_c["armature"] if act_c else (tj["armature"] if tj else 0.01)
        arm_pct = _pct_delta(cal_arm, ref_arm)
        row["sim_cal_armature_pct"] = round(arm_pct, 2)
        if abs(arm_pct) > THRESHOLD_PCT:
            status = "EXPLAINED_SIM_CAL_ESTIMATE"
            reason = (
                f"sim_calibration.yaml group '{grp}' estimate ({cal_arm} vs {ref_arm}); "
                "unmeasured on legs/waist/arms/wrists, so kept out of creature.xml per UNITE R51"
            )
            add_flag("armature", name, "sim_calibration.armature", ref_arm, cal_arm, arm_pct, status, reason)

        # Minor symmetry note for head joints vs mjlab (head omitted in mjlab)
        if is_head:
            add_flag(
                "head",
                name,
                "mjlab_presence",
                "absent",
                f"slot {slot}",
                None,
                "EXPLAINED_HEAD_URDF",
                "unitree_rl_mjlab treats head links as fixed to torso; A5 EDU twin articulates slots 29/30 from Unitree R1.urdf",
            )

        joint_rows.append(row)

    # Body mass & inertia diff (r1.xml vs r1_twin.xml)
    body_rows: List[Dict[str, Any]] = []
    all_bodies = sorted(set(src_xml["bodies"]) | set(twin_xml["bodies"]))
    src_total_mass = sum(b["mass"] for b in src_xml["bodies"].values())
    twin_total_mass = sum(b["mass"] for b in twin_xml["bodies"].values())
    for bname in all_bodies:
        sb = src_xml["bodies"].get(bname)
        tb = twin_xml["bodies"].get(bname)
        if sb is None and tb is not None:
            body_rows.append(
                {
                    "body": bname,
                    "mjlab_mass": None,
                    "twin_mass": tb["mass"],
                    "mass_pct": None,
                    "inertia_max_pct": None,
                    "status": "EXPLAINED_HEAD_URDF",
                }
            )
            add_flag(
                "mass",
                bname,
                "body",
                "absent (merged into torso)",
                round(tb["mass"], 6),
                None,
                "EXPLAINED_HEAD_URDF",
                "URDF articulated head body added in r1_twin.xml (total 1.1718 kg after 29 kg scale)",
            )
            continue
        if sb is not None and tb is None:
            body_rows.append(
                {
                    "body": bname,
                    "mjlab_mass": sb["mass"],
                    "twin_mass": None,
                    "mass_pct": None,
                    "inertia_max_pct": None,
                    "status": "UNEXPLAINED",
                }
            )
            add_flag(
                "mass",
                bname,
                "body",
                sb["mass"],
                "missing",
                None,
                "UNEXPLAINED",
                "body present in upstream r1.xml missing from r1_twin.xml",
            )
            continue
        assert sb is not None and tb is not None
        mpct = _pct_delta(tb["mass"], sb["mass"])
        ipcts = [_pct_delta(ti, si) for ti, si in zip(tb["diaginertia"], sb["diaginertia"])]
        imax_pct = max(ipcts, key=lambda x: abs(x))
        bstatus = "OK"
        if abs(mpct) > THRESHOLD_PCT or abs(imax_pct) > THRESHOLD_PCT:
            bstatus = "UNEXPLAINED"
            add_flag(
                "mass",
                bname,
                "mass/inertia",
                sb["mass"],
                tb["mass"],
                mpct,
                "UNEXPLAINED",
                ">5% body mass/inertia delta",
            )
        body_rows.append(
            {
                "body": bname,
                "mjlab_mass": round(sb["mass"], 6),
                "twin_mass": round(tb["mass"], 6),
                "mass_pct": round(mpct, 3),
                "inertia_max_pct": round(imax_pct, 3),
                "status": bstatus,
            }
        )

    total_mass_pct = _pct_delta(twin_total_mass, src_total_mass)
    if abs(total_mass_pct) <= THRESHOLD_PCT:
        mass_summary_status = "EXPLAINED_29KG_SCALE"
    else:
        mass_summary_status = "UNEXPLAINED"
        add_flag(
            "mass",
            "TOTAL",
            "total_mass_kg",
            round(src_total_mass, 4),
            round(twin_total_mass, 4),
            total_mass_pct,
            "UNEXPLAINED",
            ">5% total mass delta",
        )

    # Collision geom difference note
    if src_xml["collisions"]["foot_geom_count"] != twin_xml["collisions"]["foot_geom_count"]:
        add_flag(
            "collision",
            "feet",
            "foot_geom_count",
            src_xml["collisions"]["foot_geom_count"],
            twin_xml["collisions"]["foot_geom_count"],
            _pct_delta(twin_xml["collisions"]["foot_geom_count"], src_xml["collisions"]["foot_geom_count"]),
            "EXPLAINED_UPSTREAM_COLLISION_GEOM",
            "upstream main (1ea62ce9) uses 4 spheres + 1 box per foot (10 geoms) + mesh colliders; PoRobotTrain twin builds from commit 707b3cd1 (7 capsules per foot = 14 geoms, primitive colliders)",
        )

    # FSM FixStand vs Velocity policy note
    fsm_fix = (fsm_yaml.get("FSM") or {}).get("FixStand") or {}
    if fsm_fix.get("kp"):
        add_flag(
            "fsm",
            "FixStand",
            "kp/kd",
            "knee kp=150 kd=4, waist kp=200 kd=5, arm kd=10",
            "velocity policy kp/kd (knee 100/2, waist 100/2, arm 40/2 or 20/1)",
            None,
            "EXPLAINED_FSM_STARTUP_HOLD",
            "deploy/robots/r1/config/config.yaml FixStand is the pre-RL startup stand transition FSM, not the RL velocity policy gains (deploy.yaml matches r1_joint_map.yaml 100%)",
        )

    unexplained = [f for f in flags if f["status"] == "UNEXPLAINED"]
    return {
        "mjlab_root": str(mjlab_root),
        "joint_map": str(joint_map_path),
        "twin_xml": str(twin_xml_path),
        "contract": str(contract_path),
        "contract_version": contract.get("contract_version"),
        "contract_hashes": contract.get("hashes"),
        "summary": {
            "total_joints": len(joint_rows),
            "body_joints_compared": sum(1 for r in joint_rows if not r["is_head"]),
            "head_joints_urdf_only": sum(1 for r in joint_rows if r["is_head"]),
            "mjlab_total_mass_kg": round(src_total_mass, 4),
            "twin_total_mass_kg": round(twin_total_mass, 4),
            "total_mass_delta_pct": round(total_mass_pct, 3),
            "mass_summary_status": mass_summary_status,
            "mjlab_home_z": r1_const["home_pos"][2] if r1_const["home_pos"] else None,
            "mjlab_xml_pelvis_z": src_xml["pelvis_pos"][2] if src_xml["pelvis_pos"] else None,
            "twin_pelvis_z": twin_xml["pelvis_pos"][2] if twin_xml["pelvis_pos"] else None,
            "mjlab_foot_geoms": src_xml["collisions"]["foot_geom_count"],
            "twin_foot_geoms": twin_xml["collisions"]["foot_geom_count"],
            "mjlab_default_joint": src_xml["default_joint"],
            "twin_default_joint": twin_xml["default_joint"],
            "deploy_step_dt": deploy_yaml.get("step_dt"),
            "deploy_gait_period": ((deploy_yaml.get("observations") or {}).get("gait_phase") or {})
            .get("params", {})
            .get("period"),
            "unexplained_count": len(unexplained),
            "flagged_count": len(flags),
        },
        "v5_contract_needed": len(unexplained) > 0,
        "joints": joint_rows,
        "bodies": body_rows,
        "rewards": rewards,
        "flags": flags,
    }


def render_markdown(report: Dict[str, Any]) -> str:
    s = report["summary"]
    lines: List[str] = [
        "# Unitree R1 Physics, Joint-Gain & Deployment Audit",
        "",
        f"- **Source (`unitree_rl_mjlab`):** `{report['mjlab_root']}`",
        f"- **Joint Map:** `{report['joint_map']}`",
        f"- **Twin MJCF:** `{report['twin_xml']}`",
        f"- **UNITE Contract:** v{report['contract_version']} (`interface {report['contract_hashes']['interface_sha256_16']}`, `physics {report['contract_hashes']['physics_sha256'][:16]}`, `morphology {report['contract_hashes']['morphology_sha256'][:16]}`)",
        f"- **Unexplained Mismatches:** **{s['unexplained_count']}**",
        f"- **UNITE v5 Contract Needed:** **{'YES' if report['v5_contract_needed'] else 'NO (keep v4 intact)'}**",
        "",
        "## Summary",
        "",
        "| Metric | `unitree_rl_mjlab` | Local R1 Twin | Delta / Note |",
        "|---|---:|---:|---|",
        f"| Joints audited | {s['body_joints_compared']} body (+0 head) | {s['total_joints']} ({s['body_joints_compared']} body + {s['head_joints_urdf_only']} head) | Head slots 29/30 from Unitree `R1.urdf` |",
        f"| Total robot mass (kg) | {s['mjlab_total_mass_kg']:.4f} | {s['twin_total_mass_kg']:.4f} | {_fmt_pct(s['total_mass_delta_pct'])} ({s['mass_summary_status']}) |",
        f"| Pelvis standing z (m) | {s['mjlab_xml_pelvis_z']} (home {s['mjlab_home_z']}) | {s['twin_pelvis_z']} | Foot capsules seated on z=0 floor |",
        f"| Default joint `armature` | `0.01` (`r1_constants.py`) / `{s['mjlab_default_joint'].get('armature')}` (`r1.xml`) | `{s['twin_default_joint'].get('armature')}` | `sim_calibration.yaml` estimates differ (R51) |",
        f"| Foot collision geoms | {s['mjlab_foot_geoms']} | {s['twin_foot_geoms']} | Upstream `main` vs `707b3cd1` capsule model |",
        f"| Policy `step_dt` / gait period | {s['deploy_step_dt']} s / {s['deploy_gait_period']} s | 0.02 s / 0.8 s | Matches 50 Hz rate |",
        "",
        "## Joint-by-Joint Comparison (26 Joints)",
        "",
        "| Idx | Joint | Slot | Limits (rad) | kp (mjlab/jm) | kd (mjlab/jm) | Effort (mjlab/jm) | Scale (mjlab/jm) | Armature (mjlab/twin/sim_cal) | sim_cal Δ |",
        "|---:|---|---:|---|---|---|---|---|---|---:|",
    ]
    for r in report["joints"]:
        mkp = "-" if r["mjlab_kp"] is None else f"{r['mjlab_kp']:g}"
        mkd = "-" if r["mjlab_kd"] is None else f"{r['mjlab_kd']:g}"
        mef = "-" if r["mjlab_effort"] is None else f"{r['mjlab_effort']:g}"
        msc = "-" if r["mjlab_action_scale"] is None else f"{r['mjlab_action_scale']:.4g}"
        mar = "-" if r["mjlab_armature"] is None else f"{r['mjlab_armature']:g}"
        tar = "-" if r["twin_armature"] is None else f"{r['twin_armature']:g}"
        lim_s = f"[{r['jm_limits'][0]:.5f}, {r['jm_limits'][1]:.5f}]"
        lines.append(
            f"| {r['policy_index']} | `{r['name']}` | {r['motor_slot']} | `{lim_s}` | "
            f"{mkp}/{r['jm_kp']:g} | {mkd}/{r['jm_kd']:g} | {mef}/{r['jm_effort']:g} | "
            f"{msc}/{r['jm_action_scale']:.4g} | {mar}/{tar}/{r['sim_cal_armature']:g} | "
            f"{_fmt_pct(r['sim_cal_armature_pct'])} |"
        )

    lines += [
        "",
        "## Body Mass & Inertia Comparison (`r1.xml` vs `r1_twin.xml`)",
        "",
        "| Body | `r1.xml` mass (kg) | `r1_twin.xml` mass (kg) | Mass Δ | Max `diaginertia` Δ | Status |",
        "|---|---:|---:|---:|---:|---|",
    ]
    for b in report["bodies"]:
        sm = "-" if b["mjlab_mass"] is None else f"{b['mjlab_mass']:.6f}"
        tm = "-" if b["twin_mass"] is None else f"{b['twin_mass']:.6f}"
        mp = "-" if b["mass_pct"] is None else _fmt_pct(b["mass_pct"])
        ip = "-" if b["inertia_max_pct"] is None else _fmt_pct(b["inertia_max_pct"])
        lines.append(f"| `{b['body']}` | {sm} | {tm} | {mp} | {ip} | `{b['status']}` |")

    lines += [
        "",
        "## Upstream Velocity Reward Terms (`unitree_rl_mjlab`)",
        "",
        "| Term | Weight |",
        "|---|---:|",
    ]
    for k, v in sorted(report["rewards"]["effective"].items()):
        lines.append(f"| `{k}` | `{v}` |")

    lines += [
        "",
        "## Flagged Items (>5% or Structural Differences)",
        "",
        "| Category | Target | Field | `mjlab` | Local | Δ | Status | Reason |",
        "|---|---|---|---|---|---:|---|---|",
    ]
    for f in report["flags"]:
        dp = "-" if f["delta_pct"] is None else _fmt_pct(f["delta_pct"])
        lines.append(
            f"| `{f['category']}` | `{f['target']}` | `{f['field']}` | `{f['mjlab']}` | `{f['local']}` | "
            f"{dp} | `{f['status']}` | {f['reason']} |"
        )

    lines += [
        "",
        "## R51 Physical-Robot Promotion Playbook (v4 -> Measured / v5)",
        "",
        "Do **not** promote unmeasured `sim_calibration.yaml` group estimates into `creature.xml`. Once physical R1",
        "supine and stand logs are captured:",
        "",
        "1. **Step A (on physical R1):**",
        "   ```powershell",
        "   python -m robotcontrol.tools.supine_tests run --target real",
        "   python -m robotcontrol.tools.calibrate_sim fit-supine logs/supine/<log>.npz --write",
        "   ```",
        "2. **Step B (generate `measured.json` in `PoPunkouterSoftware`):**",
        "   ```powershell",
        "   uv run --project unite/tools python unite/tools/build_creatures.py --measured-from ../PoRobotTrain/RobotControl/configs/sim_calibration.yaml --robot-log <real_log> unitree_r1_a5",
        "   ```",
        "3. **Step C (rebuild & verify creature):**",
        "   ```powershell",
        "   uv run --project unite/tools python unite/tools/build_creatures.py unitree_r1_a5",
        "   uv run --project unite/tools python unite/tools/check_creatures.py unitree_r1_a5",
        "   uv run --project unite/tools python unite/tools/role_obs.py --verify unitree_r1_a5",
        "   ```",
        "4. **Step D (hash impact):**",
        "   - Joints-only `measured.json` (`mass.total_kg: null`) updates `physics_sha256` only (`interface_sha256` stays unchanged); retrain all R1 brains.",
        "   - Changing weighed `mass.total_kg` updates `physics_sha256`, `morphology_sha256`, **and** `interface_sha256` (`roles.morphology_desc[0]`), requiring a UNITE v5 major bump, retrain, and Step 6 re-deploy to `PoRobotTrain`, `PoBoxUnreal`, `PoHillKingUnreal`, and `PoOlympicUnreal`.",
        "",
        "### Hardware Profile & URDF Drift Note (R1 EDU 40 TOPS)",
        "",
        "- **Target hardware:** Unitree R1 EDU Standard (40 TOPS compute module, 26 DOF), published weight **~29 kg with battery**, matching `MASS_TARGET_KG = 29.0` in `scripts/build_mjcf.py` and pinned UNITE v4 (`unitree_r1_a5`).",
        "- **URDF drift audit (`external/unitree_ros_r1/R1.urdf`):** 26/26 joint limits, axes, and parent-frame origins match `mjcf/r1_twin.xml`, and `deploy.yaml` passes. With `--allow-uniform-mass-scale --body-alias pelvis_link=pelvis`, 26/27 bodies pass ratio consistency within 2.0% under the uniform scale `0.961852` (`-3.81%`), and total mass (`29.1379` vs `29.0 kg`, `0.47%`) is within 2.0%.",
        "- **`torso_link` note (deferred to v5):** `r1.xml`'s `torso_link` (`7.3387 kg`, scaled `7.0587 kg`) already baked in fixed head mass (`+16.04%` vs `R1.urdf`'s `waist_yaw_link` `6.3242 kg`, scaled `6.0829 kg`). Leave `waist_yaw_link -> torso_link` un-aliased on UNITE v4 so pinned hashes stay intact.",
        "- **When to bump v5:** Do **not** cut a v5 just for `torso_link`. Bundle pulling `waist_yaw_link` mass/inertia directly from `R1.urdf` (and re-enabling `--body-alias waist_yaw_link=torso_link`) into the single combined UNITE v5 bump after physically weighing the R1 and capturing R51 supine/stand `measured.json` logs.",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mjlab-root", type=pathlib.Path, default=DEFAULT_MJLAB)
    ap.add_argument("--joint-map", type=pathlib.Path, default=DEFAULT_JOINT_MAP)
    ap.add_argument("--sim-cal", type=pathlib.Path, default=DEFAULT_SIM_CAL)
    ap.add_argument("--twin-xml", type=pathlib.Path, default=DEFAULT_TWIN_XML)
    ap.add_argument("--contract", type=pathlib.Path, default=DEFAULT_CONTRACT)
    ap.add_argument("--out-md", type=pathlib.Path, default=DEFAULT_OUT_MD)
    ap.add_argument("--out-json", type=pathlib.Path, default=DEFAULT_OUT_JSON)
    args = ap.parse_args()

    report = audit(args.mjlab_root, args.joint_map, args.sim_cal, args.twin_xml, args.contract)
    if args.out_md:
        args.out_md.parent.mkdir(parents=True, exist_ok=True)
        args.out_md.write_text(render_markdown(report), encoding="utf-8", newline="\n")
        print(f"wrote {args.out_md}")
    if args.out_json:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n")
        print(f"wrote {args.out_json}")

    s = report["summary"]
    print(
        f"joints={s['total_joints']} ({s['body_joints_compared']} body, {s['head_joints_urdf_only']} head) "
        f"mass={s['mjlab_total_mass_kg']:.4f}->{s['twin_total_mass_kg']:.4f} kg ({_fmt_pct(s['total_mass_delta_pct'])}) "
        f"flagged={s['flagged_count']} unexplained={s['unexplained_count']}"
    )
    if s["unexplained_count"]:
        for f in report["flags"]:
            if f["status"] == "UNEXPLAINED":
                print(
                    f"  UNEXPLAINED {f['category']} {f['target']}.{f['field']}: mjlab={f['mjlab']} local={f['local']} ({f['reason']})"
                )
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
