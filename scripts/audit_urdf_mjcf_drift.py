#!/usr/bin/env python3
# MIT License
# Copyright (c) 2026 GUMA Robotics
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
"""Read-only offline URDF vs. MuJoCo MJCF & deploy.yaml drift auditor.

Detects four high-frequency sim-to-real model mismatches reported on Unitree humanoids
(G1, G1 EDU, H2, H2-X, R1):
  1. URDF vs. MJCF joint limit & axis drift (e.g., unitree_mujoco#136 H2 wrist pitch).
  2. URDF vs. MJCF sensor/mount origin drift (e.g., xr_teleoperate#341 G1 mid360_joint).
  3. URDF vs. MJCF body mass & total mass drift (e.g., unitree_mujoco#134).
  4. deploy.yaml waist `action_scale` drift (0.35 vs. 0.55) and `default_joint_pos`
     exceeding URDF joint limits (unitree_rl_mjlab#32 / #68).

Adapted from zbrteamo/unitree-urdf-mjcf-drift-auditor: uses PyYAML (`yaml.safe_load`)
so block-style YAML lists (e.g., RobotControl/models/r1_level0_upperbody/deploy.yaml)
are parsed properly.

Strictly read-only: never modifies XML/YAML files and never issues robot commands.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import yaml


def _parse_floats(raw: Optional[str]) -> Optional[List[float]]:
    if raw is None:
        return None
    parts = raw.strip().split()
    if not parts:
        return None
    try:
        vals = [float(p) for p in parts]
    except ValueError:
        return None
    return vals if all(math.isfinite(v) for v in vals) else None


def _parse_urdf(urdf_path: Path) -> Dict[str, Any]:
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    if root.tag != "robot":
        raise ValueError(f"Expected <robot> root in URDF, got <{root.tag}>")

    masses: Dict[str, float] = {}
    for link in root.findall("link"):
        name = (link.attrib.get("name") or "").strip()
        inertial = link.find("inertial")
        if name and inertial is not None:
            mass_el = inertial.find("mass")
            if mass_el is not None and "value" in mass_el.attrib:
                masses[name] = float(mass_el.attrib["value"])

    joints: Dict[str, Dict[str, Any]] = {}
    fixed_parents: Dict[str, str] = {}
    for jt in root.findall("joint"):
        name = (jt.attrib.get("name") or "").strip()
        if not name:
            continue
        jtype = jt.attrib.get("type", "")
        if jtype == "fixed":
            parent_el = jt.find("parent")
            child_el = jt.find("child")
            parent_name = (parent_el.attrib.get("link") or "").strip() if parent_el is not None else ""
            child_name = (child_el.attrib.get("link") or "").strip() if child_el is not None else ""
            if parent_name and child_name:
                fixed_parents[child_name] = parent_name
        entry: Dict[str, Any] = {"type": jtype}
        origin = jt.find("origin")
        if origin is not None:
            xyz = _parse_floats(origin.attrib.get("xyz"))
            if xyz and len(xyz) == 3:
                entry["xyz"] = xyz
        axis = jt.find("axis")
        if axis is not None:
            axyz = _parse_floats(axis.attrib.get("xyz"))
            if axyz and len(axyz) == 3:
                entry["axis"] = axyz
        lim = jt.find("limit")
        if lim is not None and "lower" in lim.attrib and "upper" in lim.attrib:
            entry["range"] = [float(lim.attrib["lower"]), float(lim.attrib["upper"])]
        joints[name] = entry

    return {"masses": masses, "joints": joints, "fixed_parents": fixed_parents}


def _fold_urdf_fixed_masses(
    urdf_masses: Dict[str, float], fixed_parents: Dict[str, str], mjcf_masses: Dict[str, float]
) -> Dict[str, float]:
    """Fold URDF fixed child link masses without a matching MJCF body into their nearest ancestor."""
    folded = dict(urdf_masses)
    for child in fixed_parents:
        if child not in mjcf_masses and child in folded:
            seen = {child}
            anc = fixed_parents[child]
            while anc in fixed_parents and anc not in mjcf_masses and anc not in seen:
                seen.add(anc)
                anc = fixed_parents[anc]
            if anc not in seen:
                mass = folded.pop(child)
                folded[anc] = folded.get(anc, 0.0) + mass
    return folded


def _parse_mjcf(mjcf_path: Path) -> Dict[str, Any]:
    tree = ET.parse(mjcf_path)
    root = tree.getroot()
    if root.tag != "mujoco":
        raise ValueError(f"Expected <mujoco> root in MJCF, got <{root.tag}>")

    masses: Dict[str, float] = {}
    positions: Dict[str, List[float]] = {}
    joints: Dict[str, Dict[str, Any]] = {}

    def _walk(elem: ET.Element, body_pos: Optional[List[float]]) -> None:
        if elem.tag == "body":
            bname = (elem.attrib.get("name") or "").strip()
            pos = _parse_floats(elem.attrib.get("pos"))
            cur_pos = pos if (pos and len(pos) == 3) else [0.0, 0.0, 0.0]
            if bname and pos and len(pos) == 3:
                positions[bname] = pos
            inertial = elem.find("inertial")
            if bname and inertial is not None and "mass" in inertial.attrib:
                masses[bname] = float(inertial.attrib["mass"])
            for child in elem:
                _walk(child, cur_pos)
            return
        if elem.tag == "site":
            sname = (elem.attrib.get("name") or "").strip()
            pos = _parse_floats(elem.attrib.get("pos"))
            if sname and pos and len(pos) == 3:
                positions[sname] = pos
        elif elem.tag == "joint":
            jname = (elem.attrib.get("name") or "").strip()
            if jname:
                entry: Dict[str, Any] = {}
                rng = _parse_floats(elem.attrib.get("range"))
                if rng and len(rng) == 2:
                    entry["range"] = rng
                axyz = _parse_floats(elem.attrib.get("axis"))
                if axyz and len(axyz) == 3:
                    entry["axis"] = axyz
                jpos = _parse_floats(elem.attrib.get("pos"))
                jxyz = jpos if (jpos and len(jpos) == 3) else None
                if body_pos is not None or jxyz is not None:
                    bp = body_pos if body_pos is not None else [0.0, 0.0, 0.0]
                    jp = jxyz if jxyz is not None else [0.0, 0.0, 0.0]
                    entry["xyz"] = [bp[0] + jp[0], bp[1] + jp[1], bp[2] + jp[2]]
                joints[jname] = entry
        for child in elem:
            _walk(child, body_pos)

    _walk(root, None)

    return {"masses": masses, "positions": positions, "joints": joints}


def _parse_simple_deploy_yaml(yaml_path: Path) -> Dict[str, Any]:
    """Parse deploy.yaml using PyYAML so both inline and block-style lists are supported."""
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Expected a YAML mapping in {yaml_path}, got {type(data).__name__}")
    return data


def _vec_norm(v: Sequence[float]) -> float:
    return math.sqrt(sum(x * x for x in v))


def audit_drift(
    urdf_path: Path,
    mjcf_path: Path,
    deploy_yaml_path: Optional[Path] = None,
    limit_tol_rad: float = 0.02,
    pos_tol_m: float = 0.005,
    mass_tol_pct: float = 2.0,
    max_waist_action_scale: float = 0.35,
    allow_uniform_mass_scale: bool = False,
    body_aliases: Optional[Dict[str, str]] = None,
) -> Dict[str, Any]:
    errors: List[str] = []
    warnings: List[str] = []

    try:
        urdf = _parse_urdf(urdf_path)
    except Exception as exc:
        return {"passed": False, "errors": [f"Failed to parse URDF {urdf_path}: {exc}"], "warnings": []}

    try:
        mjcf = _parse_mjcf(mjcf_path)
    except Exception as exc:
        return {"passed": False, "errors": [f"Failed to parse MJCF {mjcf_path}: {exc}"], "warnings": []}

    matched_joints = sorted(set(urdf["joints"]) & set(mjcf["joints"]))
    if not matched_joints:
        errors.append("Zero matching joint names between URDF and MJCF (fail-closed against unrelated models)")

    joint_drifts: List[Dict[str, Any]] = []
    for jn in matched_joints:
        uj = urdf["joints"][jn]
        mj = mjcf["joints"][jn]
        if "range" in uj and "range" in mj:
            lo_err = abs(uj["range"][0] - mj["range"][0])
            hi_err = abs(uj["range"][1] - mj["range"][1])
            if lo_err > limit_tol_rad or hi_err > limit_tol_rad:
                joint_drifts.append({"joint": jn, "urdf_range": uj["range"], "mjcf_range": mj["range"]})
                errors.append(
                    f"Joint limit drift on '{jn}': URDF={uj['range']} vs MJCF={mj['range']} "
                    f"(delta={max(lo_err, hi_err):.4f} rad > {limit_tol_rad}; see unitree_mujoco#136)"
                )
        if "axis" in uj and "axis" in mj:
            nu, nm = _vec_norm(uj["axis"]), _vec_norm(mj["axis"])
            if nu > 0 and nm > 0:
                dot = sum(a * b for a, b in zip(uj["axis"], mj["axis"])) / (nu * nm)
                if dot < 0.999:
                    errors.append(
                        f"Joint axis mismatch on '{jn}': URDF={uj['axis']} vs MJCF={mj['axis']} (cos={dot:.4f})"
                    )

    # Check sensor/mount extrinsics (e.g., mid360_joint)
    extrinsic_drifts: List[Dict[str, Any]] = []
    for jn, uj in urdf["joints"].items():
        if "xyz" not in uj:
            continue
        target_pos = None
        if jn in mjcf["positions"]:
            target_pos = mjcf["positions"][jn]
        elif jn in mjcf["joints"] and "xyz" in mjcf["joints"][jn]:
            target_pos = mjcf["joints"][jn]["xyz"]
        if target_pos is not None:
            dist = math.sqrt(sum((a - b) ** 2 for a, b in zip(uj["xyz"], target_pos)))
            if dist > pos_tol_m:
                extrinsic_drifts.append(
                    {"name": jn, "urdf_xyz": uj["xyz"], "mjcf_xyz": target_pos, "delta_m": round(dist, 5)}
                )
                errors.append(
                    f"Sensor/mount origin drift on '{jn}': URDF={uj['xyz']} vs MJCF={target_pos} "
                    f"(delta={dist:.4f} m > {pos_tol_m} m; see xr_teleoperate#341)"
                )

    # Check body & total mass drift (unitree_mujoco#134)
    aliases = {k.strip(): v.strip() for k, v in (body_aliases or {}).items() if k.strip() and v.strip()}
    raw_urdf_masses: Dict[str, float] = {}
    for lname, lmass in urdf["masses"].items():
        mapped = aliases.get(lname, lname)
        raw_urdf_masses[mapped] = raw_urdf_masses.get(mapped, 0.0) + lmass
    mapped_fixed_parents = {aliases.get(c, c): aliases.get(p, p) for c, p in urdf.get("fixed_parents", {}).items()}
    urdf_masses = _fold_urdf_fixed_masses(raw_urdf_masses, mapped_fixed_parents, mjcf["masses"])
    matched_bodies = sorted(set(urdf_masses) & set(mjcf["masses"]))
    mass_scale = 1.0
    if allow_uniform_mass_scale and matched_bodies:
        ratios = [mjcf["masses"][bn] / urdf_masses[bn] for bn in matched_bodies if urdf_masses[bn] > 0]
        if ratios:
            mass_scale = float(statistics.median(ratios))
        if abs(mass_scale - 1.0) * 100.0 > mass_tol_pct:
            warnings.append(
                f"Uniform body mass scale factor {mass_scale:.6f} ({(mass_scale - 1.0) * 100.0:+.2f}%) "
                f"applied relative to URDF; per-body checks validate ratio consistency within {mass_tol_pct}% "
                f"while total mass stays within {mass_tol_pct}%."
            )

    mass_drifts: List[Dict[str, Any]] = []
    for bn in matched_bodies:
        um, mm = urdf_masses[bn], mjcf["masses"][bn]
        expected_mm = um * mass_scale
        if expected_mm > 0:
            pct = abs(expected_mm - mm) / expected_mm * 100.0
            if pct > mass_tol_pct:
                mass_drifts.append({"body": bn, "urdf_kg": um, "mjcf_kg": mm, "delta_pct": round(pct, 2)})
                scale_note = f", scaled={expected_mm:.3f} kg" if allow_uniform_mass_scale and mass_scale != 1.0 else ""
                errors.append(
                    f"Body mass drift on '{bn}': URDF={um:.3f} kg{scale_note} vs MJCF={mm:.3f} kg "
                    f"({pct:.2f}% > {mass_tol_pct}%; see unitree_mujoco#134)"
                )

    u_total = sum(urdf_masses.values())
    m_total = sum(mjcf["masses"].values())
    total_mass_pct = abs(u_total - m_total) / u_total * 100.0 if u_total > 0 else 0.0
    if u_total > 0 and total_mass_pct > mass_tol_pct:
        errors.append(
            f"Total robot mass drift: URDF={u_total:.3f} kg vs MJCF={m_total:.3f} kg "
            f"({total_mass_pct:.2f}% > {mass_tol_pct}%)"
        )

    # Optional deploy.yaml waist action_scale & ankle/joint default_joint_pos audit (unitree_rl_mjlab#32/#68)
    if deploy_yaml_path is not None:
        try:
            dep = _parse_simple_deploy_yaml(deploy_yaml_path)
        except Exception as exc:
            errors.append(f"Failed to parse deploy.yaml {deploy_yaml_path}: {exc}")
            dep = {}

        jnames = dep.get("joint_names") if isinstance(dep.get("joint_names"), list) else []
        scales = dep.get("action_scale")
        defaults = dep.get("default_joint_pos") if isinstance(dep.get("default_joint_pos"), list) else []

        if "waist_action_scale" in dep and isinstance(dep["waist_action_scale"], (int, float)):
            if float(dep["waist_action_scale"]) > max_waist_action_scale + 1e-9:
                errors.append(
                    f"deploy.yaml waist_action_scale={dep['waist_action_scale']} exceeds safe bound "
                    f"{max_waist_action_scale} (see unitree_rl_mjlab#32/#68 0.35 vs 0.55 drift)"
                )

        if jnames and isinstance(scales, list) and len(scales) == len(jnames):
            for jn, sc in zip(jnames, scales):
                if (
                    "waist" in str(jn).lower()
                    and isinstance(sc, (int, float))
                    and float(sc) > max_waist_action_scale + 1e-9
                ):
                    errors.append(
                        f"deploy.yaml action_scale[{jn}]={sc} exceeds max_waist_action_scale={max_waist_action_scale} "
                        "(see unitree_rl_mjlab#32/#68)"
                    )

        if jnames and defaults and len(defaults) == len(jnames):
            for jn, dpos in zip(jnames, defaults):
                jn_s = str(jn)
                if jn_s in urdf["joints"] and "range" in urdf["joints"][jn_s]:
                    lo, hi = urdf["joints"][jn_s]["range"]
                    if float(dpos) < lo or float(dpos) > hi:
                        errors.append(
                            f"deploy.yaml default_joint_pos[{jn_s}]={dpos} outside URDF limits [{lo}, {hi}] "
                            "(see unitree_rl_mjlab#32/#68)"
                        )

    return {
        "urdf_file": str(urdf_path),
        "mjcf_file": str(mjcf_path),
        "deploy_yaml_file": str(deploy_yaml_path) if deploy_yaml_path else None,
        "matched_joints_count": len(matched_joints),
        "matched_bodies_count": len(matched_bodies),
        "urdf_total_mass_kg": round(u_total, 4),
        "mjcf_total_mass_kg": round(m_total, 4),
        "uniform_mass_scale": round(mass_scale, 6),
        "joint_drifts": joint_drifts,
        "extrinsic_drifts": extrinsic_drifts,
        "mass_drifts": mass_drifts,
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Read-only, fail-closed Unitree URDF vs. MuJoCo MJCF & deploy.yaml drift auditor."
    )
    parser.add_argument("--urdf", required=True, help="Path to Unitree robot URDF file")
    parser.add_argument("--mjcf", required=True, help="Path to MuJoCo MJCF XML file")
    parser.add_argument("--deploy-yaml", help="Optional path to deploy.yaml for waist scale & default pos limit audit")
    parser.add_argument(
        "--limit-tol-rad", type=float, default=0.02, help="Joint limit tolerance in rad (default: 0.02)"
    )
    parser.add_argument(
        "--pos-tol-m", type=float, default=0.005, help="Origin/extrinsics tolerance in meters (default: 0.005)"
    )
    parser.add_argument("--mass-tol-pct", type=float, default=2.0, help="Mass tolerance percent (default: 2.0)")
    parser.add_argument(
        "--max-waist-scale", type=float, default=0.35, help="Max allowed waist action_scale (default: 0.35)"
    )
    parser.add_argument(
        "--allow-uniform-mass-scale",
        action="store_true",
        help=(
            "Check per-body mass ratios relative to the median uniform MJCF/URDF scale factor while still "
            "enforcing --mass-tol-pct on total mass and on every body ratio"
        ),
    )
    parser.add_argument(
        "--body-alias",
        action="append",
        default=[],
        metavar="URDF_LINK=MJCF_BODY",
        help="Map a renamed URDF link to its MJCF body name (repeatable, e.g. pelvis_link=pelvis)",
    )
    args = parser.parse_args(list(argv) if argv is not None else None)

    body_aliases: Dict[str, str] = {}
    for item in args.body_alias:
        if "=" not in item:
            parser.error(f"Invalid --body-alias '{item}'; expected URDF_LINK=MJCF_BODY")
        src, dst = (part.strip() for part in item.split("=", 1))
        if not src or not dst:
            parser.error(f"Invalid --body-alias '{item}'; expected URDF_LINK=MJCF_BODY")
        body_aliases[src] = dst

    res = audit_drift(
        Path(args.urdf),
        Path(args.mjcf),
        deploy_yaml_path=Path(args.deploy_yaml) if args.deploy_yaml else None,
        limit_tol_rad=args.limit_tol_rad,
        pos_tol_m=args.pos_tol_m,
        mass_tol_pct=args.mass_tol_pct,
        max_waist_action_scale=args.max_waist_scale,
        allow_uniform_mass_scale=args.allow_uniform_mass_scale,
        body_aliases=body_aliases or None,
    )
    print(json.dumps(res, indent=2))
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
