"""Host scene for training: the contract's creature, mounted per R2/R3, on real-Earth terrain (R35/R37).

The creature is *included* from ``PoPunkouterSoftware/docs/unite`` by path, never copied (R26/R27). The host
supplies the compiler line, the contract's solver ``option`` (R15/R19), a keyframe built from the contract
defaults, and a heightfield named ``floor`` laid out as a grid of patches:

* ``flat``   - 0 m relief
* ``slope``  - a pyramid whose faces rise at up to ``slope_max_deg``
* ``rough``  - uniform random relief up to ``rough_max_m``

Each world is spawned on one patch, so a single model trains on every terrain the envelope demands. The
height grid is also returned so the env can look up the ground under the pelvis and the feet.

The GPU env (``env.UniteEnv``) uses ``build_plane_model`` instead: the floor is a plane on a mocap body tilted per
world and the roughness a field of low boxes on a second mocap body, because MuJoCo Warp's heightfield collision is
much slower and does not match CPU MuJoCo on slopes. The heightfield builder stays for CPU tools.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

import numpy as np

UNITE = Path(__file__).resolve().parents[4] / "PoPunkouterSoftware" / "docs" / "unite"
ENVELOPE_PATH = UNITE / "training-envelope.json"

INTEGRATORS = {0: "Euler", 1: "RK4", 2: "implicit", 3: "implicitfast"}
CONES = {0: "pyramidal", 1: "elliptic"}
SOLVERS = {0: "PGS", 1: "CG", 2: "Newton"}
JACOBIANS = {0: "dense", 1: "sparse", 2: "auto"}


def creature_dir(creature: str) -> Path:
    d = UNITE / "creatures" / creature
    if not (d / "contract.json").is_file():
        # R28: stop and report, never invent a contract.
        raise SystemExit(f"no UNITE contract for {creature!r} at {d}; stop and report the gap (R28)")
    return d


def load_contract(creature: str) -> dict:
    """The full contract, through ``configs/contract.py`` so the lock's hashes are verified first (R1, R26).

    ``contract.load`` raises ``ContractMismatch`` on a stale lock: a training run never starts against a
    contract this repo did not pin.
    """
    from robotcontrol.configs import contract as C

    creature_dir(creature)
    c = C.load(creature)
    if not c.has_full:
        raise SystemExit("training needs the full contract; PoPunkouterSoftware/docs/unite is not on disk")
    return c.full


def load_envelope() -> dict:
    return json.loads(ENVELOPE_PATH.read_text(encoding="utf-8"))


@dataclass
class TerrainSpec:
    """A square grid of ``n x n`` patches, each ``patch_m`` wide."""

    n: int = 8
    patch_m: float = 5.0
    cells_per_patch: int = 32
    slope_max_deg: float = 8.0
    rough_max_m: float = 0.03
    p_flat: float = 0.3
    p_slope: float = 0.35  # the rest is rough
    # a slope / rough patch draws its amplitude in [lo_frac, 1] x the envelope maximum; raise lo_frac to train
    # nearer the 10-corner eval's extremes (8 deg, 3 cm) without narrowing the R37 ranges the card reports
    slope_lo_frac: float = 0.25
    rough_lo_frac: float = 0.3
    seed: int = 0
    # force every patch to one kind (evaluation corners): "flat" | "slope" | "rough" | None
    only: Optional[str] = None

    @property
    def size_m(self) -> float:
        return self.n * self.patch_m

    @property
    def cells(self) -> int:
        return self.n * self.cells_per_patch


def build_heights(spec: TerrainSpec):
    """(heights[cells, cells] in metres, kinds[n, n] in {0 flat, 1 slope, 2 rough}, params[n, n])."""
    rng = np.random.default_rng(spec.seed)
    c = spec.cells_per_patch
    h = np.zeros((spec.cells, spec.cells), dtype=np.float64)
    kinds = np.zeros((spec.n, spec.n), dtype=np.int64)
    params = np.zeros((spec.n, spec.n), dtype=np.float64)
    # cell centres inside one patch, in metres from the patch centre
    u = (np.arange(c) + 0.5) / c * spec.patch_m - 0.5 * spec.patch_m
    ux, uy = np.meshgrid(u, u, indexing="ij")
    half = 0.5 * spec.patch_m
    for i in range(spec.n):
        for j in range(spec.n):
            if spec.only is not None:
                kind = {"flat": 0, "slope": 1, "rough": 2}[spec.only]
            else:
                r = rng.random()
                kind = 0 if r < spec.p_flat else (1 if r < spec.p_flat + spec.p_slope else 2)
            block = np.zeros((c, c))
            if kind == 1:
                deg = spec.slope_max_deg if spec.only else rng.uniform(0.25, 1.0) * spec.slope_max_deg
                grad = math.tan(math.radians(deg))
                # pyramid: height rises toward the centre on all four faces at the same gradient
                block = grad * (half - np.maximum(np.abs(ux), np.abs(uy)))
                params[i, j] = deg
            elif kind == 2:
                amp = spec.rough_max_m if spec.only else rng.uniform(0.3, 1.0) * spec.rough_max_m
                block = rng.uniform(0.0, amp, size=(c, c))
                params[i, j] = amp
            kinds[i, j] = kind
            h[i * c : (i + 1) * c, j * c : (j + 1) * c] = block
    return h, kinds, params


def host_xml(contract: dict, creature: str, spec: TerrainSpec, z_max: float) -> str:
    """The host scene. hfield ``size`` = (half-x, half-y, z-top, base thickness)."""
    opt = contract["physics"]["option"]
    gravity = " ".join(f"{g:g}" for g in opt["gravity"])
    option = (
        f'<option timestep="{opt["timestep"]:g}" integrator="{INTEGRATORS[int(opt["integrator"])]}" '
        f'cone="{CONES[int(opt["cone"])]}" solver="{SOLVERS[int(opt["solver"])]}" '
        f'jacobian="{JACOBIANS[int(opt["jacobian"])]}" iterations="{int(opt["iterations"])}" '
        f'ls_iterations="{int(opt["ls_iterations"])}" impratio="{opt["impratio"]:g}" '
        f'tolerance="{opt["tolerance"]:g}" gravity="{gravity}"/>'
    )
    key = keyframe_qpos(contract)
    half = 0.5 * spec.size_m
    creature_xml = (creature_dir(creature) / "creature.xml").as_posix()
    return f"""<mujoco model="unite_train_{creature}">
  <compiler angle="radian" autolimits="true"/>
  <include file="{creature_xml}"/>
  {option}
  <asset>
    <hfield name="terrain" nrow="{spec.cells}" ncol="{spec.cells}" size="{half:g} {half:g} {max(z_max, 1e-3):g} 0.5"/>
  </asset>
  <worldbody>
    <geom name="floor" type="hfield" hfield="terrain" priority="1" friction="1 0.005 0.0001" condim="3"
      contype="1" conaffinity="0"/>
  </worldbody>
  <keyframe>
    <key name="home" qpos="{" ".join(f"{q:.6g}" for q in key)}"/>
  </keyframe>
</mujoco>
"""


def keyframe_qpos(contract: dict) -> List[float]:
    """Free joint at the contract's root height, every joint at its contract default."""
    joints = {j["name"]: j for j in contract["morphology"]["joints"]}
    names = contract["morphology"]["qpos_names"]
    q: List[float] = []
    root = contract["morphology"]["bodies"][contract["morphology"]["root_body"]]
    root_z = float(root["pos"][2])
    for n in names:
        if n.endswith("[0]") or n.endswith("[1]"):
            q.append(0.0)
        elif n.endswith("[2]"):
            q.append(root_z)
        elif n.endswith("[3]"):
            q.append(1.0)
        elif n.endswith("[4]") or n.endswith("[5]") or n.endswith("[6]"):
            q.append(0.0)
        else:
            q.append(float(joints[n].get("default") or 0.0))
    return q


N_BUMPS = 48  # low boxes in the roughness field
BUMP_FIELD_M = 4.0  # they cover +-4 m around the spawn point (a standing skill stays within ~1 m of it)


def plane_host_xml(contract: dict, creature: str, spec: TerrainSpec) -> str:
    """The GPU host scene: the floor is a plane on a mocap body (tilted per world for slopes) and the roughness a field
    of low boxes on a second mocap body (sunk per world so 0..rough_max stands proud). MuJoCo Warp's heightfield
    collision is ~8x slower than primitive contacts and does not reproduce CPU MuJoCo on sloped heightfields, so every
    floor contact here is plane/box vs capsule, which MuJoCo Warp computes exactly as CPU MuJoCo does."""
    opt = contract["physics"]["option"]
    gravity = " ".join(f"{g:g}" for g in opt["gravity"])
    option = (
        f'<option timestep="{opt["timestep"]:g}" integrator="{INTEGRATORS[int(opt["integrator"])]}" '
        f'cone="{CONES[int(opt["cone"])]}" solver="{SOLVERS[int(opt["solver"])]}" '
        f'jacobian="{JACOBIANS[int(opt["jacobian"])]}" iterations="{int(opt["iterations"])}" '
        f'ls_iterations="{int(opt["ls_iterations"])}" impratio="{opt["impratio"]:g}" '
        f'tolerance="{opt["tolerance"]:g}" gravity="{gravity}"/>'
    )
    key = keyframe_qpos(contract)
    # priority 2 > the creature's 1: floor contacts use the floor's condim 3 (envelope world_limits.condim = [3])
    contact = 'priority="2" friction="1 0.005 0.0001" condim="3" contype="1" conaffinity="0"'
    rng = np.random.default_rng(spec.seed)
    hz = 0.5 * spec.rough_max_m
    bumps = []
    for k in range(N_BUMPS):
        x, y = rng.uniform(-BUMP_FIELD_M, BUMP_FIELD_M, 2)
        a = rng.uniform(0.0, math.pi)
        bumps.append(
            f'      <geom name="floor_bump_{k}" type="box" pos="{x:.4f} {y:.4f} {hz:g}" '
            f'size="{rng.uniform(0.05, 0.6):.4f} {rng.uniform(0.02, 0.15):.4f} {hz:g}" '
            f'quat="{math.cos(a / 2):.6f} 0 0 {math.sin(a / 2):.6f}" {contact}/>'
        )
    creature_xml = (creature_dir(creature) / "creature.xml").as_posix()
    nl = "\n"
    return f"""<mujoco model="unite_train_{creature}">
  <compiler angle="radian" autolimits="true"/>
  <include file="{creature_xml}"/>
  {option}
  <worldbody>
    <body name="terrain_plane" mocap="true">
      <geom name="floor" type="plane" size="0 0 0.05" {contact}/>
    </body>
    <body name="terrain_rough" mocap="true">
{nl.join(bumps)}
    </body>
  </worldbody>
  <keyframe>
    <key name="home" qpos="{" ".join(f"{q:.6g}" for q in key)}" mpos="0 0 0 0 0 -1" mquat="1 0 0 0 1 0 0 0"/>
  </keyframe>
</mujoco>
"""


def build_plane_model(creature: str, spec: TerrainSpec, out_dir: Path):
    """Compile the GPU host scene (plane + bump field on mocap bodies). Returns (mjModel, xml_path)."""
    import mujoco

    contract = load_contract(creature)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    xml_path = out_dir / "host_plane.xml"
    xml_path.write_text(plane_host_xml(contract, creature, spec), encoding="utf-8")
    return mujoco.MjModel.from_xml_path(str(xml_path)), xml_path


def build_model(creature: str, spec: TerrainSpec, out_dir: Path):
    """Compile the host scene. Returns (mjModel, heights, kinds, params, xml_path)."""
    import mujoco

    contract = load_contract(creature)
    heights, kinds, params = build_heights(spec)
    z_max = float(heights.max())
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    xml_path = out_dir / f"host_{spec.only or 'mixed'}.xml"
    xml_path.write_text(host_xml(contract, creature, spec, z_max), encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(xml_path))
    hid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_HFIELD, "terrain")
    # MuJoCo stores hfield data normalised to [0, 1] and scales by size[2]; row = y, col = x.
    norm = heights / max(z_max, 1e-3)
    m.hfield_data[m.hfield_adr[hid] : m.hfield_adr[hid] + norm.size] = norm.T.ravel()
    return m, heights, kinds, params, xml_path
