"""The GPU training env speaks exactly the interface the runtime speaks (R8, R12).

The trainer's 131 floats are compared, state for state, against ``execution/role_interface.RoleObs`` -- the
builder ``PolicyRunner`` uses on the twin and the robot, itself proven against the UNITE goldens in
``test_role_interface.py``. The action map is compared against ``RoleActionMap``. If these two agree, a brain
trained here produces the same actions at deploy time from the same sensors; if they disagree, nothing
trained here is portable.

Needs the GPU training venv (``.venv-train``: torch+CUDA, mujoco_warp); skipped elsewhere.
"""

import math

import numpy as np
import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("mujoco_warp")
if not torch.cuda.is_available():
    pytest.skip("needs CUDA", allow_module_level=True)

from robotcontrol.configs import contract as C  # noqa: E402
from robotcontrol.configs.joint_map import JointMap  # noqa: E402
from robotcontrol.execution.role_interface import RoleActionMap, RoleObs  # noqa: E402
from robotcontrol.interfaces.base_interface import LowStateData  # noqa: E402
from robotcontrol.training.unite import scene as S  # noqa: E402
from robotcontrol.training.unite.env import EnvConfig, Randomisation, UniteEnv  # noqa: E402

pytestmark = pytest.mark.integration  # MuJoCo, physics, an HTTP server or subprocesses

N = 64


@pytest.fixture(scope="module")
def env(tmp_path_factory):
    cfg = EnvConfig(
        num_envs=N,
        seed=3,
        randomisation=Randomisation(),
        terrain=S.TerrainSpec(n=4),
        scene_dir=tmp_path_factory.mktemp("scene"),
    )
    e = UniteEnv(cfg)
    e.noise_on = False
    gen = torch.Generator(device="cuda").manual_seed(0)
    for _ in range(30):  # move away from the keyframe so every slot carries signal
        e.step(torch.randn(N, e.n_act, device="cuda", generator=gen) * 0.8)
    return e


def _state(e, i):
    q = e.qpos[i, e.qadr].double().cpu().numpy()
    dq = e.qvel[i, e.vadr].double().cpu().numpy()
    quat = e.qpos[i, e.free_q + 3 : e.free_q + 7].double().cpu().numpy()
    gyro = e.qvel[i, e.free_v + 3 : e.free_v + 6].double().cpu().numpy()
    return LowStateData(q=q, dq=dq, tau=np.zeros_like(q), imu_quat=quat, gyro=gyro, accel=np.zeros(3), timestamp=0.0)


def check_shape_comes_from_the_lock(env):
    c = C.load()
    assert (env.n_obs, env.n_act) == (c.n_obs, c.n_action)
    assert abs(env.control_dt - c.control_dt) < 1e-12 and env.decimation == c.decimation


def check_observation_matches_runtime_builder(env):
    c = C.load()
    ref = RoleObs(c.full, {n: k for k, n in enumerate(env.joint_names)})
    cmd = torch.tensor([[0.6, -0.2, 0.3]], device="cuda").repeat(N, 1)
    cmd[::4] = 0.0  # standing worlds: gait phase must be zero
    env.cmd = cmd
    obs = env.compute_obs().double().cpu().numpy()
    worst = 0.0
    for i in range(N):
        want = ref.build(
            _state(env, i), env.prev_action[i].double().cpu().numpy(), cmd[i].cpu().numpy(), t=float(env.time[i])
        )
        worst = max(worst, float(np.abs(obs[i] - want).max()))
    assert worst < 1e-5, f"trainer obs differs from the runtime builder by {worst}"


def check_action_map_matches_runtime(env):
    c = C.load()
    jm = JointMap.load()
    ref = RoleActionMap(c.full, jm)
    gen = torch.Generator(device="cuda").manual_seed(1)
    a = torch.randn(N, env.n_act, device="cuda", generator=gen) * 3.0
    ctrl = env.action_to_ctrl(a).double().cpu().numpy()
    order = [jm.names.index(n) for n in env.joint_names]
    act = env.act_of_joint.cpu().numpy()
    worst = 0.0
    for i in range(N):
        want = ref.targets(a[i].double().cpu().numpy())[order]
        worst = max(worst, float(np.abs(ctrl[i, act] - want).max()))
    assert worst < 1e-5, f"trainer targets differ from RoleActionMap by {worst}"


def check_randomisation_covers_the_envelope():
    env = S.load_envelope()
    have = Randomisation().as_card()
    for k, need in env["randomisation_min"].items():
        if k.startswith("_"):
            continue
        assert have[k][0] <= need[0] and have[k][1] >= need[1], f"{k}: {have[k]} does not cover {need}"


def check_latency_and_pushes_are_live(env):
    assert int(env.delay_sub.max()) >= 4  # 20-25 ms reached at 5 ms substeps
    assert not math.isnan(float(env.obs.sum()))


def check_terrain_plane_matches_the_simulated_floor(env):
    """Per-world terrain (plane + bump field on mocap bodies): the normal the env uses for the ground height and the
    fall rule is the plane MuJoCo collides with, slopes stay inside the envelope, and a slope corner is exact."""
    q = env.mocap_quat[:, env.plane_mocap]
    w, xyz = q[:, :1], q[:, 1:]
    z = torch.tensor([0.0, 0.0, 1.0], device="cuda").expand(N, 3)
    t = 2.0 * torch.cross(xyz, z, dim=-1)
    n_sim = z + w * t + torch.cross(xyz, t, dim=-1)
    assert torch.allclose(n_sim, env.normal, atol=1e-5)
    assert float(env.slope_deg.max()) <= 8.0 + 1e-4
    assert float(env.ground(torch.zeros(N, 2, device="cuda")).abs().max()) < 1e-6  # the plane passes the origin
    slope = S.TerrainSpec(only="slope", slope_max_deg=8.0)
    slope_env = UniteEnv(EnvConfig(num_envs=8, seed=1, terrain=slope, scene_dir=env.cfg.scene_dir))
    tilt = torch.rad2deg(torch.acos(slope_env.normal[:, 2]))
    assert torch.allclose(tilt, torch.full_like(tilt, 8.0), atol=1e-3)


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_unite_env(checks):
    """Batched UNITE env: shapes, observation/action parity, randomisation, latency, terrain."""
    checks(
        check_shape_comes_from_the_lock,
        check_observation_matches_runtime_builder,
        check_action_map_matches_runtime,
        check_randomisation_covers_the_envelope,
        check_latency_and_pushes_are_live,
        check_terrain_plane_matches_the_simulated_floor,
    )
