"""Head skills are UNITE brains: the head-skill packer speaks exactly the contract's interface (R6-R8, R12).

``behaviours/head_skills.UniteLayout`` (training env, robot runtime) is compared, state for state, against
``execution/role_interface.RoleObs`` -- the reference builder proven against the UNITE goldens in
``test_role_interface.py``. If they agree, a head-skill brain trained here reads the same 131 floats in every UNITE app.
Needs the full contract (PoPunkouterSoftware/docs/unite); skipped on a lock-only clone.
"""

import numpy as np
import pytest

from robotcontrol.behaviours import head_skills as hs
from robotcontrol.configs import contract as C
from robotcontrol.configs.joint_map import JointMap
from robotcontrol.execution.role_interface import RoleObs
from robotcontrol.interfaces.base_interface import LowStateData

pytestmark = pytest.mark.integration  # MuJoCo, physics, an HTTP server or subprocesses

if not C.load().has_full:
    pytest.skip("needs the full UNITE contract (PoPunkouterSoftware/docs/unite)", allow_module_level=True)


def _quat(rng):
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


def check_layout_comes_from_the_contract():
    c = C.load()
    u = hs.UniteLayout.from_contract()
    assert (u.n_obs, u.n_action) == (c.n_obs, c.n_action)
    assert u.interface_sha256 == c.hashes["interface_sha256"]
    assert u.roles == list(c.roles)
    assert u.role_of(hs.HEAD_PITCH) == u.roles.index("head_pitch")
    assert u.role_of(hs.HEAD_YAW) == u.roles.index("head_yaw")


def check_pack_matches_role_interface_reference():
    jm = JointMap.load()
    c = C.load()
    u = hs.UniteLayout.from_contract()
    ref = RoleObs(c.full, {n: i for i, n in enumerate(jm.names)})
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = rng.uniform(-0.5, 0.5, jm.num_joints)
        dq = rng.uniform(-3, 3, jm.num_joints)
        prev = rng.uniform(-2, 2, u.n_action)
        quat = _quat(rng)
        gyro = rng.normal(size=3)
        st = LowStateData(q=q, dq=dq, tau=np.zeros_like(q), imu_quat=quat, gyro=gyro, accel=np.zeros(3), timestamp=0.0)
        want = ref.build(st, prev, command=np.zeros(3)).copy()
        from robotcontrol.interfaces.base_interface import projected_gravity_from_quat

        q_role, dq_role = u.from_joint_map(jm.names, q[None], dq[None])
        got = u.pack(q_role, dq_role, prev[None], gyro[None], projected_gravity_from_quat(quat)[None])[0]
        np.testing.assert_allclose(got, want, atol=1e-6)


def check_env_projected_gravity_matches_runtime():
    from robotcontrol.interfaces.base_interface import projected_gravity_from_quat

    pytest.importorskip("mujoco")
    from robotcontrol.training.head_skill_env import _projected_gravity

    rng = np.random.default_rng(1)
    qs = np.stack([_quat(rng) for _ in range(16)])
    np.testing.assert_allclose(
        _projected_gravity(qs), np.stack([projected_gravity_from_quat(q) for q in qs]), atol=1e-9
    )


def check_layout_round_trips_through_deploy_table():
    u = hs.UniteLayout.from_contract()
    v = hs.UniteLayout(u.table)  # what the robot reads from deploy.yaml / deploy.json
    rng = np.random.default_rng(2)
    q, dq, a = rng.normal(size=(3, 4, u.n_action))
    np.testing.assert_array_equal(u.pack(q, dq, a), v.pack(q, dq, a))


def check_a_v2_onehot_table_is_refused():
    """UNITE v3 replaced morphology_onehot with morphology_desc: a v1/v2 brain's table must not load."""
    t = dict(hs.UniteLayout.from_contract().table)
    slots = dict(t["slots"])
    slots["morphology_onehot"] = slots.pop("morphology_desc")
    with pytest.raises(ValueError, match="morphology_onehot"):
        hs.UniteLayout({**t, "slots": slots, "morphology_id": 5, "onehot_size": 8})


def check_only_command_free_skills_train_as_unite():
    assert hs.unite_why_not("hold_centre") == ""
    for sid in ("look_at", "nod_yes", "shake_no", "glance_around"):
        assert hs.unite_why_not(sid)


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_unite_head_skill(checks):
    """UNITE head-skill layout, packing, gravity parity and which skills train as UNITE."""
    checks(
        check_layout_comes_from_the_contract,
        check_pack_matches_role_interface_reference,
        check_env_projected_gravity_matches_runtime,
        check_layout_round_trips_through_deploy_table,
        check_a_v2_onehot_table_is_refused,
        check_only_command_free_skills_train_as_unite,
    )
