import numpy as np

from wit_isaac_sim.control_client import minimum_jerk_samples, velocity_limited_duration
from wit_isaac_sim.kinematics import SerialKinematics
from wit_isaac_sim.receiver import gripper_joint_targets, logical_gripper_position
from wit_isaac_sim.registry import load_product


def test_gripper_linkage_round_trip() -> None:
    signs = np.asarray((-1.0, 1.0))
    targets = gripper_joint_targets(0.02, 0.041, signs)
    np.testing.assert_allclose(targets, (-0.02, 0.02))
    assert logical_gripper_position(targets, 0.041, signs) == 0.02
    np.testing.assert_allclose(gripper_joint_targets(1.0, 0.041, signs), (-0.041, 0.041))


def test_minimum_jerk_has_exact_endpoints_and_velocity_limited_duration() -> None:
    start = np.zeros(6)
    goal = np.ones(6)
    samples = minimum_jerk_samples(start, goal, 2.0, 10.0)
    np.testing.assert_allclose(samples[0][1], start)
    np.testing.assert_allclose(samples[-1][1], goal)
    assert len(samples) == 21
    assert velocity_limited_duration(start, goal, np.ones(6)) == 1.875


def test_canonical_urdf_fk_jacobian_and_ik() -> None:
    spec = load_product("wit_rebot_ht_v1")
    model = SerialKinematics(spec.urdf_path, spec.joint_names, spec.end_effector_frame)
    # Panthera-HT's canonical J2/J3 model range is positive.
    target_q = np.asarray((0.15, 0.35, 0.30, 0.10, -0.12, 0.20))
    target = model.forward(target_q)
    jacobian = model.jacobian(target_q)
    assert jacobian.shape == (6, 6)
    result = model.inverse(target, target_q + 0.02, tolerance=1e-5)
    assert result.success
    np.testing.assert_allclose(model.forward(result.positions), target, atol=2e-5)


def test_every_product_uses_a_complete_six_joint_urdf_chain() -> None:
    for product_id in ("wit_rebot_ht_v1", "dm_rebot_v1"):
        spec = load_product(product_id)
        model = SerialKinematics(spec.urdf_path, spec.joint_names, spec.end_effector_frame)
        assert model.jacobian(np.zeros(6)).shape == (6, 6)
