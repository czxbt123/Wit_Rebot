from __future__ import annotations

import mujoco
import numpy as np
import pytest
import yaml

from WIT_mujoco.wit_mujoco.cli import build_parser
from WIT_mujoco.wit_mujoco.control import PoseHoldController
from WIT_mujoco.wit_mujoco.registry import (
    available_products,
    load_model,
    load_product,
    missing_required_joints,
)


EXPECTED_MODELS = (
    ("dm_rebot_v1", "colored"),
    ("dm_rebot_v1", "stl"),
    ("dm_rebot_v1", "kinematic"),
    ("dm_rebot_v1", "simple"),
    ("panthera_ht_rebot_v1", "scene"),
)


def test_products_are_explicitly_separated() -> None:
    assert available_products() == ("panthera_ht_rebot_v1", "dm_rebot_v1")
    assert load_product("dm_rebot_v1").display_name == "机械臂（达妙电机版本）"
    assert load_product("panthera_ht_rebot_v1").display_name == "机械臂（Panthera-HT 版本）"


def test_backend_never_claims_direct_hardware_access() -> None:
    declaration = yaml.safe_load(
        (load_product("dm_rebot_v1").models["simple"].path.parents[2] / "platform/Wit_Rebot_MuJoCo.yaml")
        .read_text(encoding="utf-8")
    )
    assert declaration["direct_hardware_access"] is False
    assert declaration["supported_products"] == ["panthera_ht_rebot_v1", "dm_rebot_v1"]


def test_both_products_use_the_same_workcell_source_and_geometry() -> None:
    dm_product, _, dm_model = load_model("dm_rebot_v1")
    wit_product, _, wit_model = load_model("panthera_ht_rebot_v1")
    assert dm_product.environment_path == wit_product.environment_path
    assert dm_product.environment_path is not None
    assert dm_product.environment_path.name == "wit_workcell.xml"
    assert dm_model.vis.quality.shadowsize == 2048
    assert wit_model.vis.quality.shadowsize == 2048
    assert not np.any(dm_model.light_castshadow)
    assert not np.any(wit_model.light_castshadow)

    for body_name in ("task_table", "red_cube", "blue_block", "yellow_cylinder", "ik_target"):
        dm_id = mujoco.mj_name2id(dm_model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        wit_id = mujoco.mj_name2id(wit_model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        assert dm_id >= 0 and wit_id >= 0
        np.testing.assert_allclose(dm_model.body_pos[dm_id], wit_model.body_pos[wit_id])

    dm_floor = mujoco.mj_name2id(dm_model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    wit_floor = mujoco.mj_name2id(wit_model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    np.testing.assert_allclose(dm_model.geom_size[dm_floor], wit_model.geom_size[wit_floor])


def test_viewer_uses_performance_defaults() -> None:
    args = build_parser().parse_args(
        ["run", "--product", "panthera_ht_rebot_v1", "--viewer"]
    )
    assert args.viewer_fps == 60.0
    assert args.show_collision is False
    assert args.passive is False
    assert args.seconds is None


def test_control_server_accepts_explicit_viewer_and_headless_modes() -> None:
    parser = build_parser()
    default = parser.parse_args(["serve", "--product", "dm_rebot_v1"])
    explicit = parser.parse_args(
        ["serve", "--product", "dm_rebot_v1", "--viewer"]
    )
    headless = parser.parse_args(
        ["serve", "--product", "dm_rebot_v1", "--headless"]
    )

    assert default.viewer is True
    assert explicit.viewer is True
    assert headless.viewer is False


@pytest.mark.parametrize(("product_id", "model_name"), EXPECTED_MODELS)
def test_default_controller_holds_initial_arm_pose(product_id: str, model_name: str) -> None:
    product, _, model = load_model(product_id, model_name)
    data = mujoco.MjData(model)
    controller = PoseHoldController(product, model, data)
    initial = controller.target_qpos.copy()

    for _ in range(round(1.0 / model.opt.timestep)):
        controller.apply(data)
        mujoco.mj_step(model, data)

    final = np.array([data.qpos[joint.qpos_id] for joint in controller.joints])
    assert np.max(np.abs(final - initial)) < 1e-5


@pytest.mark.parametrize(("product_id", "model_name"), EXPECTED_MODELS)
def test_every_registered_model_loads_and_steps(product_id: str, model_name: str) -> None:
    product, _, model = load_model(product_id, model_name)
    assert not missing_required_joints(product, model)

    data = mujoco.MjData(model)
    for _ in range(20):
        mujoco.mj_step(model, data)

    assert np.isfinite(data.qpos).all()
    assert np.isfinite(data.qvel).all()
