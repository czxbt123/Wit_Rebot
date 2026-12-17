from __future__ import annotations

import pytest

from WIT_commissioning.common.witd_launcher import active_profile
from WIT_ros2.wit_ros2.registry import (
    active_product_id,
    available_products,
    load_product,
    validate_common_workspace,
    validate_product,
    validate_simulation_workspace,
)


def test_active_profile_selects_the_ros_product() -> None:
    assert active_product_id() == "wit_rebot_ht_v1"


def test_products_are_separated() -> None:
    assert available_products() == ("wit_rebot_ht_v1", "dm_rebot_v1")
    dm = load_product("dm_rebot_v1")
    wit = load_product("wit_rebot_ht_v1")
    assert dm.workspace != wit.workspace
    assert set(dm.packages).isdisjoint(wit.packages)


def test_common_workspace_contains_only_registered_shared_bridge() -> None:
    assert not validate_common_workspace()
    assert not validate_simulation_workspace()


def test_dm_workspace_registry() -> None:
    product = load_product("dm_rebot_v1")
    assert product.display_name == "ReBot机械臂（达妙电机版本）"
    assert product.robot_platform == "ReBot机械臂"
    assert product.motor_vendor == "达妙"
    assert product.config_product == "DM_REBOT_V1"
    assert len(product.packages) == 3
    assert not validate_product(product)


def test_wit_workspace_registry() -> None:
    product = load_product("wit_rebot_ht_v1")
    assert product.display_name == "Wit_Rebot_HT"
    assert product.robot_platform == "ReBot机械臂"
    assert product.motor_vendor == "Panthera-HT"
    assert product.config_product == "WIT_REBOT_HT_V1"
    assert len(product.packages) == 3
    assert not validate_product(product)


def test_products_share_control_and_visualization_entrypoints() -> None:
    dm = load_product("dm_rebot_v1")
    wit = load_product("wit_rebot_ht_v1")
    shared = {
        "display",
        "fake",
        "runtime",
        "moveit",
        "gravity",
        "kinematics",
    }
    assert set(dm.entrypoints) == shared
    assert set(wit.entrypoints) == shared | {
        "demo",
        "gazebo",
        "mujoco",
        "mujoco_twin",
        "isaac",
    }


def test_demo_catalog_keeps_selected_numbers_and_legacy_names() -> None:
    from WIT_commissioning.common.moveit_demo import DEMOS, GRASP_DEMOS, demo_script

    product_id = "wit_rebot_ht_v1"
    assert set(DEMOS) == {product_id}
    assert tuple(DEMOS[product_id]) == (
        "10_Wit_rebot_cartesian_sine",
        "12_Wit_rebot_draw_heart",
        "13_Wit_rebot_draw_text",
        "14_Wit_rebot_pick_banana",
        "16_Wit_rebot_pick_banana_to_box",
        "17_Wit_rebot_graspnet_pick_banana",
        "18_Wit_rebot_graspnet_pick_banana_to_box",
    )
    for name, (target, _) in DEMOS[product_id].items():
        script = demo_script(product_id, name)
        assert script.is_file()
        assert demo_script(product_id, target) == script
        assert demo_script(product_id, name.replace("_Wit_rebot_", "_", 1)) == script
        if name not in GRASP_DEMOS:
            assert script.with_name("src").joinpath(f"{name}.cpp").is_file()

    with pytest.raises(ValueError):
        demo_script(product_id, "03_move_home")
    with pytest.raises(ValueError):
        demo_script("dm_rebot_v1", "10_Wit_rebot_cartesian_sine")


def test_ros_product_guard_rejects_a_mismatched_active_profile(monkeypatch) -> None:
    monkeypatch.setenv("WIT_EXPECTED_PRODUCT", "WIT_REBOT_HT_V1")
    assert active_profile()["product"] == "WIT_REBOT_HT_V1"

    monkeypatch.setenv("WIT_EXPECTED_PRODUCT", "DM_REBOT_V1")
    with pytest.raises(RuntimeError, match="active.yaml不一致"):
        active_profile()
