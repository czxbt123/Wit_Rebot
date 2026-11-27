from __future__ import annotations

from WIT_ros2.wit_ros2.registry import (
    available_products,
    load_product,
    validate_common_workspace,
    validate_product,
)


def test_products_are_separated() -> None:
    assert available_products() == ("panthera_ht_rebot_v1", "dm_rebot_v1")
    dm = load_product("dm_rebot_v1")
    wit = load_product("panthera_ht_rebot_v1")
    assert dm.workspace != wit.workspace
    assert set(dm.packages).isdisjoint(wit.packages)


def test_common_workspace_contains_only_registered_shared_bridge() -> None:
    assert not validate_common_workspace()


def test_dm_workspace_registry() -> None:
    product = load_product("dm_rebot_v1")
    assert product.display_name == "ReBot机械臂（达妙电机版本）"
    assert product.robot_platform == "ReBot机械臂"
    assert product.motor_vendor == "达妙"
    assert len(product.packages) == 4
    assert not validate_product(product)


def test_wit_workspace_registry() -> None:
    product = load_product("panthera_ht_rebot_v1")
    assert product.display_name == "ReBot机械臂（Panthera-HT 版本）"
    assert product.robot_platform == "ReBot机械臂"
    assert product.motor_vendor == "Panthera-HT"
    assert len(product.packages) == 3
    assert not validate_product(product)


def test_products_expose_same_entrypoint_interface() -> None:
    dm = load_product("dm_rebot_v1")
    wit = load_product("panthera_ht_rebot_v1")
    assert set(dm.entrypoints) == set(wit.entrypoints) == {
        "display",
        "fake",
        "runtime",
        "moveit",
    }
