from wit_isaac_sim.registry import PACKAGE_ROOT, PRODUCT_IDS, load_product, validate_product


def test_products_share_one_environment_and_prim_path() -> None:
    specs = [load_product(product_id) for product_id in PRODUCT_IDS]
    assert {spec.environment_path for spec in specs} == {
        PACKAGE_ROOT / "config" / "common" / "workcell.yaml"
    }
    assert {spec.prim_path for spec in specs} == {"/World/Robot"}
    assert all(spec.joint_names == tuple(f"joint{i}" for i in range(1, 7)) for spec in specs)


def test_all_products_validate() -> None:
    for product_id in PRODUCT_IDS:
        assert validate_product(load_product(product_id)) == []


def test_product_specific_grippers() -> None:
    dm = load_product("dm_rebot_v1")
    wit = load_product("panthera_ht_rebot_v1")
    assert dm.gripper_joint_names == ("gripper_joint1", "gripper_joint2")
    assert dm.gripper_signs == (1.0, 1.0)
    assert wit.gripper_joint_names == ("gripper_L_joint", "gripper_R_joint")
    assert wit.gripper_signs == (-1.0, 1.0)
    assert wit.isaac_joint_signs == (1.0, -1.0, -1.0, 1.0, 1.0, 1.0)


def test_products_have_complete_physics_actuator_parameters() -> None:
    for product_id in PRODUCT_IDS:
        spec = load_product(product_id)
        assert len(spec.position_stiffness) == 6
        assert len(spec.position_damping) == 6
        assert len(spec.max_effort) == 6
        assert len(spec.max_velocity) == 6
        assert spec.urdf_path.is_file()
