from wit_isaac_sim.registry import PACKAGE_ROOT, PRODUCT_IDS, load_product, validate_product


def test_products_share_one_environment_and_prim_path() -> None:
    specs = [load_product(product_id) for product_id in PRODUCT_IDS]
    assert {spec.environment_path for spec in specs} == {
        PACKAGE_ROOT / "config" / "common" / "workcell.yaml"
    }
    assert {spec.prim_path for spec in specs} == {"/World/Robot"}
    assert {spec.workcell_asset_path for spec in specs} == {
        PACKAGE_ROOT / "assets" / "common" / "WIT_workcell.usda"
    }
    assert {spec.workcell_prim_path for spec in specs} == {"/World/Workcell"}
    assert {spec.preview_scene_path.name for spec in specs} == {
        "Wit_Rebot_HT_workcell.usda",
        "Wit_Rebot_DM_workcell.usda",
    }
    assert all(spec.joint_names == tuple(f"joint{i}" for i in range(1, 7)) for spec in specs)


def test_all_products_validate() -> None:
    for product_id in PRODUCT_IDS:
        assert validate_product(load_product(product_id)) == []


def test_product_specific_grippers() -> None:
    dm = load_product("dm_rebot_v1")
    wit = load_product("wit_rebot_ht_v1")
    assert dm.gripper_joint_names == ("gripper_joint1", "gripper_joint2")
    assert dm.gripper_signs == (1.0, 1.0)
    assert wit.gripper_joint_names == ("gripper_L_joint", "gripper_R_joint")
    assert wit.gripper_signs == (-1.0, 1.0)
    assert wit.isaac_joint_signs == (1.0, -1.0, -1.0, 1.0, 1.0, 1.0)
    assert wit.motor_bridge_port == 9767


def test_products_have_complete_physics_actuator_parameters() -> None:
    for product_id in PRODUCT_IDS:
        spec = load_product(product_id)
        assert len(spec.position_stiffness) == 6
        assert len(spec.position_damping) == 6
        assert len(spec.max_effort) == 6
        assert len(spec.max_velocity) == 6
        assert spec.urdf_path.is_file()
        assert 1 <= spec.motor_bridge_port <= 65535


def test_shared_workcell_contains_map_and_wit_brand_elements() -> None:
    text = (PACKAGE_ROOT / "assets" / "common" / "WIT_workcell.usda").read_text()
    assert 'def Xform "TaskTable"' in text
    assert 'def Xform "WitBrandWall"' in text
    assert 'def Mesh "LogoPanel"' in text
    assert 'def Cube "TaglineCover"' in text
    assert 'def Mesh "TableLogo"' in text
    assert 'token visibility = "invisible"' in text
    assert 'def Cube "MapZoneBlue"' in text
    assert 'def Cube "MapZoneYellow"' in text
    assert 'def Cube "MapZoneGreen"' in text
    assert "PhysicsCollisionAPI" in text
    # USD Cube defaults to a two-metre side; every authored primitive must
    # override that default so the declared scale is the real metric size.
    assert text.count("def Cube") == text.count("double size = 1")


def test_preview_scenes_compose_each_robot_with_the_shared_workcell() -> None:
    for product_id in PRODUCT_IDS:
        spec = load_product(product_id)
        text = spec.preview_scene_path.read_text()
        assert 'def Xform "World"' in text
        assert 'def Xform "Workcell"' in text
        assert "../common/WIT_workcell.usda" in text
        assert spec.asset_path.name in text
