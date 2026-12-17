from wit_pinocchio.kinematics import robot_model


def test_atomic_config_replacement_invalidates_cache(tmp_path, monkeypatch):
    path = tmp_path / "product.yaml"
    path.write_text("robot_model: first\ndescription: {}\n")
    monkeypatch.setenv("WIT_ROBOT_PROFILE", str(path))
    clone = robot_model.get_robot_profile()
    clone["description"]["modified"] = True
    assert not robot_model.get_robot_profile()["description"]
    replacement = tmp_path / "new"
    replacement.write_text("robot_model: other\ndescription: {}\n")
    replacement.replace(path)
    assert robot_model.get_robot_profile()["robot_model"] == "other"
