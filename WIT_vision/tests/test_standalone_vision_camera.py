"""Offline checks for the vision launchers and the live viewer's locked frame."""

from contextlib import nullcontext
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from WIT_commissioning.common import camera_selection
from WIT_vision.graspnet.tools import Wit_Rebot_infer as infer
from WIT_vision.yolo.tools import Wit_Rebot_detect as detect
from WIT_vision.yolo.tools import Wit_Rebot_live_viewer as viewer
from WIT_vision.yolo.tools import Wit_Rebot_observe_and_detect as observe
from wit_vision import camera
from wit_vision.camera.selection import selected_camera_paths
from wit_yolo.runtime import Detection


@pytest.fixture
def profile(monkeypatch, tmp_path):
    """Use a private accessories file and never probe an actual camera."""
    monkeypatch.delenv("WIT_CAMERA_ROOT", raising=False)
    accessories = tmp_path / "accessories.yaml"
    root = tmp_path / "vision"
    config = root / "test_camera/config/camera.yaml"
    config.parent.mkdir(parents=True)
    config.write_text("backend: fake\n")
    accessories.write_text(yaml.safe_dump({
        "camera": {"enabled": 1, "model": "test"},
        "camera_profiles": {"test": {"camera_directory": "test_camera"}},
    }))
    select = camera_selection.selected_ht_camera
    monkeypatch.setattr(camera_selection, "selected_ht_camera", lambda: select(accessories, root))
    monkeypatch.setattr(observe.pexpect, "spawn", lambda *a, **k: pytest.fail("arm access"))
    return accessories, config


def test_default_configs_follow_one_accessory(profile, capsys, monkeypatch):
    _, config = profile
    for module, name in ((detect, "yoloe"), (infer, "graspnet")):
        settings = yaml.safe_load((module.ROOT / f"config/{name}.yaml").read_text())
        actual, rgbd, color = selected_camera_paths(settings, base=module.ROOT)
        assert actual == config
        assert rgbd == config.parent.parent / "calibration/factory_rgbd.yaml"
        assert color == config.parent.parent / "calibration/intrinsics.yaml"
    monkeypatch.setattr(sys, "argv", ["observe", "--target-class", "banana", "--dry-run"])
    assert observe.main() == 0
    assert str(config) in capsys.readouterr().out


def test_observation_rejects_stale_session_before_camera_or_motion(profile, monkeypatch):
    monkeypatch.setenv("WTZN_ROS_SESSION_ID", "old-session")
    monkeypatch.setattr(sys, "argv", ["observe", "--target-class", "banana"])
    monkeypatch.setattr(observe, "selected_camera_paths", lambda: pytest.fail("camera access"))
    with pytest.raises(RuntimeError, match="WTZN_ROS_SESSION_ID"):
        observe.main()


def test_disabled_stops_before_camera_or_motion_and_preserves_replay(profile, monkeypatch, tmp_path):
    accessories, _ = profile
    accessories.write_text("camera: {enabled: 0}\n")
    monkeypatch.setattr(sys, "argv", ["observe", "--target-class", "banana"])
    with pytest.raises(RuntimeError, match="camera.enabled"):
        observe.main()
    monkeypatch.setattr(sys, "argv", ["detect", "--live"])
    monkeypatch.setattr(detect, "capture_live", lambda *a: pytest.fail("camera access"))
    with pytest.raises(RuntimeError, match="camera.enabled"):
        detect.main()
    monkeypatch.setattr(infer, "open_camera", lambda *a: pytest.fail("camera access"))
    args = SimpleNamespace(example=False, input=None)
    with pytest.raises(RuntimeError, match="camera.enabled"):
        infer.load_source(args, {})
    args.input = tmp_path / "record.npz"
    np.savez(args.input, depth_mm=np.ones((3, 4)), intrinsic=np.eye(3))
    assert infer.load_source(args, {})[0].shape == (3, 4)
    image = tmp_path / "image.png"
    detect.cv2.imwrite(str(image), np.zeros((4, 4, 3), np.uint8))
    monkeypatch.setattr(sys, "argv", ["detect", "--image", str(image), "--output", str(tmp_path / "out.png")])
    monkeypatch.setattr(detect, "YoloERuntime", lambda *a: Mock(detect=lambda _: [], select=lambda *a: None))
    detect.main()
    assert (tmp_path / "out.json").exists()


def test_explicit_paths_precede_default_and_task_env_pins_all_files(profile, monkeypatch, tmp_path):
    accessories, _ = profile
    accessories.write_text("camera: {enabled: 0}\n")
    cfg = {"camera": {"config": "a/config/custom.yaml", "color_intrinsics": "rgb.yaml"}}
    assert selected_camera_paths(cfg, base=tmp_path) == (
        tmp_path / "a/config/custom.yaml", tmp_path / "a/calibration/factory_rgbd.yaml",
        tmp_path / "rgb.yaml",
    )
    monkeypatch.setenv("WIT_CAMERA_ROOT", str(tmp_path / "b"))
    assert selected_camera_paths(cfg, base=tmp_path) == (
        tmp_path / "b/config/camera.yaml", tmp_path / "b/calibration/factory_rgbd.yaml",
        tmp_path / "b/calibration/intrinsics.yaml",
    )


def test_g_key_keeps_live_display_and_saves_replayable_snapshot(profile, monkeypatch, tmp_path):
    _, config = profile
    monkeypatch.setenv("DISPLAY", ":offline")
    monkeypatch.setattr(sys, "argv", ["viewer", "--target-class", "banana"])
    frames = iter(
        camera.FrameBundle(np.full((160, 160, 3), i, np.uint8), np.ones((160, 160)), i, i)
        for i in (1, 2, 3, 4)
    )
    open_camera = Mock(return_value=nullcontext(SimpleNamespace(read=lambda _: next(frames))))
    monkeypatch.setattr(camera, "open_camera", open_camera)
    banana = Detection("banana", 0.9, (1, 1, 10, 10), np.ones((160, 160), bool))
    monkeypatch.setattr(viewer, "YoloERuntime", lambda *a: Mock(detect=lambda _: [banana], select=lambda *a: banana))
    monkeypatch.setattr(viewer, "draw_detections", lambda image, *a, **kw: image.copy())
    monkeypatch.setattr(viewer, "load_factory", lambda _: (np.eye(3), (160, 160), np.eye(4)))
    monkeypatch.setattr(viewer, "load_color_intrinsics", lambda _: (np.eye(3), np.zeros(5), (160, 160)))
    monkeypatch.setattr(viewer, "resolve", lambda _: tmp_path)
    monkeypatch.setattr(viewer, "resolve_grasp", lambda _: tmp_path)
    pictures = []
    keys = iter([ord("g"), -1, ord("q")])
    for name in ("namedWindow", "resizeWindow", "getWindowProperty", "destroyAllWindows"):
        monkeypatch.setattr(viewer.cv2, name, lambda *a: 1)
    monkeypatch.setattr(viewer.cv2, "waitKey", lambda _: next(keys))
    monkeypatch.setattr(viewer.cv2, "imshow", lambda _, image: pictures.append(int(image[-1, 0, 0])))
    empty = np.empty((0, 17))
    points = np.empty((0, 3))
    result = (points, points, points, empty, empty, {}, {}, {})
    future = Mock()
    future.done.side_effect = [False, False, True]
    future.result.return_value = (None, result)
    executor = Mock()
    executor.submit.return_value = future
    monkeypatch.setattr(viewer, "ThreadPoolExecutor", lambda **kw: executor)
    viewer.main()
    open_camera.assert_called_once_with(config)
    assert pictures == [1, 2, 3]
    saved = next(tmp_path.glob("live_grasp_*.npz"))
    depth, intrinsic, transform, rgb, _ = infer.load_source(SimpleNamespace(example=False, input=saved), {})
    assert depth.shape == (160, 160)
    assert np.all(rgb == 1)
    np.testing.assert_allclose(intrinsic, np.eye(3))
    np.testing.assert_allclose(transform, np.eye(4))
