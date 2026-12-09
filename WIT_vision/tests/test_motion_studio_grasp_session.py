from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch

import pytest

from WIT_vision.graspnet.tools import Wit_Rebot_grasp_execute as executor


def test_web_terminal_selects_existing_ros_and_never_standalone(tmp_path):
    calls = []
    marker = object()

    @contextmanager
    def web_session(session_id, endpoint, directory):
        calls.append((session_id, endpoint, directory))
        yield marker

    with (
        patch.dict(
            executor.os.environ,
            {
                "WTZN_ROS_SESSION_ID": "a" * 32,
                "WTZN_WEB_ENDPOINT": "http://127.0.0.1:8088",
            },
            clear=False,
        ),
        patch.object(executor, "motion_studio_grasp_session", web_session),
        patch.object(
            executor,
            "grasp_console",
            side_effect=AssertionError("must not start a second witd"),
        ),
    ):
        with executor.grasp_control_session(
            "posvel", Path("payload.yaml"), directory=tmp_path
        ) as console:
            assert console is marker

    assert calls == [("a" * 32, "http://127.0.0.1:8088", tmp_path)]


def test_standalone_terminal_keeps_existing_console_path(tmp_path):
    calls = []
    marker = object()

    @contextmanager
    def standalone(mode, payload, *, timing=None, simulator=None):
        calls.append((mode, payload, timing, simulator))
        yield marker

    with (
        patch.dict(executor.os.environ, {}, clear=True),
        patch.object(executor, "grasp_console", standalone),
    ):
        with executor.grasp_control_session(
            "mit",
            Path("payload.yaml"),
            directory=tmp_path,
            timing={"minimum_move_s": 1.0},
        ) as console:
            assert console is marker

    assert calls == [
        ("mit", Path("payload.yaml"), {"minimum_move_s": 1.0}, None)
    ]


def test_web_terminal_rejects_mit_without_fallback(tmp_path):
    with (
        patch.dict(
            executor.os.environ,
            {"WTZN_ROS_SESSION_ID": "b" * 32},
            clear=False,
        ),
        patch.object(
            executor,
            "grasp_console",
            side_effect=AssertionError("must not fall back to hardware"),
        ),
    ):
        with pytest.raises(RuntimeError, match="只支持复用 ROS POS_VEL"):
            with executor.grasp_control_session(
                "mit", Path("payload.yaml"), directory=tmp_path
            ):
                pass


def test_motion_studio_success_requests_safe_home(tmp_path):
    finishes = []

    with (
        patch.object(executor.MotionStudioGraspConsole, "start"),
        patch.object(
            executor.MotionStudioGraspConsole,
            "finish",
            autospec=True,
            side_effect=lambda self, safe_home: finishes.append(safe_home),
        ),
    ):
        with executor.motion_studio_grasp_session(
            "c" * 32, "http://127.0.0.1:8088", tmp_path
        ) as console:
            console.mark_completed()

    assert finishes == [True]


def test_motion_studio_failure_requests_hold_and_preserves_error(tmp_path):
    finishes = []

    with (
        patch.object(executor.MotionStudioGraspConsole, "start"),
        patch.object(
            executor.MotionStudioGraspConsole,
            "finish",
            autospec=True,
            side_effect=lambda self, safe_home: finishes.append(safe_home),
        ),
    ):
        with pytest.raises(RuntimeError, match="first failure"):
            with executor.motion_studio_grasp_session(
                "d" * 32, "http://127.0.0.1:8088", tmp_path
            ):
                raise RuntimeError("first failure")

    assert finishes == [False]
