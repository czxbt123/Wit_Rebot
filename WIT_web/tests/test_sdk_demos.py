from pathlib import Path

from backend.services.sdk_demos import demo_catalog


ROOT = Path(__file__).resolve().parents[2]


def test_web_reads_isolated_web_demo_catalog():
    demos = demo_catalog(ROOT)
    assert demos[0]["id"] == "state"
    assert demos[0]["command"] == "00_Wit_rebot_get_state.py"
    assert demos[0]["web_action"] == "state"
    assert {item["id"] for item in demos} == {
        "state", "set_zero", "joint_posvel", "joint_mit", "movej",
        "forward_kinematics", "inverse_kinematics", "gravity",
        "teach_replay", "movel", "vision", "safe_home",
    }
    assert next(item for item in demos if item["id"] == "joint_mit")["control_mode"] == "mit"
    assert next(item for item in demos if item["id"] == "movel")["target"] == "toggle-tcp-control"
    assert all(item["web_runnable"] for item in demos)
    assert len({item["id"] for item in demos}) == len(demos)
