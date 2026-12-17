from pathlib import Path

from backend.services.sdk_demos import demo_catalog


ROOT = Path(__file__).resolve().parents[2]


def test_web_reads_isolated_web_demo_catalog():
    demos = demo_catalog(ROOT)
    assert demos[0]["id"] == "state"
    assert demos[0]["command"] == "00_Wit_rebot_get_state.py"
    assert demos[0]["web_action"] == "state"
    assert [item["id"] for item in demos] == [
        "state", "firmware", "gravity_free", "gravity_damped",
        "gravity_velocity_lock",
    ]
    assert [item["gravity_mode"] for item in demos if item["web_action"] == "gravity"] == [
        "free", "damped", "velocity_lock",
    ]
    assert all(item["web_runnable"] for item in demos)
    assert len({item["id"] for item in demos}) == len(demos)


def test_menu_examples_match_native_demos():
    for item in demo_catalog(ROOT):
        filename, *args = item["command"].split()
        assert (ROOT / "WIT_commissioning/demos" / filename).is_file()
        if item["web_action"] == "gravity":
            assert args == ["--mode", item["gravity_mode"]]
