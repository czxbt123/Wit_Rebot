from pathlib import Path

from backend.services.sdk_demos import demo_catalog


ROOT = Path(__file__).resolve().parents[2]


def test_web_reads_commissioning_demo_commands_without_duplicating_implementations():
    demos = demo_catalog(ROOT)
    assert demos[0] == {
        "id": "state",
        "name_zh": "查看电机状态",
        "name_en": "Read motor state",
        "command": "python WIT_commissioning/demos/00_Wit_rebot_get_state.py",
        "motion": False,
        "web_action": "state",
        "web_runnable": True,
    }
    assert {item["id"] for item in demos} == {"state", "gravity", "safe_home"}
    assert all(item["web_runnable"] for item in demos)
    assert len({item["id"] for item in demos}) == len(demos)
