from pathlib import Path

from backend.services.sdk_demos import demo_catalog


ROOT = Path(__file__).resolve().parents[2]


def test_web_reads_sdk_demo_commands_without_duplicating_implementations():
    demos = demo_catalog(ROOT)
    assert demos[0] == {
        "id": "state",
        "name_zh": "查看电机状态",
        "name_en": "Read motor state",
        "command": "python -m wit_rebot_sdk state",
        "motion": False,
        "web_action": "state",
        "web_runnable": True,
    }
    assert any(item["id"] == "banana" and item["motion"] for item in demos)
    assert not next(item for item in demos if item["id"] == "banana")["web_runnable"]
    assert len({item["id"] for item in demos}) == len(demos)
