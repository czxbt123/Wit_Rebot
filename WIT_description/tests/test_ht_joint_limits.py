"""Check the HT wrist limits without opening a device."""

from math import radians
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[2]


def test_ht_joint4_limits():
    product = yaml.safe_load((ROOT / "configs/robots/Wit_Rebot_HT_v1.yaml").read_text())
    joint = next(j for j in product["joints"] if j["motor_id"] == 4)
    expected = (radians(-120), radians(90))
    assert joint["joint_name"] == "joint4"
    assert (joint["position_min"], joint["position_max"]) == expected
    for suffix in ("urdf", "xacro"):
        model = ET.parse(ROOT / f"WIT_description/urdf/Wit_Rebot_HT.{suffix}")
        limit = model.find(".//joint[@name='joint4']/limit")
        assert limit is not None
        assert (float(limit.attrib["lower"]), float(limit.attrib["upper"])) == expected
