from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from WIT_description.simulation_model import ACCESSORIES, apply_ht_accessories
from WIT_mujoco.wit_mujoco.registry import load_model


@pytest.mark.parametrize("camera", [None, "gemini_pro_plus", "realsense_d405", "gemini_305"])
def test_selected_attachment_inertia(camera):
    config = yaml.safe_load(ACCESSORIES.read_text())
    config["camera"] = {"model": camera, "enabled": int(camera is not None)}
    config["handle"]["enabled"] = config["finger_rings"]["enabled"] = 1
    xml = Path(__file__).resolve().parents[1] / "models/Wit_Rebot_HT/Wit_Rebot_HT.xml"
    root = ET.parse(xml).getroot()
    apply_ht_accessories(root, config)
    node = root.find(".//body[@name='camera_link']/inertial")
    if camera is None:
        assert node is None and root.find("asset/mesh[@name='camera_link_black']") is None
    else:
        assert float(node.get("mass")) == config["camera_profiles"][camera]["mass_kg"]
    for part in config["parts"]:
        assert root.find(f".//body[@name='{part}']/inertial") is not None


def test_compiled_camera_matches_active_config():
    config = yaml.safe_load(ACCESSORIES.read_text())
    model = load_model("wit_rebot_ht_v1")[2]
    if config["camera"]["enabled"]:
        spec = config["camera_profiles"][config["camera"]["model"]]
        assert model.body("camera_link").mass[0] == pytest.approx(spec["mass_kg"])
