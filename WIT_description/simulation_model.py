"""Apply the common HT hardware selection before compiling MJCF or generating USD."""
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

DESCRIPTION = Path(__file__).resolve().parent
ACCESSORIES = DESCRIPTION / "urdf/Wit_Rebot_HT_accessories.yaml"


def _vector(values):
    return " ".join(str(float(v)) for v in values)


def _part(body, asset, name, spec):
    mesh = (DESCRIPTION / "meshes" / spec["mesh"]).resolve(strict=True)
    mesh.relative_to((DESCRIPTION / "meshes").resolve())
    ET.SubElement(asset, "mesh", name=name, file=str(mesh))
    inertia = spec["inertia_kg_m2"]
    components = [inertia[i][j] for i, j in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))]
    ET.SubElement(body, "inertial", mass=str(spec["mass_kg"]),
                  pos=_vector(spec["center_of_mass_m"]), fullinertia=_vector(components))
    ET.SubElement(body, "geom", type="mesh", mesh=name, group="1", density="0",
                  contype="0", conaffinity="0", rgba="0.066667 0.074510 0.070588 1")
    ET.SubElement(body, "geom", type="mesh", mesh=name, group="3", density="0",
                  contype="2", conaffinity="1", condim="4", friction="2 0.05 0.01")


def apply_ht_accessories(root, config=None):
    """Compose once per fresh HT scene. All offsets are in each part's parent frame."""
    if config is None:
        config = yaml.safe_load(ACCESSORIES.read_text(encoding="utf-8"))
    asset = root.find("asset")
    wrist = root.find(".//body[@name='link6']")
    camera = wrist.find("body[@name='camera_link']")
    asset.remove(asset.find("mesh[@name='camera_link_black']"))
    if config["camera"]["enabled"]:
        camera[:] = []
        spec = config["camera_profiles"][config["camera"]["model"]]
        _part(camera, asset, "camera_link_black", spec)
    else:
        wrist.remove(camera)
    parents = {"finger_left_link": "gripper_L_link", "finger_right_link": "gripper_R_link", "link6": "link6"}
    for name, spec in config["parts"].items():
        if config["handle" if name == "handle" else "finger_rings"]["enabled"]:
            parent = root.find(f".//body[@name='{parents[spec['frame']]}']")
            _part(ET.SubElement(parent, "body", name=name), asset, name + "_mesh", spec)
