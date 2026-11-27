"""Make Panthera's split visual meshes reliable in MoveIt RViz."""

from __future__ import annotations

from xml.etree import ElementTree as ET


# These are the matte-black and anodized-grey values from Panthera's original
# coloured ROS model. RViz has no metallic PBR lighting, so brighter aluminium
# values keep the body distinguishable from the black covers.
BLACK_RGBA = "0.066667 0.074510 0.070588 1"
SILVER_RGBA = "0.831373 0.847059 0.831373 1"

# URDF link -> split black/silver visual mesh parts. link4/link6 only have
# silver parts.
VISUAL_PARTS = {
    "base_link": ("base_link_0.obj", "base_link_1.obj"),
    "link1": ("link1_0.obj", "link1_1.obj"),
    "link2": ("link2_0.obj", "link2_1.obj"),
    "link3": ("link3_0.obj", "link3_1.obj"),
    "link4": (None, "link4_0.obj"),
    "link5": ("link5_0.obj", "link5_1.obj"),
    "link6": (None, "link6_0.obj"),
    "gripper_center": ("gripper_center_link_0.obj", "gripper_center_link_1.obj"),
    "L_finger": ("gripper_L_link_0.obj", "gripper_L_link_1.obj"),
    "R_finger": ("gripper_R_link_0.obj", "gripper_R_link_1.obj"),
}


def _visual(mesh_file: str, rgba: str) -> ET.Element:
    visual = ET.Element("visual")
    ET.SubElement(visual, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    geometry = ET.SubElement(visual, "geometry")
    ET.SubElement(
        geometry,
        "mesh",
        {
            "filename": (
                "package://wit_description_ros/meshes/panthera_ht_rebot_v1/visual/"
                + mesh_file
            )
        },
    )
    material = ET.SubElement(visual, "material", {"name": ""})
    ET.SubElement(material, "color", {"rgba": rgba})
    return visual


def make_panthera_visuals(urdf_xml: str) -> str:
    """Put each silver part on a fixed child for MoveIt RViz compatibility.

    Some MoveIt RViz versions only render the first ``visual`` of each link.
    Panthera links contain a black cover followed by a silver body, so leaving
    both on one link produces a black silhouette. A visual-only fixed child
    preserves the robot's joints and collision model while making both parts
    render consistently.
    """
    root = ET.fromstring(urdf_xml)
    links = {link.get("name", ""): link for link in root.findall("link")}
    additions: list[ET.Element] = []

    for link_name, (black_mesh, silver_mesh) in VISUAL_PARTS.items():
        link = links.get(link_name)
        if link is None:
            raise ValueError(f"Panthera-HT URDF 缺少视觉链接：{link_name}")
        for old_visual in list(link.findall("visual")):
            link.remove(old_visual)

        if black_mesh is None:
            link.append(_visual(silver_mesh, SILVER_RGBA))
            continue

        link.append(_visual(black_mesh, BLACK_RGBA))
        child_name = f"{link_name}__panthera_silver_visual"
        child = ET.Element("link", {"name": child_name})
        child.append(_visual(silver_mesh, SILVER_RGBA))
        joint = ET.Element(
            "joint",
            {"name": f"{child_name}__fixed_joint", "type": "fixed"},
        )
        ET.SubElement(joint, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(joint, "parent", {"link": link_name})
        ET.SubElement(joint, "child", {"link": child_name})
        additions.extend((child, joint))

    root.extend(additions)
    return ET.tostring(root, encoding="unicode")
