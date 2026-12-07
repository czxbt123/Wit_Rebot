"""Keep all parts of Wit_Rebot_HT's multicolour visuals visible in MoveIt RViz."""

from __future__ import annotations

from xml.etree import ElementTree as ET


def make_wit_rebot_ht_visuals(urdf_xml: str) -> str:
    """Place the extra visuals on fixed children for RViz versions that show one per link."""
    root = ET.fromstring(urdf_xml)
    materials = {material.get("name"): material for material in root.findall("material")}
    for link in root.findall("link"):
        link_name = link.attrib["name"]
        for index, visual in enumerate(link.findall("visual")[1:], start=1):
            material = visual.find("material")
            material_name = material.get("name") if material is not None else None
            suffix = "silver" if material_name == "wit_rebot_ht_silver" and index == 1 else str(index)
            child_name = f"{link_name}__wit_rebot_ht_{suffix}_visual"
            # Keep the original mesh and its local pose. Resolve colours on the child
            # for RViz loaders that do not resolve named materials on fixed links.
            if material is not None and not list(material) and material_name in materials:
                definition = materials[material_name]
                for setting in definition:
                    material.append(ET.fromstring(ET.tostring(setting)))
            link.remove(visual)
            child = ET.SubElement(root, "link", {"name": child_name})
            child.append(visual)
            joint = ET.SubElement(root, "joint", {
                "name": f"{child_name}__fixed_joint", "type": "fixed",
            })
            ET.SubElement(joint, "parent", {"link": link_name})
            ET.SubElement(joint, "child", {"link": child_name})
    return ET.tostring(root, encoding="unicode")
