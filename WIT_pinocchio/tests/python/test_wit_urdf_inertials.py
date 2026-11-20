"""Regression checks for the canonical WIT URDF inertial values."""

from pathlib import Path
from xml.etree import ElementTree as ET

import pytest


URDF = (
    Path(__file__).resolve().parents[3]
    / "WIT_description/urdf/ReBot_Arm_WIT.urdf"
)
EXPECTED_MASS_KG = {
    "base_link": 0.8366,
    "link1": 0.2023,
    "link2": 1.3676,
    "link3": 0.8763,
    "link4": 0.5400,
    "link5": 0.4030,
    "link6": 0.3863,
    "end_link": 0.5200,
}


def test_canonical_wit_link_masses_are_stable():
    root = ET.parse(URDF).getroot()
    masses = {
        link.attrib["name"]: float(link.find("inertial/mass").attrib["value"])
        for link in root.findall("link")
        if link.find("inertial") is not None
    }
    assert masses == pytest.approx(EXPECTED_MASS_KG)
    assert sum(masses.values()) == pytest.approx(5.1321)


def test_canonical_wit_inertias_are_finite_and_positive_on_diagonal():
    root = ET.parse(URDF).getroot()
    for link in root.findall("link"):
        inertia = link.find("inertial/inertia")
        if inertia is None:
            continue
        values = {name: float(value) for name, value in inertia.attrib.items()}
        assert all(value == value for value in values.values())
        assert values["ixx"] > 0.0
        assert values["iyy"] > 0.0
        assert values["izz"] > 0.0
