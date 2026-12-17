"""Load only the inference classes without the upstream dataset/evaluation stack."""
from pathlib import Path

__path__ = [str(Path(__file__).resolve().parents[1] / "vendor/graspnetAPI/graspnetAPI")]
from .grasp import Grasp, GraspGroup, RectGrasp, RectGraspGroup

__all__ = ["Grasp", "GraspGroup", "RectGrasp", "RectGraspGroup"]
