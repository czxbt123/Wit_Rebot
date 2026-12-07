from __future__ import annotations

from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SKIPPED_PARTS = {
    ".git",
    ".pytest_cache",
    "__pycache__",
    "build",
    "install",
    "log",
    "logs",
    "records",
    "env",
}


def _deprecated_identifiers() -> tuple[str, ...]:
    # Split literals so this guard does not flag its own source.
    return (
        "panthera_ht" + "_rebot_v1",
        "PANTHERA_HT" + "_V1",
        "panthera_" + "interfaces",
        "panthera_" + "moveit_config",
        "panthera_" + "moveit_commander",
        "panthera_ht" + "_ros_description",
    )


def _source_files() -> list[Path]:
    roots = (
        ROOT / "configs",
        ROOT / "WIT_commissioning",
        ROOT / "WIT_description",
        ROOT / "WIT_gazebo",
        ROOT / "WIT_isaac_sim",
        ROOT / "WIT_mujoco",
        ROOT / "WIT_ros2",
        ROOT / "WIT_runtime",
        ROOT / "WIT_vision",
    )
    files: list[Path] = []
    for root in roots:
        for path in root.rglob("*"):
            if not path.is_file() or any(part in SKIPPED_PARTS for part in path.parts):
                continue
            if path.name != "CMakeLists.txt" and path.suffix.lower() not in {
                ".cmake", ".cpp", ".hpp", ".json", ".md", ".msg", ".py", ".sh",
                ".srdf", ".srv", ".usda", ".xml", ".xacro", ".yaml", ".yml",
            }:
                continue
            files.append(path)
    return files


def test_deprecated_product_and_ros_identifiers_do_not_return() -> None:
    violations: list[str] = []
    for path in _source_files():
        text = path.read_text(encoding="utf-8", errors="ignore")
        for identifier in _deprecated_identifiers():
            if identifier in text:
                violations.append(f"{path.relative_to(ROOT)}: {identifier}")
    assert not violations, "旧命名重新进入产品源码：\n" + "\n".join(violations)


def test_wit_rebot_ht_ros_packages_use_canonical_prefix() -> None:
    source = ROOT / "WIT_ros2/workspaces/Wit_Rebot_HT/src"
    packages = sorted(path.name for path in source.iterdir() if (path / "package.xml").is_file())
    assert packages == [
        "wit_rebot_ht_interfaces",
        "wit_rebot_ht_moveit_commander",
        "wit_rebot_ht_moveit_config",
    ]


def test_moveit_setup_assistant_uses_the_canonical_package() -> None:
    metadata = (
        ROOT
        / "WIT_ros2/workspaces/Wit_Rebot_HT/src/"
        / "wit_rebot_ht_moveit_config/.setup_assistant"
    ).read_text(encoding="utf-8")
    assert "package: wit_rebot_ht_moveit_config" in metadata
    assert "package: " + "panthera_" + "moveit_config" not in metadata
