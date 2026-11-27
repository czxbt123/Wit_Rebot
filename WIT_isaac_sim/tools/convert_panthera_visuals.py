"""Convert the canonical Panthera-HT split visual meshes to USD assets.

Run this script with Isaac Sim's ``python.sh``.  The source OBJ files are the
same black/silver partitions used by the ROS/MoveIt description; collision and
physics meshes are deliberately not converted here.
"""

from __future__ import annotations

import asyncio
from pathlib import Path

from isaacsim import SimulationApp


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
SOURCE_DIRECTORY = (
    REPOSITORY_ROOT
    / "WIT_description"
    / "meshes"
    / "panthera_ht_rebot_v1"
    / "visual"
)
OUTPUT_DIRECTORY = (
    REPOSITORY_ROOT
    / "WIT_isaac_sim"
    / "assets"
    / "panthera_ht_rebot_v1"
    / "visual_meshes"
)


async def convert_one(source: Path, output: Path) -> None:
    import omni.kit.asset_converter

    context = omni.kit.asset_converter.AssetConverterContext()
    context.ignore_materials = True
    context.ignore_animation = True
    context.ignore_cameras = True
    context.single_mesh = True
    context.smooth_normals = True
    context.preview_surface = False
    context.use_meter_as_world_unit = True
    context.create_world_as_default_root_prim = True

    converter = omni.kit.asset_converter.get_instance()
    task = converter.create_converter_task(
        str(source), str(output), lambda _progress, _total: None, context
    )
    if not await task.wait_until_finished():
        raise RuntimeError(f"failed to convert {source}")


async def convert_all() -> None:
    OUTPUT_DIRECTORY.mkdir(parents=True, exist_ok=True)
    for source in sorted(SOURCE_DIRECTORY.glob("*.obj")):
        output = OUTPUT_DIRECTORY / f"{source.stem}.usd"
        print(f"[visual] {source.name} -> {output.name}", flush=True)
        await convert_one(source, output)


def main() -> None:
    app = SimulationApp({"headless": True})
    try:
        from isaacsim.core.experimental.utils.app import enable_extension

        enable_extension("omni.kit.asset_converter")
        asyncio.get_event_loop().run_until_complete(convert_all())
    finally:
        app.close()


if __name__ == "__main__":
    main()
