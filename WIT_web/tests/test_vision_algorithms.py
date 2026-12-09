import asyncio
from pathlib import Path
import time

import pytest

from backend.services.vision_algorithms import VisionAlgorithmControl


def make_runner(repository: Path, body: str) -> Path:
    runner = repository / "WIT_vision/yolo/Wit_Rebot_run.sh"
    runner.parent.mkdir(parents=True)
    runner.write_text("#!/usr/bin/env bash\nset -euo pipefail\n" + body, encoding="utf-8")
    runner.chmod(0o755)
    for relative in VisionAlgorithmControl.MODES["detect"]["requires"]:
        required = repository / relative
        required.parent.mkdir(parents=True, exist_ok=True)
        required.touch()
    return runner


def wait_until_finished(service: VisionAlgorithmControl) -> dict:
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        status = service.status()
        if not status["running"]:
            return status
        time.sleep(0.01)
    raise AssertionError("fake vision algorithm did not finish")


def test_detect_runs_repository_entrypoint_and_exposes_only_generated_result(tmp_path):
    make_runner(
        tmp_path,
        'while (($#)); do if [[ "$1" == "--output" ]]; then shift; output="$1"; fi; shift; done\n'
        'printf "fake image" > "$output"\n'
        'echo "detections=1 selected=banana"\n',
    )
    service = VisionAlgorithmControl(tmp_path)

    started = asyncio.run(service.start("detect", "banana", ["cup", "banana"]))
    assert started["mode"] == "detect"
    assert started["classes"] == ["cup", "banana"]

    finished = wait_until_finished(service)
    assert finished["state"] == "completed"
    assert finished["safety"] == "vision only; no robot command is issued"
    assert "detections=1" in "\n".join(finished["logs"])
    token = finished["result_url"].rsplit("/", 1)[-1]
    assert service.result(token).read_text(encoding="utf-8") == "fake image"
    with pytest.raises(FileNotFoundError):
        service.result("wrong-token")


def test_algorithm_inputs_are_bounded_and_no_motion_entrypoint_is_available(tmp_path):
    make_runner(tmp_path, "exit 0\n")
    service = VisionAlgorithmControl(tmp_path)
    assert set(service.MODES) == {"detect", "grasp"}
    assert all("observe_and_detect" not in spec["tool"] for spec in service.MODES.values())
    with pytest.raises(ValueError, match="不能为空"):
        asyncio.run(service.start("detect", "   ", []))
    with pytest.raises(ValueError, match="最多 12"):
        asyncio.run(service.start("detect", "target", [str(index) for index in range(13)]))
