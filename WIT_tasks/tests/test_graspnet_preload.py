"""Use a small child process to check the one-shot GraspNet protocol."""

import sys
import subprocess
import json

import pytest

from WIT_tasks import planning


def test_empty_multiscale_result_is_rejected_without_geometric_fallback(tmp_path):
    output = tmp_path / "confirmed.json"
    output.write_text(json.dumps({
        "target": {"selected": {"class_name": "banana"}},
        "frames": {"color_optical_frame": []},
        "statistics": {"scales": [{"radius_m": 0.04}, {"radius_m": 0.035}]},
    }))
    with pytest.raises(RuntimeError, match="40、35 mm"):
        planning._read_detection(output, True)


def test_reader_waits_for_confirmation(tmp_path, monkeypatch):
    frame = tmp_path / "confirmed_rgbd.npz"
    output = tmp_path / "confirmed.json"
    worker = """
import json, sys
from pathlib import Path
assert sys.stdin.readline() == 'FRAME\\n'
assert Path(sys.argv[1]).read_bytes() == b'confirmed'
result = {'target': {'selected': {'class_name': 'banana'}},
          'frames': {'color_optical_frame': [{'score': 0.43}]}}
Path(sys.argv[2]).write_text(json.dumps(result))
"""
    def command(args, target, graspnet):
        assert graspnet and args == ["--input", frame, "--wait-for-frame"]
        return [sys.executable, "-c", worker, frame, target]

    monkeypatch.setattr(planning, "_detection_command", command)
    with planning.preload_graspnet(frame, output, None, None) as infer:
        assert not output.exists()
        with pytest.raises(RuntimeError, match="缺少确认帧"):
            infer()
        frame.write_bytes(b"confirmed")
        assert infer()["frames"]["color_optical_frame"] == [{"score": 0.43}]


def test_cancel_during_preload_reaps_worker(tmp_path, monkeypatch):
    workers = []
    spawn = subprocess.Popen

    def fake_worker(command, **options):
        child = spawn([sys.executable, "-c", "import sys; sys.stdin.readline()"], **options)
        workers.append(child)
        return child

    monkeypatch.setattr(subprocess, "Popen", fake_worker)
    with planning.preload_graspnet(tmp_path / "input", tmp_path / "result", None, None):
        assert workers[0].poll() is None
    assert workers[0].poll() is not None
    assert workers[0].stdin.closed


def test_adaptive_preload_passes_option_without_changing_default(tmp_path, monkeypatch):
    calls = []

    def command(args, target, graspnet):
        calls.append(args)
        return [sys.executable, "-c", "pass"]

    monkeypatch.setattr(planning, "_detection_command", command)
    frame = tmp_path / "frame"
    for options in [(), ("--adaptive-context",)]:
        with planning.preload_graspnet(frame, tmp_path / "out", None, None, extra_args=options):
            pass
    assert calls == [["--input", frame, "--wait-for-frame"],
                     ["--input", frame, "--wait-for-frame", "--adaptive-context"]]
