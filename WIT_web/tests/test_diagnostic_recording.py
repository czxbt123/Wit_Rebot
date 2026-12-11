import asyncio
import csv

from backend.services.diagnostic_recording import DiagnosticRecording


def test_direct_csv_recording_needs_no_ros_installation(tmp_path):
    motors = [
        {
            "motor_id": axis,
            "target_position": axis * 0.1,
            "position": axis * 0.1 - 0.002,
            "velocity": 0.01,
            "torque": axis * 0.2,
            "feedback_age_ms": 3.0,
        }
        for axis in range(1, 8)
    ]
    recorder = DiagnosticRecording(
        tmp_path,
        lambda: {"state": "enabled", "motors": motors},
    )
    recorder.record_directory = tmp_path / "records"

    async def exercise():
        started = await recorder.start()
        assert started["active"] is True
        await asyncio.sleep(0.12)
        return await recorder.stop()

    stopped = asyncio.run(exercise())
    assert stopped["active"] is False
    csv_path = recorder.record_directory / stopped["last_csv"]
    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) >= 2
    assert float(rows[-1]["j2_target_rad"]) == 0.2
    assert float(rows[-1]["j2_actual_rad"]) == 0.198
    assert abs(float(rows[-1]["j7_torque_nm"]) - 1.4) < 1e-12


def test_direct_csv_recording_requires_live_feedback(tmp_path):
    recorder = DiagnosticRecording(
        tmp_path,
        lambda: {"state": "disconnected", "motors": []},
    )

    async def exercise():
        try:
            await recorder.start()
        except RuntimeError as exc:
            return str(exc)
        raise AssertionError("start should reject missing feedback")

    assert "先使用普通连接" in asyncio.run(exercise())
