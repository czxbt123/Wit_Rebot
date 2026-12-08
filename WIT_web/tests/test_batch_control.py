from backend.services.batch_control import BatchControlService


class FakeController:
    def __init__(self, fail_id=None):
        self.fail_id = fail_id
        self.calls = []
        self.states = {
            motor_id: {
                "motor_id": motor_id,
                "position": motor_id / 10,
                "control_mode": None,
                "enabled_hint": False,
            }
            for motor_id in (1, 2, 3)
        }

    def motors(self):
        return list(self.states.values())

    def prepare_mode(self, motor_id, mode):
        self.calls.append(("prepare", motor_id, mode))
        if motor_id == self.fail_id:
            raise RuntimeError("mode failed")
        self.states[motor_id]["control_mode"] = mode

    def command(self, motor_id, action, velocity_limit=0.2):
        self.calls.append(("command", motor_id, action))
        self.states[motor_id]["enabled_hint"] = action == "enable"
        if action == "enable" and self.states[motor_id]["control_mode"] == "pos_vel":
            self.states[motor_id]["target_position"] = self.states[motor_id]["position"]
        return self.states[motor_id]

    def move(self, motor_id, mode, values):
        self.calls.append(("move", motor_id, mode, values.copy()))
        return {"motor": self.states[motor_id]}


def test_batch_enable_captures_each_motor_position():
    controller = FakeController()
    result = BatchControlService(controller).command([1, 2], "enable", velocity_limit=0.2)
    assert result["ok"] is True
    assert controller.states[1]["target_position"] == 0.1
    assert controller.states[2]["target_position"] == 0.2


def test_batch_enable_does_not_preempt_controller_feedback_acquisition():
    controller = FakeController()
    controller.states[1]["position"] = None

    # Batch orchestration must not reject a missing cached sample. The real
    # controller actively requests fresh feedback as part of safe enable.
    controller.command = lambda motor_id, action, velocity_limit=0.2: {
        **controller.states[motor_id],
        "enabled_hint": True,
        "position": 0.25,
        "target_position": 0.25,
    }

    result = BatchControlService(controller).command([1], "enable")

    assert result["ok"] is True
    assert result["results"][0]["ok"] is True


def test_batch_enable_rolls_back_after_failure():
    controller = FakeController(fail_id=2)
    result = BatchControlService(controller).command([1, 2, 3], "enable", rollback_on_error=True)
    assert result["ok"] is False
    assert result["rolled_back"] is True
    assert ("command", 1, "disable") in controller.calls
    assert any(item["motor_id"] == 3 and not item["ok"] for item in result["results"])


def test_batch_enable_skips_enabled_motor_and_continues_with_disabled_motors():
    controller = FakeController()
    controller.states[1]["enabled_hint"] = True
    controller.states[1]["control_mode"] = "pos_vel"
    result = BatchControlService(controller).command([1, 2, 3], "enable")
    assert result["ok"] is True
    assert ("prepare", 1, "pos_vel") not in controller.calls
    assert ("prepare", 2, "pos_vel") in controller.calls
    assert ("prepare", 3, "pos_vel") in controller.calls
    assert result["results"][0]["message"] == "已处于使能状态，无需重复使能"


def test_batch_zero_sets_each_disabled_motor_current_position_as_zero():
    controller = FakeController()
    result = BatchControlService(controller).command([1, 2, 3], "zero")
    assert result["ok"] is True
    assert [("command", motor_id, "zero") for motor_id in (1, 2, 3)] == [
        call for call in controller.calls if call[0] == "command"
    ]


def test_batch_zero_rejects_all_before_writing_if_one_motor_is_enabled():
    controller = FakeController()
    controller.states[2]["enabled_hint"] = True
    try:
        BatchControlService(controller).command([1, 2, 3], "zero")
    except ValueError as exc:
        assert "J2" in str(exc)
    else:
        raise AssertionError("expected batch zero to reject enabled motors")
    assert controller.calls == []

