"""Routing policy. A recorded scene can never select a physical session."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import shutil

PORTS = {"mujoco": 9765, "gazebo": 9766, "isaac": 9767}


@dataclass(frozen=True)
class Backend:
    name: str

    def __post_init__(self):
        if self.name not in ("real", "preview", *PORTS):
            raise ValueError(f"未知后端 {self.name}")

    @property
    def simulator(self):
        if self.name in PORTS:
            return f"{self.name}@127.0.0.1:{PORTS[self.name]}"
        return None

    @classmethod
    def select(cls, name, *, live, replay, record):
        if live and (record or replay or name not in (None, "real")):
            raise ValueError("--live 只允许现场相机和实机")
        if name == "real" and (record or replay):
            raise ValueError("历史记录不能用于实机运动")
        if name in PORTS and not record:
            raise ValueError("仿真需要 --record 指定本地记录目录")
        return cls(name or ("preview" if replay or record else "real"))


def load_record(source, destination, *, hand_eye, graspnet, place, rerun):
    """Recover acquisition joints only. Rebuild IK, placement and sweeps every time."""
    source = source.expanduser().resolve()
    plan = json.loads((source / "banana.plan.json").read_text(encoding="utf-8"))
    recorded_eye = Path(plan["hand_eye_path"])
    if recorded_eye.parts[-3:] != hand_eye.parts[-3:]:
        raise ValueError("记录与当前手眼标定目录不同，请选择相同相机的记录")
    digest = plan.get("hand_eye_sha256")
    if digest and digest != hashlib.sha256(hand_eye.read_bytes()).hexdigest():
        raise ValueError("手眼标定已更改，请使用本帧对应的外参")
    if not digest:
        print("旧记录无外参摘要，使用当前相机外参离线复算。")
    if not rerun:
        result = json.loads((source / "banana.json").read_text(encoding="utf-8"))
        if result["target"]["selected"]["class_name"] != "banana":
            raise ValueError("记录未选中香蕉")
        models = {"official_graspnet_baseline_realsense_checkpoint": True,
                  "yoloe_support_plane_obb_no_graspnet": False}
        if models.get(result.get("model")) != graspnet:
            raise ValueError("检测模型不匹配，请使用对应 Demo 或附加 --replay 重新识别")
        for name in ("banana.json", "banana.npz"):
            shutil.copyfile(source / name, destination / name)
    if place:
        for name in ("box.json", "box_rgbd.npz", "box.npz"):
            shutil.copyfile(source / name, destination / name)
    return plan["current_arm_joints_rad"]
