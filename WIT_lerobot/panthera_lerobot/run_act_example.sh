#!/usr/bin/env bash
set -euo pipefail

bridge="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python="$bridge/build/venv-lerobot070/bin/python"
if [[ ! -x "$python" ]]; then
    printf '找不到 LeRobot 0.7.0 环境：%s\n' "$python" >&2
    exit 1
fi
"$python" -I -c 'import torch; raise SystemExit(0 if torch.cuda.is_available() else "本示例需要可用的 CUDA。")'

run_dir="$(mktemp -d "$bridge/build/act-example.XXXXXX")"
dataset_id="local/panthera_act_synthetic"
dataset_root="$run_dir/dataset"
output_dir="$run_dir/train"
printf '示例输出目录：%s\n' "$run_dir"

"$python" -I - "$dataset_id" "$dataset_root" <<'PY'
import sys

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

repo_id, root = sys.argv[1:]
joints = [f"joint{axis}.pos" for axis in range(1, 7)] + ["gripper.pos"]
dataset = LeRobotDataset.create(
    repo_id=repo_id,
    root=root,
    fps=30,
    robot_type="panthera_act_synthetic",
    use_videos=False,
    features={
        "observation.images.front": {
            "dtype": "image",
            "shape": (64, 64, 3),
            "names": ["height", "width", "channels"],
        },
        "observation.state": {"dtype": "float32", "shape": (7,), "names": joints},
        "action": {"dtype": "float32", "shape": (7,), "names": joints},
    },
)

for episode in range(2):
    offset = 8 * episode
    for frame_idx in range(24):
        image = np.zeros((64, 64, 3), dtype=np.uint8)
        column = 4 + offset + frame_idx
        image[28:36, column:column + 8, 0] = 255
        state = np.zeros(7, dtype=np.float32)
        state[0] = column / 64
        state[6] = 0.2
        action = state.copy()
        action[0] = (column + 1) / 64
        dataset.add_frame({
            "observation.images.front": image,
            "observation.state": state,
            "action": action,
            "task": "Move the synthetic block one pixel to the right",
        })
    dataset.save_episode()
dataset.finalize()
print("已生成 2 个 episode，共 48 帧合成示教。", flush=True)
PY

"$python" -I -m lerobot.scripts.lerobot_train \
    --dataset.repo_id="$dataset_id" \
    --dataset.root="$dataset_root" \
    --policy.type=act \
    --policy.device=cuda \
    --policy.pretrained_backbone_weights=null \
    --policy.chunk_size=5 \
    --policy.n_action_steps=5 \
    --policy.dim_model=64 \
    --policy.n_heads=4 \
    --policy.dim_feedforward=128 \
    --policy.n_encoder_layers=1 \
    --policy.n_vae_encoder_layers=1 \
    --batch_size=2 \
    --num_workers=0 \
    --steps=5 \
    --log_freq=1 \
    --output_dir="$output_dir" \
    --trackio.enable=false \
    --policy.push_to_hub=false

printf '示例模型：%s/checkpoints/last/pretrained_model\n' "$output_dir"
