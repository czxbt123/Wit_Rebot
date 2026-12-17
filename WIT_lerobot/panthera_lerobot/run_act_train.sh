#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf '用法：%s DATASET_ID DATASET_ROOT [STEPS] [OUTPUT_DIR]\n' "${0##*/}"
    printf '示例：%s local/panthera_act_demo outputs/datasets/panthera_act_demo 20\n' "${0##*/}"
}

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    usage
    exit 0
fi
if (( $# < 2 || $# > 4 )); then
    usage >&2
    exit 2
fi

bridge="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python="$bridge/build/venv-lerobot070/bin/python"
dataset_id="$1"
dataset_root="$2"
steps="${3:-20}"
output_dir="${4:-$bridge/outputs/train/panthera_act_$(date +%Y%m%d-%H%M%S)}"
batch_size="${BATCH_SIZE:-2}"

if [[ ! "$steps" =~ ^[1-9][0-9]*$ || ! "$batch_size" =~ ^[1-9][0-9]*$ ]]; then
    printf 'STEPS 和 BATCH_SIZE 必须为正整数。\n' >&2
    exit 2
fi
if [[ ! -f "$dataset_root/meta/info.json" ]]; then
    printf '未找到 LeRobot 数据集的 meta/info.json：%s\n' "$dataset_root" >&2
    exit 2
fi
if [[ -e "$output_dir" ]]; then
    printf '训练输出目录已存在：%s\n' "$output_dir" >&2
    exit 2
fi
if [[ ! -x "$python" ]]; then
    printf '找不到 LeRobot 0.7.0 的 Python：%s\n' "$python" >&2
    exit 1
fi

"$python" -I - <<'PY'
import torch

if not torch.cuda.is_available():
    raise SystemExit("CUDA 不可用。请检查 PyTorch 的 CUDA 构建及 NVIDIA 驱动。")
print(f"CUDA 设备：{torch.cuda.get_device_name(0)} | PyTorch：{torch.__version__}", flush=True)
PY

exec "$python" -I -m lerobot.scripts.lerobot_train \
    --dataset.repo_id="$dataset_id" \
    --dataset.root="$dataset_root" \
    --policy.type=act \
    --policy.device=cuda \
    --batch_size="$batch_size" \
    --steps="$steps" \
    --output_dir="$output_dir" \
    --trackio.enable=false \
    --policy.push_to_hub=false
