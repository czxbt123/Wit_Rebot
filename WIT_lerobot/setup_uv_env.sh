#!/usr/bin/env bash
set -euo pipefail

lerobot_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
venv_dir="$lerobot_dir/panthera_lerobot/build/venv-lerobot070"

if [[ ! -e "$venv_dir" && ! -L "$venv_dir" ]]; then
    export PATH="$HOME/.local/bin:$PATH"
    if ! command -v uv >/dev/null 2>&1; then
        curl -LsSf https://astral.sh/uv/install.sh | UV_INSTALL_DIR="$HOME/.local/bin" sh
    fi

    uv python install 3.12
    uv venv --seed --python 3.12 "$venv_dir"
fi

if [[ ! -x "$venv_dir/bin/python" ]] ||
    ! "$venv_dir/bin/python" -c 'import sys; raise SystemExit(sys.version_info[:2] != (3, 12))' ||
    ! "$venv_dir/bin/python" -m pip --version >/dev/null; then
    printf '虚拟环境缺少可用的 Python 3.12 或 pip，请检查：%s\n' "$venv_dir" >&2
    exit 1
fi

printf '虚拟环境已就绪。下一步请在当前终端运行：\nsource %q\n' "$venv_dir/bin/activate"
