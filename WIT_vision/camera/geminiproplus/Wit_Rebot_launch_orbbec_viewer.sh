#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
VIEWER_DIR="${ROOT_DIR}/vendor/OrbbecViewer/1.10.27-linux-x64"
VIEWER_BIN="${VIEWER_DIR}/OrbbecViewer"

if [[ ! -x "${VIEWER_BIN}" ]]; then
  echo "OrbbecViewer is not installed at: ${VIEWER_BIN}" >&2
  echo "Extract the Linux x64 v1.10.27 package there first." >&2
  exit 1
fi

cd "${VIEWER_DIR}"
exec "${VIEWER_BIN}" "$@"
