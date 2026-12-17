#!/usr/bin/env bash
set -euo pipefail
exec bash "$(dirname "${BASH_SOURCE[0]}")/../Wit_Rebot_setup.sh" runtime "$@"
